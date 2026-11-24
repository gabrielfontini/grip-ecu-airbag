#include "mpu6050_driver.h"

#include "ecu_diag.h"
#include "semphr.h"
#include "stm32g4xx_hal.h"
#include <string.h>

#define MPU_ADDRESS          0x68U    /* AD0 low */
#define REG_SMPLRT_DIV       0x19U
#define REG_CONFIG           0x1AU
#define REG_ACCEL_CONFIG     0x1CU
#define REG_FIFO_EN          0x23U
#define REG_INT_PIN_CFG      0x37U
#define REG_INT_ENABLE       0x38U
#define REG_USER_CTRL        0x6AU
#define REG_PWR_MGMT_1       0x6BU
#define REG_FIFO_COUNT_H     0x72U
#define REG_FIFO_RW          0x74U
#define REG_WHO_AM_I         0x75U

#define SAMPLE_BYTES         6U
#define FIFO_RESET_LEVEL     512U     /* half of the 1 KiB FIFO: fell behind */
#define I2C_TIMEOUT_MS       4U
#define I2C_TIMINGR_400K     0x10320309UL   /* HSI16, RM0440 example */
#define NVIC_PRIO_INT        6U
#define NVIC_PRIO_I2C        7U

#define SCL_PIN GPIO_PIN_8
#define SDA_PIN GPIO_PIN_9
#define INT_PIN GPIO_PIN_6

#define I2C_IRQS (I2C_CR1_TXIE | I2C_CR1_RXIE | I2C_CR1_TCIE | \
                  I2C_CR1_STOPIE | I2C_CR1_NACKIE | I2C_CR1_ERRIE)

typedef struct
{
  SemaphoreHandle_t done;
  TaskHandle_t task;
  uint32_t notify_bit;
  volatile uint32_t block_isr_us;
  uint32_t isr_samples;
  /* transfer in progress (owned by the ISR between start and `done`) */
  uint8_t tx[2];
  volatile uint8_t tx_index;
  uint8_t *rx;
  volatile uint16_t rx_index;
  uint16_t rx_length;
  volatile bool failed;
  MpuStats stats;
} MpuContext;

static MpuContext mpu;

static void gpio_i2c_mode(uint32_t mode)
{
  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = SCL_PIN | SDA_PIN;
  gpio.Mode = mode;
  gpio.Pull = GPIO_PULLUP;             /* weak help; the module has 4.7k */
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Alternate = GPIO_AF8_I2C3;
  HAL_GPIO_Init(GPIOC, &gpio);
}

static void i2c_enable(void)
{
  I2C3->CR1 = 0U;                      /* PE = 0 also resets the state machine */
  (void)I2C3->CR1;
  I2C3->TIMINGR = I2C_TIMINGR_400K;
  I2C3->CR1 = I2C_CR1_PE;
}

/* A slave interrupted mid-byte can hold SDA low: 9 SCL pulses free it. */
static void bus_recover(void)
{
  I2C3->CR1 = 0U;
  HAL_GPIO_WritePin(GPIOC, SCL_PIN | SDA_PIN, GPIO_PIN_SET);
  gpio_i2c_mode(GPIO_MODE_OUTPUT_OD);
  for (uint32_t i = 0U; i < 9U; ++i)
  {
    HAL_GPIO_WritePin(GPIOC, SCL_PIN, GPIO_PIN_RESET);
    vTaskDelay(1U);
    HAL_GPIO_WritePin(GPIOC, SCL_PIN, GPIO_PIN_SET);
    vTaskDelay(1U);
  }
  gpio_i2c_mode(GPIO_MODE_AF_OD);
  i2c_enable();
}

bool Mpu6050_Init(void)
{
  memset(&mpu, 0, sizeof(mpu));
  mpu.done = xSemaphoreCreateBinary();
  if (mpu.done == NULL)
  {
    return false;
  }

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_RCC_HSI_ENABLE();              /* kernel clock independent of PCLK1 */
  while (__HAL_RCC_GET_FLAG(RCC_FLAG_HSIRDY) == 0U)
  {
  }
  __HAL_RCC_I2C3_CONFIG(RCC_I2C3CLKSOURCE_HSI);
  __HAL_RCC_I2C3_CLK_ENABLE();
  __HAL_RCC_I2C3_FORCE_RESET();
  __HAL_RCC_I2C3_RELEASE_RESET();
  gpio_i2c_mode(GPIO_MODE_AF_OD);
  i2c_enable();

  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = INT_PIN;
  gpio.Mode = GPIO_MODE_IT_RISING;
  gpio.Pull = GPIO_PULLDOWN;           /* quiet when the module is absent */
  HAL_GPIO_Init(GPIOC, &gpio);

  HAL_NVIC_SetPriority(I2C3_EV_IRQn, NVIC_PRIO_I2C, 0U);
  HAL_NVIC_SetPriority(I2C3_ER_IRQn, NVIC_PRIO_I2C, 0U);
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, NVIC_PRIO_INT, 0U);
  HAL_NVIC_EnableIRQ(I2C3_EV_IRQn);
  HAL_NVIC_EnableIRQ(I2C3_ER_IRQn);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
  return true;
}

void Mpu6050_BindTask(TaskHandle_t task, uint32_t notify_bit)
{
  mpu.notify_bit = notify_bit;
  mpu.task = task;
}

/* Waits for the ISR to finish the transfer; on timeout the peripheral is
 * reset so that a stuck bus never blocks the caller. */
static bool wait_done(void)
{
  bool ok = xSemaphoreTake(mpu.done, pdMS_TO_TICKS(I2C_TIMEOUT_MS)) == pdPASS;
  if (!ok)
  {
    i2c_enable();                      /* CR1 = PE only: IRQs off */
    (void)xSemaphoreTake(mpu.done, 0U);
  }
  if (!ok || mpu.failed)
  {
    mpu.stats.i2c_errors++;
    return false;
  }
  return true;
}

static void start(uint32_t tx_length, uint32_t flags)
{
  mpu.tx_index = 0U;
  mpu.rx_index = 0U;
  mpu.failed = false;
  (void)xSemaphoreTake(mpu.done, 0U);
  I2C3->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF |
              I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
  I2C3->CR1 = I2C_CR1_PE | I2C_IRQS;
  I2C3->CR2 = (MPU_ADDRESS << 1) | (tx_length << I2C_CR2_NBYTES_Pos) |
              I2C_CR2_START | flags;
}

static bool write_register(uint8_t reg, uint8_t value)
{
  mpu.tx[0] = reg;
  mpu.tx[1] = value;
  mpu.rx_length = 0U;
  start(2U, I2C_CR2_AUTOEND);
  return wait_done();
}

static bool read_registers(uint8_t reg, uint8_t *data, uint16_t length)
{
  mpu.tx[0] = reg;
  mpu.rx = data;
  mpu.rx_length = length;
  start(1U, 0U);                       /* TC -> repeated start in the ISR */
  return wait_done();
}

bool Mpu6050_Configure(void)
{
  uint8_t id = 0U;
  bool found = read_registers(REG_WHO_AM_I, &id, 1U);
  if (!found)
  {
    bus_recover();
    found = read_registers(REG_WHO_AM_I, &id, 1U);
  }
  /* 0x68 is the MPU-6050; clones sold as GY-521 answer 0x70/0x72/0x98. */
  if (!found || (id == 0x00U) || (id == 0xFFU))
  {
    return false;
  }
  mpu.stats.who_am_i = id;
  if (!write_register(REG_PWR_MGMT_1, 0x80U))        /* device reset */
  {
    return false;
  }
  vTaskDelay(pdMS_TO_TICKS(100U));
  bool ok = write_register(REG_PWR_MGMT_1, 0x01U);   /* wake, gyro X PLL */
  vTaskDelay(pdMS_TO_TICKS(10U));
  ok = ok && write_register(REG_CONFIG, 0x01U) &&    /* DLPF 184 Hz, 1 kHz */
       write_register(REG_SMPLRT_DIV, 0x00U) &&
       write_register(REG_ACCEL_CONFIG, 0x18U) &&    /* +/-16 g */
       write_register(REG_INT_PIN_CFG, 0x00U) &&     /* active high, 50 us */
       write_register(REG_USER_CTRL, 0x04U) &&       /* FIFO reset */
       write_register(REG_FIFO_EN, 0x08U) &&         /* accel only */
       write_register(REG_USER_CTRL, 0x40U) &&       /* FIFO on */
       write_register(REG_INT_ENABLE, 0x01U);        /* data ready */
  return ok;
}

static bool reset_fifo(void)
{
  mpu.stats.fifo_resets++;
  return write_register(REG_USER_CTRL, 0x04U) &&
         write_register(REG_USER_CTRL, 0x40U);
}

bool Mpu6050_ReadFifo(MpuSample *samples, size_t capacity, size_t *count)
{
  static uint8_t raw[MPU_MAX_SAMPLES * SAMPLE_BYTES];
  uint8_t level_raw[2];
  *count = 0U;
  if (!read_registers(REG_FIFO_COUNT_H, level_raw, 2U))
  {
    return false;
  }
  uint32_t level = ((uint32_t)level_raw[0] << 8) | level_raw[1];
  if (level >= FIFO_RESET_LEVEL)
  {
    return reset_fifo();
  }
  size_t n = level / SAMPLE_BYTES;
  if (n > capacity)
  {
    n = capacity;
  }
  if (n > MPU_MAX_SAMPLES)
  {
    n = MPU_MAX_SAMPLES;
  }
  if (n == 0U)
  {
    return true;
  }
  if (!read_registers(REG_FIFO_RW, raw, (uint16_t)(n * SAMPLE_BYTES)))
  {
    (void)reset_fifo();                /* bytes lost: realign on a sample */
    return false;
  }
  for (size_t i = 0U; i < n; ++i)
  {
    const uint8_t *p = &raw[i * SAMPLE_BYTES];
    samples[i].x = (int16_t)(((uint16_t)p[0] << 8) | p[1]);
    samples[i].y = (int16_t)(((uint16_t)p[2] << 8) | p[3]);
    samples[i].z = (int16_t)(((uint16_t)p[4] << 8) | p[5]);
  }
  mpu.stats.samples += n;
  *count = n;
  return true;
}

uint32_t Mpu6050_LastBlockIsrUs(void)
{
  return mpu.block_isr_us;
}

void Mpu6050_GetStats(MpuStats *stats)
{
  taskENTER_CRITICAL();
  *stats = mpu.stats;
  taskEXIT_CRITICAL();
}

/* --------------------------------------------------------------------- ISRs */

void Mpu6050_ExtiIrq(void)
{
  if (__HAL_GPIO_EXTI_GET_IT(INT_PIN) == 0U)
  {
    return;
  }
  __HAL_GPIO_EXTI_CLEAR_IT(INT_PIN);
  mpu.stats.interrupts++;
  if (++mpu.isr_samples < MPU_BLOCK_SAMPLES)
  {
    return;
  }
  mpu.isr_samples = 0U;
  if (mpu.task != NULL)
  {
    BaseType_t higher_priority_woken = pdFALSE;
    mpu.block_isr_us = EcuDiag_NowUs();
    (void)xTaskNotifyFromISR(mpu.task, mpu.notify_bit, eSetBits,
                             &higher_priority_woken);
    portYIELD_FROM_ISR(higher_priority_woken);
  }
}

static void finish_from_isr(bool failed)
{
  BaseType_t higher_priority_woken = pdFALSE;
  I2C3->CR1 = I2C_CR1_PE;              /* IRQs off until the next start */
  if (failed)
  {
    mpu.failed = true;
  }
  (void)xSemaphoreGiveFromISR(mpu.done, &higher_priority_woken);
  portYIELD_FROM_ISR(higher_priority_woken);
}

void Mpu6050_I2cEventIrq(void)
{
  uint32_t isr = I2C3->ISR;
  if ((isr & I2C_ISR_NACKF) != 0U)
  {
    I2C3->ICR = I2C_ICR_NACKCF;        /* STOP follows automatically */
    mpu.failed = true;
  }
  if ((isr & I2C_ISR_RXNE) != 0U)
  {
    uint8_t byte = (uint8_t)I2C3->RXDR;
    if (mpu.rx_index < mpu.rx_length)
    {
      mpu.rx[mpu.rx_index++] = byte;
    }
  }
  if (((isr & I2C_ISR_TXIS) != 0U) && !mpu.failed)
  {
    I2C3->TXDR = (mpu.tx_index < sizeof(mpu.tx)) ? mpu.tx[mpu.tx_index] : 0U;
    mpu.tx_index++;
  }
  if (((isr & I2C_ISR_TC) != 0U) && (mpu.rx_length > 0U))
  {
    I2C3->CR2 = (MPU_ADDRESS << 1) | I2C_CR2_RD_WRN | I2C_CR2_AUTOEND |
                ((uint32_t)mpu.rx_length << I2C_CR2_NBYTES_Pos) |
                I2C_CR2_START;
  }
  if ((isr & I2C_ISR_STOPF) != 0U)
  {
    I2C3->ICR = I2C_ICR_STOPCF;
    I2C3->ISR = I2C_ISR_TXE;           /* flush a byte left by a NACK */
    finish_from_isr(mpu.rx_index < mpu.rx_length);
  }
}

void Mpu6050_I2cErrorIrq(void)
{
  I2C3->ICR = I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
  finish_from_isr(true);
}
