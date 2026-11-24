#ifndef MPU6050_DRIVER_H
#define MPU6050_DRIVER_H

/* EXTRA: GY-521 (MPU-6050) accelerometer on I2C3, own register-level driver.
 *   PC8 I2C3_SCL, PC9 I2C3_SDA (400 kHz, module pull-ups), PC6 INT (EXTI6).
 * PB8/PB9 (the usual Arduino I2C) are avoided: PB8 is BOOT0 and the module
 * pull-up would start the ROM bootloader at reset.
 *
 * The sensor samples at 1 kHz into its FIFO and pulses INT per sample. The
 * ISR only counts and notifies the bound task every MPU_BLOCK_SAMPLES; the
 * transfers are interrupt-driven and the caller blocks with a timeout. All
 * functions below except the IRQ entry points run in that one task. */

#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MPU_BLOCK_SAMPLES   5U      /* 5 ms at 1 kHz */
#define MPU_MAX_SAMPLES     10U     /* per read */
#define MPU_LSB_PER_G       2048.0F /* +/-16 g */

typedef struct
{
  int16_t x;
  int16_t y;
  int16_t z;
} MpuSample;

typedef struct
{
  uint32_t samples;
  uint32_t i2c_errors;
  uint32_t fifo_resets;
  uint32_t interrupts;
  uint8_t who_am_i;
} MpuStats;

bool Mpu6050_Init(void);                 /* pins, I2C3, EXTI, semaphore */
void Mpu6050_BindTask(TaskHandle_t task, uint32_t notify_bit);
bool Mpu6050_Configure(void);            /* probe + registers; blocks */
/* Drains up to `capacity` samples. Returns false on a bus error. */
bool Mpu6050_ReadFifo(MpuSample *samples, size_t capacity, size_t *count);
uint32_t Mpu6050_LastBlockIsrUs(void);   /* TIM2 instant of the last notify */
void Mpu6050_GetStats(MpuStats *stats);

void Mpu6050_ExtiIrq(void);
void Mpu6050_I2cEventIrq(void);
void Mpu6050_I2cErrorIrq(void);

#endif
