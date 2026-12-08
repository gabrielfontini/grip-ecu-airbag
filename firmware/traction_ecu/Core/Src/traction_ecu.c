#include "traction_ecu.h"

#include "can_driver.h"
#include "crash_detect.h"
#include "ecu_diag.h"
#include "hil_protocol.h"
#include "hil_uart_driver.h"
#include "j1939_codec.h"
#include "main.h"
#include "mpu6050_driver.h"
#include "traction_control.h"

#include "FreeRTOS.h"
#include "event_groups.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include "timers.h"

#include <string.h>

#define CAN_RX_QUEUE_LENGTH       32U
#define HIL_PLANT_QUEUE_LENGTH     4U
#define HIL_TX_QUEUE_LENGTH        8U

#define ESTIMATOR_PERIOD_MS        5U
#define CONTROL_PERIOD_MS          5U
#define CAN_TX_PERIOD_MS          10U
#define SAFETY_PERIOD_MS          20U
#define HIL_CTRL_PERIOD_MS        10U
/* M3 (M2 feedback): tHilRx used to block on the stream buffer with a trigger
 * level of 1 byte, so it ran once per received byte (~3 400 jobs/s) while
 * the RTA assumed T = 10 ms. It is now periodic: every 10 ms it drains what
 * the LPUART ISR stored. T is exact, and the 512-byte stream buffer covers
 * the worst gap between two drains (T + R <= 20 ms -> 461 B at 230 400). */
#define HIL_RX_PERIOD_MS          10U
/* Upper bound on the bytes parsed per job, so C stays bounded even if the
 * line were saturated while the task was delayed. */
#define HIL_RX_MAX_BYTES_PER_JOB  HIL_UART_RX_RING_SIZE
/* tDiagnostics runs every 100 ms and sends ONE supervision message per job:
 * the crash status 0x87 (EXTRA) in the even jobs (5 Hz) and 0x82-0x86, 0x88,
 * 0x89 in turn in the odd ones (each every 1.4 s). tHilTx therefore never
 * has more than one 64-byte diagnostic frame ahead of the 10 ms actuator
 * frame (M1 RTA: tHilTx R = 24.4 ms > D with the burst). */
#define DIAGNOSTICS_PERIOD_MS    100U
#define DIAGNOSTICS_SLOTS          7U
#define STATE_MUTEX_TIMEOUT_MS     1U

/* Fallback for bench work without a CAN link: wheel speeds, demand and
 * torque come from the HIL plant frame (0x01) instead of HRW/EEC1, and
 * tCanTx stops transmitting. Build with: make firmware WHEEL_SRC=hil */
#ifndef ECU_WHEEL_SOURCE_HIL
#define ECU_WHEEL_SOURCE_HIL       0
#endif

/* E9 (deliberate deadline miss): make firmware TEST=overrun. From 10 s after
 * boot, every 2 s tTractionCtrl keeps the CPU for 120 ms. It starves tCanTx,
 * so the plant sees the TSC1 late (> 15 ms) and then missing (> 100 ms). */
#ifndef ECU_TEST_OVERRUN
#define ECU_TEST_OVERRUN           0
#endif
#define TEST_OVERRUN_START_MS  10000U
#define TEST_OVERRUN_EVERY_MS   2000U
#define TEST_OVERRUN_BURN_MS     120U

#define WHEEL_DATA_TIMEOUT_MS     50U
#define ENGINE_DATA_TIMEOUT_MS   100U
#define HIL_DATA_TIMEOUT_MS      100U
#define SLIP_HOLD_TIME_MS        150U
#define BUTTON_DEBOUNCE_MS       100U
#define BUS_OFF_HOLD_MS          100U

/* EXTRA (airbag) */
#define CRASH_COMMAND_QUEUE_LENGTH 2U
#define CRASH_INT_TIMEOUT_MS      20U   /* 4 blocks without the INT pin */
#define CRASH_POLL_MS              5U   /* sensor absent or INT not wired */
#define CRASH_PROBE_PERIOD_MS   1000U
#define CRASH_MAX_READ_ERRORS      3U
#define CRASH_ARM_SPEED_MPS     2.78F   /* 10 km/h */
#define CRASH_ARM_HOLD_MS        500U   /* stays armed after a sudden stop */
#define CRASH_REARM_SPEED_MPS   1.0F
#define CRASH_NOTIFY_BLOCK      (1UL << 0)

#define PRIO_CAN_RX     (tskIDLE_PRIORITY + 11U)
#define PRIO_SAFETY     (tskIDLE_PRIORITY + 10U)
#define PRIO_CRASH      (tskIDLE_PRIORITY + 9U)
#define PRIO_ESTIMATOR  (tskIDLE_PRIORITY + 8U)
#define PRIO_CONTROL    (tskIDLE_PRIORITY + 7U)
#define PRIO_CAN_TX     (tskIDLE_PRIORITY + 6U)
#define PRIO_HIL_RX     (tskIDLE_PRIORITY + 5U)
#define PRIO_HIL_CTRL   (tskIDLE_PRIORITY + 4U)
#define PRIO_HIL_TX     (tskIDLE_PRIORITY + 3U)
#define PRIO_DIAG       (tskIDLE_PRIORITY + 1U)

typedef struct
{
  EcuPlantState raw;
  EcuPlantState estimated;
  TickType_t last_wheel_tick;
  TickType_t last_hrw_tick;
  TickType_t last_engine_tick;
  TickType_t last_hil_tick;
  uint32_t wheel_timestamp_us;
  bool wheel_pending_e2e;
  bool hrw_seen;
  bool wheel_valid;
  bool engine_valid;
  bool hil_seen;
} SharedVehicleState;

typedef struct __attribute__((packed))
{
  uint32_t uptime_ms;
  uint32_t system_flags;
  uint32_t free_heap_bytes;
  uint32_t minimum_free_heap_bytes;
  uint32_t can_rx_frames;
  uint32_t can_rx_losses;
  uint32_t can_tx_frames;
  uint32_t can_tx_timeouts;
  uint32_t button_latency_us_max;
  uint16_t control_wcet_us;
  uint16_t estimator_wcet_us;
  uint16_t stack_high_water[ECU_TASK_REPORTED];
  uint16_t hil_message_losses;
  uint16_t hil_uart_dropped_bytes;
  uint16_t hil_uart_tx_timeouts;
} EcuDiagnosticPayload;

_Static_assert(sizeof(EcuDiagnosticPayload) == 64U,
               "HIL diagnostic payload layout changed");

typedef struct __attribute__((packed))
{
  uint16_t wcet_us[ECU_TASK_REPORTED];
  uint16_t release_jitter_us[ECU_TASK_REPORTED];
  uint32_t e2e_latency_us_max;
  uint32_t e2e_latency_us_last;
  uint32_t can_bus_off_events;
  uint32_t can_bus_off_recoveries;
  uint8_t can_tx_error_counter;
  uint8_t can_rx_error_counter;
  uint8_t can_last_error_code;
  uint8_t can_state_flags;
  uint32_t control_activations;
  uint32_t control_deadline_misses;
} EcuTimingPayload;

_Static_assert(sizeof(EcuTimingPayload) == 64U,
               "HIL timing payload layout changed");

/* FreeRTOS run-time statistics (TIM2, 1 MHz) over the last diagnostics
 * window, in per mille of CPU time. */
/* 0x85: measured execution and response times (M2). */
typedef struct __attribute__((packed))
{
  uint16_t exec_max_01us[ECU_TASK_REPORTED];   /* C max, 0.1 us, preemption excluded */
  uint16_t exec_avg_01us[ECU_TASK_REPORTED];   /* C mean, 0.1 us */
  uint16_t response_max_us[ECU_TASK_REPORTED]; /* R max from release, us */
  uint16_t scheduler_lock_max_01us;         /* M2: uxTaskGetSystemState; 0 since M3 */
  uint16_t button_edges;                    /* B1 ISR notifications (with bounce) */
  uint16_t button_accepted;                 /* after the 100 ms debounce */
} EcuExecPayload;

_Static_assert(sizeof(EcuExecPayload) == 60U,
               "HIL exec payload layout changed");

/* 0x86: sample counts and state_mutex blocking (M2). */
typedef struct __attribute__((packed))
{
  uint32_t activations[ECU_TASK_REPORTED];
  uint16_t mutex_hold_max_01us[ECU_TASK_REPORTED]; /* longest critical section */
  uint8_t mutex_wait_max_us[ECU_TASK_REPORTED];    /* longest wait to take it */
  uint8_t mutex_timeouts;
} EcuCountersPayload;

_Static_assert(sizeof(EcuCountersPayload) == 64U,
               "HIL counters payload layout changed");

/* 0x89: ISR execution times (DWT, M3) and build identification. */
typedef struct __attribute__((packed))
{
  uint16_t isr_max_01us[ECU_ISR_REPORTED];  /* longest handler, 0.1 us */
  uint32_t isr_count[ECU_ISR_REPORTED];     /* handler entries */
  uint16_t hil_rx_bytes_max;             /* most bytes drained by one tHilRx job */
  uint32_t hil_rx_frames_ok;             /* tHilRx parser: valid frames */
  uint16_t hil_rx_crc_errors;            /* tHilRx parser: CRC rejected */
  uint16_t hil_rx_header_errors;         /* tHilRx parser: bad version/length */
  uint8_t build_flags;                   /* bit0 optimised (-O1+), bit1 TEST=overrun,
                                            bit2 WHEEL_SRC=hil */
  uint8_t reserved;
} EcuIsrPayload;

_Static_assert(sizeof(EcuIsrPayload) == 42U,
               "HIL ISR payload layout changed");

typedef struct __attribute__((packed))
{
  uint32_t window_us;
  uint16_t task_permille[ECU_TASK_REPORTED];
  uint16_t idle_permille;
  uint16_t timer_task_permille;
  uint16_t other_permille;
  uint16_t kernel_task_count;
} EcuRuntimePayload;

_Static_assert(sizeof(EcuRuntimePayload) == 30U,
               "HIL runtime payload layout changed");

/* EXTRA 0x87: airbag status (5 Hz and at once when an airbag deploys). */
typedef struct __attribute__((packed))
{
  uint8_t sensor_state;      /* CrashSensorState */
  uint8_t who_am_i;
  uint8_t flags;             /* CRASH_FLAG_* */
  uint8_t deployed_mask;     /* AIRBAG_* */
  uint8_t directions;        /* CRASH_DIR_* of the deployment */
  uint8_t reserved;
  int16_t accel_mg[3];       /* last raw sample */
  uint16_t window_peak_cg;   /* |axy| max since the previous 0x87, 0.01 g */
  uint16_t event_peak_cg;    /* last event */
  int16_t event_dvx_mmps;
  int16_t event_dvy_mmps;
  uint16_t event_ms;         /* event start -> decision (samples at 1 kHz) */
  uint16_t deploy_latency_us;/* INT ISR of the block -> outputs written */
  uint16_t rejected_events;  /* below the deploy conditions */
  uint16_t unarmed_events;   /* above them, but the car was not armed */
  uint16_t deployments;
  uint16_t i2c_errors;
  uint16_t fifo_resets;
  uint32_t samples;
} EcuCrashPayload;

_Static_assert(sizeof(EcuCrashPayload) == 38U,
               "HIL crash payload layout changed");

/* EXTRA 0x88: what 0x82-0x86 report for the other tasks. */
typedef struct __attribute__((packed))
{
  uint32_t activations;
  uint16_t span_max_us;
  uint16_t exec_max_01us;
  uint16_t exec_avg_01us;
  uint16_t response_max_us;
  uint16_t stack_high_water;
  uint16_t cpu_permille;
  uint16_t mutex_hold_max_01us;
  uint16_t mutex_wait_max_us;
  uint16_t gy521_isr_max_01us;   /* EXTI9_5 (PC6), exclusive C */
  uint16_t i2c3_isr_max_01us;    /* I2C3 EV/ER, exclusive C */
  uint32_t gy521_isr_count;      /* INT pulses seen (1 kHz) */
} EcuCrashTaskPayload;

_Static_assert(sizeof(EcuCrashTaskPayload) == 28U,
               "HIL crash task payload layout changed");

typedef enum
{
  CRASH_SENSOR_ABSENT = 0,
  CRASH_SENSOR_OK,
  CRASH_SENSOR_NO_INT        /* answers on I2C, but PC6 never pulses */
} CrashSensorState;

enum
{
  CRASH_FLAG_ARMED = (1U << 0),
  CRASH_FLAG_DEPLOYED = (1U << 1),
  CRASH_FLAG_TEST_PULSE = (1U << 2), /* deployment came from the 0x02 pulse */
  CRASH_FLAG_IN_EVENT = (1U << 3)
};

/* 0x02 (PC -> ECU): bench test pulse or rearm. */
typedef struct __attribute__((packed))
{
  uint8_t kind;              /* 1 = test pulse, 2 = rearm */
  uint8_t duration_ms;
  int16_t ax_cg;             /* half-sine peak, 0.01 g */
  int16_t ay_cg;
} CrashCommand;

enum
{
  CRASH_CMD_TEST_PULSE = 1U,
  CRASH_CMD_REARM = 2U
};

typedef struct
{
  CrashDetector detector;
  EcuCrashPayload status;    /* tCrash writes, tDiagnostics copies (critical) */
  bool sensor_present;
  uint32_t read_errors;
  TickType_t last_probe;
  bool probed;
  TickType_t last_armed;
  bool ever_armed;
  bool armed;
  float speed_mps;
  bool speed_valid;
  uint32_t block_isr_us;
  CrashCommand pulse;
  uint32_t pulse_sample;
  bool pulse_active;
  bool pulse_in_event;
} CrashContext;

#define RUNTIME_SLOTS (ECU_TASK_COUNT + 3U)   /* + idle, timer, other */
#define RUNTIME_STATUS_CAPACITY (ECU_TASK_COUNT + 6U)

typedef struct
{
  QueueHandle_t can_rx_queue;
  QueueHandle_t control_mailbox;
  QueueHandle_t hil_control_mailbox;
  QueueHandle_t hil_plant_queue;
  QueueHandle_t hil_tx_queue;
  QueueHandle_t crash_command_queue;
  SemaphoreHandle_t state_mutex;
  EventGroupHandle_t events;
  TimerHandle_t slip_hold_timer;

  TaskHandle_t tasks[ECU_TASK_COUNT];
  SharedVehicleState vehicle;
  EcuControlOutput last_control;
  TractionController controller;
  volatile uint32_t button_isr_timestamp_us;
  volatile uint32_t button_edges;
  uint32_t button_accepted;
  uint32_t button_latency_us_max;
  uint32_t lock_wait_cycles[ECU_TASK_COUNT];
  uint32_t lock_taken_cycles[ECU_TASK_COUNT];
  uint32_t mutex_timeouts;
  uint32_t e2e_latency_us_max;
  uint32_t e2e_latency_us_last;
  uint32_t control_deadline_misses;
  uint32_t hil_message_losses;
  uint32_t hil_rx_bytes_max;
  uint32_t hil_rx_frames_ok;
  uint32_t hil_rx_crc_errors;
  uint32_t hil_rx_header_errors;
  uint32_t hil_sequence;
  volatile EcuPanicReason panic_reason;
} TractionEcuContext;

static TractionEcuContext ecu;
static CrashContext crash;
static uint16_t crash_cpu_permille;

static void CanRxTask(void *argument);
static void EstimatorTask(void *argument);
static void ControlTask(void *argument);
static void CanTxTask(void *argument);
static void SafetyTask(void *argument);
static void DiagnosticsTask(void *argument);
static void HilRxTask(void *argument);
static void HilControlTask(void *argument);
static void HilTxTask(void *argument);
static void CrashTask(void *argument);
static void SlipHoldTimerCallback(TimerHandle_t timer);
static void build_runtime_payload(EcuRuntimePayload *payload);
static void send_crash(void);
static void Airbag_Init(void);

static uint16_t sat16(uint32_t value)
{
  return (value > 0xFFFFU) ? 0xFFFFU : (uint16_t)value;
}

/* Cycles -> 0.1 us, saturated. */
static uint16_t cycles_to_01us(uint32_t cycles)
{
  return sat16((uint32_t)(((uint64_t)cycles * 10U) /
                          (SystemCoreClock / 1000000U)));
}

/* state_mutex with instrumentation: wait to obtain it and time held (DWT).
 * Each task only touches its own slot, so no extra locking is needed. */
static bool state_lock(EcuTaskId task)
{
  uint32_t t0 = EcuDiag_CycleNow();
  bool ok = xSemaphoreTake(ecu.state_mutex,
                           pdMS_TO_TICKS(STATE_MUTEX_TIMEOUT_MS)) == pdPASS;
  uint32_t t1 = EcuDiag_CycleNow();
  ecu.lock_wait_cycles[task] = t1 - t0;
  ecu.lock_taken_cycles[task] = t1;
  if (!ok)
  {
    ecu.mutex_timeouts++;
    EcuDiag_RecordMutex(task, t1 - t0, 0U);
  }
  return ok;
}

static void state_unlock(EcuTaskId task)
{
  uint32_t hold = EcuDiag_CycleNow() - ecu.lock_taken_cycles[task];
  xSemaphoreGive(ecu.state_mutex);
  EcuDiag_RecordMutex(task, ecu.lock_wait_cycles[task], hold);
}

static bool create_task(TaskFunction_t entry, const char *name,
                        uint16_t stack_words, UBaseType_t priority,
                        EcuTaskId id)
{
  return xTaskCreate(entry, name, stack_words, NULL, priority,
                     &ecu.tasks[id]) == pdPASS;
}

static void queue_hil_message(const HilMessage *message)
{
  if (xQueueSend(ecu.hil_tx_queue, message, 0U) != pdPASS)
  {
    HilMessage discarded;
    (void)xQueueReceive(ecu.hil_tx_queue, &discarded, 0U);
    (void)xQueueSend(ecu.hil_tx_queue, message, 0U);
    ecu.hil_message_losses++;
  }
}

bool TractionEcu_Create(FDCAN_HandleTypeDef *can_handle)
{
  memset(&ecu, 0, sizeof(ecu));
  EcuDiag_InitCycleCounter();

  ecu.can_rx_queue = xQueueCreate(CAN_RX_QUEUE_LENGTH, sizeof(EcuCanFrame));
  ecu.control_mailbox = xQueueCreate(1U, sizeof(EcuControlOutput));
  ecu.hil_control_mailbox = xQueueCreate(1U, sizeof(EcuControlOutput));
  ecu.hil_plant_queue = xQueueCreate(HIL_PLANT_QUEUE_LENGTH, sizeof(EcuPlantState));
  ecu.hil_tx_queue = xQueueCreate(HIL_TX_QUEUE_LENGTH, sizeof(HilMessage));
  ecu.crash_command_queue = xQueueCreate(CRASH_COMMAND_QUEUE_LENGTH,
                                         sizeof(CrashCommand));
  ecu.state_mutex = xSemaphoreCreateMutex();
  ecu.events = xEventGroupCreate();
  ecu.slip_hold_timer = xTimerCreate("tmSlipHold",
                                     pdMS_TO_TICKS(SLIP_HOLD_TIME_MS),
                                     pdFALSE, NULL,
                                     SlipHoldTimerCallback);

  if ((ecu.can_rx_queue == NULL) || (ecu.control_mailbox == NULL) ||
      (ecu.hil_control_mailbox == NULL) || (ecu.hil_plant_queue == NULL) ||
      (ecu.hil_tx_queue == NULL) || (ecu.crash_command_queue == NULL) ||
      (ecu.state_mutex == NULL) || (ecu.events == NULL) ||
      (ecu.slip_hold_timer == NULL))
  {
    ecu.panic_reason = ECU_PANIC_OBJECT_CREATE;
    return false;
  }

  TractionControl_Init(&ecu.controller, NULL);
  ecu.vehicle.raw.driver_demand_pct = 100.0F;
  ecu.vehicle.estimated.driver_demand_pct = 100.0F;
  ecu.vehicle.raw.road_friction = 1.0F;
  ecu.last_control.failsafe_active = true;
  ecu.last_control.intervention_active = true;

  bool tasks_ok =
      create_task(CanRxTask, "tCanRx", 192U, PRIO_CAN_RX, ECU_TASK_CAN_RX) &&
      create_task(EstimatorTask, "tEstimator", 192U, PRIO_ESTIMATOR, ECU_TASK_ESTIMATOR) &&
      create_task(ControlTask, "tTractionCtrl", 256U, PRIO_CONTROL, ECU_TASK_CONTROL) &&
      create_task(CanTxTask, "tCanTx", 192U, PRIO_CAN_TX, ECU_TASK_CAN_TX) &&
      create_task(SafetyTask, "tSafety", 192U, PRIO_SAFETY, ECU_TASK_SAFETY) &&
      create_task(DiagnosticsTask, "tDiagnostics", 256U, PRIO_DIAG, ECU_TASK_DIAGNOSTICS) &&
      create_task(HilRxTask, "tHilRx", 256U, PRIO_HIL_RX, ECU_TASK_HIL_RX) &&
      create_task(HilControlTask, "tHilCtrl", 192U, PRIO_HIL_CTRL, ECU_TASK_HIL_CTRL) &&
      create_task(HilTxTask, "tHilTx", 192U, PRIO_HIL_TX, ECU_TASK_HIL_TX) &&
      create_task(CrashTask, "tCrash", 256U, PRIO_CRASH, ECU_TASK_CRASH);

  Airbag_Init();
  if (!tasks_ok || !Mpu6050_Init() || !CanDriver_Init(can_handle, ecu.can_rx_queue, ecu.events))
  {
    ecu.panic_reason = ECU_PANIC_OBJECT_CREATE;
    return false;
  }
  for (uint32_t i = 0U; i < ECU_TASK_COUNT; ++i)
  {
    EcuDiag_RegisterTask((EcuTaskId)i, ecu.tasks[i]);
  }

  Mpu6050_BindTask(ecu.tasks[ECU_TASK_CRASH], CRASH_NOTIFY_BLOCK);
  CanDriver_BindTasks(ecu.tasks[ECU_TASK_CAN_TX], ecu.tasks[ECU_TASK_SAFETY]);
  return true;
}

bool TractionEcu_Start(UART_HandleTypeDef *hil_uart_handle)
{
  if (!HilUart_Init(hil_uart_handle))
  {
    ecu.panic_reason = ECU_PANIC_UART_INIT;
    return false;
  }
  HilUart_BindTxTask(ecu.tasks[ECU_TASK_HIL_TX]);

  if (!CanDriver_Start())
  {
    ecu.panic_reason = ECU_PANIC_CAN_INIT;
    return false;
  }
  if (!HilUart_Start())
  {
    ecu.panic_reason = ECU_PANIC_UART_INIT;
    return false;
  }
  return true;
}

static void CanRxTask(void *argument)
{
  (void)argument;
  EcuCanFrame frame;
  for (;;)
  {
    if (xQueueReceive(ecu.can_rx_queue, &frame, portMAX_DELAY) == pdPASS)
    {
      uint32_t start = EcuDiag_Begin(ECU_TASK_CAN_RX);
      /* Released by the FDCAN ISR that queued the frame. */
      EcuDiag_SetReleaseUs(ECU_TASK_CAN_RX, frame.timestamp_us);
      J1939WheelSpeed wheel;
      J1939EngineState engine;
      bool is_hrw = J1939_DecodeHrw(&frame, &wheel);
      bool is_ebc2 = !is_hrw && J1939_DecodeEbc2(&frame, &wheel);
#if ECU_WHEEL_SOURCE_HIL
      is_hrw = false;     /* wheel speeds come from the HIL plant frame */
      is_ebc2 = false;
#endif
      if (is_hrw || is_ebc2)
      {
        if (state_lock(ECU_TASK_CAN_RX))
        {
          TickType_t now = xTaskGetTickCount();
          /* EBC2 relative speeds saturate at +/-7.8 km/h, so it only feeds
           * the controller as a fallback while HRW is missing. */
          bool hrw_fresh = ecu.vehicle.hrw_seen &&
                           ((now - ecu.vehicle.last_hrw_tick) <=
                            pdMS_TO_TICKS(WHEEL_DATA_TIMEOUT_MS));
          if (is_hrw || !hrw_fresh)
          {
            ecu.vehicle.raw.vehicle_speed_mps = wheel.reference_speed_mps;
            ecu.vehicle.raw.driven_wheel_speed_mps = wheel.driven_wheel_speed_mps;
            ecu.vehicle.last_wheel_tick = now;
            ecu.vehicle.wheel_timestamp_us = frame.timestamp_us;
            ecu.vehicle.wheel_pending_e2e = true;
            ecu.vehicle.wheel_valid = true;
            ecu.vehicle.raw.sequence++;
          }
          if (is_hrw)
          {
            ecu.vehicle.last_hrw_tick = now;
            ecu.vehicle.hrw_seen = true;
          }
          state_unlock(ECU_TASK_CAN_RX);
        }
        xEventGroupSetBits(ecu.events, ECU_EVT_CAN_ONLINE);
      }
      else if (!ECU_WHEEL_SOURCE_HIL && J1939_DecodeEec1(&frame, &engine))
      {
        if (state_lock(ECU_TASK_CAN_RX))
        {
          ecu.vehicle.raw.driver_demand_pct = engine.driver_demand_pct;
          ecu.vehicle.raw.engine_torque_pct = engine.actual_torque_pct;
          ecu.vehicle.last_engine_tick = xTaskGetTickCount();
          ecu.vehicle.engine_valid = true;
          state_unlock(ECU_TASK_CAN_RX);
        }
      }
      EcuDiag_RecordExecution(ECU_TASK_CAN_RX, start);
    }
  }
}

static void EstimatorTask(void *argument)
{
  (void)argument;
  TickType_t last_release = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(ESTIMATOR_PERIOD_MS);
  for (;;)
  {
    vTaskDelayUntil(&last_release, period);
    EcuDiag_RecordRelease(ECU_TASK_ESTIMATOR, ESTIMATOR_PERIOD_MS * 1000U,
                          last_release);
    uint32_t start = EcuDiag_Begin(ECU_TASK_ESTIMATOR);

    if (state_lock(ECU_TASK_ESTIMATOR))
    {
      const float alpha = 0.35F;
      ecu.vehicle.estimated.vehicle_speed_mps += alpha *
          (ecu.vehicle.raw.vehicle_speed_mps - ecu.vehicle.estimated.vehicle_speed_mps);
      ecu.vehicle.estimated.driven_wheel_speed_mps += alpha *
          (ecu.vehicle.raw.driven_wheel_speed_mps -
           ecu.vehicle.estimated.driven_wheel_speed_mps);
      ecu.vehicle.estimated.driver_demand_pct = ecu.vehicle.raw.driver_demand_pct;
      ecu.vehicle.estimated.engine_torque_pct = ecu.vehicle.raw.engine_torque_pct;
      ecu.vehicle.estimated.road_friction = ecu.vehicle.raw.road_friction;
      ecu.vehicle.estimated.flags = ecu.vehicle.raw.flags;
      ecu.vehicle.estimated.sequence = ecu.vehicle.raw.sequence;
      state_unlock(ECU_TASK_ESTIMATOR);
    }
    EcuDiag_RecordExecution(ECU_TASK_ESTIMATOR, start);
  }
}

static void ControlTask(void *argument)
{
  (void)argument;
  TickType_t last_release = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(CONTROL_PERIOD_MS);
  for (;;)
  {
    vTaskDelayUntil(&last_release, period);
    EcuDiag_RecordRelease(ECU_TASK_CONTROL, CONTROL_PERIOD_MS * 1000U,
                          last_release);
    uint32_t start = EcuDiag_Begin(ECU_TASK_CONTROL);
    uint32_t release_us = EcuDiag_NowUs();
    HAL_GPIO_WritePin(TRACE_CTRL_GPIO_Port, TRACE_CTRL_Pin, GPIO_PIN_SET);

    EcuPlantState state = {0};
    bool wheel_valid = false;
    bool measure_e2e = false;
    uint32_t wheel_timestamp_us = 0U;
    TickType_t wheel_tick = 0U;
    if (state_lock(ECU_TASK_CONTROL))
    {
      state = ecu.vehicle.estimated;
      wheel_valid = ecu.vehicle.wheel_valid;
      wheel_tick = ecu.vehicle.last_wheel_tick;
      measure_e2e = ecu.vehicle.wheel_pending_e2e;
      wheel_timestamp_us = ecu.vehicle.wheel_timestamp_us;
      ecu.vehicle.wheel_pending_e2e = false;
      state_unlock(ECU_TASK_CONTROL);
    }

    EventBits_t bits = xEventGroupGetBits(ecu.events);
    TickType_t wheel_age = xTaskGetTickCount() - wheel_tick;
    TractionControlInput input = {
      .vehicle_speed_mps = state.vehicle_speed_mps,
      .driven_wheel_speed_mps = state.driven_wheel_speed_mps,
      .driver_demand_pct = state.driver_demand_pct,
      .data_valid = wheel_valid &&
                    (wheel_age <= pdMS_TO_TICKS(WHEEL_DATA_TIMEOUT_MS)),
      .force_failsafe = (bits & (ECU_EVT_MANUAL_INHIBIT |
                                 ECU_EVT_CAN_BUS_OFF |
                                 ECU_EVT_CRASH)) != 0U,
      .hold_intervention = (bits & ECU_EVT_SLIP_HOLD) != 0U
    };

    TractionControl_Step(&ecu.controller, &input,
                         (float)CONTROL_PERIOD_MS / 1000.0F,
                         &ecu.last_control);
    ecu.last_control.input_sequence = state.sequence;

    if (ecu.last_control.slip_ratio >= ecu.controller.config.slip_engage)
    {
      xEventGroupSetBits(ecu.events, ECU_EVT_SLIP_HOLD);
      (void)xTimerReset(ecu.slip_hold_timer, 0U);
    }
    if (ecu.last_control.intervention_active)
    {
      xEventGroupSetBits(ecu.events, ECU_EVT_TC_ACTIVE);
    }
    else
    {
      xEventGroupClearBits(ecu.events, ECU_EVT_TC_ACTIVE);
    }

#if ECU_TEST_OVERRUN
    {
      /* Deliberate fault for E9 only (never in the normal build). */
      uint32_t uptime_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
      if ((uptime_ms >= TEST_OVERRUN_START_MS) &&
          ((uptime_ms % TEST_OVERRUN_EVERY_MS) < CONTROL_PERIOD_MS))
      {
        uint32_t burn_start = EcuDiag_CycleNow();
        while ((EcuDiag_CycleNow() - burn_start) <
               (SystemCoreClock / 1000U) * TEST_OVERRUN_BURN_MS)
        {
        }
      }
    }
#endif
    (void)xQueueOverwrite(ecu.control_mailbox, &ecu.last_control);
    (void)xQueueOverwrite(ecu.hil_control_mailbox, &ecu.last_control);
    HAL_GPIO_WritePin(TRACE_E2E_GPIO_Port, TRACE_E2E_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(TRACE_CTRL_GPIO_Port, TRACE_CTRL_Pin, GPIO_PIN_RESET);

    uint32_t done_us = EcuDiag_NowUs();
    if (measure_e2e)
    {
      /* Wheel-speed frame timestamped in the FDCAN ISR -> command ready. */
      ecu.e2e_latency_us_last = done_us - wheel_timestamp_us;
      if (ecu.e2e_latency_us_last > ecu.e2e_latency_us_max)
      {
        ecu.e2e_latency_us_max = ecu.e2e_latency_us_last;
      }
    }
    if ((done_us - release_us) > (CONTROL_PERIOD_MS * 1000U))
    {
      ecu.control_deadline_misses++;
    }
    EcuDiag_RecordExecution(ECU_TASK_CONTROL, start);
  }
}

static void CanTxTask(void *argument)
{
  (void)argument;
  TickType_t last_release = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(CAN_TX_PERIOD_MS);
  uint32_t status_divider = 0U;
  EcuControlOutput control = {
    .torque_limit_pct = 0.0F,
    .intervention_active = true,
    .failsafe_active = true
  };

  for (;;)
  {
    vTaskDelayUntil(&last_release, period);
    EcuDiag_RecordRelease(ECU_TASK_CAN_TX, CAN_TX_PERIOD_MS * 1000U,
                          last_release);
    uint32_t start = EcuDiag_Begin(ECU_TASK_CAN_TX);
    (void)xQueuePeek(ecu.control_mailbox, &control, 0U);

    EcuCanFrame frame;
    bool enable = control.intervention_active || control.failsafe_active;
    J1939_EncodeTsc1(control.torque_limit_pct, enable, &frame);
#if !ECU_WHEEL_SOURCE_HIL
    (void)CanDriver_Send(&frame, pdMS_TO_TICKS(2U));
#endif

    if (++status_divider >= 10U)
    {
      status_divider = 0U;
      J1939_EncodeTractionStatus(&control,
                                 xEventGroupGetBits(ecu.events), &frame);
#if !ECU_WHEEL_SOURCE_HIL
      (void)CanDriver_Send(&frame, pdMS_TO_TICKS(2U));
#endif
    }
    EcuDiag_RecordExecution(ECU_TASK_CAN_TX, start);
  }
}

static void SafetyTask(void *argument)
{
  (void)argument;
  TickType_t last_button_tick = 0U;
  for (;;)
  {
    uint32_t notifications = 0U;
    (void)xTaskNotifyWait(0U, UINT32_MAX, &notifications,
                          pdMS_TO_TICKS(SAFETY_PERIOD_MS));
    uint32_t start = EcuDiag_Begin(ECU_TASK_SAFETY);
    TickType_t now = xTaskGetTickCount();

    if ((notifications & ECU_NOTIFY_BUTTON) != 0U)
    {
      /* Response time of the sporadic B1 event: from the EXTI ISR. */
      EcuDiag_SetReleaseUs(ECU_TASK_SAFETY, ecu.button_isr_timestamp_us);
      if ((now - last_button_tick) >= pdMS_TO_TICKS(BUTTON_DEBOUNCE_MS))
      {
        last_button_tick = now;
        ecu.button_accepted++;
        EventBits_t bits = xEventGroupGetBits(ecu.events);
        if ((bits & ECU_EVT_MANUAL_INHIBIT) != 0U)
        {
          xEventGroupClearBits(ecu.events, ECU_EVT_MANUAL_INHIBIT);
        }
        else
        {
          xEventGroupSetBits(ecu.events, ECU_EVT_MANUAL_INHIBIT);
        }
        uint32_t latency = EcuDiag_NowUs() - ecu.button_isr_timestamp_us;
        if (latency > ecu.button_latency_us_max)
        {
          ecu.button_latency_us_max = latency;
        }
      }
    }

    bool wheel_stale;
    if (state_lock(ECU_TASK_SAFETY))
    {
      wheel_stale = !ecu.vehicle.wheel_valid ||
                    ((now - ecu.vehicle.last_wheel_tick) >
                     pdMS_TO_TICKS(WHEEL_DATA_TIMEOUT_MS));
      if (ecu.vehicle.engine_valid &&
          ((now - ecu.vehicle.last_engine_tick) >
           pdMS_TO_TICKS(ENGINE_DATA_TIMEOUT_MS)))
      {
        ecu.vehicle.engine_valid = false;
      }
      if (ecu.vehicle.hil_seen &&
          ((now - ecu.vehicle.last_hil_tick) >
           pdMS_TO_TICKS(HIL_DATA_TIMEOUT_MS)))
      {
        xEventGroupClearBits(ecu.events, ECU_EVT_HIL_ONLINE);
      }
      state_unlock(ECU_TASK_SAFETY);
    }
    else
    {
      wheel_stale = true;
    }

    /* Bus-off: torque stays at the safe 0% (force_failsafe) until the
     * controller has been held off-bus and has rejoined error-active. */
    (void)CanDriver_ServiceBusOff(pdMS_TO_TICKS(BUS_OFF_HOLD_MS));

    if (wheel_stale)
    {
      xEventGroupSetBits(ecu.events, ECU_EVT_SENSOR_STALE);
    }
    else
    {
      xEventGroupClearBits(ecu.events, ECU_EVT_SENSOR_STALE);
    }
    EcuDiag_RecordExecution(ECU_TASK_SAFETY, start);
  }
}

static void send_diagnostics(const EcuTaskMetric *metrics)
{
  CanDriverStats can_stats;
  CanDriver_GetStats(&can_stats);
  HilUartStats uart_stats;
  HilUart_GetStats(&uart_stats);

  EcuDiagnosticPayload payload = {0};
  payload.uptime_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
  payload.system_flags = xEventGroupGetBits(ecu.events);
  payload.free_heap_bytes = xPortGetFreeHeapSize();
  payload.minimum_free_heap_bytes = xPortGetMinimumEverFreeHeapSize();
  payload.can_rx_frames = can_stats.rx_frames;
  payload.can_rx_losses = can_stats.rx_queue_overruns +
                          can_stats.rx_hardware_losses;
  payload.can_tx_frames = can_stats.tx_frames;
  payload.can_tx_timeouts = can_stats.tx_timeouts;
  payload.button_latency_us_max = ecu.button_latency_us_max;
  payload.control_wcet_us =
      sat16(EcuDiag_CyclesToUs(metrics[ECU_TASK_CONTROL].wcet_cycles));
  payload.estimator_wcet_us =
      sat16(EcuDiag_CyclesToUs(metrics[ECU_TASK_ESTIMATOR].wcet_cycles));
  for (uint32_t i = 0U; i < ECU_TASK_REPORTED; ++i)
  {
    payload.stack_high_water[i] = sat16(metrics[i].stack_high_water_words);
  }
  payload.hil_message_losses = sat16(ecu.hil_message_losses);
  payload.hil_uart_dropped_bytes = sat16(uart_stats.rx_dropped_bytes);
  payload.hil_uart_tx_timeouts = sat16(uart_stats.tx_timeouts);

  HilMessage message = {
    .type = HIL_MSG_DIAGNOSTICS,
    .sequence = (uint8_t)(ecu.hil_sequence++ & 0xFFU),
    .length = sizeof(payload)
  };
  memcpy(message.payload, &payload, sizeof(payload));
  queue_hil_message(&message);
}

static void send_timing(const EcuTaskMetric *metrics)
{
  CanDriverStats can_stats;
  CanDriver_GetStats(&can_stats);
  CanDriverBusState bus;
  CanDriver_GetBusState(&bus);

  EcuTimingPayload timing = {0};
  for (uint32_t i = 0U; i < ECU_TASK_REPORTED; ++i)
  {
    timing.wcet_us[i] = sat16(EcuDiag_CyclesToUs(metrics[i].wcet_cycles));
    timing.release_jitter_us[i] = sat16(metrics[i].max_release_jitter_us);
  }
  timing.e2e_latency_us_max = ecu.e2e_latency_us_max;
  timing.e2e_latency_us_last = ecu.e2e_latency_us_last;
  timing.can_bus_off_events = can_stats.bus_off_events;
  timing.can_bus_off_recoveries = can_stats.bus_off_recoveries;
  timing.can_tx_error_counter = bus.tx_error_counter;
  timing.can_rx_error_counter = bus.rx_error_counter;
  timing.can_last_error_code = bus.last_error_code;
  timing.can_state_flags = (uint8_t)((bus.error_passive ? 0x01U : 0x00U) |
                                     (bus.bus_off ? 0x02U : 0x00U));
  timing.control_activations = metrics[ECU_TASK_CONTROL].activations;
  timing.control_deadline_misses = ecu.control_deadline_misses;

  HilMessage message = {
    .type = HIL_MSG_TIMING,
    .sequence = (uint8_t)(ecu.hil_sequence++ & 0xFFU),
    .length = sizeof(timing)
  };
  memcpy(message.payload, &timing, sizeof(timing));
  queue_hil_message(&message);
}

static void send_runtime(void)
{
  EcuRuntimePayload runtime;
  build_runtime_payload(&runtime);
  HilMessage message = {
    .type = HIL_MSG_RUNTIME,
    .sequence = (uint8_t)(ecu.hil_sequence++ & 0xFFU),
    .length = sizeof(runtime)
  };
  memcpy(message.payload, &runtime, sizeof(runtime));
  queue_hil_message(&message);
}

static void send_exec(const EcuTaskMetric *metrics)
{
  EcuExecPayload exec = {0};
  for (uint32_t i = 0U; i < ECU_TASK_REPORTED; ++i)
  {
    uint32_t mean = (metrics[i].activations == 0U) ? 0U :
        (uint32_t)(metrics[i].exec_sum_cycles / metrics[i].activations);
    exec.exec_max_01us[i] = cycles_to_01us(metrics[i].exec_max_cycles);
    exec.exec_avg_01us[i] = cycles_to_01us(mean);
    exec.response_max_us[i] = sat16(metrics[i].response_max_us);
  }
  exec.scheduler_lock_max_01us =
      cycles_to_01us(EcuDiag_SchedulerLockMaxCycles());
  exec.button_edges = sat16(ecu.button_edges);
  exec.button_accepted = sat16(ecu.button_accepted);

  HilMessage message = {
    .type = HIL_MSG_EXEC,
    .sequence = (uint8_t)(ecu.hil_sequence++ & 0xFFU),
    .length = sizeof(exec)
  };
  memcpy(message.payload, &exec, sizeof(exec));
  queue_hil_message(&message);
}

static void send_counters(const EcuTaskMetric *metrics)
{
  EcuCountersPayload counters = {0};
  for (uint32_t i = 0U; i < ECU_TASK_REPORTED; ++i)
  {
    uint32_t wait_us = EcuDiag_CyclesToUs(metrics[i].mutex_wait_max_cycles);
    counters.activations[i] = metrics[i].activations;
    counters.mutex_hold_max_01us[i] =
        cycles_to_01us(metrics[i].mutex_hold_max_cycles);
    counters.mutex_wait_max_us[i] = (wait_us > 0xFFU) ? 0xFFU : (uint8_t)wait_us;
  }
  counters.mutex_timeouts =
      (ecu.mutex_timeouts > 0xFFU) ? 0xFFU : (uint8_t)ecu.mutex_timeouts;

  HilMessage message = {
    .type = HIL_MSG_EXEC_COUNTERS,
    .sequence = (uint8_t)(ecu.hil_sequence++ & 0xFFU),
    .length = sizeof(counters)
  };
  memcpy(message.payload, &counters, sizeof(counters));
  queue_hil_message(&message);
}

static void send_isr_timing(void)
{
  static EcuIsrMetric isr[ECU_ISR_COUNT];
  EcuDiag_CopyIsrMetrics(isr);
  EcuIsrPayload payload = {0};
  for (uint32_t i = 0U; i < ECU_ISR_REPORTED; ++i)
  {
    payload.isr_max_01us[i] = cycles_to_01us(isr[i].max_cycles);
    payload.isr_count[i] = isr[i].count;
  }
  payload.hil_rx_bytes_max = sat16(ecu.hil_rx_bytes_max);
  payload.hil_rx_frames_ok = ecu.hil_rx_frames_ok;
  payload.hil_rx_crc_errors = sat16(ecu.hil_rx_crc_errors);
  payload.hil_rx_header_errors = sat16(ecu.hil_rx_header_errors);
#if defined(__OPTIMIZE__)
  payload.build_flags |= 0x01U;
#endif
#if ECU_TEST_OVERRUN
  payload.build_flags |= 0x02U;
#endif
#if ECU_WHEEL_SOURCE_HIL
  payload.build_flags |= 0x04U;
#endif

  HilMessage message = {
    .type = HIL_MSG_ISR_TIMING,
    .sequence = (uint8_t)(ecu.hil_sequence++ & 0xFFU),
    .length = sizeof(payload)
  };
  memcpy(message.payload, &payload, sizeof(payload));
  queue_hil_message(&message);
}

/* EXTRA 0x87: called by tDiagnostics (5 Hz) and by tCrash on deployment. */
static void send_crash(void)
{
  MpuStats stats;
  Mpu6050_GetStats(&stats);

  EcuCrashPayload payload;
  taskENTER_CRITICAL();
  payload = crash.status;
  crash.status.window_peak_cg = 0U;
  taskEXIT_CRITICAL();
  payload.who_am_i = stats.who_am_i;
  payload.i2c_errors = sat16(stats.i2c_errors);
  payload.fifo_resets = sat16(stats.fifo_resets);
  payload.samples = stats.samples;

  HilMessage message = {
    .type = HIL_MSG_CRASH,
    .sequence = (uint8_t)(ecu.hil_sequence++ & 0xFFU),
    .length = sizeof(payload)
  };
  memcpy(message.payload, &payload, sizeof(payload));
  queue_hil_message(&message);
}

static void send_crash_task(const EcuTaskMetric *metrics)
{
  static EcuIsrMetric isr[ECU_ISR_COUNT];
  EcuDiag_CopyIsrMetrics(isr);
  const EcuTaskMetric *m = &metrics[ECU_TASK_CRASH];
  uint32_t mean = (m->activations == 0U) ? 0U :
                  (uint32_t)(m->exec_sum_cycles / m->activations);
  EcuCrashTaskPayload payload = {
    .activations = m->activations,
    .span_max_us = sat16(EcuDiag_CyclesToUs(m->wcet_cycles)),
    .exec_max_01us = cycles_to_01us(m->exec_max_cycles),
    .exec_avg_01us = cycles_to_01us(mean),
    .response_max_us = sat16(m->response_max_us),
    .stack_high_water = sat16(m->stack_high_water_words),
    .cpu_permille = crash_cpu_permille,
    .mutex_hold_max_01us = cycles_to_01us(m->mutex_hold_max_cycles),
    .mutex_wait_max_us = sat16(EcuDiag_CyclesToUs(m->mutex_wait_max_cycles)),
    .gy521_isr_max_01us = cycles_to_01us(isr[ECU_ISR_GY521_INT].max_cycles),
    .i2c3_isr_max_01us = cycles_to_01us(isr[ECU_ISR_I2C3].max_cycles),
    .gy521_isr_count = isr[ECU_ISR_GY521_INT].count
  };
  HilMessage message = {
    .type = HIL_MSG_CRASH_TASK,
    .sequence = (uint8_t)(ecu.hil_sequence++ & 0xFFU),
    .length = sizeof(payload)
  };
  memcpy(message.payload, &payload, sizeof(payload));
  queue_hil_message(&message);
}

static void update_led(void)
{
  EventBits_t bits = xEventGroupGetBits(ecu.events);
  if ((bits & (ECU_EVT_FATAL | ECU_EVT_CAN_BUS_OFF |
               ECU_EVT_SENSOR_STALE | ECU_EVT_CRASH)) != 0U)
  {
    BSP_LED_On(LED_GREEN);
  }
  else if ((bits & ECU_EVT_TC_ACTIVE) != 0U)
  {
    BSP_LED_Toggle(LED_GREEN);
  }
  else
  {
    BSP_LED_Off(LED_GREEN);
  }
}

static void DiagnosticsTask(void *argument)
{
  (void)argument;
  /* 9 x 64 B: static so it does not live on this task's 256-word stack. */
  static EcuTaskMetric metrics[ECU_TASK_COUNT];
  TickType_t last_release = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(DIAGNOSTICS_PERIOD_MS);
  uint32_t slot = 0U;
  bool crash_turn = true;
  for (;;)
  {
    vTaskDelayUntil(&last_release, period);
    EcuDiag_RecordRelease(ECU_TASK_DIAGNOSTICS, DIAGNOSTICS_PERIOD_MS * 1000U,
                          last_release);
    uint32_t start = EcuDiag_Begin(ECU_TASK_DIAGNOSTICS);

    if (crash_turn)
    {
      crash_turn = false;
      send_crash();
      EcuDiag_RecordExecution(ECU_TASK_DIAGNOSTICS, start);
      continue;
    }
    crash_turn = true;

    if (slot == 0U)
    {
      for (uint32_t i = 0U; i < ECU_TASK_COUNT; ++i)
      {
        if (ecu.tasks[i] != NULL)
        {
          EcuDiag_SetStackWatermark((EcuTaskId)i,
                                    uxTaskGetStackHighWaterMark(ecu.tasks[i]));
        }
      }
    }
    EcuDiag_CopyMetrics(metrics);

    switch (slot)
    {
      case 0U:
        send_diagnostics(metrics);
        update_led();
        break;
      case 1U:
        send_timing(metrics);
        break;
      case 2U:
        send_runtime();
        break;
      case 3U:
        send_exec(metrics);
        break;
      case 4U:
        send_counters(metrics);
        break;
      case 5U:
        send_crash_task(metrics);
        break;
      default:
        send_isr_timing();
        break;
    }
    slot = (slot + 1U) % DIAGNOSTICS_SLOTS;
    EcuDiag_RecordExecution(ECU_TASK_DIAGNOSTICS, start);
  }
}

/* Called only by tDiagnostics.
 * M3: per-task counters via vTaskGetInfo instead of uxTaskGetSystemState.
 * uxTaskGetSystemState suspends the scheduler while it walks every list
 * (0.6-0.9 ms measured at -O0), which is a blocking term B for every task.
 * vTaskGetInfo with the state given (eRunning: not used here) and no stack
 * scan only copies TCB fields, so nothing is suspended. The counters are
 * read one task after the other: a few us of skew against a 1.4 s window. */
static void build_runtime_payload(EcuRuntimePayload *payload)
{
  static uint32_t previous[RUNTIME_SLOTS];
  static uint32_t previous_total;

  uint32_t current[RUNTIME_SLOTS] = {0};
  TaskHandle_t handles[ECU_TASK_COUNT + 2U];
  for (uint32_t i = 0U; i < ECU_TASK_COUNT; ++i)
  {
    handles[i] = ecu.tasks[i];
  }
  handles[ECU_TASK_COUNT] = xTaskGetIdleTaskHandle();
  handles[ECU_TASK_COUNT + 1U] = xTimerGetTimerDaemonTaskHandle();
  uint32_t total = portGET_RUN_TIME_COUNTER_VALUE();
  for (uint32_t slot = 0U; slot < ECU_TASK_COUNT + 2U; ++slot)
  {
    if (handles[slot] != NULL)
    {
      TaskStatus_t status;
      vTaskGetInfo(handles[slot], &status, pdFALSE, eRunning);
      current[slot] = status.ulRunTimeCounter;
    }
  }
  UBaseType_t count = uxTaskGetNumberOfTasks();

  uint32_t window = total - previous_total;
  memset(payload, 0, sizeof(*payload));
  payload->window_us = window;
  payload->kernel_task_count = (uint16_t)count;
  for (uint32_t slot = 0U; slot < RUNTIME_SLOTS; ++slot)
  {
    /* A deleted task (tBootstrap) makes a slot shrink: restart from zero. */
    uint32_t delta = (current[slot] >= previous[slot]) ?
                     (current[slot] - previous[slot]) : current[slot];
    uint64_t scaled = (window == 0U) ? 0U : ((uint64_t)delta * 1000U) / window;
    uint16_t permille = (scaled > 1000U) ? 1000U : (uint16_t)scaled;
    if (slot < ECU_TASK_REPORTED)
    {
      payload->task_permille[slot] = permille;
    }
    else if (slot == ECU_TASK_CRASH)
    {
      crash_cpu_permille = permille;
    }
    else if (slot == ECU_TASK_COUNT)
    {
      payload->idle_permille = permille;
    }
    else if (slot == ECU_TASK_COUNT + 1U)
    {
      payload->timer_task_permille = permille;
    }
    else
    {
      payload->other_permille = permille;
    }
    previous[slot] = current[slot];
  }
  previous_total = total;
}

static void HilRxTask(void *argument)
{
  (void)argument;
  HilParser parser;
  HilProtocol_ParserInit(&parser);
  uint8_t bytes[32];
  TickType_t last_release = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(HIL_RX_PERIOD_MS);
  for (;;)
  {
    /* Same release tick as tHilCtrl (10 ms) but higher priority, so the
     * plant frame is in hil_plant_queue before tHilCtrl reads it. */
    vTaskDelayUntil(&last_release, period);
    EcuDiag_RecordRelease(ECU_TASK_HIL_RX, HIL_RX_PERIOD_MS * 1000U,
                          last_release);
    uint32_t start = EcuDiag_Begin(ECU_TASK_HIL_RX);
    uint32_t drained = 0U;
    size_t count;
    while ((drained < HIL_RX_MAX_BYTES_PER_JOB) &&
           ((count = HilUart_Read(bytes, sizeof(bytes))) > 0U))
    {
      drained += count;
      for (size_t i = 0U; i < count; ++i)
      {
        HilMessage message;
        if (!HilProtocol_ParseByte(&parser, bytes[i], &message))
        {
          continue;
        }
        if (message.type == HIL_MSG_EVENT)
        {
          /* EXTRA: crash test pulse / rearm from the plant. */
          if (message.length == sizeof(CrashCommand))
          {
            CrashCommand command;
            memcpy(&command, message.payload, sizeof(command));
            if (xQueueSend(ecu.crash_command_queue, &command, 0U) != pdPASS)
            {
              ecu.hil_message_losses++;
            }
          }
          continue;
        }
        EcuPlantState state;
        if (!HilProtocol_DecodePlantState(&message, &state))
        {
          continue;
        }
#if ECU_WHEEL_SOURCE_HIL
        /* Fallback chain: the plant frame is the wheel-speed sensor. */
        uint32_t rx_us = EcuDiag_NowUs();
        HAL_GPIO_WritePin(TRACE_E2E_GPIO_Port, TRACE_E2E_Pin, GPIO_PIN_SET);
        if (state_lock(ECU_TASK_HIL_RX))
        {
          TickType_t now = xTaskGetTickCount();
          ecu.vehicle.raw.vehicle_speed_mps = state.vehicle_speed_mps;
          ecu.vehicle.raw.driven_wheel_speed_mps = state.driven_wheel_speed_mps;
          ecu.vehicle.raw.driver_demand_pct = state.driver_demand_pct;
          ecu.vehicle.raw.engine_torque_pct = state.engine_torque_pct;
          ecu.vehicle.raw.sequence = state.sequence;
          ecu.vehicle.last_wheel_tick = now;
          ecu.vehicle.last_engine_tick = now;
          ecu.vehicle.wheel_timestamp_us = rx_us;
          ecu.vehicle.wheel_pending_e2e = true;
          ecu.vehicle.wheel_valid = true;
          ecu.vehicle.engine_valid = true;
          state_unlock(ECU_TASK_HIL_RX);
        }
#endif
        if (xQueueSend(ecu.hil_plant_queue, &state, 0U) != pdPASS)
        {
          EcuPlantState discarded;
          (void)xQueueReceive(ecu.hil_plant_queue, &discarded, 0U);
          (void)xQueueSend(ecu.hil_plant_queue, &state, 0U);
          ecu.hil_message_losses++;
        }
        xEventGroupSetBits(ecu.events, ECU_EVT_HIL_ONLINE);
      }
    }
    if (drained > ecu.hil_rx_bytes_max)
    {
      ecu.hil_rx_bytes_max = drained;
    }
    ecu.hil_rx_frames_ok = parser.frames_ok;
    ecu.hil_rx_crc_errors = parser.crc_errors;
    ecu.hil_rx_header_errors = parser.header_errors;
    EcuDiag_RecordExecution(ECU_TASK_HIL_RX, start);
  }
}

static void HilControlTask(void *argument)
{
  (void)argument;
  TickType_t last_release = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(HIL_CTRL_PERIOD_MS);
  EcuControlOutput control = {0};
  for (;;)
  {
    vTaskDelayUntil(&last_release, period);
    EcuDiag_RecordRelease(ECU_TASK_HIL_CTRL, HIL_CTRL_PERIOD_MS * 1000U,
                          last_release);
    uint32_t start = EcuDiag_Begin(ECU_TASK_HIL_CTRL);

    EcuPlantState plant;
    bool got_plant = false;
    while (xQueueReceive(ecu.hil_plant_queue, &plant, 0U) == pdPASS)
    {
      got_plant = true;
    }
    if (got_plant && state_lock(ECU_TASK_HIL_CTRL))
    {
      ecu.vehicle.raw.road_friction = plant.road_friction;
      ecu.vehicle.raw.flags = plant.flags;
      ecu.vehicle.last_hil_tick = xTaskGetTickCount();
      ecu.vehicle.hil_seen = true;
      state_unlock(ECU_TASK_HIL_CTRL);
    }

    if (xQueuePeek(ecu.hil_control_mailbox, &control, 0U) == pdPASS)
    {
      HilMessage message;
      HilProtocol_MakeActuator(&control, xEventGroupGetBits(ecu.events),
                               (uint8_t)(ecu.hil_sequence++ & 0xFFU), &message);
      queue_hil_message(&message);
    }
    EcuDiag_RecordExecution(ECU_TASK_HIL_CTRL, start);
  }
}

static void HilTxTask(void *argument)
{
  (void)argument;
  HilMessage message;
  uint8_t encoded[HIL_MAX_FRAME_SIZE];
  for (;;)
  {
    if (xQueueReceive(ecu.hil_tx_queue, &message, portMAX_DELAY) == pdPASS)
    {
      uint32_t start = EcuDiag_Begin(ECU_TASK_HIL_TX);
      size_t length = HilProtocol_Encode(&message, encoded, sizeof(encoded));
      if (length > 0U)
      {
        (void)HilUart_Send(encoded, (uint16_t)length, pdMS_TO_TICKS(20U));
      }
      EcuDiag_RecordExecution(ECU_TASK_HIL_TX, start);
    }
  }
}

/* ---------------------------------------------------------------- EXTRA:
 * airbag function. GY-521 INT (1 kHz) -> ISR notifies every 5 samples ->
 * tCrash reads the FIFO, runs crash_detect and writes the squib outputs
 * (LEDs on the bench, never a pyrotechnic load). */

/* Bench wiring (2026-12-08): 3V3 -> resistor -> LED -> pin, so the pin
 * sinks the current and an output is ON at 0 V. In idle the pin sits at
 * 3.3 V and the LED sees no voltage. Set 0 for pin -> resistor -> LED -> GND.
 * The rail must be 3V3: with 5 V the LED would glow with the pin high. */
#ifndef AIRBAG_ACTIVE_LOW
#define AIRBAG_ACTIVE_LOW 1
#endif
#define AIRBAG_PIN_ON   (AIRBAG_ACTIVE_LOW ? GPIO_PIN_RESET : GPIO_PIN_SET)
#define AIRBAG_PIN_OFF  (AIRBAG_ACTIVE_LOW ? GPIO_PIN_SET : GPIO_PIN_RESET)

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;
} AirbagOutput;

/* Index = bit of AIRBAG_*. */
static const AirbagOutput airbag_outputs[AIRBAG_CHANNELS] = {
  { GPIOC, GPIO_PIN_0 },     /* driver */
  { GPIOC, GPIO_PIN_1 },     /* passenger */
  { GPIOC, GPIO_PIN_2 },     /* left side + curtain */
  { GPIOC, GPIO_PIN_3 },     /* right side + curtain */
  { GPIOB, GPIO_PIN_0 }      /* belt pretensioner */
};

static void airbag_write(uint8_t mask)
{
  for (uint32_t i = 0U; i < AIRBAG_CHANNELS; ++i)
  {
    HAL_GPIO_WritePin(airbag_outputs[i].port, airbag_outputs[i].pin,
                      ((mask & (1U << i)) != 0U) ? AIRBAG_PIN_ON
                                                 : AIRBAG_PIN_OFF);
  }
}

static void Airbag_Init(void)
{
  /* Level set before the pins become outputs: no flash at boot. */
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  airbag_write(0U);
  for (uint32_t i = 0U; i < AIRBAG_CHANNELS; ++i)
  {
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = airbag_outputs[i].pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(airbag_outputs[i].port, &gpio);
  }
  memset(&crash, 0, sizeof(crash));
  CrashDetect_Init(&crash.detector);
}

static int16_t to_i16(float value)
{
  if (value > 32767.0F)
  {
    return 32767;
  }
  return (value < -32768.0F) ? (int16_t)-32768 : (int16_t)value;
}

static void crash_update_arming(TickType_t now)
{
  bool moving = false;
  if (state_lock(ECU_TASK_CRASH))
  {
    /* Read under the mutex: a tick taken before it could be older than
     * last_wheel_tick and the age would wrap. */
    now = xTaskGetTickCount();
    crash.speed_mps = ecu.vehicle.estimated.vehicle_speed_mps;
    crash.speed_valid = ecu.vehicle.wheel_valid &&
                        ((now - ecu.vehicle.last_wheel_tick) <=
                         pdMS_TO_TICKS(WHEEL_DATA_TIMEOUT_MS));
    state_unlock(ECU_TASK_CRASH);
    moving = crash.speed_valid && (crash.speed_mps >= CRASH_ARM_SPEED_MPS);
  }
  if (moving)
  {
    crash.last_armed = now;
    crash.ever_armed = true;
  }
  crash.armed = crash.ever_armed &&
                ((now - crash.last_armed) <= pdMS_TO_TICKS(CRASH_ARM_HOLD_MS));
  if (!crash.armed)
  {
    crash.ever_armed = false;          /* no false arming at tick wrap */
  }
}

static void crash_handle_command(void)
{
  CrashCommand command;
  if (xQueueReceive(ecu.crash_command_queue, &command, 0U) != pdPASS)
  {
    return;
  }
  if ((command.kind == CRASH_CMD_TEST_PULSE) && (command.duration_ms >= 1U) &&
      (command.duration_ms <= CRASH_WINDOW_MS))
  {
    crash.pulse = command;
    crash.pulse_sample = 0U;
    crash.pulse_active = true;
  }
  else if ((command.kind == CRASH_CMD_REARM) && crash.speed_valid &&
           (crash.speed_mps < CRASH_REARM_SPEED_MPS))
  {
    airbag_write(0U);
    taskENTER_CRITICAL();
    crash.status.deployed_mask = 0U;
    crash.status.directions = 0U;
    crash.status.flags = 0U;
    taskEXIT_CRITICAL();
    crash.pulse_active = false;
    CrashDetect_Init(&crash.detector);
    (void)xEventGroupClearBits(ecu.events, ECU_EVT_CRASH);
  }
}

/* Half-sine test pulse, one value per 1 kHz sample. */
static float crash_pulse_shape(void)
{
  if (!crash.pulse_active)
  {
    return 0.0F;
  }
  float phase = ((float)crash.pulse_sample + 0.5F) /
                (float)crash.pulse.duration_ms;
  crash.pulse_sample++;
  if (crash.pulse_sample >= crash.pulse.duration_ms)
  {
    crash.pulse_active = false;
  }
  /* 4p(1-p): parabola within 6 % of a half sine, without sinf(). */
  return 4.0F * phase * (1.0F - phase);
}

static void crash_process_sample(const MpuSample *sample)
{
  float shape = crash_pulse_shape();
  float inject_x = shape * (float)crash.pulse.ax_cg * 0.01F;
  float inject_y = shape * (float)crash.pulse.ay_cg * 0.01F;
  float ax = ((float)sample->x / MPU_LSB_PER_G) - MPU_OFFSET_X_G;
  float ay = ((float)sample->y / MPU_LSB_PER_G) - MPU_OFFSET_Y_G;

  if (!crash.detector.in_event)
  {
    crash.pulse_in_event = false;
  }
  if (shape > 0.0F)
  {
    crash.pulse_in_event = true;
  }
  CrashDecision decision = CrashDetect_Step(&crash.detector, ax, ay,
                                            inject_x, inject_y);

  float x = ax - crash.detector.baseline_x_g + inject_x;
  float y = ay - crash.detector.baseline_y_g + inject_y;
  float ax_abs = (x < 0.0F) ? -x : x;
  float ay_abs = (y < 0.0F) ? -y : y;
  uint16_t peak_cg = sat16((uint32_t)(100.0F * ((ax_abs > ay_abs) ? ax_abs
                                                                   : ay_abs)));
  taskENTER_CRITICAL();
  crash.status.accel_mg[0] = to_i16(1000.0F * (ax + inject_x));
  crash.status.accel_mg[1] = to_i16(1000.0F * (ay + inject_y));
  crash.status.accel_mg[2] = to_i16(1000.0F * (((float)sample->z / MPU_LSB_PER_G) -
                                              MPU_OFFSET_Z_G));
  if (peak_cg > crash.status.window_peak_cg)
  {
    crash.status.window_peak_cg = peak_cg;
  }
  taskEXIT_CRITICAL();

  bool deployed = (crash.status.flags & CRASH_FLAG_DEPLOYED) != 0U;
  if ((decision.result == CRASH_NONE) || deployed)
  {
    return;
  }

  uint8_t mask = 0U;
  uint16_t latency_us = 0U;
  if ((decision.result == CRASH_TRIGGER) && crash.armed)
  {
    mask = CrashDetect_AirbagsFor(decision.directions);
    airbag_write(mask);
    latency_us = sat16(EcuDiag_NowUs() - crash.block_isr_us);
    (void)xEventGroupSetBits(ecu.events, ECU_EVT_CRASH);
  }

  taskENTER_CRITICAL();
  crash.status.event_peak_cg = sat16((uint32_t)(decision.peak_g * 100.0F));
  crash.status.event_dvx_mmps = to_i16(decision.delta_vx_mps * 1000.0F);
  crash.status.event_dvy_mmps = to_i16(decision.delta_vy_mps * 1000.0F);
  crash.status.event_ms = sat16(decision.elapsed_ms);
  if (decision.result == CRASH_EVENT_REJECTED)
  {
    crash.status.rejected_events++;
  }
  else if (!crash.armed)
  {
    crash.status.unarmed_events++;
  }
  else
  {
    crash.status.deployments++;
    crash.status.deployed_mask = mask;
    crash.status.directions = decision.directions;
    crash.status.deploy_latency_us = latency_us;
    crash.status.flags |= CRASH_FLAG_DEPLOYED;
    if (crash.pulse_in_event)
    {
      crash.status.flags |= CRASH_FLAG_TEST_PULSE;
    }
  }
  taskEXIT_CRITICAL();
  if (mask != 0U)
  {
    send_crash();
  }
}

static void crash_update_status(CrashSensorState sensor)
{
  taskENTER_CRITICAL();
  crash.status.sensor_state = (uint8_t)sensor;
  uint8_t flags = crash.status.flags &
                  (uint8_t)~(CRASH_FLAG_ARMED | CRASH_FLAG_IN_EVENT);
  flags |= crash.armed ? CRASH_FLAG_ARMED : 0U;
  flags |= crash.detector.in_event ? CRASH_FLAG_IN_EVENT : 0U;
  crash.status.flags = flags;
  taskEXIT_CRITICAL();
}

static void CrashTask(void *argument)
{
  (void)argument;
  static const MpuSample still = {0};
  MpuSample samples[MPU_MAX_SAMPLES];
  CrashSensorState sensor = CRASH_SENSOR_ABSENT;

  for (;;)
  {
    uint32_t bits = 0U;
    TickType_t timeout = (sensor == CRASH_SENSOR_OK) ?
                         pdMS_TO_TICKS(CRASH_INT_TIMEOUT_MS) :
                         pdMS_TO_TICKS(CRASH_POLL_MS);
    bool notified = xTaskNotifyWait(0U, UINT32_MAX, &bits, timeout) == pdTRUE;
    TickType_t now = xTaskGetTickCount();

    /* Probe outside the measured job: it sleeps and only runs while there
     * is no sensor (cable off), never with the airbag function active. */
    if (!crash.sensor_present && !crash.pulse_active &&
        (!crash.probed ||
         ((now - crash.last_probe) >= pdMS_TO_TICKS(CRASH_PROBE_PERIOD_MS))))
    {
      crash.probed = true;
      crash.sensor_present = Mpu6050_Configure();
      crash.last_probe = xTaskGetTickCount();
      crash.read_errors = 0U;
      if (crash.sensor_present)
      {
        sensor = CRASH_SENSOR_OK;
        CrashDetect_Init(&crash.detector);
        continue;
      }
    }

    uint32_t start = EcuDiag_Begin(ECU_TASK_CRASH);
    if (notified)
    {
      crash.block_isr_us = Mpu6050_LastBlockIsrUs();
      EcuDiag_SetReleaseUs(ECU_TASK_CRASH, crash.block_isr_us);
    }
    else
    {
      crash.block_isr_us = EcuDiag_NowUs();
    }
    crash_update_arming(now);
    crash_handle_command();

    size_t count = 0U;
    if (crash.sensor_present)
    {
      sensor = notified ? CRASH_SENSOR_OK : CRASH_SENSOR_NO_INT;
      if (Mpu6050_ReadFifo(samples, MPU_MAX_SAMPLES, &count))
      {
        crash.read_errors = 0U;
      }
      else if (++crash.read_errors >= CRASH_MAX_READ_ERRORS)
      {
        crash.sensor_present = false;
        sensor = CRASH_SENSOR_ABSENT;
        CrashDetect_Init(&crash.detector);
      }
      for (size_t i = 0U; i < count; ++i)
      {
        crash_process_sample(&samples[i]);
      }
    }
    else
    {
      /* No sensor: still samples, so the test pulse works on its own. */
      for (uint32_t i = 0U; i < MPU_BLOCK_SAMPLES; ++i)
      {
        crash_process_sample(&still);
      }
    }
    crash_update_status(sensor);
    EcuDiag_RecordExecution(ECU_TASK_CRASH, start);
  }
}

static void SlipHoldTimerCallback(TimerHandle_t timer)
{
  (void)timer;
  xEventGroupClearBits(ecu.events, ECU_EVT_SLIP_HOLD);
}

void BSP_PB_Callback(Button_TypeDef button)
{
  if ((button == BUTTON_USER) && (ecu.tasks[ECU_TASK_SAFETY] != NULL) &&
      (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED))
  {
    BaseType_t higher_priority_woken = pdFALSE;
    ecu.button_isr_timestamp_us = EcuDiag_NowUs();
    ecu.button_edges++;
    (void)xTaskNotifyFromISR(ecu.tasks[ECU_TASK_SAFETY], ECU_NOTIFY_BUTTON,
                            eSetBits, &higher_priority_woken);
    portYIELD_FROM_ISR(higher_priority_woken);
  }
}

void TractionEcu_Panic(EcuPanicReason reason)
{
  /* May run inside the kernel (stack-overflow hook, malloc hook) or before
   * the scheduler starts, so no RTOS API is called here. */
  __disable_irq();
  ecu.panic_reason = reason;
  BSP_LED_Init(LED_GREEN);
  BSP_LED_On(LED_GREEN);
  for (;;)
  {
    __NOP();
  }
}

EcuPanicReason TractionEcu_GetPanicReason(void)
{
  return ecu.panic_reason;
}
