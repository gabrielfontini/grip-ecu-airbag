#ifndef ECU_DIAG_H
#define ECU_DIAG_H

#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

typedef enum
{
  ECU_TASK_CAN_RX = 0,
  ECU_TASK_ESTIMATOR,
  ECU_TASK_CONTROL,
  ECU_TASK_CAN_TX,
  ECU_TASK_SAFETY,
  ECU_TASK_DIAGNOSTICS,
  ECU_TASK_HIL_RX,
  ECU_TASK_HIL_CTRL,
  ECU_TASK_HIL_TX,
  ECU_TASK_CRASH,          /* EXTRA: reported in 0x88, not in 0x82-0x86 */
  ECU_TASK_COUNT
} EcuTaskId;

/* Tasks carried by the fixed 64-byte messages 0x82-0x86. */
#define ECU_TASK_REPORTED ((uint32_t)ECU_TASK_CRASH)

/* Interrupt handlers measured with the DWT (M3): entry -> exit of the
 * IRQHandler in stm32g4xx_it.c, HAL dispatch included, minus the time of
 * the measured ISRs that preempted it (exclusive time). */
typedef enum
{
  ECU_ISR_FDCAN_IT0 = 0,   /* RX FIFO0 + TX complete, NVIC 6 */
  ECU_ISR_FDCAN_IT1,       /* error state / bus-off, NVIC 7 */
  ECU_ISR_EXTI_B1,         /* EXTI15_10, B1/PC13, NVIC 5 */
  ECU_ISR_LPUART1,         /* HIL VCP, 1 byte RX or TX, NVIC 7 */
  ECU_ISR_TIM6,            /* HAL timebase, NVIC 15 */
  ECU_ISR_REPORTED,        /* the five above go in 0x89 */
  ECU_ISR_GY521_INT = ECU_ISR_REPORTED, /* EXTRA: EXTI9_5, PC6, NVIC 6 (0x88) */
  ECU_ISR_I2C3,            /* EXTRA: I2C3 EV + ER, NVIC 7, same priority (0x88) */
  ECU_ISR_COUNT
} EcuIsrId;

typedef struct
{
  uint32_t max_cycles;
  uint32_t count;
} EcuIsrMetric;

/* Per-task measurements. All "cycles" are DWT->CYCCNT at SystemCoreClock.
 *
 *   span   start of the job -> end of the job (includes preemption by
 *          higher-priority tasks and ISRs);
 *   exec   CPU time of the job itself: the trace hooks stop the clock while
 *          the task is switched out, so preemption by other TASKS is not
 *          counted (ISR time that lands inside the job still is);
 *   resp   release instant -> end of the job (TIM2 us). Periodic tasks use
 *          the SysTick instant of the tick that released them; tCanRx uses
 *          the FDCAN ISR timestamp; tSafety the B1 ISR timestamp. */
typedef struct
{
  uint32_t wcet_cycles;            /* max span */
  uint32_t last_cycles;            /* last span */
  uint32_t exec_max_cycles;        /* max exec (C measured) */
  uint32_t exec_last_cycles;
  uint64_t exec_sum_cycles;        /* for the mean */
  uint32_t exec_at_begin;
  uint32_t response_max_us;        /* max resp (R measured) */
  uint32_t release_us;             /* release of the current job */
  uint32_t max_release_jitter_us;
  uint32_t last_release_us;
  uint32_t activations;
  uint32_t mutex_hold_max_cycles;  /* longest state_mutex critical section */
  uint32_t mutex_wait_max_cycles;  /* longest wait to obtain state_mutex */
  UBaseType_t stack_high_water_words;
} EcuTaskMetric;

void EcuDiag_InitCycleCounter(void);
uint32_t EcuDiag_CycleNow(void);

/* Tags a task so the trace hooks can attribute CPU time to it. */
void EcuDiag_RegisterTask(EcuTaskId task, TaskHandle_t handle);

/* Job boundaries: Begin returns the DWT start stamp, End records span, exec
 * and response time. Event-driven tasks may set the release instant with
 * EcuDiag_SetReleaseUs() between Begin and End; otherwise the job start is
 * used (or the tick instant for periodic tasks, see RecordRelease). */
uint32_t EcuDiag_Begin(EcuTaskId task);
void EcuDiag_SetReleaseUs(EcuTaskId task, uint32_t release_us);
void EcuDiag_RecordExecution(EcuTaskId task, uint32_t start_cycles);

/* Call right after vTaskDelayUntil() (before Begin) with the tick that
 * released the task (the updated "previous wake time"). Records the
 * release jitter (deviation of the interval between starts from T) and
 * the release instant used for the response time. */
void EcuDiag_RecordRelease(EcuTaskId task, uint32_t period_us,
                           TickType_t release_tick);

/* state_mutex instrumentation (wait to obtain it, time holding it). */
void EcuDiag_RecordMutex(EcuTaskId task, uint32_t wait_cycles,
                         uint32_t hold_cycles);
/* Longest section with the scheduler suspended (uxTaskGetSystemState). */
void EcuDiag_RecordSchedulerLock(uint32_t cycles);
uint32_t EcuDiag_SchedulerLockMaxCycles(void);

void EcuDiag_SetStackWatermark(EcuTaskId task, UBaseType_t words);
void EcuDiag_CopyMetrics(EcuTaskMetric destination[ECU_TASK_COUNT]);
uint32_t EcuDiag_NowUs(void);
uint32_t EcuDiag_CyclesToUs(uint32_t cycles);

/* ISR timing (exclusive time): `EcuIsrStamp t0 = EcuDiag_IsrEnter();` at the
 * top of the IRQHandler and EcuDiag_IsrExit(id, t0) at the bottom. The time
 * of measured ISRs that preempt it (higher NVIC priority) is subtracted, so
 * the RTA does not count a nested ISR twice. */
typedef struct
{
  uint32_t start_cycles;
  uint32_t nested_at_start;
} EcuIsrStamp;

EcuIsrStamp EcuDiag_IsrEnter(void);
void EcuDiag_IsrExit(EcuIsrId isr, EcuIsrStamp stamp);
void EcuDiag_CopyIsrMetrics(EcuIsrMetric destination[ECU_ISR_COUNT]);

/* Trace hooks (FreeRTOSConfig.h) and tick hook. */
void EcuDiag_TaskSwitchedIn(void *tag);
void EcuDiag_TaskSwitchedOut(void *tag);
void EcuDiag_OnTick(void);

/* FreeRTOS run-time statistics callbacks configured in FreeRTOSConfig.h. */
void vConfigureTimerForRunTimeStats(void);
uint32_t ulGetRunTimeCounterValue(void);

#endif
