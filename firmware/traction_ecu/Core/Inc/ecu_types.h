#ifndef ECU_TYPES_H
#define ECU_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#define ECU_CAN_MAX_DATA_LEN 8U

typedef struct
{
  uint32_t identifier;
  uint32_t timestamp_us;
  uint8_t dlc;
  bool extended;
  uint8_t data[ECU_CAN_MAX_DATA_LEN];
} EcuCanFrame;

typedef struct
{
  float vehicle_speed_mps;
  float driven_wheel_speed_mps;
  float driver_demand_pct;
  float engine_torque_pct;
  float road_friction;
  uint32_t flags;
  uint32_t sequence;
} EcuPlantState;

typedef struct
{
  float vehicle_speed_mps;
  float driven_wheel_speed_mps;
  float slip_ratio;
  float torque_limit_pct;
  bool intervention_active;
  bool failsafe_active;
  uint32_t sequence;         /* control step counter */
  uint32_t input_sequence;   /* sequence of the plant data used (HIL echo) */
} EcuControlOutput;

typedef enum
{
  ECU_PANIC_NONE = 0,
  ECU_PANIC_OBJECT_CREATE = 1,
  ECU_PANIC_CAN_INIT = 2,
  ECU_PANIC_UART_INIT = 3,
  ECU_PANIC_MALLOC = 4,
  ECU_PANIC_STACK_OVERFLOW = 5
} EcuPanicReason;

enum
{
  ECU_NOTIFY_BUTTON = (1UL << 0),
  ECU_NOTIFY_CAN_ERROR = (1UL << 1)
};

enum
{
  ECU_EVT_CAN_ONLINE = (1UL << 0),
  ECU_EVT_HIL_ONLINE = (1UL << 1),
  ECU_EVT_TC_ACTIVE = (1UL << 2),
  ECU_EVT_SLIP_HOLD = (1UL << 3),
  ECU_EVT_MANUAL_INHIBIT = (1UL << 4),
  ECU_EVT_SENSOR_STALE = (1UL << 5),
  ECU_EVT_CAN_BUS_OFF = (1UL << 6),
  ECU_EVT_FATAL = (1UL << 7),
  ECU_EVT_CRASH = (1UL << 8)        /* EXTRA: airbag deployed, torque 0 % */
};

#endif
