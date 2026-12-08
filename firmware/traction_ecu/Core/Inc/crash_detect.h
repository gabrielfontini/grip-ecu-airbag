#ifndef CRASH_DETECT_H
#define CRASH_DETECT_H

/* EXTRA (outside the M0 contract): crash discrimination for the airbag
 * function. Pure C, no RTOS/HAL, so it is unit-tested on the host.
 *
 * Axes (GY-521 flat on the car): X forward, Y left. An impact decelerates
 * the car away from the hit side: front hit -> -X, rear -> +X,
 * left hit -> -Y, right hit -> +Y. */

#include <stdbool.h>
#include <stdint.h>

/* Bench scale: the MPU-6050 saturates at 16 g and the "crash" is a hand
 * strike, so the thresholds are far below those of a road car. */
#define CRASH_SAMPLE_DT_S        0.001F   /* 1 kHz */
#define CRASH_EVENT_START_G      2.0F     /* opens the evaluation window */
#define CRASH_EVENT_END_G        1.0F     /* quiet level that closes it */
#define CRASH_EVENT_QUIET_MS     10U
#define CRASH_WINDOW_MS          60U      /* max length of one event */
#define CRASH_PEAK_G             3.0F     /* deploy condition 1 */
#define CRASH_DELTA_V_MPS        0.35F    /* deploy condition 2 */
#define CRASH_DIRECTION_COS      0.5F     /* +/-60 deg around each axis */
#define CRASH_BASELINE_ALPHA     0.002F   /* gravity/tilt tracking, ~0.5 s */
#define CRASH_BASELINE_BAND_G    0.5F     /* only tracked while quiet */
/* Re-seed: the band tracking above never recovers when the baseline is off
 * by more than the band (first sample bad, sensor re-mounted). If the sensor
 * is still for CRASH_RESEED_MS (every sample within CRASH_STILL_BAND_G of a
 * ~20 ms average) and no event is open, the baseline jumps to that average. */
#define CRASH_STILL_ALPHA        0.05F
#define CRASH_STILL_BAND_G       0.1F
#define CRASH_RESEED_MS          500U

/* Outputs (bit = squib channel = LED on the bench). */
enum
{
  AIRBAG_DRIVER = (1U << 0),
  AIRBAG_PASSENGER = (1U << 1),
  AIRBAG_LEFT = (1U << 2),          /* side + curtain, left */
  AIRBAG_RIGHT = (1U << 3),         /* side + curtain, right */
  AIRBAG_PRETENSIONER = (1U << 4)
};
#define AIRBAG_CHANNELS 5U

/* Hit side(s). An oblique hit sets two bits. */
enum
{
  CRASH_DIR_FRONT = (1U << 0),
  CRASH_DIR_REAR = (1U << 1),
  CRASH_DIR_LEFT = (1U << 2),
  CRASH_DIR_RIGHT = (1U << 3)
};

typedef struct
{
  float baseline_x_g;
  float baseline_y_g;
  bool baseline_ready;
  float still_x_g;           /* short average used by the re-seed */
  float still_y_g;
  uint32_t still_samples;
  uint32_t reseeds;
  bool in_event;
  uint32_t event_samples;
  uint32_t quiet_samples;
  float delta_vx_mps;
  float delta_vy_mps;
  float peak_g;
  bool decided;              /* this event already produced a result */
} CrashDetector;

typedef enum
{
  CRASH_NONE = 0,
  CRASH_TRIGGER,             /* both conditions met: deploy `directions` */
  CRASH_EVENT_REJECTED       /* event ended below the deploy conditions */
} CrashResult;

typedef struct
{
  CrashResult result;
  uint8_t directions;        /* CRASH_DIR_* */
  float peak_g;
  float delta_vx_mps;
  float delta_vy_mps;
  uint32_t elapsed_ms;       /* event start -> decision */
} CrashDecision;

void CrashDetect_Init(CrashDetector *detector);
/* One sample in g (raw, baseline still included). injected_* is added after
 * the baseline removal (bench test pulse). */
CrashDecision CrashDetect_Step(CrashDetector *detector, float ax_g, float ay_g,
                               float injected_x_g, float injected_y_g);
uint8_t CrashDetect_AirbagsFor(uint8_t directions);

#endif
