#include "crash_detect.h"

#include <math.h>
#include <string.h>

#define GRAVITY_MPS2 9.80665F

void CrashDetect_Init(CrashDetector *detector)
{
  memset(detector, 0, sizeof(*detector));
}

/* Delta-V points away from the hit side; it is more robust than the peak
 * sample because ringing cancels out in the integral. */
static uint8_t direction_of(float dvx, float dvy, float magnitude)
{
  uint8_t directions = 0U;
  float limit = CRASH_DIRECTION_COS * magnitude;
  if (-dvx >= limit)
  {
    directions |= CRASH_DIR_FRONT;
  }
  if (dvx >= limit)
  {
    directions |= CRASH_DIR_REAR;
  }
  if (-dvy >= limit)
  {
    directions |= CRASH_DIR_LEFT;
  }
  if (dvy >= limit)
  {
    directions |= CRASH_DIR_RIGHT;
  }
  return directions;
}

static void close_event(CrashDetector *detector)
{
  detector->in_event = false;
  detector->decided = false;
  detector->event_samples = 0U;
  detector->quiet_samples = 0U;
  detector->delta_vx_mps = 0.0F;
  detector->delta_vy_mps = 0.0F;
  detector->peak_g = 0.0F;
}

CrashDecision CrashDetect_Step(CrashDetector *detector, float ax_g, float ay_g,
                               float injected_x_g, float injected_y_g)
{
  CrashDecision decision = {0};

  if (!detector->baseline_ready)
  {
    detector->baseline_x_g = ax_g;
    detector->baseline_y_g = ay_g;
    detector->still_x_g = ax_g;
    detector->still_y_g = ay_g;
    detector->baseline_ready = true;
  }
  detector->still_x_g += CRASH_STILL_ALPHA * (ax_g - detector->still_x_g);
  detector->still_y_g += CRASH_STILL_ALPHA * (ay_g - detector->still_y_g);
  if ((fabsf(ax_g - detector->still_x_g) < CRASH_STILL_BAND_G) &&
      (fabsf(ay_g - detector->still_y_g) < CRASH_STILL_BAND_G))
  {
    detector->still_samples++;
  }
  else
  {
    detector->still_samples = 0U;
  }
  if (!detector->in_event &&
      (detector->still_samples >= (uint32_t)(CRASH_RESEED_MS * 0.001F /
                                             CRASH_SAMPLE_DT_S)))
  {
    if ((fabsf(detector->still_x_g - detector->baseline_x_g) >= CRASH_BASELINE_BAND_G) ||
        (fabsf(detector->still_y_g - detector->baseline_y_g) >= CRASH_BASELINE_BAND_G))
    {
      detector->baseline_x_g = detector->still_x_g;
      detector->baseline_y_g = detector->still_y_g;
      detector->reseeds++;
    }
  }
  float x = ax_g - detector->baseline_x_g;
  float y = ay_g - detector->baseline_y_g;
  if (!detector->in_event && (fabsf(x) < CRASH_BASELINE_BAND_G) &&
      (fabsf(y) < CRASH_BASELINE_BAND_G))
  {
    detector->baseline_x_g += CRASH_BASELINE_ALPHA * x;
    detector->baseline_y_g += CRASH_BASELINE_ALPHA * y;
  }
  x += injected_x_g;
  y += injected_y_g;
  float magnitude = sqrtf((x * x) + (y * y));

  if (!detector->in_event)
  {
    if (magnitude < CRASH_EVENT_START_G)
    {
      return decision;
    }
    close_event(detector);
    detector->in_event = true;
  }

  detector->event_samples++;
  detector->delta_vx_mps += x * GRAVITY_MPS2 * CRASH_SAMPLE_DT_S;
  detector->delta_vy_mps += y * GRAVITY_MPS2 * CRASH_SAMPLE_DT_S;
  if (magnitude > detector->peak_g)
  {
    detector->peak_g = magnitude;
  }
  detector->quiet_samples = (magnitude < CRASH_EVENT_END_G) ?
                            (detector->quiet_samples + 1U) : 0U;

  float delta_v = sqrtf((detector->delta_vx_mps * detector->delta_vx_mps) +
                        (detector->delta_vy_mps * detector->delta_vy_mps));
  decision.peak_g = detector->peak_g;
  decision.delta_vx_mps = detector->delta_vx_mps;
  decision.delta_vy_mps = detector->delta_vy_mps;
  decision.elapsed_ms = detector->event_samples;

  if (!detector->decided && (detector->peak_g >= CRASH_PEAK_G) &&
      (delta_v >= CRASH_DELTA_V_MPS))
  {
    detector->decided = true;
    decision.result = CRASH_TRIGGER;
    decision.directions = direction_of(detector->delta_vx_mps,
                                       detector->delta_vy_mps, delta_v);
  }
  if ((detector->quiet_samples >= CRASH_EVENT_QUIET_MS) ||
      (detector->event_samples >= CRASH_WINDOW_MS))
  {
    if (!detector->decided)
    {
      decision.result = CRASH_EVENT_REJECTED;
    }
    close_event(detector);
  }
  return decision;
}

uint8_t CrashDetect_AirbagsFor(uint8_t directions)
{
  uint8_t mask = 0U;
  if ((directions & CRASH_DIR_FRONT) != 0U)
  {
    mask |= AIRBAG_DRIVER | AIRBAG_PASSENGER;
  }
  if ((directions & CRASH_DIR_LEFT) != 0U)
  {
    mask |= AIRBAG_LEFT;
  }
  if ((directions & CRASH_DIR_RIGHT) != 0U)
  {
    mask |= AIRBAG_RIGHT;
  }
  if ((directions & CRASH_DIR_REAR) != 0U)
  {
    mask |= AIRBAG_PRETENSIONER;
  }
  return mask;
}
