#include "crash_detect.h"
#include "hil_protocol.h"
#include "j1939_codec.h"
#include "traction_control.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void assert_close(float actual, float expected, float tolerance)
{
  assert(fabsf(actual - expected) <= tolerance);
}

static void test_j1939_identifiers_and_ebc2(void)
{
  EcuCanFrame frame = {0};
  frame.identifier = J1939_BuildIdentifier(6U, J1939_PGN_EBC2,
                                            0xFFU, J1939_SA_BRAKE);
  frame.extended = true;
  frame.dlc = 8U;
  frame.data[0] = 0x00U; /* 36 km/h = 9216 * 1/256 km/h. */
  frame.data[1] = 0x24U;
  frame.data[2] = 125U;  /* Front-left wheel follows the front axle. */
  frame.data[4] = 173U;  /* Rear-left driven wheel is +3 km/h. */

  assert(J1939_GetPgn(frame.identifier) == J1939_PGN_EBC2);
  assert(J1939_GetSourceAddress(frame.identifier) == J1939_SA_BRAKE);

  J1939WheelSpeed speed;
  assert(J1939_DecodeEbc2(&frame, &speed));
  assert_close(speed.reference_speed_mps, 10.0F, 0.001F);
  assert_close(speed.driven_wheel_speed_mps, 10.833333F, 0.001F);

  frame.data[0] = 0xFFU;
  frame.data[1] = 0xFFU;
  assert(!J1939_DecodeEbc2(&frame, &speed));
}

static void test_j1939_eec1_and_tsc1(void)
{
  EcuCanFrame input = {0};
  input.identifier = J1939_BuildIdentifier(3U, J1939_PGN_EEC1,
                                            0xFFU, J1939_SA_ENGINE);
  input.extended = true;
  input.dlc = 8U;
  input.data[1] = 205U; /* 80% demand: raw - 125. */
  input.data[2] = 175U; /* 50% actual torque. */
  input.data[3] = 0x00U;
  input.data[4] = 0x32U; /* 12800 * 0.125 = 1600 rpm. */

  J1939EngineState engine;
  assert(J1939_DecodeEec1(&input, &engine));
  assert_close(engine.driver_demand_pct, 80.0F, 0.001F);
  assert_close(engine.actual_torque_pct, 50.0F, 0.001F);
  assert_close(engine.engine_speed_rpm, 1600.0F, 0.001F);

  EcuCanFrame output;
  J1939_EncodeTsc1(40.0F, true, &output);
  assert(output.extended);
  assert(output.dlc == 8U);
  assert(J1939_GetPgn(output.identifier) == J1939_PGN_TSC1);
  assert(((output.identifier >> 8) & 0xFFU) == J1939_SA_ENGINE);
  assert(J1939_GetSourceAddress(output.identifier) == J1939_SA_TRACTION_ECU);
  assert(output.data[0] == 0xC3U);
  assert(output.data[3] == 165U);
}

static void test_j1939_high_resolution_wheel_speed(void)
{
  EcuCanFrame frame = {0};
  frame.identifier = J1939_BuildIdentifier(2U, J1939_PGN_HRW,
                                            0xFFU, J1939_SA_BRAKE);
  frame.extended = true;
  frame.dlc = 8U;
  const uint16_t raw_front = 100U * 256U;
  const uint16_t raw_rear = 112U * 256U;
  frame.data[0] = frame.data[2] = (uint8_t)raw_front;
  frame.data[1] = frame.data[3] = (uint8_t)(raw_front >> 8);
  frame.data[4] = frame.data[6] = (uint8_t)raw_rear;
  frame.data[5] = frame.data[7] = (uint8_t)(raw_rear >> 8);

  J1939WheelSpeed speed;
  assert(J1939_DecodeHrw(&frame, &speed));
  assert_close(speed.reference_speed_mps, 100.0F / 3.6F, 0.001F);
  assert_close(speed.driven_wheel_speed_mps, 112.0F / 3.6F, 0.001F);
}

static void test_traction_control(void)
{
  TractionController controller;
  TractionControl_Init(&controller, NULL);
  EcuControlOutput output;
  TractionControlInput input = {
    .vehicle_speed_mps = 10.0F,
    .driven_wheel_speed_mps = 10.5F,
    .driver_demand_pct = 90.0F,
    .data_valid = true
  };

  TractionControl_Step(&controller, &input, 0.005F, &output);
  assert(!output.intervention_active);
  assert_close(output.torque_limit_pct, 90.0F, 0.001F);

  input.driven_wheel_speed_mps = 13.0F;
  TractionControl_Step(&controller, &input, 0.005F, &output);
  assert(output.intervention_active);
  assert(output.torque_limit_pct < 90.0F);
  assert_close(output.slip_ratio, 0.30F, 0.001F);

  input.driven_wheel_speed_mps = 10.5F;
  input.hold_intervention = true;
  TractionControl_Step(&controller, &input, 0.005F, &output);
  assert(output.intervention_active);

  input.hold_intervention = false;
  TractionControl_Step(&controller, &input, 0.005F, &output);
  assert(!output.intervention_active);

  input.data_valid = false;
  TractionControl_Step(&controller, &input, 0.005F, &output);
  assert(output.failsafe_active);
  assert(output.intervention_active);
  assert_close(output.torque_limit_pct, 0.0F, 0.001F);
}

static void test_hil_protocol(void)
{
  EcuPlantState state = {
    .vehicle_speed_mps = 12.5F,
    .driven_wheel_speed_mps = 13.75F,
    .driver_demand_pct = 72.0F,
    .engine_torque_pct = 50.0F,
    .road_friction = 0.65F,
    .flags = 0x12345678UL,
    .sequence = 99U
  };
  HilMessage input = {
    .type = HIL_MSG_PLANT_STATE,
    .sequence = 7U,
    .length = sizeof(state)
  };
  memcpy(input.payload, &state, sizeof(state));

  uint8_t frame[HIL_MAX_FRAME_SIZE];
  size_t frame_length = HilProtocol_Encode(&input, frame, sizeof(frame));
  assert(frame_length == sizeof(state) + 8U);

  HilParser parser;
  HilProtocol_ParserInit(&parser);
  HilMessage parsed = {0};
  bool completed = false;
  for (size_t i = 0U; i < frame_length; ++i)
  {
    completed = HilProtocol_ParseByte(&parser, frame[i], &parsed) || completed;
  }
  assert(completed);
  assert(parsed.type == HIL_MSG_PLANT_STATE);
  assert(parsed.sequence == 7U);

  EcuPlantState decoded;
  assert(HilProtocol_DecodePlantState(&parsed, &decoded));
  assert_close(decoded.vehicle_speed_mps, 12.5F, 0.001F);
  assert_close(decoded.road_friction, 0.65F, 0.001F);
  assert(decoded.flags == 0x12345678UL);
  assert(decoded.sequence == 99U);

  /* Parser must resynchronize even when noise repeats the first SOF byte. */
  HilProtocol_ParserInit(&parser);
  assert(!HilProtocol_ParseByte(&parser, 0xA5U, &parsed));
  completed = false;
  for (size_t i = 0U; i < frame_length; ++i)
  {
    completed = HilProtocol_ParseByte(&parser, frame[i], &parsed) || completed;
  }
  assert(completed);

  frame[frame_length - 1U] ^= 0x01U;
  HilProtocol_ParserInit(&parser);
  completed = false;
  for (size_t i = 0U; i < frame_length; ++i)
  {
    completed = HilProtocol_ParseByte(&parser, frame[i], &parsed) || completed;
  }
  assert(!completed);
  assert(parser.crc_errors == 1U);
  assert(parser.frames_ok == 0U);

  /* E6: garbage, then a corrupted frame, then a valid one -> the parser
   * counts the CRC error and resynchronizes on the next SOF. */
  static const uint8_t noise[] = {0x00U, 0xA5U, 0x13U, 0xFFU, 0xA5U, 0xA5U, 0x77U};
  for (size_t i = 0U; i < sizeof(noise); ++i)
  {
    (void)HilProtocol_ParseByte(&parser, noise[i], &parsed);
  }
  frame[frame_length - 1U] ^= 0x01U;            /* valid again */
  completed = false;
  for (size_t i = 0U; i < frame_length; ++i)
  {
    completed = HilProtocol_ParseByte(&parser, frame[i], &parsed) || completed;
  }
  assert(completed);
  assert(parser.frames_ok == 1U);
}

/* Half-sine-like pulse; returns the first non-NONE decision. */
static CrashDecision crash_pulse(CrashDetector *detector, float ax, float ay,
                                 uint32_t ms, float tilt_x)
{
  CrashDecision first = {0};
  for (uint32_t i = 0U; i < (ms + 100U); ++i)
  {
    float shape = 0.0F;
    if (i < ms)
    {
      float phase = ((float)i + 0.5F) / (float)ms;
      shape = 4.0F * phase * (1.0F - phase);
    }
    CrashDecision d = CrashDetect_Step(detector, tilt_x + ax * shape,
                                       ay * shape, 0.0F, 0.0F);
    if ((first.result == CRASH_NONE) && (d.result != CRASH_NONE))
    {
      first = d;
    }
  }
  return first;
}

static void test_crash_detection(void)
{
  static const struct
  {
    float ax, ay;
    uint8_t directions, airbags;
  } hits[] = {
    { -12.0F, 0.0F, CRASH_DIR_FRONT, AIRBAG_DRIVER | AIRBAG_PASSENGER },
    { 12.0F, 0.0F, CRASH_DIR_REAR, AIRBAG_PRETENSIONER },
    { 0.0F, -12.0F, CRASH_DIR_LEFT, AIRBAG_LEFT },
    { 0.0F, 12.0F, CRASH_DIR_RIGHT, AIRBAG_RIGHT },
    { -9.0F, -9.0F, CRASH_DIR_FRONT | CRASH_DIR_LEFT,
      AIRBAG_DRIVER | AIRBAG_PASSENGER | AIRBAG_LEFT },
    { -12.0F, 2.0F, CRASH_DIR_FRONT, AIRBAG_DRIVER | AIRBAG_PASSENGER },
  };
  CrashDetector detector;
  for (size_t i = 0U; i < (sizeof(hits) / sizeof(hits[0])); ++i)
  {
    CrashDetect_Init(&detector);
    (void)crash_pulse(&detector, 0.0F, 0.0F, 1U, 0.0F);
    CrashDecision d = crash_pulse(&detector, hits[i].ax, hits[i].ay, 20U, 0.0F);
    assert(d.result == CRASH_TRIGGER);
    assert(d.directions == hits[i].directions);
    assert(CrashDetect_AirbagsFor(d.directions) == hits[i].airbags);
    assert(d.elapsed_ms <= 20U);
  }

  /* A knock: high peak, almost no delta-V. */
  CrashDetect_Init(&detector);
  (void)crash_pulse(&detector, 0.0F, 0.0F, 1U, 0.0F);
  assert(crash_pulse(&detector, -10.0F, 0.0F, 3U, 0.0F).result ==
         CRASH_EVENT_REJECTED);
  /* A bump: some delta-V, low peak. */
  assert(crash_pulse(&detector, -2.5F, 0.0F, 40U, 0.0F).result ==
         CRASH_EVENT_REJECTED);
  /* Hard braking (1.5 g for 1 s) does not even open an event. */
  CrashDetect_Init(&detector);
  (void)crash_pulse(&detector, 0.0F, 0.0F, 1U, 0.0F);
  assert(crash_pulse(&detector, -1.5F, 0.0F, 1000U, 0.0F).result == CRASH_NONE);

  /* Sensor mounted tilted (0.5 g on X): the baseline removes it. */
  CrashDetect_Init(&detector);
  (void)crash_pulse(&detector, 0.0F, 0.0F, 1U, 0.5F);
  CrashDecision tilted = crash_pulse(&detector, 12.0F, 0.0F, 20U, 0.5F);
  assert(tilted.result == CRASH_TRIGGER);
  assert(tilted.directions == CRASH_DIR_REAR);
  /* The detector is reusable after an event. */
  assert(crash_pulse(&detector, 0.0F, 12.0F, 20U, 0.5F).directions ==
         CRASH_DIR_RIGHT);

  /* Bench, 2026-12-08: the first sample was 0 g but the (clone) sensor sits
   * at (-0.9, -1.9) g, far outside the tracking band. The baseline must
   * re-seed once the sensor is still, and a hit is then judged right. */
  CrashDetect_Init(&detector);
  (void)CrashDetect_Step(&detector, 0.0F, 0.0F, 0.0F, 0.0F);
  for (uint32_t i = 0U; i < 1000U; ++i)
  {
    (void)CrashDetect_Step(&detector, -0.9F, -1.9F, 0.0F, 0.0F);
  }
  assert(detector.reseeds == 1U);
  assert(fabsf(detector.baseline_y_g + 1.9F) < 0.05F);
  CrashDecision hit = {0};
  for (uint32_t i = 0U; i < 120U; ++i)
  {
    float shape = 0.0F;
    if (i < 20U)
    {
      float phase = ((float)i + 0.5F) / 20.0F;
      shape = 4.0F * phase * (1.0F - phase);
    }
    CrashDecision d = CrashDetect_Step(&detector, -0.9F - 12.0F * shape,
                                       -1.9F, 0.0F, 0.0F);
    if ((hit.result == CRASH_NONE) && (d.result != CRASH_NONE))
    {
      hit = d;
    }
  }
  assert(hit.result == CRASH_TRIGGER);
  assert(hit.directions == CRASH_DIR_FRONT);
  /* A slow re-orientation does not open an event and is absorbed. */
  for (uint32_t i = 0U; i < 1500U; ++i)
  {
    float k = (i < 500U) ? ((float)i / 500.0F) : 1.0F;
    assert(CrashDetect_Step(&detector, -0.9F + 0.9F * k, -1.9F - 1.0F * k,
                            0.0F, 0.0F).result == CRASH_NONE);
  }
  assert(fabsf(detector.baseline_y_g + 2.9F) < 0.05F);
}

int main(void)
{
  test_j1939_identifiers_and_ebc2();
  test_j1939_eec1_and_tsc1();
  test_j1939_high_resolution_wheel_speed();
  test_traction_control();
  test_hil_protocol();
  test_crash_detection();
  puts("OK: traction control, J1939 codec, HIL protocol and crash detection");
  return 0;
}
