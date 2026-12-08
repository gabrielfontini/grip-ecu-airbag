from __future__ import annotations

import struct
import unittest

from backend.dynamics import (FLAG_ECU_TIMEOUT, FLAG_LOW_MU_EVENT,
                               FLAG_TYRE_OVERHEAT, LAP_LENGTH_M, VehicleModel,
                               lap_target)
from backend.engine import CRASH_PULSES, SimulationEngine, Tsc1Monitor
from backend import hil_protocol, j1939


class J1939Tests(unittest.TestCase):
    def test_ebc2_encodes_rear_left_driven_wheel(self) -> None:
        identifier, data = j1939.encode_ebc2([100.0, 100.0, 106.0, 105.0])
        self.assertEqual(identifier, 0x18FEBF0B)
        self.assertEqual(j1939.get_pgn(identifier), j1939.PGN_EBC2)
        front_axle = struct.unpack_from("<H", data)[0] / 256.0
        rear_left = front_axle + data[4] / 16.0 - 7.8125
        self.assertAlmostEqual(front_axle, 100.0, places=2)
        self.assertAlmostEqual(rear_left, 106.0, places=1)

    def test_hrw_carries_all_wheel_speeds_without_relative_saturation(self) -> None:
        identifier, data = j1939.encode_hrw([100.0, 100.0, 112.0, 111.0])
        self.assertEqual(identifier, 0x08FE6E0B)
        self.assertEqual(j1939.get_pgn(identifier), j1939.PGN_HRW)
        decoded = [value / 256.0 for value in struct.unpack("<4H", data)]
        self.assertEqual(decoded, [100.0, 100.0, 112.0, 111.0])

    def test_eec1_and_tsc1(self) -> None:
        identifier, data = j1939.encode_eec1(80.0, 50.0, 1600.0)
        self.assertEqual(identifier, 0x0CF00400)
        self.assertEqual(data[1], 205)
        self.assertEqual(data[2], 175)
        tsc_id = j1939.build_identifier(3, j1939.PGN_TSC1,
                                        j1939.SA_ENGINE, j1939.SA_TRACTION_ECU)
        decoded = j1939.decode_tsc1(tsc_id, bytes((0xC3, 0xFF, 0xFF, 165, 0xFF, 0xFF, 0xFF, 0xFF)))
        self.assertEqual(decoded, (True, 40.0))


class HilTests(unittest.TestCase):
    def test_round_trip_and_crc_rejection(self) -> None:
        frame = hil_protocol.encode_plant_state(10.0, 12.0, 75.0, 50.0,
                                                0.6, 3, 9)
        parser = hil_protocol.Parser()
        messages = parser.feed(frame[:5]) + parser.feed(frame[5:])
        self.assertEqual(len(messages), 1)
        self.assertEqual(messages[0].message_type, hil_protocol.MSG_PLANT_STATE)

        corrupted = bytearray(frame)
        corrupted[-1] ^= 1
        parser = hil_protocol.Parser()
        self.assertEqual(parser.feed(corrupted), [])
        self.assertEqual(parser.crc_errors, 1)

    def test_timing_message_layout_matches_firmware(self) -> None:
        wcet = list(range(10, 19))
        jitter = list(range(100, 109))
        payload = struct.pack("<9H9H4I4B2I", *wcet, *jitter, 850, 400, 2, 1,
                              5, 0, 3, 0x01, 12000, 1)
        frame = hil_protocol.encode(hil_protocol.MSG_TIMING, 7, payload)
        message = hil_protocol.Parser().feed(frame)[0]
        timing = hil_protocol.decode_timing(message)
        self.assertIsNotNone(timing)
        self.assertEqual(timing["tasks"][2], {"name": "tTractionCtrl", "wcet_us": 12, "jitter_us": 102})
        self.assertEqual(timing["e2e_latency_us_max"], 850)
        self.assertEqual(timing["can_last_error_code"], 3)
        self.assertTrue(timing["can_error_passive"])
        self.assertFalse(timing["can_bus_off"])
        self.assertEqual(timing["control_deadline_misses"], 1)

    def test_runtime_message_layout_matches_firmware(self) -> None:
        payload = struct.pack("<I9H4H", 1_000_000, 5, 20, 31, 12, 3, 4, 8, 9, 6, 880, 2, 1, 13)
        message = hil_protocol.Parser().feed(hil_protocol.encode(hil_protocol.MSG_RUNTIME, 1, payload))[0]
        runtime = hil_protocol.decode_runtime(message)
        self.assertIsNotNone(runtime)
        self.assertAlmostEqual(runtime["task_cpu_pct"]["tTractionCtrl"], 3.1)
        self.assertAlmostEqual(runtime["cpu_load_pct"], 12.0)
        self.assertEqual(runtime["kernel_task_count"], 13)

    def test_exec_and_counters_layout_matches_firmware(self) -> None:
        exec_max = [10 * (i + 1) for i in range(9)]       # 0.1 us units
        exec_avg = [5 * (i + 1) for i in range(9)]
        response = [100 + i for i in range(9)]
        payload = struct.pack("<9H9H9H3H", *exec_max, *exec_avg, *response, 123, 7, 3)
        self.assertEqual(len(payload), 60)
        message = hil_protocol.Parser().feed(hil_protocol.encode(hil_protocol.MSG_EXEC, 2, payload))[0]
        decoded = hil_protocol.decode_exec(message)
        self.assertIsNotNone(decoded)
        self.assertEqual(decoded["tasks"][2]["name"], "tTractionCtrl")
        self.assertAlmostEqual(decoded["tasks"][2]["exec_max_us"], 3.0)
        self.assertAlmostEqual(decoded["tasks"][2]["exec_avg_us"], 1.5)
        self.assertEqual(decoded["tasks"][2]["response_max_us"], 102)
        self.assertAlmostEqual(decoded["scheduler_lock_max_us"], 12.3)
        self.assertEqual((decoded["button_edges"], decoded["button_accepted"]), (7, 3))

        payload = struct.pack("<9I9H9BB", *range(1000, 1009), *range(20, 29), *range(1, 10), 0)
        self.assertEqual(len(payload), 64)
        message = hil_protocol.Parser().feed(hil_protocol.encode(hil_protocol.MSG_EXEC_COUNTERS, 3, payload))[0]
        counters = hil_protocol.decode_counters(message)
        self.assertIsNotNone(counters)
        self.assertEqual(counters["tasks"][0]["activations"], 1000)
        self.assertAlmostEqual(counters["tasks"][0]["mutex_hold_max_us"], 2.0)
        self.assertEqual(counters["tasks"][8]["mutex_wait_max_us"], 9)

    def test_isr_message_layout_matches_firmware(self) -> None:
        # EcuIsrPayload: 5H isr_max_01us, 5I count, H bytes, I ok, 2H errors, 2B
        payload = struct.pack("<5H5IHI2H2B", 52, 31, 18, 25, 9,
                              1000, 2, 10, 4500, 300000, 44, 3000, 4, 2, 0x03, 0)
        self.assertEqual(len(payload), 42)
        decoded = hil_protocol.decode_isr(hil_protocol.HilMessage(0x89, 0, payload))
        self.assertEqual(decoded["isrs"][0], {"name": "FDCAN1_IT0", "max_us": 5.2,
                                              "count": 1000})
        self.assertEqual(decoded["hil_rx_bytes_max"], 44)
        self.assertEqual(decoded["hil_rx_crc_errors"], 4)
        self.assertEqual(decoded["build"], {"optimised": True, "test_overrun": True,
                                            "wheel_src_hil": False})

    def test_actuator_echoes_plant_sequence(self) -> None:
        old = hil_protocol.HilMessage(hil_protocol.MSG_ACTUATOR_COMMAND, 1,
                                      struct.pack("<2fII", 40.0, 0.1, 4, 9))
        self.assertNotIn("input_sequence", hil_protocol.decode_actuator(old))
        new = hil_protocol.HilMessage(hil_protocol.MSG_ACTUATOR_COMMAND, 1,
                                      struct.pack("<2fIII", 40.0, 0.1, 4, 9, 1234))
        decoded = hil_protocol.decode_actuator(new)
        self.assertEqual(decoded["input_sequence"], 1234)
        self.assertAlmostEqual(decoded["torque_limit_pct"], 40.0)

    def test_plant_flags_travel_in_plant_state(self) -> None:
        frame = hil_protocol.encode_plant_state(1.0, 1.0, 0.0, 0.0, 0.2,
                                                FLAG_LOW_MU_EVENT | FLAG_TYRE_OVERHEAT, 1)
        message = hil_protocol.Parser().feed(frame)[0]
        flags = struct.unpack("<5fII", message.payload)[5]
        self.assertEqual(flags, 0b011)


class DynamicsTests(unittest.TestCase):
    def test_slip_event_activates_virtual_control(self) -> None:
        model = VehicleModel("formula", "wet_exit")
        model.autopilot = False
        model.vehicle_speed_mps = 20.0
        model.inject_slip(1.0)
        for _ in range(80):
            model.step(0.01)
        snapshot = model.snapshot()
        self.assertTrue(snapshot["control_active"])
        self.assertLess(snapshot["torque_limit_pct"], snapshot["throttle_pct"])
        self.assertGreater(snapshot["wheels"][2]["slip_pct"], 12.0)

    def test_tsc1_limit_caps_torque_instead_of_scaling_it(self) -> None:
        model = VehicleModel("formula", "launch")
        model.autopilot = False
        model.throttle_pct = 60.0
        model.step(0.01, external_torque_limit=100.0)
        self.assertAlmostEqual(model.actual_torque_pct, 60.0)
        model.step(0.01, external_torque_limit=40.0, external_active=True)
        self.assertAlmostEqual(model.actual_torque_pct, 40.0)

    def test_uncontrolled_wheelspin_overheats_tyres(self) -> None:
        controlled = VehicleModel("formula", "wet_exit")
        uncontrolled = VehicleModel("formula", "wet_exit")
        for model in (controlled, uncontrolled):
            model.autopilot = False
            model.throttle_pct = 100.0
        for _ in range(1500):
            controlled.step(0.01)
            uncontrolled.step(0.01, external_torque_limit=100.0)
        self.assertFalse(controlled.flags & FLAG_TYRE_OVERHEAT)
        self.assertTrue(uncontrolled.flags & FLAG_TYRE_OVERHEAT)
        self.assertGreater(controlled.vehicle_speed_mps, uncontrolled.vehicle_speed_mps)

    def test_ecu_timeout_and_low_mu_flags(self) -> None:
        model = VehicleModel("formula", "launch")
        model.inject_slip(0.5)
        model.step(0.01, external_torque_limit=100.0, ecu_timeout=True)
        self.assertTrue(model.flags & FLAG_LOW_MU_EVENT)
        self.assertTrue(model.flags & FLAG_ECU_TIMEOUT)

    def test_autopilot_lap_script(self) -> None:
        self.assertEqual(lap_target(0.0), (330.0, 0.0))
        self.assertEqual(lap_target(LAP_LENGTH_M + 1.0), (330.0, 0.0))
        model = VehicleModel("gt3", "launch")
        for _ in range(3000):
            model.step(0.01)
        self.assertGreater(model.distance_m, 500.0)
        self.assertLess(abs(model.lateral_g), 4.8)

    def test_all_profiles_remain_finite(self) -> None:
        for profile in ("formula", "gt3", "rally"):
            model = VehicleModel(profile, "launch")
            for _ in range(300):
                model.step(0.01)
            snapshot = model.snapshot()
            self.assertGreaterEqual(snapshot["vehicle_speed_kph"], 0.0)
            self.assertLessEqual(snapshot["vehicle_speed_kph"], model.profile.max_speed_kph)


class CrashTests(unittest.TestCase):
    """Extra: airbag messages and the virtual stand-in."""

    def test_crash_messages_match_firmware_layout(self) -> None:
        payload = struct.pack("<6B3h2H2h7HI", 1, 0x68, 0b0111, 3, 1, 0,
                              -1000, 20, 1010, 350, 1180, -900, 12, 9, 240,
                              2, 1, 1, 0, 0, 5000)
        self.assertEqual(len(payload), 38)
        crash = hil_protocol.decode_crash(
            hil_protocol.HilMessage(hil_protocol.MSG_CRASH, 0, payload))
        assert crash is not None
        self.assertEqual(crash["sensor"], "ok")
        self.assertTrue(crash["armed"] and crash["deployed"] and crash["test_pulse"])
        self.assertEqual((crash["deployed_mask"], crash["directions"]), (3, 1))
        self.assertEqual(crash["event_dv_mps"], [-0.9, 0.012])
        self.assertEqual((crash["event_ms"], crash["deploy_latency_us"]), (9, 240))
        self.assertEqual(crash["samples"], 5000)
        task = hil_protocol.decode_crash_task(hil_protocol.HilMessage(
            hil_protocol.MSG_CRASH_TASK, 0,
            struct.pack("<I10HI", 10, 1200, 905, 410, 1500, 120, 14, 30, 4, 52, 31, 5000)))
        assert task is not None
        self.assertEqual((task["exec_max_us"], task["cpu_pct"]), (90.5, 1.4))

    def test_crash_command_frame(self) -> None:
        frame = hil_protocol.encode_crash_command(
            hil_protocol.CRASH_CMD_TEST_PULSE, 5, 20, -12.0, 3.0)
        message, = hil_protocol.Parser().feed(frame)
        self.assertEqual(message.message_type, hil_protocol.MSG_EVENT)
        self.assertEqual(struct.unpack("<BBhh", message.payload), (1, 20, -1200, 300))

    def test_virtual_crash_deploys_stops_and_rearms(self) -> None:
        for kind, (_, _, _, directions, airbags) in CRASH_PULSES.items():
            engine = SimulationEngine()
            engine.command({"action": "crash", "kind": kind})
            self.assertFalse(engine.crash_status()["deployed"], "parked: not armed")
            engine.model.vehicle_speed_mps = 30.0
            engine.command({"action": "crash", "kind": kind})
            for i in range(60):
                engine._step(1000.0 + i * 0.01)
            status = engine.crash_status()
            self.assertEqual(status["deployed_mask"], airbags)
            self.assertEqual(status["directions"], directions)
            self.assertEqual(engine.model.crashed, bool(airbags))
            if airbags:
                self.assertEqual(engine.model.vehicle_speed_mps, 0.0)
                engine.command({"action": "rearm"})
                engine._step(1001.0)
                self.assertFalse(engine.model.crashed)


class Tsc1MonitorTests(unittest.TestCase):
    def test_late_and_timeout_counting(self) -> None:
        monitor = Tsc1Monitor()
        for t in (0.0, 0.010, 0.020, 0.040):      # last gap is 20 ms: late
            monitor.arrival(t)
        self.assertEqual(monitor.late, 1)
        self.assertFalse(monitor.check_timeout(0.100))
        self.assertTrue(monitor.check_timeout(0.200))
        self.assertFalse(monitor.check_timeout(0.300))   # same episode
        self.assertEqual(monitor.timeouts, 1)


if __name__ == "__main__":
    unittest.main()
