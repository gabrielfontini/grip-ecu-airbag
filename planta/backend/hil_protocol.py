"""Binary VCP protocol compatible with traction_ecu/Core/Src/hil_protocol.c."""

from __future__ import annotations

from dataclasses import dataclass
import struct

SOF = b"\xA5\x5A"
VERSION = 1
MAX_PAYLOAD = 64
MSG_PLANT_STATE = 0x01
MSG_ACTUATOR_COMMAND = 0x81
MSG_DIAGNOSTICS = 0x82
MSG_TIMING = 0x83
MSG_RUNTIME = 0x84
MSG_EXEC = 0x85
MSG_EXEC_COUNTERS = 0x86
MSG_ISR_TIMING = 0x89          # M3
MSG_EVENT = 0x02               # extra: crash test pulse / rearm (PC -> ECU)
MSG_CRASH = 0x87               # extra: airbag status
MSG_CRASH_TASK = 0x88          # extra: tCrash measurements
TASK_NAMES = ("tCanRx", "tEstimator", "tTractionCtrl", "tCanTx", "tSafety",
              "tDiagnostics", "tHilRx", "tHilCtrl", "tHilTx")
ISR_NAMES = ("FDCAN1_IT0", "FDCAN1_IT1", "EXTI15_10 (B1)", "LPUART1", "TIM6")


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(message_type: int, sequence: int, payload: bytes) -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("HIL payload exceeds 64 bytes")
    body = bytes((VERSION, message_type, len(payload), sequence & 0xFF)) + payload
    return SOF + body + struct.pack("<H", crc16(body))


def encode_plant_state(vehicle_speed_mps: float, driven_wheel_speed_mps: float,
                       driver_demand_pct: float, engine_torque_pct: float,
                       road_friction: float, flags: int, sequence: int) -> bytes:
    payload = struct.pack("<5fII", vehicle_speed_mps, driven_wheel_speed_mps,
                          driver_demand_pct, engine_torque_pct, road_friction,
                          flags, sequence)
    return encode(MSG_PLANT_STATE, sequence, payload)


CRASH_CMD_TEST_PULSE, CRASH_CMD_REARM = 1, 2


def encode_crash_command(kind: int, sequence: int, duration_ms: int = 0,
                         ax_g: float = 0.0, ay_g: float = 0.0) -> bytes:
    payload = struct.pack("<BBhh", kind, duration_ms,
                          round(ax_g * 100.0), round(ay_g * 100.0))
    return encode(MSG_EVENT, sequence, payload)


@dataclass
class HilMessage:
    message_type: int
    sequence: int
    payload: bytes


class Parser:
    def __init__(self) -> None:
        self.buffer = bytearray()
        self.crc_errors = 0
        self.length_errors = 0

    def feed(self, data: bytes) -> list[HilMessage]:
        self.buffer.extend(data)
        messages: list[HilMessage] = []
        while True:
            start = self.buffer.find(SOF)
            if start < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer[-1:] == SOF[:1] else b""
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < 8:
                break
            version, message_type, length, sequence = self.buffer[2:6]
            if version != VERSION or length > MAX_PAYLOAD:
                self.length_errors += 1
                del self.buffer[0]
                continue
            frame_length = 8 + length
            if len(self.buffer) < frame_length:
                break
            body = bytes(self.buffer[2:6 + length])
            received_crc = struct.unpack_from("<H", self.buffer, 6 + length)[0]
            if crc16(body) == received_crc:
                messages.append(HilMessage(message_type, sequence, body[4:]))
                del self.buffer[:frame_length]
            else:
                self.crc_errors += 1
                del self.buffer[0]
        return messages


def decode_actuator(message: HilMessage) -> dict[str, float | int] | None:
    """0x81. Firmware >= M2 appends the sequence of the plant data used
    (input_sequence), which lets the plant time each frame end to end."""
    if message.message_type != MSG_ACTUATOR_COMMAND or len(message.payload) not in (16, 20):
        return None
    torque, slip, flags, control_sequence = struct.unpack_from("<2fII", message.payload)
    result: dict[str, float | int] = {"torque_limit_pct": torque, "slip": slip,
                                      "flags": flags, "control_sequence": control_sequence}
    if len(message.payload) == 20:
        result["input_sequence"] = struct.unpack_from("<I", message.payload, 16)[0]
    return result


def decode_diagnostics(message: HilMessage) -> dict[str, object] | None:
    if message.message_type != MSG_DIAGNOSTICS or len(message.payload) != 64:
        return None
    values = struct.unpack("<9I2H9H3H", message.payload)
    return {
        "uptime_ms": values[0], "system_flags": values[1],
        "free_heap_bytes": values[2], "minimum_free_heap_bytes": values[3],
        "can_rx_frames": values[4], "can_rx_losses": values[5],
        "can_tx_frames": values[6], "can_tx_timeouts": values[7],
        "button_latency_us_max": values[8], "control_wcet_us": values[9],
        "estimator_wcet_us": values[10], "stack_high_water": list(values[11:20]),
        "hil_message_losses": values[20], "hil_uart_dropped_bytes": values[21],
        "hil_uart_tx_timeouts": values[22],
    }



def decode_timing(message: HilMessage) -> dict[str, object] | None:
    """Per-task WCET/jitter and end-to-end latency (firmware EcuTimingPayload)."""
    if message.message_type != MSG_TIMING or len(message.payload) != 64:
        return None
    values = struct.unpack("<9H9H4I4B2I", message.payload)
    return {
        "tasks": [
            {"name": name, "wcet_us": values[i], "jitter_us": values[9 + i]}
            for i, name in enumerate(TASK_NAMES)
        ],
        "e2e_latency_us_max": values[18],
        "e2e_latency_us_last": values[19],
        "can_bus_off_events": values[20],
        "can_bus_off_recoveries": values[21],
        "can_tec": values[22],
        "can_rec": values[23],
        "can_last_error_code": values[24],
        "can_error_passive": bool(values[25] & 0x01),
        "can_bus_off": bool(values[25] & 0x02),
        "control_activations": values[26],
        "control_deadline_misses": values[27],
    }


def decode_runtime(message: HilMessage) -> dict[str, object] | None:
    """FreeRTOS run-time statistics share (firmware EcuRuntimePayload)."""
    if message.message_type != MSG_RUNTIME or len(message.payload) != 30:
        return None
    values = struct.unpack("<I9H4H", message.payload)
    return {
        "window_us": values[0],
        "task_cpu_pct": {name: values[1 + i] / 10.0 for i, name in enumerate(TASK_NAMES)},
        "idle_pct": values[10] / 10.0,
        "timer_task_pct": values[11] / 10.0,
        "other_pct": values[12] / 10.0,
        "cpu_load_pct": 100.0 - values[10] / 10.0,
        "kernel_task_count": values[13],
    }


def decode_exec(message: HilMessage) -> dict[str, object] | None:
    """0x85: C max/mean (preemption excluded) and R max per task (EcuExecPayload)."""
    if message.message_type != MSG_EXEC or len(message.payload) != 60:
        return None
    values = struct.unpack("<9H9H9H3H", message.payload)
    return {
        "tasks": [
            {"name": name, "exec_max_us": values[i] / 10.0,
             "exec_avg_us": values[9 + i] / 10.0, "response_max_us": values[18 + i]}
            for i, name in enumerate(TASK_NAMES)
        ],
        "scheduler_lock_max_us": values[27] / 10.0,
        "button_edges": values[28],
        "button_accepted": values[29],
    }


def decode_counters(message: HilMessage) -> dict[str, object] | None:
    """0x86: activations and state_mutex blocking per task (EcuCountersPayload)."""
    if message.message_type != MSG_EXEC_COUNTERS or len(message.payload) != 64:
        return None
    values = struct.unpack("<9I9H9BB", message.payload)
    return {
        "tasks": [
            {"name": name, "activations": values[i],
             "mutex_hold_max_us": values[9 + i] / 10.0,
             "mutex_wait_max_us": values[18 + i]}
            for i, name in enumerate(TASK_NAMES)
        ],
        "mutex_timeouts": values[27],
    }


def decode_isr(message: HilMessage) -> dict[str, object] | None:
    """0x89: longest handler and entries per ISR (DWT), tHilRx parser counters
    and build flags (EcuIsrPayload)."""
    if message.message_type != MSG_ISR_TIMING or len(message.payload) != 42:
        return None
    values = struct.unpack("<5H5IHI2H2B", message.payload)
    flags = values[14]
    return {
        "isrs": [{"name": name, "max_us": values[i] / 10.0, "count": values[5 + i]}
                 for i, name in enumerate(ISR_NAMES)],
        "hil_rx_bytes_max": values[10],
        "hil_rx_frames_ok": values[11],
        "hil_rx_crc_errors": values[12],
        "hil_rx_header_errors": values[13],
        "build": {"optimised": bool(flags & 1), "test_overrun": bool(flags & 2),
                  "wheel_src_hil": bool(flags & 4)},
    }


SENSOR_STATES = ("absent", "ok", "no_int")


def decode_crash(message: HilMessage) -> dict[str, object] | None:
    """0x87: airbag status (firmware EcuCrashPayload)."""
    if message.message_type != MSG_CRASH or len(message.payload) != 38:
        return None
    v = struct.unpack("<6B3h2H2h7HI", message.payload)
    return {
        "sensor": SENSOR_STATES[v[0]] if v[0] < len(SENSOR_STATES) else str(v[0]),
        "who_am_i": v[1],
        "armed": bool(v[2] & 1), "deployed": bool(v[2] & 2),
        "test_pulse": bool(v[2] & 4), "in_event": bool(v[2] & 8),
        "deployed_mask": v[3], "directions": v[4],
        "accel_g": [v[6] / 1000.0, v[7] / 1000.0, v[8] / 1000.0],
        "window_peak_g": v[9] / 100.0, "event_peak_g": v[10] / 100.0,
        "event_dv_mps": [v[11] / 1000.0, v[12] / 1000.0],
        "event_ms": v[13], "deploy_latency_us": v[14],
        "rejected_events": v[15], "unarmed_events": v[16], "deployments": v[17],
        "i2c_errors": v[18], "fifo_resets": v[19], "samples": v[20],
    }


def decode_crash_task(message: HilMessage) -> dict[str, object] | None:
    """0x88: tCrash figures, same meaning as 0x82-0x86 for the other tasks."""
    if message.message_type != MSG_CRASH_TASK or len(message.payload) != 28:
        return None
    v = struct.unpack("<I10HI", message.payload)
    return {
        "name": "tCrash", "activations": v[0], "wcet_us": v[1],
        "exec_max_us": v[2] / 10.0, "exec_avg_us": v[3] / 10.0,
        "response_max_us": v[4], "stack_high_water": v[5],
        "cpu_pct": v[6] / 10.0, "mutex_hold_max_us": v[7] / 10.0,
        "mutex_wait_max_us": v[8],
        "isr_gy521_max_us": v[9] / 10.0, "isr_i2c3_max_us": v[10] / 10.0,
        "isr_gy521_count": v[11],
    }


DECODERS = {
    MSG_CRASH: ("crash", decode_crash),
    MSG_CRASH_TASK: ("crash_task", decode_crash_task),
    MSG_DIAGNOSTICS: ("diagnostics", decode_diagnostics),
    MSG_TIMING: ("timing", decode_timing),
    MSG_RUNTIME: ("runtime", decode_runtime),
    MSG_EXEC: ("exec", decode_exec),
    MSG_EXEC_COUNTERS: ("counters", decode_counters),
    MSG_ISR_TIMING: ("isr", decode_isr),
}
