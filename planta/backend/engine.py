"""100 Hz simulation orchestrator and state shared with the dashboard API."""

from __future__ import annotations

from collections import Counter, deque
import csv
from dataclasses import dataclass, asdict
import json
from pathlib import Path
import threading
import time
from typing import Any, TextIO

from .dynamics import PROFILES, SCENARIOS, VehicleModel, clamp
from .io_adapters import SerialHilAdapter, SocketCanAdapter
from . import hil_protocol, j1939

STEP_S = 0.010
HRW_PERIOD_S = 0.020
EEC1_PERIOD_S = 0.020
EBC2_PERIOD_S = 0.100
HIL_PERIOD_S = 0.010
HISTORY_PERIOD_S = 0.050

TSC1_PERIOD_S = 0.010
TSC1_LATE_S = 0.015          # 1.5 T: a late command counts as a deadline miss
TSC1_TIMEOUT_S = 0.100       # plant falls back to driver demand after this

# ECU system flags (firmware ecu_types.h) that mean "the torque limit is in
# force" when the command arrives over the HIL link (0x81) instead of TSC1.
ECU_EVT_TC_ACTIVE = 1 << 2
ECU_EVT_MANUAL_INHIBIT = 1 << 4
ECU_EVT_SENSOR_STALE = 1 << 5
ECU_EVT_CAN_BUS_OFF = 1 << 6
ECU_EVT_CRASH = 1 << 8
HIL_LIMIT_ACTIVE = (ECU_EVT_TC_ACTIVE | ECU_EVT_MANUAL_INHIBIT |
                    ECU_EVT_SENSOR_STALE | ECU_EVT_CAN_BUS_OFF |
                    ECU_EVT_CRASH)

# Extra (airbag): bits of 0x87 and the bench test pulses sent in 0x02.
AIRBAGS = {1: "motorista", 2: "passageiro", 4: "lateral/cortina esquerda",
           8: "lateral/cortina direita", 16: "pré-tensionador do cinto"}
CRASH_DIRECTIONS = {1: "frontal", 2: "traseira", 4: "lateral esquerda",
                    8: "lateral direita"}
# kind: (ax peak g, ay peak g, duration ms, directions, airbags). X forward,
# Y left: the car is accelerated away from the hit side.
CRASH_PULSES: dict[str, tuple[float, float, int, int, int]] = {
    "front": (-12.0, 0.0, 20, 1, 3),
    "rear": (12.0, 0.0, 20, 2, 16),
    "left": (0.0, -12.0, 20, 4, 4),
    "right": (0.0, 12.0, 20, 8, 8),
    "oblique": (-9.0, -9.0, 20, 5, 7),
    "bump": (-10.0, 0.0, 3, 0, 0),
}
CRASH_ARM_KPH = 10.0         # same threshold as the firmware
REARM_RETRY_S = 0.100
REARM_WINDOW_S = 2.0


def bit_names(mask: int, names: dict[int, str]) -> str:
    return ", ".join(name for bit, name in names.items() if mask & bit) or "nenhum"


# Classical CAN, 29-bit ID, 8 data bytes: 131 bits + ~10% worst-case stuffing.
EXT_FRAME_BITS = 144
BITRATE = 500_000

CSV_FIELDS = (
    "t_s", "source", "speed_kph", "fl_kph", "fr_kph", "rl_kph", "rr_kph",
    "slip_rl_pct", "slip_rr_pct", "throttle_pct", "torque_limit_pct",
    "actual_torque_pct", "tc_active", "plant_flags", "tsc1_age_ms",
    "tyre_rl_c", "tyre_rr_c", "road_mu", "crashed",
)


@dataclass
class Alert:
    timestamp: float
    severity: str
    title: str
    detail: str


class Tsc1Monitor:
    """Deadline monitor for the ECU command, seen from the plant side."""

    def __init__(self) -> None:
        self.received = 0
        self.late = 0
        self.timeouts = 0
        self.last_arrival: float | None = None
        self.max_interval_s = 0.0
        self.max_age_s = 0.0          # sampled every plant step, right after polling
        self.intervals_ms: deque[float] = deque(maxlen=120)
        self._timed_out = False

    def arrival(self, now: float) -> None:
        if self.last_arrival is not None:
            interval = now - self.last_arrival
            self.intervals_ms.append(interval * 1000.0)
            self.max_interval_s = max(self.max_interval_s, interval)
            if interval > TSC1_LATE_S:
                self.late += 1
        self.last_arrival = now
        self.received += 1
        self._timed_out = False

    def age(self, now: float) -> float:
        return float("inf") if self.last_arrival is None else now - self.last_arrival

    def sample_age(self, now: float) -> float:
        age = self.age(now)
        if age != float("inf"):
            self.max_age_s = max(self.max_age_s, age)
        return age

    def check_timeout(self, now: float) -> bool:
        """True once per timeout episode."""
        if self.last_arrival is not None and not self._timed_out and \
                self.age(now) > TSC1_TIMEOUT_S:
            self._timed_out = True
            self.timeouts += 1
            return True
        return False

    def snapshot(self, now: float) -> dict[str, Any]:
        age = self.age(now)
        return {
            "received": self.received,
            "late": self.late,
            "timeouts": self.timeouts,
            "age_ms": None if age == float("inf") else age * 1000.0,
            "age_max_ms": self.max_age_s * 1000.0,
            "max_interval_ms": self.max_interval_s * 1000.0,
            "intervals_ms": list(self.intervals_ms)[-60:],
        }


class SimulationEngine:
    def __init__(self, can_interface: str | None = None,
                 serial_port: str | None = None,
                 csv_path: str | None = None,
                 actuator: str = "can",
                 ecu_log_path: str | None = None) -> None:
        self.lock = threading.RLock()
        self.model = VehicleModel()
        self.can = SocketCanAdapter(can_interface)
        self.hil = SerialHilAdapter(serial_port)
        if actuator not in ("can", "hil"):
            raise ValueError("actuator must be 'can' or 'hil'")
        self.actuator = actuator
        self.frames: deque[j1939.CanFrame] = deque(maxlen=80)
        self.frame_counts: Counter[str] = Counter()
        self._bus_window: deque[tuple[float, str]] = deque()
        self.alerts: deque[Alert] = deque(maxlen=30)
        self.history: deque[dict[str, float]] = deque(maxlen=300)
        self.rx_count = 0
        self.tx_count = 0
        self.loss_count = 0
        self.tsc1 = Tsc1Monitor()
        self.external_limit = 100.0
        self.external_active = False
        self.last_status: dict[str, float | int] = {}
        self.started_at = time.monotonic()
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._previous_tc = False
        self._virtual_crash: dict[str, Any] = {}
        self._crash_seen: dict[str, Any] = {}
        self._rearm_until = self._next_rearm = 0.0
        self._previous_overheat = False
        self._no_ecu_reported = False
        # E3: the plant stops publishing HRW/EEC1/EBC2 (sensor loss) and
        # measures how long the ECU takes to send TSC1 with a 0 % limit.
        self._can_muted_until = 0.0
        self.fault_log: list[dict[str, Any]] = []
        self._mute_pending: dict[str, Any] | None = None
        self._next_hrw = self._next_eec1 = self._next_ebc2 = 0.0
        self._next_hil = self._next_history = self._next_virtual_tsc = 0.0
        self._csv_file: TextIO | None = None
        self._csv: Any = None
        if csv_path:
            path = Path(csv_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            self._csv_file = path.open("w", newline="", encoding="utf-8")
            self._csv = csv.writer(self._csv_file)
            self._csv.writerow(CSV_FIELDS)
        self._ecu_log: TextIO | None = None
        if ecu_log_path is None and csv_path:
            ecu_log_path = str(Path(csv_path).with_suffix("")) + "_ecu.jsonl"
        if ecu_log_path and self.hil.connected:
            path = Path(ecu_log_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            self._ecu_log = path.open("w", encoding="utf-8")
            self.hil.on_message = self._log_ecu_message
        self.ecu_log_path = ecu_log_path if self._ecu_log else None
        self._append_startup_alerts(csv_path)

    @property
    def link(self) -> str | None:
        """Where the ECU command comes from: TSC1 over CAN, 0x81 over the
        HIL VCP (fallback without CAN), or None (built-in virtual ECU)."""
        if self.actuator == "hil":
            return "hil" if self.hil.connected else None
        return "can" if self.can.connected else None

    @property
    def hardware(self) -> bool:
        return self.link is not None

    def _log_ecu_message(self, kind: str, decoded: dict[str, object]) -> None:
        if self._ecu_log is None:
            return
        record = {"t_s": round(time.monotonic() - self.started_at, 4), "kind": kind,
                  "data": {k: v for k, v in decoded.items() if k != "received_at"}}
        self._ecu_log.write(json.dumps(record, ensure_ascii=False) + "\n")

    def _append_startup_alerts(self, csv_path: str | None) -> None:
        if self.can.error:
            self._alert("warning", "CAN em modo virtual", self.can.error)
        if self.hil.error:
            self._alert("warning", "HIL serial indisponível", self.hil.error)
        if csv_path:
            self._alert("info", "Gravando CSV", csv_path)
        mode = {"can": f"SocketCAN {self.can.interface}",
                "hil": "ECU pela VCP (0x81, sem CAN)"}.get(self.link or "", "ECU virtual")
        self._alert("info", "Sessão pronta", f"Planta a 100 Hz · {mode}.")

    def _alert(self, severity: str, title: str, detail: str) -> None:
        self.alerts.appendleft(Alert(time.monotonic() - self.started_at,
                                     severity, title, detail))

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="vehicle-model", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        self.can.close()
        self.hil.close()
        if self._csv_file is not None:
            self._csv_file.close()
            self._csv_file = None
        if self._ecu_log is not None:
            self._ecu_log.close()
            self._ecu_log = None

    # ------------------------------------------------------------------ CAN

    def _record_frame(self, now: float, direction: str, identifier: int,
                      data: bytes, name: str) -> None:
        self.frames.appendleft(j1939.CanFrame(identifier, data, name, direction,
                                              now - self.started_at))
        self.frame_counts[name] += 1
        self._bus_window.append((now, name))
        if direction == "RX":
            self.rx_count += 1
        else:
            self.tx_count += 1

    def _publish(self, now: float, name: str, frame: tuple[int, bytes]) -> None:
        identifier, data = frame
        if self.can.connected and not self.can.send(identifier, data):
            self.loss_count += 1
        self._record_frame(now, "RX", identifier, data, name)

    @staticmethod
    def _due(now: float, next_time: float, period: float) -> tuple[bool, float]:
        """Fixed-phase scheduler: keeps the period without cumulative drift."""
        if now + 1e-4 < next_time:
            return False, next_time
        next_time += period
        if next_time < now:          # fell behind (host stalled): resync
            next_time = now + period
        return True, next_time

    def _send_vehicle_can(self, now: float, snapshot: dict[str, Any]) -> None:
        if now < self._can_muted_until:
            return
        wheel_speeds = [wheel["speed_kph"] for wheel in snapshot["wheels"]]
        due, self._next_hrw = self._due(now, self._next_hrw, HRW_PERIOD_S)
        if due:
            self._publish(now, "HRW", j1939.encode_hrw(wheel_speeds))
        due, self._next_eec1 = self._due(now, self._next_eec1, EEC1_PERIOD_S)
        if due:
            self._publish(now, "EEC1", j1939.encode_eec1(
                snapshot["throttle_pct"], snapshot["actual_torque_pct"],
                snapshot["engine_rpm"]))
        due, self._next_ebc2 = self._due(now, self._next_ebc2, EBC2_PERIOD_S)
        if due:
            self._publish(now, "EBC2", j1939.encode_ebc2(wheel_speeds))

    def _poll_ecu_can(self, now: float) -> None:
        for arrived, identifier, data in self.can.receive(limit=40):
            tsc1 = j1939.decode_tsc1(identifier, data)
            if tsc1 is not None:
                self.external_active, self.external_limit = tsc1
                self.tsc1.arrival(arrived)
                pending = self._mute_pending
                if pending is not None and tsc1[0] and tsc1[1] <= 0.0:
                    pending["zero_limit_after_ms"] = round(
                        (arrived - pending["last_frame_at"]) * 1000.0, 1)
                    pending["zero_limit_after_mute_ms"] = round(
                        (arrived - pending["muted_at"]) * 1000.0, 1)
                    self._mute_pending = None
                self._record_frame(now, "TX", identifier, data, "TSC1")
                continue
            status = j1939.decode_tc_status(identifier, data)
            if status is not None:
                self.last_status = status
                self._record_frame(now, "TX", identifier, data, "TC STAT")

    def _poll_ecu_hil(self) -> None:
        """Fallback link: the 0x81 actuator frame plays the role of TSC1."""
        for arrived, actuator in self.hil.new_actuators:
            self.external_limit = float(actuator["torque_limit_pct"])
            self.external_active = bool(int(actuator["flags"]) & HIL_LIMIT_ACTIVE)
            self.tsc1.arrival(arrived)
        self.hil.new_actuators.clear()

    def _record_virtual_ecu_frames(self, now: float, snapshot: dict[str, Any]) -> None:
        due, self._next_virtual_tsc = self._due(now, self._next_virtual_tsc, TSC1_PERIOD_S)
        if not due:
            return
        enabled = bool(snapshot["control_active"] or snapshot["failsafe_active"])
        data = bytearray(b"\xFF" * 8)
        data[0] = 0xC3 if enabled else 0xC0
        if enabled:
            data[3] = int(clamp(round(snapshot["torque_limit_pct"] + 125.0), 0, 250))
        identifier = j1939.build_identifier(3, j1939.PGN_TSC1,
                                            j1939.SA_ENGINE, j1939.SA_TRACTION_ECU)
        self.tsc1.arrival(now)
        self._record_frame(now, "TX", identifier, bytes(data), "TSC1")

    def _bus_rates(self, now: float) -> tuple[float, dict[str, int]]:
        """Bus load (%) and frames per second per message over the last 1 s."""
        while self._bus_window and now - self._bus_window[0][0] > 1.0:
            self._bus_window.popleft()
        rates = Counter(name for _, name in self._bus_window)
        return 100.0 * len(self._bus_window) * EXT_FRAME_BITS / BITRATE, dict(rates)

    # ----------------------------------------------------------------- loop

    def _step(self, now: float) -> None:
        if self.link == "hil":
            self.hil.poll()
            self._poll_ecu_hil()
        elif self.can.connected:
            self._poll_ecu_can(now)
        if self.hardware:
            timeout = self.tsc1.age(now) > TSC1_TIMEOUT_S
            if self.tsc1.check_timeout(now):
                self._alert("critical", "ECU sem resposta",
                            "Nenhum TSC1 nos últimos 100 ms: planta usa a "
                            "demanda do motorista sem limite.")
            elif self.tsc1.received == 0 and not self._no_ecu_reported and \
                    now - self.started_at > 1.0:
                self._no_ecu_reported = True
                where = (f"em {self.can.interface}. Confira firmware, transceiver "
                         "e bitrate 500k." if self.link == "can" else
                         "pela VCP. Grave o firmware com WHEEL_SRC=hil.")
                self._alert("critical", "Nenhum comando da ECU", f"A NUCLEO não respondeu {where}")
            self.model.step(STEP_S, 100.0 if timeout else self.external_limit,
                            False if timeout else self.external_active,
                            ecu_timeout=timeout and self.tsc1.received > 0)
            self.model.control_source = "STM32 TIMEOUT" if timeout else "STM32G431"
        else:
            self.model.step(STEP_S)

        self._update_crash(now)
        snapshot = self.model.snapshot()
        self._send_vehicle_can(now, snapshot)
        if not self.hardware and self.model.running:
            self._record_virtual_ecu_frames(now, snapshot)

        if self.hil.connected:
            due, self._next_hil = self._due(now, self._next_hil, HIL_PERIOD_S)
            if due:
                self.hil.send_plant(snapshot, self.model.sequence)
        self.hil.poll()
        if self.link != "hil":
            self.hil.new_actuators.clear()

        due, self._next_history = self._due(now, self._next_history, HISTORY_PERIOD_S)
        if due:
            self.history.append({
                "time": snapshot["elapsed_s"],
                "speed": snapshot["vehicle_speed_kph"],
                "wheel": max(wheel["speed_kph"] for wheel in snapshot["wheels"]),
                "slip": max(wheel["slip_pct"] for wheel in snapshot["wheels"]),
                "torque": snapshot["torque_limit_pct"],
            })
        if self._csv is not None and self.model.running:
            self._write_csv(now, snapshot)
        self._raise_alerts(snapshot)

    # ------------------------------------------------------ extra: airbag

    def crash_status(self) -> dict[str, Any]:
        """0x87 from the NUCLEO, or the stand-in of the virtual ECU."""
        if self.hil.connected:
            return dict(self.hil.last_crash)
        if not self._virtual_crash:
            self._virtual_crash = {
                "sensor": "virtual", "who_am_i": 0, "armed": False, "deployed": False,
                "test_pulse": False, "in_event": False, "deployed_mask": 0,
                "directions": 0, "accel_g": [0.0, 0.0, 1.0], "window_peak_g": 0.0,
                "event_peak_g": 0.0, "event_dv_mps": [0.0, 0.0], "event_ms": 0,
                "deploy_latency_us": 0, "rejected_events": 0, "unarmed_events": 0,
                "deployments": 0, "i2c_errors": 0, "fifo_resets": 0, "samples": 0}
        status = self._virtual_crash
        status["armed"] = self.model.vehicle_speed_mps * 3.6 >= CRASH_ARM_KPH
        return dict(status)

    def inject_crash(self, kind: str) -> None:
        if kind not in CRASH_PULSES:
            raise ValueError(f"unknown crash: {kind}")
        ax, ay, duration, directions, airbags = CRASH_PULSES[kind]
        if self.hil.connected:
            self.hil.send_crash_command(hil_protocol.CRASH_CMD_TEST_PULSE,
                                        duration, ax, ay)
            return
        armed = self.crash_status()["armed"]
        status = self._virtual_crash
        status["event_peak_g"] = max(abs(ax), abs(ay))
        if not airbags:
            status["rejected_events"] += 1
        elif not armed:
            status["unarmed_events"] += 1
        elif not status["deployed"]:
            status.update(deployed=True, test_pulse=True, deployed_mask=airbags,
                          directions=directions)
            status["deployments"] += 1

    def rearm_crash(self) -> None:
        if self.hil.connected:
            # The ECU only accepts it with the car stopped; retry for a while.
            self._rearm_until = time.monotonic() + REARM_WINDOW_S
        elif self._virtual_crash:
            self._virtual_crash.update(deployed=False, deployed_mask=0, directions=0,
                                       test_pulse=False)

    def _update_crash(self, now: float) -> None:
        status = self.crash_status()
        if not status:
            return
        seen, self._crash_seen = self._crash_seen, status
        if status["deployed"] and now < self._rearm_until and now >= self._next_rearm:
            self._next_rearm = now + REARM_RETRY_S
            self.hil.send_crash_command(hil_protocol.CRASH_CMD_REARM)
        if status["deployed"] and not seen.get("deployed"):
            self.model.crash()
            source = "pulso de teste" if status["test_pulse"] else "acelerômetro"
            self._alert("critical",
                        f"Colisão {bit_names(status['directions'], CRASH_DIRECTIONS)}",
                        f"Airbags: {bit_names(status['deployed_mask'], AIRBAGS)} · "
                        f"{status['event_peak_g']:.1f} g · {source}.")
        elif seen.get("deployed") and not status["deployed"]:
            self._rearm_until = 0.0
            self.model.clear_crash()
            self._alert("success", "Airbags rearmados", "Torque liberado pela ECU.")
        if seen and status["rejected_events"] > seen["rejected_events"]:
            self._alert("info", "Impacto sem disparo",
                        f"Pico {status['event_peak_g']:.1f} g abaixo do critério de ΔV.")
        if seen and status["unarmed_events"] > seen["unarmed_events"]:
            self._alert("warning", "Impacto com airbag desarmado",
                        "Veículo abaixo de 10 km/h: nada disparado.")

    def _write_csv(self, now: float, snapshot: dict[str, Any]) -> None:
        wheels = snapshot["wheels"]
        age = self.tsc1.sample_age(now)
        self._csv.writerow((
            f"{snapshot['elapsed_s']:.3f}", snapshot["control_source"],
            f"{snapshot['vehicle_speed_kph']:.3f}",
            *(f"{wheel['speed_kph']:.3f}" for wheel in wheels),
            f"{wheels[2]['slip_pct']:.2f}", f"{wheels[3]['slip_pct']:.2f}",
            f"{snapshot['throttle_pct']:.1f}", f"{snapshot['torque_limit_pct']:.1f}",
            f"{snapshot['actual_torque_pct']:.1f}", int(snapshot["control_active"]),
            snapshot["plant_flags"], "" if age == float("inf") else f"{age * 1000.0:.1f}",
            f"{wheels[2]['temperature_c']:.1f}", f"{wheels[3]['temperature_c']:.1f}",
            f"{snapshot['road_friction']:.2f}", int(snapshot["crashed"]),
        ))

    def _raise_alerts(self, snapshot: dict[str, Any]) -> None:
        max_slip = max(wheel["slip_pct"] for wheel in snapshot["wheels"])
        if self.model.control_active and not self._previous_tc:
            self._alert("critical", "Controle de tração ativo",
                        f"Slip chegou a {max_slip:.1f}%; limite TSC1 aplicado.")
        elif not self.model.control_active and self._previous_tc:
            self._alert("success", "Tração recuperada",
                        "Slip retornou abaixo da histerese de 8%.")
        self._previous_tc = self.model.control_active
        overheat = snapshot["tyre_overheat"]
        if overheat and not self._previous_overheat:
            self._alert("critical", "Falha física: pneu superaquecido",
                        "Banda de rodagem acima de 140 °C; aderência reduzida 30%.")
        elif not overheat and self._previous_overheat:
            self._alert("success", "Pneu recuperado", "Temperatura abaixo de 110 °C.")
        self._previous_overheat = overheat

    def _run(self) -> None:
        deadline = time.monotonic()
        while not self._stop.is_set():
            with self.lock:
                self._step(time.monotonic())
            deadline += STEP_S
            delay = deadline - time.monotonic()
            if delay > 0:
                self._stop.wait(delay)
            else:
                deadline = time.monotonic()

    # ------------------------------------------------------------------ API

    def command(self, payload: dict[str, Any]) -> dict[str, Any]:
        with self.lock:
            action = payload.get("action", "set")
            if action == "start":
                self.model.running = True
            elif action == "pause":
                self.model.running = False
            elif action == "reset":
                deployed = bool(self.crash_status().get("deployed"))
                self.model.reset()
                self.history.clear()
                if deployed:         # stays parked until the ECU rearms
                    self.model.crash()
                    self.rearm_crash()
                # a sessão nova também zera o placar de prazo do TSC1
                self.tsc1 = Tsc1Monitor()
                self._alert("info", "Sessão reiniciada", "Estado dinâmico e histórico zerados.")
            elif action == "mute_can":
                duration = float(payload.get("duration_s", 1.0))
                now = time.monotonic()
                last_frame = max(self._next_hrw - HRW_PERIOD_S, now - HRW_PERIOD_S)
                self._can_muted_until = now + duration
                entry = {"test": "E3 sensor loss", "t_s": round(now - self.started_at, 3),
                         "duration_s": duration, "muted_at": now,
                         "last_frame_at": last_frame}
                self.fault_log.append(entry)
                self._mute_pending = entry
                self._alert("warning", "E3: CAN da planta mudo",
                            f"HRW/EEC1/EBC2 suspensos por {duration:.1f} s.")
            elif action == "inject_garbage":
                ok = self.hil.inject_garbage(int(payload.get("nbytes", 64)))
                self.fault_log.append({"test": "E6 HIL garbage",
                                       "t_s": round(time.monotonic() - self.started_at, 3),
                                       "ok": ok, "bytes_total": self.hil.garbage_bytes})
            elif action == "crash":
                self.inject_crash(str(payload.get("kind", "front")))
            elif action == "rearm":
                self.rearm_crash()
            elif action == "inject_slip":
                self.model.inject_slip(float(payload.get("duration_s", 1.8)))
                self._alert("warning", "Evento esporádico: placa de baixo μ",
                            "Aderência das rodas motrizes reduzida para 0,20.")
            if "profile" in payload:
                self.model.set_profile(str(payload["profile"]))
                self._alert("info", "Perfil alterado", self.model.profile.name)
            if "scenario" in payload:
                self.model.set_scenario(str(payload["scenario"]))
                self._alert("info", "Cenário carregado", SCENARIOS[self.model.scenario_key]["name"])
            if any(key in payload for key in ("throttle_pct", "brake_pct", "steering_deg")):
                self.model.autopilot = False
            if "autopilot" in payload:
                self.model.autopilot = bool(payload["autopilot"])
                if not self.model.autopilot:
                    self.model.brake_pct = 0.0
                    self.model.steering_deg = 0.0
            if "throttle_pct" in payload:
                self.model.throttle_pct = clamp(float(payload["throttle_pct"]), 0.0, 100.0)
            if "brake_pct" in payload:
                self.model.brake_pct = clamp(float(payload["brake_pct"]), 0.0, 100.0)
            if "steering_deg" in payload:
                self.model.steering_deg = clamp(float(payload["steering_deg"]), -30.0, 30.0)
            return self.snapshot()

    def snapshot(self, include_history: bool = True) -> dict[str, Any]:
        with self.lock:
            now = time.monotonic()
            bus_load, frame_rates = self._bus_rates(now)
            state = self.model.snapshot()
            state.update({
                "connected": {"can": self.can.connected, "hil": self.hil.connected},
                "can_interface": self.can.interface,
                "io_errors": [error for error in (self.can.error, self.hil.error) if error],
                "can_stats": {
                    "rx": self.rx_count, "tx": self.tx_count, "loss": self.loss_count,
                    "bus_load_pct": bus_load,
                },
                "frame_counts": dict(self.frame_counts),
                "frame_rates": frame_rates,
                "frames": [
                    {"timestamp": frame.timestamp, "direction": frame.direction,
                     "identifier": frame.identifier_hex, "name": frame.name,
                     "data": frame.data_hex}
                    for frame in list(self.frames)[:16]
                ],
                "tsc1": self.tsc1.snapshot(now),
                "ecu_status": self.last_status,
                "alerts": [asdict(alert) for alert in list(self.alerts)[:8]],
                "ecu_diagnostics": self.hil.last_diagnostics,
                "ecu_timing": self.hil.last_timing,
                "ecu_runtime": self.hil.last_runtime,
                "ecu_exec": self.hil.last_exec,
                "ecu_counters": self.hil.last_counters,
                "crash": self.crash_status(),
                "ecu_crash_task": self.hil.last_crash_task,
                "link": self.link,
                "hil_e2e": self.hil.e2e_stats(),
                "hil_stats": {
                    "rx_frames": self.hil.rx_frames, "tx_frames": self.hil.tx_frames,
                    "crc_errors": self.hil.parser.crc_errors,
                    "actuator_frames": self.hil.actuator_frames,
                },
                "available_profiles": [
                    {**asdict(profile), "driven": list(profile.driven)}
                    for profile in PROFILES.values()
                ],
                "available_scenarios": [
                    {"key": key, "name": value["name"]} for key, value in SCENARIOS.items()
                ],
            })
            if include_history:
                state["history"] = list(self.history)
            return state

    def summary(self) -> dict[str, Any]:
        """End-of-run figures seen from the plant (for ensaios/*/summary.json)."""
        with self.lock:
            now = time.monotonic()
            tsc1 = self.tsc1.snapshot(now)
            tsc1.pop("intervals_ms", None)
            # Instantaneous age when the summary is written (main thread, up
            # to one 10 ms plant step after the last poll): not a maximum.
            tsc1["age_at_end_ms"] = tsc1.pop("age_ms")
            state = self.model.snapshot()
            return {
                "link": self.link,
                "duration_s": round(now - self.started_at, 2),
                "plant_elapsed_s": round(state["elapsed_s"], 2),
                "ecu_command": tsc1,
                # the 0x81 echo only matches plant frames in the HIL actuator mode;
                # on CAN the ECU echoes the CAN frame counter instead
                "hil_round_trip": (self.hil.e2e_stats() if self.actuator == "hil"
                                   else {"count": 0}),
                "hil": {"rx_frames": self.hil.rx_frames, "tx_frames": self.hil.tx_frames,
                        "actuator_frames": self.hil.actuator_frames,
                        "crc_errors": self.hil.parser.crc_errors,
                        "length_errors": self.hil.parser.length_errors},
                "can": {"rx": self.rx_count, "tx": self.tx_count, "loss": self.loss_count,
                        "frame_counts": dict(self.frame_counts)},
                "faults": [{k: v for k, v in entry.items()
                            if k not in ("muted_at", "last_frame_at")}
                           for entry in self.fault_log],
                "hil_garbage": {"bytes": self.hil.garbage_bytes,
                                "bursts": self.hil.garbage_frames},
                "plant": {"overheat_events": self.model.overheat_events,
                          "final_speed_kph": round(state["vehicle_speed_kph"], 2)},
                "ecu_last": {"diagnostics": self.hil.last_diagnostics,
                             "timing": self.hil.last_timing,
                             "runtime": self.hil.last_runtime,
                             "exec": self.hil.last_exec,
                             "counters": self.hil.last_counters,
                             "isr": self.hil.last_isr,
                             "crash": self.hil.last_crash,
                             "crash_task": self.hil.last_crash_task},
            }
