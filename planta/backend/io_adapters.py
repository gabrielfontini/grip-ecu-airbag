"""Optional SocketCAN and serial HIL adapters; virtual mode needs no packages."""

from __future__ import annotations

from collections import deque
import errno
import socket
import struct
import threading
import time
from typing import Any, Callable

from . import hil_protocol, j1939


SO_TIMESTAMPNS = getattr(socket, "SO_TIMESTAMPNS", 35)   # Linux


class SocketCanAdapter:
    FRAME_FORMAT = "=IB3x8s"

    def __init__(self, interface: str | None) -> None:
        self.interface = interface
        self.socket: socket.socket | None = None
        self.error: str | None = None
        self._inbox: deque[tuple[float, int, bytes]] = deque(maxlen=4096)
        self._stop = threading.Event()
        self._reader: threading.Thread | None = None
        if not interface:
            return
        try:
            can_socket = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            can_socket.settimeout(0.05)
            can_socket.bind((interface,))
            # Kernel receive timestamp per frame: the TSC1 period is measured
            # from when the frame reached the PC, not from when this Python
            # thread got the GIL (a loaded PC used to show false "late" TSC1).
            can_socket.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
            self.socket = can_socket
        except OSError as exc:
            self.error = f"SocketCAN {interface}: {exc}"
            return
        # Dedicated reader: each frame is timestamped on arrival, so the
        # plant measures the TSC1 period with sub-ms resolution instead of
        # the 10 ms granularity of its own loop.
        self._reader = threading.Thread(target=self._read_loop, name="can-rx", daemon=True)
        self._reader.start()

    def _read_loop(self) -> None:
        size = struct.calcsize(self.FRAME_FORMAT)
        while not self._stop.is_set() and self.socket is not None:
            try:
                raw, ancillary, _flags, _addr = self.socket.recvmsg(size, socket.CMSG_SPACE(16))
            except socket.timeout:
                continue
            except OSError as exc:
                if not self._stop.is_set():
                    self.error = f"SocketCAN RX: {exc}"
                return
            now = time.monotonic()
            for level, kind, cdata in ancillary:
                if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS and len(cdata) >= 16:
                    sec, nsec = struct.unpack("qq", cdata[:16])
                    # CLOCK_REALTIME of the kernel -> this process' monotonic clock
                    now = sec + nsec * 1e-9 - (time.time() - time.monotonic())
                    break
            can_id, length, data = struct.unpack(self.FRAME_FORMAT, raw)
            if can_id & j1939.CAN_EFF_FLAG:
                self._inbox.append((now, can_id & 0x1FFFFFFF, data[:length]))

    @property
    def connected(self) -> bool:
        return self.socket is not None

    def send(self, identifier: int, data: bytes) -> bool:
        if self.socket is None:
            return False
        payload = data[:8].ljust(8, b"\x00")
        frame = struct.pack(self.FRAME_FORMAT,
                            (identifier & 0x1FFFFFFF) | j1939.CAN_EFF_FLAG,
                            min(len(data), 8), payload)
        try:
            self.socket.send(frame)
            return True
        except socket.timeout:
            return False
        except OSError as exc:
            if exc.errno not in (errno.ENOBUFS, errno.EAGAIN):
                self.error = f"SocketCAN TX: {exc}"
            return False

    def receive(self, limit: int = 20) -> list[tuple[float, int, bytes]]:
        """Frames received since the last call: (arrival time, id, data)."""
        frames: list[tuple[float, int, bytes]] = []
        while self._inbox and len(frames) < limit:
            frames.append(self._inbox.popleft())
        return frames

    def close(self) -> None:
        self._stop.set()
        if self._reader is not None:
            self._reader.join(timeout=0.5)
        if self.socket is not None:
            self.socket.close()
            self.socket = None


class SerialHilAdapter:
    """ST-LINK VCP link: plant frames out (0x01), ECU frames in (0x81-0x88).

    Every supervision message (0x82-0x86, 0x89) is handed to `on_message` so the
    engine can log it. Each 0x81 carries the sequence of the plant frame the
    ECU used; the first 0x81 that echoes a sequence closes a plant-side round
    trip (PC -> USB/VCP -> ECU tasks -> VCP/USB -> PC), kept in `e2e_ms`.
    """

    E2E_WINDOW = 4096

    def __init__(self, port: str | None, baudrate: int = 230400) -> None:
        self.port = port
        self.serial: Any = None
        self.parser = hil_protocol.Parser()
        self.error: str | None = None
        self.last_diagnostics: dict[str, object] = {}
        self.last_timing: dict[str, object] = {}
        self.last_runtime: dict[str, object] = {}
        self.last_exec: dict[str, object] = {}
        self.last_counters: dict[str, object] = {}
        self.last_isr: dict[str, object] = {}
        # (time, crc_errors, length_errors) every time the PC-side parser
        # drops a frame, so each error can be placed in the run.
        self.parse_errors: deque[tuple[float, int, int]] = deque(maxlen=256)
        self.garbage_bytes = 0
        self.garbage_frames = 0
        self.last_crash: dict[str, object] = {}
        self.last_crash_task: dict[str, object] = {}
        self.last_actuator: dict[str, float | int] = {}
        self.new_actuators: list[tuple[float, dict[str, float | int]]] = []
        self.on_message: Callable[[str, dict[str, object]], None] | None = None
        self.rx_frames = 0
        self.tx_frames = 0
        self.actuator_frames = 0
        self._sent: dict[int, float] = {}
        self._last_echo = -1
        self._event_sequence = 0
        self.e2e_ms: deque[float] = deque(maxlen=self.E2E_WINDOW)
        self.e2e_count = 0
        self.e2e_max_ms = 0.0
        # Frames are read and timestamped by a dedicated thread as soon as
        # they arrive; the 100 Hz loop only drains this inbox.
        self._inbox: deque[tuple[float, hil_protocol.HilMessage]] = deque()
        self._reader: threading.Thread | None = None
        self._stop = threading.Event()
        if not port:
            return
        try:
            import serial  # type: ignore[import-not-found]
            self.serial = serial.Serial(port, baudrate=baudrate, timeout=0.005,
                                        write_timeout=0.02)
        except (ImportError, OSError, ValueError) as exc:
            self.error = f"HIL serial {port}: {exc}"
            return
        self._reader = threading.Thread(target=self._read_loop, name="hil-rx", daemon=True)
        self._reader.start()

    def _read_loop(self) -> None:
        while not self._stop.is_set() and self.serial is not None:
            try:
                data = self.serial.read(1)
                if data and self.serial.in_waiting:
                    data += self.serial.read(self.serial.in_waiting)
            except (OSError, TypeError, AttributeError) as exc:
                if self._stop.is_set():
                    return
                self.error = f"HIL serial RX: {exc}"
                # The ST-LINK re-enumerates when the USB link drops; the
                # by-id path comes back, so keep reopening it.
                if not self._reopen():
                    return
                continue
            if not data:
                continue
            now = time.monotonic()
            errors = self.parser.crc_errors + self.parser.length_errors
            for message in self.parser.feed(data):
                self._inbox.append((now, message))
            if self.parser.crc_errors + self.parser.length_errors != errors:
                self.parse_errors.append((now, self.parser.crc_errors,
                                          self.parser.length_errors))

    def _reopen(self) -> bool:
        try:
            self.serial.close()
        except (OSError, AttributeError):
            pass
        while not self._stop.wait(0.5):
            try:
                self.serial.open()
            except (OSError, ValueError, AttributeError):
                continue
            self.error = None
            return True
        return False

    @property
    def connected(self) -> bool:
        return self.serial is not None and bool(self.serial.is_open)

    def send_plant(self, snapshot: dict[str, Any], sequence: int) -> bool:
        if not self.connected:
            return False
        wheels = snapshot["wheels"]
        driven_speed_mps = max(wheel["speed_kph"] for wheel in wheels if wheel["driven"]) / 3.6
        frame = hil_protocol.encode_plant_state(
            snapshot["vehicle_speed_kph"] / 3.6, driven_speed_mps,
            snapshot["throttle_pct"], snapshot["actual_torque_pct"],
            snapshot["road_friction"], snapshot["plant_flags"], sequence)
        try:
            self.serial.write(frame)
            self.tx_frames += 1
            self._sent[sequence & 0xFFFFFFFF] = time.monotonic()
            if len(self._sent) > 256:
                for key in sorted(self._sent)[:128]:
                    del self._sent[key]
            return True
        except (OSError, TimeoutError) as exc:
            self.error = f"HIL serial TX: {exc}"
            return False

    def inject_garbage(self, nbytes: int = 64) -> bool:
        """E6: random bytes, a frame with a broken CRC and a header with an
        invalid length, written between two plant frames. The ECU parser must
        count them and resynchronize on the next valid frame."""
        if not self.connected:
            return False
        import os
        good = hil_protocol.encode(hil_protocol.MSG_PLANT_STATE, 0, bytes(28))
        bad_crc = good[:-1] + bytes((good[-1] ^ 0xFF,))
        bad_len = hil_protocol.SOF + bytes((hil_protocol.VERSION, 0x01, 200, 0))
        noise = os.urandom(nbytes).replace(hil_protocol.SOF, b"\x00\x00")
        try:
            self.serial.write(noise + bad_crc + bad_len)
        except (OSError, TimeoutError) as exc:
            self.error = f"HIL serial TX: {exc}"
            return False
        self.garbage_bytes += len(noise) + len(bad_crc) + len(bad_len)
        self.garbage_frames += 1
        return True

    def send_crash_command(self, kind: int, duration_ms: int = 0,
                           ax_g: float = 0.0, ay_g: float = 0.0) -> bool:
        """0x02: crash test pulse or rearm (extra)."""
        if not self.connected:
            return False
        self._event_sequence = (self._event_sequence + 1) & 0xFF
        try:
            self.serial.write(hil_protocol.encode_crash_command(
                kind, self._event_sequence, duration_ms, ax_g, ay_g))
            return True
        except (OSError, TimeoutError) as exc:
            self.error = f"HIL serial TX: {exc}"
            return False

    def _actuator(self, now: float, actuator: dict[str, float | int]) -> None:
        self.last_actuator = actuator
        self.actuator_frames += 1
        self.new_actuators.append((now, actuator))
        echo = actuator.get("input_sequence")
        if echo is None or echo == self._last_echo:
            return
        self._last_echo = int(echo)
        sent = self._sent.pop(int(echo), None)
        if sent is not None:
            latency = (now - sent) * 1000.0
            self.e2e_ms.append(latency)
            self.e2e_count += 1
            self.e2e_max_ms = max(self.e2e_max_ms, latency)

    def e2e_stats(self) -> dict[str, float | int | None]:
        values = sorted(self.e2e_ms)
        if not values:
            return {"count": 0, "max_ms": None, "p50_ms": None, "p99_ms": None}
        return {"count": self.e2e_count, "max_ms": self.e2e_max_ms,
                "min_ms": values[0], "mean_ms": sum(values) / len(values),
                "p50_ms": values[len(values) // 2],
                "p99_ms": values[min(len(values) - 1, int(len(values) * 0.99))]}

    def poll(self) -> None:
        while self.parse_errors:
            when, crc, length = self.parse_errors.popleft()
            if self.on_message is not None:
                self.on_message("pc_parse_error", {"at_monotonic": when,
                                                   "crc_errors": crc,
                                                   "length_errors": length})
        while self._inbox:
            now, message = self._inbox.popleft()
            self.rx_frames += 1
            actuator = hil_protocol.decode_actuator(message)
            if actuator is not None:
                self._actuator(now, actuator)
                continue
            entry = hil_protocol.DECODERS.get(message.message_type)
            if entry is None:
                continue
            kind, decoder = entry
            decoded = decoder(message)
            if decoded is None:
                continue
            decoded["received_at"] = now
            setattr(self, f"last_{kind}", decoded)
            if self.on_message is not None:
                self.on_message(kind, decoded)

    def close(self) -> None:
        self._stop.set()
        if self._reader is not None:
            self._reader.join(timeout=0.5)
        if self.serial is not None:
            self.serial.close()
            self.serial = None
