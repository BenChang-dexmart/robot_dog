"""M2 SocketCAN worker with a deliberately FD-only transmit surface.

This module never configures Linux interfaces. Connecting opens one existing
SocketCAN channel and starts receive/diagnostic work without transmitting.
Every transmitter path calls ``FdOnlyTransmitter.exit_mode``; no arbitrary
payload API is exposed to the GUI or worker command queue.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace
from enum import Enum
import queue
import math
import time
from typing import Callable, Iterable

from PySide6.QtCore import QThread, Signal

from .interface_status import InterfaceStatus, inspect_interface
from .mit_codec import DEFAULT_LIMITS, MITCodecError, MITFeedback, MITLimits, decode_feedback
from .motor_model import MotorConfig
from .socketcan_transport import SocketCANTransport, TransportError


EXIT_MOTOR_MODE_PAYLOAD = bytes.fromhex("FF FF FF FF FF FF FF FD")
SUPPORTED_MOTOR_IDS = tuple(range(0x01, 0x10))
CONFIRMED_MOTOR_BITRATE = 1_000_000
DEFAULT_SAFE_POLL_HZ = 5.0


class BackendType(str, Enum):
    MOCK = "MOCK"
    SOCKETCAN = "REAL CAN"


class M2BackendError(RuntimeError):
    """Raised when an M2 operation violates the FD-only backend policy."""


@dataclass(frozen=True)
class BusHealth:
    interface: str
    operstate: str = "UNKNOWN"
    can_state: str = "UNKNOWN"
    bitrate: int | None = None
    listen_only: bool | None = None
    rx_packets: int | None = None
    tx_packets: int | None = None
    rx_errors: int | None = None
    tx_errors: int | None = None
    rx_dropped: int | None = None
    tx_dropped: int | None = None
    bus_error_count: int | None = None
    rx_rate: float = 0.0
    tx_rate: float = 0.0
    rx_total: int = 0
    tx_total: int = 0
    error_frames: int = 0
    diagnostic: str = ""

    @property
    def interface_up(self) -> bool:
        return self.operstate.upper() == "UP"

    @property
    def transmit_ready(self) -> bool:
        return (
            self.interface_up
            and self.bitrate == CONFIRMED_MOTOR_BITRATE
            and self.listen_only is False
            and self.can_state.upper() == "ERROR-ACTIVE"
        )


def bus_health_from_status(status: InterfaceStatus) -> BusHealth:
    diagnostics: list[str] = []
    if status.operstate.upper() != "UP":
        diagnostics.append(f"Interface is {status.operstate.upper()}; bring it UP using the operator's system procedure.")
    if status.bitrate is None:
        diagnostics.append("CAN bitrate is unavailable; M2 FD transmission is locked.")
    elif status.bitrate != CONFIRMED_MOTOR_BITRATE:
        diagnostics.append(
            f"Observed bitrate is {status.bitrate}; expected {CONFIRMED_MOTOR_BITRATE} bit/s for this bus."
        )
    if status.listen_only is True:
        diagnostics.append("Hardware listen-only is active; M2 FD transmission is locked.")
    elif status.listen_only is None:
        diagnostics.append("Hardware listen-only state is unknown; M2 FD transmission is locked.")
    can_state = status.can_state or "UNKNOWN"
    if can_state.upper() != "ERROR-ACTIVE":
        diagnostics.append(f"CAN state is {can_state}; M2 FD transmission requires ERROR-ACTIVE.")
    return BusHealth(
        interface=status.channel,
        operstate=status.operstate,
        can_state=status.can_state or "UNKNOWN",
        bitrate=status.bitrate,
        listen_only=status.listen_only,
        rx_packets=status.rx_packets,
        tx_packets=status.tx_packets,
        rx_errors=status.rx_errors,
        tx_errors=status.tx_errors,
        rx_dropped=status.rx_dropped,
        tx_dropped=status.tx_dropped,
        bus_error_count=status.bus_error_count,
        diagnostic=" ".join(diagnostics),
    )


class FdOnlyTransmitter:
    """The sole M2 TX capability: send Exit Motor Mode to one supported ID."""

    __slots__ = ("__transport",)

    def __init__(self, transport: object) -> None:
        self.__transport = transport

    def exit_mode(self, motor_id: int):
        if isinstance(motor_id, bool) or not isinstance(motor_id, int):
            raise M2BackendError("motor_id must be an integer")
        if motor_id not in SUPPORTED_MOTOR_IDS:
            raise M2BackendError("M2 FD transmission supports only motor IDs 0x01 through 0x0F")
        # Keep this literal at the only M2 transport.send call site.
        return self.__transport.send(motor_id, EXIT_MOTOR_MODE_PAYLOAD)


class SocketCANWorker(QThread):
    """One SocketCAN owner for RX, bus diagnostics, discovery and FD-only poll."""

    connection_changed = Signal(bool, str)
    health_updated = Signal(object)
    frame_received = Signal(object)
    feedback_received = Signal(object, float)
    tx_submitted = Signal(int, bytes, str)
    discovery_progress = Signal(int, int, str)
    discovery_finished = Signal(object)
    discovery_aborted = Signal(object, str)
    warning = Signal(str)
    error = Signal(str)
    poll_changed = Signal(bool, str)

    def __init__(
        self,
        channel: str,
        *,
        transport_factory: Callable[[str], object] | None = None,
        status_reader: Callable[[str], InterfaceStatus] = inspect_interface,
        response_window_s: float = 0.12,
        health_interval_s: float = 1.0,
        poll_hz: float = DEFAULT_SAFE_POLL_HZ,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        super().__init__()
        if not isinstance(channel, str) or not channel.strip():
            raise M2BackendError("CAN interface name is required")
        numeric_values: dict[str, float] = {}
        for label, value in (
            ("response_window_s", response_window_s),
            ("health_interval_s", health_interval_s),
            ("poll_hz", poll_hz),
        ):
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise M2BackendError(f"{label} must be a positive number")
            try:
                numeric = float(value)
            except OverflowError as exc:
                raise M2BackendError(f"{label} must be a finite positive number") from exc
            if not math.isfinite(numeric) or numeric <= 0:
                raise M2BackendError(f"{label} must be a finite positive number")
            numeric_values[label] = numeric
        self.channel = channel.strip()
        self._transport_factory = transport_factory or (lambda name: SocketCANTransport(name))
        self._status_reader = status_reader
        self._response_window_s = numeric_values["response_window_s"]
        self._health_interval_s = numeric_values["health_interval_s"]
        self._poll_hz = numeric_values["poll_hz"]
        self._clock = clock
        self._commands: queue.Queue[tuple[str, tuple[int, ...]]] = queue.Queue()
        self._health: BusHealth | None = None
        self._transport: object | None = None
        self._tx: FdOnlyTransmitter | None = None
        self._discovery_queue: deque[int] = deque()
        self._discovery_active = False
        self._discovery_seen: set[int] = set()
        self._probe_id: int | None = None
        self._probe_deadline = 0.0
        self._probe_responses = 0
        self._poll_ids: tuple[int, ...] = ()
        self._poll_due: dict[int, float] = {}
        self._rx_total = 0
        self._tx_total = 0
        self._error_frames = 0
        self._rx_rate = 0.0
        self._tx_rate = 0.0
        self._rate_baseline_time = self._clock()
        self._rate_baseline_rx = 0
        self._rate_baseline_tx = 0
        self._next_health_read = 0.0
        self._last_counter_status: InterfaceStatus | None = None
        self._feedback_limits: dict[int, MITLimits] = {}

    @property
    def is_connected(self) -> bool:
        return self.isRunning() and self._transport is not None

    def request_discovery(self) -> None:
        self._commands.put(("discover", ()))

    def request_start_poll(self, motor_ids: Iterable[int]) -> None:
        self._commands.put(("start_poll", tuple(motor_ids)))

    def request_stop_poll(self) -> None:
        self._commands.put(("stop_poll", ()))

    def request_disable(self, motor_id: int) -> None:
        self._commands.put(("disable", (motor_id,)))

    def request_estop(self, motor_ids: Iterable[int]) -> None:
        self._commands.put(("estop", tuple(motor_ids)))

    def set_feedback_limits(self, configs: Iterable[MotorConfig]) -> None:
        """Mirror MitMotorRuntime._decode_limits: a slot's own MIT ranges, else protocol defaults (display only)."""

        # Rebind a new dict, never mutate the published one: the RX loop reads it from the worker thread.
        self._feedback_limits = {
            config.motor_id: config.mit_limits
            for config in configs
            if config.motor_id is not None and config.mit_limits is not None
        }

    def stop_and_wait(self, timeout_ms: int = 2000) -> bool:
        self.requestInterruption()
        return self.wait(timeout_ms)

    def run(self) -> None:
        try:
            self._refresh_health()
            transport = self._transport_factory(self.channel)
            transport.open()
            self._transport = transport
            self._tx = FdOnlyTransmitter(transport)
            self.connection_changed.emit(True, "SocketCAN connected; no CAN frame was transmitted.")
            self._next_health_read = self._clock() + self._health_interval_s
            while not self.isInterruptionRequested():
                self._process_commands()
                now = self._clock()
                if now >= self._next_health_read:
                    self._refresh_health()
                    self._next_health_read = self._clock() + self._health_interval_s
                self._advance_discovery(now)
                self._poll_due_ids(now)
                self._receive_one()
                self._update_rates()
        except Exception as exc:
            self.error.emit(str(exc))
            self.connection_changed.emit(False, f"SocketCAN connection failed: {exc}")
        finally:
            transport, self._transport = self._transport, None
            self._tx = None
            if transport is not None:
                try:
                    transport.close()
                except Exception as exc:
                    self.error.emit(f"SocketCAN close failed: {exc}")
            self._poll_ids = ()
            self._poll_due.clear()
            self.connection_changed.emit(False, "SocketCAN disconnected; no frame sent on disconnect.")

    def _refresh_health(self) -> None:
        counter_changed = False
        try:
            status = self._status_reader(self.channel)
            health = bus_health_from_status(status)
            previous = self._last_counter_status
            if previous is not None:
                for field, label in (
                    ("bus_error_count", "CAN bus error"),
                    ("rx_errors", "RX error"),
                    ("tx_errors", "TX error"),
                ):
                    old = getattr(previous, field)
                    new = getattr(status, field)
                    if old is not None and new is not None and new > old:
                        self.warning.emit(f"{label} counter increased ({old} → {new}).")
                if self._counter_jump(previous, status):
                    counter_changed = True
                    health = replace(
                        health,
                        diagnostic=" ".join(part for part in (
                            health.diagnostic,
                            "POSSIBLE DUPLICATE MOTOR ID / CAN BUS COLLISION — CAN error counters increased.",
                        ) if part),
                    )
                    self.warning.emit(
                        "POSSIBLE DUPLICATE MOTOR ID / CAN BUS COLLISION — CAN error counters increased."
                    )
            self._last_counter_status = status
        except Exception as exc:
            health = BusHealth(
                interface=self.channel,
                diagnostic=f"Read-only interface query failed: {exc}",
            )
        self._health = health
        self.health_updated.emit(self._health_snapshot())
        if counter_changed:
            message = "Safe feedback poll stopped after CAN error counters increased."
            self._stop_polling(message)
            self._cancel_discovery(
                "Discovery cancelled after CAN error counters increased; inspect for a possible ID collision."
            )
        elif not health.transmit_ready:
            self._stop_polling("Safe feedback poll stopped because the CAN TX interlock is not satisfied.")
            self._cancel_discovery("Discovery cancelled because the CAN TX interlock is no longer satisfied.")

    @staticmethod
    def _counter_jump(previous: InterfaceStatus, current: InterfaceStatus) -> bool:
        for field in ("bus_error_count", "rx_errors", "tx_errors"):
            old, new = getattr(previous, field), getattr(current, field)
            if old is not None and new is not None and new > old:
                return True
        return False

    def _health_snapshot(self) -> BusHealth:
        base = self._health or BusHealth(interface=self.channel)
        return replace(
            base,
            rx_rate=self._rx_rate,
            tx_rate=self._tx_rate,
            rx_total=base.rx_packets if base.rx_packets is not None else self._rx_total,
            tx_total=base.tx_packets if base.tx_packets is not None else self._tx_total,
            error_frames=self._error_frames,
        )

    def _process_commands(self) -> None:
        while True:
            try:
                action, motor_ids = self._commands.get_nowait()
            except queue.Empty:
                return
            if action == "discover":
                self._stop_polling("Discovery active")
                self._discovery_queue.clear()
                self._discovery_seen.clear()
                self._probe_id = None
                if not self._require_tx_ready():
                    self._discovery_active = False
                    self.discovery_aborted.emit([], "Discovery not started: CAN TX interlock is not satisfied.")
                    continue
                self._discovery_active = True
                self._discovery_queue.extend(SUPPORTED_MOTOR_IDS)
                self.discovery_progress.emit(0, len(SUPPORTED_MOTOR_IDS), "Starting FD-only discovery")
            elif action == "start_poll":
                if self._probe_id is not None or self._discovery_queue:
                    self.error.emit("Stop discovery before starting safe feedback polling.")
                    continue
                ids = self._normalize_ids(motor_ids)
                if not ids:
                    self.error.emit("No detected or configured supported motor IDs are available to poll.")
                    continue
                if not self._require_tx_ready():
                    continue
                now = self._clock()
                self._poll_ids = ids
                interval = 1.0 / self._poll_hz
                spread = interval / len(ids)
                self._poll_due = {motor_id: now + index * spread for index, motor_id in enumerate(ids)}
                self.poll_changed.emit(True, f"SAFE DISABLED POLL · FD ONLY · SERVO OFF · {self._poll_hz:g} Hz per ID")
            elif action == "stop_poll":
                self._stop_polling("Safe feedback poll stopped.")
            elif action in {"disable", "estop"}:
                self._stop_polling("Polling stopped by Disable / E-stop.")
                if action == "estop":
                    was_discovering = self._discovery_active
                    self._discovery_queue.clear()
                    self._probe_id = None
                    self._discovery_active = False
                    if was_discovering:
                        self.discovery_aborted.emit(
                            sorted(self._discovery_seen),
                            "Discovery cancelled by E-stop.",
                        )
                ids = self._normalize_ids(motor_ids)
                for motor_id in ids:
                    self._send_fd(motor_id, "E-stop / Disable All" if action == "estop" else "Disable")
            else:
                self.error.emit(f"Unsupported internal M2 action: {action}")

    def _normalize_ids(self, motor_ids: Iterable[int]) -> tuple[int, ...]:
        result: set[int] = set()
        for motor_id in motor_ids:
            if isinstance(motor_id, bool) or not isinstance(motor_id, int):
                self.error.emit("Ignored invalid motor ID in FD-only request.")
                continue
            if motor_id not in SUPPORTED_MOTOR_IDS:
                self.error.emit(f"Ignored unsupported motor ID 0x{motor_id:X} in FD-only request.")
                continue
            result.add(motor_id)
        return tuple(sorted(result))

    def _require_tx_ready(self) -> bool:
        health = self._health
        if health is None or not health.interface_up:
            self.error.emit("CAN transmit is locked: interface is not UP.")
            return False
        if health.bitrate != CONFIRMED_MOTOR_BITRATE:
            self.error.emit("CAN transmit is locked: interface bitrate is not the confirmed 1 Mbps.")
            return False
        # During M2 the only TX is an explicit FD safety action. Keep even that
        # action locked when the controller is warning/passive or bus-off.
        if health.can_state.upper() != "ERROR-ACTIVE":
            self.error.emit(f"CAN transmit is locked: state is {health.can_state}.")
            return False
        try:
            status = self._last_counter_status or self._status_reader(self.channel)
        except Exception as exc:
            self.error.emit(f"CAN transmit is locked: listen-only status unavailable ({exc}).")
            return False
        if status.listen_only is not False:
            self.error.emit("CAN transmit is locked: hardware listen-only is active or unknown.")
            return False
        return True

    def _send_fd(self, motor_id: int, purpose: str) -> bool:
        if self._tx is None:
            self.error.emit("FD-only TX rejected: SocketCAN is not connected.")
            return False
        if not self._require_tx_ready():
            return False
        try:
            self._tx.exit_mode(motor_id)
        except (M2BackendError, TransportError, OSError) as exc:
            self.error.emit(f"FD-only TX failed for motor 0x{motor_id:02X}: {exc}")
            return False
        self._tx_total += 1
        self.tx_submitted.emit(motor_id, EXIT_MOTOR_MODE_PAYLOAD, purpose)
        return True

    def _advance_discovery(self, now: float) -> None:
        if not self._discovery_active:
            return
        if self._probe_id is not None:
            if now < self._probe_deadline:
                return
            if self._probe_responses > 1:
                self.warning.emit(
                    f"POSSIBLE DUPLICATE MOTOR ID / CAN BUS COLLISION — "
                    f"motor 0x{self._probe_id:02X} returned {self._probe_responses} frames to one FD probe."
                )
            completed = len(SUPPORTED_MOTOR_IDS) - len(self._discovery_queue)
            self.discovery_progress.emit(completed, len(SUPPORTED_MOTOR_IDS), f"Probed 0x{self._probe_id:02X}")
            self._probe_id = None
        if self._probe_id is None and self._discovery_queue:
            motor_id = self._discovery_queue.popleft()
            if not self._send_fd(motor_id, "Discover Motors"):
                self._discovery_queue.clear()
                self._discovery_active = False
                self.discovery_aborted.emit(
                    sorted(self._discovery_seen),
                    f"Discovery stopped at ID 0x{motor_id:02X}: FD-only transmit was rejected.",
                )
                return
            self._probe_id = motor_id
            self._probe_responses = 0
            self._probe_deadline = now + self._response_window_s
        elif self._probe_id is None and not self._discovery_queue:
            seen = sorted(self._discovery_seen)
            self._discovery_active = False
            self.discovery_finished.emit(seen)
            self.discovery_progress.emit(len(SUPPORTED_MOTOR_IDS), len(SUPPORTED_MOTOR_IDS), f"Detected {len(seen)} motor(s)")

    def _receive_one(self) -> None:
        transport = self._transport
        if transport is None:
            return
        frame = transport.receive(timeout=0.02)
        if frame is None:
            return
        self._rx_total += 1
        # Forward every received frame to read-only sensor pages as well as the
        # motor-specific decoder below. This adds no CAN TX capability.
        self.frame_received.emit(frame)
        if frame.is_error_frame:
            self._error_frames += 1
            self.warning.emit("CAN error frame received; inspect CAN counters and wiring. POSSIBLE DUPLICATE MOTOR ID / CAN BUS COLLISION.")
            self._stop_polling("Safe feedback poll stopped after a CAN error frame.")
            self._cancel_discovery(
                "Discovery cancelled after a CAN error frame; inspect for a possible ID collision."
            )
            return
        if not 0x11 <= frame.arbitration_id <= 0x1F:
            return
        try:
            feedback = decode_feedback(
                frame.arbitration_id,
                frame.data,
                self._feedback_limits.get(frame.arbitration_id - 0x10, DEFAULT_LIMITS),
                is_extended_id=frame.is_extended_id,
                is_remote_frame=frame.is_remote_frame,
                is_error_frame=frame.is_error_frame,
                is_fd=frame.is_fd,
            )
        except MITCodecError as exc:
            self.warning.emit(f"Ignored invalid MIT feedback frame 0x{frame.arbitration_id:03X}: {exc}")
            return
        self.feedback_received.emit(feedback, time.monotonic())
        if self._probe_id is not None:
            if feedback.motor_id == self._probe_id:
                self._probe_responses += 1
                self._discovery_seen.add(feedback.motor_id)
            else:
                self.warning.emit(
                    f"Unexpected feedback ID 0x{frame.arbitration_id:03X} during probe 0x{self._probe_id:02X}; "
                    "check for unsolicited traffic or a possible duplicate ID."
                )

    def _poll_due_ids(self, now: float) -> None:
        if not self._poll_ids:
            return
        interval = 1.0 / self._poll_hz
        for motor_id in self._poll_ids:
            due = self._poll_due.get(motor_id, now)
            if now >= due:
                if not self._send_fd(motor_id, "SAFE DISABLED POLL"):
                    self._stop_polling("Safe feedback poll stopped after FD-only TX was rejected.")
                    return
                self._poll_due[motor_id] = now + interval

    def _stop_polling(self, message: str) -> None:
        was_active = bool(self._poll_ids)
        self._poll_ids = ()
        self._poll_due.clear()
        if was_active:
            self.poll_changed.emit(False, message)

    def _cancel_discovery(self, message: str) -> None:
        if not self._discovery_active:
            return
        self._discovery_queue.clear()
        self._probe_id = None
        self._discovery_active = False
        self.warning.emit(message)
        self.discovery_aborted.emit(sorted(self._discovery_seen), message)

    def _update_rates(self) -> None:
        now = self._clock()
        elapsed = now - self._rate_baseline_time
        if elapsed < 1.0:
            return
        self._rx_rate = (self._rx_total - self._rate_baseline_rx) / elapsed
        self._tx_rate = (self._tx_total - self._rate_baseline_tx) / elapsed
        self._rate_baseline_time = now
        self._rate_baseline_rx = self._rx_total
        self._rate_baseline_tx = self._tx_total
        self.health_updated.emit(self._health_snapshot())
