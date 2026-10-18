"""Safety-gated Raw MIT runtime shared by the ROS node and offline tests.

This class owns exactly one SocketCAN transport for its motor bus. RX and the
cyclic TX scheduler share that transport; no ROS callback sends a control frame
directly. Real hardware is never selected implicitly by this module.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
import threading
import time
from typing import Callable, Iterable

from ..mit_codec import (
    DEFAULT_LIMITS,
    MITCommand,
    MITCodecError,
    MITLimits,
    SpecialCommand,
    decode_feedback,
    pack_control,
    pack_special_command,
)
from ..motor_manager import MotorManager, MotorManagerError, MotorRecord
from ..motor_model import ControlMode, MotorCommand, MotorConfig, MotorState
from ..socketcan_transport import SocketCANTransport


class MotorRuntimeError(RuntimeError):
    """A motor runtime action failed a safety gate or transport operation."""


@dataclass(frozen=True)
class RuntimeMetrics:
    backend: str
    tx_policy: str
    transmit_ready: bool
    bus_state: str
    rx_rate_hz: float
    tx_rate_hz: float
    rx_total: int
    tx_total: int
    malformed_rx: int
    unknown_rx: int
    transport_errors: int
    scheduler_running: bool
    scheduler_faults: int
    fd_pending_ids: tuple[int, ...] = ()   # FD that failed to go out and is still being retried
    armed_ids: tuple[int, ...] = ()        # IDs sent FC with no successful FD since (the drive may hold torque)


class MitMotorRuntime:
    """Twelve-slot state manager plus optional single-bus SocketCAN workers."""

    _RATE_WINDOW_MIN_S = 0.5
    # An enabled motor with no staged command gets a keep-alive FC once its feedback is older than this.
    _KEEPALIVE_AFTER_S = 0.1
    # Virtual bus: feedback must come this long after the first FD to confirm it. Replies to MIT frames still in
    # flight when the FD went out must not count; the reply to the 10 Hz FD retry does.
    _FD_CONFIRM_MIN_S = 0.05
    # Enable is refused when the feedback is further than this outside the raw range (same rule as the GUI's
    # OUTSIDE_OK_RAD, operator 2026-10-06: a hanging calf rests on its hard stop, past the inset limit).
    ENABLE_OUTSIDE_OK_RAD = math.radians(3.0)
    # CAN states in which a frame can still go out: FD (release) is sent in all of them, MIT/FC only in ERROR-ACTIVE.
    _FD_CAN_STATES = frozenset({"ERROR-ACTIVE", "ERROR-WARNING", "ERROR-PASSIVE"})

    def __init__(
        self,
        configs: Iterable[MotorConfig],
        *,
        backend: str = "mock",
        interface: str = "",
        control_rate_hz: float = 50.0,
        feedback_timeout_s: float = 0.35,
        command_timeout_s: float = 0.35,
        command_timeout_action: str = "hold",
        tx_policy: str | None = None,
        keepalive_hz: float = 5.0,
        max_position_step_rad: float = math.radians(10.0),
        transport_factory: Callable[[str], object] | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if backend not in {"mock", "socketcan"}:
            raise MotorRuntimeError("backend must be 'mock' or 'socketcan'")
        if not isinstance(command_timeout_action, str) or command_timeout_action not in {"hold", "release"}:
            raise MotorRuntimeError("command_timeout_action must be 'hold' or 'release'")
        for label, value in (("control_rate_hz", control_rate_hz),
                             ("feedback_timeout_s", feedback_timeout_s),
                             ("command_timeout_s", command_timeout_s)):
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise MotorRuntimeError(f"{label} must be a finite positive number")
            if not math.isfinite(float(value)) or value <= 0:
                raise MotorRuntimeError(f"{label} must be a finite positive number")
        if (isinstance(keepalive_hz, bool) or not isinstance(keepalive_hz, (int, float))
                or not math.isfinite(float(keepalive_hz)) or not 0 <= keepalive_hz <= 10):
            raise MotorRuntimeError("keepalive_hz must be in [0, 10] Hz (0 disables the keep-alive)")
        if (isinstance(max_position_step_rad, bool) or not isinstance(max_position_step_rad, (int, float))
                or not math.isfinite(float(max_position_step_rad)) or max_position_step_rad <= 0):
            raise MotorRuntimeError("max_position_step_rad must be a finite positive number")
        if backend == "socketcan" and not interface.strip():
            raise MotorRuntimeError("motor CAN interface is required for SocketCAN")

        self.backend = backend
        if backend == "mock":
            self.tx_policy = "MOCK"
        else:
            policy = "RX_ONLY" if tx_policy is None else tx_policy   # exact match only (audit 2026-10-07 A#2)
            if policy not in {"RX_ONLY", "FD_ONLY", "MOTION"}:
                raise MotorRuntimeError("tx_policy must be RX_ONLY, FD_ONLY, or MOTION")
            self.tx_policy = policy
        self.interface = interface.strip()
        self.control_rate_hz = float(control_rate_hz)
        self.feedback_timeout_s = float(feedback_timeout_s)
        self.command_timeout_s = float(command_timeout_s)
        # "hold": a stale POSITION/RAW_MIT command keeps the last sent position with torque (no time limit);
        # "release": a stale command disables the slot (FD), the pre-2026-10-13 behaviour.
        self.command_timeout_action = command_timeout_action
        self.keepalive_hz = float(keepalive_hz)
        self.max_position_step_rad = float(max_position_step_rad)
        self._clock = clock
        self.manager = MotorManager(
            configs,
            feedback_timeout_s=self.feedback_timeout_s,
            clock=clock,
        )
        self._transport_factory = transport_factory or SocketCANTransport
        self._transport: object | None = None
        self._lock = threading.RLock()
        self._running = threading.Event()
        self._transmit_ready = backend == "mock"
        # FD may go out (a superset of _transmit_ready): the bus is degraded (ERROR-WARNING/PASSIVE) but not off.
        # Releasing a motor must not wait for ERROR-ACTIVE (audit 2026-10-07 #5, operator 2026-10-08).
        self._fd_ready = backend == "mock"
        self._bus_healthy = backend == "mock"
        self._rx_failed = False
        self._rx_thread: threading.Thread | None = None
        self._tx_thread: threading.Thread | None = None
        self._discovery_thread: threading.Thread | None = None
        self._safe_poll_thread: threading.Thread | None = None
        self._discovery_stop = threading.Event()
        self._safe_poll_stop = threading.Event()
        self._safe_poll_active = False
        self._command_updated: dict[int, float] = {}
        self._command_hold: dict[int, float] = {}   # slot -> when its command went stale, while it is held
        self._last_keepalive: dict[int, float] = {}
        self._last_sent_position: dict[int, float] = {}   # per slot: p of the last MIT frame that went out (step limit)
        self._position_sent: set[int] = set()   # slots whose last frame was POSITION/RAW_MIT: only these may be held
        self._scheduler_faults = 0
        self._last_disabled: set[int] = set()
        self._fd_pending: set[int] = set()   # FD that failed to go out; retried by the scheduler
        self._fd_retry_at = 0.0
        self._bus_virtual = False   # vcan/vxcan (set_bus_health): a send cannot prove delivery
        self._fd_unconfirmed: dict[int, float] = {}   # virtual bus: FD sent at this time, no later feedback yet
        self._fd_send_failed: set[int] = set()   # IDs whose latest FD send raised (an older sent FD does not hide it)
        # Motors that got an FC and no FD since. Whoever clears requested_enable (stale feedback in a status
        # read, a stale command check, a bus fault), the scheduler still owes these an FD (2026-10-04, C2).
        self._armed: set[int] = set()
        self._last_explicit_fd: dict[int, float] = {}   # rate limit of explicit Disable FD, see _explicit_exit_locked
        self._rx_total = 0
        self._tx_total = 0
        self._malformed_rx = 0
        self._unknown_rx = 0
        self._transport_errors = 0
        self._rate_window_time = clock()
        self._rate_window_rx = 0
        self._rate_window_tx = 0
        self._rx_rate_hz = 0.0
        self._tx_rate_hz = 0.0
        self._bus_state = "MOCK" if backend == "mock" else "NOT CONNECTED"
        self._shutdown = False
        # Called (outside the lock) after the receive thread died; a composite runtime uses it
        # to apply its bus fault policy.
        self.on_bus_fault: Callable[[], None] | None = None

    @property
    def transport(self) -> object | None:
        return self._transport

    @property
    def running(self) -> bool:
        return self._running.is_set()

    @property
    def bus_healthy(self) -> bool:
        """True while the last read-only interface check found the bus UP, active and bitrate-matched."""

        with self._lock:
            return self._bus_healthy

    def start(self) -> None:
        """Start mock state generation or open one explicitly selected CAN bus.

        Opening SocketCAN itself does not transmit a frame. The scheduler sends
        only for a motor that an operator explicitly enabled and commanded.
        """

        with self._lock:
            if self._shutdown:
                raise MotorRuntimeError("runtime has already been shut down")
            if self._running.is_set():
                return
            if self.backend == "mock":
                self._bus_state = "MOCK / OFFLINE"
                self._running.set()
                return
            transport = self._transport_factory(self.interface)
            try:
                transport.open()
            except Exception as exc:
                self._transport_errors += 1
                self._bus_state = "OPEN FAILED"
                raise MotorRuntimeError(f"cannot open SocketCAN {self.interface}: {exc}") from exc
            self._transport = transport
            self._bus_state = "CONNECTED"
            self._transmit_ready = False
            self._bus_healthy = False
            self._running.set()
            self._rx_thread = threading.Thread(
                target=self._rx_loop, name="mit-socketcan-rx", daemon=True
            )
            self._tx_thread = threading.Thread(
                target=self._scheduler_loop, name="mit-cyclic-scheduler", daemon=True
            )
            self._rx_thread.start()
            self._tx_thread.start()

    def set_bus_health(
        self,
        *,
        operstate: str,
        bitrate: int | None,
        expected_bitrate: int,
        can_state: str | None,
        listen_only: bool | None,
        virtual: bool = False,
    ) -> bool:
        """Fail closed unless the configured bus is UP, active and bitrate-matched (virtual: admin-UP only)."""

        state = (can_state or "").upper()
        if virtual:
            # vcan/vxcan: no bitrate, controller state or listen-only flag exists; labelled VIRTUAL, never ERROR-ACTIVE.
            link_ok = operstate.upper() == "UP"
            controller_ok = True
        else:
            link_ok = operstate.upper() == "UP" and bitrate == expected_bitrate and listen_only is False
            controller_ok = state == "ERROR-ACTIVE"
        healthy = link_ok and controller_ok
        with self._lock:
            # A dead receive thread is not revived by a good-looking interface: nothing
            # would supervise feedback any more. Restart the node to recover.
            healthy = healthy and not self._rx_failed
            self._bus_healthy = healthy
            self._bus_virtual = virtual
            self._transmit_ready = healthy and self.tx_policy in {"FD_ONLY", "MOTION"}
            self._fd_ready = (link_ok and (virtual or state in self._FD_CAN_STATES) and not self._rx_failed
                              and self.tx_policy in {"FD_ONLY", "MOTION"})
            if virtual:
                self._bus_state = "RX ERROR" if self._rx_failed else "VIRTUAL"
            else:
                self._bus_state = "RX ERROR" if self._rx_failed else (can_state or "UNKNOWN").upper()
            if not healthy:
                self._clear_active_commands_locked()
        with self._lock:
            return self._transmit_ready

    def _decode_limits(self, can_id: int) -> MITLimits:
        """Configured drives decode with their own 07-23/24/25 ranges; others use protocol defaults (display only)."""

        with self._lock:
            record = self.manager.get_motor_by_id(can_id - 0x10) if 0x11 <= can_id <= 0x1F else None
            limits = None if record is None else record.config.mit_limits
        return DEFAULT_LIMITS if limits is None else limits

    def receive_frame(self, frame: object, *, received_at: float | None = None) -> bool:
        """Decode and route one frame. Unknown/non-feedback CAN IDs are ignored."""

        with self._lock:
            self._rx_total += 1
        try:
            can_id = int(frame.arbitration_id)
            decoded = decode_feedback(
                can_id,
                bytes(frame.data),
                self._decode_limits(can_id),
                is_extended_id=bool(frame.is_extended_id),
                is_remote_frame=bool(frame.is_remote_frame),
                is_error_frame=bool(frame.is_error_frame),
                is_fd=bool(frame.is_fd),
            )
        except MITCodecError:
            with self._lock:
                self._unknown_rx += 1
            return False
        except (AttributeError, TypeError, ValueError):
            with self._lock:
                self._malformed_rx += 1
            return False

        now = self._clock() if received_at is None else float(received_at)
        with self._lock:
            accepted = self.manager.receive_feedback(
                decoded,
                received_at=now,
                track_unassigned=True,
            )
            if not accepted:
                self._unknown_rx += 1
                return False
            if (decoded.motor_id in self._fd_unconfirmed
                    and now - self._fd_unconfirmed[decoded.motor_id] >= self._FD_CONFIRM_MIN_S):
                self._confirm_fd_locked(decoded.motor_id)
            record = self.manager.get_motor_by_id(decoded.motor_id)
            if decoded.error_code != 0 and record is not None:
                record.command = MotorCommand()
                record.state.requested_enable = False
                self._command_updated.pop(record.config.slot_index, None)
                self._send_exit_locked(decoded.motor_id)
            return True

    def enable_motor(self, joint_name: str) -> None:
        """Explicitly request MIT mode for one commissioned slot, with no motion."""

        with self._lock:
            record = self._record_by_joint(joint_name)
            if self._discovery_thread is not None and self._discovery_thread.is_alive():
                raise MotorRuntimeError("stop discovery before Enable")
            # The FD-only safe poll is what keeps the feedback fresh. It keeps running after this Enable (2026-10-06,
            # replaces decision A1): request_enable below sets requested_enable under this same lock, and the poll
            # skips every motor with requested_enable or a staged command, so no FD can interleave with the FC.
            self._check_fresh_feedback(record)
            if record.command.mode is not ControlMode.DISABLED:
                raise MotorRuntimeError("clear the active target before enabling")
            if self.manager.estop_latched:
                raise MotorRuntimeError("software E-stop is latched")
            if self.backend == "socketcan" and self.tx_policy != "MOTION":
                raise MotorRuntimeError(f"motor Enable is blocked by {self.tx_policy} TX policy")
            if not self._transmit_ready:
                raise MotorRuntimeError("motor CAN bus is not transmit-ready")
            low, high = record.config.min_position, record.config.max_position
            position = record.state.position_rad
            if low is not None and high is not None and not (
                    position is not None
                    and low - self.ENABLE_OUTSIDE_OK_RAD <= position <= high + self.ENABLE_OUTSIDE_OK_RAD):
                raise MotorRuntimeError(
                    f"current position is more than {math.degrees(self.ENABLE_OUTSIDE_OK_RAD):.0f} deg outside the "
                    "safety range; Enable refused")
            try:   # the commissioning gate comes first: a refused Enable must not stop the safe poll of every motor
                self.manager.request_enable(record.config.slot_index)
            except MotorManagerError as exc:
                raise MotorRuntimeError(str(exc)) from exc
            if self.backend == "socketcan":
                self._armed.add(record.config.motor_id)   # the FC may reach the drive even if the send raises
                try:
                    self._send_special_locked(record.config.motor_id, SpecialCommand.ENTER_MOTOR_MODE)
                except Exception as exc:
                    self.manager.request_disable(record.config.slot_index)
                    # The FC may still have reached the drive: best-effort FD, retried by
                    # _retry_pending_fd_locked if this send fails too (GUI phase-2 review, 2026-10-01).
                    motor_id = record.config.motor_id
                    self._last_disabled.discard(motor_id)
                    self._send_exit_locked(motor_id)   # a failed send lands in _fd_pending (retried)
                    raise MotorRuntimeError(f"Enable request failed: {exc}") from exc
                self._last_keepalive[record.config.slot_index] = self._clock()
            self._last_sent_position.pop(record.config.slot_index, None)   # a new Enable starts from the feedback
            self._position_sent.discard(record.config.slot_index)
            record.command = MotorCommand()
            self._command_updated.pop(record.config.slot_index, None)
            self._last_disabled.discard(record.config.motor_id)
            if record.config.motor_id is not None:
                self._fd_unconfirmed.pop(record.config.motor_id, None)

    def disable_motor(self, joint_name: str) -> None:
        """Clear one target and best-effort send the documented FD disable frame."""

        with self._lock:
            record = self._record_by_joint(joint_name)
            self.manager.request_disable(record.config.slot_index)
            self._command_updated.pop(record.config.slot_index, None)
            if self.backend == "socketcan" and record.config.runtime_supported:
                self._explicit_exit_locked(record.config.motor_id)

    def release_status(self, joint_name: str | None = None) -> str:
        """What an explicit Disable/E-stop could do on the wire right now (for the reply text)."""

        with self._lock:
            if self.backend != "socketcan":
                return "mock"
            if self.tx_policy == "RX_ONLY":
                return "blocked_by_policy"
            if not self._fd_ready:
                return "bus_not_ready"
            # A vcan FD in _fd_unconfirmed was sent and awaits feedback ("unconfirmed"); a send that raised is owed.
            failed = {m for m in self._fd_pending if m in self._fd_send_failed or m not in self._fd_unconfirmed}
            if joint_name is None:
                if failed:
                    return "pending"
                return "unconfirmed" if self._fd_pending else "sent"
            motor_id = self._record_by_joint(joint_name).config.motor_id
            if motor_id in failed:
                return "pending"
            return "unconfirmed" if motor_id in self._fd_pending else "sent"

    def _explicit_exit_locked(self, motor_id: int | None) -> None:
        """FD for an explicit operator release.

        Not coalesced with an earlier FD (the drive may be enabled again), but at most 10 Hz per ID: a GUI hold that
        re-stages a DISABLED command at 20 Hz must not flood the bus. A release that cannot go out now (bus not
        ready) is owed: the ID is armed, so the scheduler sends the FD when the bus is ERROR-ACTIVE again.
        """

        if motor_id is None:
            return
        now = self._clock()
        if now - self._last_explicit_fd.get(motor_id, -1e9) >= 0.1:
            self._last_explicit_fd[motor_id] = now
            self._last_disabled.discard(motor_id)
        if not self._fd_ready and self.tx_policy != "RX_ONLY":
            self._armed.add(motor_id)
        self._send_exit_locked(motor_id)

    def apply_command(self, joint_name: str, command: MotorCommand) -> None:
        """Validate at the core safety boundary and stage for the cyclic worker."""

        with self._lock:
            record = self._record_by_joint(joint_name)
            if command.mode is ControlMode.DISABLED:
                self.manager.request_disable(record.config.slot_index)
                self._command_updated.pop(record.config.slot_index, None)
                if self.backend == "socketcan" and record.config.runtime_supported:
                    self._explicit_exit_locked(record.config.motor_id)
                return
            if self.backend == "socketcan" and self.tx_policy != "MOTION":
                raise MotorRuntimeError(f"movement is blocked by {self.tx_policy} TX policy")
            if not self._transmit_ready:
                raise MotorRuntimeError("motor CAN bus is not transmit-ready")
            # Operator/ROS commands are in joint coordinates; limits, the drive range and the
            # scheduler work in raw motor coordinates (identity while the frame is inactive).
            command = self._to_raw_command(record.config, command)
            self._check_position_step_locked(record, command)
            try:
                self.manager.apply_command(record.config.slot_index, command)
            except MotorManagerError as exc:
                raise MotorRuntimeError(str(exc)) from exc
            self._command_updated[record.config.slot_index] = self._clock()
            self._command_hold.pop(record.config.slot_index, None)
            self._last_disabled.discard(record.config.motor_id)

    def command_holds(self) -> dict[str, float]:
        """joint_name -> seconds since its command went stale, for slots holding position (command_timeout_action)."""

        now = self._clock()
        with self._lock:
            return {
                r.config.joint_name: now - self._command_hold[r.config.slot_index]
                for r in self.manager.records.values()
                if r.config.slot_index in self._command_hold and r.config.slot_index in self._command_updated
            }

    def _check_position_step_locked(self, record: MotorRecord, command: MotorCommand) -> None:
        """A staged position target may move at most ``max_position_step_rad`` from the previous one (audit #6).

        Reference: the previous staged POSITION/RAW_MIT target, else (first command after Enable, or after VELOCITY)
        the latest feedback. A program client must ramp like the GUI does (15 deg/s at 20 Hz = 0.75 deg/step).
        Checked once at staging, never in the 50 Hz cycle: a refusal keeps the previous target sent until it goes
        stale, then command_timeout_action decides (default hold).
        """

        if command.mode not in {ControlMode.POSITION, ControlMode.RAW_MIT} or command.position is None:
            return
        previous = record.command
        if self.backend == "mock" and previous.mode in {ControlMode.POSITION, ControlMode.RAW_MIT} and previous.position is not None:
            # the mock backend never runs the scheduler, so nothing is ever "sent": the staged target is the reference (review 2026-10-14)
            reference = previous.position
        elif previous.mode in {ControlMode.POSITION, ControlMode.RAW_MIT} and record.config.slot_index in self._position_sent:
            # what the drive last received, not the staged target: several stagings between two scheduler ticks
            # must not walk the target away step by step (review 2026-10-08); a never-sent target is no reference
            reference = self._last_sent_position[record.config.slot_index]
        else:
            reference = record.state.position_rad
        if reference is None or not math.isfinite(reference):
            raise MotorRuntimeError("no reference position for the step limit; fresh feedback is required")
        step = abs(float(command.position) - reference)
        if not step <= self.max_position_step_rad:
            raise MotorRuntimeError(
                f"position step {math.degrees(step):.1f} deg exceeds max_position_step_rad "
                f"({math.degrees(self.max_position_step_rad):.1f} deg); ramp the target")

    @staticmethod
    def _to_raw_command(config: MotorConfig, command: MotorCommand) -> MotorCommand:
        if not config.frame_active:
            return command
        return replace(
            command,
            position=None if command.position is None else config.raw_position(command.position),
            velocity=config.signed(command.velocity),
            torque_ff=config.signed(command.torque_ff),
        )

    def emergency_stop(self) -> None:
        """Latch E-stop, erase all desired motion and best-effort FD-disable known IDs."""

        with self._lock:
            self._discovery_stop.set()
            self._safe_poll_stop.set()
            self._safe_poll_active = False
            self.manager.emergency_stop()
            self._command_updated.clear()
            if self.backend == "socketcan":
                self._last_disabled.clear()
                for motor_id in sorted(self._known_supported_ids()):
                    self._send_exit_locked(motor_id)

    def reset_estop(self) -> None:
        """Reset only the software latch; all motors remain requested disabled."""

        with self._lock:
            self.manager.reset_estop()
            self._clear_active_commands_locked()

    @property
    def safe_poll_active(self) -> bool:
        with self._lock:
            return self._safe_poll_active

    def start_motor_discovery(self, *, response_window_s: float = 0.08) -> None:
        """Start an explicit FD-only scan of supported IDs 0x01 through 0x0F."""

        if not math.isfinite(response_window_s) or response_window_s <= 0:
            raise MotorRuntimeError("discovery response window must be positive")
        with self._lock:
            if self.backend != "socketcan":
                # MOCK: nothing is scanned or sent; this only refreshes the mock feedback of the assigned slots.
                self.mock_feedback_tick()
                return
            if not self._running.is_set() or not self._transmit_ready:
                raise MotorRuntimeError("SocketCAN motor bus is not transmit-ready")
            if self.manager.estop_latched:
                raise MotorRuntimeError("software E-stop is latched")
            if self._safe_poll_active:
                raise MotorRuntimeError("stop safe feedback polling before discovery")
            if any(r.state.requested_enable or r.command.mode is not ControlMode.DISABLED
                   for r in self.manager.records.values()):
                raise MotorRuntimeError("all motors must be disabled before discovery")
            if self._discovery_thread is not None and self._discovery_thread.is_alive():
                raise MotorRuntimeError("motor discovery is already running")
            self._discovery_stop.clear()
            self._discovery_thread = threading.Thread(
                target=self._discovery_loop,
                args=(float(response_window_s),),
                name="mit-fd-only-discovery",
                daemon=True,
            )
            self._discovery_thread.start()

    def stop_motor_discovery(self) -> None:
        """Ask a running FD-only discovery scan to stop after its current ID."""

        with self._lock:
            self._discovery_stop.set()

    def start_safe_feedback_poll(self, *, rate_hz: float = 5.0) -> None:
        """Start explicit low-rate Exit Motor Mode polling (FD payload only)."""

        if isinstance(rate_hz, bool) or not isinstance(rate_hz, (int, float)) or not math.isfinite(float(rate_hz)) or not 0 < rate_hz <= 10:
            raise MotorRuntimeError("safe poll rate must be in (0, 10] Hz per motor")
        with self._lock:
            if self.backend != "socketcan":
                self._safe_poll_active = True
                self._safe_poll_stop.clear()
                return
            if not self._running.is_set() or not self._transmit_ready:
                raise MotorRuntimeError("SocketCAN motor bus is not transmit-ready")
            if self.manager.estop_latched:
                raise MotorRuntimeError("software E-stop is latched")
            if self._discovery_thread is not None and self._discovery_thread.is_alive():
                raise MotorRuntimeError("stop discovery before safe feedback polling")
            if self._safe_poll_active and self._safe_poll_thread is not None and self._safe_poll_thread.is_alive():
                return   # already polling (it skips enabled motors): a second thread would double the rate per ID
            if any(r.state.requested_enable or r.command.mode is not ControlMode.DISABLED
                   for r in self.manager.records.values()):
                raise MotorRuntimeError("all motors must be disabled before safe feedback polling")
            ids = self._known_supported_ids()
            if not ids:
                raise MotorRuntimeError("discover or configure supported motor IDs before safe polling")
            # A fresh Event per run: an old thread still finishing its wait keeps its own (set) Event and exits.
            stop = self._safe_poll_stop = threading.Event()
            self._safe_poll_active = True
            self._safe_poll_thread = threading.Thread(
                target=self._safe_poll_loop,
                args=(tuple(sorted(ids)), float(rate_hz), stop),
                name="mit-fd-only-safe-poll",
                daemon=True,
            )
            self._safe_poll_thread.start()

    def stop_safe_feedback_poll(self) -> None:
        with self._lock:
            self._safe_poll_stop.set()
            self._safe_poll_active = False

    def configure_motor_mapping(self, slot_index: int, motor_id: int,
                                joint_name: str,
                                *, mapping_confirmed: bool | None = None) -> None:
        """Assign a CAN ID to one slot; local config only. mapping_confirmed is never set here unless the caller passes it
        (the operator confirms the wiring by editing motors.json, not through /motor/set_mapping)."""

        if isinstance(motor_id, bool) or not isinstance(motor_id, int) or not (motor_id == 0 or 1 <= motor_id <= 0x0F):
            raise MotorRuntimeError("mapping supports ID 0x01 through 0x0F; use 0 to unassign")
        with self._lock:
            record = self.manager.get_motor(slot_index)
            if record.state.requested_enable or record.command.mode is not ControlMode.DISABLED:
                raise MotorRuntimeError("disable the selected slot before changing its mapping")
            try:
                self.manager.configure_motor_mapping(
                    slot_index,
                    None if motor_id == 0 else motor_id,
                    joint_name,
                    mapping_confirmed=False if mapping_confirmed is None else mapping_confirmed,
                )
            except MotorManagerError as exc:
                raise MotorRuntimeError(str(exc)) from exc

    def mock_feedback_tick(self, *, now: float | None = None) -> None:
        """Feed one deterministic MOCK reply per assigned slot through the existing decoder."""

        if self.backend != "mock":
            return
        timestamp = self._clock() if now is None else float(now)
        # This is a literal offline fixture corresponding to a legal MIT reply (Node 6);
        # it intentionally does not derive bytes from the production encoder. Only its
        # ID nibble is re-addressed to each assigned slot; the error nibble stays as is.
        fixture = bytes.fromhex("06 68 27 7F F8 00 27 21")
        with self._lock:
            for record in self.manager.records.values():
                motor_id = record.config.motor_id
                if motor_id is None or not record.config.runtime_supported:
                    continue
                payload = bytes([(fixture[0] & 0xF0) | motor_id]) + fixture[1:]
                try:
                    feedback = decode_feedback(0x10 + motor_id, payload, record.config.mit_limits or DEFAULT_LIMITS)
                except MITCodecError:
                    continue
                self.manager.receive_feedback(feedback, received_at=timestamp)

    def snapshots(self) -> tuple[MotorRecord, ...]:
        with self._lock:
            self.manager.mark_stale_motors(now=self._clock())
            return tuple(self.manager.records[index] for index in sorted(self.manager.records))

    def joint_feedback(self) -> tuple[tuple[str, float, float, float], ...]:
        """Return only fresh assigned feedback; never invent data in REAL mode."""

        now = self._clock()
        with self._lock:
            self.manager.mark_stale_motors(now=now)
            values = []
            for record in self.manager.records.values():
                state = record.state
                if (
                    record.config.motor_id is None
                    or not record.config.runtime_supported
                    or not state.online
                    or state.last_feedback_time is None
                    or now - state.last_feedback_time > self.feedback_timeout_s
                    or state.position_rad is None
                    or state.velocity_rad_s is None
                    or state.torque_nm is None
                ):
                    continue
                # Joint coordinates once direction and zero_offset are both configured;
                # until then the raw decoded motor values (identity, nothing is guessed).
                config = record.config
                values.append((config.joint_name, config.joint_position(state.position_rad),
                               config.signed(state.velocity_rad_s), config.signed(state.torque_nm)))
            return tuple(values)

    def metrics(self) -> RuntimeMetrics:
        with self._lock:
            self._update_rates_locked()
            return RuntimeMetrics(
                backend=self.backend,
                tx_policy=self.tx_policy,
                transmit_ready=self.backend == "socketcan" and self._transmit_ready,
                bus_state=self._bus_state,
                rx_rate_hz=self._rx_rate_hz,
                tx_rate_hz=self._tx_rate_hz,
                rx_total=self._rx_total,
                tx_total=self._tx_total,
                malformed_rx=self._malformed_rx,
                unknown_rx=self._unknown_rx,
                transport_errors=self._transport_errors,
                scheduler_running=self.backend == "socketcan" and self._running.is_set(),
                scheduler_faults=self._scheduler_faults,
                fd_pending_ids=tuple(sorted(self._fd_pending)),
                armed_ids=tuple(sorted(self._armed)),
            )

    def step_scheduler_once(self, *, now: float | None = None) -> int:
        """Run one deterministic scheduler iteration (also used by fake tests)."""

        timestamp = self._clock() if now is None else float(now)
        sent = 0
        with self._lock:
            if self.backend != "socketcan" or not self._fd_ready:
                return 0
            self._retry_pending_fd_locked(timestamp)
            self._send_owed_fd_locked()
            if not self._transmit_ready:   # degraded bus: releases only, no MIT and no keep-alive FC
                return 0
            for record in self.manager.records.values():
                config, state, command = record.config, record.state, record.command
                motor_id = config.motor_id
                if motor_id is None or not config.runtime_supported:
                    continue
                if not state.requested_enable:
                    continue
                if command.mode is ControlMode.DISABLED:
                    self._keepalive_locked(record, timestamp)
                    continue
                updated = self._command_updated.get(config.slot_index)
                if updated is None:   # enabled with a target but no staging time: never hold a pre-Enable command
                    self._disable_record_locked(record)
                    continue
                if (
                    not state.online
                    or state.last_feedback_time is None
                    or timestamp - state.last_feedback_time > self.feedback_timeout_s
                    or state.fault_latched
                    or self.manager.estop_latched
                ):
                    self._disable_record_locked(record)
                    continue
                stale = timestamp - updated > self.command_timeout_s
                # Hold only a stiff POSITION/RAW_MIT target that the drive has already received a position for.
                # kp below one 12-bit LSB (DEFAULT_LIMITS.kp range / 4095, as in mit_codec) packs as 0: no stiffness, release
                if stale and not (
                    self.command_timeout_action == "hold"
                    and command.mode in {ControlMode.POSITION, ControlMode.RAW_MIT}
                    and command.kp >= (DEFAULT_LIMITS.kp[1] - DEFAULT_LIMITS.kp[0]) / 4095
                    and config.slot_index in self._position_sent
                ):
                    self._disable_record_locked(record)
                    continue
                try:
                    if stale:
                        # Hold frame built here, not the staged command (its velocity or feed-forward torque may be a ramp).
                        self._command_hold.setdefault(config.slot_index, updated + self.command_timeout_s)
                        command = replace(command, position=self._last_sent_position[config.slot_index],
                                          velocity=0.0, torque_ff=0.0)
                    else:
                        self._command_hold.pop(config.slot_index, None)
                    self.manager.apply_command(config.slot_index, command)
                    limits = config.mit_limits
                    if limits is None:
                        raise MotorRuntimeError("MIT ranges (07-23/24/25) have not been configured")
                    payload = pack_control(MITCommand(
                        p=float(command.position),
                        v=command.velocity,
                        kp=command.kp,
                        kd=command.kd,
                        tff=command.torque_ff,
                    ), motor_id=motor_id, limits=limits)
                    self._send_locked(motor_id, payload)
                    self._last_sent_position[config.slot_index] = float(command.position)
                    if command.mode in {ControlMode.POSITION, ControlMode.RAW_MIT}:
                        self._position_sent.add(config.slot_index)
                    else:   # a VELOCITY frame's position field is not a held position: no hold after it
                        self._position_sent.discard(config.slot_index)
                except Exception:
                    # Contained per slot: this motor is disabled (best-effort FD) and counted in
                    # scheduler_faults; the remaining slots still get their frame this cycle.
                    self._transport_errors += 1
                    self._scheduler_faults += 1
                    self._disable_record_locked(record)
                    continue
                sent += 1
            self._update_rates_locked()
        return sent

    def _keepalive_locked(self, record: MotorRecord, now: float) -> None:
        """Enabled with no staged command: keep the feedback fresh (option A1, 2026-09-30).

        Nothing is sent while the feedback is fresh. Once it is older than ``_KEEPALIVE_AFTER_S`` the
        documented Enter Motor Mode frame (FC) is re-sent at no more than ``keepalive_hz``; this path can
        build no other payload and only runs under the MOTION policy. Feedback older than
        ``feedback_timeout_s`` fails closed like a commanded motor: disable and best-effort FD. The drive's
        response to a repeated FC is UNVERIFIED on hardware (the vendor documents do not specify feedback
        timing); a single-motor hardware test must confirm it before this is relied on.
        """

        state, config = record.state, record.config
        if (
            not state.online
            or state.last_feedback_time is None
            or now - state.last_feedback_time > self.feedback_timeout_s
            or state.fault_latched
            or self.manager.estop_latched
        ):
            self._disable_record_locked(record)
            return
        if self.tx_policy != "MOTION" or self.keepalive_hz <= 0:
            return
        if now - state.last_feedback_time <= self._KEEPALIVE_AFTER_S:
            return
        last = self._last_keepalive.get(config.slot_index)
        if last is not None and now - last < 1.0 / self.keepalive_hz:
            return
        try:
            self._send_special_locked(config.motor_id, SpecialCommand.ENTER_MOTOR_MODE)
            self._last_keepalive[config.slot_index] = now
        except Exception:
            self._transport_errors += 1
            self._scheduler_faults += 1
            self._disable_record_locked(record)

    def shutdown(self, *, best_effort_disable: bool = True, join_timeout_s: float = 1.0) -> None:
        """Stop workers and close the socket; real shutdown optionally FD-disables."""

        with self._lock:
            if self._shutdown:
                return
            self.manager.emergency_stop()
            self._discovery_stop.set()
            self._safe_poll_stop.set()
            self._safe_poll_active = False
            self._command_updated.clear()
            if best_effort_disable and self.backend == "socketcan" and self._transport is not None:
                self._last_disabled.clear()
                for motor_id in sorted(self._known_supported_ids()):
                    self._send_exit_locked(motor_id)
            self._running.clear()
            transport, self._transport = self._transport, None
            self._shutdown = True
        for thread in (self._rx_thread, self._tx_thread,
                       self._discovery_thread, self._safe_poll_thread):
            if thread is not None and thread is not threading.current_thread():
                thread.join(timeout=max(0.0, join_timeout_s))
        if transport is not None:
            try:
                transport.close()
            except Exception:
                with self._lock:
                    self._transport_errors += 1
                    self._bus_state = "CLOSE ERROR"
        with self._lock:
            self.manager.mark_all_offline()
            if self.backend == "socketcan" and self._bus_state != "CLOSE ERROR":
                self._bus_state = "DISCONNECTED"

    def _rx_loop(self) -> None:
        while self._running.is_set():
            transport = self._transport
            if transport is None:
                return
            try:
                frame = transport.receive(timeout=0.05)
            except Exception:
                with self._lock:
                    self._transport_errors += 1
                    self._bus_state = "RX ERROR"
                    self._fail_bus_locked()
                self._running.clear()
                callback = self.on_bus_fault
                if callback is not None:
                    try:
                        callback()
                    except Exception:
                        with self._lock:
                            self._transport_errors += 1
                return
            if frame is not None:
                self.receive_frame(frame, received_at=self._clock())

    def _fail_bus_locked(self) -> None:
        """Receive is gone, so the scheduler can no longer supervise feedback: stop every active
        motor (best-effort FD, still subject to the TX policy) and mark the bus unhealthy so a
        multi-bus fault policy sees it."""

        for record in self.manager.records.values():
            if record.state.requested_enable or record.command.mode is not ControlMode.DISABLED:
                self._disable_record_locked(record)
        self._command_updated.clear()
        self._rx_failed = True
        self._bus_healthy = False
        self._transmit_ready = False
        self._fd_ready = False

    def _scheduler_loop(self) -> None:
        period = 1.0 / self.control_rate_hz
        deadline = self._clock()
        while self._running.is_set():
            deadline += period
            try:
                self.step_scheduler_once(now=self._clock())
            except Exception:
                # Per-slot faults are already contained inside step_scheduler_once; anything else must
                # not kill the cyclic worker silently, so it is counted and the loop continues.
                with self._lock:
                    self._scheduler_faults += 1
            remaining = deadline - self._clock()
            if remaining < -period:
                deadline = self._clock()
                remaining = 0.0
            if remaining > 0:
                time.sleep(remaining)

    def _discovery_loop(self, response_window_s: float) -> None:
        for motor_id in range(0x01, 0x10):
            if self._discovery_stop.is_set() or not self._running.is_set():
                return
            with self._lock:
                if not self._transmit_ready or self._safe_poll_active:
                    return
                self._last_disabled.discard(motor_id)
                self._send_exit_locked(motor_id)
                # Permit a later probe/disable after this scan has already
                # sent the ID once. _last_disabled only coalesces duplicates.
                self._last_disabled.discard(motor_id)
            self._discovery_stop.wait(response_window_s)

    def _safe_poll_loop(self, motor_ids: tuple[int, ...], rate_hz: float, stop: threading.Event) -> None:
        interval = 1.0 / rate_hz
        per_id_wait = interval / max(1, len(motor_ids))
        while not stop.is_set() and self._running.is_set():
            for motor_id in motor_ids:
                if stop.is_set() or not self._running.is_set():
                    break
                with self._lock:
                    if stop.is_set() or not self._transmit_ready or not self._safe_poll_active:
                        if stop is self._safe_poll_stop:   # a bus drop ends this run: clear it or polling never resumes
                            self._safe_poll_active = False
                        return
                    record = self.manager.get_motor_by_id(motor_id)
                    # An enabled motor (or one with a staged command) is never polled: the FD would release it.
                    # It answers its own MIT/FC frames. A motor armed without requested_enable is polled: that FD
                    # is the release the scheduler owes it anyway (armed-without-requested_enable path).
                    if record is None or not (record.state.requested_enable
                                              or record.command.mode is not ControlMode.DISABLED):
                        # The only payload this path can construct is FD.
                        self._last_disabled.discard(motor_id)
                        self._send_exit_locked(motor_id)
                        self._last_disabled.discard(motor_id)
                stop.wait(per_id_wait)   # a skipped ID keeps its slot: no ID is polled faster than rate_hz
        with self._lock:
            if stop is self._safe_poll_stop:
                self._safe_poll_active = False

    def _record_by_joint(self, joint_name: str) -> MotorRecord:
        if not isinstance(joint_name, str) or not joint_name:
            raise MotorRuntimeError("joint_name must be non-empty")
        matches = [r for r in self.manager.records.values() if r.config.joint_name == joint_name]
        if len(matches) != 1:
            raise MotorRuntimeError(f"unknown or ambiguous joint_name {joint_name!r}")
        record = matches[0]
        if record.config.motor_id is None:
            raise MotorRuntimeError(f"{joint_name} is UNASSIGNED / NOT PRESENT")
        if not record.config.runtime_supported:
            raise MotorRuntimeError("SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK")
        return record

    def _check_fresh_feedback(self, record: MotorRecord) -> None:
        now = self._clock()
        state = record.state
        if not state.online or state.last_feedback_time is None:
            raise MotorRuntimeError("motor is offline; fresh feedback is required")
        if now - state.last_feedback_time > self.feedback_timeout_s:
            raise MotorRuntimeError("motor feedback is stale")
        if state.error_code != 0 or state.fault_latched:
            raise MotorRuntimeError("motor fault is latched")

    def _send_special_locked(self, motor_id: int | None, special: SpecialCommand) -> None:
        if motor_id is None:
            raise MotorRuntimeError("motor_id is unassigned")
        payload = pack_special_command(motor_id, special)
        self._send_locked(motor_id, payload)

    def _send_exit_locked(self, motor_id: int | None) -> None:
        if motor_id is None or not self._fd_ready or self._transport is None:
            return
        if motor_id in self._last_disabled:
            return
        # Only a release of a motor this driver put into motor mode (armed) is tracked on a virtual bus.
        virtual_release = self._bus_virtual and motor_id in self._armed
        try:
            self._send_special_locked(motor_id, SpecialCommand.EXIT_MOTOR_MODE)
            if virtual_release:
                # A vcan send always succeeds, even when the userspace bridge to the adapter is down or its write
                # failed. So the FD is not final: it stays pending (10 Hz retry) until feedback confirms it.
                # Only the first send time is kept, so retries never move the confirmation window.
                self._fd_pending.add(motor_id)
                self._fd_send_failed.discard(motor_id)
                self._fd_unconfirmed.setdefault(motor_id, self._clock())
                return
            self._last_disabled.add(motor_id)
            self._fd_pending.discard(motor_id)
            self._fd_send_failed.discard(motor_id)
            self._armed.discard(motor_id)
        except Exception:
            self._transport_errors += 1
            self._fd_pending.add(motor_id)
            self._fd_send_failed.add(motor_id)   # _fd_unconfirmed is kept: a raised send does not move the window

    def _confirm_fd_locked(self, motor_id: int) -> None:
        """Virtual bus: feedback from the motor after its FD proves the FD reached it (see _send_exit_locked)."""

        self._fd_unconfirmed.pop(motor_id, None)
        self._fd_pending.discard(motor_id)
        self._fd_send_failed.discard(motor_id)
        record = self.manager.get_motor_by_id(motor_id)
        if record is not None and record.state.requested_enable:
            return   # enabled again: no release is owed, so no _last_disabled entry that would block a later FD
        self._last_disabled.add(motor_id)
        self._armed.discard(motor_id)

    def _send_owed_fd_locked(self) -> None:
        """FD for every armed ID that no slot has enabled any more (see ``_armed``).

        Walks ``_armed`` itself, not the slots: a re-mapped or unassigned slot must not lose the FD. A failed send
        lands in ``_fd_pending`` (10 Hz retry), so it is not repeated every tick. Runs only while the bus is
        transmit-ready, so after a bus fault the FD goes out when the bus is healthy again; a joint still holding a
        load loses torque at that moment.
        """

        if not self._armed:
            return
        enabled = {r.config.motor_id for r in self.manager.records.values() if r.state.requested_enable}
        for motor_id in sorted(self._armed - enabled - self._fd_pending):
            self._last_disabled.discard(motor_id)
            self._send_exit_locked(motor_id)

    def _retry_pending_fd_locked(self, now: float) -> None:
        """Re-send an FD that failed to go out: the motor may still be in motor mode.

        2026-10-01 MIT bench test: 19 s without any FD after the last MIT frame; the failure path used to count the
        error and give up, because ``requested_enable`` was already cleared. At most 10 Hz, only for motors
        that are not enabled again, and only the FD payload (the same ``_send_exit_locked`` path).
        """

        if not self._fd_pending or now - self._fd_retry_at < 0.1:
            return
        self._fd_retry_at = now
        enabled = {r.config.motor_id for r in self.manager.records.values() if r.state.requested_enable}
        self._fd_pending -= enabled
        self._fd_send_failed -= enabled
        for motor_id in sorted(self._fd_pending):
            self._send_exit_locked(motor_id)

    def _send_locked(self, arbitration_id: int, payload: bytes) -> None:
        is_fd = bytes(payload) == bytes.fromhex("FF FF FF FF FF FF FF FD")
        if not (self._fd_ready if is_fd else self._transmit_ready) or self._transport is None:
            raise MotorRuntimeError("CAN transmit interlock is not satisfied")
        if self.tx_policy == "RX_ONLY":
            raise MotorRuntimeError("CAN TX blocked by RX_ONLY policy")
        if self.tx_policy == "FD_ONLY" and bytes(payload) != bytes.fromhex("FF FF FF FF FF FF FF FD"):
            raise MotorRuntimeError("CAN TX blocked: FD_ONLY policy permits only Exit Motor Mode payloads")
        self._transport.send(arbitration_id, payload)
        self._tx_total += 1

    def _disable_record_locked(self, record: MotorRecord) -> None:
        motor_id = record.config.motor_id
        self.manager.request_disable(record.config.slot_index)
        self._command_updated.pop(record.config.slot_index, None)
        self._command_hold.pop(record.config.slot_index, None)
        self._position_sent.discard(record.config.slot_index)
        if motor_id is not None:
            self._send_exit_locked(motor_id)

    def _configured_supported_ids(self) -> set[int]:
        return {
            record.config.motor_id
            for record in self.manager.records.values()
            if record.config.runtime_supported and record.config.motor_id is not None
        }

    def _known_supported_ids(self) -> set[int]:
        return self._configured_supported_ids() | {
            motor_id for motor_id in self.manager.discovered_motors
            if 0x01 <= motor_id <= 0x0F
        }

    def _clear_active_commands_locked(self) -> None:
        for record in self.manager.records.values():
            if record.state.requested_enable or record.command.mode is not ControlMode.DISABLED:
                self.manager.request_disable(record.config.slot_index)
        self._command_updated.clear()

    def _update_rates_locked(self) -> None:
        now = self._clock()
        elapsed = now - self._rate_window_time
        # Several callers (scheduler, node publish tick) reach here within microseconds of each
        # other; only roll the window once it is long enough to give a meaningful rate.
        if elapsed < self._RATE_WINDOW_MIN_S:
            return
        rx_delta = self._rx_total - self._rate_window_rx
        tx_delta = self._tx_total - self._rate_window_tx
        self._rx_rate_hz = rx_delta / elapsed
        self._tx_rate_hz = tx_delta / elapsed
        self._rate_window_time = now
        self._rate_window_rx = self._rx_total
        self._rate_window_tx = self._tx_total
