"""CiA402 Profile Position over SDO: the ``motor_protocol=cia402`` runtime of the ROS motor driver.

Same public API as ``MitMotorRuntime`` (duck typing: motor_node.py and multibus_runtime.py call the same methods),
different wire protocol: PJI106/OMS2 drives with 01-11 = 5 (CIA402_CAN), node n = COB 0x600+n (request) and
0x580+n (reply), expedited 8-byte SDO frames. ``MitMotorRuntime`` is not changed. Offline-tested with a fake
transport. Bench use so far: one joint at a time (Enable, POSITION, Disable, E-stop) on 2026-10-16 with an earlier
revision of this file; this revision only adds the back-off for silent idle slots and a 1 ms lock yield between slots
in _service_pass. Motion at the shipped system.yaml profile (5000 inc/s, 5000 inc/s²), several joints at once,
joints under load, QUICK_STOP_GRACE_S and the single 0x00 sent at shutdown are UNVERIFIED.

Safety rules:
- Every frame goes through ``Cia402MotorRuntime._send_locked``, the TX fence (``frame_allowed``).
- Enable and POSITION are refused unless the slot has the MIT calibration and both cia402 fields (``calibration_gaps``).
- One bus thread is the only reader of the transport. SDO exchanges run under the runtime lock, one at a time.
- A motor is armed from its first enable write until its statusword confirms it off (switch_on_disabled,
  ready_to_switch_on, not_ready_to_switch_on or fault). An armed motor that is no longer enabled (feedback lapsed,
  E-stop, disable) is stopped by the bus thread under MOTION: 0x02 after an E-stop, then 0x00, each re-sent at most
  every STOP_RESEND_S until confirmed.
"""

from __future__ import annotations

import math
import struct
import threading
import time
from typing import Callable, Iterable

from ..motor_manager import MotorManager, MotorManagerError, MotorRecord
from ..motor_model import ControlMode, MotorCommand, MotorConfig, MotorState
from ..socketcan_transport import SocketCANTransport
from .motor_runtime import MitMotorRuntime, MotorRuntimeError, RuntimeMetrics

SDO_REQUEST_BASE = 0x600
SDO_REPLY_BASE = 0x580
UPLOAD_RETRIES = 2   # uploads only: a download is never repeated (a repeated write is not a read)

OBJ_CONTROLWORD = 0x6040
OBJ_STATUSWORD = 0x6041
OBJ_MODE_OF_OPERATION = 0x6060
OBJ_POSITION_ACTUAL = 0x6064
OBJ_TARGET_POSITION = 0x607A
OBJ_PROFILE_VELOCITY = 0x6081
OBJ_PROFILE_ACCELERATION = 0x6083
OBJ_PROFILE_DECELERATION = 0x6084
OBJ_DEVICE_TYPE = 0x1000

CW_DISABLE_VOLTAGE = 0x00
CW_QUICK_STOP = 0x02
CW_SHUTDOWN = 0x06
CW_SWITCH_ON = 0x07
CW_ENABLE_OPERATION = 0x0F
CW_SETPOINT_CLEAR = 0x2F   # bit 4 (new set-point) low, bit 5 (change immediately) kept
CW_SETPOINT_NEW = 0x3F     # bit 4 new set-point, bit 5 change immediately, plus enable operation

SW_FAULT = 1 << 3
# CiA402 statusword states (mask, value, name): a copy of _STATES in the Dexmart HMI tool's cia402 module (DEXMART CANopen Rev 8 §17.1.4.2)
_STATES = (
    (0x4F, 0x00, "not_ready_to_switch_on"),
    (0x4F, 0x40, "switch_on_disabled"),
    (0x6F, 0x21, "ready_to_switch_on"),
    (0x6F, 0x23, "switched_on"),
    (0x6F, 0x27, "operation_enabled"),
    (0x6F, 0x07, "quick_stop_active"),
    (0x4F, 0x0F, "fault_reaction_active"),
    (0x4F, 0x08, "fault"),
)
# A stop is confirmed only in these states: not enabled, not quick stopping, not switched on
OFF_STATES = frozenset({"switch_on_disabled", "ready_to_switch_on", "not_ready_to_switch_on", "fault"})


def decode_state(statusword: int) -> str:
    for mask, value, name in _STATES:
        if statusword & mask == value:
            return name
    return "unknown"

UPLOAD_CMD = 0x40
EXPEDITED_DOWNLOAD_CMDS = (0x23, 0x2B, 0x2F)   # 4, 2 and 1 data bytes
MOTION_DOWNLOAD_INDICES = frozenset({
    OBJ_CONTROLWORD, OBJ_MODE_OF_OPERATION, OBJ_TARGET_POSITION,
    OBJ_PROFILE_VELOCITY, OBJ_PROFILE_ACCELERATION, OBJ_PROFILE_DECELERATION,
})
ENABLE_OUTSIDE_OK_RAD = MitMotorRuntime.ENABLE_OUTSIDE_OK_RAD   # the same rule as the MIT path
INT32_MIN, INT32_MAX = -(1 << 31), (1 << 31) - 1


def frame_allowed(policy: str, arbitration_id: int, payload: bytes) -> bool:
    """TX fence for one frame. FD_ONLY: SDO uploads. MOTION: uploads and expedited downloads to the allowlist.

    RX_ONLY never reaches here (``_send_locked`` refuses it first). NMT, SYNC, PDO, node 0, COB 0x680 and up,
    FD, FC, FE and MIT frames are refused under every policy.
    """

    if policy not in {"FD_ONLY", "MOTION"}:
        return False
    if isinstance(arbitration_id, bool) or not isinstance(arbitration_id, int):
        return False
    data = bytes(payload)
    if not SDO_REQUEST_BASE + 1 <= arbitration_id <= SDO_REQUEST_BASE + 0x7F or len(data) != 8:
        return False
    if data[0] == UPLOAD_CMD:
        return True
    if policy == "MOTION" and data[0] in EXPEDITED_DOWNLOAD_CMDS:
        return (data[1] | data[2] << 8) in MOTION_DOWNLOAD_INDICES
    return False


def calibration_gaps(config: MotorConfig) -> list[str]:
    """What is still missing before Enable or POSITION may run on this slot (empty list = calibrated)."""

    missing = []
    if not config.mapping_confirmed:
        missing.append("mapping_confirmed")
    if not config.enabled_in_config:
        missing.append("enabled_in_config")
    for name in ("direction", "zero_offset", "min_position", "max_position", "max_velocity", "max_torque",
                 "max_kp", "max_kd"):
        if getattr(config, name) is None:
            missing.append(name)
    if config.mit_limits is None:
        missing.append("mit_p_max/mit_v_max/mit_t_max")
    for name in ("cia402_inc_at_mit_zero", "cia402_inc_sign"):
        if getattr(config, name) is None:
            missing.append(name)
    return missing


def _mux(index: int, sub: int) -> bytes:
    return struct.pack("<HB", index, sub)


def _upload(index: int, sub: int) -> bytes:
    return bytes([UPLOAD_CMD]) + _mux(index, sub) + bytes(4)


def _download(index: int, sub: int, data: bytes) -> bytes:
    """Expedited download of 1, 2 or 4 data bytes: command 0x23 | (4 - size) << 2 (0x2F, 0x2B, 0x23)."""

    return bytes([0x23 | (4 - len(data)) << 2]) + _mux(index, sub) + data.ljust(4, b"\0")


class Cia402MotorRuntime:
    """CiA402 Profile Position over SDO; one SocketCAN owner per bus, the public API of MitMotorRuntime."""

    _RATE_WINDOW_MIN_S = 0.5
    # After a quick stop (controlword 0x02) the drive decelerates before it disables itself; the owed 0x00 waits
    # this long, counted from the first 0x02.
    QUICK_STOP_GRACE_S = 1.0   # UNVERIFIED: no bench measurement of the stop time
    STOP_RESEND_S = 0.1        # one stop attempt (statusword read and/or controlword) per armed motor at most this often
    SILENT_RETRY_S = 2.0       # an idle slot whose poll raised is not polled again for this long (_slot_due_locked)
    ENABLE_POLLS = 10          # 6041h reads while waiting for switch_on_disabled before shutdown (bounded by count)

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
        keepalive_hz: float = 0.0,
        max_position_step_rad: float = math.radians(10.0),
        inc_per_output_rev: float = 180000.0,   # measured against MIT p (one bench motor 180030; 11 motors fit
        # 90000 + p*180000/2pi within 0.016 rad); not measured under load
        sdo_timeout_s: float = 0.05,
        profile_velocity_inc_s: int = 1000,
        profile_accel_inc_s2: int = 2000,
        transport_factory: Callable[[str], object] | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if backend not in {"mock", "socketcan"}:
            raise MotorRuntimeError("backend must be 'mock' or 'socketcan'")
        if not isinstance(command_timeout_action, str) or command_timeout_action not in {"hold", "release"}:
            raise MotorRuntimeError("command_timeout_action must be 'hold' or 'release'")
        for label, value in (
            ("control_rate_hz", control_rate_hz), ("feedback_timeout_s", feedback_timeout_s),
            ("command_timeout_s", command_timeout_s), ("max_position_step_rad", max_position_step_rad),
            ("inc_per_output_rev", inc_per_output_rev), ("sdo_timeout_s", sdo_timeout_s),
        ):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)) or value <= 0:
                raise MotorRuntimeError(f"{label} must be a finite positive number")
        for label, value in (("profile_velocity_inc_s", profile_velocity_inc_s),
                             ("profile_accel_inc_s2", profile_accel_inc_s2)):
            if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= 0xFFFFFFFF:
                raise MotorRuntimeError(f"{label} must be an integer in [1, 4294967295]")
        if backend == "socketcan" and not interface.strip():
            raise MotorRuntimeError("motor CAN interface is required for SocketCAN")

        self.backend = backend
        if backend == "mock":
            self.tx_policy = "MOCK"
        else:
            policy = "RX_ONLY" if tx_policy is None else tx_policy   # exact match only, like MitMotorRuntime
            if policy not in {"RX_ONLY", "FD_ONLY", "MOTION"}:
                raise MotorRuntimeError("tx_policy must be RX_ONLY, FD_ONLY, or MOTION")
            self.tx_policy = policy
        self.interface = interface.strip()
        self.control_rate_hz = float(control_rate_hz)
        self.feedback_timeout_s = float(feedback_timeout_s)
        self.command_timeout_s = float(command_timeout_s)
        self.command_timeout_action = command_timeout_action
        self.keepalive_hz = float(keepalive_hz)   # accepted for the shared node call; CiA402 has no FC keep-alive
        self.max_position_step_rad = float(max_position_step_rad)
        self.inc_per_output_rev = float(inc_per_output_rev)
        self.sdo_timeout_s = float(sdo_timeout_s)
        self.profile_velocity_inc_s = profile_velocity_inc_s
        self.profile_accel_inc_s2 = profile_accel_inc_s2
        self._clock = clock
        self.manager = MotorManager(configs, feedback_timeout_s=self.feedback_timeout_s, clock=clock)
        self._transport_factory = transport_factory or SocketCANTransport
        self._transport: object | None = None
        self._lock = threading.RLock()
        self._running = threading.Event()
        self._transmit_ready = backend == "mock"
        self._bus_healthy = backend == "mock"
        self._rx_failed = False
        self._bus_thread: threading.Thread | None = None
        self._discovery_thread: threading.Thread | None = None
        self._discovery_stop = threading.Event()
        self._poll_active = False
        self._poll_rate_hz = 5.0
        self._dirty: set[int] = set()          # slots with a staged POSITION set-point that is not written yet
        self._ack_pending: set[int] = set()    # slots whose 0x3F went out: bit 4 is cleared at their next service
        self._staged: dict[int, tuple[float, int]] = {}   # slot -> (raw p, target in 6064h units)
        self._last_sent_raw: dict[int, float] = {}
        self._command_updated: dict[int, float] = {}
        self._command_hold: dict[int, float] = {}
        self._last_service: dict[int, float] = {}
        self._silent_until: dict[int, float] = {}   # idle slot -> no poll before this time (its last service raised)
        self._armed: set[int] = set()          # node ids the drive may still hold enabled (no OFF statusword since)
        self._quick_stop_at: dict[int, float] = {}    # node -> first 0x02 of its E-stop; cleared once a 0x00 goes out
        self._stop_attempt_at: dict[int, float] = {}  # node -> last stop attempt (statusword read or controlword)
        self._rx_total = 0
        self._tx_total = 0
        self._unknown_rx = 0
        self._transport_errors = 0
        self._scheduler_faults = 0
        self._rate_window_time = clock()
        self._rate_window_rx = 0
        self._rate_window_tx = 0
        self._rx_rate_hz = 0.0
        self._tx_rate_hz = 0.0
        self._bus_state = "MOCK" if backend == "mock" else "NOT CONNECTED"
        self._shutdown = False
        # Called (outside the lock) after the bus thread died; a composite runtime applies its bus fault policy.
        self.on_bus_fault: Callable[[], None] | None = None

    # ------------------------------------------------------------------ state
    @property
    def transport(self) -> object | None:
        return self._transport

    @property
    def running(self) -> bool:
        return self._running.is_set()

    @property
    def bus_healthy(self) -> bool:
        with self._lock:
            return self._bus_healthy

    def start(self) -> None:
        """Open the bus and start its thread. Opening does not transmit: a motor is touched only after Enable."""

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
            self._bus_thread = threading.Thread(target=self._bus_loop, name="cia402-socketcan-bus", daemon=True)
            self._bus_thread.start()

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
        """Fail closed unless the bus is UP, ERROR-ACTIVE and bitrate-matched (virtual: admin-UP only).

        Unlike the MIT path there is no FD-only state: SDO needs ERROR-ACTIVE, so ERROR-PASSIVE is not transmit-ready.
        """

        state = (can_state or "").upper()
        if virtual:
            link_ok = operstate.upper() == "UP"
            controller_ok = True
        else:
            link_ok = operstate.upper() == "UP" and bitrate == expected_bitrate and listen_only is False
            controller_ok = state == "ERROR-ACTIVE"
        with self._lock:
            healthy = link_ok and controller_ok and not self._rx_failed
            self._bus_healthy = healthy
            self._transmit_ready = healthy and self.tx_policy in {"FD_ONLY", "MOTION"}
            if virtual:
                self._bus_state = "RX ERROR" if self._rx_failed else "VIRTUAL"
            else:
                self._bus_state = "RX ERROR" if self._rx_failed else (can_state or "UNKNOWN").upper()
            if not healthy:
                self._clear_active_commands_locked()
            return self._transmit_ready

    # ------------------------------------------------------------ operator API
    def enable_motor(self, joint_name: str) -> None:
        """Shutdown, switch on, PP mode, profile values, enable operation. No set-point: the drive holds still."""

        with self._lock:
            record = self._record_by_joint(joint_name)
            gaps = calibration_gaps(record.config)
            if gaps:
                raise MotorRuntimeError(
                    f"{joint_name}: Enable refused, slot not calibrated for CiA402: missing {', '.join(gaps)}")
            profile_rad_s = self.profile_velocity_inc_s * 2.0 * math.pi / self.inc_per_output_rev   # 6081h in rad/s
            if profile_rad_s > record.config.max_velocity:
                raise MotorRuntimeError(
                    f"{joint_name}: Enable refused, profile velocity {self.profile_velocity_inc_s} inc/s is "
                    f"{profile_rad_s:.3f} rad/s, above max_velocity {record.config.max_velocity:g} rad/s")
            if self._discovery_thread is not None and self._discovery_thread.is_alive():
                raise MotorRuntimeError("stop discovery before Enable")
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
            if position is None:
                raise MotorRuntimeError("no position feedback in joint frame yet; Enable refused")
            if not low - ENABLE_OUTSIDE_OK_RAD <= position <= high + ENABLE_OUTSIDE_OK_RAD:
                raise MotorRuntimeError(
                    f"current position is more than {math.degrees(ENABLE_OUTSIDE_OK_RAD):.0f} deg outside the "
                    "safety range; Enable refused")
            if self.backend == "socketcan":
                self._enable_sequence_locked(record)
            slot = record.config.slot_index
            self._drop_target_locked(slot)
            self._last_sent_raw.pop(slot, None)
            record.command = MotorCommand()
            record.state.requested_enable = True

    def disable_motor(self, joint_name: str) -> None:
        """Clear the target and send controlword 0x00 (disable voltage). A 0x00 that cannot go out stays owed."""

        with self._lock:
            record = self._record_by_joint(joint_name)
            self._drop_target_locked(record.config.slot_index)
            self.manager.request_disable(record.config.slot_index)
            if self.backend == "socketcan":
                self._armed.add(record.config.motor_id)
                self._send_disable_locked(record.config.motor_id)

    def release_status(self, joint_name: str | None = None) -> str:
        """What a Disable or E-stop could do on the wire right now (for the reply text)."""

        with self._lock:
            if self.backend != "socketcan":
                return "mock"
            if self.tx_policy in {"RX_ONLY", "FD_ONLY"}:   # 0x00 is not on the FD_ONLY allowlist
                return "blocked_by_policy"
            if not self._transmit_ready:
                return "bus_not_ready"
            owed = self._armed
            if joint_name is not None:
                owed = owed & {self._record_by_joint(joint_name).config.motor_id}
            return "pending" if owed else "sent"

    def apply_command(self, joint_name: str, command: MotorCommand) -> None:
        """Stage a POSITION target (joint frame); the bus thread writes 607Ah and 0x3F. Only POSITION exists here."""

        with self._lock:
            record = self._record_by_joint(joint_name)
            config, slot = record.config, record.config.slot_index
            if command.mode is ControlMode.DISABLED:
                self.disable_motor(joint_name)
                return
            if command.mode is not ControlMode.POSITION or command.position is None:
                raise MotorRuntimeError(
                    f"motor_protocol cia402 supports POSITION only; {command.mode.value} is not implemented")
            if self.manager.estop_latched:
                raise MotorRuntimeError("software E-stop is latched")
            if self.backend == "socketcan" and self.tx_policy != "MOTION":
                raise MotorRuntimeError(f"movement is blocked by {self.tx_policy} TX policy")
            if not self._transmit_ready:
                raise MotorRuntimeError("motor CAN bus is not transmit-ready")
            gaps = calibration_gaps(config)
            if gaps:
                raise MotorRuntimeError(
                    f"{joint_name}: POSITION refused, slot not calibrated for CiA402: missing {', '.join(gaps)}")
            if not record.state.requested_enable:
                raise MotorRuntimeError(f"{joint_name}: enable the motor before a POSITION command")
            self._check_fresh_feedback(record)
            raw = config.raw_position(float(command.position))   # joint -> MIT raw p (the existing frame)
            if not config.min_position <= raw <= config.max_position:
                raise MotorRuntimeError(f"{joint_name}: target is outside the safety range; POSITION refused")
            self._check_position_step_locked(record, raw)
            inc = self._inc_from_raw(config, raw)
            self._staged[slot] = (raw, inc)
            self._dirty.add(slot)
            record.command = MotorCommand(mode=ControlMode.POSITION, position=raw)
            self._command_updated[slot] = self._clock()
            self._command_hold.pop(slot, None)
            if self.backend == "mock":   # the mock has no drive: the target counts as reached at once
                self._dirty.discard(slot)
                self._last_sent_raw[slot] = raw

    def command_holds(self) -> dict[str, float]:
        now = self._clock()
        with self._lock:
            return {
                r.config.joint_name: now - self._command_hold[r.config.slot_index]
                for r in self.manager.records.values()
                if r.config.slot_index in self._command_hold and r.config.slot_index in self._command_updated
            }

    def emergency_stop(self) -> None:
        """Latch the E-stop, clear all targets, quick stop (0x02) every enabled motor. Under RX_ONLY and FD_ONLY it only latches."""

        with self._lock:
            self._discovery_stop.set()
            self._poll_active = False
            enabled = [r.config.motor_id for r in self.manager.records.values()
                       if r.state.requested_enable and r.config.motor_id is not None]
            self.manager.emergency_stop()
            for slot in list(self.manager.records):
                self._drop_target_locked(slot)
            if self.backend == "socketcan":
                for node in sorted(set(enabled)):
                    self._send_quick_stop_locked(node)

    def reset_estop(self) -> None:
        with self._lock:
            self.manager.reset_estop()
            self._clear_active_commands_locked()

    @property
    def safe_poll_active(self) -> bool:
        with self._lock:
            return self._poll_active

    def start_motor_discovery(self, *, response_window_s: float = 0.08) -> None:
        """SDO upload of 1000h to node IDs 1 through 15 (allowed under FD_ONLY and MOTION)."""

        if not math.isfinite(response_window_s) or response_window_s <= 0:
            raise MotorRuntimeError("discovery response window must be positive")
        with self._lock:
            if self.backend != "socketcan":
                self.mock_feedback_tick()
                return
            if not self._running.is_set() or not self._transmit_ready:
                raise MotorRuntimeError("SocketCAN motor bus is not transmit-ready")
            if self.manager.estop_latched:
                raise MotorRuntimeError("software E-stop is latched")
            if self._discovery_thread is not None and self._discovery_thread.is_alive():
                raise MotorRuntimeError("motor discovery is already running")
            self._discovery_stop.clear()
            self._discovery_thread = threading.Thread(
                target=self._discovery_loop, args=(float(response_window_s),),
                name="cia402-discovery", daemon=True)
            self._discovery_thread.start()

    def stop_motor_discovery(self) -> None:
        with self._lock:
            self._discovery_stop.set()

    def start_safe_feedback_poll(self, *, rate_hz: float = 5.0) -> None:
        """Start SDO polling (6041h and 6064h) of the configured motors at ``rate_hz`` per motor (uploads only)."""

        if isinstance(rate_hz, bool) or not isinstance(rate_hz, (int, float)) or not math.isfinite(float(rate_hz)) \
                or not 0 < rate_hz <= 10:
            raise MotorRuntimeError("safe poll rate must be in (0, 10] Hz per motor")
        with self._lock:
            if self.backend != "socketcan":
                self._poll_active = True
                return
            if not self._running.is_set() or not self._transmit_ready:
                raise MotorRuntimeError("SocketCAN motor bus is not transmit-ready")
            if self.manager.estop_latched:
                raise MotorRuntimeError("software E-stop is latched")
            if self._discovery_thread is not None and self._discovery_thread.is_alive():
                raise MotorRuntimeError("stop discovery before safe feedback polling")
            if not self._poll_ids():
                raise MotorRuntimeError("configure supported motor IDs before safe polling")
            self._poll_rate_hz = float(rate_hz)
            self._poll_active = True

    def stop_safe_feedback_poll(self) -> None:
        with self._lock:
            self._poll_active = False

    def configure_motor_mapping(self, slot_index: int, motor_id: int, joint_name: str,
                                *, mapping_confirmed: bool | None = None) -> None:
        """Assign a node ID to one slot (local config only); the same rules as MitMotorRuntime."""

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
        """MOCK only: an online, fresh state per assigned slot; a POSITION target counts as reached at once."""

        if self.backend != "mock":
            return
        timestamp = self._clock() if now is None else float(now)
        with self._lock:
            for record in self.manager.records.values():
                if record.config.motor_id is None or not record.config.runtime_supported:
                    continue
                state = record.state
                state.online = True
                state.last_feedback_time = timestamp
                state.feedback_count += 1
                if record.command.mode is ControlMode.POSITION and record.command.position is not None:
                    state.position_rad = record.command.position
                elif state.position_rad is None:
                    state.position_rad = 0.0   # MOCK fixed value, never a drive reading

    def snapshots(self) -> tuple[MotorRecord, ...]:
        with self._lock:
            self.manager.mark_stale_motors(now=self._clock())
            return tuple(self.manager.records[index] for index in sorted(self.manager.records))

    def joint_feedback(self) -> tuple[tuple[str, float, float, float], ...]:
        """Fresh feedback of assigned, runtime-supported slots that have a position (socketcan: only slots with
        cia402_inc_at_mit_zero/cia402_inc_sign; mock: every assigned slot); joint coordinates only when
        direction and zero_offset are set (else raw motor p, see frame_active). Velocity and effort are not read over this protocol: NaN, never a guess."""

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
                ):
                    continue
                values.append((record.config.joint_name, record.config.joint_position(state.position_rad),
                               math.nan, math.nan))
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
                malformed_rx=0,
                unknown_rx=self._unknown_rx,
                transport_errors=self._transport_errors,
                scheduler_running=self.backend == "socketcan" and self._running.is_set(),
                scheduler_faults=self._scheduler_faults,
                armed_ids=tuple(sorted(self._armed)),
            )

    def step_bus_once(self) -> None:
        """One receive poll and one service pass, without the thread (offline tests)."""

        with self._lock:
            if self._transport is not None:
                frame = self._transport.receive(timeout=0.0)
                if frame is not None:
                    self._rx_total += 1
        self._service_pass(self._clock())

    def shutdown(self, *, best_effort_disable: bool = True, join_timeout_s: float = 1.0) -> None:
        with self._lock:
            if self._shutdown:
                return
            self.manager.emergency_stop()
            self._discovery_stop.set()
            self._poll_active = False
            for slot in list(self.manager.records):
                self._drop_target_locked(slot)
            if best_effort_disable and self.backend == "socketcan" and self._transport is not None:
                for node in sorted(self._armed):
                    self._send_disable_locked(node)
            self._running.clear()
            transport, self._transport = self._transport, None
            self._shutdown = True
        for thread in (self._bus_thread, self._discovery_thread):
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

    # ------------------------------------------------------------ SDO (one owner per bus)
    def _send_locked(self, arbitration_id: int, payload: bytes) -> None:
        """The single TX choke point. RX_ONLY blocks everything; FD_ONLY and MOTION pass only ``frame_allowed``."""

        if not self._transmit_ready or self._transport is None:
            raise MotorRuntimeError("CAN transmit interlock is not satisfied")
        if self.tx_policy == "RX_ONLY":
            raise MotorRuntimeError("CAN TX blocked by RX_ONLY policy")
        if not frame_allowed(self.tx_policy, arbitration_id, payload):
            raise MotorRuntimeError(
                f"CAN TX blocked by {self.tx_policy} policy: CiA402 frame 0x{arbitration_id:03X} is not allowed")
        try:
            self._transport.send(arbitration_id, bytes(payload))
        except Exception as exc:
            self._transport_errors += 1
            raise MotorRuntimeError(f"CAN send failed: {exc}") from exc
        self._tx_total += 1

    def _request_locked(self, node: int, request: bytes, index: int, sub: int) -> bytes | None:
        """Send one SDO request and wait up to ``sdo_timeout_s`` for its reply; None when no reply came."""

        self._send_locked(SDO_REQUEST_BASE + node, request)
        expected = _mux(index, sub)
        deadline = self._clock() + self.sdo_timeout_s
        while True:
            remaining = deadline - self._clock()
            if remaining <= 0:
                return None
            try:
                frame = self._transport.receive(timeout=remaining)
            except Exception as exc:
                self._transport_errors += 1
                raise MotorRuntimeError(f"CAN receive failed during SDO: {exc}") from exc
            if frame is None:
                continue
            self._rx_total += 1
            data = bytes(frame.data)
            if int(frame.arbitration_id) == SDO_REPLY_BASE + node and len(data) == 8 and data[1:4] == expected:
                return data

    def _sdo_upload_locked(self, node: int, index: int, sub: int, size: int, *, retries: int = 0) -> bytes:
        for _ in range(1 + retries):
            reply = self._request_locked(node, _upload(index, sub), index, sub)
            if reply is None:
                continue
            if reply[0] == 0x80:
                raise MotorRuntimeError(
                    f"node {node}: SDO abort on 0x{index:04X}:{sub:02X}: 0x{int.from_bytes(reply[4:8], 'little'):08X}")
            if reply[0] & 0xE0 != 0x40:
                raise MotorRuntimeError(f"node {node}: unexpected SDO upload reply 0x{reply[0]:02X}")
            return reply[4:4 + size]
        raise MotorRuntimeError(
            f"node {node}: no SDO reply to 0x{index:04X}:{sub:02X} within {self.sdo_timeout_s:g} s ({1 + retries} tries)")

    def _sdo_download_locked(self, node: int, index: int, sub: int, data: bytes) -> None:
        reply = self._request_locked(node, _download(index, sub, data), index, sub)
        if reply is None:
            raise MotorRuntimeError(f"node {node}: no SDO reply to write 0x{index:04X}:{sub:02X}")
        if reply[0] == 0x80:
            raise MotorRuntimeError(
                f"node {node}: SDO abort on write 0x{index:04X}:{sub:02X}: 0x{int.from_bytes(reply[4:8], 'little'):08X}")
        if reply[0] != 0x60:
            raise MotorRuntimeError(f"node {node}: unexpected SDO download reply 0x{reply[0]:02X}")

    def _send_disable_locked(self, node: int | None) -> None:
        """Controlword 0x00 without waiting for a reply. The node stays armed: _release_owed discards it only once the
        statusword confirms the drive off. Every attempt is stamped, so the next stop attempt waits STOP_RESEND_S."""

        if node is None:
            return
        self._stop_attempt_at[node] = self._clock()
        self._quick_stop_at.pop(node, None)   # 0x00 is the owed stop from now on
        try:
            self._send_locked(SDO_REQUEST_BASE + node, _download(OBJ_CONTROLWORD, 0, CW_DISABLE_VOLTAGE.to_bytes(2, "little")))
        except MotorRuntimeError:
            return

    def _send_quick_stop_locked(self, node: int) -> None:
        """Controlword 0x02 without waiting for a reply. The first 0x02 starts the grace window; re-sends do not move it."""

        now = self._clock()
        self._armed.add(node)
        self._stop_attempt_at[node] = now
        self._quick_stop_at.setdefault(node, now)
        try:
            self._send_locked(SDO_REQUEST_BASE + node, _download(OBJ_CONTROLWORD, 0, CW_QUICK_STOP.to_bytes(2, "little")))
        except MotorRuntimeError:
            return

    def _statusword_locked(self, node: int, *, retries: int = 0) -> int:
        return int.from_bytes(self._sdo_upload_locked(node, OBJ_STATUSWORD, 0, 2, retries=retries), "little")

    def _enable_sequence_locked(self, record: MotorRecord) -> None:
        node = record.config.motor_id
        statusword = self._sdo_upload_locked(node, OBJ_STATUSWORD, 0, 2, retries=UPLOAD_RETRIES)
        if int.from_bytes(statusword, "little") & SW_FAULT:
            raise MotorRuntimeError(
                f"{record.config.joint_name}: drive reports a fault (statusword bit 3); Enable refused")
        self._quick_stop_at.pop(node, None)   # an older stop is not a grace window for a later E-stop
        self._armed.add(node)   # the drive may be enabled from the first write on: a stop is owed until confirmed off
        steps = (
            (OBJ_CONTROLWORD, CW_SHUTDOWN, 2),
            (OBJ_CONTROLWORD, CW_SWITCH_ON, 2),
            (OBJ_MODE_OF_OPERATION, 1, 1),
            (OBJ_PROFILE_VELOCITY, self.profile_velocity_inc_s, 4),
            (OBJ_PROFILE_ACCELERATION, self.profile_accel_inc_s2, 4),
            (OBJ_PROFILE_DECELERATION, self.profile_accel_inc_s2, 4),
            (OBJ_CONTROLWORD, CW_ENABLE_OPERATION, 2),
        )
        step = ""
        try:
            if decode_state(int.from_bytes(statusword, "little")) in (
                    "operation_enabled", "switched_on", "quick_stop_active"):
                step = "controlword 0x00 before shutdown"
                self._send_disable_locked(node)
                for _ in range(self.ENABLE_POLLS):
                    if decode_state(self._statusword_locked(node)) == "switch_on_disabled":
                        break
                else:
                    raise MotorRuntimeError("drive did not reach switch_on_disabled; shutdown not sent")
            for index, value, size in steps:
                step = f"0x{index:04X}={value}"
                self._sdo_download_locked(node, index, 0, value.to_bytes(size, "little"))
            step = "statusword read after 0x0F"
            state = decode_state(self._statusword_locked(node, retries=UPLOAD_RETRIES))
            if state != "operation_enabled":
                raise MotorRuntimeError(f"drive is {state} after 0x0F, not operation_enabled")
        except MotorRuntimeError as exc:
            self._send_disable_locked(node)   # best effort; the node stays armed until a 0x00 is confirmed off
            raise MotorRuntimeError(f"{record.config.joint_name}: Enable failed at {step}: {exc}") from exc

    # ------------------------------------------------------------ bus thread
    def _bus_loop(self) -> None:
        while True:
            fault = False
            with self._lock:
                transport = self._transport
                if transport is None or not self._running.is_set():
                    return
                try:
                    frame = transport.receive(timeout=0.01)
                except Exception:
                    self._transport_errors += 1
                    self._bus_state = "RX ERROR"
                    self._fail_bus_locked()
                    self._running.clear()
                    fault = True
                else:
                    if frame is not None:
                        self._rx_total += 1
            if fault:
                callback = self.on_bus_fault
                if callback is not None:
                    try:
                        callback()
                    except Exception:
                        with self._lock:
                            self._transport_errors += 1
                return
            try:
                self._service_pass(self._clock())
            except Exception:   # contained: one bad pass must not end the bus thread silently
                with self._lock:
                    self._scheduler_faults += 1
            time.sleep(0.001)

    def _service_pass(self, now: float) -> None:
        """One pass over the due slots. Each slot is serviced in its own lock hold, so E-stop or Disable waits for one
        slot at most (about 0.3 s for a silent node), not for the whole pass."""

        with self._lock:
            if self._transport is None:
                return
            due = [slot for slot in sorted(self.manager.records) if self._slot_due_locked(slot, now)]
        if self.tx_policy == "MOTION":
            self._release_owed(now)   # its own lock hold per owed node, before the slots
        for slot in due:
            with self._lock:
                if self._transport is None:
                    return
                clock_now = self._clock()
                if not self._slot_due_locked(slot, clock_now):   # the state may have changed while the lock was free
                    continue
                self._last_service[slot] = clock_now
                record = self.manager.records[slot]
                try:
                    self._service_node_locked(record, clock_now)
                    self._silent_until.pop(slot, None)
                except MotorRuntimeError:
                    self._transport_errors += 1
                    busy = record.state.requested_enable or slot in self._dirty or slot in self._ack_pending
                    if record.state.requested_enable:
                        self._scheduler_faults += 1
                        self._disable_record_locked(record)
                    if not busy:   # idle and silent: not polled again until the back-off has passed
                        self._silent_until[slot] = clock_now + self.SILENT_RETRY_S
            time.sleep(0.001)   # a waiting publisher gets the lock between slots (back-to-back re-acquires starve it)
        with self._lock:
            if self._transport is not None:
                self._check_commands_locked(self._clock())

    def _slot_due_locked(self, slot: int, now: float) -> bool:
        """Enabled, staged or ack-pending slots every control period; the others only while polling is on, and not
        while their silent back-off (SILENT_RETRY_S) runs."""

        record = self.manager.records[slot]
        config, state = record.config, record.state
        if config.motor_id is None or not config.runtime_supported:
            return False
        busy = state.requested_enable or slot in self._dirty or slot in self._ack_pending
        if not busy and not self._poll_active:
            return False
        if not busy and now < self._silent_until.get(slot, -math.inf):
            return False
        interval = 1.0 / self.control_rate_hz if busy else 1.0 / self._poll_rate_hz
        return now - self._last_service.get(slot, -math.inf) >= interval

    def _service_node_locked(self, record: MotorRecord, now: float) -> None:
        config, state, node, slot = record.config, record.state, record.config.motor_id, record.config.slot_index
        statusword = self._sdo_upload_locked(node, OBJ_STATUSWORD, 0, 2, retries=UPLOAD_RETRIES)
        position = self._sdo_upload_locked(node, OBJ_POSITION_ACTUAL, 0, 4, retries=UPLOAD_RETRIES)
        self._apply_feedback_locked(record, int.from_bytes(statusword, "little"),
                                    int.from_bytes(position, "little", signed=True))
        if slot in self._ack_pending:   # the next service after 0x3F: bit 4 back to 0 before any new set-point
            self._sdo_download_locked(node, OBJ_CONTROLWORD, 0, CW_SETPOINT_CLEAR.to_bytes(2, "little"))
            self._ack_pending.discard(slot)
        elif slot in self._dirty and state.requested_enable and not self._command_stale_locked(slot, now):
            raw, inc = self._staged[slot]
            self._sdo_download_locked(node, OBJ_TARGET_POSITION, 0, inc.to_bytes(4, "little", signed=True))
            self._sdo_download_locked(node, OBJ_CONTROLWORD, 0, CW_SETPOINT_NEW.to_bytes(2, "little"))
            self._dirty.discard(slot)
            self._ack_pending.add(slot)
            self._last_sent_raw[slot] = raw

    def _command_stale_locked(self, slot: int, now: float) -> bool:
        """A staged target older than command_timeout_s is not written (the timeout action decides what follows)."""

        updated = self._command_updated.get(slot)
        return updated is None or now - updated > self.command_timeout_s

    def _apply_feedback_locked(self, record: MotorRecord, statusword: int, inc: int) -> None:
        config, state = record.config, record.state
        previous = state.position_rad
        raw = self._raw_from_inc(config, inc)
        state.fault_latched = bool(statusword & SW_FAULT)
        state.error_name = "CiA402 fault (statusword bit 3)" if state.fault_latched else "Normal"
        state.position_rad = raw   # None while the slot has no cia402 calibration: no joint value is shown
        state.position_delta_rad = None if raw is None or previous is None else raw - previous
        state.velocity_rad_s = math.nan   # not read over this SDO set: NaN, never a guess (status shows NaN)
        state.torque_nm = math.nan
        state.online = True
        state.last_feedback_time = self._clock()   # the time the position reply was read, not the pass start
        state.feedback_count += 1
        if state.fault_latched and state.requested_enable:
            self._disable_record_locked(record)

    def _check_commands_locked(self, now: float) -> None:
        for slot in sorted(self.manager.records):
            record = self.manager.records[slot]
            config, state = record.config, record.state
            if not state.requested_enable or config.motor_id is None:
                continue
            if (not state.online or state.last_feedback_time is None
                    or now - state.last_feedback_time > self.feedback_timeout_s
                    or state.fault_latched or self.manager.estop_latched):
                self._disable_record_locked(record)
                continue
            updated = self._command_updated.get(slot)
            if record.command.mode is ControlMode.POSITION and updated is not None \
                    and now - updated > self.command_timeout_s:
                if self.command_timeout_action == "release":
                    self._disable_record_locked(record)
                else:   # hold: the PP drive keeps its last set-point; nothing is sent
                    self._command_hold.setdefault(slot, updated + self.command_timeout_s)

    def _release_owed(self, now: float) -> None:
        """MOTION only. Each armed motor that is no longer enabled gets one lock hold per pass, at most every
        STOP_RESEND_S. Its statusword is read once (no retry: the next pass is the retry) and the node leaves _armed
        only when decode_state() is an OFF_STATES value. Until then: in the E-stop phase 0x02 goes out while the drive
        is operation_enabled (or unknown); once it is quick stopping or switched on, 0x00 goes out after
        QUICK_STOP_GRACE_S from the first 0x02. Otherwise 0x00 goes out again. No reply counts as unconfirmed."""

        with self._lock:
            if self._transport is None or not self._transmit_ready:
                return
            enabled = {r.config.motor_id for r in self.manager.records.values() if r.state.requested_enable}
            owed = sorted(self._armed - enabled)
        for node in owed:
            with self._lock:
                if self._transport is None or not self._transmit_ready:
                    return
                clock_now = self._clock()
                if node not in self._armed or any(
                        r.config.motor_id == node and r.state.requested_enable for r in self.manager.records.values()):
                    continue   # confirmed off, or enabled again, since the list was taken
                if clock_now - self._stop_attempt_at.get(node, -math.inf) < self.STOP_RESEND_S:
                    continue
                self._stop_attempt_at[node] = clock_now
                try:
                    state = decode_state(self._statusword_locked(node))
                except MotorRuntimeError:
                    state = "unknown"   # no reply: not confirmed, so the stop is sent again
                if state in OFF_STATES:
                    self._armed.discard(node)
                    self._quick_stop_at.pop(node, None)
                    self._stop_attempt_at.pop(node, None)
                elif node not in self._quick_stop_at:
                    self._send_disable_locked(node)
                elif state in ("quick_stop_active", "switched_on"):
                    # switched_on: 0x02 may have no effect there (UNVERIFIED, nothing in the repo settles it), so the
                    # 0x00 after the grace is the stop either way
                    if clock_now - self._quick_stop_at[node] >= self.QUICK_STOP_GRACE_S:
                        self._send_disable_locked(node)
                else:   # operation_enabled, fault_reaction_active or unknown: quick stop again
                    self._send_quick_stop_locked(node)

    def _discovery_loop(self, response_window_s: float) -> None:
        for node in range(0x01, 0x10):
            if self._discovery_stop.is_set() or not self._running.is_set():
                return
            with self._lock:
                if not self._transmit_ready or self._transport is None:
                    return
                try:
                    reply = self._request_locked(node, _upload(OBJ_DEVICE_TYPE, 0), OBJ_DEVICE_TYPE, 0)
                except MotorRuntimeError:
                    reply = None
                if reply is not None:
                    self._note_discovered_locked(node)
            self._discovery_stop.wait(response_window_s)

    def _note_discovered_locked(self, node: int) -> None:
        record = self.manager.get_motor_by_id(node)
        if record is not None:
            state = record.state
            self.manager.discovered_motors[node] = state
        else:
            state = self.manager.discovered_motors.setdefault(node, MotorState())
        state.online = True
        state.last_feedback_time = self._clock()

    def _poll_ids(self) -> tuple[int, ...]:
        return tuple(sorted(
            r.config.motor_id for r in self.manager.records.values()
            if r.config.motor_id is not None and r.config.runtime_supported
        ))

    # ------------------------------------------------------------ helpers
    def _raw_from_inc(self, config: MotorConfig, inc: int) -> float | None:
        """6064h -> MIT raw p: p = sign * (inc - inc_at_mit_zero) * 2 pi / inc_per_output_rev. None if uncalibrated."""

        if config.cia402_inc_at_mit_zero is None or config.cia402_inc_sign is None:
            return None
        return config.cia402_inc_sign * (inc - config.cia402_inc_at_mit_zero) * 2.0 * math.pi / self.inc_per_output_rev

    def _inc_from_raw(self, config: MotorConfig, raw: float) -> int:
        """Inverse of _raw_from_inc (sign is +-1). Refused when the result does not fit the int32 of 607Ah."""

        inc = round(config.cia402_inc_at_mit_zero
                    + config.cia402_inc_sign * raw * self.inc_per_output_rev / (2.0 * math.pi))
        if not INT32_MIN <= inc <= INT32_MAX:
            raise MotorRuntimeError(f"{config.joint_name}: target does not fit a 32-bit position; POSITION refused")
        return inc

    def _check_position_step_locked(self, record: MotorRecord, raw: float) -> None:
        slot = record.config.slot_index
        reference = self._last_sent_raw[slot] if slot in self._last_sent_raw else record.state.position_rad
        if reference is None or not math.isfinite(reference):
            raise MotorRuntimeError("no reference position for the step limit; fresh feedback is required")
        step = abs(raw - reference)
        if not step <= self.max_position_step_rad:
            raise MotorRuntimeError(
                f"position step {math.degrees(step):.1f} deg exceeds max_position_step_rad "
                f"({math.degrees(self.max_position_step_rad):.1f} deg); ramp the target")

    def _check_fresh_feedback(self, record: MotorRecord) -> None:
        now = self._clock()
        state = record.state
        if not state.online or state.last_feedback_time is None:
            raise MotorRuntimeError("motor is offline; fresh feedback is required")
        if now - state.last_feedback_time > self.feedback_timeout_s:
            raise MotorRuntimeError("motor feedback is stale")
        if state.error_code != 0 or state.fault_latched:
            raise MotorRuntimeError("motor fault is latched")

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

    def _drop_target_locked(self, slot: int) -> None:
        self._dirty.discard(slot)
        self._ack_pending.discard(slot)
        self._staged.pop(slot, None)
        self._command_updated.pop(slot, None)
        self._command_hold.pop(slot, None)

    def _disable_record_locked(self, record: MotorRecord) -> None:
        self._drop_target_locked(record.config.slot_index)
        self.manager.request_disable(record.config.slot_index)
        if self.backend == "socketcan" and record.config.motor_id is not None:
            self._armed.add(record.config.motor_id)
            self._send_disable_locked(record.config.motor_id)

    def _clear_active_commands_locked(self) -> None:
        for record in self.manager.records.values():
            if record.state.requested_enable or record.command.mode is not ControlMode.DISABLED:
                self.manager.request_disable(record.config.slot_index)
            self._drop_target_locked(record.config.slot_index)

    def _fail_bus_locked(self) -> None:
        """Receive is gone: no feedback, so no enabled motor is trusted. Targets are cleared; 0x00 is owed."""

        self._clear_active_commands_locked()
        self._rx_failed = True
        self._bus_healthy = False
        self._transmit_ready = False

    def _update_rates_locked(self) -> None:
        now = self._clock()
        elapsed = now - self._rate_window_time
        if elapsed < self._RATE_WINDOW_MIN_S:
            return
        self._rx_rate_hz = (self._rx_total - self._rate_window_rx) / elapsed
        self._tx_rate_hz = (self._tx_total - self._rate_window_tx) / elapsed
        self._rate_window_time = now
        self._rate_window_rx = self._rx_total
        self._rate_window_tx = self._tx_total
