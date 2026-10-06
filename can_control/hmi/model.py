"""View model of the driver state. No Qt, no ROS imports.

MotorStatus fills unknown values with 0.0 (motor_node._motor_status); everything here converts them to
None ONCE, so no widget, ramp or clamp ever sees a fabricated zero. ``status_from_msg`` duck-types the
dexmart_msgs/MotorStatusArray fields, so tests can feed a SimpleNamespace.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

DISABLED_MODE = 0  # dexmart_msgs/MotorCommand.DISABLED
MODE_NAMES = {0: "DISABLED", 1: "POSITION", 2: "VELOCITY", 3: "RAW_MIT"}
LIMIT_FIELDS = ("min_position", "max_position", "max_velocity", "max_torque", "max_kp", "max_kd")


def urdf_joint(slot_joint: str) -> str:
    return f"{slot_joint}_joint"


def slot_joint(urdf_name: str) -> str:
    return urdf_name.removesuffix("_joint")


@dataclass
class MotorView:
    slot_index: int
    joint_name: str                  # driver joint name, e.g. FR_calf ("Detected motor" for unassigned IDs)
    motor_id: int | None
    enabled_in_config: bool
    state: str                       # driver text, shown verbatim
    online: bool
    feedback_valid: bool
    feedback_stale: bool
    feedback_age: float | None
    requested_enable: bool
    fault: bool
    error_code: int | None
    error_text: str
    mode: int = DISABLED_MODE
    min_position: float | None = None
    max_position: float | None = None
    max_velocity: float | None = None
    max_torque: float | None = None
    max_kp: float | None = None
    max_kd: float | None = None
    position: float | None = None    # joint coordinates as reported (raw while direction/zero_offset are unset)
    position_delta: float | None = None
    velocity: float | None = None
    torque: float | None = None
    mos_temp_raw: int | None = None
    motor_temp_raw: int | None = None
    target_position: float | None = None   # driver's staged command (echo); None when DISABLED
    target_velocity: float | None = None
    target_kp: float | None = None
    target_kd: float | None = None
    target_torque_ff: float | None = None
    calibrated: bool = False         # ROS: MotorStatus.frame_active; MOCK: copied from motors.json
    # MOCK source: URDF q -> the p that /motor_status reports and /motor/set_command accepts: p = zero_offset + direction*q.
    # ROS: frame_active is true when the driver already applied direction/zero_offset, so position, limits and
    # targets are joint coordinates and /motor/set_command takes them too; pose.to_p/to_q are then the identity
    # and direction/zero_offset are display-only. None while the driver frame is inactive (fail closed).
    frame_active: bool = False
    direction: int | None = None
    zero_offset: float | None = None
    mapping_confirmed: bool = False  # ROS: MotorStatus.mapping_confirmed (False = fail closed); MOCK copies motors.json

    @property
    def fresh(self) -> bool:
        return self.online and self.feedback_valid and not self.feedback_stale and self.position is not None


def why_not_member(mv: MotorView | None) -> str | None:
    """Why a joint is preview only (None = it takes part), first failing check in a fixed order."""
    if mv is None:
        return "無 slot"
    if mv.motor_id is None:
        return "無馬達"
    if not mv.enabled_in_config:
        return "config 未啟用"
    if not mv.mapping_confirmed:
        return "對應未確認"
    if mv.min_position is None or mv.max_position is None or mv.max_velocity is None:
        return "無安全限位"
    if not mv.calibrated or mv.direction not in (-1, 1) or mv.zero_offset is None or not math.isfinite(mv.zero_offset):
        return "未標定"
    return None


@dataclass
class DriverStatus:
    received: float                  # GUI monotonic clock
    stamp: float                     # driver header stamp, s (other machine's clock)
    backend: str
    interface: str
    tx_policy: str                   # verbatim, never set by the GUI
    tx_authorized: bool
    operstate: str
    bus_state: str
    bitrate: int | None
    estop: bool
    scheduler: bool
    rx_rate: float
    tx_rate: float
    rx_total: int
    tx_total: int
    counters: dict[str, int] = field(default_factory=dict)
    motors: dict[str, MotorView] = field(default_factory=dict)   # URDF joint name -> slot
    detected: list[MotorView] = field(default_factory=list)      # IDs answering but not assigned

    def age(self, now: float) -> float:
        return max(0.0, now - self.received)


@dataclass
class ImuView:
    received: float
    rpy_deg: tuple[float, float, float]   # /imu/euler x, y, z; axis order PROVISIONAL (REP-103 assumed)


@dataclass
class ImuDataView:
    received: float
    gyro_dps: tuple[float, float, float]   # /imu/data angular_velocity, converted rad/s -> deg/s
    accel: tuple[float, float, float]      # /imu/data linear_acceleration, m/s^2 as published


def imu_data_from_msg(m, received: float) -> ImuDataView:
    """sensor_msgs/Imu -> view. Orientation is not used (attitude comes from /imu/euler)."""
    g, a = m.angular_velocity, m.linear_acceleration
    return ImuDataView(received, tuple(math.degrees(float(v)) for v in (g.x, g.y, g.z)),
                       (float(a.x), float(a.y), float(a.z)))


def motor_from_msg(m) -> MotorView:
    fb = bool(m.feedback_valid)
    limits = bool(m.safety_limits_configured)
    staged = int(m.mode) != DISABLED_MODE
    view = MotorView(
        slot_index=int(m.slot_index), joint_name=str(m.joint_name),
        motor_id=int(m.motor_id) if m.assigned or m.slot_index == 0 else None,
        enabled_in_config=bool(m.enabled_in_config), state=str(m.state), online=bool(m.online),
        feedback_valid=fb, feedback_stale=bool(m.feedback_stale),
        feedback_age=float(m.feedback_age_sec) if fb else None,
        requested_enable=bool(m.requested_enable), fault=bool(m.fault_latched),
        error_code=int(m.error_code) if fb else None, error_text=str(m.error_text) if fb else "",
        mode=int(m.mode),
        position=float(m.position_rad) if fb else None,
        position_delta=float(m.position_delta_rad) if fb else None,
        velocity=float(m.velocity_rad_s) if fb else None,
        torque=float(m.torque_nm) if fb else None,
        mos_temp_raw=int(m.mos_temp_raw) if fb else None,
        motor_temp_raw=int(m.motor_temp_raw) if fb else None,
        mapping_confirmed=bool(m.mapping_confirmed),
    )
    if m.frame_active:
        view.calibrated = view.frame_active = True
        view.direction, view.zero_offset = int(m.direction), float(m.zero_offset)
    if limits:
        for name in LIMIT_FIELDS:
            setattr(view, name, float(getattr(m, name)))
    if staged:
        view.target_position, view.target_velocity = float(m.target_position), float(m.target_velocity)
        if int(m.mode) == 2:          # VELOCITY: the driver fills 0.0 for "no position"
            view.target_position = None
        view.target_kp, view.target_kd = float(m.target_kp), float(m.target_kd)
        view.target_torque_ff = float(m.target_torque_ff)
    return view


def status_from_msg(msg, received: float) -> DriverStatus:
    stamp = msg.header.stamp
    status = DriverStatus(
        received=received, stamp=stamp.sec + stamp.nanosec * 1e-9, backend=str(msg.backend),
        interface=str(msg.bus_interface), tx_policy=str(msg.tx_policy), tx_authorized=bool(msg.tx_authorized),
        operstate=str(msg.interface_operstate), bus_state=str(msg.bus_state),
        bitrate=int(msg.bitrate) or None, estop=bool(msg.estop_latched), scheduler=bool(msg.scheduler_running),
        rx_rate=float(msg.rx_rate_hz), tx_rate=float(msg.tx_rate_hz), rx_total=int(msg.rx_total),
        tx_total=int(msg.tx_total),
        counters={k: int(getattr(msg, k)) for k in (
            "interface_rx_packets", "interface_tx_packets", "bus_error_count", "rx_errors", "tx_errors",
            "rx_dropped", "tx_dropped")},
    )
    for m in msg.motors:
        view = motor_from_msg(m)
        if view.slot_index == 0:
            status.detected.append(view)
        else:
            status.motors[urdf_joint(view.joint_name)] = view
    return status
