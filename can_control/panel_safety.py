"""Fail-closed operator interlocks for the raw OMX MIT control panel."""

from __future__ import annotations

from dataclasses import dataclass
import math
from numbers import Real
import time

from .mit_codec import DEFAULT_LIMITS, MITCommand, MITLimits
from .motor_model import ControlMode, MotorCommand, MotorConfig, MotorState


class PanelSafetyError(RuntimeError):
    """Raised when an operator action lacks a required confirmation."""


@dataclass(frozen=True)
class OperatorConfirmations:
    raw_mit_mode_verified: bool = False
    fixture_secured: bool = False
    other_can_senders_stopped: bool = False
    motor_limits_verified: bool = False
    enable_target_behavior_verified: bool = False


@dataclass(frozen=True)
class MotionSafetyLimits:
    """Per-session software envelope, separate from MIT wire quantization limits."""

    p_min: float
    p_max: float
    max_abs_v: float
    max_kp: float
    max_kd: float
    max_abs_tff: float
    protocol_limits: MITLimits = DEFAULT_LIMITS

    def __post_init__(self) -> None:
        values = {
            "p_min": self.p_min,
            "p_max": self.p_max,
            "max_abs_v": self.max_abs_v,
            "max_kp": self.max_kp,
            "max_kd": self.max_kd,
            "max_abs_tff": self.max_abs_tff,
        }
        for name, value in values.items():
            if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(float(value)):
                raise PanelSafetyError(f"{name} must be a finite number")
            object.__setattr__(self, name, float(value))

        if not isinstance(self.protocol_limits, MITLimits):
            raise PanelSafetyError("verified drive quantization ranges are required")
        protocol = self.protocol_limits
        if not protocol.p[0] <= self.p_min < self.p_max <= protocol.p[1]:
            raise PanelSafetyError("position safety range is outside the protocol range")
        if not 0 <= self.max_abs_v <= max(abs(v) for v in protocol.v):
            raise PanelSafetyError("velocity safety limit is outside the protocol range")
        if not 0 <= self.max_kp <= protocol.kp[1]:
            raise PanelSafetyError("Kp safety limit is outside the protocol range")
        if not 0 <= self.max_kd <= protocol.kd[1]:
            raise PanelSafetyError("Kd safety limit is outside the protocol range")
        if not 0 <= self.max_abs_tff <= max(abs(v) for v in protocol.tff):
            raise PanelSafetyError("torque safety limit is outside the protocol range")


def validate_motion_command(command: MITCommand, limits: MotionSafetyLimits) -> None:
    """Reject commands outside the explicitly configured session envelope."""

    if not isinstance(command, MITCommand):
        raise PanelSafetyError("an MIT command is required")
    if not isinstance(limits, MotionSafetyLimits):
        raise PanelSafetyError("configure software motion limits before sending a motion command")
    if any(not getattr(limits.protocol_limits, name)[0] <= getattr(command, name) <= getattr(limits.protocol_limits, name)[1]
           for name in ("p", "v", "kp", "kd", "tff")):
        raise PanelSafetyError("command is outside verified drive quantization ranges")
    checks = (
        (limits.p_min <= command.p <= limits.p_max, "position is outside the configured software limits"),
        (abs(command.v) <= limits.max_abs_v, "velocity exceeds the configured software limit"),
        (0 <= command.kp <= limits.max_kp, "Kp exceeds the configured software limit"),
        (0 <= command.kd <= limits.max_kd, "Kd exceeds the configured software limit"),
        (abs(command.tff) <= limits.max_abs_tff, "torque feed-forward exceeds the configured software limit"),
    )
    for accepted, message in checks:
        if not accepted:
            raise PanelSafetyError(message)


def validate_motor_command(
    config: MotorConfig,
    command: MotorCommand,
    state: MotorState,
    *,
    estop_latched: bool = False,
    feedback_timeout_s: float = 1.0,
    now: float | None = None,
) -> None:
    """Validate an offline MotorCommand against one slot's configured limits.

    This check is deliberately fail-closed when a required joint limit is
    unknown.  It performs no I/O and is suitable for the mock GUI and tests.
    """

    if not isinstance(config, MotorConfig):
        raise PanelSafetyError("a MotorConfig is required")
    if not isinstance(command, MotorCommand):
        raise PanelSafetyError("a MotorCommand is required")
    if not isinstance(state, MotorState):
        raise PanelSafetyError("a MotorState is required")
    if not isinstance(estop_latched, bool):
        raise PanelSafetyError("estop_latched must be a boolean")
    if isinstance(feedback_timeout_s, bool) or not isinstance(feedback_timeout_s, Real):
        raise PanelSafetyError("feedback_timeout_s must be a finite positive number")
    timeout = float(feedback_timeout_s)
    if not math.isfinite(timeout) or timeout <= 0:
        raise PanelSafetyError("feedback_timeout_s must be a finite positive number")
    if command.mode is ControlMode.DISABLED:
        return
    if estop_latched:
        raise PanelSafetyError("software E-stop is latched")
    if not config.enabled_in_config:
        raise PanelSafetyError("motor slot is disabled in config")
    if config.motor_id is None:
        raise PanelSafetyError("motor_id is not configured")
    if not config.runtime_supported:
        raise PanelSafetyError("SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK")
    if not state.online or state.last_feedback_time is None:
        raise PanelSafetyError("motor is offline")
    timestamp = time.monotonic() if now is None else float(now)
    if not math.isfinite(timestamp) or timestamp - state.last_feedback_time > timeout:
        raise PanelSafetyError("motor feedback is stale")
    if state.fault_latched or state.error_code != 0:
        raise PanelSafetyError("motor fault is latched")
    if not state.requested_enable:
        raise PanelSafetyError("Enable is not requested")

    values = {
        "position": command.position,
        "velocity": command.velocity,
        "Kp": command.kp,
        "Kd": command.kd,
        "torque_ff": command.torque_ff,
    }
    for label, value in values.items():
        if value is None or isinstance(value, bool) or not isinstance(value, Real):
            raise PanelSafetyError(f"{label} must be a finite number")
        if not math.isfinite(float(value)):
            raise PanelSafetyError(f"{label} must be finite")

    # Commands are quantized with this drive's own 07-23/24/25 ranges; unknown ranges fail closed.
    limits = config.mit_limits
    if limits is None:
        raise PanelSafetyError("MIT ranges (07-23/24/25) have not been configured")
    protocol_checks = (
        (limits.p[0] <= command.position <= limits.p[1], "position exceeds this drive's MIT range"),
        (limits.v[0] <= command.velocity <= limits.v[1], "velocity exceeds this drive's MIT range"),
        (limits.kp[0] <= command.kp <= limits.kp[1], "Kp exceeds MIT protocol range"),
        (limits.kd[0] <= command.kd <= limits.kd[1], "Kd exceeds MIT protocol range"),
        (limits.tff[0] <= command.torque_ff <= limits.tff[1], "torque exceeds this drive's MIT range"),
    )
    for accepted, message in protocol_checks:
        if not accepted:
            raise PanelSafetyError(message)

    for field_name, command_value in (
        ("max_velocity", abs(command.velocity)),
        ("max_torque", abs(command.torque_ff)),
        ("max_kp", command.kp),
        ("max_kd", command.kd),
    ):
        safety_limit = getattr(config, field_name)
        if safety_limit is None:
            raise PanelSafetyError(f"{field_name} has not been configured")
        if command_value > safety_limit:
            raise PanelSafetyError(f"{field_name} safety limit exceeded")

    if command.mode in {ControlMode.POSITION, ControlMode.RAW_MIT}:
        if config.min_position is None or config.max_position is None:
            raise PanelSafetyError("position safety range has not been configured")
        if not config.min_position <= command.position <= config.max_position:
            raise PanelSafetyError("position safety limit exceeded")
        # kp is quantized to 12 bits with truncation: below one LSB (0.12 for 0..500) it reaches the drive as 0.
        if command.kp < limits.kp[0] + (limits.kp[1] - limits.kp[0]) / 4095:
            # With no position term, v and torque_ff drive the joint like a velocity/torque command: the target
            # alone does not bound the travel, so the VELOCITY boundary rule applies (audit 2026-10-07 #2).
            _check_boundary(config, state, push=(command.velocity, command.torque_ff),
                            mode_text="POSITION/RAW_MIT with kp == 0")

    if command.mode is ControlMode.VELOCITY:
        if command.kp != 0.0:
            raise PanelSafetyError("kp must be 0 in VELOCITY mode (a position term would bypass the range check)")
        # A velocity target has no position bound of its own (Kp is typically 0), so the raw
        # safety range is enforced against the latest feedback instead. The runtime scheduler
        # re-validates every cycle, so a held velocity command stops at the boundary.
        if config.min_position is None or config.max_position is None:
            raise PanelSafetyError("position safety range has not been configured")
        _check_boundary(config, state, push=(command.velocity,), mode_text="velocity mode")


def _check_boundary(config: MotorConfig, state: MotorState, *, push: tuple[float, ...], mode_text: str) -> None:
    """The latest feedback must be inside the raw range, and no term may push outward at an edge."""

    current = state.position_rad
    if current is None or not math.isfinite(current):
        raise PanelSafetyError(f"current position feedback is required for {mode_text}")
    if not config.min_position <= current <= config.max_position:
        raise PanelSafetyError("position safety limit exceeded: current position is outside the range")
    if (current <= config.min_position and any(value < 0 for value in push)) or (
        current >= config.max_position and any(value > 0 for value in push)
    ):
        raise PanelSafetyError("position safety limit reached: velocity or torque would push outward")


def validate_panel_action(
    action: str,
    confirmations: OperatorConfirmations,
    *,
    fresh_feedback: bool,
    fault_latched: bool = False,
) -> None:
    """Require explicit operator checks before one raw MIT frame is queued.

    ``disable`` is intentionally independent of feedback freshness and motion
    limits, but still requires a fixture capable of supporting the motor.
    ``enable`` may be the action that starts MIT feedback, so it does not
    require an already-fresh MIT feedback frame; it instead requires the
    separate target-retention confirmation. The checks are operator
    declarations; they do not read drive parameters.
    """

    if action not in {"enable", "disable", "control"}:
        raise PanelSafetyError(f"unsupported panel action: {action}")
    if not isinstance(confirmations, OperatorConfirmations):
        raise PanelSafetyError("operator confirmations are required")
    if not isinstance(fault_latched, bool):
        raise PanelSafetyError("fault_latched must be a boolean")
    if action in {"enable", "control"} and fault_latched:
        raise PanelSafetyError("an MIT feedback fault is latched; normal control is locked")

    required = [
        (
            confirmations.raw_mit_mode_verified,
            "verify this firmware supports raw MIT and drive parameter 01-11=6",
        ),
        (confirmations.fixture_secured, "secure the motor in a suitable fixture"),
        (confirmations.other_can_senders_stopped, "stop every other CAN sender"),
    ]
    if action in {"enable", "control"}:
        required.append(
            (confirmations.motor_limits_verified, "verify this motor's limits, units, and direction")
        )
    if action == "enable":
        required.append(
            (
                confirmations.enable_target_behavior_verified,
                "verify what target the drive retains when enabled",
            )
        )
    if action == "control" and not fresh_feedback:
        raise PanelSafetyError("a fresh, valid Node 6 MIT feedback frame is required")

    for satisfied, message in required:
        if not satisfied:
            raise PanelSafetyError(message)
