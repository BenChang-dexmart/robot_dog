"""Motor configuration, command and feedback state models for Direct Debug.

This module contains no CAN transport code. The same records hold mock state
and decoded live feedback; only the backend worker owns SocketCAN.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from enum import Enum
import json
import math
import os
from pathlib import Path
from typing import Any, Iterable

from .mit_codec import DEFAULT_LIMITS, MITLimits


# Drive-parameter defaults when 07-23/07-24/07-25 read 0 (MIT v7 p.11).
MIT_PARAM_DEFAULTS = (12.5, 65.0, 18.0)
MIT_RANGE_FIELDS = ("mit_p_max", "mit_v_max", "mit_t_max")

SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK = (
    "SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK"
)

LEGAL_MOTOR_ID_RANGES = (
    (0x01, 0x0F),
    (0x21, 0x2F),
    (0x41, 0x4F),
    (0x61, 0x6F),
)
SUPPORTED_RUNTIME_MOTOR_ID_RANGE = (0x01, 0x0F)
MOTOR_SLOT_COUNT = 12

ERROR_DISPLAY_NAMES = {
    0x0: "Normal",
    0x1: "Startup failure / UVW open",
    0x2: "EEP abnormal",
    0x3: "Overspeed",
    0x4: "Encoder abnormal",
    0x5: "Parameter error",
    0x6: "Position beyond PMax",
    0x7: "Other protection",
    0x8: "Overvoltage",
    0x9: "Undervoltage",
    0xA: "Over Current",
    0xB: "MOS over-temperature",
    0xC: "Motor over-temperature",
    0xD: "Communication timeout",
    0xE: "Overload",
    0xF: "Reserved",
}


class MotorModelError(ValueError):
    """Invalid motor configuration or state input."""


class ControlMode(str, Enum):
    DISABLED = "DISABLED"
    POSITION = "POSITION"
    VELOCITY = "VELOCITY"
    RAW_MIT = "RAW_MIT"


def motor_id_is_legal(motor_id: int) -> bool:
    return any(low <= motor_id <= high for low, high in LEGAL_MOTOR_ID_RANGES)


def motor_id_policy(motor_id: int | None) -> str:
    if motor_id is None:
        return "UNASSIGNED"
    if SUPPORTED_RUNTIME_MOTOR_ID_RANGE[0] <= motor_id <= SUPPORTED_RUNTIME_MOTOR_ID_RANGE[1]:
        return "SUPPORTED"
    return SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK


def _finite_optional(value: object, label: str) -> float | None:
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise MotorModelError(f"{label} must be a finite number or null")
    result = float(value)
    if not math.isfinite(result):
        raise MotorModelError(f"{label} must be finite")
    return result


def ranges_from_params(p_07_23: int, p_07_24: int, p_07_25: int) -> tuple[float, float, float]:
    """Convert raw drive parameters 07-23/07-24/07-25 (0.1 units, 0 = default) to MIT spans."""

    result = []
    for label, raw, default in zip(("07-23", "07-24", "07-25"), (p_07_23, p_07_24, p_07_25), MIT_PARAM_DEFAULTS):
        if isinstance(raw, bool) or not isinstance(raw, int) or not 0 <= raw <= 65535:
            raise MotorModelError(f"{label} must be an integer in [0, 65535]")
        result.append(default if raw == 0 else raw * 0.1)
    return tuple(result)  # type: ignore[return-value]


@dataclass(frozen=True)
class MotorConfig:
    slot_index: int
    joint_name: str
    motor_id: int | None = None
    direction: int | None = None
    zero_offset: float | None = None
    min_position: float | None = None
    max_position: float | None = None
    max_velocity: float | None = None
    max_torque: float | None = None
    max_kp: float | None = None
    max_kd: float | None = None
    enabled_in_config: bool = False
    mapping_confirmed: bool = False
    # Per-drive MIT quantization spans (+-value) from 07-23/07-24/07-25; null = not read yet.
    mit_p_max: float | None = None
    mit_v_max: float | None = None
    mit_t_max: float | None = None
    # Logical CAN bus name (for example "front"/"rear"); null = single-bus config.
    bus: str | None = None
    # CiA402 (motor_protocol=cia402) only: 6064h reading at MIT raw p = 0, and the sign of 6064h against MIT raw p.
    # Both null = not calibrated for CiA402 (Enable and POSITION refused). The rest of the calibration is the MIT one.
    cia402_inc_at_mit_zero: int | None = None
    cia402_inc_sign: int | None = None

    def __post_init__(self) -> None:
        if self.bus is not None and (not isinstance(self.bus, str) or not self.bus.strip()):
            raise MotorModelError("bus must be a non-empty string or null")
        if isinstance(self.slot_index, bool) or not isinstance(self.slot_index, int):
            raise MotorModelError("slot_index must be an integer")
        if not 1 <= self.slot_index <= MOTOR_SLOT_COUNT:
            raise MotorModelError(f"slot_index must be in [1, {MOTOR_SLOT_COUNT}]")
        if not isinstance(self.joint_name, str) or not self.joint_name.strip():
            raise MotorModelError("joint_name must be a non-empty string")
        if self.motor_id is not None:
            if isinstance(self.motor_id, bool) or not isinstance(self.motor_id, int):
                raise MotorModelError("motor_id must be an integer or null")
            if not motor_id_is_legal(self.motor_id):
                raise MotorModelError(f"illegal MIT motor_id 0x{self.motor_id:X}")
        if self.direction is not None:
            if (
                isinstance(self.direction, bool)
                or not isinstance(self.direction, int)
                or self.direction not in (-1, 1)
            ):
                raise MotorModelError("direction must be -1, 1, or null")

        for field_name in (
            "zero_offset", "min_position", "max_position", "max_velocity",
            "max_torque", "max_kp", "max_kd", *MIT_RANGE_FIELDS,
        ):
            object.__setattr__(self, field_name, _finite_optional(getattr(self, field_name), field_name))
        if (self.direction is None) != (self.zero_offset is None):
            # A half-defined joint frame would silently drive the wrong way; refuse it.
            raise MotorModelError("direction and zero_offset must both be set or both be null")

        spans = [getattr(self, name) for name in MIT_RANGE_FIELDS]
        if any(value is None for value in spans) and any(value is not None for value in spans):
            raise MotorModelError("mit_p_max, mit_v_max and mit_t_max must all be set or all be null")
        if any(value is not None and value <= 0 for value in spans):
            raise MotorModelError("MIT ranges must be positive")
        limits = self.mit_limits or DEFAULT_LIMITS

        if (self.min_position is None) != (self.max_position is None):
            raise MotorModelError("min_position and max_position must both be set or both be null")
        if self.min_position is not None:
            if self.min_position >= self.max_position:
                raise MotorModelError("min_position must be less than max_position")
            if self.min_position < limits.p[0] or self.max_position > limits.p[1]:
                raise MotorModelError("position limits must fit this drive's MIT position range")

        for field_name, protocol_max in (
            ("max_velocity", max(abs(value) for value in limits.v)),
            ("max_torque", max(abs(value) for value in limits.tff)),
            ("max_kp", DEFAULT_LIMITS.kp[1]),
            ("max_kd", DEFAULT_LIMITS.kd[1]),
        ):
            value = getattr(self, field_name)
            if value is not None and not 0 <= value <= protocol_max:
                raise MotorModelError(f"{field_name} must be within [0, {protocol_max:g}]")

        if self.cia402_inc_at_mit_zero is not None and (
                isinstance(self.cia402_inc_at_mit_zero, bool) or not isinstance(self.cia402_inc_at_mit_zero, int)):
            raise MotorModelError("cia402_inc_at_mit_zero must be an integer or null")
        if self.cia402_inc_sign is not None and (
                isinstance(self.cia402_inc_sign, bool) or self.cia402_inc_sign not in (-1, 1)):
            raise MotorModelError("cia402_inc_sign must be -1, 1, or null")
        if not isinstance(self.enabled_in_config, bool):
            raise MotorModelError("enabled_in_config must be a boolean")
        if not isinstance(self.mapping_confirmed, bool):
            raise MotorModelError("mapping_confirmed must be a boolean")

    # Joint frame: q = direction * (p - zero_offset), so p = zero_offset + direction * q.
    # p is the raw MIT position in rad (decoded with this drive's own range); q is the joint
    # angle the operator sees and commands. Limits (min/max_position) stay in raw p. With
    # direction and zero_offset both null the frame is inactive and q == p (identity).
    @property
    def frame_active(self) -> bool:
        return self.direction is not None and self.zero_offset is not None

    def raw_position(self, q: float) -> float:
        return q if not self.frame_active else self.zero_offset + self.direction * q  # type: ignore[operator]

    def joint_position(self, p: float) -> float:
        return p if not self.frame_active else self.direction * (p - self.zero_offset)  # type: ignore[operator]

    def signed(self, value: float) -> float:
        """Velocity and torque flip with direction; the same call maps either way (direction is +-1)."""

        return value if not self.frame_active else self.direction * value  # type: ignore[operator]

    def joint_position_limits(self) -> tuple[float, float] | None:
        """The raw position limits expressed in joint coordinates (ordered low, high)."""

        if self.min_position is None or self.max_position is None:
            return None
        a, b = self.joint_position(self.min_position), self.joint_position(self.max_position)
        return (min(a, b), max(a, b))

    @property
    def runtime_id_policy(self) -> str:
        return motor_id_policy(self.motor_id)

    @property
    def runtime_supported(self) -> bool:
        return self.runtime_id_policy == "SUPPORTED"

    @property
    def mit_limits(self) -> MITLimits | None:
        """This drive's MIT quantization ranges, or None until 07-23/24/25 are configured."""
        if self.mit_p_max is None or self.mit_v_max is None or self.mit_t_max is None:
            return None
        return MITLimits(
            p=(-self.mit_p_max, self.mit_p_max),
            v=(-self.mit_v_max, self.mit_v_max),
            kp=DEFAULT_LIMITS.kp,
            kd=DEFAULT_LIMITS.kd,
            tff=(-self.mit_t_max, self.mit_t_max),
        )

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "MotorConfig":
        if not isinstance(data, dict):
            raise MotorModelError("each motor config entry must be an object")
        required = {
            "slot_index", "joint_name", "motor_id", "direction", "zero_offset",
            "min_position", "max_position", "max_velocity", "max_torque", "max_kp",
            "max_kd", "enabled_in_config",
        }
        missing = required - data.keys()
        if missing:
            raise MotorModelError(f"missing config fields: {', '.join(sorted(missing))}")
        return cls(
            slot_index=data["slot_index"],
            joint_name=data["joint_name"],
            motor_id=data["motor_id"],
            direction=data["direction"],
            zero_offset=data["zero_offset"],
            min_position=data["min_position"],
            max_position=data["max_position"],
            max_velocity=data["max_velocity"],
            max_torque=data["max_torque"],
            max_kp=data["max_kp"],
            max_kd=data["max_kd"],
            enabled_in_config=data["enabled_in_config"],
            mapping_confirmed=data.get("mapping_confirmed", False),
            mit_p_max=data.get("mit_p_max"),
            mit_v_max=data.get("mit_v_max"),
            mit_t_max=data.get("mit_t_max"),
            bus=data.get("bus"),
            cia402_inc_at_mit_zero=data.get("cia402_inc_at_mit_zero"),
            cia402_inc_sign=data.get("cia402_inc_sign"),
        )


@dataclass
class MotorState:
    online: bool = False
    last_feedback_time: float | None = None
    position_rad: float | None = None
    position_delta_rad: float | None = None
    velocity_rad_s: float | None = None
    torque_nm: float | None = None
    mos_temp_raw: int | None = None
    motor_temp_raw: int | None = None
    error_code: int = 0
    error_name: str = "Normal"
    feedback_count: int = 0
    requested_enable: bool = False
    fault_latched: bool = False


@dataclass(frozen=True)
class MotorCommand:
    mode: ControlMode = ControlMode.DISABLED
    position: float | None = None
    velocity: float = 0.0
    kp: float = 0.0
    kd: float = 0.0
    torque_ff: float = 0.0

    def __post_init__(self) -> None:
        if not isinstance(self.mode, ControlMode):
            raise MotorModelError("mode must be a ControlMode")
        for field_name in ("position", "velocity", "kp", "kd", "torque_ff"):
            _finite_optional(getattr(self, field_name), field_name)


def default_motor_configs() -> list[MotorConfig]:
    """Return 12 generic, unassigned slots with no assumed joint mapping."""

    return [
        MotorConfig(slot_index=index, joint_name=f"Joint {index:02d}")
        for index in range(1, MOTOR_SLOT_COUNT + 1)
    ]


def validate_motor_configs(configs: Iterable[MotorConfig]) -> list[MotorConfig]:
    items = list(configs)
    if len(items) != MOTOR_SLOT_COUNT:
        raise MotorModelError(f"exactly {MOTOR_SLOT_COUNT} motor slots are required")
    if any(not isinstance(config, MotorConfig) for config in items):
        raise MotorModelError("all entries must be MotorConfig instances")
    slots = [config.slot_index for config in items]
    if sorted(slots) != list(range(1, MOTOR_SLOT_COUNT + 1)):
        raise MotorModelError("slot_index values must be unique and cover 1 through 12")
    ids = [config.motor_id for config in items if config.motor_id is not None]
    if len(ids) != len(set(ids)):
        raise MotorModelError("a motor_id cannot be assigned to more than one slot")
    names = [config.joint_name for config in items]
    if len(names) != len(set(names)):
        # A repeated name makes Disable by joint_name ambiguous: the driver could not release that joint.
        raise MotorModelError("a joint_name cannot be used by more than one slot")
    return sorted(items, key=lambda config: config.slot_index)


def load_motor_configs(path: str | Path) -> list[MotorConfig]:
    try:
        parsed = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise MotorModelError(f"cannot load motor config {path}: {exc}") from exc
    if not isinstance(parsed, list):
        raise MotorModelError("motor config root must be a JSON array")
    return validate_motor_configs(MotorConfig.from_dict(item) for item in parsed)


def save_motor_configs(path: str | Path, configs: Iterable[MotorConfig]) -> None:
    normalized = validate_motor_configs(configs)
    payload = [asdict(config) for config in normalized]
    target = Path(os.path.realpath(path))   # the driver's config is a symlink (colcon --symlink-install): replace the real file, keep the link
    tmp = target.with_name(target.name + ".tmp")   # same directory: os.replace stays atomic (fence_stamp.write_stamp)
    tmp.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    os.replace(tmp, target)
