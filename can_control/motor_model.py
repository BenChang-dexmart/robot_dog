"""Motor configuration, command and feedback state models for Direct Debug.

This module contains no CAN transport code. The same records hold mock state
and decoded live feedback; only the backend worker owns SocketCAN.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from enum import Enum
import json
import math
from pathlib import Path
from typing import Any, Iterable

from .mit_codec import DEFAULT_LIMITS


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

    def __post_init__(self) -> None:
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
            "max_torque", "max_kp", "max_kd",
        ):
            object.__setattr__(self, field_name, _finite_optional(getattr(self, field_name), field_name))

        if (self.min_position is None) != (self.max_position is None):
            raise MotorModelError("min_position and max_position must both be set or both be null")
        if self.min_position is not None:
            if self.min_position >= self.max_position:
                raise MotorModelError("min_position must be less than max_position")
            if self.min_position < DEFAULT_LIMITS.p[0] or self.max_position > DEFAULT_LIMITS.p[1]:
                raise MotorModelError("position limits must fit the MIT protocol range")

        for field_name, protocol_max in (
            ("max_velocity", max(abs(value) for value in DEFAULT_LIMITS.v)),
            ("max_torque", max(abs(value) for value in DEFAULT_LIMITS.tff)),
            ("max_kp", DEFAULT_LIMITS.kp[1]),
            ("max_kd", DEFAULT_LIMITS.kd[1]),
        ):
            value = getattr(self, field_name)
            if value is not None and not 0 <= value <= protocol_max:
                raise MotorModelError(f"{field_name} must be within [0, {protocol_max:g}]")

        if not isinstance(self.enabled_in_config, bool):
            raise MotorModelError("enabled_in_config must be a boolean")
        if not isinstance(self.mapping_confirmed, bool):
            raise MotorModelError("mapping_confirmed must be a boolean")

    @property
    def runtime_id_policy(self) -> str:
        return motor_id_policy(self.motor_id)

    @property
    def runtime_supported(self) -> bool:
        return self.runtime_id_policy == "SUPPORTED"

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
    Path(path).write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
