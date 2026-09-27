"""Pure offline codec for the OMX MIT mode CAN payloads.

This module has no CAN transport and never sends frames.  The default limits
are the protocol document's nominal ranges, not verified settings for a motor.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from numbers import Real
from typing import Final


class MITCodecError(ValueError):
    """Raised when a value or CAN frame does not match the MIT codec contract."""


def _finite_real(value: object, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise MITCodecError(f"{label} must be a real number")
    result = float(value)
    if not math.isfinite(result):
        raise MITCodecError(f"{label} must be finite")
    return result


@dataclass(frozen=True)
class MITLimits:
    """Quantization ranges for p, v, kp, kd, and feed-forward torque."""

    p: tuple[float, float] = (-12.5, 12.5)
    v: tuple[float, float] = (-65.0, 65.0)
    kp: tuple[float, float] = (0.0, 500.0)
    kd: tuple[float, float] = (0.0, 5.0)
    tff: tuple[float, float] = (-18.0, 18.0)

    def __post_init__(self) -> None:
        for name in ("p", "v", "kp", "kd", "tff"):
            bounds = getattr(self, name)
            if not isinstance(bounds, (tuple, list)) or len(bounds) != 2:
                raise MITCodecError(f"{name} range must contain exactly two bounds")
            low = _finite_real(bounds[0], f"{name} minimum")
            high = _finite_real(bounds[1], f"{name} maximum")
            if low >= high:
                raise MITCodecError(f"{name} range minimum must be less than maximum")
            object.__setattr__(self, name, (low, high))


# These are nominal ranges from the protocol document, not hardware limits.
DEFAULT_LIMITS: Final = MITLimits()


@dataclass(frozen=True)
class MITCommand:
    """One MIT command snapshot; ``tff`` is feed-forward torque in Nm."""

    p: float
    v: float
    kp: float
    kd: float
    tff: float


@dataclass(frozen=True)
class MITFeedback:
    """Decoded feedback while preserving raw fields whose scaling is unknown."""

    motor_id: int
    error_code: int
    p: float
    v: float
    t: float
    mos_temperature_raw: int
    motor_temperature_raw: int
    p_raw: int
    v_raw: int
    t_raw: int

    @property
    def has_error(self) -> bool:
        return self.error_code != 0

    @property
    def position(self) -> float:
        return self.p

    @property
    def velocity(self) -> float:
        return self.v

    @property
    def torque(self) -> float:
        return self.t

    @property
    def mos_temperature(self) -> int:
        """Raw MOS NTC byte; the PDF does not specify physical scaling."""

        return self.mos_temperature_raw

    @property
    def motor_temperature(self) -> int:
        """Raw motor NTC byte; the PDF does not specify physical scaling."""

        return self.motor_temperature_raw


class SpecialCommand(Enum):
    ENTER_MOTOR_MODE = "enter_motor_mode"
    EXIT_MOTOR_MODE = "exit_motor_mode"
    SET_ZERO = "set_zero"


_SPECIAL_PAYLOADS: Final = {
    SpecialCommand.ENTER_MOTOR_MODE: bytes.fromhex("FF FF FF FF FF FF FF FC"),
    SpecialCommand.EXIT_MOTOR_MODE: bytes.fromhex("FF FF FF FF FF FF FF FD"),
    SpecialCommand.SET_ZERO: bytes.fromhex("FF FF FF FF FF FF FF FE"),
}

_RESERVED_CONTROL_PAYLOADS: Final = frozenset(_SPECIAL_PAYLOADS.values())
_FIELD_WIDTHS: Final = {"p": 16, "v": 12, "kp": 12, "kd": 12, "tff": 12}

ERROR_NAMES: Final = {
    0x0: "normal",
    0x1: "startup failure / UVW open circuit",
    0x2: "EEP error",
    0x3: "overspeed",
    0x4: "encoder error",
    0x5: "parameter configuration error",
    0x6: "position exceeds PMax",
    0x7: "other protection",
    0x8: "overvoltage",
    0x9: "undervoltage",
    0xA: "overcurrent",
    0xB: "MOS overtemperature",
    0xC: "motor overtemperature",
    0xD: "communication timeout",
    0xE: "overload",
    0xF: "reserved",
}


def pack_control(
    command: MITCommand,
    motor_id: int | None = None,
    limits: MITLimits = DEFAULT_LIMITS,
) -> bytes:
    """Pack a command to its 8-byte payload without sending it.

    Values outside the supplied ranges, non-finite values, and ordinary
    commands that collide with a reserved special-command payload are rejected.
    """

    if motor_id is not None:
        _validate_motor_id(motor_id)
    if not isinstance(command, MITCommand):
        raise MITCodecError("command must be an MITCommand")
    if not isinstance(limits, MITLimits):
        raise MITCodecError("limits must be an MITLimits instance")

    packed = {
        field: _quantize(getattr(command, field), getattr(limits, field), _FIELD_WIDTHS[field], field)
        for field in _FIELD_WIDTHS
    }

    p = packed["p"]
    v = packed["v"]
    kp = packed["kp"]
    kd = packed["kd"]
    tff = packed["tff"]
    payload = bytes(
        (
            p >> 8,
            p & 0xFF,
            v >> 4,
            ((v & 0x0F) << 4) | (kp >> 8),
            kp & 0xFF,
            kd >> 4,
            ((kd & 0x0F) << 4) | (tff >> 8),
            tff & 0xFF,
        )
    )
    if payload in _RESERVED_CONTROL_PAYLOADS:
        raise MITCodecError("control payload collides with a reserved special command")
    return payload


def encode_mit_command(
    position: float,
    velocity: float,
    kp: float,
    kd: float,
    torque: float,
    limits: MITLimits = DEFAULT_LIMITS,
) -> bytes:
    """Encode one raw MIT command payload; CAN ID selection stays separate."""

    return pack_control(
        MITCommand(p=position, v=velocity, kp=kp, kd=kd, tff=torque),
        limits=limits,
    )


def float_to_uint(x: float, x_min: float, x_max: float, bits: int) -> int:
    """Quantize a finite in-range value using the OMX MIT v7 formula.

    Out-of-range values are rejected; this function never silently clamps.
    The integer conversion truncates the non-negative scaled result, matching
    the cast in the document's C example.
    """

    value = _finite_real(x, "value")
    low = _finite_real(x_min, "minimum")
    high = _finite_real(x_max, "maximum")
    width = _validate_integer(bits, "bits")
    if width < 1:
        raise MITCodecError("bits must be a positive integer")
    if low >= high:
        raise MITCodecError("minimum must be less than maximum")
    if value < low or value > high:
        raise MITCodecError(f"value={value} is outside the inclusive range [{low}, {high}]")

    maximum = (1 << width) - 1
    if value == low:
        return 0
    if value == high:
        return maximum
    return int(((value - low) / (high - low)) * maximum)


def uint_to_float(x: int, x_min: float, x_max: float, bits: int) -> float:
    """Decode an unsigned code using the OMX MIT v7 inverse formula."""

    code = _validate_integer(x, "uint")
    low = _finite_real(x_min, "minimum")
    high = _finite_real(x_max, "maximum")
    width = _validate_integer(bits, "bits")
    if width < 1:
        raise MITCodecError("bits must be a positive integer")
    if low >= high:
        raise MITCodecError("minimum must be less than maximum")
    maximum = (1 << width) - 1
    if code < 0 or code > maximum:
        raise MITCodecError(f"uint={code} is outside the representable range [0, {maximum}]")
    return (code / maximum) * (high - low) + low


def pack_special_command(motor_id: int, command: SpecialCommand) -> bytes:
    """Return an explicit special-command payload; this does not transmit it."""

    _validate_motor_id(motor_id)
    if not isinstance(command, SpecialCommand):
        raise MITCodecError("command must be an explicit SpecialCommand")
    return _SPECIAL_PAYLOADS[command]


def decode_feedback(
    can_id: int,
    data: bytes | bytearray | memoryview,
    limits: MITLimits = DEFAULT_LIMITS,
    *,
    is_extended_id: bool = False,
    is_remote_frame: bool = False,
    is_error_frame: bool = False,
    is_fd: bool = False,
) -> MITFeedback:
    """Validate and decode one MIT feedback frame.

    ``can_id`` identifies the full motor ID as ``0x10 + motor_id``. Temperature
    values remain raw bytes because their physical scaling is unconfirmed. The
    documented feedback byte overlaps its error nibble with motor IDs above
    ``0x0F``, so decoding those IDs is rejected until that ambiguity is resolved.
    """

    if not isinstance(limits, MITLimits):
        raise MITCodecError("limits must be an MITLimits instance")
    if is_extended_id or is_remote_frame or is_error_frame or is_fd:
        raise MITCodecError("feedback must be a standard, classic CAN data frame")
    _validate_integer(can_id, "CAN ID")
    motor_id = can_id - 0x10
    _validate_motor_id(motor_id)
    if motor_id > 0x0F:
        raise MITCodecError("feedback error nibble is ambiguous for motor IDs above 0x0F")
    if not isinstance(data, (bytes, bytearray, memoryview)):
        raise MITCodecError("CAN data must be bytes-like")
    payload = bytes(data)
    if len(payload) != 8:
        raise MITCodecError(f"feedback DLC must be 8 bytes, got {len(payload)}")

    error_code = payload[0] >> 4
    reported_id_nibble = payload[0] & 0x0F
    if reported_id_nibble != (motor_id & 0x0F):
        raise MITCodecError(
            "feedback node nibble does not match the motor ID from the CAN arbitration ID"
        )

    p_raw = (payload[1] << 8) | payload[2]
    v_raw = (payload[3] << 4) | (payload[4] >> 4)
    t_raw = ((payload[4] & 0x0F) << 8) | payload[5]
    p = _dequantize(p_raw, limits.p, 16)
    v = _dequantize(v_raw, limits.v, 12)
    t = _dequantize(t_raw, limits.tff, 12)

    return MITFeedback(
        motor_id=motor_id,
        error_code=error_code,
        p=p,
        v=v,
        t=t,
        mos_temperature_raw=payload[6],
        motor_temperature_raw=payload[7],
        p_raw=p_raw,
        v_raw=v_raw,
        t_raw=t_raw,
    )


def decode_mit_feedback(
    can_id: int,
    data: bytes | bytearray | memoryview,
    limits: MITLimits = DEFAULT_LIMITS,
    *,
    is_extended_id: bool = False,
    is_remote_frame: bool = False,
    is_error_frame: bool = False,
    is_fd: bool = False,
) -> MITFeedback:
    """Named Raw MIT v7 entry point for validating and decoding feedback."""

    return decode_feedback(
        can_id,
        data,
        limits,
        is_extended_id=is_extended_id,
        is_remote_frame=is_remote_frame,
        is_error_frame=is_error_frame,
        is_fd=is_fd,
    )


def _validate_motor_id(motor_id: object) -> int:
    _validate_integer(motor_id, "motor ID")
    assert isinstance(motor_id, int)
    valid = 0x01 <= motor_id <= 0x0F
    valid |= 0x21 <= motor_id <= 0x2F
    valid |= 0x41 <= motor_id <= 0x4F
    valid |= 0x61 <= motor_id <= 0x6F
    if not valid:
        raise MITCodecError(f"unsupported motor ID: 0x{motor_id:X}")
    return motor_id


def _validate_integer(value: object, label: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise MITCodecError(f"{label} must be an integer")
    return value


def _quantize(value: object, bounds: tuple[float, float], bits: int, label: str) -> int:
    try:
        return float_to_uint(value, bounds[0], bounds[1], bits)
    except MITCodecError as exc:
        raise MITCodecError(f"{label}: {exc}") from exc


def _dequantize(value: int, bounds: tuple[float, float], bits: int) -> float:
    return uint_to_float(value, bounds[0], bounds[1], bits)
