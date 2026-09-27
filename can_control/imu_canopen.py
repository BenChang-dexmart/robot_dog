"""Read-only decoder for the HI14 CANopen TPDO1-4 telemetry frames.

No NMT, SDO, SYNC, or other transmit capability belongs in this module.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Final


class CanopenImuDecodeError(ValueError):
    """A frame uses a recognized HI14 TPDO COB-ID but has invalid contents."""


_TPDO_BASES: Final = {
    1: 0x180,
    2: 0x280,
    3: 0x380,
    4: 0x480,
}
_TPDO_DLCS: Final = {1: 6, 2: 6, 3: 6, 4: 8}
_MIN_NODE_ID: Final = 1
_MAX_NODE_ID: Final = 126


@dataclass(frozen=True)
class CanopenImuTpdo:
    """One decoded HI14 CANopen TPDO sample, preserving raw payload."""

    node_id: int
    tpdo_number: int
    arbitration_id: int
    data: bytes
    acceleration_mg: tuple[int, int, int] | None = None
    angular_rate_dps: tuple[float, float, float] | None = None
    euler_deg: tuple[float, float, float] | None = None
    quaternion_wxyz: tuple[float, float, float, float] | None = None


def decode_imu_canopen_tpdo(
    arbitration_id: int,
    data: bytes | bytearray | memoryview,
    *,
    is_extended_id: bool = False,
    is_remote_frame: bool = False,
    is_error_frame: bool = False,
    is_fd: bool = False,
) -> CanopenImuTpdo | None:
    """Decode a standard classical CAN HI14 TPDO1-4 frame.

    Returns ``None`` for frames outside the supported TPDO1-4 ID ranges.
    A recognized COB-ID with malformed flags or DLC raises
    :class:`CanopenImuDecodeError` so callers can count/report bad frames.
    All multi-byte values are decoded as signed little-endian integers per
    the HI14 instruction manual.
    """

    if isinstance(arbitration_id, bool) or not isinstance(arbitration_id, int):
        raise CanopenImuDecodeError("arbitration_id must be an integer")
    if not isinstance(data, (bytes, bytearray, memoryview)):
        raise CanopenImuDecodeError("CAN payload must be bytes-like")
    payload = bytes(data)

    matched: tuple[int, int] | None = None
    for tpdo_number, base_id in _TPDO_BASES.items():
        node_id = arbitration_id - base_id
        if _MIN_NODE_ID <= node_id <= _MAX_NODE_ID:
            matched = (tpdo_number, node_id)
            break
    if matched is None:
        return None

    tpdo_number, node_id = matched
    if is_extended_id or is_remote_frame or is_error_frame or is_fd:
        raise CanopenImuDecodeError("HI14 TPDO1-4 must be standard classical CAN data frames")
    if len(payload) != _TPDO_DLCS[tpdo_number]:
        raise CanopenImuDecodeError(
            f"TPDO{tpdo_number} requires DLC {_TPDO_DLCS[tpdo_number]}, got {len(payload)}"
        )

    values = tuple(
        int.from_bytes(payload[index:index + 2], byteorder="little", signed=True)
        for index in range(0, len(payload), 2)
    )
    common = {
        "node_id": node_id,
        "tpdo_number": tpdo_number,
        "arbitration_id": arbitration_id,
        "data": payload,
    }
    if tpdo_number == 1:
        return CanopenImuTpdo(acceleration_mg=values, **common)
    if tpdo_number == 2:
        return CanopenImuTpdo(
            angular_rate_dps=tuple(value * 0.1 for value in values),
            **common,
        )
    if tpdo_number == 3:
        return CanopenImuTpdo(
            euler_deg=tuple(value * 0.01 for value in values),
            **common,
        )
    quaternion = tuple(value * 0.0001 for value in values)
    if not all(math.isfinite(value) for value in quaternion):
        raise CanopenImuDecodeError("TPDO4 quaternion contains a non-finite value")
    return CanopenImuTpdo(quaternion_wxyz=quaternion, **common)


def acceleration_mg_to_m_s2(values: tuple[int, int, int]) -> tuple[float, float, float]:
    """Convert HI14 TPDO1 milli-g readings to SI acceleration."""

    return tuple(value * 0.001 * 9.80665 for value in values)


def angular_rate_dps_to_rad_s(
    values: tuple[float, float, float],
) -> tuple[float, float, float]:
    """Convert degrees per second to radians per second."""

    return tuple(value * math.pi / 180.0 for value in values)
