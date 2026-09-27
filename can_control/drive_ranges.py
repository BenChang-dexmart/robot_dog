"""Turn a completed Node 6 SDO inventory into MIT wire quantization ranges."""

from __future__ import annotations

import json
from pathlib import Path

from .mit_codec import DEFAULT_LIMITS, MITLimits


class DriveRangeError(ValueError):
    """The inventory does not establish usable ranges for this drive."""


def load_preflight(path: str | Path) -> tuple[MITLimits, int]:
    """Load a successful, exact-drive inventory; return ranges and 01-11."""
    try:
        lines = Path(path).read_text(encoding="utf-8").splitlines()
        records = [json.loads(line) for line in lines]
    except (OSError, ValueError) as exc:
        raise DriveRangeError(f"cannot read preflight evidence: {exc}") from exc
    if not records or records[-1].get("event") != "PREFLIGHT_PASS":
        raise DriveRangeError("preflight evidence must end with PREFLIGHT_PASS")
    result = records[-1]
    identity = result.get("identity")
    values = result.get("parameters")
    if not isinstance(identity, dict) or not isinstance(values, dict):
        raise DriveRangeError("preflight identity or parameters are missing")
    if (identity.get("device") != "01-OMS2C-N015RE" or identity.get("hardware") != "02"
            or not isinstance(identity.get("firmware"), str)
            or not identity["firmware"].startswith("OMS2MD1")):
        raise DriveRangeError("preflight identity does not match the Node 6 bench drive")
    if values.get("09-19") != 6 or values.get("09-22") != 4 or values.get("09-32") != 1:
        raise DriveRangeError("preflight node, bitrate or CAN route does not match")
    mode = values.get("01-11")
    if type(mode) is not int:
        raise DriveRangeError("preflight mode is missing")

    def span(name: str, default: float) -> tuple[float, float]:
        raw = values.get(name)
        if type(raw) is not int or not 0 <= raw <= 65535:
            raise DriveRangeError(f"invalid {name} from preflight")
        maximum = default if raw == 0 else raw * 0.1
        return (-maximum, maximum)

    try:
        limits = MITLimits(
            p=span("07-23", 12.5),
            v=span("07-24", 65.0),
            kp=DEFAULT_LIMITS.kp,
            kd=DEFAULT_LIMITS.kd,
            tff=span("07-25", 18.0),
        )
    except ValueError as exc:
        raise DriveRangeError(f"invalid MIT ranges: {exc}") from exc
    return limits, mode
