"""Offline ramp planner for a coordinated pose change (for example, to the joint-frame zero pose).

Pure computation: no ROS, no CAN, no timers. It only produces the per-tick joint
targets; sending them is the caller's job and must go through the normal driver
path (``/motor/set_command`` with the hold re-send), so every tick is still
validated against the raw limits by the driver. Real use needs every joint
commissioned, a supported robot and the physical E-stop in reach.
"""

from __future__ import annotations

import math
from collections.abc import Mapping


class RampError(ValueError):
    """The requested pose change is not safe or well-formed."""


def plan_ramp(
    current: Mapping[str, float],
    target: Mapping[str, float],
    *,
    max_rate_rad_s: float,
    dt: float,
    joint_limits: Mapping[str, tuple[float, float]],
) -> list[dict[str, float]]:
    """Linear ramp from ``current`` to ``target`` in joint coordinates.

    All joints arrive on the same tick; the slowest joint is limited to
    ``max_rate_rad_s``. The returned list excludes the start pose and ends
    exactly at ``target``.
    """

    if not (math.isfinite(max_rate_rad_s) and max_rate_rad_s > 0):
        raise RampError("max_rate_rad_s must be finite and positive")
    if not (math.isfinite(dt) and dt > 0):
        raise RampError("dt must be finite and positive")
    if set(current) != set(target):
        raise RampError(f"joint sets differ: {sorted(set(current) ^ set(target))}")
    if not target:
        raise RampError("no joints given")
    for name in target:
        for label, values in (("current", current), ("target", target)):
            if not math.isfinite(values[name]):
                raise RampError(f"{label} position of {name} is not finite")
        if name not in joint_limits:
            raise RampError(f"no joint limits for {name}")
        low, high = joint_limits[name]
        if not low <= target[name] <= high:
            raise RampError(f"target {target[name]:.4f} for {name} is outside its limits [{low:.4f}, {high:.4f}]")
        if not low <= current[name] <= high:
            raise RampError(f"current {current[name]:.4f} of {name} is outside its limits [{low:.4f}, {high:.4f}]")

    longest = max(abs(target[name] - current[name]) for name in target)
    steps = max(1, math.ceil(longest / (max_rate_rad_s * dt)))
    return [
        {name: current[name] + (target[name] - current[name]) * (k / steps) for name in target}
        for k in range(1, steps + 1)
    ]
