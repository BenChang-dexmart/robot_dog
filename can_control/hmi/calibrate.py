"""Bench calibration of a leg against the URDF STAND pose. No Qt, no ROS, read-only.

The operator holds the leg by hand in the stand pose of the proposal file (``stand_q_rad`` per joint, the 3D target
window after choosing the stand pose), the GUI captures the raw position p of every joint, then the operator sweeps each joint through its range; the session keeps the raw min and
max it saw. From that this module derives, as PROPOSALS only:

- ``zero_offset`` (the raw p at q = 0: ``ref_p - direction * ref_q``, where ``ref_q`` is the stand angle),
- ``direction`` (measured when the operator moved a joint toward the URDF positive side, otherwise the DERIVED_UNVERIFIED
  value from the proposal file),
- the observed travel in joint coordinates q = ref_q + direction * (p - ref_p), compared with the URDF-simulation limits.

Nothing is sent and nothing is written to ``config/motors.json``; ``can_control/leg_candidate.py`` turns a saved
session into a candidate config that the operator reviews. Only joints whose driver frame is inactive are used:
with ``frame_active`` the reported position is already q, not raw p.
"""

from __future__ import annotations

import json
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from datetime import datetime
from typing import Any

from .model import MotorView

MIN_DIRECTION_DELTA_RAD = 0.05        # ~3 degrees; smaller moves cannot tell the sign from noise
NEAR_P_MAX_RAD = 0.3  # a reference or stop this close to the drive's +-mit_p_max may have wrapped (drive behaviour UNKNOWN)
WRAP_JUMP_RAD = math.pi  # a raw-p jump larger than this between samples cannot be a hand movement
SHORT_TRAVEL_RAD = math.radians(10)   # a sweep shorter than this was probably not a full sweep
MARGIN_DEG = 5.0
# Directions inferred for the RR leg from the 2026-10-01 FD_ONLY hand scans and the URDF axes
# (docs/design/2026-10-02_urdf_limits_from_bench_proposal.md section 2). DERIVED_UNVERIFIED: the bench measures them.
DERIVED_DIRECTIONS = {"RR_hip": -1, "RR_thigh": 1, "RR_calf": 1}


def is_bench_source(backend: str | None, interface: str | None) -> bool:
    """True only for real SocketCAN. ``vcan*`` / ``vxcan*`` are virtual buses (no motor behind them); ``slcan*`` is a
    physical adapter and stays a bench source. A multi-bus string (``front=can0,rear=vcan1``) is a bench source only
    when every bus is real; an empty interface is never a bench source."""

    if str(backend).upper() != "SOCKETCAN":
        return False
    buses = [part.rsplit("=", 1)[-1].strip().lower() for part in str(interface or "").split(",")]
    return all(b and not b.startswith(("vcan", "vxcan")) for b in buses)


def _finite(value: Any, what: str) -> float | None:
    """A number read from a file is a trust boundary: None stays None, NaN / inf / non-numbers are refused."""

    if value is None:
        return None
    try:
        out = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"{what}: not a number ({value!r})") from None
    if isinstance(value, bool) or not math.isfinite(out):
        raise ValueError(f"{what}: not a finite number ({value!r})")
    return out


@dataclass
class JointCalib:
    name: str                              # slot joint name, e.g. "RR_hip"
    ref_p: float | None = None             # raw p captured while the leg was held in the reference (stand) pose
    ref_q: float = 0.0                     # the URDF joint angle (rad) of that reference pose
    p_min: float | None = None
    p_max: float | None = None
    direction: int | None = None           # +1 / -1
    direction_source: str | None = None    # MEASURED | DERIVED_UNVERIFIED
    skipped_frame_active: bool = False
    wrap_suspect: bool = False             # two consecutive raw p samples more than pi apart: the drive may wrap at +-p_max
    last_p: float | None = field(default=None, compare=False, repr=False)

    @property
    def zero_offset(self) -> float | None:
        """Raw p at q = 0; needs the direction because the stand pose is not q = 0."""

        return None if self.ref_p is None or self.direction is None else self.ref_p - self.direction * self.ref_q


class CalibrationSession:
    def __init__(self, joints: Sequence[str], derived_direction: Mapping[str, int] | None = None, *,
                 backend: str | None = None, interface: str | None = None) -> None:
        # Copied verbatim from the driver status the capture came from; ``leg_candidate`` accepts only SOCKETCAN, so a
        # session recorded against the MOCK source can never become a candidate config.
        self.backend, self.interface = backend, interface
        derived = dict(derived_direction or {})
        self._derived = dict(derived)
        self.joints: dict[str, JointCalib] = {}
        for name in joints:
            d = derived.get(name)
            if d not in (None, -1, 1):
                raise ValueError(f"{name}: direction must be -1 or 1")
            self.joints[name] = JointCalib(name, direction=d, direction_source=None if d is None else "DERIVED_UNVERIFIED")

    def has_data(self) -> bool:
        return any(c.ref_p is not None or c.p_min is not None or c.p_max is not None or c.wrap_suspect
                   or c.last_p is not None or c.direction_source == "MEASURED" for c in self.joints.values())

    def clear_travel(self) -> None:
        """Forget the sweep (p_min/p_max) and the wrap evidence that came with it; the stand pose and the direction stay.
        The operator's way back after a wrapped or power-cycled sweep without restarting the GUI."""
        for c in self.joints.values():
            c.p_min = c.p_max = None
            c.wrap_suspect, c.last_p = False, None

    def reset_data(self) -> None:
        """Forget every capture (stand pose, travel, measured direction); derived directions come back."""

        for name, c in self.joints.items():
            d = self._derived.get(name)
            self.joints[name] = JointCalib(name, direction=d, direction_source=None if d is None else "DERIVED_UNVERIFIED")

    def stamp(self, backend: str | None, interface: str | None) -> bool:
        """Record where the data comes from. Data captured against another backend or interface is dropped (returns
        True): a mock capture must not survive a driver restart on real CAN and pass as a bench measurement."""

        changed = (self.backend is not None and backend != self.backend) or \
                  (self.interface is not None and interface != self.interface)
        reset = changed and self.has_data()
        if reset:
            self.reset_data()
        self.backend, self.interface = backend, interface
        return reset

    @staticmethod
    def _usable(view: MotorView | None) -> bool:
        return (view is not None and view.fresh and not view.frame_active
                and view.position is not None and math.isfinite(view.position))

    def _note_skipped(self, views: Mapping[str, MotorView]) -> None:
        for name, calib in self.joints.items():
            view = views.get(name)
            if view is not None:
                calib.skipped_frame_active = bool(view.frame_active)   # follows the latest status, not sticky

    def observe(self, views: Mapping[str, MotorView]) -> None:
        """Update the raw travel of every usable joint (call on every status message while sweeping)."""

        self._note_skipped(views)
        for name, calib in self.joints.items():
            view = views.get(name)
            if not self._usable(view):
                continue
            p = view.position  # type: ignore[union-attr]
            assert p is not None
            if calib.last_p is not None and abs(p - calib.last_p) > WRAP_JUMP_RAD:
                calib.wrap_suspect = True  # sticky: a wrapped sweep gives a mirrored direction and a 2*p_max travel
            calib.last_p = p
            calib.p_min = p if calib.p_min is None else min(calib.p_min, p)
            calib.p_max = p if calib.p_max is None else max(calib.p_max, p)

    def capture_reference(self, views: Mapping[str, MotorView], ref_q: Mapping[str, float]) -> dict[str, bool]:
        """Record the raw p of every usable joint as the reference (stand) pose, whose URDF angles are ``ref_q``;
        returns which joints were captured. A joint without a ``ref_q`` is not captured."""

        self._note_skipped(views)
        done = {}
        for name, calib in self.joints.items():
            view = views.get(name)
            done[name] = self._usable(view) and name in ref_q and math.isfinite(float(ref_q[name]))
            # A joint that cannot be captured now loses its old reference: references from different moments in one
            # session would mix poses.
            calib.ref_p = view.position if done[name] else None  # type: ignore[union-attr]
            calib.ref_q = float(ref_q[name]) if done[name] else 0.0
        return done

    def capture_positive(self, name: str, views: Mapping[str, MotorView]) -> str:
        """The operator moved ``name`` toward the URDF positive side and holds it: measure the direction.

        Returns the outcome text: ``OK``, ``NO_REFERENCE``, ``NO_FEEDBACK`` or ``TOO_SMALL``.
        """

        calib = self.joints[name]
        view = views.get(name)
        self._note_skipped(views)
        if calib.ref_p is None:
            return "NO_REFERENCE"
        if not self._usable(view):
            return "NO_FEEDBACK"
        delta = view.position - calib.ref_p  # type: ignore[union-attr]
        if abs(delta) < MIN_DIRECTION_DELTA_RAD:
            return "TOO_SMALL"
        if abs(delta) > WRAP_JUMP_RAD:
            calib.wrap_suspect = True
        calib.direction = 1 if delta > 0 else -1
        calib.direction_source = "MEASURED"
        return "OK"

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": 2,
            "created": datetime.now().astimezone().isoformat(timespec="seconds"),
            "category": ("MANUAL BENCH calibration capture (GUI, read-only); NOT yet approved for config/motors.json"
                         if is_bench_source(self.backend, self.interface)
                         else "simulated or unlabelled data; NOT a bench measurement"),
            "backend": self.backend, "interface": self.interface,
            "joints": {n: {"ref_p": c.ref_p, "ref_q": c.ref_q, "p_min": c.p_min, "p_max": c.p_max, "direction": c.direction,
                           "direction_source": c.direction_source, "skipped_frame_active": c.skipped_frame_active,
                           "wrap_suspect": c.wrap_suspect}
                       for n, c in self.joints.items()},
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "CalibrationSession":
        if data.get("schema") != 2:
            raise ValueError("unknown calibration schema")
        session = cls(list(data["joints"]), backend=data.get("backend"), interface=data.get("interface"))
        for name, item in data["joints"].items():
            c = session.joints[name]
            c.ref_p, c.p_min, c.p_max = (_finite(item[k], f"{name}.{k}") for k in ("ref_p", "p_min", "p_max"))
            c.ref_q = _finite(item["ref_q"], f"{name}.ref_q")
            if c.ref_q is None:
                raise ValueError(f"{name}.ref_q: missing")
            c.direction, c.direction_source = item["direction"], item["direction_source"]
            wrap = item.get("wrap_suspect", False)
            if not isinstance(wrap, bool):
                raise ValueError(f"{name}.wrap_suspect: not a boolean ({wrap!r})")
            c.wrap_suspect = wrap
            c.skipped_frame_active = bool(item.get("skipped_frame_active", False))
            if c.direction not in (None, -1, 1):
                raise ValueError(f"{name}: direction must be -1 or 1")
        return session

    def dumps(self) -> str:
        return json.dumps(self.to_dict(), indent=2, ensure_ascii=False) + "\n"

    def report(self, proposal_joints: Mapping[str, Mapping[str, Any]], margin_deg: float = MARGIN_DEG,
               p_max_by_joint: Mapping[str, float | None] | None = None) -> dict[str, Any]:
        """Compare the observed travel with the URDF-simulation proposal (``urdf_limits`` joints block).

        ``effective_q_limit_rad`` is the proposed limit intersected with the observed travel pulled in by ``margin_deg``
        (the leg's real stops are what the sweep found); it is None while data is missing.
        ``p_max_by_joint`` (the drives' mit_p_max, from motors.json) adds NEAR_P_MAX; a joint without one gets the
        non-blocking P_MAX_UNKNOWN (display only: leg_candidate still checks against the slot's own value).
        """

        margin = math.radians(margin_deg)
        out: dict[str, Any] = {}
        for name, c in self.joints.items():
            prop = proposal_joints.get(name)
            row: dict[str, Any] = {"ref_p": c.ref_p, "ref_q": c.ref_q, "zero_offset": c.zero_offset, "direction": c.direction, "direction_source": c.direction_source,
                                   "observed_p": [c.p_min, c.p_max], "flags": []}
            if prop is not None:
                row["urdf_limit_rad"] = prop["urdf_limit_rad"]
                row["proposed_q_limit_rad"] = prop["proposed_q_limit_rad"]
            row["effective_q_limit_rad"] = None
            if c.skipped_frame_active:
                row["flags"].append("FRAME_ACTIVE_SKIPPED")
            if c.wrap_suspect:
                row["flags"].append("WRAP_SUSPECT")
            if p_max_by_joint is not None and any(v is not None for v in (c.ref_p, c.p_min, c.p_max)):
                p_max = p_max_by_joint.get(name)
                row["mit_p_max"] = p_max
                if p_max is None:
                    row["flags"].append("P_MAX_UNKNOWN")
                elif any(abs(v) > p_max - NEAR_P_MAX_RAD for v in (c.ref_p, c.p_min, c.p_max) if v is not None):
                    row["flags"].append("NEAR_P_MAX")
            if c.ref_p is None:
                row["flags"].append("NO_REFERENCE")
            if c.direction is None:
                row["flags"].append("NO_DIRECTION")
            elif c.direction_source != "MEASURED":
                row["flags"].append("DIRECTION_NOT_MEASURED")
            if c.p_min is None or c.p_max is None:
                row["flags"].append("NO_TRAVEL")
            elif c.p_max - c.p_min < SHORT_TRAVEL_RAD:
                row["flags"].append("SHORT_TRAVEL")
            if c.ref_p is not None and c.direction is not None and c.p_min is not None and c.p_max is not None:
                ends = sorted(c.ref_q + c.direction * (p - c.ref_p) for p in (c.p_min, c.p_max))
                row["observed_q_rad"] = [round(ends[0], 4), round(ends[1], 4)]
                if prop is not None:
                    plo, phi = prop["proposed_q_limit_rad"]
                    lo, hi = max(plo, ends[0] + margin), min(phi, ends[1] - margin)
                    row["observed_minus_proposed_rad"] = [round(plo - ends[0], 4), round(ends[1] - phi, 4)]
                    if ends[0] > plo or ends[1] < phi:
                        row["flags"].append("OBSERVED_TRAVEL_INSIDE_PROPOSAL")
                    if ends[0] < prop["urdf_limit_rad"][0] or ends[1] > prop["urdf_limit_rad"][1]:
                        row["flags"].append("OBSERVED_TRAVEL_OUTSIDE_URDF_LIMIT")
                    if lo < c.ref_q < hi:
                        row["effective_q_limit_rad"] = [round(lo, 4), round(hi, 4)]
                    else:
                        row["flags"].append("EFFECTIVE_LIMIT_EXCLUDES_REFERENCE")
                        row["effective_q_limit_rad"] = None
            else:
                row["effective_q_limit_rad"] = None
            out[name] = row
        return {"margin_deg": margin_deg, "joints": out}


def format_report(report: Mapping[str, Any]) -> str:
    """Plain-text table for the GUI and the saved report (angles in degrees)."""

    def deg(pair):
        return "--" if pair is None or any(v is None for v in pair) else f"{math.degrees(pair[0]):+.1f}～{math.degrees(pair[1]):+.1f}°"

    lines = [f"{'關節':<10}{'站立 p':>10} {'方向':<18}{'實測 q 行程':<20}{'模擬提案':<20}{'有效限位':<20}旗標"]
    for name, r in report["joints"].items():
        zero = "--" if r["ref_p"] is None else f"{r['ref_p']:+.4f}"
        d = "--" if r["direction"] is None else f"{r['direction']:+d} {r['direction_source']}"
        lines.append(f"{name:<10}{zero:>10} {d:<18}{deg(r.get('observed_q_rad')):<20}"
                     f"{deg(r.get('proposed_q_limit_rad')):<20}{deg(r.get('effective_q_limit_rad')):<20}{','.join(r['flags']) or 'OK'}")
    return "\n".join(lines)
