"""Three-capture calibration of one joint (operator decision 2026-10-14). No Qt, no ROS; nothing is sent.

The operator captures three raw positions of one joint, each on its own button (each repeatable alone):

- ``＋端`` (p_plus): the end reached when the joint angle INCREASES in the 3D model;
- ``−端`` (p_minus): the other end;
- ``零位`` (p_zero): the joint at ANY angle, with the inclinometer reading ``zero_angle_deg`` (degrees, see bar_angle).

Each capture is the median raw p of the last 0.5 s, and only when the joint is still (``capture_p``).
``solve`` then gives:

- ``direction``: +1 if p_plus > p_minus, else -1;
- ``min_position`` / ``max_position``: the two ends (raw p, as config/motors.json), with p_max kept 0.3 rad inside ±p_max;
- ``zero_offset``: p_zero − direction * q, where q is the model joint angle at which the inclinometer reads
  ``zero_angle_deg`` (joint_angle_for_bar), so that the 3D model angle equals the real leg angle (q = direction * (p − zero_offset)).

``apply_slot`` writes one slot of config/motors.json only after the operator approved it in the GUI: the new file
is validated with ``load_motor_configs`` first, the old one is kept as ``motors.json.bak-<time>``, and the write is
atomic. The driver reads the file only at start: it has to be restarted.
"""

from __future__ import annotations

import json
import math
import os
import shutil
import statistics
from collections.abc import Sequence
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

from ..motor_model import load_motor_configs
from .urdf_model import UrdfModel

MIN_TRAVEL_RAD = math.radians(20.0)     # the two ends must be at least this far apart
PLATEAU_SPREAD_RAD = math.radians(0.5)  # stillness tolerance of a capture (the old plateau check's value)
STILL_WINDOW_S = 0.5
MIN_CAPTURE_SAMPLES = 3
NEAR_P_MAX_RAD = 0.3                    # as calibrate.NEAR_P_MAX_RAD: the drive may wrap near +-p_max (UNKNOWN)
# filled only where the slot has null (operator 2026-10-05: copy slot 6, same motor type); shown before approval
DEFAULTS = {"max_velocity": 1.0, "max_torque": 3.0, "max_kp": 20.0, "max_kd": 2.0}


def raw_p(mv) -> float | None:
    """Raw drive position of a MotorView: undo the driver frame when it is active (p = zero + direction * q)."""
    if mv is None or mv.position is None:
        return None
    if mv.frame_active:
        if mv.direction not in (-1, 1) or mv.zero_offset is None:
            return None
        return mv.zero_offset + mv.direction * mv.position
    return mv.position


@dataclass
class SweepResult:
    direction: int | None = None
    zero_offset: float | None = None
    min_position: float | None = None
    max_position: float | None = None
    errors: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.errors and None not in (self.direction, self.zero_offset, self.min_position,
                                                self.max_position)


def _deg(rad: float) -> str:
    return f"{math.degrees(rad):+.1f}°"


def bar_angle(model: UrdfModel, leg: str, kind: str, q: float) -> float:
    """Model angle (deg from straight down) of the inclinometer bar of ``kind`` (hip, thigh or calf), with only that
    joint at q. Ported from scratch/align_joint.py. hip: tilt of the leg plane from vertical seen from behind, +
    when the lower end is toward the robot's RIGHT. thigh: from straight DOWN, + when the lower end is toward the REAR.
    calf: the calf bar MINUS the thigh bar (the relative angle)."""
    tf = model.fk({f"{leg}_{kind}_joint": q})
    hip, thigh, calf, foot = (tf[f"{leg}_{n}"][:3, 3] for n in ("hip", "thigh", "calf", "foot"))
    if kind == "hip":
        v = -tf[f"{leg}_hip"][:3, 2]                            # the hip link's own "down": 0 when the leg plane is vertical
        return math.degrees(math.atan2(-v[0], -v[2]))          # frontal plane, + toward the right (-X)
    v_thigh = calf - thigh
    a_thigh = math.degrees(math.atan2(v_thigh[1], -v_thigh[2]))  # sagittal plane, + toward the rear (+Y)
    if kind == "thigh":
        return a_thigh
    v = foot - calf
    return math.degrees(math.atan2(v[1], -v[2])) - a_thigh       # calf bar relative to the thigh bar


def joint_angle_for_bar(model: UrdfModel, joint: str, bar_deg: float) -> float:
    """Model joint angle (rad) at which the inclinometer bar of ``joint`` reads ``bar_deg``: the inverse of bar_angle.
    k = d(bar)/dq is taken numerically from the URDF (+1 or -1 for a 1:1 joint, not hard-coded)."""
    leg, kind = joint.split("_")
    if kind not in ("hip", "thigh", "calf"):
        raise ValueError(f"{joint}: not a hip, thigh or calf joint")
    theta0 = bar_angle(model, leg, kind, 0.0)
    k = (bar_angle(model, leg, kind, 0.01) - theta0) / math.degrees(0.01)
    delta = (bar_deg - theta0 + 180.0) % 360.0 - 180.0          # wrapped: the calf reading is an atan2 difference
    return math.radians(delta / k)


def capture_p(samples: Sequence[tuple[float, float]], now: float) -> tuple[float | None, str | None]:
    """``samples``: (time s, raw p rad). The median p of the last 0.5 s when the joint is still: (p, None), or
    (None, reason) when there are fewer than 3 samples in that window or the joint moved more than the stillness tolerance."""
    window = [p for t, p in samples if now - STILL_WINDOW_S <= t <= now and math.isfinite(p)]
    if len(window) < MIN_CAPTURE_SAMPLES:
        return None, f"回授樣本不足（最近 0.5 秒只有 {len(window)} 筆，至少要 3 筆）：回授可能中斷，重按"
    spread = max(window) - min(window)
    if spread > PLATEAU_SPREAD_RAD:
        return None, f"關節還在動（最近 0.5 秒起伏 {math.degrees(spread):.1f}°，要 ≤0.5°）：停住再按"
    return statistics.median(window), None


def solve(joint: str, *, p_plus: float | None, p_minus: float | None, p_zero: float | None,
          zero_angle_deg: float | None, p_max: float | None, model: UrdfModel) -> SweepResult:
    """The result of the three captures of ``joint``. Every refusal is a text in ``errors`` (shown verbatim);
    a zero outside the limits is only a warning."""
    r = SweepResult()
    named = (("＋端", p_plus), ("−端", p_minus), ("零位", p_zero), ("零位的傾角讀數", zero_angle_deg))
    missing = [name for name, v in named if v is None]
    if missing:
        r.errors.append("還缺：" + "、".join(missing))
        return r
    if not all(math.isfinite(v) for _, v in named):
        r.errors.append("讀數有非有限數值（NaN／Inf）")
        return r
    travel = abs(p_plus - p_minus)
    if travel < MIN_TRAVEL_RAD:
        r.errors.append(f"＋端與−端的行程 {math.degrees(travel):.1f}° 小於 20°：兩端要分開再擷取")
    if p_max is not None:
        for name, v in (("＋端", p_plus), ("−端", p_minus), ("零位", p_zero)):
            if abs(v) > p_max:
                r.errors.append(f"{name} 的讀數 {v:+.4f} rad 超出 ±mit_p_max（{p_max:g} rad）")
    if r.errors:
        return r
    r.direction = 1 if p_plus > p_minus else -1
    r.min_position, r.max_position = round(min(p_plus, p_minus), 4), round(max(p_plus, p_minus), 4)
    if p_max is not None:   # feedback is not usable at +-p_max (saturates or wraps, UNKNOWN): limits stay NEAR_P_MAX_RAD inside (operator 2026-10-13)
        inner_lo, inner_hi = round(-p_max + NEAR_P_MAX_RAD, 4), round(p_max - NEAR_P_MAX_RAD, 4)
        if r.min_position < inner_lo:
            r.min_position = inner_lo
            r.warnings.append(f"行程接近 ±mit_p_max（{p_max:g} rad）：下限已內縮到 {inner_lo:g} rad（離量程邊界 0.3 rad），那一端少一段行程")
        if r.max_position > inner_hi:
            r.max_position = inner_hi
            r.warnings.append(f"行程接近 ±mit_p_max（{p_max:g} rad）：上限已內縮到 {inner_hi:g} rad（離量程邊界 0.3 rad），那一端少一段行程")
    q = joint_angle_for_bar(model, joint, zero_angle_deg)
    lim = model.joints.get(f"{joint}_joint")                  # URDF limits of this joint, in the same q as fk()
    if lim is not None and lim.lower is not None and not lim.lower <= q <= lim.upper:
        r.warnings.append(f"零位傾角讀數 {zero_angle_deg:g}° 換算成關節角 {math.degrees(q):+.1f}°，超出 URDF 限位"
                          f"（{math.degrees(lim.lower):+.1f}°～{math.degrees(lim.upper):+.1f}°）：讀數可能填錯，或機構到不了這個站姿；只是警告，不擋寫入")
    r.zero_offset = round(p_zero - r.direction * q, 4)         # q = direction * (p - zero_offset)
    if not r.min_position <= r.zero_offset <= r.max_position:
        r.warnings.append(f"站姿零點 {r.zero_offset:+.4f} rad（{_deg(r.zero_offset)}）不在限位內"
                          f"（{_deg(r.min_position)}～{_deg(r.max_position)}）：機構上可能到不了這個站姿；只是警告，不擋寫入")
    return r


def proposed_slot(slot: dict, result: SweepResult) -> dict:
    """The slot as it would be written: the four measured fields, the null limits from DEFAULTS, and the
    commissioning flags. Raises ValueError for a refused result."""
    if not result.ok:
        raise ValueError("；".join(result.errors) or "校準結果不完整")
    new = dict(slot)
    new.update(direction=result.direction, zero_offset=result.zero_offset, min_position=result.min_position,
               max_position=result.max_position, enabled_in_config=True, mapping_confirmed=True)
    for key, value in DEFAULTS.items():
        if new.get(key) is None:
            new[key] = value
    return new


def apply_slot(path: Path, joint_name: str, result: SweepResult, *, motor_id: int | None = None,
               expect_old: dict | None = None, now: datetime | None = None) -> tuple[dict, dict, Path]:
    """Write the approved slot ``joint_name`` (driver name, e.g. RR_hip). Returns (old slot, new slot, backup).
    Nothing is written when the result is refused, the joint has no slot, the slot's motor_id is not the motor that
    was calibrated (``motor_id``), the slot changed since the operator saw it (``expect_old``) or the new file does not
    load."""
    path = Path(path)
    data = json.loads(path.read_text(encoding="utf-8"))
    idx = next((i for i, s in enumerate(data) if s.get("joint_name") == joint_name), None)
    if idx is None:
        raise ValueError(f"config 沒有 joint_name＝{joint_name} 的 slot")
    old = dict(data[idx])
    if motor_id is not None and old.get("motor_id") != motor_id:
        raise ValueError(f"{joint_name} 在 config 是 motor_id {old.get('motor_id')}，校準的是 ID {motor_id}：不寫入")
    if expect_old is not None and old != expect_old:
        raise ValueError(f"{joint_name} 的 slot 在擷取之後被改過：重新擷取再核准")
    data[idx] = proposed_slot(old, result)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    try:
        load_motor_configs(tmp)
    except Exception as exc:  # noqa: BLE001 — any load failure means: do not write
        tmp.unlink(missing_ok=True)
        raise ValueError(f"新設定載入失敗，沒有寫入：{type(exc).__name__}: {exc}") from exc
    stamp = (now or datetime.now()).strftime("%Y%m%d-%H%M%S")
    backup = path.with_name(f"{path.name}.bak-{stamp}")
    shutil.copy2(path, backup)
    os.replace(tmp, path)
    return old, data[idx], backup
