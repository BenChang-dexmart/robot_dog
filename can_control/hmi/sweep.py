"""Hand-sweep calibration of one joint (operator request 2026-10-05). No Qt, no ROS; nothing is sent.

The operator moves one joint by hand under FD_ONLY / RX_ONLY: first toward the side they call "+" (or "-",
``first_sign``), through both ends, and finally holds the stand pose for >= 3 s. From the raw p samples:

- ``direction``: sign of the first move beyond 10 deg from the start, times ``first_sign``
  ("+" = the URDF positive direction, operator 2026-10-08: the way the 3D view turns the joint when q grows, so
  the 3D view, 3D drag and pose files can trust the sign; URDF limit values are still not ground truth);
- ``zero_offset``: mean of the final plateau (>= 3 s, spread <= 0.5 deg), or the recorded stand-pose zero of
  ``stand_zero.json`` (operator 2026-10-13, ``load_stand_zero``) when the joint has one; the limits then widen to contain it;
- ``min_position`` / ``max_position`` (raw p, as config/motors.json): the swept ends moved 0.01 rad inward, and with ``p_max`` kept 0.3 rad inside ±p_max (clamped, with a warning).

``apply_slot`` writes one slot of config/motors.json only after the operator approved it in the GUI: the new file
is validated with ``load_motor_configs`` first, the old one is kept as ``motors.json.bak-<time>``, and the write is
atomic. The driver reads the file only at start: it has to be restarted.
"""

from __future__ import annotations

import json
import math
import os
import shutil
from collections.abc import Sequence
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

from ..motor_model import load_motor_configs

START_RAD = math.radians(10.0)          # first move beyond this from the start gives the direction
PLATEAU_S = 3.0
PLATEAU_SPREAD_RAD = math.radians(0.5)
MIN_TRAVEL_RAD = math.radians(20.0)
MAX_GAP_S = 2.0                         # /motor_status arrives several times a second: a longer gap = feedback lost
# design tolerance, not a measured value: a recorded stand zero this far outside the swept travel is refused (stale file)
STAND_ZERO_OUTSIDE_SWEEP_TOL_RAD = 0.2
MARGIN_RAD = 0.01                       # ~0.6 deg inside the swept ends (operator 2026-10-06; was 0.05)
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
    travel: tuple[float, float] | None = None
    plateau: tuple[float, float] | None = None      # (start, end) time of the stand plateau
    errors: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.errors and None not in (self.direction, self.zero_offset, self.min_position,
                                                self.max_position)


def _deg(rad: float) -> str:
    return f"{math.degrees(rad):+.1f}°"


def load_stand_zero(config_path: Path) -> dict[str, float]:
    """The ``joints`` of ``stand_zero.json`` next to the motors config: joint_name -> raw stand-pose zero (rad).
    ``{}`` when the file does not exist; ValueError when it exists but is malformed."""
    path = Path(config_path).with_name("stand_zero.json")
    if not path.exists():
        return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise ValueError(f"stand_zero.json 讀不到或不是合法 JSON：{exc}") from exc
    joints = data.get("joints") if isinstance(data, dict) else None
    if not isinstance(joints, dict):
        raise ValueError("stand_zero.json 沒有 joints 物件")
    for name, value in joints.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"stand_zero.json 的 {name} 不是有限的實數")
    return {name: float(value) for name, value in joints.items()}


def analyse(samples: Sequence[tuple[float, float]], *, first_sign: int = 1, p_max: float | None = None,
            zero_offset: float | None = None) -> SweepResult:
    """``samples``: (time s, raw p rad) in time order. Every refusal is a text in ``errors`` (shown verbatim).
    ``zero_offset``: a recorded stand-pose zero; given, it replaces the final plateau (no plateau is searched)."""
    r = SweepResult()
    if first_sign not in (-1, 1):
        r.errors.append("第一次移動的方向要是 + 或 −")
        return r
    pts = list(samples)
    if len(pts) < 2:
        r.errors.append("沒有資料：先按「開始記錄」再手掃")
        return r
    if not all(math.isfinite(t) and math.isfinite(p) for t, p in pts):
        r.errors.append("資料有非有限數值（NaN／Inf）")
        return r
    if any(abs(b[1] - a[1]) > math.pi for a, b in zip(pts, pts[1:])):
        r.errors.append("相鄰兩筆相差超過 π：疑似繞圈或資料錯誤，重掃")
        return r
    gap = max(b[0] - a[0] for a, b in zip(pts, pts[1:]))
    if gap > MAX_GAP_S:   # the first move or the plateau may have happened unseen (review 2026-10-05)
        r.errors.append(f"回授中斷 {gap:.1f} 秒（超過 {MAX_GAP_S:g} 秒）：方向或站姿可能沒記到，重掃")
    lo, hi = min(p for _, p in pts), max(p for _, p in pts)
    r.travel = (lo, hi)
    if zero_offset is not None and not lo - STAND_ZERO_OUTSIDE_SWEEP_TOL_RAD <= zero_offset <= hi + STAND_ZERO_OUTSIDE_SWEEP_TOL_RAD:
        r.errors.append(f"stand_zero.json 的零點 {zero_offset:.4f} rad 不在這次掃過的行程 [{lo:.4f}, {hi:.4f}] rad 內："
                        "馬達換過或設過零點的話，先更新或刪掉 config/stand_zero.json 裡這個關節再重掃")
    p0 = pts[0][1]
    first = next((p for _, p in pts if abs(p - p0) > START_RAD), None)
    if first is None:
        r.errors.append("沒有超過 10° 的移動：無法判斷方向")
    else:
        r.direction = (1 if first > p0 else -1) * first_sign
    if hi - lo < MIN_TRAVEL_RAD:
        r.errors.append(f"總行程 {math.degrees(hi - lo):.1f}° 小於 20°：不像完整手掃")
    if zero_offset is not None:
        r.zero_offset = round(zero_offset, 4)
    else:
        # final plateau: the longest tail whose spread stays within PLATEAU_SPREAD_RAD
        t_end = pts[-1][0]
        mn = mx = pts[-1][1]
        start = len(pts) - 1
        for i in range(len(pts) - 2, -1, -1):
            p = pts[i][1]
            if max(mx, p) - min(mn, p) > PLATEAU_SPREAD_RAD:
                break
            mn, mx, start = min(mn, p), max(mx, p), i
        if t_end - pts[start][0] < PLATEAU_S:
            r.errors.append(f"結尾沒有 ≥{PLATEAU_S:g} 秒、起伏 ≤0.5° 的站姿平台：擺好站姿停住再按「完成」")
        else:
            tail = [p for _, p in pts[start:]]
            r.zero_offset = round(sum(tail) / len(tail), 4)
            r.plateau = (pts[start][0], t_end)
    r.min_position, r.max_position = round(lo + MARGIN_RAD, 4), round(hi - MARGIN_RAD, 4)
    if r.zero_offset is not None and zero_offset is not None:   # the robot was at this pose: reachable, so inside the limits
        r.min_position, r.max_position = min(r.min_position, r.zero_offset), max(r.max_position, r.zero_offset)
    if p_max is not None:
        if r.min_position < -p_max or r.max_position > p_max:
            r.errors.append(f"限位超出 ±mit_p_max（{p_max:g} rad）")
        else:   # feedback is not usable at +-p_max (saturates or wraps, UNKNOWN): limits stay NEAR_P_MAX_RAD inside (operator 2026-10-13)
            inner_lo, inner_hi = round(-p_max + NEAR_P_MAX_RAD, 4), round(p_max - NEAR_P_MAX_RAD, 4)
            if r.min_position < inner_lo:
                r.min_position = inner_lo
                r.warnings.append(f"行程接近 ±mit_p_max（{p_max:g} rad）：下限已內縮到 {inner_lo:g} rad（離量程邊界 0.3 rad），那一端少一段行程")
            if r.max_position > inner_hi:
                r.max_position = inner_hi
                r.warnings.append(f"行程接近 ±mit_p_max（{p_max:g} rad）：上限已內縮到 {inner_hi:g} rad（離量程邊界 0.3 rad），那一端少一段行程")
    if r.zero_offset is not None and not r.min_position <= r.zero_offset <= r.max_position:
        r.errors.append(f"站姿不在限位內（站姿 {_deg(r.zero_offset)}，限位 {_deg(r.min_position)}～{_deg(r.max_position)}）")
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
    was swept (``motor_id``), the slot changed since the operator saw it (``expect_old``) or the new file does not
    load."""
    path = Path(path)
    data = json.loads(path.read_text(encoding="utf-8"))
    idx = next((i for i, s in enumerate(data) if s.get("joint_name") == joint_name), None)
    if idx is None:
        raise ValueError(f"config 沒有 joint_name＝{joint_name} 的 slot")
    old = dict(data[idx])
    if motor_id is not None and old.get("motor_id") != motor_id:
        raise ValueError(f"{joint_name} 在 config 是 motor_id {old.get('motor_id')}，手掃的是 ID {motor_id}：不寫入")
    if expect_old is not None and old != expect_old:
        raise ValueError(f"{joint_name} 的 slot 在按「完成」之後被改過：重按「完成」再核准")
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
