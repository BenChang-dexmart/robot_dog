"""Offline tests of the hand-sweep calibration (can_control/hmi/sweep.py). No Qt, no ROS, no CAN.

The fixture holds the 2026-10-05 FD_ONLY hand sweeps of the RR leg (hardware candump, decimated); the expected
directions are the ones the operator confirmed on the bench (RR_hip -1, RR_thigh +1 after the GUI check, RR_calf +1).
"""

import csv
import json
import math
from pathlib import Path

import pytest

from can_control.hmi.sweep import DEFAULTS, analyse, apply_slot, load_stand_zero, proposed_slot, raw_p
from can_control.motor_model import load_motor_configs

FIXTURE = Path(__file__).with_name("fixtures") / "sweep_20261005.csv"
MOTORS = Path(__file__).with_name("fixtures") / "motors_20261001.json"


def series(joint):
    with FIXTURE.open(encoding="utf-8") as f:
        rows = csv.DictReader(line for line in f if not line.startswith("#"))
        return [(float(r["t"]), float(r["p"])) for r in rows if r["joint"] == joint]


@pytest.mark.parametrize("joint, first, direction, zero, lo, hi", [
    ("RR_thigh", 1, 1, 0.5678, math.radians(-84.7), math.radians(160.4)),   # = slot 2 zero_offset
    ("RR_calf", -1, 1, math.radians(67.39), math.radians(0.9), math.radians(76.0)),
])
def test_bench_sweeps_give_the_operator_confirmed_values(joint, first, direction, zero, lo, hi):
    r = analyse(series(joint), first_sign=first, p_max=12.5 if joint != "RR_calf" else 3.2)
    assert r.errors == [] and r.ok
    assert r.direction == direction
    assert r.zero_offset == pytest.approx(zero, abs=0.002)
    assert r.travel[0] == pytest.approx(lo, abs=0.005) and r.travel[1] == pytest.approx(hi, abs=0.005)
    # 0.01 rad inside the swept ends (operator 2026-10-06: the hanging calf sits ~1.5 deg from its swept end)
    assert r.min_position == pytest.approx(r.travel[0] + 0.01, abs=1e-4)
    assert r.max_position == pytest.approx(r.travel[1] - 0.01, abs=1e-4)


def test_bench_hip_sweep_direction_travel_and_the_real_feedback_gap():
    # 15:15:09-15:15:39 no feedback from any motor (in the candump): the whole run is refused, but the measured
    # direction and travel are still the operator-confirmed ones, and the stand after the gap gives the zero
    pts = series("RR_hip")
    r = analyse(pts, first_sign=1, p_max=12.5)
    assert not r.ok and len(r.errors) == 1 and "回授中斷" in r.errors[0]
    assert r.direction == -1
    assert r.travel == pytest.approx((-1.2129, math.radians(75.33)), abs=0.005)   # +75.3 deg at 15:14:45
    after = [(t, p) for t, p in pts if t > 625.0]
    assert analyse(after, first_sign=1).zero_offset == pytest.approx(-0.0010, abs=0.002)


def sweep(*points, dt=0.2):
    """Linear segments between (seconds, p) points, sampled every ``dt``."""
    out, t = [], 0.0
    for (t0, p0), (t1, p1) in zip(points, points[1:]):
        while t < t1:
            out.append((t, p0 + (p1 - p0) * (t - t0) / (t1 - t0)))
            t += dt
    out.append((points[-1][0], points[-1][1]))
    return out


GOOD = sweep((0, 0.0), (2, 0.0), (4, 1.0), (6, -1.0), (8, 0.1), (12, 0.1))


def test_good_synthetic_sweep():
    r = analyse(GOOD, first_sign=1, p_max=12.5)
    assert r.ok and r.direction == 1 and r.zero_offset == pytest.approx(0.1, abs=1e-6)
    assert (r.min_position, r.max_position) == pytest.approx((-0.99, 0.99), abs=1e-4)
    assert analyse(GOOD, first_sign=-1).direction == -1      # the operator said the first move was "-"


@pytest.mark.parametrize("samples, needle", [
    ([], "沒有資料"),
    (sweep((0, 0.0), (3, 0.05), (8, 0.05)), "沒有超過 10°"),
    (sweep((0, 0.0), (2, 0.25), (4, 0.0), (9, 0.0)), "小於 20°"),
    (sweep((0, 0.0), (2, 1.0), (4, -1.0), (5, 0.1)), "站姿平台"),          # ends after 1 s
    (sweep((0, 0.0), (2, 1.0), (4, -1.0), (6, 0.995), (10, 0.995)), "站姿不在限位內"),
    (GOOD[:20] + [(GOOD[20][0], GOOD[19][1] + 4.0)] + GOOD[21:], "疑似繞圈"),
    (sweep((0, 0.0), (2, 3.3), (4, -1.0), (6, 0.1), (10, 0.1)), "超出 ±mit_p_max"),
])
def test_refusals(samples, needle):
    r = analyse(samples, first_sign=1, p_max=3.2)
    assert not r.ok and any(needle in e for e in r.errors), r.errors


def test_near_p_max_is_a_warning_not_a_refusal():
    r = analyse(sweep((0, 0.0), (2, 3.05), (4, -1.0), (6, 0.1), (10, 0.1)), first_sign=1, p_max=3.2)
    assert r.ok and any("mit_p_max" in w for w in r.warnings)


def test_upper_travel_at_p_max_is_clamped_inward_with_a_warning():
    r = analyse(sweep((0, 0.0), (2, 3.2), (4, -1.0), (6, 0.1), (10, 0.1)), first_sign=1, p_max=3.2)
    assert r.ok and r.travel[1] == pytest.approx(3.2, abs=1e-9)
    assert r.max_position == pytest.approx(2.9, abs=1e-9)
    assert any("上限已內縮" in w for w in r.warnings)


def test_lower_travel_at_p_max_is_clamped_inward_with_a_warning():
    r = analyse(sweep((0, 0.0), (2, -3.2), (4, 1.0), (6, 0.1), (10, 0.1)), first_sign=1, p_max=3.2)
    assert r.ok and r.direction == -1
    assert r.min_position == pytest.approx(-2.9, abs=1e-9)
    assert any("下限已內縮" in w for w in r.warnings)


def test_travel_far_from_p_max_is_not_clamped():
    r = analyse(GOOD, first_sign=1, p_max=3.2)
    assert r.ok and r.warnings == []
    assert (r.min_position, r.max_position) == pytest.approx((-0.99, 0.99), abs=1e-4)


def test_stand_pose_in_the_clamped_off_zone_is_refused():
    r = analyse(sweep((0, 0.0), (2, 1.0), (4, -1.0), (6, 3.2), (8, 3.0), (12, 3.0)), first_sign=1, p_max=3.2)
    assert not r.ok and any("站姿不在限位內" in e for e in r.errors), r.errors


def test_non_finite_sample_is_refused():
    r = analyse(GOOD[:5] + [(GOOD[5][0], math.nan)] + GOOD[6:], first_sign=1)
    assert not r.ok and any("非有限" in e for e in r.errors)


def test_raw_p_undoes_an_active_driver_frame():
    from can_control.hmi.model import MotorView
    mv = MotorView(slot_index=1, joint_name="RR_hip", motor_id=1, enabled_in_config=True, state="ONLINE", online=True,
                   feedback_valid=True, feedback_stale=False, feedback_age=0.01, requested_enable=False, fault=False,
                   error_code=0, error_text="", position=0.3, frame_active=True, direction=-1, zero_offset=-0.001)
    assert raw_p(mv) == pytest.approx(-0.001 - 0.3)
    mv.frame_active = False
    assert raw_p(mv) == pytest.approx(0.3)
    mv.position = None
    assert raw_p(mv) is None


def test_proposed_slot_fills_only_null_limits_and_marks_commissioning_fields():
    slot = {"slot_index": 1, "joint_name": "RR_hip", "motor_id": 1, "direction": None, "zero_offset": None,
            "min_position": None, "max_position": None, "max_velocity": 0.5, "max_torque": None, "max_kp": None,
            "max_kd": None, "enabled_in_config": False, "mapping_confirmed": False, "mit_p_max": 12.5}
    new = proposed_slot(slot, analyse(GOOD, first_sign=1, p_max=12.5))
    assert new["direction"] == 1 and new["zero_offset"] == pytest.approx(0.1)
    assert new["max_velocity"] == 0.5                                   # an operator value stays
    assert (new["max_torque"], new["max_kp"], new["max_kd"]) == (DEFAULTS["max_torque"], DEFAULTS["max_kp"],
                                                                DEFAULTS["max_kd"])
    assert new["enabled_in_config"] is True and new["mapping_confirmed"] is True
    assert slot["direction"] is None                                    # input not modified
    with pytest.raises(ValueError):
        proposed_slot(slot, analyse([], first_sign=1))


def test_apply_writes_one_slot_with_backup_and_validates(tmp_path):
    cfg = tmp_path / "motors.json"
    cfg.write_text(MOTORS.read_text(encoding="utf-8"), encoding="utf-8")
    before = json.loads(cfg.read_text(encoding="utf-8"))
    r = analyse(series("RR_thigh"), first_sign=1, p_max=12.5)
    old, new, backup = apply_slot(cfg, "RR_thigh", r)
    after = json.loads(cfg.read_text(encoding="utf-8"))
    assert backup.exists() and json.loads(backup.read_text(encoding="utf-8")) == before
    changed = [i for i, (a, b) in enumerate(zip(before, after)) if a != b]
    assert changed == [1] and after[1] == new and old == before[1]
    assert after[1]["direction"] == 1 and after[1]["enabled_in_config"] is True
    thigh = next(c for c in load_motor_configs(cfg) if c.joint_name == "RR_thigh")
    assert thigh.zero_offset == pytest.approx(0.5678, abs=0.002)
    assert not list(tmp_path.glob("*.tmp"))


def test_apply_refuses_invalid_result_and_unknown_joint_without_touching_the_file(tmp_path):
    cfg = tmp_path / "motors.json"
    cfg.write_text(MOTORS.read_text(encoding="utf-8"), encoding="utf-8")
    text = cfg.read_text(encoding="utf-8")
    with pytest.raises(ValueError):
        apply_slot(cfg, "RR_hip", analyse([], first_sign=1))
    with pytest.raises(ValueError):
        apply_slot(cfg, "NO_joint", analyse(GOOD, first_sign=1, p_max=12.5))
    # limits beyond the drive range of a slot: load_motor_configs rejects it, nothing is written
    wide = analyse(sweep((0, 0.0), (2, 3.5), (4, -3.5), (6, 0.1), (10, 0.1)), first_sign=1, p_max=None)
    with pytest.raises(ValueError):
        apply_slot(cfg, "RR_calf", wide)                               # limits +-3.45 > RR_calf mit_p_max 3.2
    assert cfg.read_text(encoding="utf-8") == text and not list(tmp_path.glob("*.bak-*"))


def test_a_gap_in_the_samples_refuses_the_sweep():
    # review 2026-10-05: feedback lost while the operator moved: the first move or the plateau may be wrong
    gap = [(t, p) for t, p in GOOD if not 2.5 < t < 4.5]
    r = analyse(gap, first_sign=1, p_max=12.5)
    assert not r.ok and any("中斷" in e for e in r.errors)


def test_apply_refuses_another_motor_or_a_changed_slot(tmp_path):
    cfg = tmp_path / "motors.json"
    cfg.write_text(MOTORS.read_text(encoding="utf-8"), encoding="utf-8")
    text = cfg.read_text(encoding="utf-8")
    r = analyse(series("RR_thigh"), first_sign=1, p_max=12.5)
    shown = json.loads(text)[1]
    with pytest.raises(ValueError, match="motor_id"):
        apply_slot(cfg, "RR_thigh", r, motor_id=7)
    with pytest.raises(ValueError, match="改過"):
        apply_slot(cfg, "RR_thigh", r, motor_id=2, expect_old={**shown, "max_velocity": 9.0})
    assert cfg.read_text(encoding="utf-8") == text
    apply_slot(cfg, "RR_thigh", r, motor_id=2, expect_old=shown)


def test_recorded_stand_zero_replaces_the_final_plateau():
    # no final plateau: the recorded stand-pose zero is used, the plateau error is skipped
    samples = sweep((0, 0.0), (2, 1.0), (4, -1.0), (6, 0.1))
    assert not analyse(samples, first_sign=1, p_max=12.5).ok
    r = analyse(samples, first_sign=1, p_max=12.5, zero_offset=0.1)
    assert r.ok and r.errors == [] and r.direction == 1
    assert r.zero_offset == 0.1 and r.plateau is None


def test_recorded_stand_zero_outside_the_swept_range_widens_the_limits():
    samples = sweep((0, 0.0), (2, 1.0), (4, -1.0), (6, 0.1))
    # inside STAND_ZERO_OUTSIDE_SWEEP_TOL_RAD (0.2) of the swept travel: widened; farther: refused (stale file zero)
    r = analyse(samples, first_sign=1, p_max=12.5, zero_offset=1.1)
    assert r.ok and r.zero_offset == 1.1 and r.max_position == 1.1 and r.min_position == pytest.approx(-0.99)
    r = analyse(samples, first_sign=1, p_max=12.5, zero_offset=-1.1)
    assert r.ok and r.min_position == -1.1 and r.max_position == pytest.approx(0.99)
    r = analyse(samples, first_sign=1, p_max=12.5, zero_offset=1.5)
    assert not r.ok and any("stand_zero.json" in e for e in r.errors), r.errors


def test_recorded_stand_zero_in_the_clamped_off_zone_near_p_max_is_refused():
    # travel up to +3.2 is clamped to 2.9 (0.3 rad inside p_max): a zero at 3.1 is not reachable as a limit
    samples = sweep((0, 0.0), (2, 1.0), (4, -1.0), (6, 3.2), (8, 3.2))
    r = analyse(samples, first_sign=1, p_max=3.2, zero_offset=3.1)
    assert not r.ok and any("站姿不在限位內" in e for e in r.errors), r.errors


def test_load_stand_zero(tmp_path):
    cfg = tmp_path / "motors.json"
    assert load_stand_zero(cfg) == {}                                   # no file: no recorded zero
    (tmp_path / "stand_zero.json").write_text(
        json.dumps({"source": "test", "joints": {"RR_hip": -0.0963, "RR_calf": 1.2}}), encoding="utf-8")
    assert load_stand_zero(cfg) == {"RR_hip": -0.0963, "RR_calf": 1.2}
    for bad in ("{not json", json.dumps({"source": "x"}), json.dumps({"joints": []}),
                json.dumps({"joints": {"RR_hip": math.nan}}), json.dumps({"joints": {"RR_hip": math.inf}}),
                json.dumps({"joints": {"RR_hip": True}}), json.dumps({"joints": {"RR_hip": "0.1"}})):
        (tmp_path / "stand_zero.json").write_text(bad, encoding="utf-8")
        with pytest.raises(ValueError):
            load_stand_zero(cfg)
