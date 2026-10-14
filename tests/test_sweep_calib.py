"""Offline maths of the three-capture calibration of one joint (can_control/hmi/sweep.py). No Qt, no ROS, no CAN.

The captures are synthesised from the URDF model: p = zero + direction * q at the two ends and at the stand pose,
and the 零位 angle typed in is q in degrees at the stand pose. The solver must return the direction and zero they
were built from.
"""

import json
import math
from pathlib import Path

import pytest

from can_control.hmi.sweep import SweepResult, apply_slot, capture_p, proposed_slot, raw_p, solve
from can_control.hmi.urdf_model import UrdfModel
from can_control.motor_model import load_motor_configs

MOTORS = Path(__file__).with_name("fixtures") / "motors_20261001.json"
LEGS = ("RR", "RL")                      # right and left leg (URDF: right is -X)
JOINTS = [f"{leg}_{kind}" for leg in LEGS for kind in ("hip", "thigh", "calf")]


@pytest.fixture(scope="module")
def model():
    return UrdfModel()


def synth(model, joint, d, z, q_plus=0.6, q_minus=-0.6, q_zero=0.1):
    """The captures a joint with direction ``d`` and raw zero ``z`` gives, as keyword arguments of solve(). The typed
    零位 angle is the URDF joint angle q_zero in degrees."""
    return dict(p_plus=z + d * q_plus, p_minus=z + d * q_minus, p_zero=z + d * q_zero,
                zero_angle_deg=math.degrees(q_zero))


@pytest.mark.parametrize("joint", JOINTS)
@pytest.mark.parametrize("d", [1, -1])
def test_zero_offset_is_p_zero_minus_direction_times_the_typed_radians(model, joint, d):
    # the 零位 angle is the URDF joint angle in degrees: zero_offset = p_zero - direction * radians(input)
    z, typed = 0.4, 20.0
    r = solve(joint, p_plus=z + d * 0.6, p_minus=z - d * 0.6, p_zero=z + 0.1, zero_angle_deg=typed, p_max=12.5,
              model=model)
    assert r.ok and r.direction == d, r.errors
    assert r.zero_offset == pytest.approx(z + 0.1 - d * math.radians(typed), abs=1e-4)


@pytest.mark.parametrize("joint", JOINTS)
@pytest.mark.parametrize("d", [1, -1])
def test_solver_returns_the_direction_and_zero_it_was_built_from(model, joint, d):
    z = 0.4
    r = solve(joint, **synth(model, joint, d, z), p_max=3.2, model=model)
    assert r.errors == [] and r.ok, r.errors
    assert r.direction == d                                  # "+" end = the end where p_plus is larger than p_minus
    assert r.zero_offset == pytest.approx(z, abs=1e-4)
    assert (r.min_position, r.max_position) == (pytest.approx(-0.2), pytest.approx(1.0))
    assert r.warnings == []


def test_travel_under_20_degrees_is_refused(model):
    kw = synth(model, "RR_thigh", 1, 0.4, q_plus=0.15, q_minus=-0.15)   # 0.3 rad = 17.2 deg
    r = solve("RR_thigh", **kw, p_max=12.5, model=model)
    assert not r.ok and any("小於 20°" in e for e in r.errors), r.errors


def test_a_reading_beyond_mit_p_max_is_refused(model):
    kw = synth(model, "RR_calf", 1, 0.4)
    kw["p_plus"] = 3.3
    r = solve("RR_calf", **kw, p_max=3.2, model=model)
    assert not r.ok and any("超出 ±mit_p_max" in e for e in r.errors), r.errors


def test_limits_are_inset_to_0_3_rad_inside_p_max_with_a_warning(model):
    kw = dict(p_plus=3.1, p_minus=0.0, p_zero=1.5, zero_angle_deg=math.degrees(0.2))
    r = solve("RR_thigh", **kw, p_max=3.2, model=model)
    assert r.ok and r.errors == []
    assert r.min_position == pytest.approx(0.0) and r.max_position == pytest.approx(2.9)
    assert r.zero_offset == pytest.approx(1.3, abs=1e-4)
    assert any("內縮到 2.9 rad" in w for w in r.warnings), r.warnings


def test_zero_outside_the_limits_is_a_warning_and_the_result_stays_ok(model):
    kw = dict(p_plus=1.0, p_minus=0.0, p_zero=0.5, zero_angle_deg=math.degrees(-0.8))
    r = solve("RR_thigh", **kw, p_max=3.2, model=model)
    assert r.ok and r.errors == [], r.errors               # zero_offset 1.3 > max 1.0
    assert r.zero_offset == pytest.approx(1.3, abs=1e-4)
    assert any("不在限位內" in w for w in r.warnings), r.warnings


def test_a_zero_reading_outside_the_urdf_joint_limits_is_a_warning(model):
    kw = synth(model, "RR_thigh", 1, 0.4)
    kw["zero_angle_deg"] = 60.0                           # q = 60 deg; URDF RR_thigh upper limit is 45 deg (0.7854 rad)
    r = solve("RR_thigh", **kw, p_max=12.5, model=model)
    assert r.ok and r.errors == [], r.errors               # a warning only, never a refusal
    assert any("URDF" in w for w in r.warnings), r.warnings


@pytest.mark.parametrize("missing", ["p_plus", "p_minus", "p_zero", "zero_angle_deg"])
def test_a_missing_capture_is_not_ok(model, missing):
    kw = {**synth(model, "RR_hip", 1, 0.4), missing: None}
    r = solve("RR_hip", **kw, p_max=12.5, model=model)
    assert not r.ok and any("還缺" in e for e in r.errors), r.errors


def test_capture_is_the_median_of_the_last_half_second_only():
    samples = [(9.0, 5.0), (9.7, 0.100), (9.8, 0.103), (9.9, 0.101), (10.0, 0.102)]   # 9.0 is older than 0.5 s
    p, why = capture_p(samples, now=10.0)
    assert why is None and p == pytest.approx(0.1015)       # median of 0.100 0.101 0.102 0.103


def test_capture_refuses_fewer_than_three_samples():
    p, why = capture_p([(9.9, 0.1), (10.0, 0.1)], now=10.0)
    assert p is None and "樣本不足" in why


def test_capture_refuses_a_moving_joint():
    samples = [(9.6, 0.0), (9.7, 0.0), (9.8, 0.0), (9.9, 0.0), (10.0, 0.02)]   # spread 0.02 rad = 1.1 deg
    p, why = capture_p(samples, now=10.0)
    assert p is None and "還在動" in why


def test_capture_accepts_a_spread_within_the_old_plateau_tolerance():
    from can_control.hmi.sweep import PLATEAU_SPREAD_RAD
    assert PLATEAU_SPREAD_RAD == pytest.approx(math.radians(0.5))
    samples = [(9.6, 0.0), (9.7, 0.0), (9.8, 0.0), (9.9, 0.0), (10.0, PLATEAU_SPREAD_RAD * 0.99)]
    p, why = capture_p(samples, now=10.0)
    assert why is None and p is not None


def test_apply_writes_one_slot_with_backup_and_validates(model, tmp_path):
    cfg = tmp_path / "motors.json"
    cfg.write_text(MOTORS.read_text(encoding="utf-8"), encoding="utf-8")
    before = json.loads(cfg.read_text(encoding="utf-8"))
    r = solve("RR_thigh", **synth(model, "RR_thigh", 1, 0.5678), p_max=12.5, model=model)
    old, new, backup = apply_slot(cfg, "RR_thigh", r)
    after = json.loads(cfg.read_text(encoding="utf-8"))
    assert backup.exists() and json.loads(backup.read_text(encoding="utf-8")) == before
    changed = [i for i, (a, b) in enumerate(zip(before, after)) if a != b]
    assert changed == [1] and after[1] == new and old == before[1]
    assert after[1]["direction"] == 1 and after[1]["enabled_in_config"] is True
    thigh = next(c for c in load_motor_configs(cfg) if c.joint_name == "RR_thigh")
    assert thigh.zero_offset == pytest.approx(0.5678, abs=1e-4)
    assert not list(tmp_path.glob("*.tmp"))


def test_apply_refuses_invalid_result_and_unknown_joint_without_touching_the_file(model, tmp_path):
    cfg = tmp_path / "motors.json"
    cfg.write_text(MOTORS.read_text(encoding="utf-8"), encoding="utf-8")
    text = cfg.read_text(encoding="utf-8")
    with pytest.raises(ValueError):
        apply_slot(cfg, "RR_hip", SweepResult())
    r = solve("RR_hip", **synth(model, "RR_hip", 1, 0.4), p_max=12.5, model=model)
    with pytest.raises(ValueError):
        apply_slot(cfg, "NO_joint", r)
    assert cfg.read_text(encoding="utf-8") == text and not list(tmp_path.glob("*.bak-*"))


def test_apply_refuses_another_motor_or_a_changed_slot(model, tmp_path):
    cfg = tmp_path / "motors.json"
    cfg.write_text(MOTORS.read_text(encoding="utf-8"), encoding="utf-8")
    text = cfg.read_text(encoding="utf-8")
    r = solve("RR_thigh", **synth(model, "RR_thigh", 1, 0.5678), p_max=12.5, model=model)
    shown = json.loads(text)[1]
    with pytest.raises(ValueError, match="motor_id"):
        apply_slot(cfg, "RR_thigh", r, motor_id=7)
    with pytest.raises(ValueError, match="改過"):
        apply_slot(cfg, "RR_thigh", r, motor_id=2, expect_old={**shown, "max_velocity": 9.0})
    assert cfg.read_text(encoding="utf-8") == text
    apply_slot(cfg, "RR_thigh", r, motor_id=2, expect_old=shown)


def test_proposed_slot_fills_only_null_limits_and_marks_commissioning_fields(model):
    from can_control.hmi.sweep import DEFAULTS
    slot = {"slot_index": 1, "joint_name": "RR_hip", "motor_id": 1, "direction": None, "zero_offset": None,
            "min_position": None, "max_position": None, "max_velocity": 0.5, "max_torque": None, "max_kp": None,
            "max_kd": None, "enabled_in_config": False, "mapping_confirmed": False, "mit_p_max": 12.5}
    r = solve("RR_hip", **synth(model, "RR_hip", 1, 0.1), p_max=12.5, model=model)
    new = proposed_slot(slot, r)
    assert new["direction"] == 1 and new["zero_offset"] == pytest.approx(0.1, abs=1e-4)
    assert new["max_velocity"] == 0.5                                   # an operator value stays
    assert (new["max_torque"], new["max_kp"], new["max_kd"]) == (DEFAULTS["max_torque"], DEFAULTS["max_kp"],
                                                                DEFAULTS["max_kd"])
    assert new["enabled_in_config"] is True and new["mapping_confirmed"] is True
    assert slot["direction"] is None                                    # input not modified
    with pytest.raises(ValueError):
        proposed_slot(slot, SweepResult())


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
