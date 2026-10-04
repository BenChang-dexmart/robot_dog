"""Offline: bench calibration against the URDF zero pose and the candidate config built from it (mock/offline).

No CAN, no ROS. The numbers are synthetic; they check the arithmetic and the fail-closed rules, not any real leg.
"""

from __future__ import annotations

import json
import math
from dataclasses import replace

import pytest

from can_control.hmi.calibrate import CalibrationSession, format_report
from can_control.hmi.model import MotorView
from can_control.leg_candidate import CandidateError, build_candidate
from can_control.motor_model import MotorConfig, default_motor_configs, validate_motor_configs

JOINTS = ("RR_hip", "RR_thigh", "RR_calf")
REF0 = {n: 0.0 for n in JOINTS}   # reference pose = q 0: the old zero-pose numbers stay valid
PROPOSAL = {"legs": {"RR": {"joints": {
    "RR_hip": {"stand_q_rad": 0.0, "urdf_limit_rad": [-1.5708, 1.5708], "proposed_q_limit_rad": [-1.0, 1.2]},
    "RR_thigh": {"stand_q_rad": 0.0, "urdf_limit_rad": [-1.5708, 0.7854], "proposed_q_limit_rad": [-0.6, 0.5]},
    "RR_calf": {"stand_q_rad": 0.0, "urdf_limit_rad": [-1.0821, 1.0821], "proposed_q_limit_rad": [-0.9, 0.9]},
}}}}


def view(position, *, fresh=True, frame=False) -> MotorView:
    return MotorView(slot_index=1, joint_name="x", motor_id=1, enabled_in_config=False, state="ONLINE", online=fresh,
                     feedback_valid=fresh, feedback_stale=not fresh, feedback_age=0.01, requested_enable=False,
                     fault=False, error_code=0, error_text="", position=position if fresh else None,
                     frame_active=frame)


def views(**p):
    return {n: view(v) for n, v in p.items()}


def session(direction=None, backend="SOCKETCAN"):
    return CalibrationSession(JOINTS, direction, backend=backend, interface="can0")


def sweep(s, name, lo, hi, others):
    for p in (lo, hi):
        s.observe({**others, name: view(p)})


def test_zero_is_captured_only_for_fresh_joints_without_an_active_frame():
    s = session()
    done = s.capture_reference({"RR_hip": view(0.5), "RR_thigh": view(0.5, fresh=False), "RR_calf": view(0.5, frame=True)}, REF0)
    assert done == {"RR_hip": True, "RR_thigh": False, "RR_calf": False}
    assert s.joints["RR_hip"].ref_p == 0.5 and s.joints["RR_thigh"].ref_p is None
    assert s.joints["RR_calf"].skipped_frame_active


def test_direction_is_measured_from_the_positive_move_and_a_small_move_is_refused():
    s = session({"RR_hip": -1})
    s.capture_reference(views(RR_hip=0.2), REF0)
    assert s.joints["RR_hip"].direction_source == "DERIVED_UNVERIFIED"
    assert s.capture_positive("RR_hip", views(RR_hip=0.21)) == "TOO_SMALL"
    assert s.joints["RR_hip"].direction_source == "DERIVED_UNVERIFIED"
    assert s.capture_positive("RR_hip", views(RR_hip=0.6)) == "OK"
    assert (s.joints["RR_hip"].direction, s.joints["RR_hip"].direction_source) == (1, "MEASURED")
    assert s.capture_positive("RR_calf", views(RR_calf=1.0)) == "NO_REFERENCE"
    assert s.capture_positive("RR_thigh", {"RR_thigh": view(1.0, fresh=False)}) == "NO_REFERENCE"


def test_observe_keeps_the_raw_min_and_max_and_ignores_stale_or_framed_joints():
    s = session()
    s.observe(views(RR_hip=0.3))
    s.observe(views(RR_hip=-0.4))
    s.observe({"RR_hip": view(5.0, fresh=False), "RR_thigh": view(9.0, frame=True)})
    assert (s.joints["RR_hip"].p_min, s.joints["RR_hip"].p_max) == (-0.4, 0.3)
    assert s.joints["RR_thigh"].p_min is None


def full_session(direction=-1, zero=0.1, span=(-1.4, 1.3)):
    s = session()
    s.capture_reference({n: view(zero) for n in JOINTS}, REF0)
    for n in JOINTS:
        s.joints[n].direction, s.joints[n].direction_source = direction, "MEASURED"
        s.observe({n: view(zero + span[0])})
        s.observe({n: view(zero + span[1])})
    return s


def test_report_converts_the_travel_to_q_and_intersects_with_the_proposal():
    s = full_session(direction=-1)
    r = s.report(PROPOSAL["legs"]["RR"]["joints"], margin_deg=5)["joints"]["RR_hip"]
    # q = -(p - 0.1); p travel [-1.3, 1.4] -> q [1.4, -1.3], ordered low/high
    assert r["observed_q_rad"] == [-1.3, 1.4]
    margin = math.radians(5)
    lo, hi = r["effective_q_limit_rad"]
    assert lo == pytest.approx(max(-1.0, r["observed_q_rad"][0] + margin), abs=1e-4)
    assert hi == pytest.approx(min(1.2, r["observed_q_rad"][1] - margin), abs=1e-4)
    assert r["flags"] == []


def test_report_flags_a_mechanical_stop_inside_the_simulated_limit():
    s = full_session(direction=1, span=(-0.3, 0.3))
    r = s.report(PROPOSAL["legs"]["RR"]["joints"], margin_deg=5)["joints"]["RR_calf"]
    assert "OBSERVED_TRAVEL_INSIDE_PROPOSAL" in r["flags"]
    lo, hi = r["effective_q_limit_rad"]
    assert lo == pytest.approx(-0.3 + math.radians(5), abs=1e-4) and hi == pytest.approx(0.3 - math.radians(5), abs=1e-4)


def test_report_never_fabricates_a_limit_from_missing_data():
    s = session({"RR_hip": 1})
    s.capture_reference(views(RR_hip=0.0), REF0)
    r = s.report(PROPOSAL["legs"]["RR"]["joints"])["joints"]
    assert r["RR_hip"]["effective_q_limit_rad"] is None and "NO_TRAVEL" in r["RR_hip"]["flags"]
    assert "DIRECTION_NOT_MEASURED" in r["RR_hip"]["flags"]
    assert {"NO_REFERENCE", "NO_DIRECTION", "NO_TRAVEL"} <= set(r["RR_thigh"]["flags"])
    assert "RR_thigh" in format_report(s.report(PROPOSAL["legs"]["RR"]["joints"]))


def test_a_short_sweep_is_flagged():
    s = full_session(span=(-0.05, 0.05))
    assert "SHORT_TRAVEL" in s.report(PROPOSAL["legs"]["RR"]["joints"])["joints"]["RR_hip"]["flags"]


def test_session_round_trips_through_json():
    s = full_session()
    again = CalibrationSession.from_dict(json.loads(s.dumps()))
    assert again.joints == s.joints
    with pytest.raises(ValueError):
        CalibrationSession.from_dict({"schema": 1, "joints": {}})


def base_configs():
    cfgs = {c.slot_index: c for c in default_motor_configs()}
    for slot, name, mid in ((1, "RR_hip", 1), (2, "RR_thigh", 2), (3, "RR_calf", 3), (6, "FR_calf", 6)):
        cfgs[slot] = MotorConfig(slot_index=slot, joint_name=name, motor_id=mid, mit_p_max=12.5, mit_v_max=65.0, mit_t_max=18.0)
    cfgs[6] = MotorConfig(slot_index=6, joint_name="FR_calf", motor_id=6, min_position=-1.02, max_position=0.29,
                          max_velocity=1.0, max_torque=3.0, max_kp=20.0, max_kd=2.0, enabled_in_config=True,
                          mapping_confirmed=True, mit_p_max=3.2, mit_v_max=65.0, mit_t_max=60.0)
    return validate_motor_configs(cfgs.values())


def test_candidate_raw_limits_follow_zero_and_direction_and_stay_disabled_by_default():
    base = base_configs()
    out, notes = build_candidate(base, full_session(direction=-1, zero=0.1), PROPOSAL, "RR")
    hip = next(c for c in out if c.joint_name == "RR_hip")
    assert hip.direction == -1 and hip.zero_offset == 0.1
    lo, hi = notes["joints"]["RR_hip"]["q_limit_rad"]
    assert hip.min_position == pytest.approx(0.1 - hi, abs=1e-4) and hip.max_position == pytest.approx(0.1 - lo, abs=1e-4)
    assert not hip.enabled_in_config and not hip.mapping_confirmed
    assert (hip.max_velocity, hip.max_torque, hip.max_kp, hip.max_kd) == (1.0, 3.0, 20.0, 2.0)
    assert all("PROPOSAL" in v for v in notes["joints"]["RR_hip"]["limit_fields"].values())
    assert notes["warning"]
    assert out[5] == replace(base[5], enabled_in_config=False)   # slot 6 is a value donor only: never enabled by a candidate
    assert notes["other_slots_disabled"] == [6]               # slot_index 6 = FR_calf
    assert all(out[i] == base[i] for i in range(12) if i not in (0, 1, 2, 5))
    assert [c for c in out if c.slot_index > 3 and c.slot_index != 6] == [c for c in base if c.slot_index > 3 and c.slot_index != 6]


ALL_RR = ("RR_hip", "RR_thigh", "RR_calf")


def test_candidate_enable_is_per_joint_and_needs_confirmation_of_copied_limits():
    sess = full_session(span=(-0.7, 0.7))
    with pytest.raises(CandidateError, match="copied from another slot"):
        build_candidate(base_configs(), sess, PROPOSAL, "RR", mapping_confirmed=True, enable=["RR_calf"])
    out, notes = build_candidate(base_configs(), sess, PROPOSAL, "RR", mapping_confirmed=True, enable=["RR_calf"],
                                 confirm_copied_limits=True)
    assert not notes["joints"]["RR_hip"]["copied_limits_confirmed"]      # only the named joint was confirmed by the flag
    on = {c.joint_name for c in out if c.enabled_in_config and c.joint_name in ALL_RR}
    assert on == {"RR_calf"}                                    # the other two joints of the leg stay disabled
    assert all(c.mapping_confirmed for c in out if c.joint_name in ALL_RR)
    assert notes["joints"]["RR_calf"]["enabled_by_operator_flag"] and not notes["joints"]["RR_hip"]["enabled_by_operator_flag"]
    assert "max_torque" in notes["joints"]["RR_calf"]["copied_limit_fields"]
    assert notes["joints"]["RR_calf"]["copied_limits_confirmed"]
    out, _ = build_candidate(base_configs(), sess, PROPOSAL, "RR", mapping_confirmed=True, enable=ALL_RR,
                             confirm_copied_limits=True)
    assert all(c.enabled_in_config for c in out if c.joint_name in ALL_RR)


def test_candidate_enable_needs_mapping_confirmed():
    with pytest.raises(CandidateError, match="--mapping-confirmed"):
        build_candidate(base_configs(), full_session(span=(-0.7, 0.7)), PROPOSAL, "RR", enable=["RR_calf"],
                        confirm_copied_limits=True)


def test_candidate_enable_refuses_unknown_names_and_a_bare_string():
    sess = full_session(span=(-0.7, 0.7))
    for bad in (["RR_typo"], ["FR_calf"], ["RL_hip"]):
        with pytest.raises(CandidateError, match="not in the RR session"):
            build_candidate(base_configs(), sess, PROPOSAL, "RR", mapping_confirmed=True, enable=bad, confirm_copied_limits=True)
    for bad in ("RR_calf", None, True, 5):                      # a str would otherwise become a set of characters
        with pytest.raises(CandidateError, match="list of joint names"):
            build_candidate(base_configs(), sess, PROPOSAL, "RR", mapping_confirmed=True, enable=bad, confirm_copied_limits=True)


def test_candidate_enable_of_an_unverified_joint_is_refused():
    s = session({n: 1 for n in JOINTS})
    s.capture_reference({n: view(0.0) for n in JOINTS}, REF0)
    with pytest.raises(CandidateError, match="LIMITS_FROM_SIMULATION_ONLY"):
        build_candidate(base_configs(), s, PROPOSAL, "RR", allow_sim_only=True, mapping_confirmed=True, enable=["RR_hip"],
                        confirm_copied_limits=True)


def test_candidate_refuses_non_finite_proposal_numbers():
    import copy
    for key, value in (("stand_q_rad", float("nan")), ("stand_q_rad", float("inf"))):
        prop = copy.deepcopy(PROPOSAL)
        prop["legs"]["RR"]["joints"]["RR_hip"][key] = value
        with pytest.raises(CandidateError, match="finite"):
            build_candidate(base_configs(), full_session(span=(-0.7, 0.7)), prop, "RR")
    s = session({n: 1 for n in JOINTS})
    s.capture_reference({n: view(0.0) for n in JOINTS}, REF0)
    for limit in ([float("nan"), 0.5], [-0.5, float("inf")], [-0.5]):
        prop = copy.deepcopy(PROPOSAL)
        prop["legs"]["RR"]["joints"]["RR_hip"]["proposed_q_limit_rad"] = limit
        with pytest.raises(CandidateError, match="finite"):
            build_candidate(base_configs(), s, prop, "RR", allow_sim_only=True)


def test_candidate_cli_enable_takes_joint_names(tmp_path):
    from can_control.leg_candidate import main
    from can_control.motor_model import load_motor_configs, save_motor_configs
    cal = tmp_path / "cal.json"
    cal.write_text(full_session(span=(-0.7, 0.7)).dumps(), encoding="utf-8")
    prop = tmp_path / "prop.json"
    prop.write_text(json.dumps(PROPOSAL), encoding="utf-8")
    base = tmp_path / "motors.json"
    save_motor_configs(base, base_configs())
    common = ["--leg", "RR", "--calibration", str(cal), "--proposal", str(prop), "--base", str(base), "--mapping-confirmed"]
    with pytest.raises(SystemExit, match="copied from another slot"):
        main(common + ["--out", str(tmp_path / "a.json"), "--enable", "RR_calf"])
    assert main(common + ["--out", str(tmp_path / "b.json"), "--enable", "RR_calf", "--confirm-copied-limits"]) == 0
    on = {c.joint_name for c in load_motor_configs(tmp_path / "b.json") if c.enabled_in_config}
    assert on == {"RR_calf"}                                    # slot 6 (FR_calf) is written disabled in every candidate


def test_candidate_refuses_missing_zero_or_direction_and_unswept_limits():
    s = full_session()
    s.joints["RR_thigh"].ref_p = None
    with pytest.raises(CandidateError):
        build_candidate(base_configs(), s, PROPOSAL, "RR")
    s = session({n: 1 for n in JOINTS})
    s.capture_reference({n: view(0.0) for n in JOINTS}, REF0)
    with pytest.raises(CandidateError):
        build_candidate(base_configs(), s, PROPOSAL, "RR")      # direction only DERIVED, travel never swept
    out, notes = build_candidate(base_configs(), s, PROPOSAL, "RR", allow_sim_only=True)
    assert "NOT swept" in notes["joints"]["RR_hip"]["limit_source"]
    assert "LIMITS_FROM_SIMULATION_ONLY" in notes["joints"]["RR_hip"]["unverified"]
    assert not any(c.enabled_in_config or c.mapping_confirmed for c in out if c.joint_name.startswith("RR_"))
    with pytest.raises(CandidateError):
        build_candidate(base_configs(), full_session(), PROPOSAL, "RL")


def test_candidate_cli_never_writes_motors_json(tmp_path):
    from can_control.leg_candidate import main
    cal = tmp_path / "cal.json"
    cal.write_text(full_session().dumps(), encoding="utf-8")
    prop = tmp_path / "prop.json"
    prop.write_text(json.dumps(PROPOSAL), encoding="utf-8")
    base = tmp_path / "motors.json"
    from can_control.motor_model import save_motor_configs
    save_motor_configs(base, base_configs())
    with pytest.raises(SystemExit):
        main(["--leg", "RR", "--calibration", str(cal), "--proposal", str(prop), "--base", str(base), "--out", str(base)])
    out = tmp_path / "cand.json"
    assert main(["--leg", "RR", "--calibration", str(cal), "--proposal", str(prop), "--base", str(base), "--out", str(out)]) == 0
    assert out.exists() and out.with_suffix(".notes.json").exists()


def test_candidate_refuses_a_mock_or_unlabelled_session():
    for backend in ("MOCK", None):
        s = full_session()
        s.backend = backend
        with pytest.raises(CandidateError, match="backend"):
            build_candidate(base_configs(), s, PROPOSAL, "RR")


def test_session_keeps_backend_and_interface_through_json():
    again = CalibrationSession.from_dict(json.loads(full_session().dumps()))
    assert (again.backend, again.interface) == ("SOCKETCAN", "can0")


@pytest.mark.parametrize("flag", ["measured", "swept", "sim_only"])
def test_enable_and_mapping_confirmed_are_refused_for_unverified_joints(flag):
    s = full_session(span=(-0.7, 0.7))
    kwargs = {"mapping_confirmed": True, "enable": ALL_RR, "confirm_copied_limits": True}
    if flag == "measured":
        s.joints["RR_thigh"].direction_source = "DERIVED_UNVERIFIED"
    elif flag == "swept":
        s.joints["RR_calf"].p_max = s.joints["RR_calf"].p_min + 0.05          # SHORT_TRAVEL
    else:
        s = session({n: 1 for n in JOINTS})
        s.capture_reference({n: view(0.0) for n in JOINTS}, REF0)
        kwargs["allow_sim_only"] = True
    with pytest.raises(CandidateError, match="refused|no usable"):
        build_candidate(base_configs(), s, PROPOSAL, "RR", **kwargs)
    if flag != "swept":                      # a short sweep leaves no usable limit at all: refused even when disabled
        build_candidate(base_configs(), s, PROPOSAL, "RR", **{k: v for k, v in kwargs.items() if k == "allow_sim_only"})
    if flag == "measured":                   # --mapping-confirmed is leg-wide: one unmeasured joint blocks enabling any joint
        with pytest.raises(CandidateError, match="RR_thigh"):
            build_candidate(base_configs(), s, PROPOSAL, "RR", mapping_confirmed=True, enable=["RR_hip"], confirm_copied_limits=True)


def test_candidate_errors_are_candidate_errors_not_tracebacks():
    with pytest.raises(CandidateError):
        build_candidate(base_configs(), full_session(), {"legs": {}}, "RR")
    with pytest.raises(CandidateError):
        build_candidate(base_configs(), full_session(zero=20.0), PROPOSAL, "RR")   # raw limit outside the drive range


def test_limit_fields_are_labelled_per_field():
    base = base_configs()
    cfg = next(c for c in base if c.joint_name == "RR_hip")
    from dataclasses import replace as dc_replace
    idx = [i for i, c in enumerate(base) if c is cfg][0]
    base[idx] = dc_replace(cfg, max_velocity=0.5)
    _, notes = build_candidate(base, full_session(), PROPOSAL, "RR")
    fields = notes["joints"]["RR_hip"]["limit_fields"]
    assert fields["max_velocity"] == "kept from the config" and "PROPOSAL" in fields["max_torque"]


def test_recapturing_zero_drops_the_zero_of_a_joint_that_cannot_be_captured_now():
    s = session()
    s.capture_reference(views(RR_hip=0.1, RR_thigh=0.2, RR_calf=0.3), REF0)
    s.capture_reference({"RR_hip": view(0.5), "RR_thigh": view(0.2, fresh=False), "RR_calf": view(0.3)}, REF0)
    assert (s.joints["RR_hip"].ref_p, s.joints["RR_thigh"].ref_p, s.joints["RR_calf"].ref_p) == (0.5, None, 0.3)


def test_frame_active_skip_follows_the_latest_status_and_direction_capture_notes_it():
    s = session()
    s.capture_reference({"RR_hip": view(0.1, frame=True)}, REF0)
    assert s.joints["RR_hip"].skipped_frame_active
    s.capture_reference({"RR_hip": view(0.1)}, REF0)
    assert not s.joints["RR_hip"].skipped_frame_active
    s.capture_positive("RR_hip", {"RR_hip": view(0.4, frame=True)})
    assert s.joints["RR_hip"].skipped_frame_active


def test_report_has_an_effective_limit_key_even_without_a_proposal_and_saved_category_follows_the_backend():
    s = full_session()
    assert s.report({})["joints"]["RR_hip"]["effective_q_limit_rad"] is None
    assert "BENCH" in s.to_dict()["category"]
    s.backend = "MOCK"
    assert "NOT a bench measurement" in s.to_dict()["category"]


def test_candidate_cli_refuses_to_overwrite_and_non_ros_gui_files(tmp_path):
    from can_control.leg_candidate import main
    from can_control.motor_model import save_motor_configs
    prop = tmp_path / "prop.json"
    prop.write_text(json.dumps(PROPOSAL), encoding="utf-8")
    base = tmp_path / "base.json"
    save_motor_configs(base, base_configs())
    cal = tmp_path / "cal.json"
    cal.write_text(full_session().dumps(), encoding="utf-8")
    out = tmp_path / "cand.json"
    args = ["--leg", "RR", "--calibration", str(cal), "--proposal", str(prop), "--base", str(base), "--out", str(out)]
    assert main(args) == 0
    with pytest.raises(SystemExit, match="already exists"):
        main(args)
    data = json.loads(full_session().dumps())
    data["gui_source"] = "MOCK"
    cal.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(SystemExit, match="MOCK"):
        main(args[:-1] + [str(tmp_path / "cand2.json")])


# ---- the reference pose is a stand pose, not q = 0 ------------------------------------------------------------------
STAND = {"RR_hip": 0.0, "RR_thigh": math.radians(-75), "RR_calf": math.radians(20)}
STAND_PROPOSAL = {"legs": {"RR": {"joints": {
    "RR_hip": {"stand_q_rad": STAND["RR_hip"], "urdf_limit_rad": [-1.5708, 1.5708], "proposed_q_limit_rad": [-1.0, 1.0]},
    "RR_thigh": {"stand_q_rad": STAND["RR_thigh"], "urdf_limit_rad": [-1.5708, 0.7854], "proposed_q_limit_rad": [-1.4, 0.5]},
    "RR_calf": {"stand_q_rad": STAND["RR_calf"], "urdf_limit_rad": [-1.0821, 1.0821], "proposed_q_limit_rad": [-0.3, 1.0]},
}}}}


def stand_session(direction=1, ref=2.0, span=(-0.3, 0.9)):
    s = session()
    s.capture_reference({n: view(ref) for n in JOINTS}, STAND)
    for n in JOINTS:
        s.joints[n].direction, s.joints[n].direction_source = direction, "MEASURED"
        s.observe({n: view(ref + span[0])})
        s.observe({n: view(ref + span[1])})
    return s


@pytest.mark.parametrize("direction", [1, -1])
def test_zero_offset_comes_from_the_stand_angle_and_the_direction(direction):
    s = stand_session(direction)
    c = s.joints["RR_thigh"]
    assert c.ref_q == pytest.approx(STAND["RR_thigh"])
    assert c.zero_offset == pytest.approx(2.0 - direction * STAND["RR_thigh"])
    assert c.zero_offset + direction * c.ref_q == pytest.approx(2.0)      # the stand pose maps back to the captured p
    s.joints["RR_thigh"].direction = None
    assert s.joints["RR_thigh"].zero_offset is None                        # no direction, no zero offset


def test_observed_q_is_measured_from_the_stand_angle():
    r = stand_session(1).report(STAND_PROPOSAL["legs"]["RR"]["joints"], margin_deg=5)["joints"]["RR_thigh"]
    assert r["observed_q_rad"] == [round(STAND["RR_thigh"] - 0.3, 4), round(STAND["RR_thigh"] + 0.9, 4)]
    assert r["zero_offset"] == pytest.approx(2.0 + 1.309, abs=1e-3)
    lo, hi = r["effective_q_limit_rad"]
    assert lo < STAND["RR_thigh"] < hi and "EFFECTIVE_LIMIT_EXCLUDES_REFERENCE" not in r["flags"]


def test_effective_limit_that_misses_the_stand_pose_is_flagged_and_refused():
    s = session()
    s.capture_reference({n: view(2.0) for n in JOINTS}, STAND)
    for n in JOINTS:
        s.joints[n].direction, s.joints[n].direction_source = 1, "MEASURED"
        s.observe({n: view(3.2)})
        s.observe({n: view(3.8)})                                         # sweep never reached the stand p (2.0)
    r = s.report(STAND_PROPOSAL["legs"]["RR"]["joints"])["joints"]["RR_thigh"]
    assert "EFFECTIVE_LIMIT_EXCLUDES_REFERENCE" in r["flags"] and r["effective_q_limit_rad"] is None
    with pytest.raises(CandidateError):
        build_candidate(base_configs(), s, STAND_PROPOSAL, "RR")


@pytest.mark.parametrize("direction", [1, -1])
def test_candidate_raw_limits_use_the_stand_derived_zero_offset_and_contain_the_captured_p(direction):
    out, notes = build_candidate(base_configs(), stand_session(direction), STAND_PROPOSAL, "RR")
    thigh = next(c for c in out if c.joint_name == "RR_thigh")
    assert thigh.zero_offset == pytest.approx(2.0 - direction * STAND["RR_thigh"], abs=1e-5)
    assert thigh.min_position < 2.0 < thigh.max_position                  # the raw p of the stand pose is inside
    lo, hi = notes["joints"]["RR_thigh"]["q_limit_rad"]
    edges = sorted((thigh.zero_offset + direction * lo, thigh.zero_offset + direction * hi))
    assert thigh.min_position == pytest.approx(edges[0], abs=1e-4) and thigh.max_position == pytest.approx(edges[1], abs=1e-4)
    assert notes["joints"]["RR_thigh"]["ref_p"] == 2.0 and notes["joints"]["RR_thigh"]["ref_q_rad"] == pytest.approx(STAND["RR_thigh"])


def test_reference_survives_json_and_a_joint_without_a_stand_angle_is_not_captured():
    again = CalibrationSession.from_dict(json.loads(stand_session(1).dumps()))
    assert again.joints["RR_calf"].ref_q == pytest.approx(STAND["RR_calf"]) and again.joints["RR_calf"].ref_p == 2.0
    s = session()
    done = s.capture_reference({n: view(1.0) for n in JOINTS}, {"RR_hip": 0.0})
    assert done == {"RR_hip": True, "RR_thigh": False, "RR_calf": False}
    assert s.joints["RR_thigh"].ref_p is None


def test_candidate_refuses_a_session_whose_stand_angle_differs_from_the_proposal():
    other = json.loads(json.dumps(STAND_PROPOSAL))
    other["legs"]["RR"]["joints"]["RR_thigh"]["stand_q_rad"] = 0.0          # regenerated with another stand pose
    with pytest.raises(CandidateError, match="stand angle"):
        build_candidate(base_configs(), stand_session(1), other, "RR")


def test_sim_only_candidate_refuses_a_proposed_limit_that_misses_the_stand_pose():
    s = session({n: 1 for n in JOINTS})
    s.capture_reference({n: view(2.0) for n in JOINTS}, STAND)
    narrow = json.loads(json.dumps(STAND_PROPOSAL))
    narrow["legs"]["RR"]["joints"]["RR_thigh"]["proposed_q_limit_rad"] = [-0.5, 0.5]    # excludes -1.309
    with pytest.raises(CandidateError, match="stand pose"):
        build_candidate(base_configs(), s, narrow, "RR", allow_sim_only=True)


# ---- review follow-up 2026-10-04 -------------------------------------------------------------------------------------
@pytest.mark.parametrize("interface", ["vcan0", "vxcan1", "VCAN9"])
def test_virtual_can_is_never_bench_data(interface):
    s = full_session()
    s.interface = interface
    assert "NOT a bench measurement" in s.to_dict()["category"]
    with pytest.raises(CandidateError, match="vcan"):
        build_candidate(base_configs(), s, PROPOSAL, "RR")
    with pytest.raises(CandidateError, match="vcan"):
        build_candidate(base_configs(), s, PROPOSAL, "RR", enable=ALL_RR, mapping_confirmed=True, confirm_copied_limits=True)


@pytest.mark.parametrize("interface", ["rear=vcan0", "front=can0,rear=vcan1", "front=vcan0,rear=can1", "front=can0,rear=", "", None])
def test_multibus_or_empty_interface_with_a_virtual_or_missing_bus_is_not_bench_data(interface):
    s = full_session(span=(-0.7, 0.7))             # otherwise the only refusal could be a travel flag, not the source
    s.interface = interface
    assert "NOT a bench measurement" in s.to_dict()["category"]
    with pytest.raises(CandidateError, match="not real SOCKETCAN"):
        build_candidate(base_configs(), s, PROPOSAL, "RR", enable=ALL_RR, mapping_confirmed=True, confirm_copied_limits=True)


def test_multibus_with_only_real_buses_is_bench_data():
    s = full_session()
    s.interface = "front=can0,rear=slcan1"
    assert "BENCH" in s.to_dict()["category"]


def test_slcan_is_a_physical_adapter_and_stays_bench_data():
    s = full_session()
    s.interface = "slcan0"
    assert "BENCH" in s.to_dict()["category"]
    build_candidate(base_configs(), s, PROPOSAL, "RR")


def test_a_change_of_interface_alone_resets_the_session():
    s = full_session()
    assert s.stamp("SOCKETCAN", "can0") is False and s.has_data()
    assert s.stamp("SOCKETCAN", "vcan0") is True          # same backend, other interface
    assert not s.has_data() and s.interface == "vcan0"


@pytest.mark.parametrize("field", ["p_min", "p_max", "ref_p", "ref_q"])
@pytest.mark.parametrize("bad", [float("nan"), float("inf"), "x"])
def test_from_dict_refuses_non_finite_numbers(field, bad):
    data = json.loads(full_session().dumps())
    data["joints"]["RR_hip"][field] = bad
    with pytest.raises(ValueError):
        CalibrationSession.from_dict(data)


def test_nan_travel_file_never_becomes_an_enabled_candidate(tmp_path):
    from can_control.leg_candidate import main
    from can_control.motor_model import save_motor_configs
    data = json.loads(full_session().dumps())
    for n in JOINTS:
        data["joints"][n]["p_min"] = data["joints"][n]["p_max"] = float("nan")
    cal, prop, base = tmp_path / "cal.json", tmp_path / "prop.json", tmp_path / "base.json"
    cal.write_text(json.dumps(data), encoding="utf-8")          # json.dumps writes the NaN literal
    prop.write_text(json.dumps(PROPOSAL), encoding="utf-8")
    save_motor_configs(base, base_configs())
    out = tmp_path / "cand.json"
    with pytest.raises(SystemExit, match="refused"):
        main(["--leg", "RR", "--calibration", str(cal), "--proposal", str(prop), "--base", str(base), "--out", str(out),
              "--enable", *ALL_RR, "--confirm-copied-limits", "--mapping-confirmed"])
    assert not out.exists()


def test_a_non_finite_position_is_never_observed_or_captured():
    s = session()
    s.observe({"RR_hip": view(float("nan")), "RR_thigh": view(0.2)})
    assert s.joints["RR_hip"].p_min is None and s.joints["RR_thigh"].p_min == 0.2
    assert s.capture_reference({"RR_hip": view(float("inf"))}, REF0)["RR_hip"] is False
    assert s.capture_reference({"RR_hip": view(0.1)}, {"RR_hip": float("nan")})["RR_hip"] is False
    s.capture_reference(views(RR_hip=0.1), REF0)
    assert s.capture_positive("RR_hip", {"RR_hip": view(float("nan"))}) == "NO_FEEDBACK"


@pytest.mark.parametrize("edge", ["lo", "hi"])
def test_a_stand_pose_on_the_edge_of_the_effective_limit_is_refused(edge):
    prop = json.loads(json.dumps(PROPOSAL))
    prop["legs"]["RR"]["joints"]["RR_hip"]["proposed_q_limit_rad"] = [0.0, 0.9] if edge == "lo" else [-0.9, 0.0]
    r = full_session(direction=1, span=(-0.7, 0.7)).report(prop["legs"]["RR"]["joints"])["joints"]["RR_hip"]
    assert "EFFECTIVE_LIMIT_EXCLUDES_REFERENCE" in r["flags"] and r["effective_q_limit_rad"] is None
    with pytest.raises(CandidateError):
        build_candidate(base_configs(), full_session(direction=1, span=(-0.7, 0.7)), prop, "RR")


def test_travel_outside_the_urdf_limit_is_a_warning_not_a_blocker():
    # Operator decision 2026-10-04: RR_thigh's measured travel (155.7 deg, 2026-10-01) is wider than the URDF range
    # (135 deg), so this flag would block the whole leg forever; the effective limit is still clipped by the proposal.
    s = full_session(direction=1, span=(-0.7, 0.7))
    s.joints["RR_thigh"].p_min = 0.1 - 1.7                       # q -1.7 < the URDF limit -1.5708
    r = s.report(PROPOSAL["legs"]["RR"]["joints"])["joints"]["RR_thigh"]
    assert "OBSERVED_TRAVEL_OUTSIDE_URDF_LIMIT" in r["flags"] and r["effective_q_limit_rad"] is not None
    out, notes = build_candidate(base_configs(), s, PROPOSAL, "RR", enable=ALL_RR, mapping_confirmed=True,
                                 confirm_copied_limits=True)
    thigh = notes["joints"]["RR_thigh"]
    assert thigh["warnings"] == ["OBSERVED_TRAVEL_OUTSIDE_URDF_LIMIT"] and thigh["unverified"] == []
    assert out[1].enabled_in_config and out[1].mapping_confirmed
    lo, hi = PROPOSAL["legs"]["RR"]["joints"]["RR_thigh"]["proposed_q_limit_rad"]
    assert out[1].min_position >= 0.1 + lo - 1e-6 and out[1].max_position <= 0.1 + hi + 1e-6   # still inside the proposal


def test_a_raw_jump_larger_than_pi_marks_the_joint_wrap_suspect_and_blocks_it():
    s = full_session(direction=1, span=(-0.7, 0.7))
    s.observe({"RR_calf": view(0.1 + 0.7)})
    s.observe({"RR_calf": view(0.1 + 0.7 - 3.3)})                # a hand cannot move 3.3 rad between two status messages
    r = s.report(PROPOSAL["legs"]["RR"]["joints"])["joints"]
    assert "WRAP_SUSPECT" in r["RR_calf"]["flags"] and "WRAP_SUSPECT" not in r["RR_hip"]["flags"]
    again = CalibrationSession.from_dict(json.loads(s.dumps()))
    assert again.joints["RR_calf"].wrap_suspect                    # survives the session file
    with pytest.raises(CandidateError, match="WRAP_SUSPECT"):
        build_candidate(base_configs(), s, PROPOSAL, "RR", mapping_confirmed=True)


def test_clear_travel_also_clears_the_wrap_evidence_but_keeps_pose_and_direction():
    s = full_session(direction=1, span=(-0.7, 0.7))
    s.observe({"RR_calf": view(0.1 + 0.7)})
    s.observe({"RR_calf": view(0.1 + 0.7 - 3.3)})
    assert s.joints["RR_calf"].wrap_suspect
    s.clear_travel()
    c = s.joints["RR_calf"]
    assert not c.wrap_suspect and c.last_p is None and c.p_min is None and c.p_max is None
    assert c.ref_p is not None and c.direction_source == "MEASURED"
    assert "WRAP_SUSPECT" not in s.report(PROPOSAL["legs"]["RR"]["joints"])["joints"]["RR_calf"]["flags"]


def test_a_non_boolean_wrap_suspect_in_a_session_file_is_refused():
    data = json.loads(full_session().dumps())
    data["joints"]["RR_hip"]["wrap_suspect"] = 1
    with pytest.raises(ValueError, match="wrap_suspect"):
        CalibrationSession.from_dict(data)


def test_a_direction_measurement_that_jumps_more_than_pi_is_wrap_suspect():
    s = full_session(direction=1, span=(-0.7, 0.7))
    assert s.capture_positive("RR_hip", {"RR_hip": view(0.1 + 3.3)}) == "OK"
    assert s.joints["RR_hip"].wrap_suspect


def test_a_reference_or_stop_near_the_drive_p_max_blocks_enable():
    # RL_calf (ID 9) sat at about +2.94 rad on 2026-09-29 with mit_p_max 3.2: a sweep from there may wrap (UNKNOWN).
    base = base_configs()
    cfgs = {c.slot_index: c for c in base}
    cfgs[3] = replace(cfgs[3], mit_p_max=3.2)                 # slot 3 = RR_calf
    base = validate_motor_configs(cfgs.values())
    s = full_session(direction=1, span=(-0.7, 0.7))
    s.joints["RR_calf"].ref_p, s.joints["RR_calf"].p_min, s.joints["RR_calf"].p_max = 2.94, 2.3, 3.1
    out, notes = build_candidate(base, s, PROPOSAL, "RR")       # disabled candidate still writes, with the flag
    assert "NEAR_P_MAX" in notes["joints"]["RR_calf"]["flags"] and "NEAR_P_MAX" in notes["joints"]["RR_calf"]["unverified"]
    with pytest.raises(CandidateError, match="NEAR_P_MAX"):
        build_candidate(base, s, PROPOSAL, "RR", mapping_confirmed=True)
    far = full_session(direction=1, span=(-0.7, 0.7))             # ref 0.1 with p_max 12.5: no flag
    assert "NEAR_P_MAX" not in build_candidate(base_configs(), far, PROPOSAL, "RR")[1]["joints"]["RR_calf"]["flags"]


def test_enable_is_refused_when_a_joint_was_skipped_for_an_active_frame():
    s = full_session(span=(-0.7, 0.7))
    s.joints["RR_calf"].skipped_frame_active = True
    build_candidate(base_configs(), s, PROPOSAL, "RR")
    with pytest.raises(CandidateError, match="FRAME_ACTIVE_SKIPPED"):
        build_candidate(base_configs(), s, PROPOSAL, "RR", enable=ALL_RR, mapping_confirmed=True, confirm_copied_limits=True)


def test_has_data_is_true_for_a_measured_direction_alone_and_false_for_a_derived_one():
    s = session({"RR_hip": 1})
    assert not s.has_data()                                       # DERIVED_UNVERIFIED is not captured data
    s.joints["RR_hip"].direction_source = "MEASURED"
    assert s.has_data()


def test_sim_only_candidate_carries_only_the_missing_travel_flag_and_is_refused_when_the_reference_is_excluded():
    s = session({n: 1 for n in JOINTS})
    s.capture_reference({n: view(0.0) for n in JOINTS}, REF0)
    for n in JOINTS:
        s.joints[n].direction_source = "MEASURED"
    _, notes = build_candidate(base_configs(), s, PROPOSAL, "RR", allow_sim_only=True)
    for n in JOINTS:
        assert notes["joints"][n]["flags"] == ["NO_TRAVEL"]
        assert notes["joints"][n]["unverified"] == ["NO_TRAVEL", "LIMITS_FROM_SIMULATION_ONLY"]
    s = session()                                                 # swept, but never through the stand p
    s.capture_reference({n: view(2.0) for n in JOINTS}, STAND)
    for n in JOINTS:
        s.joints[n].direction, s.joints[n].direction_source = 1, "MEASURED"
        s.observe({n: view(3.2)})
        s.observe({n: view(3.8)})
    with pytest.raises(CandidateError, match="no usable effective limit"):
        build_candidate(base_configs(), s, STAND_PROPOSAL, "RR", allow_sim_only=True)


def test_candidate_cli_refuses_when_only_the_notes_file_exists(tmp_path):
    from can_control.leg_candidate import main
    from can_control.motor_model import save_motor_configs
    cal, prop, base = tmp_path / "cal.json", tmp_path / "prop.json", tmp_path / "base.json"
    cal.write_text(full_session().dumps(), encoding="utf-8")
    prop.write_text(json.dumps(PROPOSAL), encoding="utf-8")
    save_motor_configs(base, base_configs())
    out = tmp_path / "cand.json"
    notes = out.with_suffix(".notes.json")
    notes.write_text("reviewed notes\n", encoding="utf-8")
    with pytest.raises(SystemExit, match="already exists"):
        main(["--leg", "RR", "--calibration", str(cal), "--proposal", str(prop), "--base", str(base), "--out", str(out)])
    assert not out.exists() and notes.read_text(encoding="utf-8") == "reviewed notes\n"


@pytest.mark.parametrize("margin", [-5.0, float("nan"), float("-inf"), float("inf"), 90.0, True])
def test_a_margin_that_would_widen_the_limit_is_refused(margin):
    with pytest.raises(CandidateError, match="margin-deg"):
        build_candidate(base_configs(), stand_session(1), STAND_PROPOSAL, "RR", margin_deg=margin)


def test_report_flags_near_p_max_and_shows_unknown_without_blocking():
    s = full_session(direction=1, span=(-0.7, 0.7))
    s.joints["RR_calf"].ref_p, s.joints["RR_calf"].p_min, s.joints["RR_calf"].p_max = 2.94, 2.3, 3.1
    joints = PROPOSAL["legs"]["RR"]["joints"]
    r = s.report(joints, p_max_by_joint={"RR_calf": 3.2, "RR_hip": 12.5, "RR_thigh": None})["joints"]
    assert "NEAR_P_MAX" in r["RR_calf"]["flags"] and r["RR_calf"]["mit_p_max"] == 3.2
    assert "NEAR_P_MAX" not in r["RR_hip"]["flags"] and "P_MAX_UNKNOWN" not in r["RR_hip"]["flags"]
    assert "P_MAX_UNKNOWN" in r["RR_thigh"]["flags"] and r["RR_thigh"]["mit_p_max"] is None
    from can_control.leg_candidate import UNVERIFIED_FLAGS
    assert "P_MAX_UNKNOWN" not in UNVERIFIED_FLAGS            # display only, never a blocker
    assert "NEAR_P_MAX" not in s.report(joints)["joints"]["RR_calf"]["flags"]   # no p_max map, old callers unchanged


def test_candidate_notes_record_source_paths_and_sha256(tmp_path):
    import hashlib
    from can_control.leg_candidate import main
    from can_control.motor_model import save_motor_configs
    cal, prop, base = tmp_path / "cal.json", tmp_path / "prop.json", tmp_path / "motors.json"
    cal.write_text(full_session().dumps(), encoding="utf-8")
    prop.write_text(json.dumps(PROPOSAL), encoding="utf-8")
    save_motor_configs(base, base_configs())
    out = tmp_path / "cand.json"
    assert main(["--leg", "RR", "--calibration", str(cal), "--proposal", str(prop), "--base", str(base), "--out", str(out)]) == 0
    src = json.loads(out.with_suffix(".notes.json").read_text(encoding="utf-8"))["sources"]
    for label, path in (("calibration", cal), ("proposal", prop), ("base", base)):
        assert src[label] == {"path": str(path.resolve()), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
