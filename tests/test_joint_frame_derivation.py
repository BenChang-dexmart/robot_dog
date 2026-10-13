"""Offline tests for the joint-frame derivation. Pure computation; no CAN, no ROS, no config writes."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from can_control.joint_frame_derivation import (
    build_document,
    code_to_rad,
    derive,
    load_zero_codes,
    main,
    mirror_code,
    rad_to_code,
    standing_blockers,
)
from can_control.motor_model import MotorConfig

EVIDENCE = Path(__file__).resolve().parents[1] / "docs/evidence/2026-09-29_id123_bench_logs/provisional_zero_codes_2026-09-29.json"
NEEDS_EVIDENCE = pytest.mark.skipif(not EVIDENCE.exists(), reason="file not shipped in the customer bundle")
CODES = {1: 32714, 2: 34397, 3: 45798, 7: 32577, 8: 31185, 9: 62921}


def _by_id(proposals):
    return {p.motor_id: p for p in proposals}


def test_code_conversions_round_trip():
    assert code_to_rad(45798, 3.2) == pytest.approx(1.2725, abs=1e-3)
    assert rad_to_code(code_to_rad(45798, 3.2), 3.2) == 45798
    assert mirror_code(45798) == 19737


@NEEDS_EVIDENCE
def test_evidence_file_is_the_input():
    assert load_zero_codes(EVIDENCE) == CODES


def test_covers_all_twelve_slots_and_marks_missing_motors():
    props = derive(CODES)
    assert [p.slot for p in props] == list(range(1, 13))
    absent = {p.motor_id for p in props if not p.motor_present}
    assert absent == {5, 11, 12}


def test_calf_directions_follow_the_measured_facts():
    p = _by_id(derive(CODES))
    assert p[3].direction == 1 and p[6].direction == -1  # opposite, as measured (ID 3 p+ = extend, ID 6 p+ = flex)


def test_front_calf_zero_uses_the_rear_offset_from_the_extended_end():
    p6 = _by_id(derive(CODES))[6]
    assert p6.status == "DERIVED_UNVERIFIED" and p6.confidence == "LOW"
    # extended end -1.0627 rad + (46400-45798=602 codes) at ID 6 scale (0.0588 rad)
    assert p6.zero_offset_rad == pytest.approx(-1.0039, abs=1e-3)
    assert p6.zero_code == rad_to_code(p6.zero_offset_rad, 3.2)


def test_derived_calf_frames_agree_on_the_extended_end():
    """Both calves put q = +(extended end offset) at their own extended end: the rule's consistency check."""

    p = _by_id(derive(CODES))
    q3_ext = p[3].direction * (code_to_rad(46400, 3.2) - p[3].zero_offset_rad)
    q6_ext = p[6].direction * (-1.0627 - p[6].zero_offset_rad)
    assert q3_ext == pytest.approx(q6_ext, abs=2e-3)
    assert q3_ext > 0  # a little "past zero" toward extend, as the operator's zero sits ~3.4 deg short of full extension


def test_mirror_check_supports_thigh_rejects_calf_and_is_inconclusive_for_hips():
    p = _by_id(derive(CODES))
    text = lambda i: " ".join(p[i].basis)  # noqa: E731
    assert "SUPPORTED" in text(8) and "diff +47" in text(8)
    assert "REJECTED_INCIDENT" in text(9)
    assert "INCONCLUSIVE_NEAR_CENTER" in text(7)


def test_no_direction_is_guessed_for_joints_without_data():
    p = _by_id(derive(CODES))
    for motor_id in (1, 2, 4, 5, 7, 8, 9, 10, 11, 12):
        assert p[motor_id].direction is None, motor_id
    assert p[9].status == "UNKNOWN_NEEDS_BENCH" and p[9].zero_offset_rad is None
    assert p[9].candidates and p[9].candidates[0]["zero_code"] == mirror_code(45798)  # a candidate, never a value
    for motor_id in (4, 5, 10, 11, 12):
        assert p[motor_id].zero_offset_rad is None and p[motor_id].needs_bench


def test_supplied_bench_direction_propagates_by_the_supported_mirror_relation():
    p = _by_id(derive(CODES, known_directions={2: 1}))
    assert p[2].direction == 1
    assert p[8].direction == -1  # thigh mirror is SUPPORTED by the zero codes
    assert p[7].direction is None  # hip mirror check is inconclusive: no propagation
    assert p[9].direction is None  # calf mirror rejected


def test_supplied_direction_wins_over_stated_calf_fact():
    assert _by_id(derive(CODES, known_directions={3: -1}))[3].direction == -1


def test_standing_is_blocked_and_says_why():
    props = derive(CODES)
    blockers = standing_blockers(props)
    assert any("FR_thigh" in b and "not present" in b for b in blockers)
    assert any("RR_hip" in b and "direction unknown" in b for b in blockers)
    assert not any("RR_calf" in b for b in blockers)  # calf 3 has direction and zero (provisional)


def test_document_never_targets_motors_json_and_states_its_category(tmp_path):
    doc = build_document(derive(CODES), str(EVIDENCE))
    assert "NOT hardware verified" in doc["category"]
    assert "motors.json" in doc["not_written_to"]
    assert len(doc["joints"]) == 12


@NEEDS_EVIDENCE  # main() defaults to the evidence file
def test_cli_writes_only_the_requested_file(tmp_path):
    out = tmp_path / "proposal.json"
    assert main(["--out", str(out)]) == 0
    doc = json.loads(out.read_text())
    assert doc["standing_blockers"]
    motors_json = Path(__file__).resolve().parents[1] / "config/motors.json"
    assert "derived_proposal" not in motors_json.read_text()


def test_derived_frame_values_would_load_into_motorconfig():
    """A proposal that is later promoted must be a legal MotorConfig frame (both fields set)."""

    p6 = _by_id(derive(CODES))[6]
    cfg = MotorConfig(slot_index=6, joint_name="FR_calf", motor_id=6, direction=p6.direction,
                      zero_offset=p6.zero_offset_rad, mit_p_max=3.2, mit_v_max=65.0, mit_t_max=60.0,
                      min_position=-1.02, max_position=0.29)
    lo, hi = cfg.joint_position_limits()
    assert lo < hi and cfg.frame_active


# ---- review 2026-09-30: input validation and the A_HMI-verified drive ranges
@pytest.mark.parametrize("bad", [{13: 1}, {0: 1}, {2: 0}, {2: 2}, {2: True}, {2: 1.0}])
def test_bad_known_directions_are_rejected_not_ignored(bad):
    with pytest.raises(ValueError):
        derive(CODES, known_directions=bad)


@NEEDS_EVIDENCE  # main() loads the default zero-codes file before it validates the directions
def test_main_rejects_a_directions_file_with_a_bad_value(tmp_path):
    directions = tmp_path / "d.json"
    directions.write_text('{"2": 5}')
    with pytest.raises(ValueError):
        main(["--directions", str(directions), "--out", str(tmp_path / "out.json")])


def test_drive_ranges_read_by_a_hmi_are_marked_as_read_not_estimated():
    p = _by_id(derive(CODES))
    # A_HMI exports 2026-09-30: thigh 2/8 = 07-23 0 (default 12.5), calf 3/6/9 = 07-23 32 (3.2).
    for motor_id, span in ((2, 12.5), (8, 12.5), (3, 3.2), (6, 3.2), (9, 3.2)):
        assert p[motor_id].p_max_rad == span
        assert "A_HMI" in p[motor_id].p_max_basis or p[motor_id].p_max_basis == "PREFLIGHT"
        assert not any("07-23 not read" in line for line in p[motor_id].basis)
    # Hips were never read (A_HMI UART inaccessible): still not a verified value.
    assert p[1].p_max_basis in ("ESTIMATE", "ASSUMED_DEFAULT")
    assert p[7].p_max_basis in ("ESTIMATE", "ASSUMED_DEFAULT")
    assert not any("p_max unknown" in line for line in p[9].needs_bench)
