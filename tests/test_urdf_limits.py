"""Offline: URDF-simulation joint limit proposal (point-cloud collision proxy). Mock/offline; no CAN, no ROS.

Checks the building blocks on synthetic geometry, the committed proposal file against the URDF it names, and one
coarse run on the real meshes. The proposal is PROVISIONAL and not hardware verified.
"""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

import numpy as np
import pytest

from can_control import urdf_limits as U

ROOT = Path(__file__).resolve().parents[1]
PROPOSAL = ROOT / "config/motors.urdf_limits_proposal.json"


def test_sample_surface_covers_a_large_flat_triangle():
    tri = np.array([[[0.0, 0.0, 0.0], [0.4, 0.0, 0.0], [0.0, 0.3, 0.0]]])
    pts = U.sample_surface(tri, spacing=0.01, voxel=0.005)
    assert len(pts) > 1000
    probe = np.array([[0.1, 0.1, 0.0], [0.3, 0.05, 0.0], [0.02, 0.25, 0.0]])
    for p in probe:                                              # every interior probe is near a sample
        assert np.linalg.norm(pts - p, axis=1).min() < 0.01


def test_base_field_matches_brute_force_within_a_voxel():
    rng = np.random.default_rng(0)
    base = rng.uniform(0.0, 0.2, size=(400, 3))
    field = U.BaseField(base, voxel=0.005, cap=0.03)
    q = rng.uniform(-0.02, 0.22, size=(300, 3))
    brute = np.sqrt(((q[:, None, :] - base[None, :, :]) ** 2).sum(-1)).min(1)
    got = field.query(q)
    near = brute < 0.03 - 0.01
    assert near.sum() > 20
    assert np.all(np.abs(got[near] - brute[near]) <= 0.005 * math.sqrt(3) + 1e-6)
    far = brute > 0.03 + 0.01
    assert np.all(got[far] >= 0.03)                              # saturated, never reported as close


def test_min_distance_matches_brute_force_and_boxes_prune():
    rng = np.random.default_rng(1)
    a, b = rng.uniform(0, 1, (700, 3)), rng.uniform(0, 1, (900, 3)) + [0.5, 0, 0]
    brute = np.sqrt(((a[:, None] - b[None]) ** 2).sum(-1)).min()
    assert U.min_distance(a, b, np.inf) == pytest.approx(brute, abs=1e-9)
    assert U.min_distance(a, b + [5, 0, 0], 0.01) > 0.01


def test_axis_values_contain_zero_and_both_limits_without_near_duplicates():
    ax = U.axis_values(-1.5708, 0.7854, math.radians(5))
    assert 0.0 in ax and ax[0] == -1.5708 and ax[-1] == 0.7854
    assert np.all(np.diff(ax) > 0.01 * math.radians(5))


def test_best_box_is_collision_free_contains_zero_and_prefers_volume():
    grid = np.zeros((7, 7, 7), dtype=bool)
    grid[0, :, :] = True                  # hip end at -3 is blocked for every other joint
    grid[:, 6, 6] = True                  # one corner line
    axes = [np.radians(np.arange(-15, 16, 5.0))] * 3
    lo, hi = U.best_box(grid, axes, (3, 3, 3))
    assert not grid[lo[0]:hi[0] + 1, lo[1]:hi[1] + 1, lo[2]:hi[2] + 1].any()
    assert lo[0] >= 1 and lo[0] <= 3 <= hi[0] and lo[1] <= 3 <= hi[1] and lo[2] <= 3 <= hi[2]
    with pytest.raises(ValueError):
        U.best_box(np.ones((3, 3, 3), dtype=bool), [np.array([-1.0, 0.0, 1.0])] * 3, (1, 1, 1))


def test_single_axis_range_stops_at_the_first_collision():
    grid = np.zeros((5, 3, 3), dtype=bool)
    grid[0, 1, 1] = True
    grid[4, 1, 1] = False
    ax = [np.arange(5.0), np.arange(3.0), np.arange(3.0)]
    assert U.single_axis_range(grid, ax, (2, 1, 1), 0) == (1.0, 4.0)


def test_inset_pulls_ends_in_but_never_past_zero():
    m = math.radians(5)
    assert U.inset(-1.0, 1.0, m) == (-1.0 + m, 1.0 - m)
    lo, hi = U.inset(-0.05, 0.02, m)
    assert lo <= 0.0 <= hi and (lo, hi) == (0.0, 0.0)
    assert U.inset(0.0, 1.0, m) == (0.0, 1.0 - m)


def proposal():
    return json.loads(PROPOSAL.read_text(encoding="utf-8"))


def test_committed_proposal_names_the_current_urdf_and_is_marked_provisional():
    doc = proposal()
    assert doc["urdf"]["sha256"] == hashlib.sha256((Path(__file__).resolve().parents[1] / doc["urdf"]["path"]).read_bytes()).hexdigest()
    assert "PROVISIONAL" in doc["category"] and "NOT hardware verified" in doc["category"]
    assert "ground / stand height" in doc["method"]["not_modelled"]
    for leg in doc["legs"].values():                              # the weak spot is stated, not hidden
        assert leg["pair_stats"]["unchecked_pairs"] == ["base-thigh"]
    assert "5 degree" in doc["method"]["box_meaning"] or "grid node" in doc["method"]["box_meaning"]


@pytest.mark.parametrize("leg", ["RR", "RL"])
def test_committed_proposal_limits_are_inside_the_urdf_and_contain_the_stand_pose(leg):
    margin = math.radians(proposal()["method"]["margin_deg"])
    for name, j in proposal()["legs"][leg]["joints"].items():
        (ulo, uhi), (box_lo, box_hi), (plo, phi) = j["urdf_limit_rad"], j["collision_free_box_rad"], j["proposed_q_limit_rad"]
        st = j["stand_q_rad"]
        assert ulo <= box_lo <= st <= box_hi <= uhi, name
        assert box_lo <= plo <= st <= phi <= box_hi, name
        assert plo >= min(st, box_lo + margin) - 1e-3 and phi <= max(st, box_hi - margin) + 1e-3, name
        assert j["proposed_q_limit_deg"] == [round(math.degrees(plo), 1), round(math.degrees(phi), 1)]


def test_left_and_right_rear_legs_are_mirror_images():
    legs = proposal()["legs"]
    for kind in U.JOINT_KINDS:
        assert legs["RR"]["joints"][f"RR_{kind}"]["proposed_q_limit_rad"] == legs["RL"]["joints"][f"RL_{kind}"]["proposed_q_limit_rad"]


def test_real_meshes_coarse_run_keeps_the_stand_pose_free_and_inside_the_urdf_limits():
    doc = U.propose_leg("RR", step_deg=45.0)
    assert doc["colliding_poses"] < doc["grid_poses"]
    for name, j in doc["joints"].items():
        lo, hi = j["proposed_q_limit_rad"]
        assert j["urdf_limit_rad"][0] <= lo <= j["stand_q_rad"] <= hi <= j["urdf_limit_rad"][1], name


def test_axis_values_adds_the_stand_angle_as_a_node():
    a = U.axis_values(-math.pi / 2, math.pi / 4, math.radians(45), math.radians(-75))
    assert any(abs(v - math.radians(-75)) < 1e-9 for v in a) and any(abs(v) < 1e-12 for v in a)


def test_the_urdf_zero_pose_is_the_default_stand_pose():
    assert U.STAND_DEG == {"hip": 0.0, "thigh": 0.0, "calf": 0.0}


@pytest.mark.parametrize("leg", ["RR", "RL"])
def test_stand_pose_has_the_foot_under_the_thigh_joint_and_is_free(leg):
    st = U.stand_report(U.build_leg(leg))
    assert st["node_free"] and st["neighbourhood_free"]
    assert abs(st["foot_behind_thigh_joint_m"]) < 0.012                    # foot under the thigh joint
    assert 0.27 <= st["foot_below_thigh_joint_m"] <= 0.31                  # foot mesh sole, not the *_foot frame
    assert st["knee_behind_thigh_joint_m"] > 0.1                           # knee bent toward the rear
    assert min(st["margin_to_urdf_limit_deg"].values()) >= 10.0


def test_committed_proposal_carries_the_same_stand_angles_for_both_legs():
    for leg in ("RR", "RL"):
        for kind in U.JOINT_KINDS:
            j = proposal()["legs"][leg]["joints"][f"{leg}_{kind}"]
            assert j["stand_q_rad"] == pytest.approx(math.radians(U.STAND_DEG[kind]), abs=1e-4)
        assert proposal()["legs"][leg]["stand"]["q_deg"] == U.STAND_DEG


def test_a_non_zero_stand_pose_anchors_the_box_and_the_proposal(monkeypatch):
    monkeypatch.setattr(U, "STAND_DEG", {"hip": 5.0, "thigh": -10.0, "calf": 10.0})
    doc = U.propose_leg("RR", step_deg=45.0)
    for kind, j in ((k, doc["joints"][f"RR_{k}"]) for k in U.JOINT_KINDS):
        st = math.radians(U.STAND_DEG[kind])
        assert j["stand_q_rad"] == pytest.approx(st, abs=1e-4)
        lo, hi = j["collision_free_box_rad"]
        plo, phi = j["proposed_q_limit_rad"]
        assert lo <= plo < st < phi <= hi, kind


def test_inset_never_crosses_the_anchor():
    assert U.inset(-1.0, 1.0, 0.1, 0.3) == (-0.9, 0.9)
    assert U.inset(0.3, 0.5, 0.1, 0.3)[0] == 0.3                              # edge on the anchor stays on it


def test_cli_refuses_motors_json_and_an_existing_out_file_before_any_work(tmp_path):
    taken = tmp_path / "proposal.json"
    taken.write_text("reviewed\n", encoding="utf-8")
    with pytest.raises(SystemExit, match="already exists"):
        U.main(["--out", str(taken)])
    assert taken.read_text(encoding="utf-8") == "reviewed\n"
    for out in (tmp_path / "motors.json", ROOT / "config/motors.json"):
        with pytest.raises(SystemExit, match="motors.json"):
            U.main(["--out", str(out)])
