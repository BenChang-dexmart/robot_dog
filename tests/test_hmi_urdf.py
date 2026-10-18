"""Offline checks for the HMI URDF model: parse, forward kinematics, drag clamping (numpy only)."""

from __future__ import annotations

import math

import pytest

np = pytest.importorskip("numpy")

from can_control.hmi.urdf_model import (  # noqa: E402
    URDF_PATH, UrdfModel, clamp, display_angle, drag_step, raw_delta_range, raw_target)

LEGS = ("RR", "FR", "RL", "FL")


@pytest.fixture(scope="module")
def model() -> UrdfModel:
    # Missing assets are a failure, not a skip: the GUI cannot run without them.
    assert URDF_PATH.exists(), "HMI assets missing (they ship in can_control/hmi/assets/cra373; reinstall the package)"
    return UrdfModel()


def test_every_mesh_asset_exists(model):
    missing = [str(model.mesh_path(link)) for link in model.link_order
               if model.mesh_path(link) is not None and not model.mesh_path(link).exists()]
    assert not missing, f"HMI meshes missing (they ship in can_control/hmi/assets/cra373; reinstall the package): {missing}"


def test_inline_urdf_rpy_and_visual_checks(tmp_path):
    def write(joint_rpy: str = "0 0 0", visual_xyz: str = "0 0 0") -> UrdfModel:
        path = tmp_path / "t.urdf"
        path.write_text(f"""<robot name="t">
  <link name="a"><visual><origin xyz="{visual_xyz}" rpy="0 0 0"/><geometry><mesh filename="a.stl"/></geometry></visual></link>
  <link name="b"/>
  <joint name="j" type="revolute"><parent link="a"/><child link="b"/>
    <origin xyz="1 0 0" rpy="{joint_rpy}"/><axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/>
  </joint>
</robot>""")
        return UrdfModel(path)

    m = write(joint_rpy="0 0 1.5707963267948966")  # yaw 90 deg: child X -> parent Y
    frame = m.fk()["b"]
    assert np.allclose(frame[:3, 3], (1, 0, 0))
    assert np.allclose(frame[:3, :3] @ (1, 0, 0), (0, 1, 0))
    m = write(joint_rpy="0.3 -0.2 0.1")  # rpy is fixed-axis X, then Y, then Z
    c = np.cos
    s_ = np.sin
    rx = np.array([[1, 0, 0], [0, c(0.3), -s_(0.3)], [0, s_(0.3), c(0.3)]])
    ry = np.array([[c(-0.2), 0, s_(-0.2)], [0, 1, 0], [-s_(-0.2), 0, c(-0.2)]])
    rz = np.array([[c(0.1), -s_(0.1), 0], [s_(0.1), c(0.1), 0], [0, 0, 1]])
    assert np.allclose(m.fk()["b"][:3, :3], rz @ ry @ rx)
    with pytest.raises(ValueError):
        write(visual_xyz="0 0 0.1")


def test_parse_joints_and_links(model):
    assert model.name == "CRA_373"
    assert sorted(model.revolute) == sorted(f"{leg}_{part}_joint" for leg in LEGS for part in ("hip", "thigh", "calf"))
    fixed = sorted(n for n, j in model.joints.items() if j.type == "fixed")
    assert fixed == sorted(f"{leg}_foot_fixed" for leg in LEGS)
    assert len(model.meshes) == 17 and model.root == "base_link"
    for leg in LEGS:
        assert np.allclose(model.joints[f"{leg}_hip_joint"].axis, (0, 1, 0))
        assert np.allclose(model.joints[f"{leg}_thigh_joint"].axis, (1, 0, 0))
        assert model.joints[f"{leg}_calf_joint"].lower == pytest.approx(-1.0821)
    assert model.joint_of_link("FR_foot") == "FR_calf_joint"
    assert model.joint_of_link("FR_thigh") == "FR_thigh_joint"
    assert model.joint_of_link("base_link") is None


def test_fk_zero_pose_is_sum_of_origins(model):
    frames = model.fk()
    expected = np.array([-0.081, -0.404, 0.0]) + [0.0015, -0.0675, 0.0] + [-0.0894, 0.148022, -0.134497] \
        + [0.0, 0.154173, 0.0]
    assert np.allclose(frames["FR_foot"][:3, 3], expected)
    assert np.allclose(frames["base_link"], np.eye(4))


def test_fk_base_transform_and_rotation_sense(model):
    base = np.eye(4)
    base[:3, 3] = (1.0, 2.0, 3.0)
    assert np.allclose(model.fk({}, base)["FR_hip"][:3, 3], np.array([1.0, 2.0, 3.0]) + [-0.081, -0.404, 0.0])
    # A positive hip angle (axis +Y) swings every leg toward -X, the robot's right: the URDF does not mirror it.
    for leg in LEGS:
        before = model.fk()[f"{leg}_calf"][:3, 3]
        after = model.fk({f"{leg}_hip_joint": 0.3})[f"{leg}_calf"][:3, 3]
        assert after[0] < before[0]


def test_left_right_mirror_needs_negated_hip(model):
    rng = np.random.default_rng(1)
    mirror = np.diag([-1.0, 1.0, 1.0])
    for front, side in (("FR", "FL"), ("RR", "RL")):
        hip, thigh, calf = rng.uniform(-0.8, 0.6, 3)
        right = model.fk({f"{front}_hip_joint": hip, f"{front}_thigh_joint": thigh, f"{front}_calf_joint": calf})
        left = model.fk({f"{side}_hip_joint": -hip, f"{side}_thigh_joint": thigh, f"{side}_calf_joint": calf})
        for part in ("hip", "thigh", "calf", "foot"):
            assert np.allclose(mirror @ right[f"{front}_{part}"][:3, 3], left[f"{side}_{part}"][:3, 3])


def test_joint_world_axis_follows_parent(model):
    origin, axis = model.joint_world("FR_calf_joint", {"FR_hip_joint": math.pi / 2})
    assert np.allclose(axis, (0, 0, -1), atol=1e-9)  # X rotated +90 deg about Y
    assert np.allclose(origin, model.fk({"FR_hip_joint": math.pi / 2})["FR_calf"][:3, 3])


def test_clamp_and_drag_step():
    assert clamp(2.0, -1.0821, 1.0821) == pytest.approx(1.0821)
    assert clamp(-5.0, -1.5708, 0.7854) == pytest.approx(-1.5708)
    assert clamp(0.2, None, None) == 0.2
    with pytest.raises(ValueError):
        clamp(float("nan"), -1, 1)
    assert drag_step((10, 0), (100, 0)) == pytest.approx(0.1)       # 100 px per rad
    assert drag_step((0, 10), (100, 0)) == pytest.approx(0.0)       # across the tangent: no turn
    assert drag_step((10, 0), (5, 0)) == pytest.approx(10 / 60)     # edge-on: floor stops a jump
    assert drag_step((10, 0), (0, 0)) == 0.0


def test_raw_delta_frame_and_range():
    # slot 6 style raw limits (-1.02, 0.29); anchor: model at 0, motor at raw -0.40
    lo, hi = raw_delta_range(-1.0821, 1.0821, -1.02, 0.29, q_anchor=0.0, p_anchor=-0.40)
    assert (lo, hi) == pytest.approx((-0.62, 0.69))
    assert raw_target(0.5, 0.0, -0.40) == pytest.approx(0.10)
    assert display_angle(0.10, 0.0, -0.40) == pytest.approx(0.5)
    assert raw_delta_range(-1.0, 1.0, None, None, 0.0, 5.0) is None   # raw limits unknown: nothing sendable
    assert raw_delta_range(-1.0, 1.0, 10.0, 11.0, 0.0, 0.0) is None   # no overlap: nothing sendable
