"""Offline tests for the HI14 CANopen TPDO decoder and telemetry (no CAN, no ROS).

Scale factors follow the HI14 manual imu_cum_cn.pdf section 9.2.1 (CANopen TPDO):
TPDO1 i16 mG, TPDO2 i16 0.1 deg/s, TPDO3 i16 0.01 deg, TPDO4 i16 x0.0001; little-endian.
"""

from __future__ import annotations

from pathlib import Path
import struct

import pytest

from can_control.imu_canopen import (
    CanopenImuDecodeError,
    acceleration_mg_to_m_s2,
    angular_rate_dps_to_rad_s,
    decode_imu_canopen_tpdo,
)
from can_control.ros2.imu_runtime import HI14Telemetry, tpdo_cob_ids

ROOT = Path(__file__).resolve().parents[1]


def _i16(*values: int) -> bytes:
    return b"".join(struct.pack("<h", v) for v in values)


def test_tpdo_scaling_matches_the_manual():
    t1 = decode_imu_canopen_tpdo(0x188, _i16(1000, -500, 0))
    assert t1.acceleration_mg == (1000, -500, 0)
    assert acceleration_mg_to_m_s2(t1.acceleration_mg)[0] == pytest.approx(9.80665)
    t2 = decode_imu_canopen_tpdo(0x288, _i16(100, -250, 0))
    assert t2.angular_rate_dps == pytest.approx((10.0, -25.0, 0.0))
    assert angular_rate_dps_to_rad_s((180.0, 0.0, 0.0))[0] == pytest.approx(3.14159265)
    t3 = decode_imu_canopen_tpdo(0x388, _i16(9000, -4500, 18000))
    assert t3.euler_deg == pytest.approx((90.0, -45.0, 180.0))
    t4 = decode_imu_canopen_tpdo(0x488, _i16(10000, 0, 0, 0))
    assert t4.quaternion_wxyz == pytest.approx((1.0, 0.0, 0.0, 0.0))


def test_wrong_dlc_is_reported_not_silently_accepted():
    for cob_id, good in ((0x188, 6), (0x288, 6), (0x388, 6), (0x488, 8)):
        with pytest.raises(CanopenImuDecodeError):
            decode_imu_canopen_tpdo(cob_id, bytes(good - 1))
        with pytest.raises(CanopenImuDecodeError):
            decode_imu_canopen_tpdo(cob_id, bytes(good + 1))


@pytest.mark.parametrize("kwargs", [dict(is_extended_id=True), dict(is_remote_frame=True),
                                    dict(is_error_frame=True), dict(is_fd=True)])
def test_non_classic_frames_are_reported(kwargs):
    with pytest.raises(CanopenImuDecodeError):
        decode_imu_canopen_tpdo(0x188, bytes(6), **kwargs)


def test_unrelated_ids_are_ignored():
    for cob_id in (0x016, 0x180, 0x1FF, 0x580 + 8, 0x600 + 8, 0x700 + 8):
        assert decode_imu_canopen_tpdo(cob_id, bytes(8)) is None


def test_telemetry_counts_foreign_nodes_and_detects_stale_data():
    now = [10.0]
    tele = HI14Telemetry(node_id=8, stale_timeout_sec=0.25, clock=lambda: now[0])
    assert tele.receive(0x189, _i16(0, 0, 0)) is None  # node 9
    assert tele.diagnostics()["foreign_node_frames"] == 1
    for cob_id, payload in ((0x188, _i16(0, 0, 0)), (0x288, _i16(0, 0, 0)), (0x388, _i16(0, 0, 0)),
                            (0x488, _i16(10000, 0, 0, 0))):
        assert tele.receive(cob_id, payload, received_at=now[0]) is not None
    assert tele.fresh_snapshot() is not None
    now[0] += 0.3
    assert tele.fresh_snapshot() is None
    assert tele.diagnostics()["stale"] is True


def test_quaternion_is_reordered_to_ros_xyzw():
    tele = HI14Telemetry(node_id=8)
    sample = tele.receive(0x488, _i16(5000, 1000, 2000, 3000))
    assert tele.ros_quaternion_xyzw(sample) == pytest.approx((0.1, 0.2, 0.3, 0.5))


def test_diagnostic_cob_ids_follow_the_configured_node():
    assert tpdo_cob_ids(8) == (0x188, 0x288, 0x388, 0x488)
    assert tpdo_cob_ids(5) == (0x185, 0x285, 0x385, 0x485)


def test_imu_modules_have_no_transmit_path():
    """HI14 is receive-only in this project; guard against a TX call being added later."""
    for name in ("can_control/imu_canopen.py", "can_control/ros2/imu_runtime.py", "can_control/ros2/imu_node.py"):
        text = (ROOT / name).read_text(encoding="utf-8")
        assert ".send(" not in text, f"{name} must not transmit"
        assert "pack_control" not in text and "pack_special_command" not in text, name
