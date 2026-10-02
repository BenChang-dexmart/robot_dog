"""IMU view model (design note §15.2): /imu/data unit conversion and message conversion. No ROS node, no CAN."""

import math
from types import SimpleNamespace

import pytest

from can_control.hmi.model import imu_data_from_msg
from can_control.imu_canopen import angular_rate_dps_to_rad_s


def _imu(gyro_rad_s, accel):
    v = lambda x, y, z: SimpleNamespace(x=x, y=y, z=z)  # noqa: E731
    return SimpleNamespace(angular_velocity=v(*gyro_rad_s), linear_acceleration=v(*accel))


def test_gyro_rad_s_becomes_deg_s():
    view = imu_data_from_msg(_imu((math.pi, -math.pi / 2, 0.0), (0.0, 0.0, 9.80665)), received=3.0)
    assert view.gyro_dps == pytest.approx((180.0, -90.0, 0.0))
    assert view.received == 3.0


def test_unit_chain_round_trips_through_imu_node_conversion():
    # imu_node publishes angular_rate_dps_to_rad_s(HI14 deg/s); the GUI must show the HI14 value again
    dps = (12.5, -0.3, 250.0)
    view = imu_data_from_msg(_imu(angular_rate_dps_to_rad_s(dps), (0.1, -0.2, 9.81)), received=0.0)
    assert view.gyro_dps == pytest.approx(dps)
    assert view.accel == (0.1, -0.2, 9.81)                   # m/s^2 passes through unchanged


def test_real_imu_message_class_converts():
    msg = pytest.importorskip("sensor_msgs.msg")             # sourced workspace only; no node is started
    m = msg.Imu()
    m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = angular_rate_dps_to_rad_s((30.0, 0.0, -45.0))
    m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = 0.5, -0.25, 9.8
    view = imu_data_from_msg(m, received=1.5)
    assert view.gyro_dps == pytest.approx((30.0, 0.0, -45.0))
    assert view.accel == pytest.approx((0.5, -0.25, 9.8))
    assert all(isinstance(v, float) for v in view.gyro_dps + view.accel)
