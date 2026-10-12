"""IMU node drain wiring (mock/offline): the socketcan RX thread only queues, a slow timer drains it.

Needs a sourced workspace and ``/usr/bin/python3`` (rclpy), otherwise skipped, like tests/test_ros_nodes_mock.py.
The transport is an in-process fake: no CAN interface, socket or hardware is involved.
"""

from __future__ import annotations

import os
import random
import time
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip("rclpy")

from can_control.interface_status import InterfaceStatus  # noqa: E402
from can_control.ros2 import imu_node as imu_module  # noqa: E402


class OneCycleTransport:
    """Hands the RX thread one TPDO1-4 cycle, then behaves like an idle bus."""

    def __init__(self, channel):
        self._frames = list(imu_module.MOCK_TPDO_FIXTURES)

    def open(self):
        pass

    def close(self):
        pass

    def receive(self, timeout=0.0):
        if not self._frames:
            time.sleep(timeout)
            return None
        can_id, data = self._frames.pop(0)
        return SimpleNamespace(arbitration_id=can_id, data=data, is_extended_id=False,
                               is_remote_frame=False, is_error_frame=False, is_fd=False)


def test_socketcan_frames_are_drained_by_a_slow_timer_not_a_2ms_poll(monkeypatch):
    monkeypatch.setattr(imu_module, "interface_exists", lambda channel: True)   # fake0 does not exist here
    monkeypatch.setattr(imu_module, "SocketCANTransport", OneCycleTransport)
    monkeypatch.setattr(imu_module, "inspect_interface", lambda channel: InterfaceStatus(
        channel=channel, operstate="UP", bitrate=500_000, listen_only=False, can_state="ERROR-ACTIVE"))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", os.environ.get("ROS_DOMAIN_ID") or str(random.randint(100, 200)))
    rclpy.init(args=["--ros-args", "-p", "backend:=socketcan", "-p", "imu_can_interface:=fake0"])
    node = None
    try:
        node = imu_module.HI14ImuNode()
        # 500 wake-ups/s of executor polling was ~0.7 of a core on an idle bus (HANDOFF section 4, 2026-09-30).
        assert node._poll_timer.timer_period_ns >= 5_000_000
        expected = {1: 1, 2: 1, 3: 1, 4: 1}
        deadline = time.monotonic() + 5.0
        while node.telemetry.diagnostics()["counts"] != expected and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert node.telemetry.diagnostics()["counts"] == expected
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
    assert not node._rx_thread.is_alive()


class IdleTransport(OneCycleTransport):
    def __init__(self, channel):
        self._frames = []


@pytest.mark.parametrize("rate_hz, expected", [(50.0, 10), (100.0, 20), (200.0, 20)])
def test_imu_publish_rate_parameter_decimates_the_tpdo4_stream(monkeypatch, rate_hz, expected):
    """DRT2-11: /imu/data at imu_publish_rate_hz from a ~100 Hz TPDO stream; stamps stay the receive times."""

    monkeypatch.setattr(imu_module, "interface_exists", lambda channel: True)   # fake0 does not exist here
    monkeypatch.setattr(imu_module, "SocketCANTransport", IdleTransport)
    monkeypatch.setattr(imu_module, "inspect_interface", lambda channel: InterfaceStatus(
        channel=channel, operstate="UP", bitrate=500_000, listen_only=False, can_state="ERROR-ACTIVE"))
    monkeypatch.setenv("ROS_DOMAIN_ID", os.environ.get("ROS_DOMAIN_ID") or str(random.randint(100, 200)))
    rclpy.init(args=["--ros-args", "-p", "backend:=socketcan", "-p", "imu_can_interface:=fake0",
                     "-p", f"imu_publish_rate_hz:={rate_hz}"])
    node = None
    try:
        node = imu_module.HI14ImuNode()
        published = []
        node.imu_pub = SimpleNamespace(publish=published.append)
        t0 = time.monotonic()
        for cycle in range(20):                                   # 20 cycles at 100 Hz = 0.2 s
            for can_id, data in imu_module.MOCK_TPDO_FIXTURES:
                stamp = node.get_clock().now().to_msg()
                node._rx_queue.put((can_id, data, False, False, False, False, t0 + cycle * 0.01, stamp))
            node._drain_rx_queue()
        assert len(published) == expected
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
