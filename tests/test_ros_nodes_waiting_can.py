"""ROS-level offline tests: a driver whose CAN interface is absent waits instead of exiting (mock/offline).

The interface names used here do not exist on this machine. The interface checks, the runtime start and the
transport are monkeypatched, so no CAN interface is opened and nothing is transmitted. Each test makes its own
rclpy context. They need a sourced workspace and ``/usr/bin/python3``, otherwise they are skipped, like
tests/test_ros_nodes_mock.py.
"""

from __future__ import annotations

import time

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("dexmart_msgs.msg")

from diagnostic_msgs.msg import DiagnosticStatus  # noqa: E402
from dexmart_msgs.msg import MotorCommand as MotorCommandMsg, MotorCommandArray  # noqa: E402
from dexmart_msgs.srv import SetMotorCommand, SetMotorEnable  # noqa: E402

from can_control.interface_status import InterfaceStatus  # noqa: E402
from can_control.motor_model import MotorConfig, default_motor_configs, save_motor_configs  # noqa: E402
from can_control.ros2 import motor_runtime as runtime_module  # noqa: E402
from can_control.ros2 import imu_node as imu_module  # noqa: E402
from can_control.ros2 import motor_node as motor_module  # noqa: E402
from can_control.ros2.imu_node import HI14ImuNode  # noqa: E402
from can_control.ros2.motor_node import MotorDriverNode  # noqa: E402

MISSING_MOTOR = "can_absent_test"
MISSING_IMU = "can_absent_imu"


def _up_status(channel: str) -> InterfaceStatus:
    return InterfaceStatus(channel=channel, operstate="UP", bitrate=1_000_000, listen_only=False,
                           can_state="ERROR-ACTIVE")


class _Capture:
    def __init__(self) -> None:
        self.messages = []

    def publish(self, message) -> None:
        self.messages.append(message)


def _diagnostic(node) -> DiagnosticStatus:
    """Run one diagnostics publish and return the status it would send on /diagnostics."""

    capture = _Capture()
    node.diagnostics_pub = capture
    node._publish_diagnostics()
    return capture.messages[-1].status[0]


@pytest.fixture
def ros(tmp_path, monkeypatch):
    config = tmp_path / "motors.json"
    save_motor_configs(config, default_motor_configs())
    monkeypatch.setenv("DEXMART_MOTOR_CONFIG", str(config))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "96")
    # The fence-stamp check is not under test here; it stays in the source and is covered by its own test.
    monkeypatch.setattr(motor_module, "stamp_status", lambda: (True, ""))
    yield
    if rclpy.ok():
        rclpy.shutdown()


def _init(*params: str) -> None:
    args = ["--ros-args"]
    for param in params:
        args += ["-p", param]
    rclpy.init(args=args)


def test_motor_node_with_absent_can_interface_waits_and_stays_up(ros):
    _init("backend:=socketcan", f"motor_can_interface:={MISSING_MOTOR}", "motor_tx_policy:=RX_ONLY")
    node = MotorDriverNode()
    try:
        assert node._connected is False
        assert node.runtime.running is False
        assert node.runtime.transport is None
        status = _diagnostic(node)
        assert status.level == DiagnosticStatus.WARN
        assert "waiting for CAN interface" in status.message and MISSING_MOTOR in status.message
        node._refresh_interface_status()   # the 0.5 s health timer keeps waiting quietly
        assert node._connected is False
        assert node.runtime.running is False
    finally:
        node.destroy_node()


def test_motor_node_connects_by_itself_once_the_interface_appears(ros, monkeypatch):
    _init("backend:=socketcan", f"motor_can_interface:={MISSING_MOTOR}", "motor_tx_policy:=RX_ONLY")
    node = MotorDriverNode()
    try:
        starts = []
        monkeypatch.setattr(motor_module, "interface_exists", lambda name: True)
        monkeypatch.setattr(motor_module, "inspect_interface", _up_status)
        monkeypatch.setattr(node.runtime, "start", lambda: starts.append(1))
        node._refresh_interface_status()
        assert starts == [1]
        assert node._connected is True
        node._refresh_interface_status()
        assert starts == [1]   # connected once, never started again
    finally:
        node.destroy_node()


def test_imu_node_with_absent_can_interface_waits_and_stays_up(ros):
    _init("backend:=socketcan", f"imu_can_interface:={MISSING_IMU}")
    node = HI14ImuNode()
    try:
        assert node._transport is None and node._rx_thread is None
        status = _diagnostic(node)
        assert status.level == DiagnosticStatus.WARN
        assert "waiting for CAN interface" in status.message and MISSING_IMU in status.message
        node._read_interface_status()   # the 0.5 s poll keeps waiting quietly
        assert node._transport is None
    finally:
        node.destroy_node()


def test_imu_node_opens_its_receive_socket_once_the_interface_appears(ros, monkeypatch):
    opened = []

    class FakeTransport:
        def __init__(self, channel):
            self.channel = channel

        def open(self):
            opened.append(self.channel)

        def close(self):
            pass

        def receive(self, timeout=0.0):
            time.sleep(timeout)   # idle bus: no frames
            return None

    _init("backend:=socketcan", f"imu_can_interface:={MISSING_IMU}")
    node = HI14ImuNode()
    try:
        monkeypatch.setattr(imu_module, "interface_exists", lambda name: True)
        monkeypatch.setattr(imu_module, "SocketCANTransport", FakeTransport)
        monkeypatch.setattr(imu_module, "inspect_interface", _up_status)
        node._read_interface_status()
        node._read_interface_status()
        assert opened == [MISSING_IMU]
        assert node._transport is not None and node._rx_thread.is_alive()
    finally:
        node.destroy_node()


def _recording_transport(sent: list):
    """Fake SocketCAN transport: records every frame handed to send(); never touches a socket."""

    class RecordingTransport:
        def __init__(self, channel):
            self.channel = channel

        def open(self):
            pass

        def close(self):
            pass

        def send(self, arbitration_id, payload):
            sent.append((arbitration_id, bytes(payload)))

        def receive(self, timeout=0.0):
            time.sleep(timeout)
            return None

    return RecordingTransport


@pytest.mark.parametrize("path", ["enable_false", "set_command_disabled", "motor_commands_disabled"])
def test_disable_received_while_waiting_is_not_sent_once_the_interface_appears(ros, tmp_path, monkeypatch, path):
    sent = []
    monkeypatch.setattr(runtime_module, "SocketCANTransport", _recording_transport(sent))
    slot6 = MotorConfig(slot_index=6, joint_name="FR_calf", motor_id=6, min_position=-1.02, max_position=0.29,
                        max_velocity=1.0, max_torque=3.0, max_kp=20.0, max_kd=2.0, enabled_in_config=True,
                        mapping_confirmed=True, mit_p_max=3.2, mit_v_max=65.0, mit_t_max=60.0)
    config = tmp_path / "motors6.json"
    save_motor_configs(config, [slot6 if c.slot_index == 6 else c for c in default_motor_configs()])
    monkeypatch.setenv("DEXMART_MOTOR_CONFIG", str(config))
    # MIT-specific: the test patches the MIT runtime's transport and calls step_scheduler_once (the node default is cia402)
    _init("backend:=socketcan", f"motor_can_interface:={MISSING_MOTOR}", "motor_tx_policy:=FD_ONLY", "motor_protocol:=mit")
    node = MotorDriverNode()
    try:
        assert node._connected is False
        disabled = MotorCommandMsg(joint_name="FR_calf", mode=MotorCommandMsg.DISABLED)
        replies = []
        if path == "enable_false":
            replies.append(node._set_enable(SetMotorEnable.Request(joint_name="FR_calf", enable=False),
                                            SetMotorEnable.Response()))
        elif path == "set_command_disabled":
            replies.append(node._set_command(SetMotorCommand.Request(command=disabled), SetMotorCommand.Response()))
        else:
            node._command_array(MotorCommandArray(commands=[disabled]))
        monkeypatch.setattr(motor_module, "interface_exists", lambda name: True)
        monkeypatch.setattr(motor_module, "inspect_interface", _up_status)
        node._refresh_interface_status()   # the interface has appeared: the node connects
        assert node._connected is True
        node.runtime.step_scheduler_once()
        assert sent == [], f"frame sent for a Disable received while waiting: {sent}"
        if path == "motor_commands_disabled":
            assert node._command_rejections == 1
        else:
            assert replies[0].success and "nothing sent" in replies[0].message
    finally:
        node.destroy_node()
