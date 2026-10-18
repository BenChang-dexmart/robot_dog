"""ROS-level offline tests: the two driver nodes in-process with backend=mock. No CAN is opened.

They need a sourced workspace (rclpy and dexmart_msgs importable) and the system Python
(``/usr/bin/python3``; this machine's shell ``python3`` is a venv without ``em``), otherwise they are skipped.
The motor config is a temporary file, never the repo's ``config/motors.json``. Mock/offline results only.
"""

from __future__ import annotations

import json
import os
import random
import threading
import time

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("dexmart_msgs.msg")

from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus  # noqa: E402
from sensor_msgs.msg import Imu, JointState  # noqa: E402
from dexmart_msgs.msg import MotorCommand, MotorStatusArray  # noqa: E402
from dexmart_msgs.srv import SetEStop, SetMotorCommand, SetMotorEnable  # noqa: E402

from can_control.interface_status import InterfaceStatus  # noqa: E402
from can_control.motor_model import MotorConfig, default_motor_configs, save_motor_configs  # noqa: E402
from can_control.ros2 import imu_node as imu_module  # noqa: E402
from can_control.ros2.imu_node import HI14ImuNode  # noqa: E402
from can_control.ros2.motor_node import MotorDriverNode  # noqa: E402
from can_control.ros2.cia402_runtime import Cia402MotorRuntime  # noqa: E402

TIMEOUT_S = 10.0


def test_default_motor_protocol_is_cia402_and_enable_needs_calibration(tmp_path, monkeypatch):
    """Node default = CiA402: an MIT-calibrated slot is still refused until the cia402 fields are set (mock, offline)."""

    slot6 = MotorConfig(
        slot_index=6, joint_name="FR_calf", motor_id=6, min_position=-1.02, max_position=0.29, max_velocity=1.0,
        max_torque=3.0, max_kp=20.0, max_kd=2.0, enabled_in_config=True, mapping_confirmed=True, mit_p_max=3.2,
        mit_v_max=65.0, mit_t_max=60.0, direction=1, zero_offset=0.0,
    )
    path = tmp_path / "motors.json"
    save_motor_configs(path, [slot6 if c.slot_index == 6 else c for c in default_motor_configs()])
    monkeypatch.setenv("DEXMART_MOTOR_CONFIG", str(path))
    rclpy.init()
    node = MotorDriverNode()
    try:
        assert isinstance(node.runtime, Cia402MotorRuntime)
        reply = node._set_enable(SetMotorEnable.Request(joint_name="FR_calf", enable=True), SetMotorEnable.Response())
        assert reply.success is False and "not calibrated for CiA402" in reply.message
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _wait_for(predicate, timeout_s: float = TIMEOUT_S) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return predicate()


class Harness:
    def __init__(self, config_path: str) -> None:
        self._saved_env = {k: os.environ.get(k) for k in ("DEXMART_MOTOR_CONFIG", "ROS_LOCALHOST_ONLY", "ROS_DOMAIN_ID")}
        os.environ["DEXMART_MOTOR_CONFIG"] = config_path
        os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")
        os.environ.setdefault("ROS_DOMAIN_ID", str(random.randint(100, 200)))
        # These harness tests exercise the MIT runtime, so the protocol is pinned to mit (the node default is cia402).
        rclpy.init(args=["--ros-args", "-p", "motor_protocol:=mit"])
        self.motor = MotorDriverNode()
        self.imu = HI14ImuNode()
        self.client = Node("dexmart_test_client")
        self.status: list[MotorStatusArray] = []
        self.joints: list[JointState] = []
        self.imu_msgs: list[Imu] = []
        self.diagnostics: list[DiagnosticStatus] = []
        self.client.create_subscription(MotorStatusArray, "/motor_status", self.status.append, 10)
        self.client.create_subscription(JointState, "/joint_states", self.joints.append, 10)
        self.client.create_subscription(Imu, "/imu/data", self.imu_msgs.append, 10)
        self.client.create_subscription(
            DiagnosticArray, "/diagnostics", lambda m: self.diagnostics.extend(m.status), 10)
        self.enable = self.client.create_client(SetMotorEnable, "/motor/enable")
        self.command = self.client.create_client(SetMotorCommand, "/motor/set_command")
        self.estop = self.client.create_client(SetEStop, "/motor/e_stop")
        self.executor = MultiThreadedExecutor(num_threads=3)
        for node in (self.motor, self.imu, self.client):
            self.executor.add_node(node)
        self.thread = threading.Thread(target=self.executor.spin, name="test-executor", daemon=True)
        self.thread.start()
        for client in (self.enable, self.command, self.estop):
            assert client.wait_for_service(timeout_sec=TIMEOUT_S)

    def call(self, client, request):
        future = client.call_async(request)
        assert _wait_for(future.done), "service call timed out"
        return future.result()

    def close(self) -> None:
        self.executor.shutdown(timeout_sec=2.0)
        for node in (self.motor, self.imu, self.client):
            node.destroy_node()
        rclpy.shutdown()
        for key, value in self._saved_env.items():  # never leak the temp config into a later test
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value


@pytest.fixture(scope="module")
def harness(tmp_path_factory):
    slot6 = MotorConfig(
        slot_index=6, joint_name="FR_calf", motor_id=6, min_position=-1.02, max_position=0.29,
        max_velocity=1.0, max_torque=3.0, max_kp=20.0, max_kd=2.0, enabled_in_config=True,
        mapping_confirmed=True, mit_p_max=3.2, mit_v_max=65.0, mit_t_max=60.0,
    )
    slot3 = MotorConfig(slot_index=3, joint_name="RR_calf", motor_id=3, mit_p_max=3.2, mit_v_max=65.0,
                        mit_t_max=60.0, direction=-1, zero_offset=0.5, mapping_confirmed=False)
    # mapping confirmed but not enabled: keeps mapping_confirmed distinguishable from enabled_in_config
    slot2 = MotorConfig(slot_index=2, joint_name="RR_thigh", mapping_confirmed=True)  # unassigned: no feedback
    configs = [slot6 if c.slot_index == 6 else slot3 if c.slot_index == 3 else slot2 if c.slot_index == 2 else c
               for c in default_motor_configs()]
    path = tmp_path_factory.mktemp("cfg") / "motors.json"
    save_motor_configs(path, configs)
    assert json.loads(path.read_text())[5]["enabled_in_config"] is True
    h = Harness(str(path))
    yield h
    h.close()


def test_mock_nodes_publish_only_assigned_slots_and_label_the_backend(harness):
    harness.joints.clear()
    assert _wait_for(lambda: len(harness.joints) >= 5 and len(harness.status) >= 1 and len(harness.imu_msgs) >= 1)
    # Only fresh feedback is published: every assigned slot gets mock feedback, the unassigned ones never do,
    # and a cycle with no fresh joint publishes nothing instead of an empty message.
    assert all(sorted(msg.name) == ["FR_calf", "RR_calf"] for msg in harness.joints)
    latest = harness.status[-1]
    assert latest.backend == "MOCK" and latest.tx_policy == "MOCK"
    assert {m.joint_name for m in latest.motors if m.online} == {"FR_calf", "RR_calf"}


def test_motor_status_reports_joint_frame_and_mapping(harness):
    assert _wait_for(lambda: harness.status)
    by_name = {m.joint_name: m for m in harness.status[-1].motors}
    # slot 3 has a frame: frame_active, direction and zero_offset as configured, mapping unconfirmed
    rr = by_name["RR_calf"]
    assert (rr.frame_active, rr.direction, rr.zero_offset, rr.mapping_confirmed) == (True, -1, 0.5, False)
    # slot 6 has none: unset reads as frame_active False, direction 0, zero_offset 0.0; mapping confirmed
    fr = by_name["FR_calf"]
    assert (fr.frame_active, fr.direction, fr.zero_offset, fr.mapping_confirmed) == (False, 0, 0.0, True)
    thigh = by_name["RR_thigh"]
    assert thigh.mapping_confirmed and not thigh.enabled_in_config
    # an unassigned slot reports nothing configured
    other = next(m for m in harness.status[-1].motors
                 if m.joint_name not in ("FR_calf", "RR_calf", "RR_thigh"))
    assert (other.frame_active, other.direction, other.mapping_confirmed) == (False, 0, False)


def test_enable_and_command_round_trip_in_mock(harness):
    ok = harness.call(harness.enable, SetMotorEnable.Request(joint_name="FR_calf", enable=True))
    assert ok.success, ok.message
    staged = harness.call(harness.command, SetMotorCommand.Request(command=MotorCommand(
        joint_name="FR_calf", mode=MotorCommand.POSITION, position=-0.5, velocity=0.0, kp=5.0, kd=0.5,
        torque_ff=0.0)))
    assert staged.success, staged.message
    refused = harness.call(harness.enable, SetMotorEnable.Request(joint_name="RR_calf", enable=True))
    assert not refused.success and "disabled in config" in refused.message  # online in mock, not enabled_in_config
    off = harness.call(harness.enable, SetMotorEnable.Request(joint_name="FR_calf", enable=False))
    assert off.success and "no physical CAN frame" in off.message


def test_software_estop_latches_and_resets_in_mock(harness):
    stop = harness.call(harness.estop, SetEStop.Request(stop=True))
    assert stop.success and "no physical CAN frame" in stop.message
    assert _wait_for(lambda: harness.status and harness.status[-1].estop_latched)
    refused = harness.call(harness.command, SetMotorCommand.Request(command=MotorCommand(
        joint_name="FR_calf", mode=MotorCommand.POSITION, position=-0.5, velocity=0.0, kp=5.0, kd=0.5,
        torque_ff=0.0)))
    # the same text on a real bus, so it must not say "mock"
    assert not refused.success and "E-stop is latched" in refused.message and "mock" not in refused.message
    reset = harness.call(harness.estop, SetEStop.Request(stop=False))
    assert reset.success
    assert _wait_for(lambda: harness.status and not harness.status[-1].estop_latched)


@pytest.mark.parametrize("node_attr, name, value", [
    ("motor", "motor_tx_policy", "MOTION"),
    ("motor", "backend", "socketcan"),
    ("imu", "imu_can_interface", "can0"),
])
def test_parameters_are_read_only_after_startup(harness, node_attr, name, value):
    node = getattr(harness, node_attr)
    before = node.get_parameter(name).value
    result = node.set_parameters([Parameter(name, Parameter.Type.STRING, value)])[0]
    assert result.successful is False
    assert "read-only" in result.reason
    assert node.get_parameter(name).value == before


def test_socketcan_driver_refuses_to_start_without_a_current_fence_stamp(tmp_path):
    # Offline: the driver raises before it touches CAN. An empty XDG_STATE_HOME means no stamp, whatever this
    # machine's real stamp says; RX_ONLY is the default policy, so nothing could transmit even if this regressed.
    import subprocess
    import sys
    code = ("import rclpy; rclpy.init(args=['--ros-args','-p','backend:=socketcan','-p','motor_can_interface:=can99']); "
            "from can_control.ros2.motor_node import MotorDriverNode; MotorDriverNode()")
    env = {**os.environ, "XDG_STATE_HOME": str(tmp_path), "ROS_DOMAIN_ID": "91", "ROS_LOCALHOST_ONLY": "1"}
    result = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True, timeout=60)
    assert result.returncode != 0
    assert "socketcan backend refused: no fence stamp" in result.stderr, result.stderr[-600:]


def test_enable_keepalive_rate_is_a_parameter_passed_to_the_runtime(harness):
    assert harness.motor.get_parameter("enable_keepalive_hz").value == 5.0
    assert harness.motor.runtime.keepalive_hz == 5.0


def test_motor_diagnostics_keys_are_unique_and_include_scheduler_faults(harness):
    # The duplicate interface_operstate key only appears once an interface status exists (real CAN);
    # inject one so the mock node exercises that branch without opening a socket.
    harness.motor._last_interface_status = InterfaceStatus(
        channel="can9", operstate="UP", bitrate=1_000_000, listen_only=False, can_state="ERROR-ACTIVE",
        rx_packets=1, tx_packets=0, rx_errors=0, tx_errors=0, rx_dropped=0, tx_dropped=0, bus_error_count=0)
    try:
        harness.diagnostics.clear()
        harness.motor._publish_diagnostics()
        assert _wait_for(lambda: any(s.name == "dexmart/motor_can" for s in harness.diagnostics))
    finally:
        harness.motor._last_interface_status = None
    status = next(s for s in harness.diagnostics if s.name == "dexmart/motor_can")
    keys = [kv.key for kv in status.values]
    assert len(keys) == len(set(keys)), sorted(k for k in keys if keys.count(k) > 1)
    values = {kv.key: kv.value for kv in status.values}
    assert values["interface_operstate"] == "MOCK"  # the mock label wins; a real backend reports the link state
    assert values["scheduler_faults"] == "0"
    assert values["enable_keepalive_hz"] == "5"


@pytest.mark.parametrize("bus_state, level", [
    ("RX ERROR", DiagnosticStatus.ERROR),         # a dead receive thread is an ERROR, not a WARN (2026-09-30 review #9)
    ("ERROR-PASSIVE", DiagnosticStatus.WARN),
    ("ERROR-ACTIVE", DiagnosticStatus.OK),
])
def test_motor_diagnostics_level_follows_the_bus_state_on_a_real_backend(harness, monkeypatch, bus_state, level):
    import dataclasses
    real = harness.motor.runtime.metrics()
    monkeypatch.setattr(harness.motor.runtime, "metrics", lambda: dataclasses.replace(real, bus_state=bus_state))
    monkeypatch.setattr(harness.motor, "backend", "socketcan")   # the mock branch would answer OK first
    harness.diagnostics.clear()
    harness.motor._publish_diagnostics()

    def fresh():   # a timer message from an earlier case can still arrive after clear(): keep only this bus state
        return [s for s in harness.diagnostics if s.name == "dexmart/motor_can"
                and {kv.key: kv.value for kv in s.values}.get("can_state") == bus_state]
    assert _wait_for(lambda: bool(fresh()))
    status = fresh()[0]
    assert status.level == level, status.message
    if bus_state == "RX ERROR":
        assert "receive failed" in status.message


def test_bus_health_note_is_logged_only_when_it_changes(harness):
    # The 0.5 s interface poll repeats the same finding; the first RX-only hardware run (2026-09-30) logged 105 identical WARN lines
    # in 60 s under RX_ONLY. Only a change is worth a line.
    motor = harness.motor
    assert motor._note_bus_health("can9", "unhealthy: ERROR-PASSIVE") is True
    assert motor._note_bus_health("can9", "unhealthy: ERROR-PASSIVE") is False
    assert motor._note_bus_health("can9", "healthy: ERROR-ACTIVE", level="info") is True
    assert motor._note_bus_health("can9", "healthy: ERROR-ACTIVE", level="info") is False
    assert motor._note_bus_health("can8", "healthy: ERROR-ACTIVE", level="info") is True  # per bus


def test_imu_rx_thread_failure_is_sticky_and_reported_as_error(harness, monkeypatch):
    class DyingTransport:
        def receive(self, timeout=None):
            raise RuntimeError("bus vanished")

    imu = harness.imu
    imu._transport = DyingTransport()
    imu._running.set()
    try:
        imu._receive_loop()  # returns after the first failure
    finally:
        imu._transport = None
    # A later, healthy read-only interface poll must not erase the failure.
    monkeypatch.setattr(imu_module, "inspect_interface", lambda channel: InterfaceStatus(
        channel=channel, operstate="UP", bitrate=500_000, listen_only=False, can_state="ERROR-ACTIVE"))
    imu._read_interface_status()
    harness.diagnostics.clear()
    imu._publish_diagnostics()
    # A status published by the node's own timer before the failure can still be in flight after clear(): wait for the
    # ERROR status itself instead of taking the first hi14 message (this flaked once under full-suite load).
    def sticky_error():
        return [s for s in harness.diagnostics if s.name == "dexmart/hi14_canopen" and s.level == DiagnosticStatus.ERROR]
    assert _wait_for(sticky_error)
    assert imu._rx_failed                                          # the flag itself, not only a message that may predate clear()
    status = sticky_error()[-1]
    assert "restart" in status.message and "bus vanished" in status.message


def test_joint_states_stamp_is_the_feedback_receive_time(harness):
    """/joint_states carries the receive time of the newest feedback frame, not the publish time."""
    from types import SimpleNamespace

    record = lambda name, at: SimpleNamespace(config=SimpleNamespace(joint_name=name),   # noqa: E731
                                              state=SimpleNamespace(last_feedback_time=at))
    motor = harness.motor
    before = motor.get_clock().now().nanoseconds
    stamp = motor._feedback_stamp(["A", "B"], [record("A", time.monotonic() - 0.030),
                                               record("B", time.monotonic() - 0.012), record("C", time.monotonic())])
    after = motor.get_clock().now().nanoseconds
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    assert before - 20_000_000 <= stamp_ns <= after - 10_000_000   # about 12 ms old: B is the newest of A and B
    # A stub, not the harness node: its own publish timer also calls _feedback_stamp and would replace the cache.
    stub = SimpleNamespace(get_clock=motor.get_clock, runtime=motor.runtime)
    newest = [record("A", 5.0), record("B", 6.0)]
    first = type(motor)._feedback_stamp(stub, ["A", "B"], newest)
    time.sleep(0.01)
    assert type(motor)._feedback_stamp(stub, ["A", "B"], newest) == first   # same frame, same stamp
