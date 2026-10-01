"""Offline: the TX policy fence (MitMotorRuntime._send_locked) and the safe launch defaults.

Fake transport; no SocketCAN and no hardware. A fully passing session that runs every test here writes the fence
stamp (can_control/fence_stamp.py) that the PreToolUse guard requires before a socketcan motor launch.
"""

from __future__ import annotations

import re
from dataclasses import replace

import pytest

from can_control import fence_stamp
from can_control.motor_model import default_motor_configs
from can_control.ros2.motor_runtime import MitMotorRuntime, MotorRuntimeError
from can_control.ros2.multibus_runtime import MultiBusMotorRuntime

ROOT = fence_stamp.PROJECT_ROOT
FD = bytes.fromhex("FF FF FF FF FF FF FF FD")
FC = bytes.fromhex("FF FF FF FF FF FF FF FC")
FE = bytes.fromhex("FF FF FF FF FF FF FF FE")
MIT_COMMAND = bytes.fromhex("7F FF 81 F0 00 33 37 FF")  # the Motor 6 regression vector (p=0, v=+1, Kd=1)
NON_FD_PAYLOADS = [FC, FE, MIT_COMMAND, bytes(8), bytes.fromhex("FF FF FF FF FF FF FF")]


class RecordingTransport:
    def __init__(self) -> None:
        self.sent: list[tuple[int, bytes]] = []

    def send(self, arbitration_id: int, payload: bytes) -> None:
        self.sent.append((arbitration_id, bytes(payload)))

    def receive(self, timeout: float | None = 0.0):
        return None

    def close(self) -> None:
        pass


def _armed_runtime(policy: str | None):
    runtime = MitMotorRuntime(default_motor_configs(), backend="socketcan", interface="can0", tx_policy=policy,
                              clock=lambda: 100.0)
    transport = RecordingTransport()
    runtime._transport = transport
    runtime._transmit_ready = True
    runtime._bus_healthy = True
    return runtime, transport


def test_socketcan_default_policy_is_rx_only():
    runtime = MitMotorRuntime(default_motor_configs(), backend="socketcan", interface="can0")
    assert runtime.tx_policy == "RX_ONLY"


@pytest.mark.parametrize("policy", ["motion_please", "", "ALL", "FD"])
def test_unknown_policy_is_rejected(policy):
    with pytest.raises(MotorRuntimeError):
        MitMotorRuntime(default_motor_configs(), backend="socketcan", interface="can0", tx_policy=policy)


@pytest.mark.parametrize("payload", [FD, *NON_FD_PAYLOADS])
def test_rx_only_blocks_every_payload(payload):
    runtime, transport = _armed_runtime("RX_ONLY")
    with pytest.raises(MotorRuntimeError):
        runtime._send_locked(6, payload)
    assert transport.sent == []


def test_fd_only_passes_exit_motor_mode():
    runtime, transport = _armed_runtime("FD_ONLY")
    runtime._send_locked(6, FD)
    assert transport.sent == [(6, FD)]


@pytest.mark.parametrize("payload", NON_FD_PAYLOADS)
def test_fd_only_blocks_every_other_payload(payload):
    runtime, transport = _armed_runtime("FD_ONLY")
    with pytest.raises(MotorRuntimeError):
        runtime._send_locked(6, payload)
    assert transport.sent == []


@pytest.mark.parametrize("policy", ["RX_ONLY", "FD_ONLY"])
def test_enable_is_refused_without_motion_policy(policy):
    configs = [replace(c, enabled_in_config=True, mapping_confirmed=True) if c.slot_index == 6 else c
               for c in default_motor_configs()]
    runtime = MitMotorRuntime(configs, backend="socketcan", interface="can0", tx_policy=policy, clock=lambda: 100.0)
    runtime._transport = RecordingTransport()
    runtime._transmit_ready = True
    joint = next(r.config.joint_name for r in runtime.snapshots() if r.config.slot_index == 6)
    with pytest.raises(MotorRuntimeError):
        runtime.enable_motor(joint)
    assert runtime._transport.sent == []


@pytest.mark.parametrize("policy, expected", [(None, "RX_ONLY"), ("FD_ONLY", "FD_ONLY")])
def test_multibus_passes_the_policy_to_every_bus(policy, expected):
    runtime = MultiBusMotorRuntime(default_motor_configs(), buses={"front": "can0", "rear": "can1"},
                                   backend="socketcan", tx_policy=policy)
    assert {bus.tx_policy for bus in runtime.buses.values()} == {expected}


def test_launch_defaults_are_mock_and_rx_only():
    text = (ROOT / "ros2_ws/src/dexmart_bringup/launch/system.launch.py").read_text(encoding="utf-8")
    assert re.search(r'DeclareLaunchArgument\("backend", default_value="mock"', text)
    assert re.search(r'DeclareLaunchArgument\("motor_tx_policy", default_value="RX_ONLY"', text)


def test_driver_node_defaults_are_mock_and_rx_only():
    text = (ROOT / "can_control/ros2/motor_node.py").read_text(encoding="utf-8")
    assert 'declare_parameter("backend", "mock")' in text
    assert 'declare_parameter("motor_tx_policy", "RX_ONLY")' in text


def test_system_yaml_sets_no_tx_policy_and_no_hardware_backend():
    text = (ROOT / "ros2_ws/src/dexmart_bringup/config/system.yaml").read_text(encoding="utf-8")
    code = "\n".join(line.split("#", 1)[0] for line in text.splitlines())
    assert "motor_tx_policy" not in code
    assert "socketcan" not in code.lower()
    assert re.search(r"^\s*backend:\s*mock\s*$", code, re.M)
