"""Offline: the TX policy fence (MitMotorRuntime._send_locked) and the safe launch defaults.

Fake transport; no SocketCAN and no hardware. A fully passing session that runs every test here writes the fence
stamp (can_control/fence_stamp.py) that the PreToolUse guard requires before a socketcan motor launch.
"""

from __future__ import annotations

import re
from dataclasses import replace

import pytest

from can_control import fence_stamp
from can_control.motor_model import MotorModelError, default_motor_configs, load_motor_configs, validate_motor_configs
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
    runtime._fd_ready = True
    runtime._bus_healthy = True
    return runtime, transport


def test_socketcan_default_policy_is_rx_only():
    runtime = MitMotorRuntime(default_motor_configs(), backend="socketcan", interface="can0")
    assert runtime.tx_policy == "RX_ONLY"


# Exact strings only: a folded spelling ("motion", " FD_ONLY") must not select a TX policy (audit 2026-10-07 A#2).
@pytest.mark.parametrize("policy", ["motion_please", "", "ALL", "FD", "motion", "Motion", " MOTION",
                                    "MOTION ", "fd_only", "rx_only"])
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
    runtime._fd_ready = True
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


def test_repeated_joint_name_is_refused():
    """Disable by joint_name must stay unambiguous, or a held joint could not be released on its own."""

    configs = [replace(c, joint_name="Joint 01") if c.slot_index == 11 else c for c in default_motor_configs()]
    with pytest.raises(MotorModelError, match="joint_name"):
        validate_motor_configs(configs)


def test_the_repo_motor_config_still_loads():
    assert len(load_motor_configs(ROOT / "config/motors.json")) == 12


# --- 2026-10-08 (audit 2026-10-07 #5, #6): degraded bus still releases; staged targets move in bounded steps ------
def _world(**kwargs):
    from test_enable_keepalive import World   # one fixture for the driver tests (slot 6, feedback p ~ 0)

    return World(**kwargs)


def _hold(p):
    from can_control.motor_model import ControlMode, MotorCommand

    return MotorCommand(mode=ControlMode.POSITION, position=p, velocity=0.0, kp=2.9, kd=1.0, torque_ff=0.0)


@pytest.mark.parametrize("state", ["ERROR-WARNING", "ERROR-PASSIVE"])
def test_degraded_bus_passes_fd_and_blocks_everything_else(state):
    world = _world()
    world.rt.set_bus_health(operstate="UP", bitrate=1_000_000, expected_bitrate=1_000_000, can_state=state,
                            listen_only=False)
    world.bus.sent.clear()
    for payload in NON_FD_PAYLOADS:
        with pytest.raises(MotorRuntimeError):
            world.rt._send_locked(6, payload)
    world.rt._send_locked(6, FD)
    assert world.bus.sent == [(6, FD)]


@pytest.mark.parametrize("state, listen_only, operstate, bitrate", [
    ("BUS-OFF", False, "UP", 1_000_000), ("STOPPED", False, "UP", 1_000_000), ("ERROR-PASSIVE", True, "UP", 1_000_000),
    ("ERROR-PASSIVE", False, "DOWN", 1_000_000), ("ERROR-PASSIVE", False, "UP", 500_000),
])
def test_bus_off_or_listen_only_blocks_fd_too(state, listen_only, operstate, bitrate):
    world = _world()
    world.rt.set_bus_health(operstate=operstate, bitrate=bitrate, expected_bitrate=1_000_000, can_state=state,
                            listen_only=listen_only)
    world.bus.sent.clear()
    with pytest.raises(MotorRuntimeError):
        world.rt._send_locked(6, FD)
    assert world.bus.sent == []


def test_staged_position_step_is_bounded():
    world = _world()
    world.enable()
    p0 = world.rt.manager.records[6].state.position_rad
    with pytest.raises(MotorRuntimeError, match="max_position_step_rad"):   # first command: from the feedback
        world.rt.apply_command("FR_calf", _hold(p0 - 0.2))
    world.rt.apply_command("FR_calf", _hold(p0))
    world.rt.apply_command("FR_calf", _hold(p0 - 0.17))                   # 9.7 deg: accepted
    with pytest.raises(MotorRuntimeError, match="max_position_step_rad"):  # 11.5 deg from the staged target
        world.rt.apply_command("FR_calf", _hold(p0 - 0.17 - 0.2))
    assert world.rt.manager.records[6].command.position == pytest.approx(p0 - 0.17)


def test_stagings_between_two_ticks_cannot_walk_the_target_away():
    """The reference is the last MIT position that went out, not the last staged target (review 2026-10-08)."""

    world = _world()
    world.enable()
    p0 = world.rt.manager.records[6].state.position_rad
    world.rt.apply_command("FR_calf", _hold(p0))
    world.step(0.02)                                                      # p0 goes out
    world.rt.apply_command("FR_calf", _hold(p0 - 0.17))
    with pytest.raises(MotorRuntimeError, match="max_position_step_rad"):  # 19.5 deg from what the drive has
        world.rt.apply_command("FR_calf", _hold(p0 - 0.34))
    world.step(0.02)                                                      # p0 - 0.17 goes out
    world.feedback()
    world.rt.apply_command("FR_calf", _hold(p0 - 0.34))


def test_gui_ramp_passes_the_step_limit():
    """15 deg/s at 20 Hz (0.75 deg per staged target), and a 0.25 s reply stall (several ticks at once), pass."""

    world = _world()
    world.enable()
    p = world.rt.manager.records[6].state.position_rad
    for jump in [0.75] * 10 + [0.75 * 6] + [0.75] * 4:
        p -= jump * 3.14159265 / 180
        world.rt.apply_command("FR_calf", _hold(p))


@pytest.mark.parametrize("side", ["max", "min"])
@pytest.mark.parametrize("offset, accepted", [(0.04, True), (0.06, False)])   # 2.3 deg / 3.4 deg past the limit
def test_enable_needs_the_feedback_within_3_deg_of_the_limits(offset, accepted, side):
    world = _world()
    world.feedback()
    record = world.rt.manager.records[6]
    record.state.position_rad = (record.config.max_position + offset if side == "max"
                                 else record.config.min_position - offset)
    world.bus.sent.clear()
    if accepted:
        world.rt.enable_motor("FR_calf")
        assert world.bus.sent == [(6, FC)]
    else:
        with pytest.raises(MotorRuntimeError, match="outside the safety range"):
            world.rt.enable_motor("FR_calf")
        assert world.bus.sent == [] and not record.state.requested_enable
