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
from can_control.ros2.cia402_runtime import Cia402MotorRuntime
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
    with pytest.raises(MotorRuntimeError, match="max_position_step_rad"):  # 21.2 deg from the feedback: the staged target was never sent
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
        world.step(0.02)        # the 50 Hz scheduler sends each target: the limit is measured from the last SENT p
        world.feedback()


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


# --- virtual CAN (vcan): administratively UP is healthy; no bitrate, controller state or listen-only flag ----------
VIRTUAL_UP = dict(operstate="UP", bitrate=None, expected_bitrate=1_000_000, can_state=None, listen_only=None,
                  virtual=True)


@pytest.mark.parametrize("policy, ready", [("FD_ONLY", True), ("MOTION", True), ("RX_ONLY", False)])
def test_virtual_bus_that_is_up_is_transmit_ready_under_fd_and_motion_only(policy, ready):
    world = _world(policy=policy)
    assert world.rt.set_bus_health(**VIRTUAL_UP) is ready
    assert world.rt.bus_healthy is True
    assert world.rt.metrics().bus_state == "VIRTUAL"


def test_virtual_bus_passes_only_fd_under_fd_only():
    world = _world(policy="FD_ONLY")
    world.rt.set_bus_health(**VIRTUAL_UP)
    world.bus.sent.clear()
    world.rt._send_locked(6, FD)
    for payload in NON_FD_PAYLOADS:
        with pytest.raises(MotorRuntimeError):
            world.rt._send_locked(6, payload)
    assert world.bus.sent == [(6, FD)]


def test_same_arguments_without_virtual_flag_stay_unhealthy():
    world = _world(policy="MOTION")
    assert world.rt.set_bus_health(**{**VIRTUAL_UP, "virtual": False}) is False
    assert world.rt.bus_healthy is False


def test_virtual_bus_that_is_down_is_not_healthy():
    world = _world(policy="MOTION")
    assert world.rt.set_bus_health(**{**VIRTUAL_UP, "operstate": "DOWN"}) is False
    assert world.rt.bus_healthy is False
    assert world.rt.metrics().transmit_ready is False


# --- virtual bus: a vcan send always succeeds, so an FD that releases an armed motor is confirmed only by feedback
# that comes at least _FD_CONFIRM_MIN_S after the first FD (replies to MIT frames still in flight do not count) -----
def _fd_count(world) -> int:
    return sum(1 for payload in world.payloads() if payload == FD)


def test_virtual_fd_stays_pending_and_is_retried_until_feedback():
    world = _world(policy="MOTION")
    world.rt.set_bus_health(**VIRTUAL_UP)
    world.enable()                                       # armed: the driver put the motor into motor mode
    world.rt.disable_motor("FR_calf")
    assert _fd_count(world) == 1 and world.rt.metrics().fd_pending_ids == (6,)
    for _ in range(5):                                   # 0.11 s steps, no feedback: one FD per 10 Hz retry
        world.step(0.11)
    assert _fd_count(world) == 6 and world.rt.metrics().fd_pending_ids == (6,)
    world.feedback()                                     # 0.55 s after the first FD: confirms it
    assert world.rt.metrics().fd_pending_ids == () and world.rt._armed == set()
    world.bus.sent.clear()
    for _ in range(3):
        world.step(0.11)
    assert _fd_count(world) == 0


def test_virtual_feedback_from_before_the_fd_does_not_confirm_it():
    world = _world(policy="MOTION")
    world.rt.set_bus_health(**VIRTUAL_UP)
    world.enable()                                       # feedback at t = 100.0
    world.t += 0.1
    world.rt.disable_motor("FR_calf")                    # FD at t = 100.1
    world.step(0.11)
    assert world.rt.metrics().fd_pending_ids == (6,)


def test_virtual_feedback_within_50_ms_of_the_first_fd_does_not_confirm():
    """A reply to an MIT frame that was in flight when the FD went out arrives a few ms later: not a confirmation."""

    world = _world(policy="MOTION")
    world.rt.set_bus_health(**VIRTUAL_UP)
    world.enable()
    world.rt.disable_motor("FR_calf")                    # first FD at t = 100.0
    world.t += 0.01
    world.feedback()
    assert world.rt.metrics().fd_pending_ids == (6,)
    world.step(0.11)                                     # t = 100.12: the first retry goes out
    assert _fd_count(world) == 2                         # the first FD and one retry (enable() cleared nothing here)
    world.feedback()                                     # 0.12 s after the first FD: confirms, retries stop
    assert world.rt.metrics().fd_pending_ids == ()
    world.bus.sent.clear()
    for _ in range(3):
        world.step(0.11)
    assert _fd_count(world) == 0


def test_virtual_re_enable_stops_fd_retries():
    world = _world(policy="MOTION")
    world.rt.set_bus_health(**VIRTUAL_UP)
    world.enable()
    world.rt.disable_motor("FR_calf")
    assert world.rt.metrics().fd_pending_ids == (6,)
    world.rt.enable_motor("FR_calf")
    world.bus.sent.clear()
    for _ in range(3):
        world.feedback()
        world.step(0.11)
    assert _fd_count(world) == 0 and world.rt.metrics().fd_pending_ids == ()


def test_virtual_discovery_sweep_leaves_nothing_pending():
    """Ids that were never armed keep the single-send behaviour: a sweep over 1..15 owes no retries."""

    world = _world(policy="FD_ONLY")
    world.rt.set_bus_health(**VIRTUAL_UP)
    world.bus.sent.clear()
    world.rt._running.set()
    world.rt._discovery_loop(0.0)
    assert _fd_count(world) == 15
    assert world.rt.metrics().fd_pending_ids == () and world.rt._fd_unconfirmed == {}


def test_virtual_fd_owed_in_the_same_tick_is_not_sent_twice():
    world = _world(policy="MOTION")
    world.rt.set_bus_health(**VIRTUAL_UP)
    world.enable()
    world.rt.disable_motor("FR_calf")                    # FD sent, still armed and pending
    world.bus.sent.clear()
    with world.rt._lock:
        world.rt._send_owed_fd_locked()
    assert _fd_count(world) == 0 and 6 in world.rt._armed


def test_virtual_rx_only_sends_nothing_on_disable():
    world = _world(policy="RX_ONLY")
    assert world.rt.set_bus_health(**VIRTUAL_UP) is False
    world.bus.sent.clear()
    world.rt.disable_motor("FR_calf")
    for _ in range(3):
        world.step(0.1)
    assert world.bus.sent == [] and world.rt.metrics().fd_pending_ids == ()


# --- motor_protocol=cia402 (2026-10-16): the CiA402 TX fence, frame by frame (Cia402MotorRuntime._send_locked) ---------
# FD_ONLY: SDO expedited uploads only. MOTION: uploads, plus expedited downloads to 6040h, 6060h, 607Ah, 6081h, 6083h,
# 6084h only. NMT, SYNC, PDO, node 0, COB >= 0x680, DLC != 8, FD, FC, FE and MIT frames are refused under every policy.
def _cia402_armed(policy: str | None):
    runtime = Cia402MotorRuntime(default_motor_configs(), backend="socketcan", interface="can0", tx_policy=policy,
                                 clock=lambda: 100.0)
    transport = RecordingTransport()
    runtime._transport = transport
    runtime._transmit_ready = True
    return runtime, transport


def test_cia402_default_policy_is_rx_only():
    assert Cia402MotorRuntime(default_motor_configs(), backend="socketcan", interface="can0").tx_policy == "RX_ONLY"


@pytest.mark.parametrize("policy", ["motion_please", "", "ALL", "FD", "motion", " MOTION", "MOTION ", "fd_only"])
def test_cia402_unknown_policy_is_rejected(policy):
    with pytest.raises(MotorRuntimeError):
        Cia402MotorRuntime(default_motor_configs(), backend="socketcan", interface="can0", tx_policy=policy)


_UP = {"FD_ONLY", "MOTION"}   # SDO upload requests
_DOWN = {"MOTION"}            # allowlisted expedited downloads
_NONE: set = set()
CIA402_MATRIX = [
    ("upload 1000h node 1 (discovery)", 0x601, bytes.fromhex("40 00 10 00 00 00 00 00"), _UP),
    ("upload 6041h node 6 (statusword)", 0x606, bytes.fromhex("40 41 60 00 00 00 00 00"), _UP),
    ("upload 6064h node 6 (position)", 0x606, bytes.fromhex("40 64 60 00 00 00 00 00"), _UP),
    ("upload node 127 (top of the SDO range)", 0x67F, bytes.fromhex("40 41 60 00 00 00 00 00"), _UP),
    ("download 6040h 0x06 (shutdown)", 0x606, bytes.fromhex("2B 40 60 00 06 00 00 00"), _DOWN),
    ("download 6040h 0x07 (switch on)", 0x606, bytes.fromhex("2B 40 60 00 07 00 00 00"), _DOWN),
    ("download 6040h 0x0F (enable operation)", 0x606, bytes.fromhex("2B 40 60 00 0F 00 00 00"), _DOWN),
    ("download 6040h 0x3F (set-point)", 0x606, bytes.fromhex("2B 40 60 00 3F 00 00 00"), _DOWN),
    ("download 6040h 0x02 (quick stop)", 0x606, bytes.fromhex("2B 40 60 00 02 00 00 00"), _DOWN),
    ("download 6040h 0x00 (disable voltage)", 0x606, bytes.fromhex("2B 40 60 00 00 00 00 00"), _DOWN),
    ("download 6060h = 1 (profile position)", 0x606, bytes.fromhex("2F 60 60 00 01 00 00 00"), _DOWN),
    ("download 607Ah target", 0x606, bytes.fromhex("23 7A 60 00 E8 03 00 00"), _DOWN),
    ("download 6081h profile velocity", 0x606, bytes.fromhex("23 81 60 00 E8 03 00 00"), _DOWN),
    ("download 6083h profile accel", 0x606, bytes.fromhex("23 83 60 00 D0 07 00 00"), _DOWN),
    ("download 6084h profile decel", 0x606, bytes.fromhex("23 84 60 00 D0 07 00 00"), _DOWN),
    ("download 6041h (read-only status word)", 0x606, bytes.fromhex("2B 41 60 00 00 00 00 00"), _NONE),
    ("download 1010h:01 store parameters", 0x606, bytes.fromhex("23 10 10 01 73 61 76 65"), _NONE),
    ("download 607Bh (not on the list)", 0x606, bytes.fromhex("23 7B 60 00 00 00 00 00"), _NONE),
    ("download 0x22 (not expedited) to 607Ah", 0x606, bytes.fromhex("22 7A 60 00 E8 03 00 00"), _NONE),
    ("upload with DLC 7", 0x606, bytes.fromhex("40 41 60 00 00 00 00"), _NONE),
    ("FD payload on id 6", 0x606, bytes.fromhex("FF FF FF FF FF FF FF FD"), _NONE),
    ("FC payload on id 6", 0x606, bytes.fromhex("FF FF FF FF FF FF FF FC"), _NONE),
    ("FE payload on id 6", 0x606, bytes.fromhex("FF FF FF FF FF FF FF FE"), _NONE),
    ("MIT command frame on id 6", 0x016, bytes.fromhex("7F FF 81 F0 00 33 37 FF"), _NONE),
    ("NMT start node 6", 0x000, bytes.fromhex("01 06"), _NONE),
    ("NMT pre-operational node 0", 0x000, bytes.fromhex("80 00"), _NONE),
    ("SYNC", 0x080, bytes(0), _NONE),
    ("RPDO 0x206", 0x206, bytes.fromhex("0F 00 E8 03 00 00 00 00"), _NONE),
    ("TPDO 0x186", 0x186, bytes(8), _NONE),
    ("node 0 upload (COB 0x600)", 0x600, bytes.fromhex("40 41 60 00 00 00 00 00"), _NONE),
    ("COB 0x680 with an SDO payload", 0x680, bytes.fromhex("40 41 60 00 00 00 00 00"), _NONE),
]


@pytest.mark.parametrize("policy", ["RX_ONLY", "FD_ONLY", "MOTION"])
@pytest.mark.parametrize("label, arbitration_id, payload, allowed", CIA402_MATRIX, ids=[row[0] for row in CIA402_MATRIX])
def test_cia402_fence_matrix(policy, label, arbitration_id, payload, allowed):
    runtime, transport = _cia402_armed(policy)
    if policy in allowed:
        runtime._send_locked(arbitration_id, payload)
        assert transport.sent == [(arbitration_id, bytes(payload))]
    else:
        with pytest.raises(MotorRuntimeError):
            runtime._send_locked(arbitration_id, payload)
        assert transport.sent == []
