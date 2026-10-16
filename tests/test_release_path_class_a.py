"""Offline (mock/fake transport): driver release path, class A segment of the 2026-10-05 goal.

1a explicit Disable always sends FD; 1b Enable needs a fully commissioned slot; 1c VELOCITY needs kp == 0;
1d release outcome and armed IDs are visible; 1e ERROR-WARNING behaviour is pinned (operator option B).
Not hardware verification.
"""

from __future__ import annotations

from dataclasses import replace

import pytest

from can_control.motor_model import ControlMode, MotorCommand
from can_control.panel_safety import PanelSafetyError, validate_motor_command
from can_control.ros2.motor_runtime import MotorRuntimeError

from test_enable_keepalive import FC, FD, World
from test_hold_release_timeout import _bus, _hold_for
from test_tx_policy_fence import VIRTUAL_UP

HOLD = MotorCommand(mode=ControlMode.RAW_MIT, position=0.1, velocity=0.0, kp=2.9, kd=1.0, torque_ff=0.0)


# --- 1a -------------------------------------------------------------------------------------------------------
def test_explicit_disable_sends_fd_even_when_an_fd_already_went_out():
    world = World()
    world.enable()
    world.rt.disable_motor("FR_calf")
    assert world.payloads() == [FD]
    world.t += 0.2
    world.rt.disable_motor("FR_calf")                       # second explicit Disable: the drive may be enabled again
    assert world.payloads() == [FD, FD]


def test_disabled_command_sends_fd_every_time():
    world = World()
    world.enable()
    off = MotorCommand(mode=ControlMode.DISABLED)
    world.rt.apply_command("FR_calf", off)
    world.t += 0.2
    world.rt.apply_command("FR_calf", off)
    assert world.payloads() == [FD, FD]


def test_explicit_fd_is_rate_limited_to_10_hz_per_id():
    """A GUI hold that re-stages DISABLED at 20 Hz must not send FD at 20 Hz (review 2026-10-05)."""

    world = World()
    world.enable()
    off = MotorCommand(mode=ControlMode.DISABLED)
    for _ in range(20):                                     # 1 s at 20 Hz
        world.rt.apply_command("FR_calf", off)
        world.t += 0.05
    assert 1 <= world.payloads().count(FD) <= 10             # float steps may skip a slot, never exceed 10 Hz


def test_explicit_disable_on_a_degraded_bus_sends_fd_at_once():
    """ERROR-PASSIVE still transmits: a release must not wait for ERROR-ACTIVE (audit 2026-10-07 #5, 2026-10-08)."""

    world = World()
    world.enable()
    _bus(world, "ERROR-PASSIVE")
    world.bus.sent.clear()
    world.rt.disable_motor("FR_calf")
    assert world.payloads() == [FD] and 6 not in world.rt._armed


def test_explicit_disable_while_the_bus_is_off_is_owed_and_sent_when_it_recovers():
    world = World()
    world.enable()
    _bus(world, "BUS-OFF")
    world.bus.sent.clear()
    world.rt.disable_motor("FR_calf")
    assert world.payloads() == [] and 6 in world.rt._armed
    _bus(world, "ERROR-ACTIVE")
    world.step(0.02)
    assert world.payloads() == [FD]


def test_scheduler_still_coalesces_its_own_duplicate_fd():
    world = World()
    world.enable()
    world.rt.disable_motor("FR_calf")
    world.bus.sent.clear()
    for _ in range(10):
        world.step(0.02)
        world.feedback()
    assert world.payloads() == []


# --- 1b -------------------------------------------------------------------------------------------------------
def _world_with(**over) -> World:
    world = World()
    world.rt.manager.records[6].config = replace(world.rt.manager.records[6].config, **over)
    world.feedback()
    return world


@pytest.mark.parametrize("field,over", [
    ("mapping_confirmed", {"mapping_confirmed": False}),
    ("min_position", {"min_position": None, "max_position": None}),   # the model refuses one without the other
    ("max_velocity", {"max_velocity": None}), ("max_torque", {"max_torque": None}),
    ("max_kp", {"max_kp": None}), ("max_kd", {"max_kd": None}),
])
def test_enable_refused_for_an_uncommissioned_slot(field, over):
    world = _world_with(**over)
    with pytest.raises(MotorRuntimeError, match=field):
        world.rt.enable_motor("FR_calf")
    assert world.payloads() == [] and not world.requested()


def test_enable_accepted_for_a_commissioned_slot():
    world = _world_with()
    world.rt.enable_motor("FR_calf")
    assert world.payloads() == [FC]


# --- 1c -------------------------------------------------------------------------------------------------------
def test_velocity_with_nonzero_kp_is_refused():
    world = World()
    world.enable()
    config = world.rt.manager.records[6].config
    state = world.rt.manager.records[6].state
    command = MotorCommand(mode=ControlMode.VELOCITY, position=0.0, velocity=0.1, kp=1.0, kd=1.0, torque_ff=0.0)
    with pytest.raises(PanelSafetyError, match="kp"):
        validate_motor_command(config, command, state, estop_latched=False, feedback_timeout_s=0.35, now=world.t)


# --- 1d -------------------------------------------------------------------------------------------------------
def test_release_status_reports_whether_fd_can_go_out():
    world = World()
    world.enable()
    assert world.rt.release_status() == "sent"
    _bus(world, "ERROR-PASSIVE")
    assert world.rt.release_status() == "sent"          # FD still goes out on a degraded bus
    _bus(world, "BUS-OFF")
    assert world.rt.release_status() == "bus_not_ready"
    rx = World(policy="RX_ONLY")
    assert rx.rt.release_status() == "blocked_by_policy"


def test_release_status_is_pending_while_an_fd_retry_is_open():
    world = World()
    world.enable()
    world.rt._fd_pending.add(6)
    assert world.rt.release_status() == "pending"


def test_release_status_pending_is_per_id():
    world = World()
    world.enable()
    world.rt._fd_pending.add(9)                      # another motor owes FD
    assert world.rt.release_status("FR_calf") == "sent"
    assert world.rt.release_status() == "pending"
    world.rt._fd_pending.add(6)
    assert world.rt.release_status("FR_calf") == "pending"


def test_release_status_virtual_bus_sent_fd_awaiting_feedback_is_unconfirmed():
    """vcan: the FD went out but no feedback has confirmed it yet: 'unconfirmed', not 'pending' (not 'not sent')."""
    world = World(policy="MOTION")
    world.rt.set_bus_health(**VIRTUAL_UP)
    world.enable()
    world.rt.disable_motor("FR_calf")
    assert world.payloads() == [FD] and world.rt.metrics().fd_pending_ids == (6,)   # retry still owed
    assert world.rt.release_status() == "unconfirmed"
    assert world.rt.release_status("FR_calf") == "unconfirmed"


def test_release_status_virtual_bus_becomes_sent_once_feedback_confirms_the_fd():
    world = World(policy="MOTION")
    world.rt.set_bus_health(**VIRTUAL_UP)
    world.enable()
    world.rt.disable_motor("FR_calf")
    world.step(0.11)                                     # 0.11 s later: no feedback yet, a retry goes out
    assert world.rt.release_status() == "unconfirmed"
    world.feedback()                                     # >= 50 ms after the first FD: confirms it
    assert world.rt.metrics().fd_pending_ids == ()
    assert world.rt.release_status() == "sent" and world.rt.release_status("FR_calf") == "sent"


def test_release_status_virtual_bus_send_that_raised_stays_pending_after_an_earlier_sent_fd():
    """Safety floor: a sent-but-unconfirmed FD must not hide a later send that raised (review 2026-10-13)."""
    world = World(policy="MOTION")
    world.rt.set_bus_health(**VIRTUAL_UP)
    world.enable()
    world.rt.disable_motor("FR_calf")                    # first FD goes out: unconfirmed
    assert world.rt.release_status() == "unconfirmed"

    def broken_send(arbitration_id, payload):
        raise OSError("vcan write failed")
    world.bus.send = broken_send                         # every later send raises
    for _ in range(3):
        world.step(0.11)                                 # 10 Hz retries, all raise
    world.rt.disable_motor("FR_calf")                    # explicit Disable again
    assert world.rt.metrics().fd_pending_ids == (6,)
    assert world.rt.release_status() == "pending"
    assert world.rt.release_status("FR_calf") == "pending"


def test_release_status_returned_strings_are_ranked_and_have_a_reply_text():
    """Every string release_status can return is known to the multi-bus rank and to motor_node's reply texts.

    Read from the source (ast): motor_node imports rclpy, which the offline suite does not have.
    """
    import ast
    from pathlib import Path

    from can_control.ros2.multibus_runtime import MultiBusMotorRuntime

    root = Path(__file__).resolve().parents[1] / "can_control" / "ros2"

    def function(path: Path, name: str) -> ast.FunctionDef:
        return next(n for n in ast.walk(ast.parse(path.read_text())) if isinstance(n, ast.FunctionDef) and n.name == name)

    returned = {
        c.value
        for node in ast.walk(function(root / "motor_runtime.py", "release_status"))
        if isinstance(node, ast.Return)
        for c in ast.walk(node.value)
        if isinstance(c, ast.Constant) and isinstance(c.value, str)
    }
    texts = {
        k.value
        for node in ast.walk(function(root / "motor_node.py", "_release_message"))
        if isinstance(node, ast.Dict)
        for k in node.keys
        if isinstance(k, ast.Constant)
    }
    assert returned == {"mock", "blocked_by_policy", "bus_not_ready", "pending", "unconfirmed", "sent"}
    assert returned <= set(MultiBusMotorRuntime._RELEASE_RANK)
    assert returned <= texts
    rank = MultiBusMotorRuntime._RELEASE_RANK
    assert rank.index("sent") < rank.index("unconfirmed") < rank.index("pending")


def test_cia402_release_reply_names_controlword_not_fd():
    """motor_node._release_message: a cia402 pending Disable names 6041h, not FD; MIT keeps its FD text, mock is shared.

    Read from the source (ast) and run with a stand-in self: motor_node imports rclpy, which the offline suite does not have.
    """
    import ast
    import types
    from pathlib import Path

    root = Path(__file__).resolve().parents[1] / "can_control" / "ros2"
    fn = next(n for n in ast.walk(ast.parse((root / "motor_node.py").read_text()))
              if isinstance(n, ast.FunctionDef) and n.name == "_release_message")
    scope: dict = {}
    exec(compile(ast.Module(body=[fn], type_ignores=[]), "motor_node.py", "exec"), scope)
    release = scope["_release_message"]
    cia402, mit = types.SimpleNamespace(_motor_protocol="cia402"), types.SimpleNamespace(_motor_protocol="mit")

    pending = release(cia402, "pending", "Disable")
    assert "6041h" in pending and "FD" not in pending
    assert "FD 未送出" in release(mit, "pending", "Disable")
    assert release(cia402, "mock", "Disable") == release(mit, "mock", "Disable")


def test_refused_enable_leaves_the_safe_poll_running():
    world = _world_with(mapping_confirmed=False)
    world.rt._safe_poll_active = True
    world.rt._safe_poll_stop.clear()
    with pytest.raises(MotorRuntimeError, match="mapping_confirmed"):
        world.rt.enable_motor("FR_calf")
    assert world.rt.safe_poll_active is True and not world.rt._safe_poll_stop.is_set()


def test_metrics_report_armed_ids_and_clear_them_after_fd():
    world = World()
    world.enable()
    assert world.rt.metrics().armed_ids == (6,)
    world.rt.disable_motor("FR_calf")
    assert world.rt.metrics().armed_ids == ()


# --- 1e (operator 2026-10-08 replaces option B: a degraded bus releases at once, MIT stays locked) -----------------
@pytest.mark.parametrize("state", ["ERROR-WARNING", "ERROR-PASSIVE"])
def test_degraded_bus_locks_mit_clears_enable_and_sends_one_fd(state):
    world = World()
    world.enable()
    _hold_for(world, 0.3)
    world.bus.sent.clear()
    _bus(world, state)
    assert world.rt.metrics().transmit_ready is False and not world.requested()
    for _ in range(10):
        world.step(0.02)
    assert world.payloads() == [FD] and world.rt._armed == set()   # no MIT, no keep-alive FC, one FD
    with pytest.raises(MotorRuntimeError):
        world.rt.enable_motor("FR_calf")


def test_degraded_bus_send_path_passes_fd_only():
    world = World()
    world.enable()
    _bus(world, "ERROR-PASSIVE")
    world.bus.sent.clear()
    for payload in (FC, bytes.fromhex("7F FF 81 F0 00 33 37 FF")):
        with pytest.raises(MotorRuntimeError, match="interlock"):
            world.rt._send_locked(6, payload)
    world.rt._send_locked(6, FD)
    assert world.payloads() == [FD]


# --- 3c (set_mapping never confirms) ---------------------------------------------------------------------------
def test_set_mapping_never_sets_mapping_confirmed():
    world = World()
    assert world.rt.manager.records[6].config.mapping_confirmed is True        # fixture slot is commissioned
    world.rt.configure_motor_mapping(6, 6, "FR_calf")                          # what /motor/set_mapping calls
    assert world.rt.manager.records[6].config.mapping_confirmed is False
    world.feedback()
    with pytest.raises(MotorRuntimeError, match="mapping_confirmed"):
        world.rt.enable_motor("FR_calf")
    world.rt.configure_motor_mapping(6, 6, "FR_calf", mapping_confirmed=True)  # only an explicit caller (rollback, tests)
    assert world.rt.manager.records[6].config.mapping_confirmed is True
