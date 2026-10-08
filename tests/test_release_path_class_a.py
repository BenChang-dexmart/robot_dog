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
