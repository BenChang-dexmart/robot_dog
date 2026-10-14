"""Offline: a released hold must end with FD within the command timeout, also on a second Enable cycle.

Scope (mock/offline only): the first two tests show the normal release path works (it did before the retry
change as well, so they do not reproduce the 19 s gap). The rest cover TWO hypotheses for the gap: a failed FD
send that was never retried, and a status read that cleared requested_enable without an FD (``_armed``, tests at
the end). The root cause of the 2026-10-01 gap is still UNKNOWN; do not read these as a fix verified on hardware.

Premise of the ``_armed`` hypothesis: after the hold is released the scheduler keeps sending MIT for up to the
0.35 s command timeout, so a status read can only win the race if the drive STOPS answering those MITs (a
phase sweep without the fix: 156/3600 missed FDs when it stops answering, 0/3600 when every MIT is answered).
Hardware must show which one happens (candump: does 0x16 follow each of the last MITs?).

2026-10-01 Gate C re-run (docs/evidence/2026-10-01_ros_gate_c2_120256_logs/ADDENDUM_2026-10-01_hold_release_gap.md):
the last MIT frame at 12:10:06.693 was followed by 19 s without any ID 6 TX until the shutdown FD. These tests
replay that sequence with a fake transport and a simulated clock (mock/offline, not hardware).
"""

from __future__ import annotations

from dataclasses import replace
import math
import threading

import pytest

from can_control.mit_codec import MITCommand, pack_control
from can_control.motor_model import ControlMode, MotorCommand
from can_control.ros2.motor_runtime import MitMotorRuntime, MotorRuntimeError

from test_enable_keepalive import FD, World, _configs  # tests/ is on sys.path under pytest

HOLD = MotorCommand(mode=ControlMode.RAW_MIT, position=0.1, velocity=0.0, kp=2.9, kd=1.0, torque_ff=0.0)


def _hold_for(world: World, seconds: float) -> None:
    """Re-stage the command at 20 Hz like the GUI hold, with the drive answering every frame."""

    for _ in range(int(seconds / 0.02)):
        world.rt.apply_command("FR_calf", HOLD)
        world.step(0.02)
        world.feedback()


def _release_and_wait(world: World, seconds: float = 1.0) -> list[bytes]:
    world.bus.sent.clear()
    for _ in range(int(seconds / 0.02)):
        world.step(0.02)
        world.feedback()          # feedback keeps arriving, as the idle drive may still answer
    return world.payloads()


def test_released_hold_ends_with_fd_within_the_command_timeout():
    world = World(command_timeout_action="release")
    world.enable()
    _hold_for(world, 1.0)
    payloads = _release_and_wait(world)
    assert FD in payloads
    assert world.requested() is False


def test_released_hold_ends_with_fd_on_the_second_enable_cycle():
    world = World(command_timeout_action="release")
    world.enable()
    _hold_for(world, 1.0)
    world.rt.disable_motor("FR_calf")                  # operator Disable: FD, like 12:08:46
    world.bus.sent.clear()
    world.feedback()
    world.rt.enable_motor("FR_calf")                   # second Enable, like 12:09:18
    world.bus.sent.clear()
    _hold_for(world, 1.0)
    payloads = _release_and_wait(world)
    assert FD in payloads
    assert world.requested() is False


def _fail_fd(world: World, times: int) -> dict:
    """Make the next ``times`` FD sends raise (for example ENOBUFS), then recover."""

    state = {"left": times, "attempts": 0}
    delivered = world.bus.send

    def flaky(arbitration_id: int, payload: bytes) -> None:
        if bytes(payload) == FD:
            state["attempts"] += 1
            if state["left"] > 0:
                state["left"] -= 1
                raise OSError(105, "No buffer space available")
        delivered(arbitration_id, payload)

    world.bus.send = flaky  # type: ignore[method-assign]
    return state


def test_a_failed_fd_is_retried_until_it_goes_out():
    world = World(command_timeout_action="release")
    world.enable()
    _hold_for(world, 1.0)
    state = _fail_fd(world, times=3)
    payloads = _release_and_wait(world, seconds=2.0)
    assert state["attempts"] >= 4
    assert payloads.count(FD) == 1                      # delivered once, then no more FD
    assert world.rt._fd_pending == set()


def test_a_pending_fd_is_dropped_when_the_motor_is_enabled_again():
    world = World(command_timeout_action="release")
    world.enable()
    _hold_for(world, 1.0)
    _fail_fd(world, times=10_000)                       # the bus keeps refusing FD
    _release_and_wait(world, seconds=0.5)
    assert world.rt._fd_pending == {6}
    world.rt.enable_motor("FR_calf")                    # operator enables again (FC goes out)
    world.bus.sent.clear()
    _release_and_wait(world, seconds=0.5)
    assert FD not in world.payloads()                   # never send FD to a motor that was enabled again
    assert world.rt._fd_pending == set()


def test_fd_retry_is_capped_at_ten_hertz():
    world = World(command_timeout_action="release")
    world.enable()
    _hold_for(world, 1.0)
    state = _fail_fd(world, times=10_000)
    state["attempts"] = 0
    _release_and_wait(world, seconds=2.0)
    assert state["attempts"] <= 2 * 10 + 4              # 2 s at <= 10 Hz plus the first attempts around the timeout


def test_a_pending_fd_is_visible_in_the_metrics_until_it_goes_out():
    world = World(command_timeout_action="release")
    world.enable()
    _hold_for(world, 1.0)
    state = _fail_fd(world, times=5)
    _release_and_wait(world, seconds=0.5)
    assert world.rt.metrics().fd_pending_ids == (6,)
    _release_and_wait(world, seconds=2.0)
    assert world.rt.metrics().fd_pending_ids == ()
    assert state["left"] == 0


def test_failed_fc_send_is_followed_by_fd():
    """FC send raised inside enable_motor: the FC may have left anyway, so an FD must follow (retried)."""

    import pytest

    from can_control.ros2.motor_runtime import MotorRuntimeError

    world = World()
    delivered = world.bus.send

    def fc_fails(arbitration_id: int, payload: bytes) -> None:
        if bytes(payload).endswith(b"\xfc"):
            raise OSError(105, "No buffer space available")
        delivered(arbitration_id, payload)

    world.feedback()
    world.bus.send = fc_fails  # type: ignore[method-assign]
    world.bus.sent.clear()
    with pytest.raises(MotorRuntimeError, match="Enable request failed"):
        world.rt.enable_motor("FR_calf")
    assert world.requested() is False
    assert FD in world.payloads()


def test_failed_fc_and_failed_fd_are_retried_by_the_scheduler():
    import pytest

    from can_control.ros2.motor_runtime import MotorRuntimeError

    world = World()
    world.feedback()
    delivered = world.bus.send
    state = {"fd_fail": 1}

    def flaky(arbitration_id: int, payload: bytes) -> None:
        b = bytes(payload)
        if b.endswith(b"\xfc"):
            raise OSError(105, "No buffer space available")
        if b == FD and state["fd_fail"] > 0:
            state["fd_fail"] -= 1
            raise OSError(105, "No buffer space available")
        delivered(arbitration_id, payload)

    world.bus.send = flaky  # type: ignore[method-assign]
    world.bus.sent.clear()
    with pytest.raises(MotorRuntimeError, match="Enable request failed"):
        world.rt.enable_motor("FR_calf")
    assert FD not in world.payloads()                   # first FD failed too
    world.feedback()
    world.step(0.2)
    assert FD in world.payloads()
    assert world.rt.metrics().fd_pending_ids == ()


# 2026-10-04 root-cause candidate for the 19 s gap (mock/offline; hardware reproduction still pending): a status
# read (``snapshots()``, called by the /motor_status publisher) runs ``mark_stale_motors``. When the feedback
# timeout expires a few ms before the scheduler's command-timeout tick, it cleared ``requested_enable`` without
# an FD and the scheduler then skipped the motor for good.


def _release_with_status_reads(world: World, tick_delay_ms: int, pub_ms: int, pub_phase_ms: int) -> None:
    """Hold at 20 Hz, then go silent (idle drive does not answer) while a publisher reads status."""

    for _ in range(50):
        world.rt.apply_command("FR_calf", HOLD)
        world.t += tick_delay_ms / 1000
        world.rt.step_scheduler_once(now=world.t)           # the MIT goes out
        world.t += 0.001
        world.feedback()                                    # the drive answers 1 ms later
        world.t += (19 - tick_delay_ms) / 1000
    world.bus.sent.clear()
    base = round(world.t * 1000)
    for ms in range(base + 1, base + 1501):
        world.t = ms / 1000
        if (ms - base) % 20 == 0:
            world.rt.step_scheduler_once(now=world.t)
        if (ms - pub_phase_ms) % pub_ms == 0:
            world.rt.snapshots()


def test_status_read_racing_the_command_timeout_still_ends_with_fd():
    for tick_delay_ms in range(0, 20):
        for pub_ms, pub_phase_ms in ((10, 9), (20, 3), (50, 39), (100, 39)):
            world = World(command_timeout_action="release")
            world.enable()
            _release_with_status_reads(world, tick_delay_ms, pub_ms, pub_phase_ms)
            assert FD in world.payloads(), (tick_delay_ms, pub_ms, pub_phase_ms)
            assert world.rt._armed == set()


def test_requested_enable_cleared_elsewhere_is_followed_by_fd_on_the_next_tick():
    """Any path that clears requested_enable without an FD (here the manager's stale marking) owes one."""

    world = World(command_timeout_action="release")
    world.enable()
    _hold_for(world, 0.5)
    world.t += 0.5                                          # drive silent, scheduler not yet run
    world.rt.manager.mark_stale_motors(now=world.t)
    assert world.requested() is False
    world.bus.sent.clear()
    world.step(0.02)
    assert world.payloads() == [FD]
    world.step(0.02)
    assert world.payloads() == [FD]                         # once, then quiet
    assert world.rt._armed == set()


def test_scheduler_never_sends_fd_to_a_motor_that_was_not_enabled():
    world = World()
    world.feedback()
    for _ in range(100):
        world.step(0.02)
    assert world.payloads() == []
    assert world.rt._armed == set()


def test_a_motor_enabled_again_is_not_sent_an_owed_fd():
    world = World(command_timeout_action="release")
    world.enable()
    _hold_for(world, 0.5)
    world.rt.manager.mark_stale_motors(now=world.t + 1.0)   # cleared elsewhere, no FD yet
    world.t += 1.0
    world.feedback()
    world.bus.sent.clear()
    world.rt.enable_motor("FR_calf")                        # operator enables again: FC, motor is armed again
    world.bus.sent.clear()
    world.step(0.02)
    assert FD not in world.payloads()
    assert world.requested() is True


def test_owed_fd_survives_a_remap_of_the_slot():
    """The FD is owed to the CAN ID, not to the slot: unassigning the slot before the FD went out must not lose it."""

    world = World(command_timeout_action="release")
    world.enable()
    _hold_for(world, 0.5)
    world.t += 0.5
    world.rt.manager.mark_stale_motors(now=world.t)            # requested_enable cleared, FD not sent
    world.rt.configure_motor_mapping(6, 0, "FR_calf")   # operator unassigns slot 6
    world.bus.sent.clear()
    world.step(0.02)
    assert world.payloads() == [FD]
    assert world.rt._armed == set()


def _bus(world: World, can_state: str) -> None:
    world.rt.set_bus_health(operstate="UP", bitrate=1_000_000, expected_bitrate=1_000_000, can_state=can_state,
                            listen_only=False)


def test_fd_owed_after_a_bus_fault_goes_out_when_the_bus_is_healthy_again():
    world = World(command_timeout_action="release")
    world.enable()
    _hold_for(world, 0.5)
    _bus(world, "BUS-OFF")
    world.bus.sent.clear()
    for _ in range(10):
        world.step(0.02)
    assert world.payloads() == [] and world.rt._armed == {6}   # cannot transmit while the bus is off
    _bus(world, "ERROR-ACTIVE")
    world.step(0.02)
    assert world.payloads() == [FD] and world.rt._armed == set()


def test_owed_fd_that_fails_is_retried_and_clears_the_obligation():
    world = World(command_timeout_action="release")
    world.enable()
    _hold_for(world, 0.5)
    world.rt.manager.mark_stale_motors(now=world.t + 1.0)
    world.t += 1.0
    state = _fail_fd(world, times=3)
    for _ in range(100):
        world.step(0.02)
    assert state["attempts"] >= 4 and world.payloads().count(FD) == 1
    assert world.rt._armed == set() and world.rt._fd_pending == set()


def test_emergency_stop_clears_the_obligation():
    world = World(command_timeout_action="release")
    world.enable()
    _hold_for(world, 0.5)
    world.rt.emergency_stop()
    assert FD in world.payloads() and world.rt._armed == set()


def test_fd_only_policy_never_arms_a_motor():
    world = World("FD_ONLY")
    world.feedback()
    from can_control.ros2.motor_runtime import MotorRuntimeError

    with __import__("pytest").raises(MotorRuntimeError, match="blocked by FD_ONLY"):
        world.rt.enable_motor("FR_calf")
    assert world.rt._armed == set() and world.payloads() == []


# ------------------------------------------------- command_timeout_action "hold" (default)
POSITION = MotorCommand(mode=ControlMode.POSITION, position=0.1, velocity=0.5, kp=10.0, kd=1.0, torque_ff=0.3)


def _stall(world: World, seconds: float) -> None:
    """No new command; feedback keeps arriving (the drive answers its last frame)."""

    for _ in range(int(seconds / 0.02)):
        world.step(0.02)
        world.feedback()


def _held_world(command: MotorCommand = POSITION, **kwargs) -> World:
    world = World(**kwargs)
    world.enable()
    world.rt.apply_command("FR_calf", command)
    world.step(0.02)
    world.feedback()
    world.bus.sent.clear()
    return world


def test_command_stall_holds_position_with_torque_and_sends_no_fd():
    world = _held_world()
    held = world.rt._last_sent_position[6]
    _stall(world, 1.0)
    payloads = world.payloads()
    assert world.requested() is True
    assert FD not in payloads
    assert len(payloads) >= 45                      # one frame per 20 ms tick keeps going out
    limits = world.rt.manager.records[6].config.mit_limits
    # the hold frame: last sent position, zero velocity and feed-forward torque, same kp/kd
    assert payloads[-1] == pack_control(MITCommand(p=held, v=0.0, kp=10.0, kd=1.0, tff=0.0),
                                        motor_id=6, limits=limits)
    assert payloads[-1] != pack_control(MITCommand(p=held, v=0.5, kp=10.0, kd=1.0, tff=0.3),
                                        motor_id=6, limits=limits)


def test_resumed_command_after_a_hold_is_accepted_and_sent():
    world = _held_world()
    held = world.rt._last_sent_position[6]
    _stall(world, 1.0)
    with pytest.raises(MotorRuntimeError):          # the step limit is taken from the held position
        world.rt.apply_command("FR_calf", replace(POSITION, position=held + 0.5))
    resumed = replace(POSITION, position=held + 0.01)
    world.rt.apply_command("FR_calf", resumed)
    world.bus.sent.clear()
    world.step(0.02)
    world.feedback()
    assert world.requested() is True
    assert FD not in world.payloads()
    limits = world.rt.manager.records[6].config.mit_limits
    assert world.payloads()[-1] == pack_control(MITCommand(p=held + 0.01, v=0.5, kp=10.0, kd=1.0, tff=0.3),
                                                motor_id=6, limits=limits)


def test_hold_ends_with_fd_when_feedback_goes_stale():
    world = _held_world()
    _stall(world, 0.5)
    world.bus.sent.clear()
    for _ in range(int(0.6 / 0.02)):                # no feedback at all
        world.step(0.02)
    assert FD in world.payloads()
    assert world.requested() is False


def test_estop_during_hold_disables_and_sends_fd():
    world = _held_world()
    _stall(world, 0.5)
    world.bus.sent.clear()
    world.rt.emergency_stop()
    world.step(0.02)
    world.feedback()
    assert FD in world.payloads()
    assert world.requested() is False


def test_explicit_disable_during_hold_disables_and_sends_fd():
    world = _held_world()
    _stall(world, 0.5)
    world.bus.sent.clear()
    world.rt.apply_command("FR_calf", MotorCommand())
    assert FD in world.payloads()
    assert world.requested() is False


def test_velocity_mode_is_released_on_command_stall_even_with_hold():
    world = _held_world(MotorCommand(mode=ControlMode.VELOCITY, position=0.1, velocity=0.5, kp=0.0, kd=1.0))
    _stall(world, 0.6)
    assert FD in world.payloads()
    assert world.requested() is False


def test_raw_mit_with_zero_stiffness_is_released_on_command_stall_even_with_hold():
    world = _held_world(MotorCommand(mode=ControlMode.RAW_MIT, position=0.1, velocity=0.0, kp=0.0, kd=1.0))
    _stall(world, 0.6)
    assert FD in world.payloads()
    assert world.requested() is False


def test_command_holds_reports_the_held_joint_until_a_command_resumes():
    world = _held_world()
    assert world.rt.command_holds() == {}
    _stall(world, 0.5)
    holds = world.rt.command_holds()
    assert set(holds) == {"FR_calf"}
    assert holds["FR_calf"] > 0.0
    world.rt.apply_command("FR_calf", POSITION)
    assert world.rt.command_holds() == {}


def test_invalid_command_timeout_action_is_refused():
    with pytest.raises(MotorRuntimeError):
        World(command_timeout_action="stop")


VELOCITY_CMD = MotorCommand(mode=ControlMode.VELOCITY, position=0.1, velocity=0.5, kp=0.0, kd=1.0)


def test_stale_position_command_after_a_velocity_frame_is_released_not_held():
    world = World()
    world.enable()
    world.rt.apply_command("FR_calf", VELOCITY_CMD)
    world.step(0.02)
    world.feedback()                                # the VELOCITY frame goes out
    assert 6 not in world.rt._position_sent          # its position field is not a held position
    world.rt.apply_command("FR_calf", POSITION)      # staged, but the scheduler is late
    world.bus.sent.clear()
    world.t += 0.5
    world.feedback()
    world.rt.step_scheduler_once(now=world.t)
    assert FD in world.payloads()
    assert world.requested() is False


@pytest.mark.parametrize("policy", ["FD_ONLY", "RX_ONLY"])
def test_fence_refuses_a_hold_frame_under_fd_only_and_rx_only(policy):
    world = World(policy=policy)
    world.feedback()
    world.rt.manager.request_enable(6)               # Enable and apply_command are refused by the policy, so stage directly
    world.rt._last_sent_position[6] = 0.1
    world.rt._position_sent.add(6)
    world.rt.manager.apply_command(6, POSITION)
    world.rt._command_updated[6] = world.t
    world.t += 0.5
    world.feedback()
    world.rt.step_scheduler_once(now=world.t)
    assert all(payload == FD for payload in world.payloads())   # no MIT hold frame went out
    assert world.requested() is False


def test_stagings_after_a_velocity_frame_cannot_walk_the_target_away():
    """Review 2026-10-13: the step limit keeps the last sent p as its reference after a VELOCITY frame."""
    world = World()
    world.enable()
    world.rt.apply_command("FR_calf", VELOCITY_CMD)
    world.step(0.02)
    world.feedback()                                # the VELOCITY frame goes out
    assert world.rt._last_sent_position[6] == pytest.approx(0.1)
    world.rt.apply_command("FR_calf", replace(POSITION, position=0.157))   # 9 deg from the feedback (0.0)
    with pytest.raises(MotorRuntimeError, match="position step"):          # 12.3 deg from the last sent p, 9 from the staged one
        world.rt.apply_command("FR_calf", replace(POSITION, position=0.314))


def test_stagings_after_enable_cannot_walk_the_target_away():
    """Review 2026-10-13: Enable pops the last sent p; the first staged target must not become the step reference."""
    world = World()
    world.enable()
    world.rt.apply_command("FR_calf", replace(POSITION, position=-0.157))  # 9 deg from the feedback (0.0), nothing sent yet
    with pytest.raises(MotorRuntimeError, match="position step"):          # 18 deg from the feedback (range is -1.02..0.29)
        world.rt.apply_command("FR_calf", replace(POSITION, position=-0.314))


def test_mock_backend_ramp_is_accepted_and_one_big_jump_is_refused():
    """Review 2026-10-14: the mock backend never runs the scheduler; the staged target counts as sent (step reference)."""
    now = [100.0]
    rt = MitMotorRuntime(_configs(), backend="mock", clock=lambda: now[0])
    rt.mock_feedback_tick(now=now[0])
    rt.enable_motor("FR_calf")
    target = rt.manager.get_motor(6).state.position_rad
    for _ in range(40):                                 # 40 x 0.75 deg = 30 deg
        target += math.radians(0.75)
        rt.apply_command("FR_calf", replace(HOLD, position=target))
    with pytest.raises(MotorRuntimeError, match="position step"):
        rt.apply_command("FR_calf", replace(HOLD, position=target - math.radians(12.0)))


def test_kp_below_one_lsb_is_released_not_held():
    """Review 2026-10-13: kp under one 12-bit LSB (500/4095) packs as 0, so it must not be held with no stiffness."""
    world = _held_world(replace(POSITION, kp=0.05))
    _stall(world, 0.6)
    assert FD in world.payloads()
    assert world.requested() is False


def test_kp_of_one_and_a_half_lsb_is_still_held():
    world = _held_world(replace(POSITION, kp=0.18))
    _stall(world, 0.6)
    assert FD not in world.payloads()
    assert world.requested() is True


def test_safe_poll_loop_clears_its_flag_when_the_bus_drops_out():
    """Review 2026-10-13: the loop returned on a dropped bus and left _safe_poll_active True (discovery then refused)."""
    world = World()
    world.rt._running.set()
    stop = world.rt._safe_poll_stop = threading.Event()
    world.rt._safe_poll_active = True
    world.rt._transmit_ready = False
    world.rt._safe_poll_loop((6,), 5.0, stop)
    assert world.rt.safe_poll_active is False
