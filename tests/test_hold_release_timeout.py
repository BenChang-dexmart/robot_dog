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

from can_control.motor_model import ControlMode, MotorCommand

from test_enable_keepalive import FD, World  # tests/ is on sys.path under pytest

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
    world = World()
    world.enable()
    _hold_for(world, 1.0)
    payloads = _release_and_wait(world)
    assert FD in payloads
    assert world.requested() is False


def test_released_hold_ends_with_fd_on_the_second_enable_cycle():
    world = World()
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
    world = World()
    world.enable()
    _hold_for(world, 1.0)
    state = _fail_fd(world, times=3)
    payloads = _release_and_wait(world, seconds=2.0)
    assert state["attempts"] >= 4
    assert payloads.count(FD) == 1                      # delivered once, then no more FD
    assert world.rt._fd_pending == set()


def test_a_pending_fd_is_dropped_when_the_motor_is_enabled_again():
    world = World()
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
    world = World()
    world.enable()
    _hold_for(world, 1.0)
    state = _fail_fd(world, times=10_000)
    state["attempts"] = 0
    _release_and_wait(world, seconds=2.0)
    assert state["attempts"] <= 2 * 10 + 4              # 2 s at <= 10 Hz plus the first attempts around the timeout


def test_a_pending_fd_is_visible_in_the_metrics_until_it_goes_out():
    world = World()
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
            world = World()
            world.enable()
            _release_with_status_reads(world, tick_delay_ms, pub_ms, pub_phase_ms)
            assert FD in world.payloads(), (tick_delay_ms, pub_ms, pub_phase_ms)
            assert world.rt._armed == set()


def test_requested_enable_cleared_elsewhere_is_followed_by_fd_on_the_next_tick():
    """Any path that clears requested_enable without an FD (here the manager's stale marking) owes one."""

    world = World()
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
    world = World()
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

    world = World()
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
    world = World()
    world.enable()
    _hold_for(world, 0.5)
    _bus(world, "ERROR-PASSIVE")
    world.bus.sent.clear()
    for _ in range(10):
        world.step(0.02)
    assert world.payloads() == [] and world.rt._armed == {6}   # cannot transmit while the bus is unhealthy
    _bus(world, "ERROR-ACTIVE")
    world.step(0.02)
    assert world.payloads() == [FD] and world.rt._armed == set()


def test_owed_fd_that_fails_is_retried_and_clears_the_obligation():
    world = World()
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
    world = World()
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
