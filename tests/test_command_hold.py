"""Offline tests for the GUI command hold and the driver's command timeout.

No CAN I/O: the runtime uses a fake transport and a simulated clock. These are
mock/offline results, not hardware verification.
"""

from __future__ import annotations

import types

from can_control.ros2.command_hold import CommandHold
from can_control.ros2.motor_runtime import MitMotorRuntime, MotorRuntimeError
from can_control.motor_model import ControlMode, MotorCommand, MotorConfig, default_motor_configs

FD = bytes.fromhex("FF FF FF FF FF FF FF FD")
FEEDBACK_ID6 = types.SimpleNamespace(
    arbitration_id=0x16, data=bytes.fromhex("06 80 00 7F F7 FF 00 00"),
    is_extended_id=False, is_remote_frame=False, is_error_frame=False, is_fd=False,
)


class FakeTransport:
    def __init__(self) -> None:
        self.sent: list[tuple[int, bytes]] = []

    def send(self, arbitration_id: int, payload: bytes) -> None:
        self.sent.append((arbitration_id, bytes(payload)))

    def close(self) -> None:
        pass


class World:
    """A MOTION-policy runtime on a fake bus with a simulated clock.

    ``runtime_kwargs`` go to MitMotorRuntime (e.g. ``command_timeout_action``); none = the runtime default ("hold").
    """

    def __init__(self, **runtime_kwargs) -> None:
        self.t = 100.0
        slot6 = MotorConfig(
            slot_index=6, joint_name="FR_calf", motor_id=6, min_position=-1.02, max_position=0.29,
            max_velocity=1.0, max_torque=3.0, max_kp=20.0, max_kd=2.0, enabled_in_config=True,
            mapping_confirmed=True, mit_p_max=3.2, mit_v_max=65.0, mit_t_max=60.0,
        )
        configs = [slot6 if c.slot_index == 6 else c for c in default_motor_configs()]
        self.rt = MitMotorRuntime(configs, backend="socketcan", interface="can0", tx_policy="MOTION",
                                  clock=lambda: self.t, **runtime_kwargs)
        self.bus = FakeTransport()
        self.rt._transport = self.bus
        self.rt._transmit_ready = True
        self.rt._fd_ready = True
        self.rt._bus_healthy = True
        self.rt.receive_frame(FEEDBACK_ID6, received_at=self.t)
        self.rt.enable_motor("FR_calf")
        self.bus.sent.clear()

    def command(self, position: float = 0.1) -> MotorCommand:
        return MotorCommand(mode=ControlMode.POSITION, position=position, velocity=0.0, kp=10.0, kd=1.0,
                            torque_ff=0.0)

    def step(self, dt: float = 0.02) -> None:
        """Advance time; the motor keeps reporting fresh feedback; run one scheduler pass."""

        self.t += dt
        self.rt.receive_frame(FEEDBACK_ID6, received_at=self.t)
        self.rt.step_scheduler_once(now=self.t)

    def requested(self) -> bool:
        record = self.rt.manager.get_motor_by_id(6)
        assert record is not None
        return record.state.requested_enable

    def mit_frames(self) -> int:
        return sum(1 for _, payload in self.bus.sent if payload != FD and payload[-1] != 0xFC)


def _hold_for(world: World, *, on_stopped=None) -> CommandHold:
    def send(fields, on_result):
        try:
            world.rt.apply_command(fields["joint_name"], fields["command"])
        except MotorRuntimeError as exc:
            on_result(False, str(exc))
        else:
            on_result(True, "ok")
        return True

    return CommandHold(send, on_stopped=on_stopped, clock=lambda: world.t)


def test_single_command_is_disabled_by_driver_after_timeout():
    """Documents the F1 gap: without a hold, one command lasts only ~0.35 s (release path)."""

    world = World(command_timeout_action="release")
    world.rt.apply_command("FR_calf", world.command())
    for _ in range(15):  # 0.30 s
        world.step()
    assert world.requested()
    assert world.mit_frames() >= 10
    for _ in range(5):  # past 0.35 s
        world.step()
    assert not world.requested()
    assert world.bus.sent[-1][1] == FD


def test_default_timeout_action_hold_keeps_the_motor_enabled_after_ticks_stop():
    """Default command_timeout_action="hold": past the command timeout the motor stays requested-enabled and
    the scheduler keeps sending MIT frames (hold frames), no FD."""

    world = World()
    hold = _hold_for(world)
    hold.start("FR_calf", {"joint_name": "FR_calf", "command": world.command()})
    for i in range(20):
        world.step()
        if i % 2 == 0:
            hold.tick()
    for _ in range(40):  # no more ticks for 0.80 s, past the 0.35 s command timeout
        world.step()
    assert world.requested()
    assert all(payload != FD for _, payload in world.bus.sent)
    sent_before = world.mit_frames()
    for _ in range(10):
        world.step()
    assert world.mit_frames() > sent_before


def test_hold_keeps_the_motor_enabled_and_streaming():
    world = World()
    hold = _hold_for(world)
    hold.start("FR_calf", {"joint_name": "FR_calf", "command": world.command()})
    for i in range(100):  # 2.0 s at 50 Hz scheduler; hold ticks at 20 Hz
        world.step()
        if i % 2 == 0:
            hold.tick()
    assert world.requested()
    assert hold.is_holding("FR_calf")
    assert world.mit_frames() >= 90


def test_losing_the_hold_disables_the_motor_within_the_timeout():
    """GUI/SSH loss: ticks stop, so the driver disables and sends FD (release path)."""

    world = World(command_timeout_action="release")
    hold = _hold_for(world)
    hold.start("FR_calf", {"joint_name": "FR_calf", "command": world.command()})
    for i in range(20):
        world.step()
        if i % 2 == 0:
            hold.tick()
    assert world.requested()
    for _ in range(20):  # no more ticks (0.40 s)
        world.step()
    assert not world.requested()
    assert world.bus.sent[-1][1] == FD


def test_rejected_command_releases_hold_and_is_not_retried():
    world = World()
    stopped: list[tuple[str, str]] = []
    hold = _hold_for(world, on_stopped=lambda joint, reason: stopped.append((joint, reason)))
    hold.start("FR_calf", {"joint_name": "FR_calf", "command": world.command(position=0.5)})  # > max 0.29
    assert not hold.is_holding("FR_calf")
    assert len(stopped) == 1 and stopped[0][0] == "FR_calf"
    hold.tick()
    hold.tick()
    assert len(stopped) == 1


def test_estop_rejection_releases_hold():
    world = World()
    stopped: list[tuple[str, str]] = []
    hold = _hold_for(world, on_stopped=lambda joint, reason: stopped.append((joint, reason)))
    hold.start("FR_calf", {"joint_name": "FR_calf", "command": world.command()})
    world.rt.emergency_stop()
    world.step()
    hold.tick()
    assert not hold.is_holding("FR_calf")
    assert len(stopped) == 1
    assert not world.requested()


def test_unavailable_service_releases_and_does_not_auto_resume():
    calls: list[dict] = []
    ready = {"value": False}

    def send(fields, on_result):
        if not ready["value"]:
            return False
        calls.append(fields)
        on_result(True, "ok")
        return True

    stopped: list[tuple[str, str]] = []
    hold = CommandHold(send, on_stopped=lambda joint, reason: stopped.append((joint, reason)))
    hold.start("j", {"joint_name": "j"})
    assert not hold.is_holding("j") and stopped == [("j", "service unavailable")]
    ready["value"] = True  # link comes back
    hold.tick()
    assert calls == []  # no silent resume; the operator must press Hold again


def test_never_queues_behind_a_pending_request_but_retries_after_reply_timeout():
    t = {"now": 0.0}
    sent: list[dict] = []
    hold = CommandHold(lambda fields, on_result: sent.append(fields) or True,
                       reply_timeout_s=1.0, clock=lambda: t["now"])
    hold.start("j", {"joint_name": "j", "n": 1})
    for _ in range(5):
        t["now"] += 0.05
        hold.tick()
    assert len(sent) == 1  # reply still pending
    t["now"] += 1.0
    hold.tick()
    assert len(sent) == 2  # lost reply is not waited on forever


def test_default_reply_timeout_resends_before_the_driver_command_timeout():
    """A lost reply must not pause the re-send past the driver's 0.35 s command timeout (audit 2026-10-07 #9)."""

    t = {"now": 0.0}
    sent: list[dict] = []
    hold = CommandHold(lambda fields, on_result: sent.append(fields) or True, clock=lambda: t["now"])
    hold.start("j", {"joint_name": "j"})
    t["now"] += 0.30
    hold.tick()
    assert len(sent) == 2


def test_late_failure_reply_after_stop_does_not_notify():
    replies = []
    stopped = []
    hold = CommandHold(lambda fields, on_result: replies.append(on_result) or True,
                       on_stopped=lambda joint, reason: stopped.append(joint))
    hold.start("j", {"joint_name": "j"})
    hold.stop("j")
    replies[0](False, "late")
    assert stopped == []
    assert not hold.is_holding("j")


def test_update_only_changes_an_active_hold_and_stop_all_clears():
    sent: list[dict] = []
    t = {"now": 0.0}
    hold = CommandHold(lambda fields, on_result: sent.append(fields) or (on_result(True, "") or True),
                       clock=lambda: t["now"])
    assert not hold.update("a", {"joint_name": "a", "position": 1.0})
    hold.start("a", {"joint_name": "a", "position": 0.0})
    assert hold.update("a", {"joint_name": "a", "position": 0.2})
    hold.tick()
    assert sent[-1]["position"] == 0.2
    hold.start("b", {"joint_name": "b"})
    assert set(hold.holding()) == {"a", "b"}
    hold.stop()
    assert hold.holding() == ()


def test_send_exception_fails_closed():
    stopped = []

    def send(fields, on_result):
        raise RuntimeError("boom")

    hold = CommandHold(send, on_stopped=lambda joint, reason: stopped.append((joint, reason)))
    hold.start("j", {"joint_name": "j"})
    assert not hold.is_holding("j")
    assert stopped and "boom" in stopped[0][1]


def test_late_reject_of_an_old_request_does_not_release_a_restarted_hold():
    """Review 2026-10-13: a reply to the request sent before stop()+start() must not release the new hold."""
    replies = []
    stopped = []
    hold = CommandHold(lambda fields, on_result: replies.append(on_result) or True,
                       on_stopped=lambda joint, reason: stopped.append(joint))
    hold.start("j", {"joint_name": "j"})
    hold.stop("j")
    hold.start("j", {"joint_name": "j"})
    replies[0](False, "old")
    assert stopped == []
    assert hold.is_holding("j")
    assert hold.awaiting_reply("j")


def test_late_reject_after_a_reply_timeout_resend_does_not_release_the_hold():
    t = {"now": 0.0}
    replies = []
    stopped = []
    hold = CommandHold(lambda fields, on_result: replies.append(on_result) or True,
                       on_stopped=lambda joint, reason: stopped.append(joint), clock=lambda: t["now"])
    hold.start("j", {"joint_name": "j"})
    t["now"] += 1.0
    hold.tick()                                  # reply timeout: request 2 is in flight
    replies[0](False, "late")
    assert stopped == []
    assert hold.is_holding("j")
    replies[1](True, "ok")                       # the current reply is still honoured
    assert not hold.awaiting_reply("j")
