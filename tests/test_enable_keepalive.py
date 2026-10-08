"""Offline: Enable leaves an active safe poll running, and an enabled but idle motor keeps its feedback alive.

Operator decision 2026-09-30 (option A1) had ``enable_motor`` stop the FD-only safe poll; since 2026-10-06 the
poll keeps running and skips enabled motors (tests/test_safe_poll_with_enabled.py). ``enable_motor`` checks
feedback freshness and sends FC under one lock. While a motor is enabled with no staged command, the
scheduler re-sends FC (never a MIT control frame) at no more than ``keepalive_hz`` once the feedback is
older than 0.1 s, so the first operator command is not rejected as stale. This is the only frame an
enabled-idle motor may receive, and only under the MOTION policy.

Fake transport and a simulated clock; no CAN. The drive's response to a repeated FC is UNVERIFIED on
hardware (vendor docs do not specify feedback timing); these are mock/offline results.
"""

from __future__ import annotations

import types

import pytest

from can_control.motor_model import ControlMode, MotorCommand, MotorConfig, default_motor_configs
from can_control.ros2.motor_runtime import MitMotorRuntime, MotorRuntimeError
from can_control.ros2.multibus_runtime import MultiBusMotorRuntime

FD = bytes.fromhex("FF FF FF FF FF FF FF FD")
FC = bytes.fromhex("FF FF FF FF FF FF FF FC")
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


def _configs() -> list[MotorConfig]:
    slot6 = MotorConfig(
        slot_index=6, joint_name="FR_calf", motor_id=6, min_position=-1.02, max_position=0.29,
        max_velocity=1.0, max_torque=3.0, max_kp=20.0, max_kd=2.0, enabled_in_config=True,
        mapping_confirmed=True, mit_p_max=3.2, mit_v_max=65.0, mit_t_max=60.0,
    )
    return [slot6 if c.slot_index == 6 else c for c in default_motor_configs()]


class World:
    def __init__(self, policy: str = "MOTION", **kwargs) -> None:
        self.t = 100.0
        self.rt = MitMotorRuntime(_configs(), backend="socketcan", interface="can0", tx_policy=policy,
                                  clock=lambda: self.t, **kwargs)
        self.bus = FakeTransport()
        self.rt._transport = self.bus
        self.rt._transmit_ready = True
        self.rt._fd_ready = True
        self.rt._bus_healthy = True

    def feedback(self) -> None:
        self.rt.receive_frame(FEEDBACK_ID6, received_at=self.t)

    def enable(self) -> None:
        self.feedback()
        self.rt.enable_motor("FR_calf")
        self.bus.sent.clear()

    def step(self, dt: float) -> int:
        self.t += dt
        return self.rt.step_scheduler_once(now=self.t)

    def payloads(self) -> list[bytes]:
        return [payload for _, payload in self.bus.sent]

    def requested(self) -> bool:
        return self.rt.manager.records[6].state.requested_enable


def test_enable_leaves_an_active_safe_poll_running_and_sends_fc():
    world = World()
    world.feedback()
    world.rt._safe_poll_active = True   # a poll is running (its thread is not started in this offline test)
    world.rt._safe_poll_stop.clear()

    world.rt.enable_motor("FR_calf")

    assert world.rt.safe_poll_active is True          # the other motors stay polled (2026-10-06)
    assert not world.rt._safe_poll_stop.is_set()
    assert world.payloads() == [FC]
    assert world.requested()


def test_enable_still_refuses_while_discovery_is_running():
    world = World()
    world.feedback()
    world.rt._discovery_thread = types.SimpleNamespace(is_alive=lambda: True)  # type: ignore[assignment]
    with pytest.raises(MotorRuntimeError):
        world.rt.enable_motor("FR_calf")
    assert world.payloads() == []


def test_enabled_idle_motor_sends_nothing_while_feedback_is_fresh():
    world = World()
    world.enable()
    world.step(0.05)
    world.feedback()
    world.step(0.05)
    assert world.payloads() == []
    assert world.requested()


def test_enabled_idle_motor_resends_fc_only_when_feedback_ages_and_at_most_at_keepalive_rate():
    world = World(keepalive_hz=5.0)
    world.enable()                       # FC at t=100.00 counts as the last keep-alive
    world.step(0.15)                     # age 0.15 > 0.1 but only 0.15 s since the FC
    assert world.payloads() == []
    world.step(0.10)                     # t=100.25: age 0.25, 0.25 s since the last FC
    assert world.payloads() == [FC]
    world.step(0.05)                     # t=100.30: rate limit (0.05 s since the last FC)
    assert world.payloads() == [FC]
    world.feedback()                     # the drive answered the FC
    world.step(0.05)                     # t=100.35: fresh (age 0.05)
    assert world.payloads() == [FC]
    world.step(0.12)                     # t=100.47: age 0.17, 0.22 s since the last FC
    assert world.payloads() == [FC, FC]
    assert all(payload == FC for payload in world.payloads())
    assert world.requested()


def test_keepalive_stops_once_a_command_is_staged():
    world = World()
    world.enable()
    world.rt.apply_command("FR_calf", MotorCommand(mode=ControlMode.POSITION, position=0.1, velocity=0.0,
                                                   kp=10.0, kd=1.0, torque_ff=0.0))
    world.step(0.15)                     # inside the 0.35 s command timeout
    world.feedback()
    world.step(0.15)
    payloads = world.payloads()
    assert len(payloads) == 2 and all(payload not in (FC, FD) for payload in payloads)


def test_enabled_idle_motor_whose_feedback_goes_stale_is_disabled_with_fd():
    world = World()
    world.enable()
    world.rt._last_keepalive.clear()     # make the keep-alive eligible; the drive still never answers
    world.step(0.20)
    assert world.payloads() == [FC]
    world.step(0.20)                     # t=100.40: age 0.40 > feedback_timeout_s (0.35)
    assert world.payloads()[-1] == FD
    assert world.requested() is False


def test_keepalive_is_disabled_when_rate_is_zero():
    world = World(keepalive_hz=0.0)
    world.enable()
    world.step(0.30)
    assert world.payloads() == []
    world.step(0.10)                     # stale: still fails closed with FD
    assert world.payloads() == [FD]


@pytest.mark.parametrize("rate", [-1.0, 10.5, float("nan"), True])
def test_keepalive_rate_must_be_in_zero_to_ten_hz(rate):
    with pytest.raises(MotorRuntimeError):
        MitMotorRuntime(_configs(), backend="socketcan", interface="can0", tx_policy="MOTION", keepalive_hz=rate)


def test_no_keepalive_frame_under_fd_only_even_if_the_enable_flag_is_forced():
    world = World(policy="FD_ONLY")
    world.feedback()
    world.rt.manager.records[6].state.requested_enable = True   # cannot happen through enable_motor; forced
    world.step(0.30)
    assert world.payloads() == []


def test_multibus_passes_keepalive_rate_to_every_bus_and_sums_scheduler_faults():
    runtime = MultiBusMotorRuntime(default_motor_configs(), buses={"front": "can0", "rear": "can1"},
                                   backend="socketcan", tx_policy="MOTION", keepalive_hz=2.0)
    assert {bus.keepalive_hz for bus in runtime.buses.values()} == {2.0}
    assert runtime.metrics().scheduler_faults == 0
