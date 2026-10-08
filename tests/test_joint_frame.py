"""Offline tests for the joint-frame transform (direction / zero_offset). No CAN I/O.

The direction and zero values below are test fixtures, not hardware facts.
"""

from __future__ import annotations

import types

import pytest

from can_control.motor_model import (
    ControlMode,
    MotorCommand,
    MotorConfig,
    MotorModelError,
    default_motor_configs,
)
from can_control.ros2.motor_runtime import MitMotorRuntime, MotorRuntimeError

FEEDBACK_ID6 = types.SimpleNamespace(
    arbitration_id=0x16, data=bytes.fromhex("06 80 00 7F F7 FF 00 00"),  # raw p ~ 0.0 rad
    is_extended_id=False, is_remote_frame=False, is_error_frame=False, is_fd=False,
)


def _cfg(**overrides) -> MotorConfig:
    base = dict(slot_index=6, joint_name="FR_calf", motor_id=6, min_position=-1.02, max_position=0.29,
                max_velocity=1.0, max_torque=3.0, max_kp=20.0, max_kd=2.0, enabled_in_config=True,
                mapping_confirmed=True, mit_p_max=3.2, mit_v_max=65.0, mit_t_max=60.0)
    base.update(overrides)
    return MotorConfig(**base)


def test_inactive_frame_is_identity():
    cfg = _cfg()
    assert not cfg.frame_active
    assert cfg.raw_position(0.3) == 0.3 and cfg.joint_position(0.3) == 0.3
    assert cfg.signed(1.5) == 1.5
    assert cfg.joint_position_limits() == (-1.02, 0.29)


def test_direction_and_zero_offset_must_be_set_together():
    with pytest.raises(MotorModelError, match="both"):
        _cfg(direction=1)
    with pytest.raises(MotorModelError, match="both"):
        _cfg(zero_offset=0.5)
    with pytest.raises(MotorModelError):
        _cfg(direction=2, zero_offset=0.5)


@pytest.mark.parametrize("direction", [1, -1])
def test_round_trip_and_signs(direction):
    cfg = _cfg(direction=direction, zero_offset=0.5)
    for q in (-0.7, 0.0, 0.3):
        assert cfg.joint_position(cfg.raw_position(q)) == pytest.approx(q)
    assert cfg.raw_position(0.0) == 0.5  # joint zero sits at the raw zero_offset
    assert cfg.signed(2.0) == direction * 2.0
    assert cfg.signed(cfg.signed(2.0)) == 2.0


def test_joint_limits_swap_when_direction_is_negative():
    plus = _cfg(direction=1, zero_offset=0.5)
    minus = _cfg(direction=-1, zero_offset=0.5)
    assert plus.joint_position_limits() == pytest.approx((-1.52, -0.21))
    assert minus.joint_position_limits() == pytest.approx((0.21, 1.52))
    lo, hi = minus.joint_position_limits()
    assert lo < hi


class World:
    def __init__(self, cfg: MotorConfig) -> None:
        self.t = 100.0
        configs = [cfg if c.slot_index == 6 else c for c in default_motor_configs()]
        self.rt = MitMotorRuntime(configs, backend="socketcan", interface="can0", tx_policy="MOTION",
                                  clock=lambda: self.t, max_position_step_rad=10.0)   # frames only; step: own tests

        class Bus:
            sent: list = []

            def send(self, arbitration_id, payload):
                self.sent.append((arbitration_id, bytes(payload)))

            def close(self):
                pass

        self.bus = Bus()
        self.bus.sent = []
        self.rt._transport = self.bus
        self.rt._transmit_ready = True
        self.rt._fd_ready = True
        self.rt._bus_healthy = True
        self.rt.receive_frame(FEEDBACK_ID6, received_at=self.t)
        self.rt.enable_motor("FR_calf")

    def command(self, position: float, velocity: float = 0.0, torque_ff: float = 0.0) -> MotorCommand:
        return MotorCommand(mode=ControlMode.POSITION, position=position, velocity=velocity, kp=5.0, kd=1.0,
                            torque_ff=torque_ff)

    def staged(self) -> MotorCommand:
        record = self.rt.manager.get_motor_by_id(6)
        assert record is not None
        return record.command


def test_command_is_converted_to_raw_and_checked_against_raw_limits():
    world = World(_cfg(direction=-1, zero_offset=0.5))
    world.rt.apply_command("FR_calf", world.command(0.3, velocity=0.2, torque_ff=1.0))
    staged = world.staged()
    assert staged.position == pytest.approx(0.2)  # 0.5 - 0.3
    assert staged.velocity == pytest.approx(-0.2)
    assert staged.torque_ff == pytest.approx(-1.0)
    # q = -0.1 -> raw 0.6, above the raw max 0.29: refused at the raw limit.
    with pytest.raises(MotorRuntimeError, match="limit"):
        world.rt.apply_command("FR_calf", world.command(-0.1))
    # q = 1.6 -> raw -1.1, below the raw min -1.02.
    with pytest.raises(MotorRuntimeError, match="limit"):
        world.rt.apply_command("FR_calf", world.command(1.6))


def test_inactive_frame_keeps_previous_raw_behavior():
    world = World(_cfg())
    world.rt.apply_command("FR_calf", world.command(0.1, velocity=0.2))
    staged = world.staged()
    assert staged.position == pytest.approx(0.1) and staged.velocity == pytest.approx(0.2)
    with pytest.raises(MotorRuntimeError, match="limit"):
        world.rt.apply_command("FR_calf", world.command(0.5))


def test_joint_feedback_is_reported_in_joint_coordinates():
    world = World(_cfg(direction=-1, zero_offset=0.5))
    (name, position, velocity, effort), = world.rt.joint_feedback()
    raw = world.rt.manager.get_motor_by_id(6).state  # type: ignore[union-attr]
    assert name == "FR_calf"
    assert position == pytest.approx(-1 * (raw.position_rad - 0.5))
    assert velocity == pytest.approx(-raw.velocity_rad_s)
    assert effort == pytest.approx(-raw.torque_nm)


def test_frame_is_transparent_to_raw_frames_on_the_bus():
    """Same joint command, opposite direction -> mirrored raw position code on the wire."""

    plus, minus = World(_cfg(direction=1, zero_offset=0.0)), World(_cfg(direction=-1, zero_offset=0.0))
    plus.rt.apply_command("FR_calf", plus.command(0.2))
    minus.rt.apply_command("FR_calf", minus.command(-0.2))
    plus.rt.step_scheduler_once(now=plus.t)
    minus.rt.step_scheduler_once(now=minus.t)
    assert plus.bus.sent[-1][1][:3] == minus.bus.sent[-1][1][:3]  # both drive raw p = +0.2
