"""Offline tests: VELOCITY mode must respect the raw position safety range.

Fake clock and fake transport only; no SocketCAN, no hardware. The limits below are test
fixtures, not measured joint limits.
"""

from __future__ import annotations

import types

import pytest

from can_control.motor_model import ControlMode, MotorCommand, MotorConfig, MotorState, default_motor_configs
from can_control.panel_safety import PanelSafetyError, validate_motor_command
from can_control.ros2.motor_runtime import MitMotorRuntime

FD = bytes.fromhex("FF FF FF FF FF FF FF FD")


def _config(**over) -> MotorConfig:
    base = dict(
        slot_index=6, joint_name="FR_calf", motor_id=6, min_position=-1.0, max_position=0.3,
        max_velocity=1.0, max_torque=3.0, max_kp=20.0, max_kd=2.0, enabled_in_config=True,
        mapping_confirmed=True, mit_p_max=3.2, mit_v_max=65.0, mit_t_max=60.0,
    )
    base.update(over)
    return MotorConfig(**base)


def _state(position: float | None, now: float = 100.0) -> MotorState:
    return MotorState(online=True, last_feedback_time=now, position_rad=position, requested_enable=True)


def _velocity(v: float, position: float = 0.0) -> MotorCommand:
    return MotorCommand(mode=ControlMode.VELOCITY, position=position, velocity=v, kp=0.0, kd=1.0, torque_ff=0.0)


def _validate(config, command, state, now: float = 100.0):
    validate_motor_command(config, command, state, estop_latched=False, feedback_timeout_s=0.35, now=now)


def test_velocity_inside_range_is_accepted_in_both_directions():
    _validate(_config(), _velocity(0.5), _state(0.0))
    _validate(_config(), _velocity(-0.5), _state(0.0))


def test_velocity_pushing_outward_at_the_upper_limit_is_rejected():
    with pytest.raises(PanelSafetyError, match="position safety"):
        _validate(_config(), _velocity(0.5), _state(0.3))


def test_velocity_pushing_outward_at_the_lower_limit_is_rejected():
    with pytest.raises(PanelSafetyError, match="position safety"):
        _validate(_config(), _velocity(-0.5), _state(-1.0))


def test_velocity_back_into_the_range_is_allowed_at_the_limit():
    _validate(_config(), _velocity(-0.5), _state(0.3))
    _validate(_config(), _velocity(0.5), _state(-1.0))


def test_velocity_is_rejected_when_already_outside_the_range():
    with pytest.raises(PanelSafetyError, match="position safety"):
        _validate(_config(), _velocity(-0.5), _state(0.5))


def test_velocity_needs_current_position_and_a_configured_range():
    with pytest.raises(PanelSafetyError):
        _validate(_config(), _velocity(0.5), _state(None))
    with pytest.raises(PanelSafetyError, match="position safety range"):
        _validate(_config(min_position=None, max_position=None), _velocity(0.5), _state(0.0))


def test_position_mode_behaviour_is_unchanged():
    ok = MotorCommand(mode=ControlMode.POSITION, position=0.1, velocity=0.0, kp=10.0, kd=1.0, torque_ff=0.0)
    _validate(_config(), ok, _state(0.0))
    bad = MotorCommand(mode=ControlMode.POSITION, position=0.5, velocity=0.0, kp=10.0, kd=1.0, torque_ff=0.0)
    with pytest.raises(PanelSafetyError, match="position safety limit exceeded"):
        _validate(_config(), bad, _state(0.0))


# ------------------------------------------------------------ scheduler is the continuous guard
class FakeTransport:
    def __init__(self) -> None:
        self.sent: list[tuple[int, bytes]] = []

    def send(self, arbitration_id: int, payload: bytes) -> None:
        self.sent.append((arbitration_id, bytes(payload)))

    def close(self) -> None:
        pass


def _frame(motor_id: int):
    return types.SimpleNamespace(
        arbitration_id=0x10 + motor_id, data=bytes([motor_id, 0x80, 0x00, 0x7F, 0xF7, 0xFF, 0x00, 0x00]),
        is_extended_id=False, is_remote_frame=False, is_error_frame=False, is_fd=False,
    )


def test_scheduler_disables_a_held_velocity_command_once_feedback_leaves_the_range():
    now = [100.0]
    configs = [_config() if c.slot_index == 6 else c for c in default_motor_configs()]
    runtime = MitMotorRuntime(configs, backend="socketcan", interface="can0", tx_policy="MOTION",
                              clock=lambda: now[0])
    transport = FakeTransport()
    runtime._transport = transport
    runtime._transmit_ready = True
    runtime._bus_healthy = True
    runtime.receive_frame(_frame(6), received_at=now[0])
    runtime.enable_motor("FR_calf")
    runtime.apply_command("FR_calf", _velocity(0.5))
    runtime.step_scheduler_once(now=now[0])
    assert any(payload != FD for _, payload in transport.sent)  # a control frame went out while inside

    record = runtime.manager.records[6]
    record.state.position_rad = 0.5  # feedback now reports a position beyond max_position (0.3)
    record.state.last_feedback_time = now[0]
    transport.sent.clear()
    runtime.step_scheduler_once(now=now[0])  # contained per slot: no exception leaves the scheduler
    assert record.state.requested_enable is False
    assert record.command.mode is ControlMode.DISABLED
    assert (6, FD) in transport.sent
    assert runtime.metrics().scheduler_faults == 1
