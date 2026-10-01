"""Offline tests for per-drive MIT ranges (07-23/07-24/07-25). No CAN I/O."""

from __future__ import annotations

from dataclasses import replace
import types

import pytest

from can_control.mit_codec import DEFAULT_LIMITS, MITCommand, decode_feedback, pack_control
from can_control.motor_manager import MotorManagerError
from can_control.motor_model import (
    ControlMode,
    MotorCommand,
    MotorConfig,
    MotorModelError,
    MotorState,
    default_motor_configs,
    load_motor_configs,
    ranges_from_params,
)
from can_control.panel_safety import PanelSafetyError, validate_motor_command
from can_control.ros2.motor_runtime import MitMotorRuntime

ID6_RANGES = dict(mit_p_max=3.2, mit_v_max=65.0, mit_t_max=60.0)  # preflight: 07-23=32, 07-24=0, 07-25=600


def _slot6(**overrides) -> MotorConfig:
    base = dict(slot_index=6, joint_name="FR_calf", motor_id=6, min_position=-1.02, max_position=0.29,
                max_velocity=1.0, max_torque=3.0, max_kp=20.0, max_kd=2.0, enabled_in_config=True,
                mapping_confirmed=True, **ID6_RANGES)
    base.update(overrides)
    return MotorConfig(**base)


def _configs(slot6: MotorConfig) -> list[MotorConfig]:
    return [slot6 if c.slot_index == 6 else c for c in default_motor_configs()]


def _online_state() -> MotorState:
    return MotorState(online=True, last_feedback_time=100.0, position_rad=0.0, requested_enable=True)


def test_ranges_from_params():
    assert ranges_from_params(32, 0, 600) == pytest.approx((3.2, 65.0, 60.0))
    assert ranges_from_params(0, 0, 0) == (12.5, 65.0, 18.0)
    with pytest.raises(MotorModelError):
        ranges_from_params(-1, 0, 0)


def test_config_ranges_all_or_nothing_and_limits_fit_own_range():
    assert MotorConfig(slot_index=1, joint_name="x").mit_limits is None
    with pytest.raises(MotorModelError):
        MotorConfig(slot_index=1, joint_name="x", mit_p_max=3.2)
    with pytest.raises(MotorModelError):
        _slot6(min_position=-4.0)  # fits +-12.5 but not this drive's +-3.2
    with pytest.raises(MotorModelError):
        _slot6(max_torque=61.0)
    assert _slot6().mit_limits.p == (-3.2, 3.2)
    assert _slot6().mit_limits.tff == (-60.0, 60.0)


def test_old_config_without_range_fields_still_loads(tmp_path):
    import json
    entries = [{k: v for k, v in c.__dict__.items() if not k.startswith("mit_")} for c in default_motor_configs()]
    path = tmp_path / "motors.json"
    path.write_text(json.dumps(entries))
    assert all(c.mit_limits is None for c in load_motor_configs(path))


def test_same_position_encodes_differently_per_drive():
    cmd = MITCommand(p=0.5, v=0.0, kp=5.0, kd=0.5, tff=0.0)
    assert pack_control(cmd, limits=_slot6().mit_limits) != pack_control(cmd, limits=DEFAULT_LIMITS)


def test_id6_feedback_round_trip_with_own_range():
    limits = _slot6().mit_limits
    payload = pack_control(MITCommand(p=0.5, v=0.0, kp=0.0, kd=0.0, tff=2.0), limits=limits)
    # Build a feedback frame carrying the same 16-bit position code.
    fb = bytes([0x06, payload[0], payload[1], 0x7F, 0xF7, 0xFF, 0, 0])
    assert decode_feedback(0x16, fb, limits).position == pytest.approx(0.5, abs=1e-3)
    assert decode_feedback(0x16, fb, DEFAULT_LIMITS).position == pytest.approx(0.5 * 12.5 / 3.2, abs=5e-3)


def test_validate_command_requires_and_uses_ranges():
    command = MotorCommand(mode=ControlMode.POSITION, position=0.2, velocity=0.0, kp=10.0, kd=1.0, torque_ff=0.0)
    validate_motor_command(_slot6(), command, _online_state(), now=100.0)
    with pytest.raises(PanelSafetyError, match="MIT ranges"):
        validate_motor_command(_slot6(mit_p_max=None, mit_v_max=None, mit_t_max=None), command, _online_state(), now=100.0)
    with pytest.raises(PanelSafetyError):
        validate_motor_command(_slot6(), replace(command, position=0.5), _online_state(), now=100.0)


def test_runtime_decodes_and_refuses_enable_by_range():
    rt = MitMotorRuntime(_configs(_slot6()), backend="mock", clock=lambda: 100.0)
    frame = types.SimpleNamespace(arbitration_id=0x16, data=bytes.fromhex("06 A0 00 7F F7 FF 00 00"),
                                  is_extended_id=False, is_remote_frame=False, is_error_frame=False, is_fd=False)
    assert rt.receive_frame(frame, received_at=100.0)
    expected = decode_feedback(0x16, frame.data, _slot6().mit_limits).position
    assert rt.manager.get_motor_by_id(6).state.position_rad == pytest.approx(expected)

    no_range = MitMotorRuntime(_configs(_slot6(mit_p_max=None, mit_v_max=None, mit_t_max=None)),
                               backend="mock", clock=lambda: 100.0)
    no_range.receive_frame(frame, received_at=100.0)
    with pytest.raises(MotorManagerError, match="MIT ranges"):
        no_range.manager.request_enable(6)
