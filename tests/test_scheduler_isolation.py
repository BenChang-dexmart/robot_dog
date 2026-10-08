"""Offline: one slot failing inside the cyclic scheduler must not starve the other slots.

Fake transport and a simulated clock; no CAN. Mock/offline result, not hardware verification.
"""

from __future__ import annotations

import types

from can_control.motor_model import ControlMode, MotorCommand, MotorConfig, default_motor_configs
from can_control.ros2.motor_runtime import MitMotorRuntime

FD = bytes.fromhex("FF FF FF FF FF FF FF FD")
FC = bytes.fromhex("FF FF FF FF FF FF FF FC")


class FakeTransport:
    def __init__(self) -> None:
        self.sent: list[tuple[int, bytes]] = []

    def send(self, arbitration_id: int, payload: bytes) -> None:
        self.sent.append((arbitration_id, bytes(payload)))

    def close(self) -> None:
        pass


def _calf(slot: int, motor_id: int, name: str) -> MotorConfig:
    return MotorConfig(
        slot_index=slot, joint_name=name, motor_id=motor_id, min_position=-1.0, max_position=0.3,
        max_velocity=1.0, max_torque=3.0, max_kp=20.0, max_kd=2.0, enabled_in_config=True,
        mapping_confirmed=True, mit_p_max=3.2, mit_v_max=65.0, mit_t_max=60.0,
    )


def _frame(motor_id: int):
    # p_raw 0x8000 = mid-range = 0.0 rad, v and t = 0.
    return types.SimpleNamespace(
        arbitration_id=0x10 + motor_id, data=bytes([motor_id, 0x80, 0x00, 0x7F, 0xF7, 0xFF, 0x00, 0x00]),
        is_extended_id=False, is_remote_frame=False, is_error_frame=False, is_fd=False,
    )


def _position(p: float) -> MotorCommand:
    return MotorCommand(mode=ControlMode.POSITION, position=p, velocity=0.0, kp=10.0, kd=1.0, torque_ff=0.0)


def _velocity(v: float) -> MotorCommand:
    return MotorCommand(mode=ControlMode.VELOCITY, position=0.0, velocity=v, kp=0.0, kd=1.0, torque_ff=0.0)


def test_one_slot_failing_validation_does_not_skip_the_other_slots_that_cycle():
    now = [100.0]
    configs = [
        _calf(3, 3, "RR_calf") if c.slot_index == 3 else _calf(6, 6, "FR_calf") if c.slot_index == 6 else c
        for c in default_motor_configs()
    ]
    runtime = MitMotorRuntime(configs, backend="socketcan", interface="can0", tx_policy="MOTION",
                              clock=lambda: now[0])
    bus = FakeTransport()
    runtime._transport = bus
    runtime._transmit_ready = True
    runtime._fd_ready = True
    runtime._bus_healthy = True
    for motor_id, joint, command in ((3, "RR_calf", _velocity(0.5)), (6, "FR_calf", _position(0.1))):
        runtime.receive_frame(_frame(motor_id), received_at=now[0])
        runtime.enable_motor(joint)
        runtime.apply_command(joint, command)
    bus.sent.clear()

    sent = runtime.step_scheduler_once(now=now[0])
    assert sent == 2
    assert sorted(arb for arb, _ in bus.sent) == [3, 6]

    # Slot 3 (iterated before slot 6) holds a velocity command and now reports a position beyond its
    # max_position, so its per-cycle re-validation fails.
    runtime.manager.records[3].state.position_rad = 0.5
    runtime.manager.records[3].state.last_feedback_time = now[0]
    bus.sent.clear()

    sent = runtime.step_scheduler_once(now=now[0])  # must not raise

    assert sent == 1
    assert (3, FD) in bus.sent
    assert any(arb == 6 and payload not in (FD, FC) for arb, payload in bus.sent), "slot 6 lost its cyclic frame"
    assert runtime.manager.records[3].state.requested_enable is False
    assert runtime.manager.records[6].state.requested_enable is True
    assert runtime.metrics().scheduler_faults == 1
