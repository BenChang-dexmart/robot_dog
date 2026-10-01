"""Offline test: rx/tx rate metrics must not collapse when metrics() is called repeatedly."""

from __future__ import annotations

import types

from can_control.motor_model import default_motor_configs
from can_control.ros2.motor_runtime import MitMotorRuntime


def _frame(motor_id: int):
    return types.SimpleNamespace(
        arbitration_id=0x10 + motor_id, data=bytes([motor_id, 0x80, 0x00, 0x7F, 0xF7, 0xFF, 0x00, 0x00]),
        is_extended_id=False, is_remote_frame=False, is_error_frame=False, is_fd=False,
    )


def _runtime(now):
    return MitMotorRuntime(default_motor_configs(), backend="mock", clock=lambda: now[0])


def test_rate_is_not_zeroed_by_back_to_back_metrics_calls():
    now = [100.0]
    runtime = _runtime(now)
    runtime.metrics()  # opens the window
    for _ in range(100):
        runtime.receive_frame(_frame(6), received_at=now[0])
    now[0] += 1.0
    first = runtime.metrics()
    now[0] += 0.0005  # the node calls metrics() several times in one publish tick
    second = runtime.metrics()
    assert first.rx_rate_hz == 100.0
    assert second.rx_rate_hz == first.rx_rate_hz


def test_rate_follows_a_change_after_the_window_has_elapsed():
    now = [100.0]
    runtime = _runtime(now)
    runtime.metrics()
    for _ in range(100):
        runtime.receive_frame(_frame(6), received_at=now[0])
    now[0] += 1.0
    assert runtime.metrics().rx_rate_hz == 100.0
    now[0] += 1.0  # no frames in this second
    assert runtime.metrics().rx_rate_hz == 0.0
