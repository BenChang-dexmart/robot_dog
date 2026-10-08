"""Offline test: Direct Debug decodes MIT feedback with each drive's configured ranges (fake transport, no CAN)."""

from __future__ import annotations

import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import types

import pytest

pytest.importorskip("PySide6")   # the M2 backend imports Qt; the IPC has no GUI stack

from can_control.m2_can_backend import SocketCANWorker
from can_control.motor_model import MotorConfig


class OneFrameTransport:
    def __init__(self, frame) -> None:
        self.frames = [frame]

    def receive(self, timeout: float):
        return self.frames.pop() if self.frames else None


def _frame(motor_id: int):
    # Position code 0xA000: +0.800 rad on a +-3.2 rad drive, +3.125 rad with the +-12.5 rad protocol default.
    return types.SimpleNamespace(arbitration_id=0x10 + motor_id, data=bytes([motor_id, 0xA0, 0x00, 0x7F, 0xF7, 0xFF, 0, 0]),
                                 is_extended_id=False, is_remote_frame=False, is_error_frame=False, is_fd=False)


def test_feedback_decodes_with_the_slot_ranges_else_protocol_defaults():
    worker = SocketCANWorker("can0")
    worker.set_feedback_limits([
        MotorConfig(slot_index=6, joint_name="FR_calf", motor_id=6, mit_p_max=3.2, mit_v_max=65.0, mit_t_max=60.0),
        MotorConfig(slot_index=5, joint_name="FR_thigh", motor_id=5),  # ranges null
    ])
    received = []
    worker.feedback_received.connect(lambda feedback, _received_at: received.append(feedback))
    for motor_id in (6, 5, 7):  # ID 7 is in no slot
        worker._transport = OneFrameTransport(_frame(motor_id))
        worker._receive_one()
    positions = {feedback.motor_id: feedback.position for feedback in received}
    assert positions[6] == pytest.approx(0.8, abs=1e-3)
    assert positions[5] == positions[7] == pytest.approx(3.125, abs=1e-3)
