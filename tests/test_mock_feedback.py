"""Offline test: the MOCK backend feeds every assigned slot, not only Node 6. No CAN; mock/offline only."""

from __future__ import annotations

from dataclasses import replace

from can_control.motor_model import default_motor_configs
from can_control.ros2.motor_runtime import MitMotorRuntime

# Same slot -> ID layout as config/motors.json (slot 5 unassigned), built in memory; a test fixture only.
SLOT_IDS = {1: 1, 2: 2, 3: 3, 4: 4, 6: 6, 7: 7, 8: 8, 9: 9, 10: 10}


def test_one_mock_tick_makes_every_assigned_slot_fresh_and_no_other():
    configs = [replace(c, motor_id=SLOT_IDS.get(c.slot_index)) for c in default_motor_configs()]
    rt = MitMotorRuntime(configs, backend="mock", clock=lambda: 100.0)
    rt.mock_feedback_tick(now=100.0)
    assert {name for name, *_ in rt.joint_feedback()} == {c.joint_name for c in configs if c.motor_id is not None}
    for slot in (5, 11, 12):  # unassigned slots get nothing
        assert rt.manager.get_motor(slot).state.last_feedback_time is None
    assert set(rt.manager.discovered_motors) == set(SLOT_IDS.values())  # no phantom IDs
