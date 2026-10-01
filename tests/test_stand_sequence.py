"""Offline tests for the ramp planner. Pure computation."""

from __future__ import annotations

import pytest

from can_control.stand_sequence import RampError, plan_ramp

LIMITS = {"a": (-1.0, 1.0), "b": (-1.0, 1.0)}


def test_ramp_ends_exactly_at_target_and_respects_the_rate():
    ticks = plan_ramp({"a": 0.5, "b": -0.2}, {"a": 0.0, "b": 0.0}, max_rate_rad_s=0.5, dt=0.05, joint_limits=LIMITS)
    assert ticks[-1] == {"a": 0.0, "b": 0.0}
    previous = {"a": 0.5, "b": -0.2}
    for tick in ticks:
        for name in tick:
            assert abs(tick[name] - previous[name]) <= 0.5 * 0.05 + 1e-12
        previous = tick
    assert len(ticks) == 20  # 0.5 rad at 0.025 rad per tick


def test_all_joints_arrive_on_the_same_tick():
    ticks = plan_ramp({"a": 0.8, "b": 0.1}, {"a": 0.0, "b": 0.0}, max_rate_rad_s=0.4, dt=0.1, joint_limits=LIMITS)
    reached = [i for i, t in enumerate(ticks) if t["b"] == 0.0]
    assert reached == [len(ticks) - 1]  # the small mover does not finish early


def test_already_at_target_gives_one_tick():
    assert plan_ramp({"a": 0.0}, {"a": 0.0}, max_rate_rad_s=1.0, dt=0.05, joint_limits={"a": (-1, 1)}) == [{"a": 0.0}]


@pytest.mark.parametrize("current,target,limits,match", [
    ({"a": 0.0}, {"a": 2.0}, {"a": (-1, 1)}, "outside its limits"),
    ({"a": 2.0}, {"a": 0.0}, {"a": (-1, 1)}, "outside its limits"),
    ({"a": 0.0}, {"b": 0.0}, {"a": (-1, 1), "b": (-1, 1)}, "joint sets differ"),
    ({"a": 0.0}, {"a": 0.0}, {}, "no joint limits"),
    ({"a": float("nan")}, {"a": 0.0}, {"a": (-1, 1)}, "not finite"),
    ({}, {}, {}, "no joints"),
])
def test_unsafe_or_malformed_requests_are_refused(current, target, limits, match):
    with pytest.raises(RampError, match=match):
        plan_ramp(current, target, max_rate_rad_s=1.0, dt=0.05, joint_limits=limits)


@pytest.mark.parametrize("rate,dt", [(0.0, 0.05), (-1.0, 0.05), (1.0, 0.0), (float("inf"), 0.05)])
def test_bad_rate_or_dt_is_refused(rate, dt):
    with pytest.raises(RampError):
        plan_ramp({"a": 0.0}, {"a": 0.5}, max_rate_rad_s=rate, dt=dt, joint_limits={"a": (-1, 1)})
