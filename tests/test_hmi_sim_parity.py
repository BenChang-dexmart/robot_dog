"""SimSource must answer like the real driver at HEAD (motor_runtime.MitMotorRuntime, motor_node._motor_status).

Mock/offline only: no ROS, no CAN. Positions in the commands are joint coordinates (as the GUI sends them).
"""

import json

import pytest

pytest.importorskip("PySide6")

from can_control.hmi.sim_source import SimSource  # noqa: E402
from can_control.hmi import sim_source  # noqa: E402

POSITION, VELOCITY, RAW_MIT = 1, 2, 3


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


@pytest.fixture
def make_sim(tmp_path, monkeypatch):
    """Build a SimSource on a temporary motors.json whose FR_calf slot is edited by the test."""

    fixture = sim_source.MOTORS_JSON   # read here: conftest's autouse fixture has already pointed it at the snapshot

    def make(edit=None):
        slots = json.loads(fixture.read_text(encoding="utf-8"))
        slot = next(s for s in slots if s["joint_name"] == "FR_calf")
        slot.update(motor_id=6, enabled_in_config=True, mapping_confirmed=True, min_position=-1.0,
                    max_position=1.0, max_velocity=5.0, max_torque=3.0, max_kp=50.0, max_kd=5.0)
        if edit:
            edit(slot)
        path = tmp_path / "motors.json"
        path.write_text(json.dumps(slots), encoding="utf-8")
        monkeypatch.setattr("can_control.hmi.sim_source.MOTORS_JSON", path)
        clock = Clock()
        src = SimSource(autostart=False, clock=clock)
        src.reply_delay_s = 0.0   # replies delivered at once
        return src, clock

    return make


def send(src, cb_log, **fields):
    fields.setdefault("joint_name", "FR_calf")
    fields.setdefault("velocity", 0.0)
    fields.setdefault("torque_ff", 0.0)
    fields.setdefault("kd", 0.5)
    src.send_command(fields, lambda ok, msg: cb_log.append((ok, msg)))
    return cb_log[-1]


def enable(src, cb_log, on=True):
    src.send_enable("FR_calf", on, lambda ok, msg: cb_log.append((ok, msg)))
    return cb_log[-1]


def motor(src):
    return src.snapshot(src.clock()).motors["FR_calf_joint"]


# ---- 1. command timeout: hold like the driver -------------------------------------------------------

def test_stale_stiff_position_command_is_held_not_released(make_sim):
    src, clock = make_sim()
    log = []
    assert enable(src, log)[0]
    assert send(src, log, mode=POSITION, position=0.0, kp=5.0)[0]
    clock.t += 1.0                                   # 1 s after the last command, > command_timeout_s
    src.step()
    st = src.state["FR_calf"]
    assert st["enabled"] is True                     # driver: POSITION with kp > 0 is held
    assert st["cmd"]["velocity"] == 0.0 and st["cmd"]["torque_ff"] == 0.0
    assert st["cmd"]["position"] == 0.0              # held at the last commanded position


def test_stale_raw_mit_with_kp_is_held(make_sim):
    src, clock = make_sim()
    log = []
    enable(src, log)
    send(src, log, mode=RAW_MIT, position=0.1, kp=5.0)
    clock.t += 1.0
    src.step()
    assert src.state["FR_calf"]["enabled"] is True


def test_stale_velocity_command_is_released(make_sim):
    src, clock = make_sim()
    log = []
    enable(src, log)
    send(src, log, mode=VELOCITY, position=0.0, velocity=0.5, kp=0.0)
    clock.t += 1.0
    src.step()
    assert src.state["FR_calf"]["enabled"] is False and src.state["FR_calf"]["cmd"] is None


def test_stale_position_command_with_zero_kp_is_released(make_sim):
    src, clock = make_sim()
    log = []
    enable(src, log)
    send(src, log, mode=POSITION, position=0.0, kp=0.0)
    clock.t += 1.0
    src.step()
    assert src.state["FR_calf"]["enabled"] is False


def test_stale_position_command_with_kp_below_one_lsb_is_released(make_sim):
    """Driver: kp below one 12-bit LSB packs as 0, so the hold is not kept (motor_runtime command-timeout branch)."""
    src, clock = make_sim()
    log = []
    enable(src, log)
    assert send(src, log, mode=POSITION, position=0.0, kp=sim_source.KP_LSB / 2)[0]
    clock.t += 1.0
    src.step()
    assert src.state["FR_calf"]["enabled"] is False


def test_stale_position_command_with_kp_of_one_lsb_is_held(make_sim):
    src, clock = make_sim()
    log = []
    enable(src, log)
    assert send(src, log, mode=POSITION, position=0.0, kp=sim_source.KP_LSB)[0]
    clock.t += 1.0
    src.step()
    assert src.state["FR_calf"]["enabled"] is True


# ---- 2. calibration from the config, joint coordinates ----------------------------------------------

def test_config_frame_is_used_and_reported_in_joint_coordinates(make_sim):
    def calibrated(slot):
        slot.update(direction=-1, zero_offset=0.5)

    src, _ = make_sim(calibrated)
    mv = motor(src)
    assert mv.calibrated is True and mv.frame_active is True
    assert (mv.direction, mv.zero_offset) == (-1, 0.5)
    src.state["FR_calf"]["p"] = 0.0                  # raw 0.0 -> joint q = -1 * (0.0 - 0.5) = 0.5
    mv = motor(src)
    assert mv.position == pytest.approx(0.5)
    assert (mv.min_position, mv.max_position) == pytest.approx((-0.5, 1.5)) # raw [-1, 1] -> q = -(p - 0.5)


def test_mock_calibration_only_when_config_has_none(make_sim):
    src, _ = make_sim()                              # FR_calf has no direction/zero_offset in this config
    mv = motor(src)
    assert (mv.direction, mv.zero_offset) == (1, -0.40) and mv.frame_active is True


# ---- 3. start position inside the limits -------------------------------------------------------------

def test_start_position_is_zero_offset_when_inside_limits(make_sim):
    src, _ = make_sim(lambda slot: slot.update(direction=1, zero_offset=0.2))
    assert src.state["FR_calf"]["p"] == pytest.approx(0.2)


def test_start_position_is_middle_of_limits_when_zero_offset_outside(make_sim):
    src, _ = make_sim(lambda slot: slot.update(direction=1, zero_offset=1.5))
    assert src.state["FR_calf"]["p"] == pytest.approx(0.0)   # (-1 + 1) / 2


# ---- 4. driver checks the sim lacked ----------------------------------------------------------------

def test_position_step_over_limit_is_refused_with_driver_text(make_sim):
    src, _ = make_sim(lambda slot: slot.update(direction=1, zero_offset=0.0))
    log = []
    enable(src, log)
    p0 = src.state["FR_calf"]["p"]
    ok, msg = send(src, log, mode=POSITION, position=p0 + 0.2, kp=5.0)   # 11.5 deg > 10 deg step
    assert ok is False
    assert msg.startswith("position step 11.5 deg exceeds max_position_step_rad (10.0 deg)")
    assert send(src, log, mode=POSITION, position=p0 + 0.1, kp=5.0)[0] is True   # 5.7 deg: accepted


def test_position_step_is_measured_from_the_last_accepted_target(make_sim):
    src, _ = make_sim(lambda slot: slot.update(direction=1, zero_offset=0.0))
    log = []
    enable(src, log)
    p0 = src.state["FR_calf"]["p"]
    assert send(src, log, mode=POSITION, position=p0 + 0.1, kp=5.0)[0]
    assert send(src, log, mode=POSITION, position=p0 + 0.2, kp=5.0)[0]   # 0.1 rad from the previous target
    assert send(src, log, mode=POSITION, position=p0 + 0.5, kp=5.0)[0] is False


def test_enable_refused_when_feedback_is_outside_the_range(make_sim):
    src, _ = make_sim(lambda slot: slot.update(direction=1, zero_offset=0.0))
    src.state["FR_calf"]["p"] = 1.0 + 0.05           # 2.9 deg beyond max 1.0 rad: allowed (3 deg tolerance)
    log = []
    assert enable(src, log)[0] is True
    enable(src, log, on=False)
    src.state["FR_calf"]["online"] = True            # the Disable above silenced it (no safe poll)
    src.state["FR_calf"]["p"] = 1.0 + 0.06           # 3.4 deg: refused
    ok, msg = enable(src, log)
    assert ok is False
    assert msg == "current position is more than 3 deg outside the safety range; Enable refused"


# ---- 5. screenshot rigs (can_control.hmi.screens) construct and report their extra joints ------------------------

def test_screen_sim_subclasses_construct_and_commissioned_extras_have_a_frame():
    from can_control.hmi import screens
    from can_control.hmi.app import make_app

    make_app()
    for cls in (screens.RosLabelledSim, screens.FramedSim, screens.CommissionedSim):
        assert cls().cfg
    src = screens.CommissionedSim()
    status = src.snapshot(src.clock())
    for joint, (direction, zero_offset) in screens.CommissionedSim.EXTRA.items():
        mv = status.motors[joint + "_joint"]
        assert mv.frame_active is True and mv.calibrated is True
        assert (mv.direction, mv.zero_offset) == (direction, zero_offset)
