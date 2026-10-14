"""Offscreen tests of the three-capture calibration block (＋端, −端, 零位) on the calibration page. Hand-built /motor_status,
a fake controller clock, no ROS, no CAN.

Nothing on the page may send; the only write is config/motors.json (a tmp copy here) after the 1 s approval.
"""

import json
import os
from pathlib import Path

import pytest

pytest.importorskip("PySide6")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from can_control.hmi import app as app_module  # noqa: E402
from can_control.hmi.app import MainWindow, make_app  # noqa: E402
from can_control.hmi.model import DriverStatus, MotorView, slot_joint, urdf_joint  # noqa: E402
from can_control.hmi.oplog import OpLog  # noqa: E402
from can_control.hmi.sweep import bar_angle  # noqa: E402
from can_control.hmi.urdf_model import UrdfModel  # noqa: E402
from test_hmi_calibrate_page import RecordingSource  # noqa: E402

MOTORS = Path(__file__).with_name("fixtures") / "motors_20261001.json"
HIP = urdf_joint("RR_hip")
CALF = urdf_joint("RR_calf")


@pytest.fixture(scope="module")
def app():
    return make_app()


@pytest.fixture(scope="module")
def model():
    return UrdfModel()


class FakeClock:
    """Controller clock (seconds). Captures use the samples of the last 0.5 s of this clock."""

    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def no_3d():
    raise RuntimeError("no 3D in this test")


def status(p, *, t, joint=HIP, frame=False, enable=False, mode=0, stale=False, motor_id=1, backend="MOCK", interface=""):
    s = DriverStatus(received=t, stamp=t, backend=backend, interface=interface, tx_policy="FD_ONLY",
                     tx_authorized=True, operstate="MOCK", bus_state="MOCK", bitrate=None, estop=False, scheduler=True,
                     rx_rate=0.0, tx_rate=0.0, rx_total=0, tx_total=0)
    s.motors[joint] = MotorView(slot_index=1, joint_name=slot_joint(joint), motor_id=motor_id, enabled_in_config=False,
                                state="ONLINE", online=True, feedback_valid=True, feedback_stale=stale,
                                feedback_age=0.01 if not stale else 5.0, requested_enable=enable, fault=False,
                                error_code=0, error_text="", position=p, frame_active=frame,
                                direction=-1 if frame else None, zero_offset=0.0 if frame else None, mode=mode)
    return s


@pytest.fixture
def win(app, tmp_path):
    cfg = tmp_path / "motors.json"
    cfg.write_text(MOTORS.read_text(encoding="utf-8"), encoding="utf-8")
    src = RecordingSource()
    w = MainWindow(src, oplog=OpLog(tmp_path / "logs", source=src.label), view_factory=no_3d,
                   poses_dir=tmp_path / "poses")
    w.sweep_config_path = cfg
    w.controller.clock = FakeClock()
    w.pose.clock = w.controller.clock
    w.resize(1280, 720)
    w.show()
    app.processEvents()
    w.set_page("calib")
    w.calib_page.sw_joint.setCurrentIndex(w.calib_page.sw_joint.findData(HIP))
    src.calls.clear()
    yield w, src, cfg
    w.close()


def hold(w, p, *, joint=HIP, n=5, **kw):
    """n still statuses of raw p over the last 0.4 s of the fake clock, as /motor_status would deliver them."""
    now = w.controller.clock.t
    for i in range(n):
        w._on_status(status(p, t=now - 0.1 * (n - 1 - i), joint=joint, **kw))
    w.refresh()


def next_pose(w, seconds=1.0):
    """Move on in time, so the 0.5 s window of the previous capture is over (the operator moves the joint)."""
    w.controller.clock.t += seconds


def test_three_captures_then_approval_writes_direction_zero_and_limits(win, model):
    w, src, cfg = win
    p = w.calib_page
    before_text = cfg.read_text(encoding="utf-8")
    d, z = -1, 0.1                                       # the synthetic joint: p = z + d * q
    hold(w, z + d * 0.6)                                 # ＋端: q = +0.6
    p.sw_plus.click()
    assert w.sweep_caps["plus"]["p"] == pytest.approx(z + d * 0.6)
    next_pose(w)
    hold(w, z - d * 0.6)                                 # −端: q = -0.6
    p.sw_minus.click()
    next_pose(w)
    p.sw_in1.setText(str(bar_angle(model, "RR", "hip", 0.2)))   # the inclinometer at the stand pose: q = 0.2
    hold(w, z + d * 0.2)
    p.sw_zero.click()
    r = w.sweep_result
    assert r.ok and r.errors == [], r.errors
    assert r.direction == -1 and r.zero_offset == pytest.approx(z, abs=1e-4)
    assert r.min_position == pytest.approx(-0.5) and r.max_position == pytest.approx(0.7)
    assert p.sw_apply.isVisible() and "direction: null → -1" in p.sw_diff.text()
    assert cfg.read_text(encoding="utf-8") == before_text   # nothing written before the approval
    p.sw_apply.confirmed.emit()                             # the 1 s hold
    hip = next(x for x in json.loads(cfg.read_text(encoding="utf-8")) if x["joint_name"] == "RR_hip")
    assert hip["direction"] == -1 and hip["zero_offset"] == pytest.approx(z, abs=1e-4) and hip["enabled_in_config"]
    assert hip["min_position"] == pytest.approx(-0.5) and hip["max_position"] == pytest.approx(0.7)
    assert list(cfg.parent.glob("motors.json.bak-*")) and "重啟 driver" in p.sw_done.text()
    assert "這個檔在這台電腦上" in p.sw_done.text()
    record = json.loads(next((cfg.parent / "logs").glob("sweep_RR_hip_*.json")).read_text(encoding="utf-8"))
    assert set(record["captures"]) == {"plus", "minus", "zero"} and record["captures"]["zero"]["inputs_deg"]
    assert record["captures"]["zero"]["backend"] == "MOCK" and record["captures"]["zero"]["interface"] == ""
    assert not p.sw_apply.isVisible() and w.sweep_slots is None   # one approval writes once
    assert src.calls == []                                        # the page never sends


def test_stale_feedback_refuses_the_capture(win):
    w, _, _ = win
    hold(w, 0.3, stale=True)
    w.sweep_capture("plus")
    assert "plus" not in w.sweep_caps and "沒有新鮮回授" in w.calib_page.sw_reason.text()


def test_a_moving_joint_refuses_the_capture(win):
    w, _, _ = win
    now = w.controller.clock.t
    for i, p in enumerate((0.0, 0.01, 0.02, 0.03, 0.04)):      # 0.04 rad = 2.3 deg within 0.4 s
        w._on_status(status(p, t=now - 0.4 + 0.1 * i))
    w.refresh()
    w.sweep_capture("plus")
    assert "plus" not in w.sweep_caps and "還在動" in w.calib_page.sw_reason.text()


def test_each_row_is_recaptured_alone(win):
    w, src, _ = win
    p = w.calib_page
    hold(w, 0.5)
    p.sw_plus.click()
    next_pose(w)
    hold(w, -0.5)
    p.sw_minus.click()
    minus_before = dict(w.sweep_caps["minus"])
    next_pose(w)
    hold(w, 0.9)
    p.sw_plus.click()                                        # replaces the plus row only
    assert w.sweep_caps["plus"]["p"] == pytest.approx(0.9)
    assert w.sweep_caps["minus"] == minus_before
    assert "✓" in p.sw_val["plus"].text() and "✓" in p.sw_val["minus"].text() and "尚未擷取" in p.sw_val["zero"].text()
    assert src.calls == []


def test_changing_the_joint_clears_the_captures(win):
    w, _, _ = win
    hold(w, 0.5)
    w.calib_page.sw_plus.click()
    assert w.sweep_caps
    w.calib_page.sw_joint.setCurrentIndex(w.calib_page.sw_joint.findData(CALF))
    assert w.sweep_caps == {} and w.sweep_result is None and w.sweep_joint == CALF


def approve_hip(w, model):
    """The three captures of RR_hip and the 1 s approval, as in the first test (this sets sweep_done)."""
    p = w.calib_page
    d, z = -1, 0.1
    hold(w, z + d * 0.6)
    p.sw_plus.click()
    next_pose(w)
    hold(w, z - d * 0.6)
    p.sw_minus.click()
    next_pose(w)
    p.sw_in1.setText(str(bar_angle(model, "RR", "hip", 0.2)))
    hold(w, z + d * 0.2)
    p.sw_zero.click()
    p.sw_apply.confirmed.emit()
    assert "已寫入" in p.sw_done.text() and p.sw_done.isVisible()


def test_the_written_message_is_hidden_after_a_joint_change_and_a_capture(win, model):
    w, _, _ = win
    p = w.calib_page
    approve_hip(w, model)
    next_pose(w)
    p.sw_joint.setCurrentIndex(p.sw_joint.findData(CALF))   # applied on RR_hip; now select RR_calf and capture there
    assert w.sweep_done == "" and not p.sw_done.isVisible()  # the select path clears it, before any capture
    hold(w, 0.3, joint=CALF)
    p.sw_plus.click()
    assert "plus" in w.sweep_caps
    assert w.sweep_done == "" and p.sw_done.text() == "" and not p.sw_done.isVisible()


def test_a_new_capture_on_the_same_joint_hides_the_written_message(win, model):
    w, _, _ = win
    p = w.calib_page
    approve_hip(w, model)
    next_pose(w)
    hold(w, 0.3)                                            # RR_hip again, still: the capture path clears the message
    p.sw_plus.click()
    assert "plus" in w.sweep_caps
    assert w.sweep_done == "" and p.sw_done.text() == "" and not p.sw_done.isVisible()


def test_changing_the_joint_clears_both_inclinometer_inputs(win):
    w, _, _ = win
    p = w.calib_page
    p.sw_in1.setText("12.5")
    p.sw_joint.setCurrentIndex(p.sw_joint.findData(CALF))
    assert p.sw_in1.text() == ""
    p.sw_in1.setText("1.5")
    p.sw_in2.setText("2.5")
    thigh = urdf_joint("RR_thigh")
    p.sw_joint.setCurrentIndex(p.sw_joint.findData(thigh))
    assert w.sweep_joint == thigh and p.sw_in1.text() == "" and p.sw_in2.text() == ""


def test_a_driver_backend_or_interface_change_drops_the_earlier_captures(win):
    w, _, _ = win
    hold(w, 0.5)                                            # MOCK, interface ""
    w.calib_page.sw_plus.click()
    assert "plus" in w.sweep_caps
    next_pose(w)
    hold(w, -0.5, backend="ROS", interface="can0")          # the driver now runs on another backend and bus
    w.calib_page.sw_minus.click()
    assert set(w.sweep_caps) == {"minus"}
    assert (w.sweep_caps["minus"]["backend"], w.sweep_caps["minus"]["interface"]) == ("ROS", "can0")


def test_a_joint_that_may_be_powered_cannot_be_captured(win):
    w, _, _ = win
    hold(w, 0.5, enable=True)
    assert not w.calib_page.sw_plus.isEnabled()
    w.sweep_capture("plus")
    assert "plus" not in w.sweep_caps and "已要求 Enable" in w.calib_page.sw_reason.text()


def test_calf_uses_two_inputs_and_their_difference(win, model):
    w, src, cfg = win
    p = w.calib_page
    w.calib_page.sw_joint.setCurrentIndex(w.calib_page.sw_joint.findData(CALF))
    assert p.sw_in2.isVisible() and "小腿桿" in p.sw_in1_label.text() and "大腿桿" in p.sw_in2_label.text()
    assert "小腿桿 − 大腿桿" in p.sw_convention.text()
    d, z = 1, 0.3
    hold(w, z + d * 0.6, joint=CALF)
    p.sw_plus.click()
    next_pose(w)
    hold(w, z - d * 0.6, joint=CALF)
    p.sw_minus.click()
    next_pose(w)
    thigh_reading, q_calf = 17.0, 0.2
    p.sw_in1.setText(str(thigh_reading + bar_angle(model, "RR", "calf", q_calf)))   # 小腿桿
    p.sw_in2.setText(str(thigh_reading))                                            # 大腿桿
    hold(w, z + d * q_calf, joint=CALF)
    p.sw_zero.click()
    r = w.sweep_result
    assert r.ok and r.direction == 1 and r.zero_offset == pytest.approx(z, abs=1e-4), r.errors
    assert w.sweep_caps["zero"]["angle_deg"] == pytest.approx(bar_angle(model, "RR", "calf", q_calf))
    assert src.calls == []


def test_zero_outside_the_limits_is_a_warning_and_can_be_approved(win, model):
    w, _, cfg = win
    p = w.calib_page
    hold(w, 0.7)
    p.sw_plus.click()
    next_pose(w)
    hold(w, -0.5)
    p.sw_minus.click()
    next_pose(w)
    p.sw_in1.setText(str(bar_angle(model, "RR", "hip", -1.0)))   # zero = 0.1 - (-1.0) = 1.1, above the max 0.7
    hold(w, 0.1)
    p.sw_zero.click()
    assert w.sweep_result.ok and w.sweep_result.errors == []
    assert any("不在限位內" in x for x in w.sweep_result.warnings)
    assert "不在限位內" in p.sw_reason.text() and p.sw_apply.isVisible()


def test_the_stand_zero_file_is_never_read(win, model):
    w, _, cfg = win
    (cfg.parent / "stand_zero.json").write_text("{not json", encoding="utf-8")
    assert not hasattr(app_module, "load_stand_zero")
    d, z = 1, 0.1                                        # p = z + d * q; the garbage file must not change this
    hold(w, z + d * 0.6)
    w.calib_page.sw_plus.click()
    next_pose(w)
    hold(w, z - d * 0.6)
    w.calib_page.sw_minus.click()
    next_pose(w)
    w.calib_page.sw_in1.setText(str(bar_angle(model, "RR", "hip", 0.2)))
    hold(w, z + d * 0.2)
    w.calib_page.sw_zero.click()
    r = w.sweep_result
    assert r.ok and r.direction == 1 and r.zero_offset == pytest.approx(z, abs=1e-4), r.errors
    assert not any("stand_zero" in x for x in r.errors + r.warnings)


def test_an_empty_or_non_numeric_inclinometer_reading_refuses_the_zero(win):
    w, _, _ = win
    hold(w, 0.1)
    w.calib_page.sw_in1.setText("")
    w.sweep_capture("zero")
    assert "zero" not in w.sweep_caps and "度數" in w.calib_page.sw_reason.text()
    w.calib_page.sw_in1.setText("1,5")
    w.sweep_capture("zero")
    assert "zero" not in w.sweep_caps and "度數" in w.calib_page.sw_reason.text()


def test_a_frame_active_joint_captures_the_raw_p(win):
    w, _, _ = win
    hold(w, 0.2, frame=True)                              # q 0.2, direction -1, zero 0 -> raw p -0.2
    w.sweep_capture("plus")
    assert w.sweep_caps["plus"]["p"] == pytest.approx(-0.2)
