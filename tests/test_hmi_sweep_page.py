"""Offscreen tests of the hand-sweep block on the calibration page. Hand-built /motor_status, no ROS, no CAN.

Nothing on the page may send; the only write is config/motors.json (a tmp copy here) after the 1 s approval.
"""

import json
import os
import time
from pathlib import Path

import pytest

pytest.importorskip("PySide6")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from can_control.hmi.app import MainWindow, make_app  # noqa: E402
from can_control.hmi.model import DriverStatus, MotorView, urdf_joint  # noqa: E402
from can_control.hmi.oplog import OpLog  # noqa: E402
from test_hmi_calibrate_page import RecordingSource  # noqa: E402

MOTORS = Path(__file__).with_name("fixtures") / "motors_20261001.json"
J = urdf_joint("RR_hip")


@pytest.fixture(scope="module")
def app():
    return make_app()


def no_3d():
    raise RuntimeError("no 3D in this test")


def status(p, *, t, frame=False, enable=False, mode=0):
    s = DriverStatus(received=t, stamp=time.time(), backend="MOCK", interface="", tx_policy="FD_ONLY",
                     tx_authorized=True, operstate="MOCK", bus_state="MOCK", bitrate=None, estop=False, scheduler=True,
                     rx_rate=0.0, tx_rate=0.0, rx_total=0, tx_total=0)
    s.motors[J] = MotorView(slot_index=1, joint_name="RR_hip", motor_id=1, enabled_in_config=False, state="ONLINE",
                            online=True, feedback_valid=True, feedback_stale=False, feedback_age=0.01,
                            requested_enable=enable, fault=False, error_code=0, error_text="", position=p,
                            frame_active=frame, direction=-1 if frame else None, zero_offset=0.0 if frame else None,
                            mode=mode)
    return s


@pytest.fixture
def win(app, tmp_path):
    cfg = tmp_path / "motors.json"
    cfg.write_text(MOTORS.read_text(encoding="utf-8"), encoding="utf-8")
    src = RecordingSource()
    w = MainWindow(src, oplog=OpLog(tmp_path / "logs", source=src.label), view_factory=no_3d,
                   poses_dir=tmp_path / "poses")
    w.sweep_config_path = cfg
    w.resize(1280, 720)
    w.show()
    app.processEvents()
    w.set_page("calib")
    w.calib_page.sw_joint.setCurrentIndex(w.calib_page.sw_joint.findData(J))
    src.calls.clear()
    yield w, src, cfg
    w.close()


def play(w, points, t0=None):
    """Feed (seconds, raw p) through the status handler, as /motor_status would."""
    base = time.monotonic() if t0 is None else t0
    for t, p in points:
        w._on_status(status(p, t=base + t))
    w.refresh()


def good_sweep(dt=0.2):
    pts, t = [], 0.0
    for a, b, d in ((0.0, -1.0, 2.0), (-1.0, 1.0, 4.0), (1.0, 0.1, 2.0)):   # first toward raw -: "+" = raw -
        n = int(d / dt)
        pts += [(t + i * dt, a + (b - a) * i / n) for i in range(n)]
        t += d
    pts += [(t + i * dt, 0.1) for i in range(20)]                       # 4 s stand
    return pts


def test_sweep_records_computes_and_writes_after_approval(win):
    w, src, cfg = win
    p = w.calib_page
    before = cfg.read_text(encoding="utf-8")
    w._on_status(status(0.0, t=time.monotonic()))
    w.refresh()
    assert p.sw_start.isEnabled()
    p.sw_start.click()
    assert w.sweep_recording and p.sw_finish.isEnabled()
    play(w, good_sweep())
    p.sw_finish.click()
    r = w.sweep_result
    assert r.ok and r.direction == -1 and r.zero_offset == pytest.approx(0.1)
    assert p.sw_apply.isVisible() and "direction: null → -1" in p.sw_diff.text()
    assert cfg.read_text(encoding="utf-8") == before                    # nothing written before the approval
    p.sw_apply.confirmed.emit()                                         # the 1 s hold
    hip = next(x for x in json.loads(cfg.read_text(encoding="utf-8")) if x["joint_name"] == "RR_hip")
    assert hip["direction"] == -1 and hip["zero_offset"] == pytest.approx(0.1) and hip["enabled_in_config"]
    assert list(cfg.parent.glob("motors.json.bak-*")) and "重啟 driver" in p.sw_done.text()
    assert "這個檔在這台電腦上" in p.sw_done.text()
    assert list((cfg.parent / "logs").glob("sweep_RR_hip_*.json"))
    assert not p.sw_apply.isVisible() and w.sweep_slots is None        # one approval writes once
    assert src.calls == []                                             # the page never sends


def test_refused_sweep_shows_reason_and_cannot_be_written(win):
    w, src, cfg = win
    p = w.calib_page
    before = cfg.read_text(encoding="utf-8")
    w._on_status(status(0.0, t=time.monotonic()))
    w.sweep_start()
    play(w, [(i * 0.2, 0.0) for i in range(30)])                       # never moved
    w.sweep_finish()
    assert not w.sweep_result.ok and "沒有超過 10°" in p.sw_reason.text()
    assert not p.sw_apply.isVisible()
    w.sweep_apply()
    assert cfg.read_text(encoding="utf-8") == before and "沒有可寫入" in p.sw_reason.text()
    assert src.calls == []


def test_sweep_does_not_start_or_record_while_the_joint_may_be_powered(win):
    w, _, _ = win
    p = w.calib_page
    w._on_status(status(0.0, t=time.monotonic(), enable=True))
    w.refresh()
    assert not p.sw_start.isEnabled()
    w.sweep_start()
    assert not w.sweep_recording and "已要求 Enable" in p.sw_reason.text()
    w._on_status(status(0.0, t=time.monotonic()))
    w.sweep_start()
    assert w.sweep_recording
    w._on_status(status(0.0, t=time.monotonic()))
    w._on_status(status(0.5, t=time.monotonic(), mode=1))               # a staged command appears: the run is void
    w.refresh()
    assert not w.sweep_recording and w.sweep_samples == [] and "已停止並清除" in p.sw_reason.text()


def test_a_changed_motor_id_voids_the_run(win):
    from dataclasses import replace
    w, _, _ = win
    w._on_status(status(0.0, t=time.monotonic()))
    w.sweep_start()
    s = status(0.1, t=time.monotonic())
    s.motors[J] = replace(s.motors[J], motor_id=7)
    w._on_status(s)
    w.refresh()
    assert not w.sweep_recording and "motor_id" in w.calib_page.sw_reason.text()


def test_frame_active_joint_records_raw_p(win):
    w, _, _ = win
    w._on_status(status(0.2, t=time.monotonic(), frame=True))         # q 0.2, direction -1, zero 0 -> p -0.2
    w.sweep_start()
    w._on_status(status(0.3, t=time.monotonic(), frame=True))
    assert [round(v, 6) for _, v in w.sweep_samples] == [-0.2, -0.3]   # start sample + one update, both raw


def test_leaving_the_page_or_joint_stops_and_clears_the_recording(win):
    w, _, _ = win
    w._on_status(status(0.0, t=time.monotonic()))
    w.sweep_start()
    w._on_status(status(0.1, t=time.monotonic()))
    w.set_page("table")
    assert not w.sweep_recording and w.sweep_samples == []
    w.set_page("calib")
    w._on_status(status(0.0, t=time.monotonic()))
    w.sweep_start()
    w.calib_page.sw_joint.setCurrentIndex(w.calib_page.sw_joint.findData(urdf_joint("RR_calf")))
    assert not w.sweep_recording and w.sweep_joint == urdf_joint("RR_calf")


def test_legacy_flow_is_folded_by_default(win):
    w, _, _ = win
    p = w.calib_page
    assert not p.legacy.isVisible() and not p.legacy_btn.isChecked()
    p.legacy_btn.click()
    assert p.legacy.isVisible()


def test_a_feedback_gap_at_the_start_or_the_end_refuses_the_sweep(win):
    # round-2 review: the first move made during a gap right after 「開始記錄」 would invert the direction
    w, _, cfg = win
    t0 = time.monotonic()
    w._on_status(status(0.0, t=t0))
    w.sweep_start()
    play(w, [(t, p) for t, p in good_sweep() if t >= 4.0], t0=t0 + 3.0)   # feedback back only after 7 s
    w.sweep_finish()
    assert not w.sweep_result.ok and any("回授中斷" in e for e in w.sweep_result.errors)
    w._on_status(status(0.0, t=time.monotonic()))
    w.sweep_start()
    play(w, good_sweep(), t0=time.monotonic() - 20.0)                  # last sample 6 s ago: stand not seen
    w.sweep_finish()
    assert not w.sweep_result.ok and any("按「完成」時回授已中斷" in e for e in w.sweep_result.errors)


def sweep_without_stand(dt=0.2):
    return good_sweep(dt)[:-20]                                         # same moves, no 4 s stand at the end


def test_recorded_stand_zero_finishes_a_sweep_without_the_stand_pose(win):
    w, src, cfg = win
    p = w.calib_page
    (cfg.parent / "stand_zero.json").write_text(json.dumps({"source": "test", "joints": {"RR_hip": 0.1}}),
                                                encoding="utf-8")
    w._on_status(status(0.0, t=time.monotonic()))
    w.sweep_start()
    play(w, sweep_without_stand())
    w.sweep_finish()
    assert w.sweep_result.ok and w.sweep_result.zero_offset == pytest.approx(0.1)
    assert w.sweep_slots[1]["zero_offset"] == pytest.approx(0.1)
    assert "stand_zero.json" in p.sw_reason.text()
    p.sw_apply.confirmed.emit()
    hip = next(x for x in json.loads(cfg.read_text(encoding="utf-8")) if x["joint_name"] == "RR_hip")
    assert hip["zero_offset"] == pytest.approx(0.1)
    record = json.loads(next((cfg.parent / "logs").glob("sweep_RR_hip_*.json")).read_text(encoding="utf-8"))
    assert record["zero_source"] == "stand_zero.json"
    assert src.calls == []


def test_malformed_stand_zero_refuses_the_sweep(win):
    w, src, cfg = win
    before = cfg.read_text(encoding="utf-8")
    (cfg.parent / "stand_zero.json").write_text("{not json", encoding="utf-8")
    w._on_status(status(0.0, t=time.monotonic()))
    w.sweep_start()
    play(w, good_sweep())
    w.sweep_finish()
    assert not w.sweep_result.ok and any("stand_zero.json" in e for e in w.sweep_result.errors)
    assert w.sweep_slots is None and not w.calib_page.sw_apply.isVisible()
    assert cfg.read_text(encoding="utf-8") == before and src.calls == []


def test_stand_zero_outside_the_swept_travel_is_refused_and_inside_the_tolerance_is_not():
    """A stale recorded zero (motor replaced, Set Zero sent) must not silently widen the limits into an unswept range."""
    from can_control.hmi.sweep import STAND_ZERO_OUTSIDE_SWEEP_TOL_RAD, analyse
    pts = [(0.0, 0.0), (0.5, 1.0), (1.0, -1.0), (1.5, 0.1)]          # travel [-1.0, 1.0] rad
    far = analyse(pts, first_sign=1, zero_offset=1.0 + STAND_ZERO_OUTSIDE_SWEEP_TOL_RAD + 0.05)
    assert not far.ok and any("stand_zero.json 的零點" in e and "不在這次掃過的行程" in e for e in far.errors), far.errors
    assert not analyse(pts, first_sign=1, zero_offset=-1.0 - STAND_ZERO_OUTSIDE_SWEEP_TOL_RAD - 0.05).ok
    near = analyse(pts, first_sign=1, zero_offset=1.0 + STAND_ZERO_OUTSIDE_SWEEP_TOL_RAD - 0.05)
    assert near.ok and near.errors == [] and near.max_position == pytest.approx(1.0 + STAND_ZERO_OUTSIDE_SWEEP_TOL_RAD - 0.05)
    assert analyse(pts, first_sign=1, zero_offset=-1.0 - STAND_ZERO_OUTSIDE_SWEEP_TOL_RAD + 0.05).ok
