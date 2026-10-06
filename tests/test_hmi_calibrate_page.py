"""Offscreen tests of the calibration page (design note §19). Hand-built /motor_status, no ROS, no CAN, no driver.

The numbers are synthetic; they check what the page shows, captures, records and saves, and that it never sends.
"""

import json
import math
import os
import time

import pytest

pytest.importorskip("PySide6")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from can_control.hmi.app import NavRail, MainWindow, make_app  # noqa: E402
from can_control.hmi.model import DriverStatus, MotorView, urdf_joint  # noqa: E402
from can_control.hmi.oplog import OpLog  # noqa: E402
from can_control.hmi.sim_source import SimSource  # noqa: E402

PROPOSAL = {"legs": {"RR": {"joints": {
    "RR_hip": {"stand_q_rad": 0.0, "urdf_limit_rad": [-1.5708, 1.5708], "proposed_q_limit_rad": [-1.0, 1.2]},
    "RR_thigh": {"stand_q_rad": 0.0, "urdf_limit_rad": [-1.5708, 0.7854], "proposed_q_limit_rad": [-0.6, 0.5]},
    "RR_calf": {"stand_q_rad": 0.0, "urdf_limit_rad": [-1.0821, 1.0821], "proposed_q_limit_rad": [-0.9, 0.9]},
}},
    "RL": {"joints": {
    "RL_hip": {"stand_q_rad": 0.0, "urdf_limit_rad": [-1.5708, 1.5708], "proposed_q_limit_rad": [-1.0, 1.2]},
    "RL_thigh": {"stand_q_rad": 0.0, "urdf_limit_rad": [-1.5708, 0.7854], "proposed_q_limit_rad": [-0.6, 0.5]},
    "RL_calf": {"stand_q_rad": 0.0, "urdf_limit_rad": [-1.0821, 1.0821], "proposed_q_limit_rad": [-0.9, 0.9]},
}}}}


@pytest.fixture(scope="module")
def app():
    return make_app()


@pytest.fixture(autouse=True)
def _legacy_open(monkeypatch):
    """These tests cover the §19 leg flow, which the page now shows folded under the hand sweep."""
    from can_control.hmi.app import CalibPage
    monkeypatch.setattr(CalibPage, "LEGACY_OPEN", True)


def no_3d():
    raise RuntimeError("no 3D in this test")


class RecordingSource(SimSource):
    """MOCK source without timers that records every send the window attempts (none are expected here)."""

    def __init__(self) -> None:
        super().__init__(autostart=False)
        self.calls: list[str] = []

    def send_enable(self, joint, on, cb):
        self.calls.append("enable")
        return False

    def send_command(self, fields, cb):
        self.calls.append("command")
        return False

    def send_estop(self, stop, cb):
        self.calls.append("estop")
        return False

    def send_poll(self, on, cb):
        self.calls.append("poll")
        return False


def motor(name, p, slot, *, fresh=True, frame=False, enable=False, mode=0) -> MotorView:
    return MotorView(slot_index=slot, joint_name=name, motor_id=slot, enabled_in_config=False, state="ONLINE",
                     online=fresh, feedback_valid=fresh, feedback_stale=not fresh, feedback_age=0.01,
                     requested_enable=enable, fault=False, error_code=0, error_text="",
                     position=p if fresh else None, frame_active=frame, mode=mode)


def status(positions: dict, *, age=0.0, backend="MOCK", interface="", **per_joint) -> DriverStatus:
    s = DriverStatus(received=time.monotonic() - age, stamp=time.time(), backend=backend, interface=interface,
                     tx_policy="RX_ONLY", tx_authorized=False, operstate="MOCK", bus_state="MOCK", bitrate=None,
                     estop=False, scheduler=True, rx_rate=0.0, tx_rate=0.0, rx_total=0, tx_total=0)
    for slot, (name, p) in enumerate(positions.items(), start=1):
        s.motors[urdf_joint(name)] = motor(name, p, slot, **per_joint.get(name, {}))
    return s


@pytest.fixture
def page(app, tmp_path):
    prop = tmp_path / "proposal.json"
    prop.write_text(json.dumps(PROPOSAL), encoding="utf-8")
    src = RecordingSource()
    win = MainWindow(src, oplog=OpLog(tmp_path / "logs", source=src.label), view_factory=no_3d,
                     poses_dir=tmp_path / "poses", calib_proposal=prop)
    win.resize(1280, 720)
    win.show()
    app.processEvents()
    win.set_page("calib")
    src.calls.clear()   # only what the page does counts
    yield win, src, tmp_path
    win.close()


def feed(win, s):
    win._on_status(s)
    win.refresh()


def rows(win):
    return {k: {c: w.text() for c, w in cells.items() if hasattr(w, "text") and c != "measure"}
            for k, cells in win.calib_page.rows.items()}


def test_nav_item_sits_between_diagnostics_and_imu():
    keys = [k for k, _icon, _text in NavRail.ITEMS]
    assert keys.index("calib") == keys.index("diag") + 1 == keys.index("imu") - 1
    assert dict((k, t) for k, _i, t in NavRail.ITEMS)["calib"] == "校準"


def test_capture_direction_and_travel_fill_the_table(page):
    win, src, _ = page
    r = rows(win)
    assert r["hip"]["zero"] == "--" and r["hip"]["q_range"] == "--" and r["hip"]["eff"] == "--"
    assert win.calib_page.rows["hip"]["dir_src"].isVisible()           # DERIVED_UNVERIFIED chip for RR
    assert win.calib_page.rows["hip"]["dir_src"]._kind == "caution"
    feed(win, status({"RR_hip": 0.1, "RR_thigh": 0.2, "RR_calf": 0.3}))
    win.calib_capture()
    s = win.calib["RR"]
    assert [s.joints[n].ref_p for n in ("RR_hip", "RR_thigh", "RR_calf")] == [0.1, 0.2, 0.3]
    feed(win, status({"RR_hip": 0.6, "RR_thigh": 0.2, "RR_calf": 0.3}))
    win.calib_direction("RR_hip")
    assert (s.joints["RR_hip"].direction, s.joints["RR_hip"].direction_source) == (1, "MEASURED")
    feed(win, status({"RR_hip": 0.11, "RR_thigh": 0.2, "RR_calf": 0.3}))
    win.calib_direction("RR_thigh")                                     # no move: refused, derived kept
    assert s.joints["RR_thigh"].direction_source == "DERIVED_UNVERIFIED"
    assert "移動太小" in win.calib_page.result.text()
    win.calib_set_recording(True)
    for p in (-0.9, 1.3, 0.1):
        feed(win, status({"RR_hip": p, "RR_thigh": 0.2 + p / 2, "RR_calf": 0.3 + p / 3}))
    assert (s.joints["RR_hip"].p_min, s.joints["RR_hip"].p_max) == (-0.9, 1.3)
    r = rows(win)
    assert r["hip"]["dir"] == "+1" and win.calib_page.rows["hip"]["dir_src"]._text == "實測"
    assert r["hip"]["p"] == "+0.1000" and r["hip"]["zero"] == "+0.1000"
    assert r["hip"]["p_range"] == "−0.900～+1.300"
    assert r["hip"]["q_range"] == "−57.3°～+68.8°"                      # q = +1 * (p - 0.1)
    assert r["hip"]["prop"] == "−57.3°～+68.8°"
    assert r["hip"]["eff"] != "--"
    assert win.calib_page.rows["hip"]["flags"].text() == "齊全"
    assert "DIRECTION_NOT_MEASURED" in win.calib_page.rows["thigh"]["flags"].toolTip()
    assert "方向未實測" in win.calib_page.rows["thigh"]["flags"].text()


def test_stale_status_is_never_captured_and_is_said_on_screen(page):
    win, _, _ = page
    win.refresh()
    assert "沒有新鮮回授" in win.calib_page.feed._text
    assert not win.calib_page.capture.isEnabled()
    feed(win, status({"RR_hip": 0.1, "RR_thigh": 0.2, "RR_calf": 0.3}, age=2.0))   # last message is 2 s old
    win.calib_capture()
    assert all(c.ref_p is None for c in win.calib["RR"].joints.values())
    assert rows(win)["hip"]["p"] == "--"
    assert "沒有新鮮回授" in win.calib_page.reason.text()


def test_frame_active_shows_the_banner_and_is_not_captured(page):
    win, _, _ = page
    feed(win, status({"RR_hip": 0.1, "RR_thigh": 0.2, "RR_calf": 0.3}, RR_calf={"frame": True}))
    note = win.calib_page.frame_note
    assert note.isVisible() and "此關節 driver 已套用標定，位置不是原始 p，無法在這頁校準" in note.text()
    assert "RR_calf" in note.text()
    win.calib_capture()
    assert win.calib["RR"].joints["RR_calf"].ref_p is None and win.calib["RR"].joints["RR_hip"].ref_p == 0.1
    assert rows(win)["calf"]["p"] == "--"
    assert not win.calib_page.rows["calf"]["measure"].isEnabled()
    assert "driver 已套用標定" in win.calib_page.rows["calf"]["flags"].text()


def test_recording_pauses_while_the_driver_reports_an_enable(page):
    win, _, _ = page
    win.calib_set_recording(True)
    feed(win, status({"RR_hip": 0.5, "RR_thigh": 0.2, "RR_calf": 0.3}, RR_hip={"enable": True}))
    assert win.calib["RR"].joints["RR_hip"].p_min is None
    assert win.calib_page.hazard_note.isVisible() and "不要用手掃" in win.calib_page.hazard_note.text()
    feed(win, status({"RR_hip": 0.5, "RR_thigh": 0.2, "RR_calf": 0.3}))
    assert win.calib["RR"].joints["RR_hip"].p_min == 0.5
    assert not win.calib_page.hazard_note.isVisible()


def test_save_writes_json_and_txt_into_the_log_folder_and_logs(page):
    win, _, tmp = page
    feed(win, status({"RR_hip": 0.1, "RR_thigh": 0.2, "RR_calf": 0.3}, interface="vcan9"))
    win.calib_capture()
    feed(win, status({"RR_hip": 0.6, "RR_thigh": 0.2, "RR_calf": 0.3}, interface="vcan9"))
    win.calib_direction("RR_hip")
    win.calib_save()
    files = sorted((tmp / "logs").glob("calibration_RR_*"))
    assert [f.suffix for f in files] == [".json", ".txt"]
    data = json.loads(files[0].read_text(encoding="utf-8"))
    assert data["backend"] == "MOCK" and data["interface"] == "vcan9"          # verbatim from the latest status
    assert data["joints"]["RR_hip"]["ref_p"] == 0.1 and data["joints"]["RR_hip"]["direction_source"] == "MEASURED"
    assert "NOT a bench measurement" in data["category"]
    txt = files[1].read_text(encoding="utf-8")
    assert "RR_hip" in txt and "尚未核准寫入 config/motors.json" in txt
    assert "不是台架量測" in txt and "手動台架量測" not in txt            # mock data is never headed as a bench measurement
    hint = win.calib_page.hint
    assert hint.isVisible()
    assert hint.text() == f"python3 -m can_control.leg_candidate --leg RR --calibration {files[0]}"
    events = [json.loads(line)["event"] for line in win.oplog.path.read_text(encoding="utf-8").splitlines()]
    assert events.count("calib_zero") == events.count("calib_direction") == events.count("calib_saved") == 1
    assert win.reply.verdict._text == "已存檔"


def test_mock_session_records_the_mock_backend(page):
    win, _, _ = page
    feed(win, status({"RR_hip": 0.1, "RR_thigh": 0.2, "RR_calf": 0.3}))
    win.calib_set_recording(True)
    feed(win, status({"RR_hip": 0.2, "RR_thigh": 0.2, "RR_calf": 0.3}))
    assert win.calib["RR"].to_dict()["backend"] == "MOCK"


def test_the_page_never_calls_the_source(page):
    win, src, _ = page
    feed(win, status({"RR_hip": 0.1, "RR_thigh": 0.2, "RR_calf": 0.3}))
    win.calib_capture()
    for kind, cells in win.calib_page.rows.items():
        cells["measure"].click()
    win.calib_page.record.buttons["on"].click()
    feed(win, status({"RR_hip": 0.9, "RR_thigh": 0.2, "RR_calf": 0.3}))
    win.calib_page.clear.click()
    win.calib_page.save.click()
    win.calib_page.leg.buttons["RL"].click()
    win.calib_page.capture.click()
    win.refresh()
    assert src.calls == []


def test_missing_proposal_file_shows_dashes_and_one_line(app, tmp_path):
    src = RecordingSource()
    missing = tmp_path / "nope.json"
    win = MainWindow(src, oplog=OpLog(tmp_path / "logs"), view_factory=no_3d, calib_proposal=missing)
    try:
        win.set_page("calib")
        feed(win, status({"RR_hip": 0.1, "RR_thigh": 0.2, "RR_calf": 0.3}))
        win.calib_capture()
        assert win.calib_page.proposal_note.text() == f"提案檔不存在：{missing}"
        assert rows(win)["hip"]["prop"] == "--" and rows(win)["hip"]["eff"] == "--"
        missing.write_text("{not json", encoding="utf-8")
        win.set_page("pose")
        win.set_page("calib")                                            # re-read on page entry
        assert win.calib_page.proposal_note.text().startswith("提案檔讀取失敗：JSONDecodeError: ")
        missing.write_text(json.dumps({"legs": {"RR": {"joints": {"RR_hip": {"oops": 1}}}}}), encoding="utf-8")
        win.set_page("pose")
        win.set_page("calib")
        win.calib_set_recording(True)
        for p in (-0.5, 0.5):
            feed(win, status({"RR_hip": p, "RR_thigh": 0.2, "RR_calf": 0.3}))
        win.calib["RR"].joints["RR_hip"].direction_source = "MEASURED"
        win.refresh()
        assert win.calib_page.proposal_note.text().startswith("提案檔格式錯誤（RR）：KeyError: ")
        win.calib_set_leg("RL")
        assert win.calib_page.proposal_note.text().startswith("提案檔沒有 RL 這條腿")
    finally:
        win.close()


def test_leg_switch_keeps_each_session_and_stops_recording(page):
    win, _, _ = page
    feed(win, status({"RR_hip": 0.1, "RR_thigh": 0.2, "RR_calf": 0.3, "RL_hip": 1.1, "RL_thigh": 1.2,
                      "RL_calf": 1.3}))
    win.calib_capture()
    win.calib_set_recording(True)
    win.calib_page.leg.buttons["RL"].click()
    assert win.calib_leg == "RL" and not win.calib_recording
    assert rows(win)["hip"]["joint"] == "RL_hip" and rows(win)["hip"]["zero"] == "--"
    assert not win.calib_page.rows["hip"]["dir_src"].isVisible()        # no derived direction for RL
    win.calib_capture()
    win.set_page("table")                                                # leaving the page keeps the sessions
    win.set_page("calib")
    win.calib_set_leg("RR")
    assert win.calib["RR"].joints["RR_hip"].ref_p == 0.1 and win.calib["RL"].joints["RL_hip"].ref_p == 1.1
    assert rows(win)["hip"]["zero"] == "+0.1000"


def test_a_capture_from_another_backend_or_interface_never_survives(page):
    """A mock capture must not turn into a SOCKETCAN one when the driver restarts on real CAN."""

    win, src, tmp = page
    feed(win, status({"RR_hip": 0.1, "RR_thigh": 0.2, "RR_calf": 0.3}))
    win.calib_capture()
    feed(win, status({"RR_hip": 0.6, "RR_thigh": 0.2, "RR_calf": 0.3}))
    win.calib_direction("RR_hip")
    win.calib_set_recording(True)
    feed(win, status({"RR_hip": -0.5, "RR_thigh": 0.2, "RR_calf": 0.3}))
    s = win.calib["RR"]
    assert s.joints["RR_hip"].direction_source == "MEASURED" and s.joints["RR_hip"].p_min == -0.5
    win.calib_set_recording(False)                      # so only the reset is observed, not new travel
    feed(win, status({"RR_hip": 0.9, "RR_thigh": 0.8, "RR_calf": 0.7}, backend="SOCKETCAN", interface="can0"))
    win.calib_capture()
    assert s.backend == "SOCKETCAN" and s.interface == "can0"
    assert s.joints["RR_hip"].p_min is None
    assert (s.joints["RR_hip"].direction, s.joints["RR_hip"].direction_source) == (-1, "DERIVED_UNVERIFIED")
    assert "已清除" in win.calib_page.result.text()
    assert [s.joints[n].ref_p for n in ("RR_hip", "RR_thigh", "RR_calf")] == [0.9, 0.8, 0.7]
    win.calib_save()
    data = json.loads(sorted((tmp / "logs").glob("calibration_RR_*.json"))[0].read_text(encoding="utf-8"))
    assert data["backend"] == "SOCKETCAN" and data["joints"]["RR_hip"]["p_min"] is None
    assert data["joints"]["RR_hip"]["direction_source"] == "DERIVED_UNVERIFIED"


def test_zero_capture_uses_the_latest_status_not_an_earlier_one(page):
    win, _src, _ = page
    feed(win, status({"RR_hip": 0.1, "RR_thigh": 0.2, "RR_calf": 0.3}))
    feed(win, status({"RR_hip": 0.4, "RR_thigh": 0.5, "RR_calf": 0.6}))
    win.calib_capture()
    assert [win.calib["RR"].joints[n].ref_p for n in ("RR_hip", "RR_thigh", "RR_calf")] == [0.4, 0.5, 0.6]


def test_travel_recording_pauses_while_the_driver_holds_a_staged_command(page):
    win, _src, _ = page
    win.calib_set_recording(True)
    feed(win, status({"RR_hip": 0.1, "RR_thigh": 0.2, "RR_calf": 0.3}, RR_calf={"mode": 1}))
    assert all(j.p_min is None for j in win.calib["RR"].joints.values())
    feed(win, status({"RR_hip": 0.1, "RR_thigh": 0.2, "RR_calf": 0.3}))
    assert win.calib["RR"].joints["RR_hip"].p_min == 0.1


def test_page_shows_the_stand_angles_and_captures_the_stand_q_from_the_proposal(page):
    win, _, tmp = page
    prop = tmp / "proposal.json"
    doc = json.loads(prop.read_text(encoding="utf-8"))
    for kind, deg in (("hip", 0.0), ("thigh", -75.0), ("calf", 20.0)):
        doc["legs"]["RR"]["joints"][f"RR_{kind}"]["stand_q_rad"] = math.radians(deg)
    prop.write_text(json.dumps(doc), encoding="utf-8")
    win.calib_proposal = None
    feed(win, status({"RR_hip": 0.1, "RR_thigh": 0.2, "RR_calf": 0.3}))
    text = win.calib_page.stand_step.text()
    assert "hip +0°" in text and "thigh -75°" in text and "calf +20°" in text
    win.calib_capture()
    joints = win.calib["RR"].joints
    assert joints["RR_thigh"].ref_q == pytest.approx(math.radians(-75)) and joints["RR_thigh"].ref_p == 0.2


def test_page_refuses_to_capture_when_the_proposal_has_no_stand_angle(page):
    win, _, tmp = page
    prop = tmp / "proposal.json"
    doc = json.loads(prop.read_text(encoding="utf-8"))
    for j in doc["legs"]["RR"]["joints"].values():
        del j["stand_q_rad"]
    prop.write_text(json.dumps(doc), encoding="utf-8")
    win.calib_proposal = None
    feed(win, status({"RR_hip": 0.1, "RR_thigh": 0.2, "RR_calf": 0.3}))
    win.calib_capture()
    assert all(c.ref_p is None for c in win.calib["RR"].joints.values())
    assert "站立角度" in win.calib_result and "沒有擷取" in win.calib_result
    assert "沒有站立角度" in win.calib_page.stand_step.text()


def test_missing_stand_angle_keeps_earlier_references_and_disables_the_button(page):
    win, _, tmp = page
    feed(win, status({"RR_hip": 0.1, "RR_thigh": 0.2, "RR_calf": 0.3}))
    win.calib_capture()
    assert all(c.ref_p is not None for c in win.calib["RR"].joints.values())
    prop = tmp / "proposal.json"
    doc = json.loads(prop.read_text(encoding="utf-8"))
    for j in doc["legs"]["RR"]["joints"].values():
        del j["stand_q_rad"]
    prop.write_text(json.dumps(doc), encoding="utf-8")
    win.calib_proposal = None
    feed(win, status({"RR_hip": 0.5, "RR_thigh": 0.6, "RR_calf": 0.7}))
    assert not win.calib_page.capture.isEnabled()
    win.calib_capture()
    assert [c.ref_p for c in win.calib["RR"].joints.values()] == [0.1, 0.2, 0.3]     # nothing was wiped
    assert "站立角度" in win.calib_result and "沒有擷取" in win.calib_result


# ---- review follow-up 2026-10-04 -------------------------------------------------------------------------------------
POS = {"RR_hip": 0.1, "RR_thigh": 0.2, "RR_calf": 0.3}


def test_capture_and_direction_are_disabled_and_ignored_while_the_driver_reports_an_enable(page):
    win, _, _ = page
    feed(win, status(POS))
    win.calib_capture()
    before = {n: (c.ref_p, c.direction_source) for n, c in win.calib["RR"].joints.items()}
    moved = {"RR_hip": 0.9, "RR_thigh": 0.8, "RR_calf": 0.7}
    feed(win, status(moved, RR_hip={"enable": True}))
    p = win.calib_page
    assert not p.capture.isEnabled()
    assert all(not cells["measure"].isEnabled() for cells in p.rows.values())
    assert "不要用手轉" in p.rows["hip"]["measure"].toolTip()
    win.calib_capture()
    win.calib_direction("RR_thigh")
    assert {n: (c.ref_p, c.direction_source) for n, c in win.calib["RR"].joints.items()} == before
    assert "已要求 Enable" in win.calib_result
    feed(win, status(moved))
    assert p.capture.isEnabled() and p.rows["thigh"]["measure"].isEnabled()
    win.calib_direction("RR_thigh")
    assert win.calib["RR"].joints["RR_thigh"].direction_source == "MEASURED"


def test_capture_and_direction_are_ignored_while_the_gui_holds_a_command(page):
    win, _, _ = page
    feed(win, status(POS))
    win.controller.pending = urdf_joint("RR_hip")
    try:
        win.refresh()
        assert not win.calib_page.capture.isEnabled()
        win.calib_capture()
        assert all(c.ref_p is None for c in win.calib["RR"].joints.values())
    finally:
        win.controller.pending = None


def test_a_source_change_while_recording_shows_the_notice_at_once(page):
    win, _, _ = page
    feed(win, status(POS))
    win.calib_capture()
    win.calib_set_recording(True)
    feed(win, status({"RR_hip": 0.5, "RR_thigh": 0.2, "RR_calf": 0.3}, backend="SOCKETCAN", interface="can0"))
    assert win.calib["RR"].joints["RR_hip"].ref_p is None
    assert "已清除" in win.calib_page.result.text() and win.calib_page.result.isVisible()


def test_a_source_change_while_measuring_a_direction_shows_the_notice(page):
    win, _, _ = page
    feed(win, status(POS))
    win.calib_capture()
    feed(win, status({"RR_hip": 0.9, "RR_thigh": 0.2, "RR_calf": 0.3}, backend="SOCKETCAN", interface="can0"))
    win.calib_direction("RR_hip")
    text = win.calib_page.result.text()
    assert "已清除" in text and "沒有量到方向" in text


def test_a_proposal_without_a_joint_says_so_instead_of_blaming_the_feedback(page):
    win, _, tmp = page
    prop = tmp / "proposal.json"
    doc = json.loads(prop.read_text(encoding="utf-8"))
    del doc["legs"]["RR"]["joints"]["RR_calf"]
    prop.write_text(json.dumps(doc), encoding="utf-8")
    win.calib_proposal = None
    feed(win, status(POS))
    win.calib_capture()
    assert "提案檔缺這些關節的站立角度）：RR_calf" in win.calib_result
    assert "沒有新鮮的原始回授" not in win.calib_result


def test_a_stale_joint_is_still_blamed_on_the_feedback(page):
    win, _, _ = page
    feed(win, status(POS, RR_calf={"fresh": False}))
    win.calib_capture()
    assert "沒有新鮮的原始回授）：RR_calf" in win.calib_result and "提案檔缺" not in win.calib_result


def test_a_non_finite_stand_angle_in_the_proposal_is_not_captured(page):
    win, _, tmp = page
    prop = tmp / "proposal.json"
    doc = json.loads(prop.read_text(encoding="utf-8"))
    doc["legs"]["RR"]["joints"]["RR_hip"]["stand_q_rad"] = float("nan")
    prop.write_text(json.dumps(doc), encoding="utf-8")
    win.calib_proposal = None
    feed(win, status(POS))
    assert not win.calib_page.capture.isEnabled()
    win.calib_capture()
    assert all(c.ref_p is None for c in win.calib["RR"].joints.values())


def _save_with(win, tmp, **status_kw):
    feed(win, status(POS, **status_kw))
    win.calib_capture()
    win.calib_save()
    return json.loads(sorted((tmp / "logs").glob("calibration_RR_*.json"))[-1].read_text(encoding="utf-8"))


def test_save_from_a_non_ros_source_is_never_labelled_a_bench_capture_even_on_socketcan(page):
    win, _, tmp = page                                   # RecordingSource: label MOCK
    data = _save_with(win, tmp, backend="SOCKETCAN", interface="can0")
    assert data["backend"] == "SOCKETCAN" and data["gui_source"] == "MOCK"
    assert "NOT a bench measurement" in data["category"] and "MOCK simulated data" in data["category"]
    txt = sorted((tmp / "logs").glob("calibration_RR_*.txt"))[0].read_text(encoding="utf-8")
    assert "不是台架量測" in txt
    from can_control.leg_candidate import main
    cal = sorted((tmp / "logs").glob("calibration_RR_*.json"))[0]
    with pytest.raises(SystemExit, match="MOCK"):
        main(["--leg", "RR", "--calibration", str(cal), "--proposal", str(tmp / "proposal.json"),
              "--out", str(tmp / "cand.json")])


def test_save_on_a_virtual_can_interface_is_never_labelled_a_bench_capture(page):
    win, _, tmp = page
    win.source.label = "ROS"                             # a ROS source whose driver sits on vcan0
    try:
        data = _save_with(win, tmp, backend="SOCKETCAN", interface="vcan0")
    finally:
        win.source.label = "MOCK"
    assert "NOT a bench measurement" in data["category"]
    txt = sorted((tmp / "logs").glob("calibration_RR_*.txt"))[-1].read_text(encoding="utf-8")
    assert "不是台架量測" in txt


def test_the_source_chip_is_caution_unless_it_is_ros_on_real_socketcan(page):
    win, _, _ = page
    chip = win.calib_page.source
    feed(win, status(POS))
    assert chip._kind == "caution" and chip._text == "MOCK"
    win.source.label = "ROS"
    try:
        feed(win, status(POS, backend="SOCKETCAN", interface="can0"))
        assert chip._kind == "neutral"
        feed(win, status(POS, backend="SOCKETCAN", interface="vcan0"))
        assert chip._kind == "caution"
        feed(win, status(POS, backend="MOCK"))
        assert chip._kind == "caution"
    finally:
        win.source.label = "MOCK"
