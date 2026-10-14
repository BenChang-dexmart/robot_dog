"""Offscreen tests of pose mode in the HMI window (simulated driver, MOCK). No ROS, no CAN, no driver."""

import json
import math
import os
import time

import pytest

pytest.importorskip("PySide6")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QEvent, QPoint, QRect, Qt  # noqa: E402
from PySide6.QtGui import QKeyEvent  # noqa: E402
from PySide6.QtWidgets import QApplication, QMessageBox  # noqa: E402

from can_control.hmi.app import POSE_KEYS, MainWindow, make_app  # noqa: E402
from can_control.hmi.oplog import OpLog  # noqa: E402
from can_control.hmi.pose import GATE_REASON  # noqa: E402
from can_control.hmi.sim_source import SimSource  # noqa: E402

J = "FR_calf_joint"   # the only member with the default MOCK sim (motors.json slot 6 + MOCK calibration)


@pytest.fixture(scope="module")
def app():
    return make_app()


@pytest.fixture(autouse=True)
def _no_modal_warning(monkeypatch):
    """Window close may show a modal warning (unconfirmed Disable); it would block an offline run. Tests that expect
    it patch it themselves."""
    monkeypatch.setattr(MainWindow, "_warn_release_unconfirmed", lambda self, joints: None)


def broken_views():
    raise RuntimeError("no 3D in this test")


def pump(app, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        app.processEvents()
        time.sleep(0.005)


class CountingSim(SimSource):
    def __init__(self) -> None:
        super().__init__()
        self.sends = {"enable": 0, "command": 0, "estop": 0}

    def send_enable(self, joint, on, cb):
        self.sends["enable"] += 1
        return super().send_enable(joint, on, cb)

    def send_command(self, fields, cb):
        self.sends["command"] += 1
        return super().send_command(fields, cb)

    def send_estop(self, stop, cb):
        self.sends["estop"] += 1
        return super().send_estop(stop, cb)


class RosLabelled(CountingSim):
    label = "ROS"


def _window(app, tmp_path, src, size=(1280, 720), views=broken_views):
    # a loaded CI machine can stall Qt past the sim's 0.35 s command timeout or the 1 s GUI watchdog; these tests
    # are about the window's logic (the timeouts themselves are covered in tests/test_hmi_pose.py)
    src.command_timeout_s = 30.0
    win = MainWindow(src, oplog=OpLog(tmp_path / "log", source=src.label), view_factory=views,
                     poses_dir=tmp_path / "poses")
    if src.label == "ROS":
        src.observer = None        # the sim feeds through the Qt signal, not the ROS executor thread
    win.pose.gui_stale_s = 30.0
    win.resize(*size)
    win.show()
    pump(app, 0.3)
    return win


@pytest.fixture
def win(app, tmp_path):
    src = CountingSim()
    w = _window(app, tmp_path, src)
    yield w, src
    w.close()


def _hold(app, w):
    w.mode_clicked("pose")
    assert w.pose.active
    assert w.pose.confirm_enable() is None
    for _ in range(40):                       # poll, not a fixed 0.2 s: the Enable reply can lag on a loaded machine
        pump(app, 0.1)
        if w.pose.held == (J,):
            break
    assert w.pose.held == (J,)


def _key(key):
    QApplication.sendEvent(QApplication.instance(), QKeyEvent(QEvent.Type.KeyPress, key, Qt.KeyboardModifier.NoModifier))


def _visible_in_panel(w, widget):
    vp = widget.window().pose_panel.parentWidget()            # QScrollArea viewport
    area = vp.parentWidget()
    r = QRect(widget.mapTo(vp, QPoint(0, 0)), widget.size())
    return widget.isVisible() and area.verticalScrollBar().value() == 0 and vp.rect().contains(r)


# ---- layout -------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("size", [(1280, 720), (1366, 768), (1920, 1080)])
def test_toolbar_and_panel_fit(app, tmp_path, size):
    src = CountingSim()
    w = _window(app, tmp_path, src, size)
    try:
        strip = w.mode_seg.parentWidget()
        for mode in ("preview", "pose"):
            w.mode_clicked(mode)
            w.refresh()
            app.processEvents()
            for b in (*w.views_seg.buttons.values(), w.reset_btn, w.curve_btn, w.presets, *w.mode_seg.buttons.values()):
                if b.isVisible():
                    assert strip.rect().contains(b.geometry()), (mode, b.text())
                    assert b.width() >= b.sizeHint().width(), (mode, b.text())      # never elided
        _hold(app, w)
        w.refresh()
        app.processEvents()
        pp = w.pose_panel
        assert w.pose_strip.isVisible()
        for widget in (pp.send, pp.names, *pp.rows[J], *pp.rows["FL_calf_joint"]):
            assert _visible_in_panel(w, widget), widget
    finally:
        w.close()


def test_panel_confirm_and_all_rows_visible_before_power_at_1280(app, win):
    w, _ = win
    w.mode_clicked("pose")
    w.refresh()
    app.processEvents()
    pp = w.pose_panel
    assert pp.confirm.isEnabled() and pp.confirm.text() == "按住 1 秒：讓 1 顆出力"
    assert pp.names.text() == "會送 /motor/enable：FR_calf"                    # the confirm names its joints
    assert not pp.send.isEnabled() and pp.reason.isVisible()                  # disabled with a visible reason
    for widget in (pp.confirm, pp.send, pp.reason, *(cell for row in pp.rows.values() for cell in row)):
        assert _visible_in_panel(w, widget), widget


def test_rows_show_participation_and_reasons(app, win):
    w, _ = win
    w.mode_clicked("pose")
    w.refresh()
    rows = {j: cells[1].text() for j, cells in w.pose_panel.rows.items()}
    assert rows[J] == "參與"
    assert rows["FR_hip_joint"] == "只預覽・config 未啟用" and rows["FR_thigh_joint"] == "只預覽・無馬達"
    assert rows["FL_calf_joint"] == "只預覽・無 slot"
    assert w.pose_panel.rows["FR_hip_joint"][2].text() == "—"                 # uncalibrated: no URDF angle shown


# ---- the hard gate --------------------------------------------------------------------------------------------
def test_ros_source_cannot_open_pose_mode_and_says_why(app, tmp_path):
    src = RosLabelled()
    w = _window(app, tmp_path, src)
    try:
        w.refresh()
        assert w.fresh_status()                                               # connected, otherwise fine
        assert not w.mode_seg.buttons["pose"].isEnabled()
        assert w.inspector.pose_note.isVisible() and w.inspector.pose_note.text() == GATE_REASON
        w.mode_clicked("pose")
        pump(app, 0.2)
        assert not w.pose.active and src.sends == {"enable": 0, "command": 0, "estop": 0}
        assert w.reply.message.text() == GATE_REASON
    finally:
        w.close()


# ---- keys and stops -----------------------------------------------------------------------------------------
def test_strip_shows_the_fixed_keys_only_in_pose_mode(app, win):
    w, _ = win
    w.controller.enter_live("sync")
    w.refresh()
    assert w.live_banner.isVisible() and not w.pose_strip.isVisible()
    w.release("x")
    w.mode_clicked("pose")
    w.refresh()
    assert w.pose_strip.isVisible() and not w.live_banner.isVisible()
    assert w.pose_strip.legend == POSE_KEYS == "Esc＝回零點　F12＝放力（會倒）"
    assert w.top.release.text() == "回零點　Esc"
    w.release("x")
    w.refresh()
    assert w.top.release.text() == "回零點　Esc"


def test_esc_returns_to_zero_and_keeps_holding(app, win):
    # operator 2026-10-14 decision 1 (pose app): Esc ramps the member to URDF 0 and it keeps holding there
    w, src = win
    _hold(app, w)
    w.set_target(J, math.radians(30))
    w.send_pose()
    pump(app, 0.3)
    _key(Qt.Key.Key_Escape)
    p = w.pose.p_cmd[J]
    pump(app, 0.4)
    assert w.pose.active and w.pose.zeroing and w.pose.held == (J,) and src.state["FR_calf"]["enabled"]
    assert w.pose.p_cmd[J] != p                                              # it is moving towards zero
    pump(app, 3.0)
    assert w.pose.p_cmd[J] == pytest.approx(0.0, abs=1e-6) and w.pose.zero_left() == ()
    assert src.state["FR_calf"]["enabled"]


def test_top_button_in_pose_mode_is_esc(app, win):
    w, src = win
    _hold(app, w)
    w.top.release.click()
    pump(app, 0.2)
    assert w.pose.active and w.pose.stopped and src.state["FR_calf"]["enabled"]


def test_f12_estop_and_disable(app, win):
    w, src = win
    _hold(app, w)
    n = src.sends["enable"]
    _key(Qt.Key.Key_F12)
    pump(app, 0.2)
    assert src.estop and not w.pose.active and src.sends["enable"] == n + 1   # E-stop, then the Disable
    assert not src.state["FR_calf"]["enabled"]


def test_page_change_returns_pose_mode_to_zero_and_keeps_holding(app, win):
    # operator 2026-10-14 decision 3: leaving the page with a member holding is a normal stop (zero, not Disable)
    w, src = win
    _hold(app, w)
    w.set_page("table")
    pump(app, 0.2)
    assert w.pose.active and w.pose.held == (J,) and w.pose.zeroing and src.state["FR_calf"]["enabled"]


def test_close_with_a_member_holding_returns_to_zero_and_sends_no_disable(app, tmp_path):
    # operator 2026-10-14 decision 8 (pose): the window closes after the return, with no Disable
    src2 = CountingSim()
    w2 = _window(app, tmp_path, src2)
    _hold(app, w2)
    w2.close_cap_s = 0.4
    n = src2.sends["enable"]
    w2.close()
    assert w2.isVisible()
    pump(app, 1.0)
    assert not w2.isVisible() and src2.sends["enable"] == n


def test_stale_status_pauses_pose_mode_without_a_disable(app, win):
    """Link loss (operator 2026-10-13): pose mode stays, no Disable is sent, the joints keep their last position."""
    w, src = win
    _hold(app, w)
    n = src.sends["enable"]
    src.paused = True
    pump(app, 0.8)
    assert w.pose.active and w.pose.link_lost and src.sends["enable"] == n and src.state["FR_calf"]["enabled"]


def test_link_lost_banner_shows_in_pose_mode(app, win):
    """The banner covers pose mode too: driver keeps holding, no release was sent (operator 2026-10-13)."""
    w, src = win
    _hold(app, w)
    n = src.sends["enable"]
    src.paused = True
    pump(app, 0.8)
    assert w.pose.link_lost and not w.live_banner.isHidden()
    assert "連線中斷：driver 保持原位，沒有送放掉" in w.live_banner.msg.text()
    # audit 2026-10-14 K: in pose mode Esc stops (keeps holding), F12 releases; the live-mode wording is wrong here
    assert "連線恢復後自動回零點" in w.live_banner.msg.text() and "F12＝放力" in w.live_banner.msg.text()
    assert "Esc 仍會送放掉" not in w.live_banner.msg.text()
    assert src.sends["enable"] == n


def test_loaded_pose_label_is_dropped_when_the_targets_are_overwritten(app, win, tmp_path):
    w, src = win
    w.set_target(J, math.radians(20))
    assert w._save_pose("站立") is None
    w.load_pose_file(tmp_path / "poses" / "站立.json")
    assert w.loaded_pose is not None
    w.mode_clicked("pose")                    # entering pose mode sets the targets to the actual angles
    assert w.loaded_pose is None
    w.load_pose_file(tmp_path / "poses" / "站立.json")
    w.set_page("log")
    w.set_page("pose")                        # returning to the pose page sets the targets to 0
    assert w.loaded_pose is None


# ---- preview never sends ------------------------------------------------------------------------------------
def test_drag_load_and_reset_in_pose_mode_send_nothing(app, win, tmp_path):
    w, src = win
    w.set_target(J, math.radians(20))
    assert w._save_pose("站立") is None
    w.mode_clicked("pose")
    before, logged = dict(src.sends), w.oplog.count
    w._dragged(J, math.radians(10))
    w._drag_done(J)
    w.load_pose_file(tmp_path / "poses" / "站立.json")
    assert w.target[J] == pytest.approx(math.radians(20)) and w.loaded_pose.name == "站立"
    w.reset_view_and_target()
    pump(app, 0.3)
    assert src.sends == before and w.oplog.count == logged
    assert w.pose.confirm_enable() is None
    pump(app, 0.2)
    goal = dict(w.pose.goal)
    w._dragged(J, math.radians(-15))                                        # holding: still only the preview
    w._drag_done(J)
    w.load_pose_file(tmp_path / "poses" / "站立.json")
    assert w.pose.goal == goal


def test_save_and_load_round_trip_and_duplicate_refused(app, win, tmp_path):
    w, _ = win
    w.set_target(J, math.radians(-12))
    assert w._save_pose("趴下") is None
    assert "同名" in w._save_pose("趴下")
    data = json.loads((tmp_path / "poses" / "趴下.json").read_text(encoding="utf-8"))
    assert set(data["joints_rad"]) == set(w.joints) and data["source"] == "MOCK"
    assert data["calibration"] == {J: {"direction": 1, "zero_offset": -0.4}}
    w._fill_presets()
    assert any("趴下" in a.text() for a in w.presets.menu().actions())


def test_urdf_mismatch_blocks_send_until_the_operator_edits(app, win, tmp_path):
    w, src = win
    w.set_target(J, math.radians(10))
    w._save_pose("舊")
    path = tmp_path / "poses" / "舊.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    data["urdf"]["sha256"] = "0" * 64
    path.write_text(json.dumps(data), encoding="utf-8")
    _hold(app, w)
    w.load_pose_file(path)
    w.refresh()
    assert w.pose_panel.file_note.isVisible() and "sha256" in w.pose_panel.file_note.text()
    assert not w.pose_panel.send.isEnabled()
    w.send_pose()
    assert w.pose.s == 1.0 and w.reply.message.text().startswith("姿勢檔的 URDF")
    w.set_target(J, math.radians(5))                                         # the operator's own edit
    w.refresh()
    assert w.pose_panel.send.isEnabled()
    w.send_pose()
    assert w.pose.goal[J] != w.pose.p_cmd[J] or w.pose.duration == 0.0


def test_bad_pose_file_is_refused_with_its_reason(app, win, tmp_path):
    w, src = win
    (tmp_path / "poses").mkdir()
    (tmp_path / "poses" / "壞.json").write_text("{", encoding="utf-8")
    target = dict(w.target)
    w.load_pose_file(tmp_path / "poses" / "壞.json")
    assert w.target == target and w.loaded_pose is None
    assert w.reply.message.text().startswith("壞.json：讀不到姿勢檔")


# ---- mutual exclusion in the window ---------------------------------------------------------------------------
def test_modes_exclude_each_other_in_the_toolbar(app, win):
    w, _ = win
    assert w.controller.enter_live("sync") is None
    w.refresh()
    assert not w.mode_seg.buttons["pose"].isEnabled()
    w.mode_clicked("pose")
    assert not w.pose.active
    w.release("x")
    w.mode_clicked("pose")
    w.refresh()
    assert w.pose.active and not w.mode_seg.buttons["live"].isEnabled()
    assert w.mode_seg.buttons["pose"].isChecked()
    w.mode_clicked("preview")                                                 # 「預覽」 ends pose mode (release)
    assert not w.pose.active


def test_entering_pose_mode_sets_member_targets_to_actual(app, win):
    """§18.4 step 1: after entry the first send goes nowhere (target preview = calibrated actual)."""
    w, src = win
    w.set_target(J, math.radians(25))                    # an old preview value from before the mode
    w.mode_clicked("pose")
    assert w.pose.active
    a = w.pose.actual_q(J)
    assert a is not None and w.target[J] == pytest.approx(a)
    assert w.pose.confirm_enable() is None
    pump(app, 0.2)
    p0 = w.pose.p_cmd[J]
    w.send_pose()
    pump(app, 0.3)
    assert w.pose.p_cmd[J] == pytest.approx(p0, abs=1e-3)   # no move: the goal is where the motor is


def test_viewer_close_notifies_driver_enabled_joints_and_releases_nothing(app, tmp_path):
    # Review 2026-10-14 D: this GUI powers nothing; closing only notifies (operator 2026-10-14), it never Disables
    src = CountingSim()
    w = _window(app, tmp_path, src)
    src.state["FR_calf"]["enabled"] = True
    pump(app, 0.5)
    assert w.controller.driver_only_enabled and not w.controller.held and not w.pose.active
    before = set(QApplication.topLevelWidgets())   # notices left open by earlier windows in the same QApplication
    w.close()
    notes = [b for b in QApplication.topLevelWidgets()
             if isinstance(b, QMessageBox) and b.isVisible() and b not in before]
    try:
        assert len(notes) == 1 and "FR_calf" in notes[0].text() and not w.isVisible()
        assert src.sends["enable"] == 0
    finally:
        for b in notes:
            b.close()


def test_signal_path_closes_the_window_and_quits_the_loop(app, tmp_path, monkeypatch):
    # coordinator 2026-10-14: SIGINT/SIGTERM/SIGHUP close the window AND quit, so a notice cannot keep exec() alive
    import signal

    from can_control.hmi import app as app_mod
    handlers, quits = {}, []
    monkeypatch.setattr(signal, "signal", lambda sig, handler: handlers.__setitem__(sig, handler))
    monkeypatch.setattr(QApplication, "exec", staticmethod(lambda: 0))   # main() returns at once; the loop is pumped below
    monkeypatch.setattr(QApplication, "quit", staticmethod(lambda: quits.append(True)))
    assert app_mod.main(["--mock", "--log-dir", str(tmp_path / "log")]) == 0
    handlers[signal.SIGTERM](signal.SIGTERM, None)        # what a kill does: the handler only schedules the close
    pump(app, 0.2)
    assert quits == [True]
    assert not [w for w in QApplication.topLevelWidgets() if isinstance(w, MainWindow) and w.isVisible()]


def test_signal_while_a_member_holds_returns_to_zero_before_the_loop_quits(app, tmp_path, monkeypatch):
    # operator 2026-10-14 decision 8: the signal path closes through the same return; the loop is not quit under it
    import signal

    from can_control.hmi import app as app_mod
    handlers, quits = {}, []
    monkeypatch.setattr(signal, "signal", lambda sig, handler: handlers.__setitem__(sig, handler))
    monkeypatch.setattr(QApplication, "exec", staticmethod(lambda: 0))
    monkeypatch.setattr(QApplication, "quit", staticmethod(lambda: quits.append(True)))
    assert app_mod.main(["--mock", "--log-dir", str(tmp_path / "log")]) == 0
    w = next(x for x in QApplication.topLevelWidgets() if isinstance(x, MainWindow) and x.isVisible())
    w.close_cap_s = 0.4
    for _ in range(100):                                 # main() builds the 3D view first: wait for a fresh status
        pump(app, 0.1)
        if w.pose.status_fresh():
            break
    _hold(app, w)
    w.set_target(J, math.radians(30))                    # away from URDF 0, so there is a return to wait for
    w.send_pose()
    pump(app, 0.5)
    handlers[signal.SIGINT](signal.SIGINT, None)         # what Ctrl-C does: the handler only schedules the close
    pump(app, 0.2)
    assert w.pose.zeroing and w.isVisible() and quits == []   # returning to URDF 0: nothing is quit yet
    pump(app, 1.5)
    assert not w.isVisible() and quits == [True]
    assert w.pose.held == (J,)                           # the member was never released (no Disable on the way)
