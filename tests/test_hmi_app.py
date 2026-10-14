"""Offscreen tests of the phase-2 HMI window (simulated driver, MOCK). No ROS, no CAN, no driver."""

import math
import os
import time

import pytest

pytest.importorskip("PySide6")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QPointF, Qt  # noqa: E402
from PySide6.QtGui import QMouseEvent  # noqa: E402

from can_control.hmi.app import MainWindow, make_app  # noqa: E402
from can_control.hmi.oplog import OpLog  # noqa: E402
from can_control.hmi.sim_source import SimSource  # noqa: E402
from can_control.hmi.widgets import HoldButton  # noqa: E402


@pytest.fixture(scope="module")
def app():
    return make_app()


@pytest.fixture(autouse=True)
def _no_modal_warning(monkeypatch):
    """Window close may show a modal warning (unconfirmed Disable); it would block an offline run. Tests that expect
    it patch it themselves."""
    monkeypatch.setattr(MainWindow, "_warn_release_unconfirmed", lambda self, joints: None)


def broken_views():
    raise RuntimeError("vtkEGLRenderWindow has no usable OpenGL")


def pump(app, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        app.processEvents()
        time.sleep(0.005)


@pytest.fixture
def degraded(app, tmp_path):
    src = SimSource()
    win = MainWindow(src, oplog=OpLog(tmp_path, source="MOCK"), view_factory=broken_views)
    win.resize(1280, 720)
    win.show()
    pump(app, 0.3)
    yield win, src
    win.close()


def test_degraded_window_opens_and_shows_error_verbatim(degraded):
    win, _ = degraded
    assert win.target_view is None
    assert win.degraded.error.text() == "RuntimeError: vtkEGLRenderWindow has no usable OpenGL"
    assert win.top.stop.isVisible() and win.top.release.isVisible()


def test_degraded_estop_still_reaches_the_driver(app, degraded):
    win, src = degraded
    win.top.stop.click()
    pump(app, 0.2)
    assert src.estop is True
    assert win.estop_banner.isVisible()


def test_degraded_live_flow_via_panel(app, degraded):
    win, src = degraded
    win.select("FR_calf_joint")
    assert win.controller.enter_live("sync") is None
    win.controller.confirm_enable("FR_calf_joint")
    pump(app, 0.2)
    assert win.controller.held == ("FR_calf_joint",)
    win.release("回零點（Esc）")                       # Esc: back to URDF 0, still holding, no Disable
    pump(app, 0.2)
    assert win.controller.held == ("FR_calf_joint",) and win.controller.joint("FR_calf_joint").zeroing
    assert src.state["FR_calf"]["enabled"]


def test_page_change_returns_to_zero_and_keeps_holding(app, degraded):
    # operator 2026-10-14 decision 3: leaving the page is a normal stop: the joint returns to URDF 0, it does not drop
    win, src = degraded
    win.controller.enter_live("sync")
    win.controller.confirm_enable("FR_calf_joint")
    pump(app, 0.2)
    win.set_page("table")
    pump(app, 0.2)
    assert not win.controller.live and win.controller.held == ("FR_calf_joint",)
    assert win.controller.joint("FR_calf_joint").zeroing and src.state["FR_calf"]["enabled"]


def test_preview_slider_does_not_send(app, degraded):
    win, src = degraded
    win.controller.enter_live("sync")
    win.controller.confirm_enable("FR_calf_joint")
    pump(app, 0.2)
    goal = win.controller.joint("FR_calf_joint").goal
    win.inspector.slider.targetChanged.emit(0.3)    # preview edit while holding: the goal must not move
    win.reset_target()
    pump(app, 0.1)
    assert win.controller.joint("FR_calf_joint").goal == goal


def _click(button, kind, pos=QPointF(5, 5), btn=Qt.MouseButton.LeftButton):
    ev = QMouseEvent(kind, pos, pos, btn, btn, Qt.KeyboardModifier.NoModifier)
    getattr(button, {QMouseEvent.Type.MouseButtonPress: "mousePressEvent",
                     QMouseEvent.Type.MouseButtonRelease: "mouseReleaseEvent"}[kind])(ev)


def test_hold_button_needs_a_full_left_hold(app):
    b = HoldButton("x", hold_s=0.2)
    fired, clicked = [], []
    b.confirmed.connect(lambda: fired.append(1))
    b.clicked.connect(lambda: clicked.append(1))
    _click(b, QMouseEvent.Type.MouseButtonPress, btn=Qt.MouseButton.RightButton)
    pump(app, 0.3)
    assert not fired
    _click(b, QMouseEvent.Type.MouseButtonPress)
    pump(app, 0.05)
    _click(b, QMouseEvent.Type.MouseButtonRelease)     # released early: cancelled
    pump(app, 0.3)
    assert not fired and not clicked
    _click(b, QMouseEvent.Type.MouseButtonPress)
    pump(app, 0.35)
    assert fired == [1] and not clicked


def _key(target, key, autorep=False):
    from PySide6.QtCore import QEvent
    from PySide6.QtGui import QKeyEvent
    from PySide6.QtWidgets import QApplication
    QApplication.sendEvent(target, QKeyEvent(QEvent.Type.KeyPress, key, Qt.KeyboardModifier.NoModifier, "", autorep))


def _hold(app, win):
    win.controller.page = win.page
    assert win.controller.enter_live("sync") is None
    win.controller.confirm_enable("FR_calf_joint")
    pump(app, 0.2)
    assert win.controller.held == ("FR_calf_joint",)


def test_live_dialog_states_the_release_rules_and_the_coordinate_frame(app):
    from PySide6.QtWidgets import QLabel
    from can_control.hmi.app import LiveEntryDialog

    def texts(dlg):
        return " ".join(lbl.text() for lbl in dlg.findChildren(QLabel))

    raw = LiveEntryDialog("FR_calf_joint", "", "", "", None)
    assert "一次只有一顆" not in texts(raw) and "斷線都會釋放" not in texts(raw)
    assert "連線中斷或 GUI 無回應時 driver 保持原位" in texts(raw) and "原始座標＋拖曳變化量（未標定" in texts(raw)
    assert "進階頁 Kp 為 0 或太低時，連線中斷 driver 會放掉力矩" in texts(raw)
    cal = LiveEntryDialog("FR_calf_joint", "", "", "", None, calibrated=True)
    assert "關節座標 q（driver 已套用方向與零點）" in texts(cal) and "原始座標" not in texts(cal)


def test_esc_returns_to_zero_from_inside_the_modal_live_dialog(app, degraded):
    from can_control.hmi.app import LiveEntryDialog
    win, src = degraded
    _hold(app, win)
    dlg = LiveEntryDialog("FR_calf_joint", "+0.0°", "+0.0°", "", win)
    dlg.open()
    pump(app, 0.1)
    _key(dlg, Qt.Key.Key_Escape, autorep=True)     # auto-repeat is ignored
    assert win.controller.held == ("FR_calf_joint",)
    _key(dlg, Qt.Key.Key_Escape)
    pump(app, 0.2)
    assert win.controller.held == ("FR_calf_joint",) and win.controller.joint("FR_calf_joint").zeroing
    assert dlg.isVisible()                         # Esc returned to zero; it did not cancel the dialog
    dlg.close()


def test_f12_from_inside_the_modal_dialog(app, degraded):
    from can_control.hmi.app import LiveEntryDialog
    win, src = degraded
    _hold(app, win)
    dlg = LiveEntryDialog(None, "", "", "", win)
    dlg.open()
    pump(app, 0.1)
    _key(dlg, Qt.Key.Key_F12)
    pump(app, 0.2)
    assert src.estop and win.controller.held == ()
    dlg.close()


def test_esc_from_spinbox_and_open_menu(app, degraded):
    win, src = degraded
    win.set_page("advanced")
    _hold(app, win)
    spin = win.adv_page.spins["kp"]
    spin.setFocus()
    _key(spin, Qt.Key.Key_Escape)
    pump(app, 0.2)
    assert win.controller.held == ("FR_calf_joint",) and win.controller.joint("FR_calf_joint").zeroing
    win.drop_torque()                              # 放掉力矩: an idle joint for the rest of this test
    pump(app, 0.2)
    assert win.controller.held == ()
    win.set_page("pose")
    assert "FR_calf_joint" not in win.controller.anchors.map or not src.state["FR_calf"]["online"]
    src.send_poll(True, lambda *_: None)           # after Disable the idle drive is silent: poll again (note §4.6)
    pump(app, 0.2)
    _hold(app, win)
    from PySide6.QtWidgets import QMenu
    menu = QMenu(win)                              # any open popup menu (「目標姿勢」 is hidden while holding)
    menu.addAction("x")
    menu.popup(win.mapToGlobal(win.rect().center()))
    pump(app, 0.1)
    _key(menu, Qt.Key.Key_Escape)
    pump(app, 0.2)
    assert win.controller.held == ("FR_calf_joint",) and win.controller.joint("FR_calf_joint").zeroing
    assert src.state["FR_calf"]["enabled"]
    menu.hide()


def test_live_click_while_live_does_not_reopen_dialog(app, degraded):
    win, _ = degraded
    _hold(app, win)
    win.mode_clicked("live")                       # would block in exec() if it reopened the dialog
    assert win.controller.held == ("FR_calf_joint",)


# ---- 「重置」 (design note §15.1): preview only, never sends, disabled while a joint holds or an Enable waits ----

class CountingSim(SimSource):
    """SimSource that counts every send; the window binds these methods at construction."""

    def __init__(self) -> None:
        super().__init__()
        self.sends = {"enable": 0, "command": 0, "estop": 0, "poll": 0}

    def send_enable(self, joint, on, cb):
        self.sends["enable"] += 1
        return super().send_enable(joint, on, cb)

    def send_command(self, fields, cb):
        self.sends["command"] += 1
        return super().send_command(fields, cb)

    def send_estop(self, stop, cb):
        self.sends["estop"] += 1
        return super().send_estop(stop, cb)

    def send_poll(self, on, cb):
        self.sends["poll"] += 1
        return super().send_poll(on, cb)


@pytest.fixture
def counted(app, tmp_path):
    src = CountingSim()
    win = MainWindow(src, oplog=OpLog(tmp_path, source="MOCK"), view_factory=broken_views)
    win.resize(1280, 720)
    win.show()
    pump(app, 0.3)
    yield win, src
    win.close()


def test_reset_sends_nothing_and_logs_nothing_in_live_mode(app, counted):
    win, src = counted
    assert win.controller.enter_live("sync") is None          # live but nothing held: reset is allowed here
    for j, v in (("FR_calf_joint", 0.3), ("FR_thigh_joint", -0.4), ("FL_calf_joint", 0.5)):
        win.set_target(j, v)
    pump(app, 0.1)
    before, rows = dict(src.sends), len(win.log_rows)
    assert win.reset_btn.isEnabled()
    win.reset_btn.click()
    pump(app, 0.2)
    assert src.sends == before
    assert len(win.log_rows) == rows                         # §15.1: preview actions are not logged
    assert win.controller.held == () and win.controller.live
    assert win.target["FR_thigh_joint"] == 0.0 and win.target["FL_calf_joint"] == 0.0


def test_reset_target_is_actual_where_known_else_zero(app, counted):
    win, src = counted
    pump(app, 0.2)
    src.state["FR_calf"]["p"] += 0.2                         # the joint moved since the page-entry anchor
    pump(app, 0.2)
    assert win.actual("FR_calf_joint") == pytest.approx(0.2, abs=1e-6)   # precondition: actual is not ~0
    for j in ("FR_calf_joint", "FR_thigh_joint", "FL_calf_joint", "RR_hip_joint"):
        win.set_target(j, -0.5)
    win.reset_view_and_target()
    assert win.target["FR_calf_joint"] == pytest.approx(0.2, abs=1e-6)
    assert win.target["FR_thigh_joint"] == 0.0               # slot without a motor: no feedback
    assert win.target["FL_calf_joint"] == 0.0                # no slot at all
    src.set_silent("RR_hip")                                 # feedback stops: anchor dropped -> URDF zero
    pump(app, 0.2)
    assert win.actual("RR_hip_joint") is None
    win.set_target("RR_hip_joint", -0.5)
    win.reset_view_and_target()
    assert win.target["RR_hip_joint"] == 0.0


def test_reset_disabled_while_holding(app, counted):
    win, src = counted
    win.select("FR_calf_joint")
    win.controller.enter_live("sync")
    win.controller.confirm_enable("FR_calf_joint")
    pump(app, 0.2)
    assert win.controller.held == ("FR_calf_joint",)
    win.refresh()
    assert not win.reset_btn.isEnabled() and win.reset_reason.text() == "先按住 1 秒「放掉力矩」"
    assert "FR_calf" in win.reset_btn.toolTip() and not win.presets.isVisible()
    win.set_target("FL_thigh_joint", 0.4)
    before = dict(src.sends)
    win.reset_view_and_target()                              # called directly: still refused
    assert win.target["FL_thigh_joint"] == pytest.approx(0.4)
    assert src.sends["enable"] == before["enable"] and src.sends["estop"] == before["estop"]
    win.drop_torque()                                        # 放掉力矩: nothing holds any more
    pump(app, 0.2)
    win.refresh()
    assert win.reset_btn.isEnabled() and win.reset_reason.text() == "" and win.presets.isVisible()


def test_reset_disabled_while_enable_pending(app, counted):
    win, src = counted
    src.reply_delay_s = 5.0                                  # keep the Enable unanswered while we look
    win.controller.enter_live("sync")
    win.controller.confirm_enable("FR_calf_joint")
    assert win.controller.pending == "FR_calf_joint"
    win.refresh()
    assert not win.reset_btn.isEnabled() and win.reset_reason.text() == "等待 Enable 回覆"
    win.set_target("FL_thigh_joint", 0.4)
    win.reset_view_and_target()
    assert win.target["FL_thigh_joint"] == pytest.approx(0.4)
    win.release("Esc")


def test_esc_while_holding_says_drop_torque_not_esc(app, counted):
    # operator 2026-10-14: Esc returns to zero and keeps holding, so no hint may send the operator back to Esc
    win, _ = counted
    _hold(app, win)
    win.on_esc("回零點（Esc）")
    pump(app, 0.2)
    win.refresh()
    assert win.controller.held == ("FR_calf_joint",)         # still holding after Esc
    assert "放掉力矩" in win.reset_reason.text() and "Esc" not in win.reset_reason.text()
    win.set_page("diag")                                     # a page change is a normal stop too: still holding
    pump(app, 0.2)
    win.refresh()
    assert win.controller.held == ("FR_calf_joint",)
    assert "放掉力矩" in win.diag_page.poll_reason.text() and "Esc" not in win.diag_page.poll_reason.text()
    win.drop_torque()                                        # 放掉力矩: nothing holds any more
    pump(app, 0.2)


def test_reset_camera_and_quick_view_buttons(app, tmp_path):
    pytest.importorskip("vtkmodules")
    src = SimSource()
    win = MainWindow(src, oplog=OpLog(tmp_path, source="MOCK"))
    try:
        if win.target_view is None:
            pytest.skip(f"3D unavailable here: {win.view_error}")
        win.resize(1366, 768)
        win.show()
        pump(app, 0.3)
        assert not hasattr(win, "actual_view")              # one 3D view only (operator 2026-10-02)
        av, seg = win.target_view, win.views_seg
        win.quick_view("oblique")
        home = av.camera.GetPosition()
        assert seg.buttons["oblique"].isChecked()
        av.camera.Azimuth(70)                                # what an orbit does, then the view reports it
        av._preset = None
        av.cameraChanged.emit()
        assert not any(b.isChecked() for b in seg.buttons.values())   # no longer claims 「斜前方」
        win.reset_btn.click()
        assert seg.buttons["oblique"].isChecked()
        assert av.camera.GetPosition() == pytest.approx(home)
        assert av._preset == "oblique"
    finally:
        win.close()


# ---- IMU in the window (design note §15.2–15.4): stale never shows an old value, NaN is not data ----------

def _imu_values(win):
    return [w.text() for vals in win.imu_page.values.values() for w in vals]


def test_imu_page_shows_dash_when_stale(app, degraded):
    win, src = degraded
    win.set_page("imu")
    pump(app, 0.3)
    assert all(t != "—" for t in _imu_values(win))
    assert win.imu_page.state["euler"]._text.startswith("正常")
    src.imu_on = src.imu_data_on = False                     # MOCK: both topics stop
    pump(app, 0.7)
    win.refresh()
    assert _imu_values(win) == ["—"] * 9
    assert all(c._text.startswith("無資料") for c in win.imu_page.state.values())
    assert win.top.imu._text.startswith("IMU 無資料")


def test_imu_non_finite_values_are_not_data(app, degraded):
    from can_control.hmi.model import ImuDataView, ImuView
    win, src = degraded
    src.imu_on = src.imu_data_on = False
    pump(app, 0.1)
    before, before_d = win.imu_view, win.imu_data
    now = win.now()
    src.imu.emit(ImuView(now, (float("nan"), 0.0, 0.0)))
    src.imu_data.emit(ImuDataView(now, (0.0, float("inf"), 0.0), (0.0, 0.0, 9.8)))
    assert win.imu_view is before and win.imu_data is before_d
    win.set_page("imu")
    pump(app, 0.6)
    win.refresh()                                            # must not raise; values go stale, not "+nan"
    assert _imu_values(win) == ["—"] * 9


def test_imu_yaw_wrap_breaks_the_line(app, degraded):
    from can_control.hmi.model import ImuView
    win, src = degraded
    src.imu_on = False
    p = win.imu_page
    p.yaw.clear()
    win._last_yaw = None
    for yaw in (178.0, 179.5, -179.5, -178.0):              # through +-180 between the 2nd and 3rd sample
        win.imu_view = ImuView(win.now(), (0.0, 0.0, yaw))
        win._sample_imu()
    vals = [v for _t, v in p.yaw.data["yaw"]]
    assert vals == [178.0, 179.5, None, -179.5, -178.0]
    assert p.yaw.y_range == (-180.0, 180.0)


def test_imu_triad_hidden_when_stale(app, tmp_path):
    pytest.importorskip("vtkmodules")
    src = SimSource()
    win = MainWindow(src, oplog=OpLog(tmp_path, source="MOCK"))
    try:
        if win.target_view is None:
            pytest.skip(f"3D unavailable here: {win.view_error}")
        win.resize(1366, 768)
        win.show()
        end = time.monotonic() + 5.0                         # the first 3D render blocks Qt past the 0.5 s limit
        while not win._imu_fresh(win.now()) and time.monotonic() < end:
            pump(app, 0.02)
        win.refresh()
        assert win.target_view.triad is not None
        src.imu_on = False                                   # /imu/euler stops: no level "fake" attitude
        pump(app, 0.7)
        win.refresh()
        assert win.target_view.triad is None
    finally:
        win.close()


# ---- top bar (design note §16.1): one quiet chip while all is normal, every abnormal item its own chip ---------

def _shown(chip):
    return chip.isVisibleTo(chip.parentWidget())


def _top_state(win):
    t = win.top
    return {name: _shown(getattr(t, name)) for name in ("mode", "system", "conn", "tx", "estop", "imu")}


def _fresh_refresh(app, win):
    pump(app, 0.15)
    win.refresh()


def test_top_bar_normal_is_one_merged_chip(app, degraded):
    win, _ = degraded
    _fresh_refresh(app, win)
    assert _top_state(win) == {"mode": True, "system": True, "conn": False, "tx": False, "estop": False, "imu": False}
    assert win.top.system._text == "系統正常・MOCK"              # MOCK labelling stays in the top bar
    tip = win.top.system.toolTip()
    assert "TX RX_ONLY" in tip and "急停未鎖" in tip and "IMU 正常" in tip and "MOCK" in tip
    assert win.top.mode._text == "預覽"


def test_top_bar_estop_latched_has_its_own_chip(app, degraded):
    win, src = degraded
    win.software_estop()
    _fresh_refresh(app, win)
    st = _top_state(win)
    assert st["estop"] and st["mode"] and not st["conn"] and not st["tx"]
    assert win.top.estop._text == "急停已鎖住" and win.top.estop._kind == "danger"
    assert win.top.system._text.startswith("其餘正常")             # never 「系統正常」 next to an abnormal chip


def test_top_bar_imu_stale_has_its_own_chip(app, degraded):
    win, src = degraded
    src.imu_on = False
    pump(app, 0.7)
    win.refresh()
    st = _top_state(win)
    assert st["imu"] and st["mode"] and st["system"] and not st["estop"]
    assert win.top.imu._text.startswith("IMU 無資料") and win.top.system._text.startswith("其餘正常")


def test_top_bar_tx_policy_outside_the_allowlist_has_its_own_chip(app, degraded):
    from dataclasses import replace
    win, src = degraded
    _fresh_refresh(app, win)
    src.timer.stop()                                          # no newer status overwrites the test value
    win._on_status(replace(win.status, tx_policy="TEST_NOT_ALLOWLISTED", received=win.controller.clock()))
    win.refresh()
    st = _top_state(win)
    assert st["tx"] and st["mode"] and not st["estop"]
    assert win.top.tx._text == "TX TEST_NOT_ALLOWLISTED" and win.top.tx._kind == "warning"
    src.timer.start()


def test_top_bar_offline_worst_case_fits_at_1280(app, degraded):
    win, src = degraded
    src.paused = True                                         # MOCK: /motor_status stops
    src.imu_on = False
    pump(app, 0.8)
    win.refresh()
    st = _top_state(win)
    assert st["conn"] and st["tx"] and st["estop"] and st["imu"] and st["mode"] and not st["system"]
    assert win.top.conn._text.startswith("離線") and win.top.tx._text == "TX 未知"
    assert win.top.estop._text == "急停狀態未知"
    app.processEvents()
    top = win.top
    assert win.width() == 1280
    for w in (top.release, top.stop, top.mode, top.conn, top.tx, top.estop, top.imu):   # all must fit, buttons too
        assert top.rect().contains(w.geometry()), w


def test_top_bar_ros_failed_and_mode_always_visible(app, tmp_path):
    from can_control.hmi.sim_source import NullSource
    win = MainWindow(NullSource("ModuleNotFoundError: rclpy"), oplog=OpLog(tmp_path, source="ROS"),
                     view_factory=broken_views)
    try:
        win.resize(1280, 720)
        win.show()
        pump(app, 0.2)
        win.refresh()
        st = _top_state(win)
        assert st["conn"] and st["tx"] and st["estop"] and st["mode"] and not st["system"]
        assert win.top.conn._text == "ROS 無法啟動" and win.top.conn._kind == "danger"
        assert win.top.mode._text == "預覽"
    finally:
        win.close()


def test_top_bar_mode_chip_in_live_and_held(app, degraded):
    win, _ = degraded
    win.controller.enter_live("sync")
    win.refresh()
    assert _shown(win.top.mode) and win.top.mode._text == "即時"
    win.controller.confirm_enable("FR_calf_joint")
    pump(app, 0.2)
    win.refresh()
    assert _shown(win.top.mode) and win.top.mode._text == "出力中 FR_calf"


# ---- inspector (design note §16.2): actions visible without scrolling at 1280x720, 詳細 collapsible -------------

def _inside_viewport(w):
    from PySide6.QtCore import QPoint, QRect
    vp = w.window().inspector.parentWidget()                  # QScrollArea viewport
    area = vp.parentWidget()
    r = QRect(w.mapTo(vp, QPoint(0, 0)), w.size())
    return w.isVisible() and area.verticalScrollBar().value() == 0 and vp.rect().contains(r)


def test_inspector_hold_and_send_visible_without_scrolling_at_1280(app, degraded):
    win, _ = degraded
    win.select("FR_calf_joint")
    win.controller.enter_live("sync")
    win.refresh()
    pump(app, 0.1)
    assert win.live_banner.isVisible()                        # the banner takes height too
    assert _inside_viewport(win.inspector.confirm)
    win.controller.confirm_enable("FR_calf_joint")
    pump(app, 0.2)
    win.refresh()
    pump(app, 0.1)
    assert win.controller.held == ("FR_calf_joint",)
    assert _inside_viewport(win.inspector.send) and _inside_viewport(win.inspector.release_one)


def test_trimmed_inspector_has_no_details_block(app, degraded):
    win, _ = degraded
    assert not hasattr(win.inspector, "details") and not hasattr(win.inspector, "echo")   # operator 2026-10-05
    _hold(app, win)
    win.refresh()
    assert win.inspector.release_one.isVisibleTo(win)
    win.release("Esc")


def test_inspector_keeps_reasons_visible(app, degraded):
    from dataclasses import replace
    win, src = degraded
    ins = win.inspector
    _fresh_refresh(app, win)
    assert not ins.error.isVisible()                          # error code 0 = "Normal": nothing extra on screen
    src.timer.stop()
    s = win.status
    motors = dict(s.motors)
    assert motors["FR_calf_joint"].fresh                      # precondition: the error line needs fresh feedback
    motors["FR_calf_joint"] = replace(motors["FR_calf_joint"], error_code=3, error_text="Overspeed")
    win._on_status(replace(s, motors=motors, received=win.controller.clock()))
    win.refresh()
    assert ins.error.isVisible() and "錯誤碼 3（Overspeed）" in ins.error.text()   # not hidden in 詳細
    src.timer.start()
    win.software_estop()
    pump(app, 0.2)
    win.refresh()
    assert ins.reason.isVisible() and ins.reason.text() == "不能進入即時：軟體急停已鎖住"
    win.controller.reset_estop()
    pump(app, 0.2)
    _hold(app, win)
    win.refresh()
    assert not ins.sync.isEnabled() and ins.sync_note.text() == "出力中：按住 1 秒「放掉力矩」後才能改錨點"
    win.release("Esc")


# ---- 3D overlays (design note §16.3): fewer labels, stale and re-align stay explicit -----------------------------

def test_view_overlays_are_condensed_but_keep_warnings(app, tmp_path):
    pytest.importorskip("vtkmodules")
    src = SimSource()
    win = MainWindow(src, oplog=OpLog(tmp_path, source="MOCK"))
    try:
        if win.target_view is None:
            pytest.skip(f"3D unavailable here: {win.view_error}")
        win.resize(1366, 768)
        win.show()
        pump(app, 0.5)
        src.set_silent("RR_hip")
        pump(app, 0.6)
        win.refresh()
        av = win.target_view                                       # the one view carries the old 「實際」 warnings
        caution = [b for b in av.badges if b[1] == "caution"]
        assert len(caution) == 1 and av.badges[0][0].startswith("預覽")   # mode badge first
        text, kind, tip = caution[0]
        sel_calibrated = win.mv(win.selected).frame_active   # the badge follows the selected joint (driver frame)
        assert kind == "caution" and ("關節座標 q" if sel_calibrated else "未標定") in text and "暫定" in text
        assert "PROVISIONAL" in tip
        notes = [n[0] for n in av.notes]
        assert any(n.startswith("RR_hip 無資料") for n in notes)    # a joint with a motor: explicit
        summary = [n for n in av.notes if "無馬達／無 slot" in n[0]]
        assert len(summary) == 1 and summary[0][0].startswith("3 個關節")
        assert "FR_thigh" in summary[0][2] and "FL_thigh" in summary[0][2] and "FL_calf" in summary[0][2]
        assert av.triad_caption                                    # PROVISIONAL mark on the triad
        assert "RR_hip_joint" in av.stale                          # stale joint drawn faded, never as valid
        av.render_now()
        win.grab()                                                  # paint: hover rectangles exist
        assert any("PROVISIONAL" in t for _r, t in av._tips)
        src.paused = True                                           # no /motor_status: the offline mark moves here too
        pump(app, 0.8)
        win.refresh()
        assert av.offline_text.startswith("離線")
    finally:
        win.close()


def test_faded_joints_stay_draggable_on_the_single_view(app, tmp_path):
    """Operator 2026-10-01: joints without a motor or slot stay draggable (preview); the driver refuses.
    Fading on the one 3D view (since 2026-10-02) is visual only: it must not block a drag or hide the selection."""
    pytest.importorskip("vtkmodules")
    from PySide6.QtCore import QEvent
    src = SimSource()
    win = MainWindow(src, oplog=OpLog(tmp_path, source="MOCK"))
    try:
        tv = win.target_view
        if tv is None:
            pytest.skip(f"3D unavailable here: {win.view_error}")
        win.resize(1366, 768)
        win.show()
        pump(app, 0.5)
        win.refresh()
        assert {"FR_thigh_joint", "FL_thigh_joint", "FL_calf_joint"} <= tv.unknown   # faded: no motor / no slot
        for joint in ("FR_thigh_joint", "FL_calf_joint"):
            link = tv.model.joints[joint].child
            tv.pick = lambda _pos, link=link: (link, tv.frames[link][:3, 3])   # the click lands on that link
            pos = QPointF(10, 10)
            tv.mousePressEvent(QMouseEvent(QEvent.Type.MouseButtonPress, pos, pos, Qt.MouseButton.LeftButton,
                                           Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier))
            assert tv._drag is not None and tv._drag[0] == joint
            tv._press = tv._mode = tv._drag = None
        win.select("FR_thigh_joint")
        win.refresh()
        assert tv.selected == "FR_thigh_joint"
        colour = tv.actors[tv.model.joints["FR_thigh_joint"].child].GetProperty().GetColor()
        from can_control.hmi.theme import T
        want = tuple(int(T["model_selected"][i:i + 2], 16) / 255 for i in (1, 3, 5))
        assert colour == pytest.approx(want, abs=1e-3)          # selection shown even though the joint is faded
    finally:
        win.close()


def test_refresh_survives_a_status_that_reached_the_controller_before_the_window(app, degraded):
    """ROS source feeds the controllers on its own thread; the Qt thread sets win.status later (crash at launch, 2026-10-05)."""
    win, _src = degraded
    status = win.status
    assert status is not None
    win.status = None                    # the Qt thread has not stored it yet
    win.controller.observe(status)       # the source thread already did
    assert win.fresh_status() is False
    win.refresh()                        # used to raise AttributeError: 'NoneType' object has no attribute 'interface'
    win.status = status


def test_stale_joints_get_no_box_in_the_3d_view(app, tmp_path, monkeypatch):
    """Operator 2026-10-05: offline joints are faded, not framed with a dashed rectangle."""
    pytest.importorskip("vtkmodules")
    from PySide6.QtCore import Qt as _Qt
    from PySide6.QtGui import QPainter, QPixmap
    src = SimSource()
    win = MainWindow(src, oplog=OpLog(tmp_path, source="MOCK"))
    try:
        if win.target_view is None:
            pytest.skip(f"3D unavailable here: {win.view_error}")
        win.resize(1366, 768)
        win.show()
        pump(app, 0.5)
        src.set_silent("RR_hip")
        pump(app, 0.6)
        win.refresh()
        av = win.target_view
        assert "RR_hip_joint" in av.stale
        av.render_now()
        dashed = []
        real = QPainter.drawRoundedRect

        def spy(painter, *args):
            # chip pixmaps (theme.chip_pixmap, e.g. the 「無資料 0.6 秒」 note) are dashed by design and repaint when
            # their seconds text changes between refresh and grab: only the view's own drawing counts here
            if painter.pen().style() == _Qt.PenStyle.DashLine and not isinstance(painter.device(), QPixmap):
                dashed.append(args)
            return real(painter, *args)

        monkeypatch.setattr(QPainter, "drawRoundedRect", spy)
        win.grab()
        assert dashed == []
    finally:
        win.close()


def test_zero_one_button_returns_only_the_selected_joint_to_zero(app, degraded):
    win, src = degraded
    win.select("FR_calf_joint")
    win.controller.enter_live("sync")
    win.controller.confirm_enable("FR_calf_joint")
    for _ in range(50):                                   # the MOCK reply arrives on the sim timer
        pump(app, 0.02)
        if win.controller.held:
            break
    win.refresh()
    assert win.controller.held == ("FR_calf_joint",) and win.inspector.release_one.isVisibleTo(win)
    win.inspector.release_one.click()                    # 「這顆回零點」: the joint returns to URDF 0 and stays enabled
    pump(app, 0.3)
    assert win.controller.held == ("FR_calf_joint",) and win.controller.joint("FR_calf_joint").zeroing
    assert src.state["FR_calf"]["enabled"]               # the sim driver still holds it: no Disable was sent


def test_calibrated_joint_range_comes_from_the_measured_limits_not_the_urdf(app, degraded):
    """Operator 2026-10-06: URDF values are not ground truth; a joint the driver has calibrated (frame_active) uses
    its measured limits for the slider, the target clamp and the 3D drag. Uncalibrated joints keep the URDF range."""
    from dataclasses import replace
    win, src = degraded
    _fresh_refresh(app, win)
    src.timer.stop()
    urdf = win.urdf.joints["RR_thigh_joint"]
    s = win.status
    motors = dict(s.motors)
    motors["RR_thigh_joint"] = replace(motors["RR_thigh_joint"], frame_active=True, calibrated=True, direction=1,
                                       zero_offset=0.6, min_position=-0.5, max_position=2.1)
    win._on_status(replace(s, motors=motors, received=win.controller.clock()))
    assert win.preview_range("RR_thigh_joint") == (-0.5, 2.1)
    assert (urdf.lower, urdf.upper) != (-0.5, 2.1)
    win.set_target("RR_thigh_joint", 2.0)                     # outside the URDF upper, inside the measured range
    assert win.target["RR_thigh_joint"] == 2.0
    assert win.preview_range("RR_hip_joint") == (win.urdf.joints["RR_hip_joint"].lower,
                                                 win.urdf.joints["RR_hip_joint"].upper)
    src.timer.start()


J, H = "FR_calf_joint", "FR_hip_joint"


class IgnoringDisable(CountingSim):
    """The driver accepts a Disable but never applies it: requested_enable stays True (link or driver fault)."""

    ignore_disable = True

    def send_enable(self, joint, on, cb):
        if not on and self.ignore_disable:
            self.sends["enable"] += 1
            cb(True, "Disable requested")
            return True
        return super().send_enable(joint, on, cb)


def _window(app, tmp_path, src):
    src.command_timeout_s = 30.0      # a loaded CI machine can stall Qt past the sim's 0.35 s command timeout
    win = MainWindow(src, oplog=OpLog(tmp_path, source="MOCK"), view_factory=broken_views)
    win.resize(1280, 720)
    win.show()
    pump(app, 0.3)
    return win


def _hold_one(app, win, joint=J):
    assert win.controller.enter_live("sync") is None
    assert win.controller.confirm_enable(joint) is None
    for _ in range(40):
        pump(app, 0.1)
        if win.controller.held == (joint,):
            break
    assert win.controller.held == (joint,)


def test_release_the_driver_does_not_confirm_is_shown_in_the_banner_and_reply_bar(app, tmp_path):
    # audit 2026-10-14 A: a Disable that is not confirmed stays visible; the banner is not hidden
    src = IgnoringDisable()
    win = _window(app, tmp_path, src)
    try:
        _hold_one(app, win)
        win.drop_torque()                                # 「放掉力矩」: the release that sends Disable
        pump(app, 1.5)
        assert not win.live_banner.isHidden()
        assert win.live_banner.msg.text().startswith("放掉尚未確認：FR_calf。driver 可能仍在出力，用實體急停")
        assert "放掉尚未被 driver 確認" in win.reply.message.text()
    finally:
        win.close()


def test_viewer_gui_sends_nothing_on_preview_or_close(app, tmp_path):
    # audit 2026-10-14 C: this GUI powers nothing; the driver's enabled joint is only reported by the banner
    src = CountingSim()
    win = _window(app, tmp_path, src)
    src.state["FR_calf"]["enabled"] = True
    pump(app, 0.5)
    assert win.controller.driver_only_enabled and not win.controller.held
    win.mode_clicked("preview")
    assert src.sends["enable"] == 0
    win.close()
    assert src.sends["enable"] == 0


def test_esc_does_not_disable_what_the_driver_enables_for_a_viewer_but_drop_torque_does(app, tmp_path):
    # operator 2026-10-14 decision 7: Esc sends no Disable; 「放掉力矩」 is the release that does (driver-only joints too)
    src = CountingSim()
    win = _window(app, tmp_path, src)
    try:
        src.state["FR_calf"]["enabled"] = True
        pump(app, 0.5)
        win.on_esc("回零點（Esc）")
        pump(app, 0.2)
        assert src.sends["enable"] == 0
        win.drop_torque()
        pump(app, 0.2)
        assert src.sends["enable"] == 1
    finally:
        win.close()


def test_close_returns_to_zero_first_then_closes_without_a_disable(app, tmp_path, monkeypatch):
    # operator 2026-10-14 decision 8: the window stays open while the joint returns to URDF 0 (progress in the banner),
    # closes at the cap, and sends no Disable on the way
    src = CountingSim()
    win = _window(app, tmp_path, src)
    _hold_one(app, win)
    win.close_cap_s = 0.4
    warned = []
    monkeypatch.setattr(MainWindow, "_warn_release_unconfirmed", lambda self, joints: warned.append(list(joints)))
    n = src.sends["enable"]
    win.close()
    assert win.isVisible() and win.controller.held == ("FR_calf_joint",)      # the return is running
    pump(app, 1.0)
    assert not win.isVisible() and src.sends["enable"] == n and warned == []


def test_close_after_the_joint_arrived_at_zero_closes_at_once_without_a_disable(app, tmp_path, monkeypatch):
    src = CountingSim()
    win = _window(app, tmp_path, src)
    _hold_one(app, win)
    win.close_cap_s = 30.0
    warned = []
    monkeypatch.setattr(MainWindow, "_warn_release_unconfirmed", lambda self, joints: warned.append(joints))
    win.on_esc("回零點（Esc）")
    for _ in range(300):                       # the sim ramps it to URDF 0 (about 2.3 s at 10 deg/s)
        pump(app, 0.02)
        if not win.controller.zero_left() and win.controller.joint("FR_calf_joint").zeroing:
            break
    n = src.sends["enable"]
    win.close()
    pump(app, 0.3)
    assert not win.isVisible() and src.sends["enable"] == n and warned == []


def test_paused_hold_says_the_driver_holds_the_last_position(app, counted):
    # audit 2026-10-14 G: a paused hold is not 「出力中・20 Hz 保持」
    win, _ = counted
    _hold_one(app, win)
    win.controller.joint(J).paused = True
    win.refresh()
    assert win.inspector.out_state._text == "已暫停重送（driver 保持最後位置）"


def test_link_loss_sets_the_displayed_target_to_the_frozen_position(app, tmp_path):
    # audit 2026-10-14 J: the target shown for a held joint follows the goal that link loss freezes
    src = CountingSim()
    win = _window(app, tmp_path, src)
    try:
        _hold_one(app, win)
        win.target[J] = -0.9                            # far: still ramping when the link drops
        win.send_target()
        pump(app, 0.3)
        src.paused = True
        pump(app, 0.8)
        assert win.controller.link_lost
        h, a = win.controller.joint(J), win.controller.anchors.map[J]
        assert win.target[J] == pytest.approx(a[0] + (h.goal - a[1]))
        assert abs(win.target[J] + 0.9) > 0.05
    finally:
        win.close()
