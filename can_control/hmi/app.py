"""Operator HMI, phase 2: ROS client window with live posing of one joint at a time.

  /usr/bin/python3 -m can_control.hmi.app --mock          simulated driver (MOCK), no ROS, no CAN
  /usr/bin/python3 -m can_control.hmi.app --ros           client of an already running driver (sourced workspace)

The window never sets a TX policy, never opens CAN, never starts a driver. Every Enable(true) and motor command
goes through live.LiveController (one commit path). VTK is imported only inside build_views(): if 3D cannot be
built the window still opens with the status bar, the software E-stop, release and every other page.
"""

from __future__ import annotations

import argparse
import json
import math
import shlex
import signal
import statistics
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np
from PySide6.QtCore import QEvent, QObject, QSize, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QFont
from PySide6.QtWidgets import (
    QAbstractItemView, QApplication, QButtonGroup, QComboBox, QDialog, QDoubleSpinBox, QFrame, QGridLayout,
    QHBoxLayout, QHeaderView, QLabel, QLineEdit, QListView, QMainWindow, QMenu, QPushButton, QScrollArea, QSizePolicy,
    QStackedWidget, QTableWidget, QTableWidgetItem, QToolButton, QVBoxLayout, QWidget, QMessageBox)

from can_control.motor_model import load_motor_configs

from . import mock_source, theme
from .calibrate import (DERIVED_DIRECTIONS, MARGIN_DEG, MIN_DIRECTION_DELTA_RAD, SHORT_TRAVEL_RAD, CalibrationSession,
                        format_report, is_bench_source)
from .charts import StripChart
from .live import STIFFNESS, TICK_S, LiveController
from .model import DISABLED_MODE, MODE_NAMES, DriverStatus, ImuDataView, ImuView, slot_joint, urdf_joint
from .oplog import OpLog
from .pose import ROS_CAUTION, PoseController, why_not_member
from .sweep import SweepResult, apply_slot, capture_p, proposed_slot, raw_p, solve
from .poses import POSES_DIR, PoseError, list_poses, load_pose, save_pose
from .sim_source import BaseSource, NullSource, SimSource
from .theme import FS, SP, T
from .urdf_model import UrdfModel, axis_angle, clamp, raw_delta_range
from .widgets import (Banner, Chip, HoldButton, JointSlider, Readout, Segmented, deg, info_tip, joint_zh, label, rule,
                      short)

NON_MOVING = ("RX_ONLY", "FD_ONLY")   # any other reported policy string is shown as a warning chip
IMU_STALE_S = 0.5
RELEASE_WAIT_S = 2.0   # window close: wait this long for the driver to confirm the Disables before the warning
CLOSE_CAP_S = 30.0     # window close with joints holding: the return to URDF 0 runs at most this long, then close (no Disable)
NOTICE_EVENTS = ("zero_clamped", "zero_unknown", "feedback_lost", "gui_stale")   # shown as 「注意」 in the reply bar
QUICK_VIEWS = {"oblique": "斜前方", "side": "正側面", "front": "正前方", "top": "上方俯視"}
# IMU x forward / y left / z up (REP-103, PROVISIONAL) in the URDF world: front is -Y, right is -X (FR_hip at x<0, y<0)
ROBOT_AXES = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])   # columns: x, y, z


def num(v, digits: int = 3, unit: str = "") -> str:
    if v is None:
        return "—"
    return f"{v:+.{digits}f}{unit}".replace("-", "−")


def build_views():
    """(assets, the one draggable target view). Any VTK / EGL / mesh error propagates; shown verbatim.

    The separate read-only 「實際」 view was removed (little use, and it took half the stage);
    its warnings live on this view and the actual values in the inspector and the curves."""
    from .robot_view import RobotAssets, RobotView
    assets = RobotAssets()
    return assets, RobotView(assets, draggable=True)


def kv_grid(rows: list[str], parent_layout, cols: int = 2) -> dict[str, QLabel]:
    """Caption / value pairs in a grid; returns the value labels by caption."""
    grid = QGridLayout()
    grid.setHorizontalSpacing(SP["l"])
    grid.setVerticalSpacing(SP["xs"])
    out = {}
    for i, name in enumerate(rows):
        r, c = divmod(i, cols)
        grid.addWidget(label(name, "caption"), r, 2 * c)
        v = QLabel("—")
        v.setFont(theme.number_font(FS["body"], QFont.Weight.Normal))
        v.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        grid.addWidget(v, r, 2 * c + 1)
        out[name] = v
    for c in range(cols):
        grid.setColumnStretch(2 * c + 1, 1)
    parent_layout.addLayout(grid)
    return out


def card(title: str | None = None) -> tuple[QFrame, QVBoxLayout]:
    f = QFrame()
    f.setProperty("card", "flat")
    lay = QVBoxLayout(f)
    lay.setContentsMargins(SP["l"], SP["m"], SP["l"], SP["l"])
    lay.setSpacing(SP["s"])
    if title:
        t = label(title, "title")
        t.setFont(theme.app_font(FS["title"], QFont.Weight.DemiBold))
        lay.addWidget(t)
    return f, lay


def table(headers: list[str]) -> QTableWidget:
    t = QTableWidget(0, len(headers))
    t.setHorizontalHeaderLabels(headers)
    t.verticalHeader().hide()
    t.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
    t.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
    t.setAlternatingRowColors(True)
    t.setShowGrid(False)
    t.setWordWrap(False)
    t.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
    t.horizontalHeader().setStretchLastSection(True)
    t.horizontalHeader().setDefaultAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
    t.verticalHeader().setDefaultSectionSize(28)
    t.setFont(theme.number_font(FS["caption"] + 1, QFont.Weight.Normal))
    return t


def set_row(t: QTableWidget, r: int, values: list[str], stale: bool = False) -> None:
    for c, v in enumerate(values):
        item = t.item(r, c)
        if item is None:
            item = QTableWidgetItem()
            t.setItem(r, c, item)
        if item.text() != v:
            item.setText(v)
        item.setForeground(QColor(T["stale" if stale else "text"]))


class GlobalKeys(QObject):
    """Esc = return to URDF 0 (holding joints keep holding, no Disable; an Enable still unanswered is cancelled with a Disable), F12 = software E-stop, for EVERY receiver: modal dialogs,
    open menus, popups, editors.

    A QShortcut on the main window does not fire while a modal dialog blocks that window, and an open menu
    swallows Esc; an application event filter sees every key press first. Auto-repeat is ignored; the event
    is consumed so it cannot reach the filter again through the parents.
    """

    def __init__(self, on_esc, on_f12, parent=None) -> None:
        super().__init__(parent)
        self.actions = {Qt.Key.Key_Escape: on_esc, Qt.Key.Key_F12: on_f12}

    def eventFilter(self, obj, ev) -> bool:  # noqa: N802
        if ev.type() == QEvent.Type.KeyPress and ev.key() in self.actions:
            if not ev.isAutoRepeat():
                self.actions[ev.key()]()
            return True
        return False


# ---- bars ---------------------------------------------------------------------------------------
class TopBar(QFrame):
    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setProperty("bar", "top")
        self.setFixedHeight(48)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(SP["m"], 0, SP["m"], 0)
        lay.setSpacing(SP["s"])
        self.title = label("關節控制", "title")
        self.title.setFont(theme.app_font(FS["title"], QFont.Weight.DemiBold))
        lay.addWidget(self.title)
        lay.addSpacing(SP["s"])
        # mode first and always shown; then one merged 「系統正常」 chip while every item is normal, else every
        # abnormal item as its own chip. Chips are Fixed: the worst case (offline at 1280)
        # is covered by tests/test_hmi_app.py so release / E-stop are never pushed out.
        self.mode, self.conn, self.tx, self.estop, self.imu, self.system = (Chip() for _ in range(6))
        for c in (self.mode, self.conn, self.tx, self.estop, self.imu, self.system):
            lay.addWidget(c)
        lay.addStretch(1)
        self.release = QPushButton("回零點　Esc")
        self.release.setIcon(theme.icon("release", T["text"]))
        self.release.setToolTip("每顆出力中的關節回到 URDF 0（每秒最多 10°）後保持在那裡，不送放掉；回到預覽。"
                                "放掉力矩（送 Disable、承重的腿會掉）：按住 1 秒「放掉力矩」。")
        self.release.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        lay.addWidget(self.release)
        self.stop = QPushButton("軟體急停　F12")
        self.stop.setProperty("kind", "danger")
        self.stop.setIcon(theme.icon("stop", T["on_solid"]))
        self.stop.setToolTip("呼叫 /motor/e_stop，接著對每個出力中的關節送 Disable：放掉力矩，承重的腿會掉"
                             "（MIT 模式送 FD；CiA402 模式先 Quick stop，緊接著 Disable Voltage）。"
                             "driver 鎖住，直到按住 1 秒「重設急停」。軟體急停不是實體急停；實體急停按鈕仍需在手邊。")
        self.stop.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        lay.addWidget(self.stop)
        lay.addWidget(label("非實體急停", "caption"))


class ReplyBar(QFrame):
    def __init__(self, source_label: str, parent=None) -> None:
        super().__init__(parent)
        self.setProperty("bar", "bottom")
        self.setFixedHeight(40)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(SP["l"], 0, SP["l"], 0)
        lay.setSpacing(SP["s"])
        lay.addWidget(label("命令回覆", "section"))
        self.verdict = Chip()
        lay.addWidget(self.verdict)
        self.time = label("", "caption")
        self.time.setFont(theme.number_font(FS["caption"], QFont.Weight.Normal))
        lay.addWidget(self.time)
        self.what = label("", "secondary")
        lay.addWidget(self.what)
        self.message = QLabel("尚無命令回覆（預覽不送命令）")
        self.message.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.message.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        lay.addWidget(self.message, 1)
        self.origin = Chip()
        lay.addWidget(self.origin)
        self.source = Chip(source_label, "neutral")
        lay.addWidget(self.source)
        self.verdict.hide()
        self.origin.hide()

    def show_event(self, ev: dict) -> None:
        ok = ev.get("success")
        self.verdict.show()
        self.verdict.set("已接受" if ok else "被拒", "accent" if ok else "danger", "check" if ok else "cross")
        if ev["event"] in ("release", "estop", "disable", "stop", "zero") and ok:
            self.verdict.set("已執行", "neutral")
        elif ev["event"] in NOTICE_EVENTS:      # a notice, not a refusal: the joints hold and the text says why
            self.verdict.set("注意", "caution", "warn")
        elif ev["event"] in ("pose_saved", "calib_saved"):
            self.verdict.set("已存檔", "neutral", "check")
        elif ev["event"] == "refused":
            self.verdict.set("未送出", "caution", "warn")
        self.time.setText(time.strftime("%H:%M:%S", time.localtime()) + f".{int(time.time() * 1000) % 1000:03d}")
        self.what.setText(f"{ev.get('service', '')}　{ev.get('joint') or ''}".strip())
        self.message.setText(ev.get("message", ""))
        origin = ev.get("origin", "GUI")
        self.message.setToolTip(ev.get("message", ""))
        self.origin.show()
        self.origin.set("driver 原文" if origin == "driver" else "GUI", "neutral")


class NavRail(QFrame):
    ITEMS = [("pose", "pose", "關節"), ("table", "diag", "總表"), ("diag", "poll", "診斷"), ("calib", "calib", "校準"),
             ("imu", "imu", "IMU"), ("advanced", "discover", "MIT"), ("log", "log", "日誌")]
    PRIMARY = ("pose", "imu")   # always shown; the other ITEMS sit behind the 「進階」 toggle (self.more)
    changed = Signal(str)

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setProperty("bar", "rail")
        self.setFixedWidth(64)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(SP["s"], SP["m"], SP["s"], SP["m"])
        lay.setSpacing(SP["xs"])
        mark = QLabel("四足")
        mark.setAlignment(Qt.AlignmentFlag.AlignCenter)
        mark.setFixedHeight(36)
        mark.setFont(theme.app_font(FS["caption"], QFont.Weight.Bold))
        mark.setStyleSheet(f"color: {T['on_solid']}; background: {T['text']}; border-radius: 10px;")   # not a control
        lay.addWidget(mark)
        lay.addSpacing(SP["m"])
        self.group = QButtonGroup(self)
        self.buttons = {}
        for key, icon_name, text in self.ITEMS:
            b = self._nav_button(text, icon_name)
            b.setChecked(key == "pose")
            b.setToolTip(f"{text}（換頁：出力中的關節以每秒最多 10° 回到 URDF 0 並繼續出力，不會放掉力矩；"
                         "要放掉力矩請按住 1 秒「放掉力矩」；畫面回到預覽）")
            b.clicked.connect(lambda _=False, k=key: self.changed.emit(k))
            self.group.addButton(b)
            self.buttons[key] = b
        self.secondary = tuple(k for k, _icon, _text in self.ITEMS if k not in self.PRIMARY)
        self.more = self._nav_button("進階", "discover")   # not in self.group: a toggle, not a page
        self.more.setToolTip("顯示或收起進階頁面（總表、診斷、校準、MIT、日誌）")
        self.more.toggled.connect(self._show_secondary)
        for key in self.PRIMARY:
            lay.addWidget(self.buttons[key])
        lay.addWidget(self.more)
        for key in self.secondary:
            self.buttons[key].hide()
            lay.addWidget(self.buttons[key])
        lay.addStretch(1)

    @staticmethod
    def _nav_button(text: str, icon_name: str) -> QToolButton:
        b = QToolButton()
        b.setText(text)
        b.setIcon(theme.icon(icon_name, T["text_secondary"], T["accent"], 22))
        b.setIconSize(QSize(22, 22))
        b.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextUnderIcon)
        b.setCheckable(True)
        b.setProperty("nav", True)
        b.setFixedSize(48, 56)
        b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        return b

    def _show_secondary(self, shown: bool) -> None:
        for key in self.secondary:
            self.buttons[key].setVisible(shown)

    def reveal(self, key: str) -> None:
        """A page selected from code must never be a hidden checked button: open the toggle for secondary keys."""
        if key not in self.PRIMARY:
            self.more.setChecked(True)


# ---- live entry dialog ----------------------------------------------------------------------------
class LiveEntryDialog(QDialog):
    """Hold 1 s to enter live mode. 'Cancel' is a button only: Esc stays the global release."""

    def __init__(self, joint: str | None, actual: str, target: str, gap_note: str, parent=None, *,
                 calibrated: bool = False) -> None:
        super().__init__(parent)
        self.setWindowTitle("進入即時模式")
        self.setModal(True)
        self.setFixedWidth(560)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(SP["xl"], SP["xl"], SP["xl"], SP["xl"])
        lay.setSpacing(SP["m"])
        head = QHBoxLayout()
        ic = QLabel()
        ic.setPixmap(theme.icon_pixmap("warn", T["warning"], 22, 2.0))
        head.addWidget(ic)
        t = label("進入即時模式？", "title")
        t.setFont(theme.app_font(FS["title"], QFont.Weight.DemiBold))
        head.addWidget(t)
        head.addStretch(1)
        lay.addLayout(head)
        lay.addWidget(label("即時模式下，每顆關節第一次出力前還要再按住 1 秒確認（會送 /motor/enable）。之後拖移或按"
                            "「送出」會送命令；馬達以每秒最多 15° 跟上（待確認），放開滑鼠停在當下目標並繼續出力。"
                            "已標定且 config 啟用的關節可以同時出力（例如整腿）；未標定的關節一次只能一顆；進階頁一次只能一顆。",
                            "secondary", wrap=True))
        if joint:
            row = QHBoxLayout()
            name = QLabel(short(joint))
            name.setFont(theme.app_font(FS["body"], QFont.Weight.DemiBold))
            row.addWidget(name)
            vals = QLabel(f"實際 {actual}　→　目標 {target}")
            vals.setFont(theme.number_font(FS["body"], QFont.Weight.Normal))
            row.addWidget(vals, 1)
            lay.addLayout(row)
        gap = QHBoxLayout()
        gap.addWidget(label("目標與實際的差距", "section"))
        self.gap = Segmented([("sync", "目標＝實際（不動）"), ("ramp", "保留目標，送出時限速走過去")], "sync", expand=True)
        gap.addWidget(self.gap, 1)
        lay.addLayout(gap)
        if gap_note:
            lay.addWidget(label(gap_note, "reason", wrap=True))
        lay.addWidget(rule())
        for key, value in (("硬度", "軟：Kp 2.9／Kd 1（中、硬 TBD）"),
                           ("座標", "關節座標 q（driver 已套用方向與零點）" if calibrated else
                            "原始座標＋拖曳變化量（未標定，方向未套用）"),
                           ("跟隨", "每秒最多 15°（待確認），不超過 driver 的 max_velocity"),
                           ("停止", "Esc 回零點（每顆回到 URDF 0 後保持，不送放掉）、換頁與離開即時會回零點；「放掉力矩」按住 1 秒才送 Disable；"
                            "F12 軟體急停；連線中斷或 GUI 無回應時 driver 保持原位，恢復後回零點（driver 重啟過時改為放掉力矩；要放掉：實體急停、斷電，或重新連上後按住 1 秒「放掉力矩」）；"
                            "進階頁 Kp 為 0 或太低時，連線中斷 driver 會放掉力矩")):
            row = QHBoxLayout()
            k = label(key, "caption")
            k.setFixedWidth(40)
            row.addWidget(k)
            row.addWidget(label(value, "secondary", wrap=True), 1)
            lay.addLayout(row)
        lay.addWidget(Chip("確認腳懸空、沒有承重，實體急停在手邊", "warning", "warn"))
        row = QHBoxLayout()
        cancel = QPushButton("取消")
        cancel.setAutoDefault(False)
        cancel.clicked.connect(self.reject)
        self.hold = HoldButton("按住 1 秒：進入即時")
        self.hold.setMinimumSize(220, 40)
        self.hold.confirmed.connect(self.accept)
        row.addStretch(1)
        row.addWidget(cancel)
        row.addWidget(self.hold)
        lay.addLayout(row)
        self.gap_mode = "sync"
        self.gap.changed.connect(lambda k: setattr(self, "gap_mode", k))

    def keyPressEvent(self, e) -> None:  # noqa: N802
        if e.key() == Qt.Key.Key_Escape:   # Esc is the global release (GlobalKeys), never "cancel dialog"
            e.ignore()
            return
        super().keyPressEvent(e)


# ---- pose page pieces ----------------------------------------------------------------------------
class DegradedCard(QFrame):
    def __init__(self, error: str, parent=None) -> None:
        super().__init__(parent)
        self.setProperty("card", "flat")
        lay = QVBoxLayout(self)
        lay.setContentsMargins(SP["xxl"], SP["xxl"], SP["xxl"], SP["xxl"])
        lay.setSpacing(SP["m"])
        lay.addStretch(1)
        head = QHBoxLayout()
        ic = QLabel()
        ic.setPixmap(theme.icon_pixmap("warn", T["caution"], 28, 2.0))
        head.addWidget(ic)
        t = label("3D 無法使用", "title")
        t.setFont(theme.app_font(FS["value"], QFont.Weight.DemiBold))
        head.addWidget(t)
        head.addStretch(1)
        lay.addLayout(head)
        lay.addWidget(label("其他功能照常：狀態列、軟體急停（F12）、回零點（Esc）、右側關節面板、曲線與其他頁。"
                            "在這裡不能拖模型；可用右側拉桿設定目標，再按「送出目標」。", "secondary", wrap=True))
        lay.addWidget(label("錯誤原文", "section"))
        self.error = QLabel(error)
        self.error.setProperty("role", "mono")
        self.error.setWordWrap(True)
        self.error.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.error.setStyleSheet(f"background: {T['surface_sunken']}; border-radius: 6px; padding: 10px;")
        lay.addWidget(self.error)
        lay.addWidget(label("常見原因：沒有 EGL／OpenGL 驅動、VTK 未安裝、網格檔缺少"
                            "（請重新執行安裝包）。有桌面時可試 DEXMART_HMI_GL=glx。", "reason",
                            wrap=True))
        lay.addStretch(2)


OUTPUT_HELP = ("預覽：拉桿、輸入、目標＝實際都只改預覽，不送命令；要送命令先切到「即時」。\n"
               "即時：每顆第一次出力前按住 1 秒（送 /motor/enable），成功後從目前位置開始 20 Hz 保持（不跳；在限位外 3° 以內時先移到最近的限位）。\n"
               "整腿出力：按住 1 秒，這條腿已標定的關節依 hip→thigh→calf 逐顆 Enable；先全部檢查，任一顆失敗就停止："
               "失敗的那一顆不出力（Enable 逾時、傳輸失敗或回覆時條件已不成立才送 Disable），"
               "已出力的關節回零點並繼續出力（不放掉力矩）。\n"
               "出力中：拖目標窗的這顆或按「送出目標」，馬達每秒最多 15° 跟上；放開滑鼠＝停在當下目標並繼續出力。\n"
               "Esc 回零點：出力中的關節回到 URDF 0 後保持，不送放掉；放掉力矩請按住 1 秒「放掉力矩」（MIT 模式送 FD，CiA402 模式送 Disable Voltage；承重的腿會掉）。")


def section_card() -> tuple[QFrame, QVBoxLayout]:
    """Quiet tinted block that groups one task in the inspector (hierarchy only; never a status colour)."""
    f = QFrame()
    f.setProperty("card", "section")
    lay = QVBoxLayout(f)
    lay.setContentsMargins(SP["m"], SP["m"], SP["m"], SP["m"])
    lay.setSpacing(SP["s"])
    return f, lay


class Inspector(QWidget):
    """Right panel on the pose page, kept narrow so the 3D view gets the room:
    joint, one actual/target line with the slider, output block (hold-to-confirm, send, 這顆回零點, reasons, error).
    Raw feedback values are on the 總表 page; command vs actual of the selected joint in 「曲線」 (a page change
    ends live mode and returns every holding joint to URDF 0, so the table cannot show a live command echo)."""

    def __init__(self, joints: list[str], parent=None) -> None:
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(SP["l"], SP["l"], SP["l"], SP["l"])
        lay.setSpacing(SP["m"])
        lay.addWidget(label("選中關節", "eyebrow"))
        self.combo = QComboBox()
        self.combo.setObjectName("jointSelect")
        self.combo.setView(QListView())
        self.combo.addItem("選擇關節…", None)
        for j in joints:
            self.combo.addItem(f"{short(j)}　{joint_zh(j)}", j)
        lay.addWidget(self.combo)
        self.empty = label("在 3D 視窗點選關節，或從上方清單選擇。", "secondary", wrap=True)
        lay.addWidget(self.empty)
        self.body = QWidget()
        b = QVBoxLayout(self.body)
        b.setContentsMargins(0, 0, 0, 0)
        b.setSpacing(SP["m"])
        facts = QHBoxLayout()
        self.calib = Chip("原始座標，未標定", "caution", "warn")
        self.calib.setToolTip("單顆模式不套用 direction／zero_offset：角度＝原始回授＋拖曳變化量，方向可能與真實腿相反。")
        facts.addWidget(self.calib)
        b.addLayout(facts)
        # pose block: the two numbers the operator compares, the slider and the explicit re-align
        pose, pl = section_card()
        vals = QHBoxLayout()
        vals.setSpacing(SP["m"])
        self.actual = Readout("實際", px=FS["title"])
        self.target = Readout("目標（預覽）", editable=True, px=FS["title"])
        vals.addWidget(self.actual, 1, Qt.AlignmentFlag.AlignTop)   # top: a stale sub-line must not shift the pair
        vals.addWidget(self.target, 1, Qt.AlignmentFlag.AlignTop)
        pl.addLayout(vals)
        self.slider = JointSlider()
        pl.addWidget(self.slider)
        row = QHBoxLayout()
        row.setSpacing(SP["s"])
        self.sync = QPushButton("目標＝實際")
        row.addWidget(self.sync)
        self.sync_note = label("", "reason", wrap=True)   # why 「目標＝實際」 is disabled, visible (not only a tooltip)
        row.addWidget(self.sync_note, 1)
        self.range_info = info_tip("")
        row.addWidget(self.range_info)
        pl.addLayout(row)
        b.addWidget(pose)
        self.error = label("", "reason", wrap=True)   # nonzero driver error code / fault: never hidden in 詳細
        self.error.setStyleSheet(f"color: {T['caution_text']}; background: {T['caution_subtle']}; "
                                 f"border-left: 3px solid {T['caution']}; padding: 4px 8px;")
        b.addWidget(self.error)
        # output block
        out, ol = section_card()
        out_head = QHBoxLayout()
        out_head.addWidget(label("出力", "eyebrow"))
        out_head.addWidget(info_tip(OUTPUT_HELP))
        out_head.addStretch(1)
        self.out_state = Chip()
        out_head.addWidget(self.out_state)
        ol.addLayout(out_head)
        self.confirm = HoldButton("按住 1 秒：讓這顆出力")
        self.confirm.setMinimumHeight(38)
        self.confirm.setToolTip("送 /motor/enable；成功後從目前位置開始 20 Hz 保持（不跳；在限位外 3° 以內時先移到最近的限位）")
        ol.addWidget(self.confirm)
        self.confirm_leg = HoldButton("按住 1 秒：整腿出力")
        self.confirm_leg.setMinimumHeight(38)
        self.confirm_leg.setToolTip("這條腿已標定的關節依 hip→thigh→calf 逐顆送 /motor/enable；先全部檢查（回授、限位），"
                                    "任一顆失敗就停止：失敗的那一顆不出力，已出力的關節回零點並繼續出力")
        ol.addWidget(self.confirm_leg)
        self.send = QPushButton("送出目標（限速跟上）")
        self.send.setProperty("kind", "primary")
        self.send.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.send.setToolTip("送出目前目標；馬達每秒最多 15° 跟上")
        ol.addWidget(self.send)
        self.release_one = QPushButton("這顆回零點")
        self.release_one.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.release_one.setToolTip("只這顆回到 URDF 0（每秒最多 10°）後保持，不送放掉；其他出力中的關節繼續保持")
        ol.addWidget(self.release_one)
        self.drop = HoldButton("按住 1 秒：放掉力矩", kind="danger")   # 「放掉力矩」: every holding joint, Disable each
        self.drop.setMinimumHeight(38)
        self.drop.setToolTip("放掉全部出力中的關節：每顆送 Disable（MIT 模式 driver 送 FD，CiA402 模式送 Disable Voltage）。放掉力矩，承重的腿會掉")
        ol.addWidget(self.drop)
        self.reason = label("", "reason", wrap=True)
        ol.addWidget(self.reason)
        self.pose_note = label("", "reason", wrap=True)   # why 「姿勢」 is disabled (non-MOCK source), on screen
        ol.addWidget(self.pose_note)
        self.flags = label("", "caption", wrap=True)
        ol.addWidget(self.flags)
        ol.addWidget(label("硬度：軟（Kp 2.9／Kd 1）・中／硬 TBD", "reason", wrap=True))
        b.addWidget(out)
        lay.addWidget(self.body)
        lay.addStretch(1)


class CurveDrawer(QFrame):
    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setProperty("bar", "bottom")
        self.setFixedHeight(200)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(SP["s"], SP["s"], SP["s"], SP["s"])
        lay.setSpacing(SP["s"])
        self.pos = StripChart("位置 原始 p", "rad", [("actual", "實際"), ("command", "送出"), ("target", "目標")])
        self.vel = StripChart("速度", "rad/s", [("actual", "實際"), ("command", "送出")])
        self.tau = StripChart("力矩", "Nm", [("actual", "實際")])
        self.imu = StripChart("IMU 姿態", "°", [("roll", "roll"), ("pitch", "pitch")])
        for c, stretch in ((self.pos, 3), (self.vel, 2), (self.tau, 2), (self.imu, 2)):
            lay.addWidget(c, stretch)


# ---- pose mode -------------------------------------------------------------------------------------
POSE_KEYS = "Esc＝回零點　F12＝放力（會倒）"   # always on screen (Esc returns to URDF 0, F12 releases torque)
POSE_HELP = ("按住 1 秒：對參與的關節送 /motor/enable，成功後各自從目前位置開始 20 Hz 保持（不跳；在限位外 3° 以內時先移到最近的限位）。\n"
             "送出姿勢：全部同時出發、同時到達；每顆每秒最多 min(15°, driver max_velocity)，目標夾進 driver 原始限位。\n"
             "拖移、載入姿勢、重置都只改預覽；只有「送出姿勢」會送命令。\n"
             "Esc＝回零點：每顆回到 URDF 0（每秒最多 10°）後保持，不送放掉。「放掉力矩」按住 1 秒＝每顆 Disable：放力，腿會掉。"
             "F12＝軟體急停＋每顆 Disable：放力，腿會掉。")
def member_help(source_label: str, allow_ros: bool) -> str:
    """The membership help of the pose panel; the calibration note follows the source (no MOCK text on ROS)."""
    if source_label == "MOCK":
        cal = "MOCK 的標定是虛構值。"
    elif allow_ros:
        cal = ROS_CAUTION + "。"
    else:
        cal = ("接 IPC 上的 driver 時，姿勢模式預設關閉，要在啟動 GUI 時加 --allow-pose-ros 才開啟。姿勢模式沒有在實機驗證；"
               "2026-10-01 MIT 模式曾有一次在最後一個命令之後 driver 沒有自己送出停止命令（FD）：19 秒內都沒有，直到關閉 driver 才送出，"
               "原因未查明（UNKNOWN）；現行預設 command_timeout_action=hold 在命令停止後本來就會保持出力。")
    return ("參與＝driver 回報 config 啟用、有安全限位、已標定（direction／zero_offset）。其他關節只預覽。\n"
            "實際＝標定後的 URDF 關節角；未標定的關節不顯示（原始值不是 URDF 角）。\n" + cal)


class PoseStrip(QFrame):
    """The fixed key legend of pose mode: dark, unlike the orange single-mode live banner."""

    def __init__(self, source_label: str, caution: str | None = None, parent=None) -> None:
        super().__init__(parent)
        self.setStyleSheet(f"QFrame {{ background: {T['text']}; border: none; }}"
                           f"QLabel {{ color: {T['on_solid']}; background: transparent; }}")
        lay = QHBoxLayout(self)
        lay.setContentsMargins(SP["m"], SP["s"], SP["m"], SP["s"])
        lay.setSpacing(SP["xs"])
        title = QLabel(f"姿勢模式（{source_label}）")
        title.setFont(theme.app_font(FS["body"], QFont.Weight.DemiBold))
        lay.addWidget(title)
        lay.addSpacing(SP["xl"])
        self.legend = POSE_KEYS
        for key, text in (("Esc", "＝回零點"), ("F12", "＝放力（會倒）")):
            cap = QLabel(key)
            cap.setFont(theme.number_font(FS["caption"], QFont.Weight.Bold))
            cap.setStyleSheet(f"color: {T['text']}; background: {T['on_solid']}; border-radius: 4px; padding: 1px 6px;")
            lay.addWidget(cap)
            t = QLabel(text)
            t.setFont(theme.app_font(FS["body"], QFont.Weight.Medium))
            lay.addWidget(t)
            lay.addSpacing(SP["l"])
        if caution:   # real driver allowed by the operator: a standing warning next to the keys
            warn = QLabel(caution)
            warn.setFont(theme.app_font(FS["body"], QFont.Weight.DemiBold))
            lay.addWidget(warn)
        lay.addStretch(1)
        self.drop = HoldButton("按住 1 秒：放掉力矩", kind="danger")   # 「放掉力矩」: every member, Disable each
        self.drop.setToolTip("放掉全部出力中的關節：每顆送 Disable（MIT 模式 driver 送 FD，CiA402 模式送 Disable Voltage）。放掉力矩，承重的腿會掉")
        lay.addWidget(self.drop)
        self.action = QPushButton("結束姿勢模式")
        self.action.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.action.setToolTip("沒有出力中的關節：結束姿勢模式，回到預覽。出力中：先回到 URDF 0 並保持（仍是姿勢模式）；"
                               "放力請按住 1 秒「放掉力矩」。")
        lay.addWidget(self.action)


class SavePoseDialog(QDialog):
    """Name the current target preview and write it to config/poses/. Saving never sends anything."""

    def __init__(self, save_fn, folder: str, parent=None) -> None:
        super().__init__(parent)
        self.setWindowTitle("存成姿勢")
        self.setModal(True)
        self.setFixedWidth(480)
        self.save_fn = save_fn
        lay = QVBoxLayout(self)
        lay.setContentsMargins(SP["xl"], SP["xl"], SP["xl"], SP["xl"])
        lay.setSpacing(SP["m"])
        t = label("存成姿勢", "title")
        t.setFont(theme.app_font(FS["title"], QFont.Weight.DemiBold))
        lay.addWidget(t)
        desc = label(f"把 12 個關節目前的目標預覽（URDF 關節角）存到 {folder}/<名稱>.json，"
                     "同時記錄 URDF 檔與 sha256、資料來源、當下的標定。只存檔，不送命令；同名不覆寫。", "secondary", wrap=True)
        desc.setMinimumHeight(desc.heightForWidth(480 - 2 * SP["xl"]))   # a fixed-width dialog ignores heightForWidth
        lay.addWidget(desc)
        row = QHBoxLayout()
        row.addWidget(label("名稱", "section"))
        self.name = QLineEdit()
        self.name.setPlaceholderText("例如：站立、趴下")
        row.addWidget(self.name, 1)
        lay.addLayout(row)
        self.error = label("", "reason", wrap=True)
        self.error.setStyleSheet(f"color: {T['danger_text']};")
        self.error.hide()
        lay.addWidget(self.error)
        buttons = QHBoxLayout()
        buttons.addStretch(1)
        cancel = QPushButton("取消")
        cancel.setAutoDefault(False)
        cancel.clicked.connect(self.reject)
        self.ok = QPushButton("存檔")
        self.ok.setProperty("kind", "primary")
        self.ok.setDefault(True)
        self.ok.clicked.connect(self._save)
        buttons.addWidget(cancel)
        buttons.addWidget(self.ok)
        lay.addLayout(buttons)

    def _save(self) -> None:
        err = self.save_fn(self.name.text())
        self.error.setText(err or "")
        self.error.setVisible(bool(err))
        if not err:
            self.accept()

    def keyPressEvent(self, e) -> None:  # noqa: N802
        if e.key() == Qt.Key.Key_Escape:   # Esc is global (pose: stop; single: release), never "close dialog"
            e.ignore()
            return
        super().keyPressEvent(e)


class PosePanel(QWidget):
    """Right panel while pose mode is active: loaded pose, output block (actions first), the 12-joint list."""

    def __init__(self, joints: list[str], source_label: str, allow_ros: bool, parent=None) -> None:
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(SP["l"], SP["l"], SP["l"], SP["l"])
        lay.setSpacing(SP["s"])
        head = QHBoxLayout()   # the dark strip already names the mode: the head is the loaded pose and the state
        self.pose_name = QLabel("")
        self.pose_name.setFont(theme.app_font(FS["body"] + 1, QFont.Weight.DemiBold))
        self.pose_name.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)   # long names elide
        head.addWidget(self.pose_name, 1)
        self.state = Chip()
        head.addWidget(self.state)
        lay.addLayout(head)
        self.file_note = label("", "reason", wrap=True)
        self.file_note.setStyleSheet(f"color: {T['caution_text']}; background: {T['caution_subtle']}; "
                                     f"border-left: 3px solid {T['caution']}; padding: 4px 8px;")
        lay.addWidget(self.file_note)
        out, ol = section_card()
        oh = QHBoxLayout()
        oh.addWidget(label("出力", "eyebrow"))
        oh.addWidget(info_tip(POSE_HELP))
        oh.addStretch(1)
        oh.addWidget(label("軟 Kp 2.9／Kd 1・每秒 ≤ 15°", "caption"))
        ol.addLayout(oh)
        self.names = label("", "caption", wrap=True)
        ol.addWidget(self.names)
        self.confirm = HoldButton("按住 1 秒：讓參與的關節出力")
        self.confirm.setMinimumHeight(38)
        ol.addWidget(self.confirm)
        self.send = QPushButton("送出姿勢（同步限速）")
        self.send.setProperty("kind", "primary")
        self.send.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        ol.addWidget(self.send)
        self.reason = label("", "reason", wrap=True)
        ol.addWidget(self.reason)
        lay.addWidget(out)
        tab, tl = section_card()
        th = QHBoxLayout()
        th.addWidget(label("關節", "eyebrow"))
        th.addWidget(info_tip(member_help(source_label, allow_ros)))
        th.addStretch(1)
        self.count = label("", "caption")
        th.addWidget(self.count)
        tl.addLayout(th)
        grid = QGridLayout()
        grid.setHorizontalSpacing(SP["s"])
        grid.setVerticalSpacing(0)
        for c, (text, align) in enumerate((("", Qt.AlignmentFlag.AlignLeft), ("狀態", Qt.AlignmentFlag.AlignLeft),
                                           ("實際", Qt.AlignmentFlag.AlignRight), ("目標", Qt.AlignmentFlag.AlignRight))):
            grid.addWidget(label(text, "caption"), 0, c, align)
        self.rows: dict[str, tuple[QLabel, QLabel, QLabel, QLabel]] = {}
        for r, j in enumerate(joints, start=1):
            cells = (QLabel(short(j)), QLabel(""), QLabel("—"), QLabel("—"))
            cells[0].setFont(theme.app_font(FS["caption"] + 1, QFont.Weight.DemiBold))
            cells[1].setFont(theme.app_font(FS["caption"], QFont.Weight.Normal))
            for i, w in enumerate(cells[2:], start=2):
                w.setFont(theme.number_font(FS["caption"] + 1, QFont.Weight.Normal))
                w.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
                w.setMinimumWidth(w.fontMetrics().horizontalAdvance("−888.8°"))
            for c, w in enumerate(cells):
                grid.addWidget(w, r, c)
            self.rows[j] = cells
        grid.setColumnStretch(1, 1)
        tl.addLayout(grid)
        lay.addWidget(tab)
        lay.addStretch(1)


def paint_label(w: QLabel, text: str, colour: str) -> None:
    """Text + token colour; restyles only on change (setStyleSheet is slow, refresh runs at 20 Hz)."""
    if w.text() != text:
        w.setText(text)
    if w.property("tok") != colour:
        w.setProperty("tok", colour)
        w.setStyleSheet(f"color: {T[colour]}; background: transparent;")


# ---- other pages ---------------------------------------------------------------------------------
class TablePage(QWidget):
    HEAD = ["關節", "slot", "ID", "狀態（driver 原文）", "回授年齡", "p (rad)", "v (rad/s)", "τ (Nm)", "MOS 原始",
            "馬達 原始", "錯誤碼", "Enable 要求", "driver 暫存命令"]

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(SP["l"], SP["l"], SP["l"], SP["l"])
        lay.setSpacing(SP["s"])
        head = QHBoxLayout()
        t = label("12 關節總表", "title")
        t.setFont(theme.app_font(FS["title"], QFont.Weight.DemiBold))
        head.addWidget(t)
        self.note = label("", "caption")
        head.addWidget(self.note, 1)
        lay.addLayout(head)
        lay.addWidget(label("數值是 driver 回報的關節座標（direction／zero_offset 未設定時＝原始值）。沒有新鮮回授的列顯示「—」與年齡，"
                            "不顯示舊值。溫度是原始值，換算 UNKNOWN。", "reason", wrap=True))
        self.table = table(self.HEAD)
        lay.addWidget(self.table, 1)


class DiagPage(QWidget):
    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        outer.addWidget(scroll)
        inner = QWidget()
        inner.setObjectName("root")
        scroll.setWidget(inner)
        lay = QVBoxLayout(inner)
        lay.setContentsMargins(SP["l"], SP["l"], SP["l"], SP["l"])
        lay.setSpacing(SP["l"])
        row = QHBoxLayout()
        row.setSpacing(SP["l"])
        bus, bl = card("匯流排")
        self.bus = kv_grid(["backend", "介面", "TX policy", "TX 授權", "operstate", "CAN 狀態", "bitrate", "RX／TX 頻率",
                            "RX／TX 總數", "bus_error_count", "RX／TX 錯誤", "RX／TX 丟棄"], bl)
        bl.addWidget(label("計數器：driver 讀不到介面統計時也填 0；部分介面（例如 gs_usb、虛擬 CAN vcan）不提供匯流排錯誤計數，顯示 0 不代表沒有錯誤。", "reason", wrap=True))
        row.addWidget(bus, 1)
        tim, tl = card("時序")
        self.timing = kv_grid(["/motor_status 間隔", "最後一筆", "時間戳差", "IMU 最後一筆", "命令實際重送率"], tl, cols=1)
        tl.addWidget(label("時間戳差＝GUI 收到時的本機時間 − driver 訊息時間戳，含兩台機器的時鐘差（未知）。", "reason", wrap=True))
        tl.addWidget(label("service 往返延遲（GUI 量測，中位數／最大／次數）", "section"))
        self.rtt = label("尚無呼叫", "caption", wrap=True)
        self.rtt.setFont(theme.number_font(FS["caption"], QFont.Weight.Normal))
        tl.addWidget(self.rtt)
        tl.addStretch(1)
        row.addWidget(tim, 1)
        lay.addLayout(row)
        poll, pl = card("安全輪詢")
        pl.addWidget(label("/motor/safe_feedback_poll：driver 以每顆 5 Hz 讀取沒有出力的馬達的回授。MIT 模式：送 FD（退出馬達模式），"
                           "會放掉力矩，承重的腿會掉。CiA402 模式：只讀取狀態與位置（6041h／6064h），不放掉力矩。"
                           "按之前先確認沒有馬達承重。出力中停用。CiA402 模式下 driver 回覆的英文原文仍寫 FD only，以這段說明為準。", "secondary", wrap=True))
        prow = QHBoxLayout()
        self.poll_on = QPushButton("開始安全輪詢")
        self.poll_off = QPushButton("停止安全輪詢")
        for btn in (self.poll_on, self.poll_off):
            btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            prow.addWidget(btn)
        prow.addStretch(1)
        pl.addLayout(prow)
        self.poll_reason = label("", "reason", wrap=True)
        pl.addWidget(self.poll_reason)
        lay.addWidget(poll)
        mot, ml = card("每顆回授")
        ml.addWidget(label("估計頻率＝每秒回授年齡重設的次數，由 GUI 從 /motor_status 推算，上限是發布頻率（50 Hz）。", "reason",
                           wrap=True))
        self.motors = table(["關節", "ID", "online", "回授年齡", "估計回授頻率", "狀態（driver 原文）"])
        self.motors.setFixedHeight(12 * 28 + 40)
        self.motors.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        ml.addWidget(self.motors)
        lay.addWidget(mot)
        raw, rl = card("/diagnostics 原始鍵值")
        self.raw = table(["項目", "鍵", "值"])
        self.raw.setMinimumHeight(260)
        rl.addWidget(self.raw)
        lay.addWidget(raw)


class ImuPage(QWidget):
    """Nine IMU values, per-topic rate and age, four strip charts. Never shows an old value as current."""

    GROUPS = [("euler", "姿態", "/imu/euler", "°", ["roll（x）", "pitch（y）", "yaw（z）"]),
              ("gyro", "角速度", "/imu/data", "°/s", ["x", "y", "z"]),
              ("accel", "線加速度", "/imu/data", "m/s²", ["x", "y", "z"])]

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(SP["l"], SP["l"], SP["l"], SP["l"])
        lay.setSpacing(SP["m"])
        head = QHBoxLayout()
        t = label("IMU", "title")
        t.setFont(theme.app_font(FS["title"], QFont.Weight.DemiBold))
        head.addWidget(t)
        head.addWidget(Chip("軸向暫定 PROVISIONAL", "caution", "warn"))
        head.addStretch(1)
        self.source = Chip()
        head.addWidget(self.source)
        lay.addLayout(head)
        lay.addWidget(label("HI14 的安裝方向未驗證：軸的順序與正負假設 REP-103（x 前、y 左、z 上），和 3D 視窗的紅 x／綠 y／藍 z "
                            "軸標相同。yaw 不轉 3D 模型，只在數字與曲線裡。角速度由 /imu/data 的 rad/s 換算成 °/s；"
                            "線加速度照 m/s² 顯示，靜止時 z 預期約 +9.81（未驗證）。", "reason", wrap=True))
        row = QHBoxLayout()
        row.setSpacing(SP["l"])
        self.state: dict[str, Chip] = {}
        self.values: dict[str, list[QLabel]] = {}
        for key, title, topic, unit, axes in self.GROUPS:
            f, fl = card()
            h = QHBoxLayout()
            tt = label(title, "title")
            tt.setFont(theme.app_font(FS["title"], QFont.Weight.DemiBold))
            h.addWidget(tt)
            tp = label(f"{topic}・{unit}", "caption")
            h.addWidget(tp)
            h.addStretch(1)
            fl.addLayout(h)
            self.state[key] = Chip()
            # fixed box: the age text changes every refresh; a resizing chip relayouts and repaints the whole page
            self.state[key].setFixedWidth(math.ceil(max(theme.chip_width(t, "info") for t in (
                "正常・888 Hz（估計）・8888 ms 前", "無資料・888.8 秒沒有更新", "無資料・從未收到"))))
            fl.addWidget(self.state[key], 0, Qt.AlignmentFlag.AlignLeft)
            grid = QGridLayout()
            grid.setHorizontalSpacing(SP["m"])
            grid.setVerticalSpacing(SP["xs"])
            vals = []
            for r, name in enumerate(axes):
                grid.addWidget(label(name, "secondary"), r, 0)
                v = QLabel("—")
                v.setFont(theme.number_font(FS["title"], QFont.Weight.Medium))
                v.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
                v.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
                v.setFixedWidth(v.fontMetrics().horizontalAdvance("−8888.888") + 4)   # no relayout per new value
                grid.addWidget(v, r, 1, Qt.AlignmentFlag.AlignRight)
                grid.addWidget(label(unit, "caption"), r, 2)
                vals.append(v)
            grid.setColumnStretch(1, 1)
            fl.addLayout(grid)
            self.values[key] = vals
            row.addWidget(f, 1)
        lay.addLayout(row)
        charts = QGridLayout()
        charts.setSpacing(SP["s"])
        self.att = StripChart("姿態 roll／pitch", "°", [("roll", "roll"), ("pitch", "pitch")])
        self.yaw = StripChart("航向 yaw", "°", [("yaw", "yaw")], y_range=(-180.0, 180.0))
        self.gyro = StripChart("角速度", "°/s", [("x", "x"), ("y", "y"), ("z", "z")])
        self.accel = StripChart("線加速度", "m/s²", [("x", "x"), ("y", "y"), ("z", "z")])
        for i, c in enumerate((self.att, self.yaw, self.gyro, self.accel)):
            charts.addWidget(c, i // 2, i % 2)
        lay.addLayout(charts, 1)
        lay.addWidget(label("曲線：畫面以 20 Hz 取樣、10 秒；資料中斷就斷線，不內插；yaw 跨 ±180° 時斷開。線加速度 z 約 9.81，"
                            "x／y 在同一軸上會被壓扁，精確值看上方數字。頻率＝GUI 最近 2 秒收到的筆數（估計）。", "reason",
                            wrap=True))


class AdvancedPage(QWidget):
    FIELDS = [("position", "位置 p", "rad", -100.0, 100.0, 4), ("velocity", "速度 v", "rad/s", -100.0, 100.0, 3),
              ("kp", "Kp", "", 0.0, 1000.0, 2), ("kd", "Kd", "", 0.0, 100.0, 2),
              ("torque_ff", "τ_ff", "Nm", -100.0, 100.0, 3)]

    def __init__(self, joints: list[str], parent=None) -> None:
        super().__init__(parent)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(SP["l"], SP["l"], SP["l"], SP["l"])
        lay.setSpacing(SP["l"])
        form, fl = card("Raw MIT 五參數")
        fl.addWidget(label("五個值都由 driver 驗證（限位、Kp／Kd／速度／力矩上限、回授新鮮度），被拒時顯示原文。"
                           "位置以每秒最多 15° 從目前位置跟上（不跳；在限位外 3° 以內時先移到最近的限位）。mode＝RAW_MIT。", "secondary", wrap=True))
        jrow = QHBoxLayout()
        jrow.addWidget(label("關節", "section"))
        self.combo = QComboBox()
        self.combo.setView(QListView())
        for j in joints:
            self.combo.addItem(f"{short(j)}　{joint_zh(j)}", j)
        jrow.addWidget(self.combo, 1)
        fl.addLayout(jrow)
        grid = QGridLayout()
        grid.setHorizontalSpacing(SP["m"])
        grid.setVerticalSpacing(SP["s"])
        self.spins: dict[str, QDoubleSpinBox] = {}
        for r, (key, name, unit, lo, hi, digits) in enumerate(self.FIELDS):
            grid.addWidget(label(name, "secondary"), r, 0)
            sb = QDoubleSpinBox()
            sb.setRange(lo, hi)
            sb.setDecimals(digits)
            sb.setSingleStep(10 ** -min(digits, 2))
            sb.setFont(theme.number_font(FS["body"], QFont.Weight.Normal))
            sb.setKeyboardTracking(False)
            grid.addWidget(sb, r, 1)
            grid.addWidget(label(unit, "caption"), r, 2)
            self.spins[key] = sb
        self.spins["kp"].setValue(STIFFNESS["soft"][0])
        self.spins["kd"].setValue(STIFFNESS["soft"][1])
        fl.addLayout(grid)
        self.load_pos = QPushButton("位置帶入目前值")
        fl.addWidget(self.load_pos, 0, Qt.AlignmentFlag.AlignLeft)
        self.pos_note = label("", "reason", wrap=True)
        fl.addWidget(self.pos_note)
        fl.addWidget(rule())
        mrow = QHBoxLayout()
        self.mode = Segmented([("preview", "預覽"), ("live", "即時")], "preview")
        mrow.addWidget(label("模式", "section"))
        mrow.addWidget(self.mode, 1)
        fl.addLayout(mrow)
        self.confirm = HoldButton("按住 1 秒：讓這顆出力")
        self.confirm.setMinimumHeight(38)
        fl.addWidget(self.confirm)
        self.send = QPushButton("送出並保持（20 Hz）")
        self.send.setProperty("kind", "primary")
        self.send.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        fl.addWidget(self.send)
        self.reason = label("", "reason", wrap=True)
        fl.addWidget(self.reason)
        fl.addStretch(1)
        lay.addWidget(form, 1)
        echo, el = card("命令回顯")
        self.out_state = Chip()
        el.addWidget(self.out_state)
        self.echo = kv_grid(["送出 p", "送出 v", "送出 Kp", "送出 Kd", "送出 τ_ff", "mode",
                             "driver 暫存 p", "driver 暫存 Kp／Kd", "實際 p", "追蹤誤差", "實際 v", "實際 τ"], el, cols=1)
        self.flags = label("", "caption", wrap=True)
        el.addWidget(self.flags)
        el.addStretch(1)
        lay.addWidget(echo, 1)


class LogPage(QWidget):
    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(SP["l"], SP["l"], SP["l"], SP["l"])
        lay.setSpacing(SP["s"])
        t = label("操作日誌", "title")
        t.setFont(theme.app_font(FS["title"], QFont.Weight.DemiBold))
        lay.addWidget(t)
        self.path = label("", "secondary", wrap=True)
        self.path.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        lay.addWidget(self.path)
        lay.addWidget(label("每天一個 JSON Lines 檔；記進出即時、確認、enable／disable、送出目標、回覆（原文）、被拒、急停、釋放。"
                            "不記每次 20 Hz 重送。日誌是操作紀錄，不是測試或驗收的證明。", "reason", wrap=True))
        self.table = table(["時間", "事件", "關節", "service", "結果", "來源", "訊息"])
        lay.addWidget(self.table, 1)


# ---- calibration page (logic in calibrate.py; read-only, never sends) -----------------------------------------------
CALIB_LEGS = ("RR", "RL")
CALIB_KINDS = ("hip", "thigh", "calf")
CALIB_PROPOSAL = Path(__file__).resolve().parents[2] / "config" / "motors.urdf_limits_proposal.json"
CALIB_FLAGS = {   # calibrate.CalibrationSession.report flag -> plain words (the code stays in the tooltip)
    "FRAME_ACTIVE_SKIPPED": "driver 已套用標定，未採用",
    "NO_REFERENCE": "還沒擷取站立姿勢",
    "NO_DIRECTION": "沒有方向",
    "DIRECTION_NOT_MEASURED": "方向未實測",
    "NO_TRAVEL": "還沒記錄行程",
    "SHORT_TRAVEL": f"行程太短（< {math.degrees(SHORT_TRAVEL_RAD):.0f}°）",
    "OBSERVED_TRAVEL_INSIDE_PROPOSAL": "實測比提案窄",
    "OBSERVED_TRAVEL_OUTSIDE_URDF_LIMIT": "實測超出 URDF 限位",
    "EFFECTIVE_LIMIT_EXCLUDES_REFERENCE": "有效限位不含站立姿勢",
    "NEAR_P_MAX": "站立或行程端點離 ±p_max 太近（< 0.3 rad）：driver 在 ±p_max 是繞回還是飽和 UNKNOWN，行程不可信",
    "P_MAX_UNKNOWN": "motors.json 這個 slot 沒有 mit_p_max：無法檢查是否靠近 ±p_max（UNKNOWN，不擋）",
    "WRAP_SUSPECT": "原始位置跳超過 180°：可能在 ±p_max 繞回，方向與行程不可信；按「清除行程」後重掃（也重量方向）",
}
CALIB_OUTCOME = {"NO_REFERENCE": "先按「擷取站立姿勢」",
                 "NO_FEEDBACK": "沒有新鮮的原始回授（或 driver 已套用標定）",
                 "TOO_SMALL": f"移動太小（< {math.degrees(MIN_DIRECTION_DELTA_RAD):.1f}°）：往 URDF 正方向再多轉一點、停住再按"}
CALIB_STEPS = ("把腿用手擺成站立姿勢（角度見提案檔，載入後顯示在這裡）。",
               "按「擷取站立姿勢」。",
               "把某個關節往 URDF 正方向轉一下、停住，再按它那一列的「量方向」。",
               "打開「記錄行程」，用手把每個關節慢慢掃過全行程。",
               "按「儲存」。")


def repo_relative(path: Path) -> Path:
    try:
        return path.resolve().relative_to(Path(__file__).resolve().parents[2])
    except ValueError:
        return path


def cnum(v: float | None, digits: int = 4) -> str:
    return "--" if v is None else num(v, digits)


def cdeg_range(pair) -> str:
    return "--" if pair is None or any(v is None for v in pair) else f"{deg(pair[0])}～{deg(pair[1])}"


def callout(kind: str) -> QLabel:
    """Tinted line with a coloured left edge (the existing caution / warning note style)."""
    w = label("", "reason", wrap=True)
    w.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
    w.setStyleSheet(f"color: {T[kind + '_text']}; background: {T[kind + '_subtle']}; "
                    f"border-left: 3px solid {T[kind]}; padding: 4px 8px;")
    w.hide()
    return w


SWEEP_NAMES = {"plus": "＋端", "minus": "−端", "zero": "零位"}
SWEEP_CONVENTION = "把 3D 模型拖到和實際的腿一樣，填 3D 顯示的這個關節角度（度）。腿在 URDF 零位時填 0。"   # the 零位 input, every joint


class CalibPage(QWidget):
    """Three-capture calibration of one joint on top (2026-10-14); below, folded, the leg stand pose / direction /
    travel flow (URDF stand). Nothing here sends a command; the only write to config/motors.json is the approved sweep."""

    LEGACY_OPEN = False    # the URDF-stand flow starts folded (tests of that flow open it)

    HEAD = ("關節", "目前 p（原始）", "站立 p", "方向", "實測 p 範圍", "實測 q 範圍", "模擬提案 q 範圍", "有效限位",
            "旗標", "")

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        outer.addWidget(scroll)
        inner = QWidget()
        inner.setObjectName("root")
        scroll.setWidget(inner)
        top = QVBoxLayout(inner)
        top.setContentsMargins(SP["l"], SP["l"], SP["l"], SP["l"])
        top.setSpacing(SP["m"])
        top.addWidget(self._build_sweep())
        # the URDF-stand flow stays available, folded (the hand sweep replaces it)
        self.legacy_btn = QToolButton()
        self.legacy_btn.setProperty("kind", "disclosure")
        self.legacy_btn.setCheckable(True)
        self.legacy_btn.setText("舊流程：URDF 站姿・量方向・候選檔")
        self.legacy_btn.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        self.legacy_btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        top.addWidget(self.legacy_btn, 0, Qt.AlignmentFlag.AlignLeft)
        self.legacy = QWidget()
        lay = QVBoxLayout(self.legacy)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(SP["m"])
        top.addWidget(self.legacy)
        top.addStretch(1)
        self.legacy_btn.toggled.connect(self._show_legacy)
        self._show_legacy(self.LEGACY_OPEN)
        head = QHBoxLayout()
        head.setSpacing(SP["s"])
        head.addWidget(label("腿", "section"))
        self.leg = Segmented([(leg, f"{leg}　{mock_source.LEG_ZH[leg]}") for leg in CALIB_LEGS], CALIB_LEGS[0])
        head.addWidget(self.leg)
        head.addStretch(1)
        self.feed, self.rec = Chip(), Chip()
        self.readonly = Chip("唯讀・不送命令", "neutral")
        self.source = Chip()
        for c in (self.feed, self.rec, self.readonly, self.source):
            head.addWidget(c)
        lay.addLayout(head)
        self.frame_note = callout("caution")
        self.hazard_note = callout("warning")
        lay.addWidget(self.frame_note)
        lay.addWidget(self.hazard_note)
        row = QHBoxLayout()
        row.setSpacing(SP["l"])
        steps, sl = card("步驟")
        grid = QGridLayout()
        grid.setHorizontalSpacing(SP["s"])
        grid.setVerticalSpacing(SP["xs"])
        for i, text in enumerate(CALIB_STEPS):
            n = label(f"{i + 1}", "section")
            grid.addWidget(n, i, 0, Qt.AlignmentFlag.AlignTop)
            step = label(text, "secondary", wrap=True)
            if i == 0:
                self.stand_step = step    # refreshed with the stand angles from the proposal file
            grid.addWidget(step, i, 1)
        grid.setColumnStretch(1, 1)
        sl.addLayout(grid)
        sl.addWidget(Chip("這一頁不送任何命令；馬達出力時不要用手掃", "neutral", "warn"))
        sl.addStretch(1)
        row.addWidget(steps, 1)
        acts, al = card("動作")
        r1 = QHBoxLayout()
        r1.setSpacing(SP["s"])
        self.capture = QPushButton("擷取站立姿勢")
        self.capture.setProperty("kind", "primary")
        self.capture.setToolTip("記錄這條腿每顆關節目前的原始 p 當作站立姿勢（URDF 站立角度見提案檔；只讀回授，不送命令）")
        r1.addWidget(self.capture)
        r1.addSpacing(SP["m"])
        r1.addWidget(label("記錄行程", "section"))
        self.record = Segmented([("off", "關"), ("on", "記錄中")], "off")
        r1.addWidget(self.record)
        self.clear = QPushButton("清除行程")
        self.clear.setToolTip("清掉這條腿已記錄的原始行程（站立姿勢與方向保留）")
        r1.addWidget(self.clear)
        r1.addStretch(1)
        self.save = QPushButton("儲存")
        self.save.setToolTip("寫出 calibration_<腿>_<時間>.json 與 .txt 到操作日誌資料夾；不改 config/motors.json")
        r1.addWidget(self.save)
        al.addLayout(r1)
        for b in (self.capture, self.clear, self.save):
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.reason = label("", "reason", wrap=True)      # why something is disabled, on screen
        al.addWidget(self.reason)
        self.result = label("", "secondary", wrap=True)   # outcome of the last capture / direction / save
        self.result.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        al.addWidget(self.result)
        self.proposal_note = label("", "reason", wrap=True)
        self.proposal_note.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        al.addWidget(self.proposal_note)
        al.addStretch(1)
        row.addWidget(acts, 1)
        lay.addLayout(row)
        tab, tl = card()
        th = QHBoxLayout()
        th.addWidget(label("每顆關節", "eyebrow"))
        th.addWidget(info_tip(
            "p 是原始回授（rad）；q＝站立角度 ＋ 方向 ×（p − 站立 p），角度以度顯示。\n"
            "模擬提案來自 URDF／CAD 碰撞掃描（PROVISIONAL，不是硬體真值）。\n"
            f"有效限位＝模擬提案與實測行程（兩端各內縮 {MARGIN_DEG:g}°）的交集；缺資料時是「--」。\n"
            "方向晶片：實測＝這次在台架上量的；推導・未驗證＝由 10-01 手掃與 URDF 軸推得，還沒量。"))
        th.addStretch(1)
        tl.addLayout(th)
        g = QGridLayout()
        g.setHorizontalSpacing(SP["m"])
        g.setVerticalSpacing(SP["s"])
        for c, text in enumerate(self.HEAD):
            g.addWidget(label(text, "caption"), 0, c)
        g.addWidget(rule(), 1, 0, 1, len(self.HEAD))
        self.rows: dict[str, dict[str, QWidget]] = {}
        for r, kind in enumerate(CALIB_KINDS, start=2):
            cells: dict[str, QWidget] = {"joint": QLabel("")}
            cells["joint"].setFont(theme.app_font(FS["body"], QFont.Weight.DemiBold))
            for key in ("p", "zero", "dir", "p_range", "q_range", "prop", "eff"):
                cells[key] = QLabel("--")
                cells[key].setFont(theme.number_font(FS["caption"] + 1, QFont.Weight.Normal))
                cells[key].setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            cells["flags"] = label("", "reason", wrap=True)
            cells["flags"].setMinimumWidth(120)
            cells["dir_src"] = Chip()
            dir_box = QWidget()
            dl = QHBoxLayout(dir_box)
            dl.setContentsMargins(0, 0, 0, 0)
            dl.setSpacing(SP["xs"])
            dl.addWidget(cells["dir"])
            dl.addWidget(cells["dir_src"])
            dl.addStretch(1)
            cells["measure"] = QPushButton("量方向")
            cells["measure"].setFocusPolicy(Qt.FocusPolicy.NoFocus)
            for c, w in enumerate((cells["joint"], cells["p"], cells["zero"], dir_box, cells["p_range"], cells["q_range"],
                                   cells["prop"], cells["eff"], cells["flags"], cells["measure"])):
                g.addWidget(w, r, c, Qt.AlignmentFlag.AlignVCenter)
            self.rows[kind] = cells
        g.setColumnStretch(8, 1)
        tl.addLayout(g)
        self.saved = label("下一步（在 robot_dog/ 執行；只產生候選檔，不寫 config/motors.json）：", "caption", wrap=True)
        tl.addWidget(self.saved)
        self.hint = QLabel("")
        self.hint.setProperty("role", "mono")
        self.hint.setWordWrap(True)
        self.hint.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.hint.setStyleSheet(f"background: {T['surface_sunken']}; border-radius: 6px; padding: 6px 10px;")
        tl.addWidget(self.hint)
        lay.addWidget(tab)

    def _show_legacy(self, on: bool) -> None:
        if self.legacy_btn.isChecked() != on:
            self.legacy_btn.setChecked(on)   # re-enters through toggled
            return
        self.legacy_btn.setIcon(theme.icon("chevron" if on else "chevron_right", T["text_secondary"]))
        self.legacy.setVisible(on)

    def _build_sweep(self) -> QWidget:
        """Three-capture calibration of one joint (2026-10-14): ＋端, −端 and 零位 each on its own button; then approve, write motors.json."""
        box, bl = card("校準（一次一顆：＋端、−端、零位各自擷取）")
        head = QHBoxLayout()
        head.setSpacing(SP["s"])
        head.addWidget(label("關節", "section"))
        self.sw_joint = QComboBox()
        self.sw_joint.setView(QListView())
        self.sw_joint.setMinimumWidth(200)
        head.addWidget(self.sw_joint)
        head.addStretch(1)
        self.sw_state = Chip()
        head.addWidget(self.sw_state)
        bl.addLayout(head)
        bl.addWidget(label("1. 選關節。　2. 把關節擺到＋端、停住，按「＋端」。　3. 擺到−端、停住，按「−端」。　4. 擺到任意站姿、停住，把 3D 模型拖到和實際的腿一樣，在下面填 3D 顯示的這個關節角度（度），按「零位」。三個都擷取後顯示結果；每一列可以單獨重按覆蓋。　5. 看「舊值 → 新值」，按住 1 秒寫入；寫入後要重啟 driver 才會生效。寫入的是這台電腦上的 config/motors.json，driver 在 IPC 時要先複製過去（見說明書第 7 節）。這一頁不送任何命令；馬達出力時不要用手掃。", "secondary", wrap=True))
        self.sw_now = label("", "caption", wrap=True)
        bl.addWidget(self.sw_now)
        grid = QGridLayout()
        grid.setSpacing(SP["s"])
        self.sw_plus = QPushButton("＋端")
        self.sw_plus.setToolTip("＋端：在 3D 視圖把這個關節角度調大時，模型轉到的那一端（2026-10-08 起的定義）")
        self.sw_minus = QPushButton("−端")
        self.sw_minus.setToolTip("−端：另一端（在 3D 視圖把角度調小時，模型轉到的那一端）")
        self.sw_zero = QPushButton("零位")
        self.sw_zero.setToolTip("零位：關節停在任意站姿；先把 3D 模型拖到和實際的腿一樣，填下面的角度（度）再按")
        self.sw_val = {}
        for row, (key, btn) in enumerate((("plus", self.sw_plus), ("minus", self.sw_minus), ("zero", self.sw_zero))):
            btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            btn.setMinimumWidth(96)
            grid.addWidget(btn, row, 0)
            self.sw_val[key] = label("—　尚未擷取", "caption")
            grid.addWidget(self.sw_val[key], row, 1)
        grid.setColumnStretch(1, 1)
        bl.addLayout(grid)
        inputs = QHBoxLayout()
        inputs.setSpacing(SP["s"])
        self.sw_in1_label = label("零位：3D 模型上這個關節的角度（度）", "section")
        self.sw_in1 = QLineEdit()
        self.sw_in1.setPlaceholderText("度")
        self.sw_in1.setMaximumWidth(110)
        for w in (self.sw_in1_label, self.sw_in1):
            inputs.addWidget(w)
        inputs.addStretch(1)
        bl.addLayout(inputs)
        self.sw_convention = label("", "caption", wrap=True)
        bl.addWidget(self.sw_convention)
        self.sw_reason = label("", "reason", wrap=True)
        bl.addWidget(self.sw_reason)
        self.sw_diff = QLabel("")
        self.sw_diff.setProperty("role", "mono")
        self.sw_diff.setWordWrap(True)
        self.sw_diff.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.sw_diff.setStyleSheet(f"background: {T['surface_sunken']}; border-radius: 6px; padding: 6px 10px;")
        bl.addWidget(self.sw_diff)
        row = QHBoxLayout()
        self.sw_apply = HoldButton("按住 1 秒：核准並寫入")
        self.sw_apply.setToolTip("寫入上面列出的 config/motors.json；寫前自動備份，寫完要重啟 driver")
        self.sw_apply.setMinimumHeight(36)
        self.sw_apply.setMinimumWidth(260)
        row.addWidget(self.sw_apply)
        row.addStretch(1)
        bl.addLayout(row)
        self.sw_done = label("", "secondary", wrap=True)
        self.sw_done.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        bl.addWidget(self.sw_done)
        return box


# ---- main window -----------------------------------------------------------------------------------
class MainWindow(QMainWindow):
    event_signal = Signal(object)

    def __init__(self, source: BaseSource, *, oplog: OpLog | None = None, view_factory=build_views,
                 poses_dir: Path = POSES_DIR, allow_pose_ros: bool = False,
                 calib_proposal: Path = CALIB_PROPOSAL) -> None:
        super().__init__()
        self.setWindowTitle(f"DEXMART 四足 — 操作介面（{source.label}）")
        self.setMinimumSize(1280, 720)
        self.source = source
        self.oplog = oplog or OpLog(source=source.label)
        self.controller = LiveController(source.send_enable, source.send_command, source.send_estop,
                                         self.event_signal.emit)
        # pose mode: its own controller and hold on the same send callbacks; the two modes exclude each other
        self.pose = PoseController(source.send_enable, source.send_command, source.send_estop, self.event_signal.emit,
                                   source_label=source.label, single=self.controller,
                                   allow_ros=allow_pose_ros)
        self.poses_dir = Path(poses_dir)
        self.loaded_pose = None
        # calibration page: one session per leg, kept across page and leg switches; files go to the op-log folder
        # backend / interface are filled from the status on every capture and observation (_calib_stamp)
        self.calib = {leg: CalibrationSession([f"{leg}_{k}" for k in CALIB_KINDS], DERIVED_DIRECTIONS)
                      for leg in CALIB_LEGS}
        self.calib_leg = CALIB_LEGS[0]
        self.calib_recording = False
        self.calib_proposal_path = Path(calib_proposal)
        self.calib_p_max: dict[str, float | None] | None = None
        self.calib_motors_path = mock_source.MOTORS_JSON
        self.calib_proposal: tuple[dict | None, str | None] | None = None   # (document, note); read on page entry
        self.calib_result = ""
        self.calib_notice: str | None = None   # set when a backend/interface change dropped earlier captures
        self.calib_saved: dict[str, Path] = {}
        # three-capture calibration (2026-10-14): one joint, Qt thread only; writes motors.json only after the 1 s approval
        self.sweep_joint: str | None = None
        self.sweep_window: deque[tuple[float, float]] = deque(maxlen=200)   # (status receive time, raw p) of the joint
        self.sweep_caps: dict[str, dict] = {}   # "plus" / "minus" / "zero" -> {"p", "t", "motor_id", "backend", "interface"} (+ "angle_deg", "inputs_deg")
        self.sweep_motor_id: int | None = None  # the motor the captures belong to: the written slot must have this motor_id
        self.sweep_result: SweepResult | None = None
        self.sweep_slots: tuple[dict, dict] | None = None   # (old, proposed) slot of the solved captures
        self.sweep_msg = ""
        self.sweep_done = ""
        self.sweep_config_path = mock_source.MOTORS_JSON
        source.set_ticker(self._tick)
        if source.label == "ROS":
            source.observer = self._observe   # freshness judged on the executor thread, not on Qt
        self.event_signal.connect(self._on_event)
        self.release_wait_s = RELEASE_WAIT_S
        self.close_cap_s = CLOSE_CAP_S            # closing with joints holding: the return to URDF 0 runs at most this long
        self._closing = self._closed = self._finished = False   # _closing: the return runs; _closed: close may go on
        self._close_t0 = 0.0
        self.quit_on_close = False                # set by the signal path: quit the Qt loop once the window is closed
        source.status.connect(self._on_status)
        source.imu.connect(self._on_imu)
        source.imu_data.connect(self._on_imu_data)
        source.diagnostics.connect(self._on_diag)
        self.status: DriverStatus | None = None
        self.imu_view: ImuView | None = None
        self.imu_data: ImuDataView | None = None
        self.imu_times: deque = deque(maxlen=400)        # receive times, for the rate estimate
        self.imu_data_times: deque = deque(maxlen=400)
        self._last_yaw: float | None = None
        self.diag_rows: list = []
        self.intervals = deque(maxlen=200)
        self.stamp_diff: float | None = None
        self.fb_events: dict[str, deque] = {}
        self._prev_age: dict[str, float] = {}
        self.log_rows: deque = deque(maxlen=300)
        self.page = "pose"
        try:
            self.urdf = UrdfModel()
            self.joints = self.urdf.revolute
        except Exception as exc:  # the model file itself is unreadable: no preview ranges, other pages still work
            self.urdf, self.joints = None, []
            self.urdf_error = f"{type(exc).__name__}: {exc}"
        self.target = {j: 0.0 for j in self.joints}
        self.selected: str | None = "FR_calf_joint" if "FR_calf_joint" in self.joints else None
        self.view_error = None
        self.assets = self.target_view = None
        try:
            if self.urdf is None:
                raise RuntimeError(self.urdf_error)
            self.assets, self.target_view = view_factory()
        except Exception as exc:  # VTK import, EGL/GL, meshes: show it verbatim, keep the window
            self.view_error = f"{type(exc).__name__}: {exc}"
        self._target_key = None
        self._build()
        self._shortcuts()
        self.timer = QTimer(self)
        self.timer.setInterval(50)
        self.timer.timeout.connect(self.refresh)
        self.timer.timeout.connect(self._sample_imu)   # curves sample on the 20 Hz timer only, not on every refresh()
        self.timer.start()
        if source.error:
            self.event_signal.emit({"event": "source_error", "success": False, "origin": "GUI",
                                    "message": f"ROS 無法啟動：{source.error}"})
        self.refresh()

    def _tick(self) -> None:
        self.controller.tick()
        self.pose.tick()

    def _observe(self, s: DriverStatus) -> None:
        self.controller.observe(s)
        self.pose.observe(s)

    # ---- layout ------------------------------------------------------------------------------------
    def _build(self) -> None:
        root = QWidget()
        root.setObjectName("root")
        self.setCentralWidget(root)
        outer = QHBoxLayout(root)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)
        self.rail = NavRail()
        self.rail.changed.connect(self.set_page)
        outer.addWidget(self.rail)
        col = QVBoxLayout()
        col.setContentsMargins(0, 0, 0, 0)
        col.setSpacing(0)
        outer.addLayout(col, 1)
        self.top = TopBar()
        self.top.release.clicked.connect(lambda: self.on_esc("回零點（按鈕）"))
        self.top.stop.clicked.connect(self.software_estop)
        col.addWidget(self.top)
        self.live_banner = Banner("warning", "warn", "即時模式：拖移目標窗或按「送出」會送命令，每秒最多 15° 跟上。　Esc 回零點　F12 急停",
                                  "回到預覽")
        self.live_banner.action.clicked.connect(lambda: self.release("回到預覽"))
        self.estop_banner = Banner("danger", "lock", "軟體急停已鎖住（不是實體急停）：driver 拒絕 Enable 與命令。確認安全後才重設。")
        reset = HoldButton("按住 1 秒：重設急停", kind="danger")
        reset.setMinimumSize(190, 34)
        reset.confirmed.connect(self.controller.reset_estop)
        self.estop_banner.set_action(reset)
        self.log_banner = Banner("warning", "warn", "")
        self.pose_strip = PoseStrip(self.source.label, self.pose.caution())
        self.pose_strip.action.clicked.connect(lambda: self.release("結束姿勢模式"))
        self.pose_strip.drop.confirmed.connect(self.drop_torque)
        for b in (self.live_banner, self.pose_strip, self.estop_banner, self.log_banner):
            col.addWidget(b)
            b.hide()
        self.pages = QStackedWidget()
        col.addWidget(self.pages, 1)
        self.reply = ReplyBar(self.source.label)
        col.addWidget(self.reply)
        self.pose_page = self._build_pose()
        self.table_page = TablePage()
        self.diag_page = DiagPage()
        self.diag_page.poll_on.clicked.connect(lambda: self.poll(True))
        self.diag_page.poll_off.clicked.connect(lambda: self.poll(False))
        self.adv_page = AdvancedPage(self.joints)
        self._wire_advanced()
        self.log_page = LogPage()
        self.imu_page = ImuPage()
        self.imu_page.source.set(self.source.label, "neutral")
        self.calib_page = CalibPage()
        self._wire_calib()
        self.page_widgets = {"pose": self.pose_page, "table": self.table_page, "diag": self.diag_page,
                             "calib": self.calib_page, "imu": self.imu_page, "advanced": self.adv_page,
                             "log": self.log_page}
        for w in self.page_widgets.values():
            self.pages.addWidget(w)

    def _build_pose(self) -> QWidget:
        page = QWidget()
        body = QHBoxLayout(page)
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(0)
        stage = QWidget()
        sl = QVBoxLayout(stage)
        sl.setContentsMargins(0, 0, 0, 0)
        sl.setSpacing(0)
        strip = QFrame()
        strip.setProperty("bar", "top")
        tb = QHBoxLayout(strip)
        tb.setContentsMargins(SP["m"], SP["s"], SP["m"], SP["s"])
        tb.setSpacing(SP["s"])
        self.views_seg = Segmented(list(QUICK_VIEWS.items()), "oblique")
        self.views_seg.changed.connect(self.quick_view)
        tb.addWidget(self.views_seg)
        self.reset_btn = QToolButton()
        self.reset_btn.setText("重置")
        self.reset_btn.setIcon(theme.icon("reset", T["text_secondary"]))
        self.reset_btn.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        for k, v in (("seg", True), ("first", True), ("last", True)):
            self.reset_btn.setProperty(k, v)
        self.reset_btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.reset_btn.clicked.connect(self.reset_view_and_target)
        tb.addWidget(self.reset_btn)
        # also the toolbar's spring: Ignored width, so the reason can never widen the toolbar (8 px slack at 1280)
        self.reset_reason = label("", "reason")
        self.reset_reason.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        tb.addWidget(self.reset_reason, 1)
        self.curve_btn = QToolButton()
        self.curve_btn.setCheckable(True)
        self.curve_btn.setText("曲線")
        self.curve_btn.setIcon(theme.icon("poll", T["text_secondary"], T["accent"]))
        self.curve_btn.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        for k, v in (("seg", True), ("first", True), ("last", True)):
            self.curve_btn.setProperty(k, v)
        self.curve_btn.setToolTip("選中關節的位置／速度／力矩與 IMU（10 秒）；留在本頁，即時中也能看")
        tb.addWidget(self.curve_btn)
        self.presets = QToolButton()
        self.presets.setText("目標姿勢")
        self.presets.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
        pm = QMenu(self.presets)
        pm.aboutToShow.connect(self._fill_presets)   # the folder may change while the GUI runs
        self.presets.setMenu(pm)
        self.presets.setToolTip("全部目標＝實際、載入已存姿勢、存目前目標為姿勢：只改預覽或存檔，不送命令")
        tb.addWidget(self.presets)
        self.mode_seg = Segmented([("preview", "預覽"), ("live", "即時"), ("pose", "姿勢")], "preview")
        self.mode_seg.changed.connect(self.mode_clicked)
        tb.addWidget(self.mode_seg)
        sl.addWidget(strip)
        if self.view_error is None:
            tv = self.target_view
            sl.addWidget(tv, 1)
            tv.set_background(T["scene_target_top"], T["scene_target_bottom"])
            tv.jointClicked.connect(self.select)
            tv.cameraChanged.connect(self._camera_moved)
            tv.jointDragged.connect(self._dragged)
            tv.dragFinished.connect(self._drag_done)
        else:
            holder = QWidget()
            hl = QVBoxLayout(holder)
            hl.setContentsMargins(SP["l"], SP["l"], SP["l"], SP["l"])
            self.degraded = DegradedCard(self.view_error)
            hl.addWidget(self.degraded)
            sl.addWidget(holder, 1)
            for w in (self.views_seg,):
                w.hide()   # meaningless without 3D (hidden, not disabled: no palette-derived disabled icons)
        self.curves = CurveDrawer()
        self.curves.hide()
        self.curve_btn.toggled.connect(self.curves.setVisible)
        sl.addWidget(self.curves)
        body.addWidget(stage, 7)
        self.inspector = Inspector(self.joints)
        ins = self.inspector
        ins.combo.currentIndexChanged.connect(lambda i: self.select(ins.combo.itemData(i)))
        ins.slider.targetChanged.connect(lambda v: self.selected and self.set_target(self.selected, v))
        ins.target.edited.connect(self._typed)
        ins.sync.clicked.connect(self.sync_target)
        ins.release_one.clicked.connect(self.zero_selected)
        ins.drop.confirmed.connect(self.drop_torque)
        ins.confirm.confirmed.connect(lambda: self.selected and self.controller.confirm_enable(self.selected))
        ins.confirm_leg.confirmed.connect(lambda: self.selected and self.controller.confirm_enable_leg(self.selected))
        ins.send.clicked.connect(self.send_target)
        self.pose_panel = PosePanel(self.joints, self.pose.source_label, self.pose.allow_ros)
        pp = self.pose_panel
        pp.confirm.confirmed.connect(self.pose.confirm_enable)
        pp.send.clicked.connect(self.send_pose)
        self.panel_stack = QStackedWidget()   # 0: single-joint inspector, 1: pose mode
        for w in (ins, pp):
            scroll = QScrollArea()
            scroll.setWidgetResizable(True)
            scroll.setWidget(w)
            scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
            self.panel_stack.addWidget(scroll)
        panel = QFrame()
        self.side_panel = panel
        panel.setProperty("bar", "inspector")
        pl = QVBoxLayout(panel)
        pl.setContentsMargins(0, 0, 0, 0)
        pl.addWidget(self.panel_stack)
        self._side_width(False)
        body.addWidget(panel, 3)
        return page

    def _wire_advanced(self) -> None:
        a = self.adv_page
        a.combo.currentIndexChanged.connect(lambda _i: self._adv_load_position())
        a.load_pos.clicked.connect(self._adv_load_position)
        a.mode.changed.connect(self.mode_clicked)
        a.confirm.confirmed.connect(lambda: self.controller.confirm_enable(a.combo.currentData()))
        a.send.clicked.connect(self._adv_send)
        idx = a.combo.findData("FR_calf_joint")
        a.combo.setCurrentIndex(max(idx, 0))

    def _wire_calib(self) -> None:
        p = self.calib_page
        p.source.set(self.source.label, "neutral")
        p.leg.changed.connect(self.calib_set_leg)
        p.record.changed.connect(lambda k: self.calib_set_recording(k == "on"))
        p.capture.clicked.connect(self.calib_capture)
        p.clear.clicked.connect(self.calib_clear)
        p.save.clicked.connect(self.calib_save)
        for j in self.joints:
            p.sw_joint.addItem(f"{short(j)}　{joint_zh(j)}", j)
        p.sw_joint.currentIndexChanged.connect(lambda _i: self.sweep_select(p.sw_joint.currentData()))
        p.sw_plus.clicked.connect(lambda _=False: self.sweep_capture("plus"))
        p.sw_minus.clicked.connect(lambda _=False: self.sweep_capture("minus"))
        p.sw_zero.clicked.connect(lambda _=False: self.sweep_capture("zero"))
        p.sw_apply.confirmed.connect(self.sweep_apply)
        self.sweep_joint = p.sw_joint.currentData()
        for kind, cells in p.rows.items():
            cells["measure"].clicked.connect(lambda _=False, k=kind: self.calib_direction(f"{self.calib_leg}_{k}"))

    def _shortcuts(self) -> None:
        self.keys = GlobalKeys(lambda: self.on_esc("回零點（Esc）"), self.software_estop, self)
        QApplication.instance().installEventFilter(self.keys)

    # ---- data in -----------------------------------------------------------------------------------
    def _on_status(self, s: DriverStatus) -> None:
        if self.status is not None:
            self.intervals.append(s.received - self.status.received)
        self.stamp_diff = time.time() - s.stamp
        for joint, mv in s.motors.items():
            age = mv.feedback_age
            prev = self._prev_age.get(joint)
            if age is not None and prev is not None and age < prev:
                self.fb_events.setdefault(joint, deque(maxlen=200)).append(s.received)
            if age is not None:
                self._prev_age[joint] = age
        self.status = s
        if self.source.observer is None:   # the ROS source already fed the controllers on its own thread
            self._observe(s)
        # calibration travel: Qt thread (the page reads the session here too); never while anything may be powered
        if self.calib_recording and self._calib_hazard(s) is None:
            self._calib_stamp(self.calib[self.calib_leg], s)
            self.calib[self.calib_leg].observe(self._calib_views(s))
        if self.sweep_joint:   # three-capture calibration: the recent raw p of the selected joint; nothing is sent
            mv = s.motors.get(self.sweep_joint)
            p = raw_p(mv) if mv is not None and mv.fresh else None
            if p is not None and self._sweep_hazard(s, self.sweep_joint) is None:
                self.sweep_window.append((s.received, p))

    def _on_imu(self, v: ImuView) -> None:
        if not all(math.isfinite(x) for x in v.rpy_deg):
            return   # NaN/inf from any publisher counts as not received: it goes stale, never shown or drawn
        self.imu_view = v
        self.imu_times.append(v.received)

    def _on_imu_data(self, v: ImuDataView) -> None:
        if not all(math.isfinite(x) for x in v.gyro_dps + v.accel):
            return
        self.imu_data = v
        self.imu_data_times.append(v.received)

    def _on_diag(self, rows: list) -> None:
        self.diag_rows = rows

    def _on_event(self, ev: dict) -> None:
        if not self.oplog.write(ev):   # sticky: the operator must see that records went missing
            self.log_failed = getattr(self, "log_failed", 0) + 1
            self.log_banner.setVisible(True)
            self.log_banner.msg.setText(f"操作日誌寫入失敗，累計 {self.log_failed} 筆沒寫入（GUI 照常運作；"
                                        f"重開 GUI 才清除）：{self.oplog.error}")
        self.log_rows.appendleft((time.strftime("%H:%M:%S"), ev))
        if ev["event"] in ("reply", "refused", "estop", "release", "release_unconfirmed", "source_error", "stop",
                           "pose_saved", "calib_saved", "zero") + NOTICE_EVENTS:
            self.reply.show_event(ev)
        if self.page == "log":
            self._refresh_log()

    # ---- state helpers -----------------------------------------------------------------------------
    def now(self) -> float:
        return time.monotonic()

    def mv(self, joint: str | None):
        return self.status.motors.get(joint) if self.status is not None and joint else None

    def fresh_status(self) -> bool:
        # the ROS source feeds the controller on its own thread before the Qt thread stores self.status: both must exist
        return self.status is not None and self.controller.status_fresh()

    def actual(self, joint: str) -> float | None:
        if self.pose.active and (q := self.pose.actual_q(joint)) is not None:
            return q                      # pose mode: calibrated URDF angle for joints that can take part
        if not self.fresh_status():
            return None
        mv = self.mv(joint)
        if mv is None or not mv.fresh:
            return None
        return self.controller.anchors.actual(joint, self.status)

    def preview_range(self, joint: str) -> tuple[float, float]:
        """Slider, target clamp and 3D drag range. A joint the driver calibrated (frame_active: its limits are joint q)
        uses the measured limits; the URDF range is only the fallback (the URDF limits are not the real joint's ground truth)."""
        mv = self.mv(joint)
        if mv is not None and mv.frame_active and mv.min_position is not None and mv.max_position is not None:
            return mv.min_position, mv.max_position
        j = self.urdf.joints[joint]
        return j.lower, j.upper

    def sendable_range(self, joint: str):
        mv = self.mv(joint)
        a = self.controller.anchors.map.get(joint)
        if mv is None or a is None or self.actual(joint) is None:
            return None
        lo, hi = self.preview_range(joint)
        return raw_delta_range(lo, hi, mv.min_position, mv.max_position, *a)

    # ---- actions (preview) ------------------------------------------------------------------------
    def select(self, joint) -> None:
        self.selected = joint
        for c in self.curves.pos, self.curves.vel, self.curves.tau:
            c.clear()
        self.refresh()

    def set_target(self, joint: str, value: float) -> None:
        """Preview only. Never sends (the commit path is _dragged / send_target / confirm)."""
        self.target[joint] = clamp(value, *self.preview_range(joint))
        self.selected = joint
        self.loaded_pose = None           # the operator's own edit: no longer the loaded file
        self.refresh()

    def _typed(self, rad: float) -> None:
        if self.selected:
            self.set_target(self.selected, rad)

    def sync_target(self) -> None:
        j = self.selected
        mv = self.mv(j)
        if not j or mv is None or not mv.fresh or not self.fresh_status() or j in self.controller.held:
            return
        a = self.actual(j)
        if a is None:   # after a gap: re-anchor so that actual := current target (explicit operator action)
            self.controller.realign(j, self.target[j], mv.position)
        else:
            self.target[j] = a
        self.refresh()

    def reset_target(self) -> None:
        self.loaded_pose = None
        for j in self.joints:
            a = self.actual(j)
            self.target[j] = a if a is not None else self.target[j]
        self.refresh()

    def reset_view_and_target(self) -> None:
        """Preview only, never sends: camera back to the oblique view, target = actual where known, else 0 deg.

        Joints without fresh feedback and an anchor go to the URDF zero; the anchor itself is not touched
        (re-aligning stays the explicit 「目標＝實際」 action). Refused while a joint holds or an Enable is pending.
        """
        c = self.controller
        if c.held or c.pending:
            return
        if self.target_view is not None:
            self.quick_view("oblique")
        self.loaded_pose = None
        for j in self.joints:
            a = self.actual(j)
            self.target[j] = 0.0 if a is None else a
        self.refresh()

    # ---- actions (explicit triggers into the commit path) -----------------------------------------
    def _side_width(self, pose: bool) -> None:
        """Trimmed single-joint inspector (2026-10-05): narrower, the 3D view gets the room; pose mode keeps its width."""
        lo, hi = (330, 380) if pose else (300, 330)
        if self.side_panel.minimumWidth() != lo:
            self.side_panel.setMinimumWidth(lo)
            self.side_panel.setMaximumWidth(hi)

    def zero_selected(self) -> None:
        """「這顆回零點」 (the former 「放這顆」): only the selected joint returns to URDF 0; the
        others keep holding. No Disable."""
        if self.selected and (why := self.controller.zero_joint(self.selected)) is not None:
            self.event_signal.emit({"event": "refused", "service": "/motor/enable(false)", "success": False,
                                    "origin": "GUI", "message": why})
        self.refresh()

    def _dragged(self, joint: str, q: float) -> None:
        self.set_target(joint, q)
        if self.controller.live:
            self.controller.commit(joint, self.target[joint])

    def _drag_done(self, joint: str) -> None:
        if self.controller.live:
            self.controller.commit(joint, self.target[joint], final=True)

    def send_target(self) -> None:
        if self.selected:
            self.controller.commit(self.selected, self.target[self.selected], final=True)

    def _adv_send(self) -> None:
        a = self.adv_page
        v = {k: sb.value() for k, sb in a.spins.items()}
        self.controller.commit_raw(a.combo.currentData(), v["position"], v["velocity"], v["kp"], v["kd"], v["torque_ff"])

    def _adv_load_position(self) -> None:
        a = self.adv_page
        mv = self.mv(a.combo.currentData())
        ok = mv is not None and mv.fresh and self.fresh_status()
        a.spins["position"].setEnabled(ok)
        if ok:
            a.spins["position"].setValue(mv.position)
            a.pos_note.setText(f"位置預設＝目前關節座標 q（driver 已套用方向與零點，{num(mv.position, 4)} rad）" if mv.frame_active
                               else f"位置預設＝目前原始 p（{num(mv.position, 4)} rad）")
        else:
            a.pos_note.setText("沒有新鮮回授：位置欄停用，不給預設值（不會用 0.000）。先到診斷頁開安全輪詢。")

    def mode_clicked(self, key: str) -> None:
        if key == "pose":
            if not self.pose.active and self.pose.enter() is None:   # sends nothing; refusals go to the reply bar
                self.loaded_pose = None           # the targets are overwritten below: the loaded file is gone
                for j in self.pose.candidates():   # on entry the target preview = actual, so a send never jumps
                    if (a := self.pose.actual_q(j)) is not None:
                        self.target[j] = a
            self.refresh()
            return
        if key == "live" and self.controller.live:
            self.refresh()   # already live: never reopen the entry dialog over a holding joint
            return
        if key == "preview":
            if self._powering():   # a viewer GUI sends nothing; the banner names the driver's joints
                self.release("結束姿勢模式（預覽）" if self.pose.active else "回到預覽")
            else:
                self.refresh()
            return
        reason = self.controller.why_not_live()
        if reason:
            self.event_signal.emit({"event": "refused", "service": "即時模式", "success": False, "origin": "GUI",
                                    "message": reason})
            self.refresh()
            return
        joint = self.selected if self.page == "pose" else self.adv_page.combo.currentData()
        act = self.actual(joint) if joint else None
        tgt = self.target.get(joint) if joint else None
        mv = self.mv(joint)
        dlg = LiveEntryDialog(joint, "—" if act is None else deg(act), "—" if tgt is None else deg(tgt),
                              "" if act is not None else "這顆目前沒有新鮮回授：出力前先到診斷頁開安全輪詢。", self,
                              calibrated=mv is not None and mv.frame_active)
        if dlg.exec() == QDialog.DialogCode.Accepted:
            self.controller.page = self.page
            if self.controller.enter_live(dlg.gap_mode) is None and dlg.gap_mode == "sync":
                self.reset_target()
        self.refresh()

    def release(self, reason: str) -> None:
        """A normal stop (Esc, the banner and top-bar buttons, page change, leaving live or pose mode): every holding
        joint returns to URDF 0 and keeps holding. Only 「放掉力矩」 sends Disable (besides cancelling an Enable still unanswered). An idle pose
        mode (nothing holding) just ends."""
        self.controller.return_to_zero(reason)
        if self.pose.held:
            self.pose.zero_all(reason)
        elif self.pose.active:
            self.pose.release_all(reason)
        self.refresh()

    def drop_torque(self) -> None:
        """「放掉力矩」 (按住 1 秒): the old release path, Disable for every joint this GUI holds or
        the driver still enables. F12 and the physical E-stop are separate and release at once."""
        self.controller.release_all("放掉力矩（按住 1 秒）")
        self.pose.release_all("放掉力矩（按住 1 秒）")   # no-op (nothing logged) when pose mode is off
        self.refresh()

    def on_esc(self, reason: str) -> None:
        """Esc and the top-bar button: every holding joint returns to URDF 0 and keeps holding, in single and pose mode."""
        if self.pose.active:
            self.pose.stop()
            self.refresh()
        else:
            self.release(reason)

    def software_estop(self) -> None:
        if self.pose.active:
            self.pose.estop()             # E-stop, then a Disable per joint
        else:
            self.controller.estop()
        self.refresh()

    # ---- pose mode ---------------------------------------------------------------------------------
    def send_pose(self) -> None:
        """Explicit trigger: synchronized move of the members to the current target preview."""
        reason = self._pose_file_block()
        if reason:
            self.event_signal.emit({"event": "refused", "service": "/motor/set_command", "success": False,
                                    "origin": "GUI", "message": reason})
        else:
            self.pose.send_pose(dict(self.target))
        self.refresh()

    def _pose_file_block(self) -> str | None:
        lp = self.loaded_pose
        if lp is not None and not lp.urdf_matches:
            return "姿勢檔的 URDF 與目前不同（sha256 不符）：先改目標或載入別的姿勢"
        return None

    def _fill_presets(self) -> None:
        pm = self.presets.menu()
        pm.clear()
        pm.addAction("全部目標＝實際", self.reset_target)
        pm.addSeparator()
        files = list_poses(self.poses_dir)
        if not files:
            pm.addAction("還沒有存過姿勢").setEnabled(False)
        for f in files:
            pm.addAction(f"載入「{f.stem}」（只改預覽）", lambda f=f: self.load_pose_file(f))
        pm.addSeparator()
        pm.addAction("存目前目標為姿勢…", self.save_pose_dialog)

    def load_pose_file(self, path: Path) -> None:
        """Preview only: never sends, never logs (like every other preview edit); a bad file is refused."""
        if self.urdf is None:
            return
        try:
            pose = load_pose(path, self.urdf.path, {j: self.preview_range(j) for j in self.joints})
        except PoseError as exc:
            self.event_signal.emit({"event": "refused", "service": "載入姿勢", "success": False, "origin": "GUI",
                                    "message": f"{Path(path).name}：{exc}"})
            return
        self.target.update(pose.angles)
        self.loaded_pose = pose
        self.refresh()

    def save_pose_dialog(self) -> None:
        if self.urdf is None:
            return
        folder = self.poses_dir
        try:
            folder = folder.resolve().relative_to(Path(__file__).resolve().parents[2])
        except ValueError:
            pass
        SavePoseDialog(self._save_pose, str(folder), self).exec()

    def _save_pose(self, name: str) -> str | None:
        cal = {j: {"direction": mv.direction, "zero_offset": mv.zero_offset}
               for j in self.joints if (mv := self.mv(j)) is not None and mv.calibrated}
        try:
            path = save_pose(name, dict(self.target), self.urdf.path, source=self.source.label, calibration=cal,
                             directory=self.poses_dir)
        except PoseError as exc:
            return str(exc)
        except OSError as exc:
            return f"{type(exc).__name__}: {exc}"
        self.event_signal.emit({"event": "pose_saved", "service": "存姿勢", "success": True, "origin": "GUI",
                                "message": f"已存「{path.stem}」：{path}", "path": str(path)})
        return None

    def poll(self, on: bool) -> None:
        if on and (self.controller.held or self.controller.pending or self.pose.p_cmd or self.pose.pending):
            return
        self.event_signal.emit({"event": "poll", "service": "/motor/safe_feedback_poll", "success": True,
                                "origin": "GUI", "message": "開始安全輪詢" if on else "停止安全輪詢"})

        def done(ok: bool, message: str) -> None:
            self.event_signal.emit({"event": "reply", "service": "/motor/safe_feedback_poll", "success": ok,
                                    "origin": "driver", "message": message})

        if not self.source.send_poll(on, done):
            self.event_signal.emit({"event": "reply", "service": "/motor/safe_feedback_poll", "success": False,
                                    "origin": "GUI", "message": "service 不可用"})

    def set_page(self, key: str) -> None:
        if key == self.page:
            return
        c = self.controller
        if c.live or c.held or c.pending or c.enabled or self.pose.active:
            self.release(f"換頁（{self.page} → {key}）")
        self.page = key
        c.page = key
        self.rail.reveal(key)
        self.rail.buttons[key].setChecked(True)
        self.pages.setCurrentWidget(self.page_widgets[key])
        self.top.title.setText({"pose": "關節控制", "table": "關節總表", "diag": "時序與匯流排診斷",
                                "imu": "IMU：姿態與慣性量測", "advanced": "進階：Raw MIT", "log": "操作日誌",
                                "calib": "校準：三點擷取（方向・零點・限位）"}[key])
        if key == "pose":
            c.new_page_entry()
            self.target = {j: 0.0 for j in self.joints}   # page entry: target = actual (anchor q=0 <-> p)
            self.loaded_pose = None
        if key == "advanced":
            self._adv_load_position()
        if key == "log":
            self._refresh_log()
        if key == "calib":
            self.calib_p_max = None
            self.calib_proposal = None   # re-read lazily: the proposal file may have been (re)generated meanwhile
        self.refresh()

    # ---- 3D camera ---------------------------------------------------------------------------------
    def quick_view(self, name: str) -> None:
        if self.target_view is None:
            return
        self.views_seg.buttons[name].setChecked(True)
        self.target_view.set_quick_view(name)

    def _camera_moved(self) -> None:
        if self.target_view._preset is None:   # the toolbar must not keep claiming 「斜前方」 after an orbit/pan/zoom
            g = self.views_seg.group
            g.setExclusive(False)
            for b in self.views_seg.buttons.values():
                b.setChecked(False)
            g.setExclusive(True)

    # ---- refresh (20 Hz, coalesced) ----------------------------------------------------------------
    def refresh(self) -> None:
        self.controller.gui_heartbeat = self.controller.clock()   # if this stops, the 20 Hz tick freezes the holds (no Disable)
        self.pose.gui_heartbeat = self.pose.clock()
        now = self.now()
        self._refresh_top(now)
        if self.page == "pose":
            self._refresh_pose(now)
        elif self.page == "table":
            self._refresh_table(now)
        elif self.page == "diag":
            self._refresh_diag(now)
        elif self.page == "advanced":
            self._refresh_advanced(now)
        elif self.page == "imu":
            self._refresh_imu(now)
        elif self.page == "calib":
            self._refresh_calib(now)
        self._close_step()

    def _imu_fresh(self, now: float) -> bool:
        return self.imu_view is not None and now - self.imu_view.received <= IMU_STALE_S

    def _imu_data_fresh(self, now: float) -> bool:
        return self.imu_data is not None and now - self.imu_data.received <= IMU_STALE_S

    def _sample_imu(self) -> None:
        now, p = self.now(), self.imu_page
        e = self.imu_view.rpy_deg if self._imu_fresh(now) else None
        d = self.imu_data if self._imu_data_fresh(now) else None
        if e is not None and self._last_yaw is not None and abs(e[2] - self._last_yaw) > 180.0:
            p.yaw.add(now, {"yaw": None})   # wrapped through +-180: break the line, no vertical jump
        self._last_yaw = None if e is None else e[2]
        p.att.add(now, {"roll": e and e[0], "pitch": e and e[1]})
        p.yaw.add(now, {"yaw": e and e[2]})
        p.gyro.add(now, dict(zip("xyz", d.gyro_dps)) if d else {})
        p.accel.add(now, dict(zip("xyz", d.accel)) if d else {})
        if self.page == "imu":
            for c in (p.att, p.yaw, p.gyro, p.accel):
                c.update()

    def _refresh_top(self, now: float) -> None:
        top, s, c = self.top, self.status, self.controller
        fresh = self.fresh_status()
        mock = self.source.label == "MOCK"
        conn_ok = fresh and not self.source.error
        if self.source.error:
            top.conn.set("ROS 無法啟動", "danger", "plug")
            top.conn.setToolTip(self.source.error)
        elif not fresh:
            age = "無" if s is None else f"{s.age(now):.1f} 秒"
            top.conn.set(f"離線・無 /motor_status {age}", "stale", "plug")
        else:
            iface = f"・{s.interface}" if s.interface else ""
            top.conn.set(f"{'模擬 driver（MOCK）' if mock else 'ROS'}・backend {s.backend}{iface}", "neutral", "plug")
        tx_ok = fresh and s.tx_policy in NON_MOVING     # unknown is abnormal, never folded into 「正常」
        estop_ok = fresh and not s.estop
        imu_ok = self._imu_fresh(now)
        if fresh:
            top.tx.set(f"TX {s.tx_policy}", "neutral" if tx_ok else "warning", None if tx_ok else "warn")
            top.estop.set("急停已鎖住" if s.estop else "急停未鎖", "danger" if s.estop else "neutral",
                          "lock" if s.estop else None)
        else:
            top.tx.set("TX 未知", "stale")
            top.estop.set("急停狀態未知", "stale")
        pz = self.pose
        if pz.active:
            top.mode.set("姿勢・移動中" if pz.moving else "姿勢・已停住" if pz.stopped else
                         f"姿勢・出力 {len(pz.held)} 顆" if pz.held else "姿勢模式", "warning", "warn")
        elif c.held:
            top.mode.set(f"出力中 {'、'.join(slot_joint(j) for j in c.held)}", "warning", "warn")
        elif c.live:
            top.mode.set("即時", "warning", "warn")
        else:
            top.mode.set("預覽", "neutral")
        if imu_ok:
            top.imu.set("IMU 正常", "neutral", "imu")
        else:
            age = "從未收到" if self.imu_view is None else f"{now - self.imu_view.received:.1f} 秒"
            top.imu.set(f"IMU 無資料 {age}", "stale", "imu")
        ok = {top.conn: conn_ok, top.tx: tx_ok, top.estop: estop_ok, top.imu: imu_ok}
        for chip, good in ok.items():
            chip.setVisible(not good)                   # an abnormal item always has its own chip
        all_ok = all(ok.values())
        if any(ok.values()):   # the normal items fold into one quiet chip; MOCK / backend stays on screen
            where = "MOCK" if mock else (f"backend {s.backend}" if fresh else "ROS")
            top.system.set(f"{'系統正常' if all_ok else '其餘正常'}・{where}", "neutral", "check" if all_ok else None)
            top.system.setToolTip("\n".join(f"{chip._text}" for chip, good in ok.items() if good))
        top.system.setVisible(any(ok.values()))
        # the driver enables these, this GUI does not hold them (e.g. after a restart); pose mode holds its own joints
        only = () if self.pose.active else c.driver_only_enabled
        unconfirmed = c.release_unconfirmed   # a Disable not confirmed for 1 s: the driver may still power the joint
        closing = self._closing and not self._closed
        left = c.zero_left() + self.pose.zero_left()          # joints still on their way to URDF 0
        lost = c.feedback_lost or self.pose.feedback_lost     # held joints whose own feedback is missing
        held_zero = self.pose.zeroing or any(c.joint(j).zeroing for j in c.held)
        self.live_banner.setVisible(c.live or bool(only) or self.pose.link_lost or bool(unconfirmed) or closing
                                    or bool(lost) or bool(left) or held_zero)
        if c.link_lost:   # the goals froze at the last commanded position: the target shown follows them (2026-10-14)
            for j in c.held:
                a, h = c.anchors.map.get(j), c.joint(j)
                if a is not None and h is not None:
                    self.target[j] = a[0] + (h.goal - a[1])
        if closing:   # closing waits for the return to URDF 0; a countdown instead of a dialog
            secs = max(0, math.ceil(self.close_cap_s - (time.monotonic() - self._close_t0)))
            self.live_banner.msg.setText(f"關閉中：回零點中（{'、'.join(slot_joint(j) for j in left) or '無'}），最多再等 {secs} 秒，"
                                         "然後關窗、不送放掉（driver 保持原位）。F12＝放力")
        elif unconfirmed:
            self.live_banner.msg.setText(f"放掉尚未確認：{'、'.join(slot_joint(j) for j in unconfirmed)}。"
                                         "driver 可能仍在出力，用實體急停")
        elif lost:
            # the driver drops the lost joint itself; its next refused /motor/set_command normally releases every hold
            # (LiveController._hold_stopped / PoseController._hold_stopped)
            self.live_banner.msg.setText(f"回授中斷：{'、'.join(slot_joint(j) for j in lost)}。GUI 沒有送放掉，其他關節保持原位；"
                                         "回授中斷的關節會被 driver 放掉力矩（承重的腿會掉；停止命令送不到驅動器時是否仍出力 UNKNOWN，用實體急停）。"
                                         "driver 拒絕這顆的下一個命令後，GUI 通常會對所有出力中的關節送放掉（其他承重的腿也會掉）。"
                                         "放掉力矩請按住 1 秒「放掉力矩」")
        elif self.pose.link_lost:   # /motor_status stale: targets stop, the driver holds, the GUI sends no Disable
            self.live_banner.msg.setText("連線中斷：driver 保持原位，沒有送放掉。連線恢復後自動回零點；"
                                         "F12＝放力（送 Disable，連線中斷時可能送不到）。筆電連不上時用實體急停")
        elif c.link_lost:
            self.live_banner.msg.setText("連線中斷：driver 保持原位，沒有送放掉。連線恢復後自動回零點（driver 重啟過時改為放掉力矩）；"
                                         "筆電連不上時用實體急停")
        elif only:
            self.live_banner.msg.setText(f"driver 仍在出力但這個 GUI 沒有在控制：{'、'.join(slot_joint(j) for j in only)}。"
                                         "按住 1 秒「放掉力矩」送放掉；送不到時用實體急停")
        elif left:
            self.live_banner.msg.setText("回零點中：每顆每秒最多 10°，到 URDF 0 後保持。新目標會取代回零點。"
                                         "放掉力矩請按住 1 秒「放掉力矩」")
        elif held_zero and not c.live:
            self.live_banner.msg.setText("保持在 URDF 0（未進即時）：不送命令。要送新目標先按住 1 秒進入即時；"
                                         "放掉力矩請按住 1 秒「放掉力矩」")
        else:
            self.live_banner.msg.setText(
                ("即時模式：按「送出並保持」會送 Raw MIT 命令，位置每秒最多 15° 跟上。" if self.page == "advanced" else
                 "即時模式：拖移目標窗或按「送出目標」會送命令，每秒最多 15° 跟上。") + "　Esc 回零點　F12 急停")
        self.estop_banner.setVisible(fresh and s.estop)
        self.pose_strip.setVisible(pz.active)
        rel = top.release
        rel.setText("回零點　Esc")
        rel.setToolTip("姿勢模式：Esc＝每顆回到 URDF 0（每秒最多 10°）後保持，不送放掉。放掉力矩：按住 1 秒「放掉力矩」，或 F12。"
                       if pz.active else
                       "每顆出力中的關節回到 URDF 0（每秒最多 10°）後保持，不送放掉；回到預覽。"
                       "放掉力矩（送 Disable、承重的腿會掉）：按住 1 秒「放掉力矩」。")
        live_btn = self.mode_seg.buttons["live"], self.adv_page.mode.buttons["live"]
        self.mode_seg.buttons["pose" if pz.active else "live" if c.live else "preview"].setChecked(True)
        self.adv_page.mode.buttons["live" if c.live else "preview"].setChecked(True)
        why = c.why_not_live()
        for b in live_btn:
            b.setEnabled(c.live or why is None)
            b.setToolTip(f"不能進入即時：{why}" if why and not c.live else "進入即時模式（要按住 1 秒確認）")
        why_pose = pz.why_not_enter()
        pb = self.mode_seg.buttons["pose"]
        pb.setEnabled(pz.active or why_pose is None)
        pb.setToolTip(f"不能進入姿勢模式：{why_pose}" if why_pose and not pz.active else
                      "姿勢模式：已標定的關節一起同步移到目標姿勢（進入時不送命令）")

    def _refresh_pose(self, now: float) -> None:
        c = self.controller
        busy = c.held or c.pending
        why = (f"出力中（{'、'.join(slot_joint(j) for j in c.held)}）：按住 1 秒「放掉力矩」後才能重設" if c.held else
               f"等待 driver 回覆 {slot_joint(c.pending)} 的 Enable" if c.pending else "")
        self.reset_btn.setEnabled(not busy)
        # short visible reason (the toolbar has no room at 1280 px); the tooltip and the top chip carry the rest.
        # 「目標姿勢」 is a preview action like reset: hidden while busy, which also frees the room for the reason.
        self.reset_reason.setText("先按住 1 秒「放掉力矩」" if c.held else "等待 Enable 回覆" if c.pending else "")
        self.reset_reason.setToolTip(why)
        self.presets.setVisible(not busy)
        if busy:
            self.presets.menu().hide()   # opened while still idle: close it too
        self.reset_btn.setToolTip(why if busy else
                                  "視角回到斜前方；目標預覽回到實際姿勢（沒有回授的關節回到模型零位 0°）。只改預覽，不送命令。")
        self.panel_stack.setCurrentIndex(1 if self.pose.active else 0)
        self._side_width(self.pose.active)
        s = self.status
        fresh = self.fresh_status()
        joints = self.joints
        unknown = {j for j in joints if self.mv(j) is None or self.mv(j).motor_id is None}
        actual = {j: a for j in joints if (a := self.actual(j)) is not None}
        unaligned = [j for j in joints if fresh and self.mv(j) is not None and self.mv(j).fresh and j not in actual]
        stale = {}
        for j in joints:
            mv = self.mv(j)
            if j in unknown:
                continue
            if not fresh:
                stale[j] = s.age(now) if s else 0.0
            elif not mv.fresh:
                stale[j] = mv.feedback_age if mv.feedback_age is not None else s.age(now)
        if self.target_view is not None:
            self._update_views(now, actual, stale, unknown, unaligned)
        if self.pose.active:
            self._update_pose_panel()
        else:
            self._update_inspector(now, actual, stale)
        if self.curves.isVisible():
            self._update_curves(now)

    def _update_views(self, now, actual, stale, unknown, unaligned) -> None:
        tv, c, s = self.target_view, self.controller, self.status
        fresh = self.fresh_status()
        tilt = triad = None
        if self._imu_fresh(now):   # PROVISIONAL: HI14 mounting assumed REP-103 (unverified)
            roll, pitch = (round(v * 2) / 2 for v in self.imu_view.rpy_deg[:2])   # 0.5 deg steps: fewer renders
            tilt = (roll, pitch)
            rot = axis_angle(np.array([1.0, 0, 0]), math.radians(pitch)) @ \
                axis_angle(np.array([0, -1.0, 0]), math.radians(roll))
            triad = rot[:3, :3] @ ROBOT_AXES   # IMU roll/pitch only; yaw never rotates it
        no_motor = [short(j) for j in self.joints if self.mv(j) is not None and self.mv(j).motor_id is None]
        no_slot = [short(j) for j in self.joints if self.mv(j) is None]
        notes = []
        if fresh:   # stale and re-align stay explicit; the static "no motor / no slot" facts fold into one line
            notes += [(f"{short(j)} 無資料 {sec:.1f} 秒", "stale") for j, sec in sorted(stale.items())]
            if unaligned:
                notes.append((f"需重新對齊：{'、'.join(short(j) for j in unaligned)}（按「目標＝實際」）", "caution"))
            if no_motor or no_slot:
                notes.append((f"{len(no_motor) + len(no_slot)} 個關節無馬達／無 slot", "neutral",
                              "\n".join(([f"無馬達：{'、'.join(no_motor)}"] if no_motor else []) +
                                        ([f"無 slot：{'、'.join(no_slot)}"] if no_slot else []) +
                                        ["這些關節沒有回授，模型畫成淡灰；目標窗仍可拖（預覽），由 driver 決定接受或拒絕。"])))
        offline = "" if fresh else (f"離線：沒有 /motor_status {s.age(now):.1f} 秒，實際姿勢未知" if s
                                    else "離線：還沒收到 /motor_status，實際姿勢未知")
        corner = (f"Roll {num(tilt[0], 1)}°　Pitch {num(tilt[1], 1)}°", "neutral") if tilt else (
            "IMU 無資料・機身回正", "stale")
        imu_tip = ("IMU 姿態（/imu/euler）。軸向 PROVISIONAL：HI14 安裝方向未驗證，假設 REP-103（x 前、y 左、z 上）。"
                   "yaw 不轉模型。")
        at_limit = set()
        sel = self.selected
        if sel:
            lo, hi = self.preview_range(sel)
            if abs(self.target[sel] - lo) < 1e-6 or abs(self.target[sel] - hi) < 1e-6:
                at_limit.add(sel)
        pz = self.pose
        if pz.active:
            badges = [(f"姿勢・出力 {len(pz.held)} 顆・拖移只改預覽" if pz.held else "姿勢模式・拖移只改預覽", "warning",
                       "姿勢模式只有右側「送出姿勢」會送命令；拖移、載入、重置都只改預覽。")]
            cal_note = "（MOCK 標定是虛構值）" if self.source.label == "MOCK" else ""
            badges.append((f"標定 {self.source.label}・暫定姿態", "caution",
                           f"參與的關節：URDF 角＝標定後的回授{cal_note}。\n"
                           "其他關節：原始座標＋拖曳變化量。暫定姿態 PROVISIONAL：對應與機身姿態都未驗證。"))
        else:
            badges = ([(f"出力中 {'、'.join(slot_joint(j) for j in c.held)}・拖移會送命令", "warning")] if c.held else
                      [("即時・尚未出力", "warning", "拖移前先在右側按住 1 秒確認，讓一顆出力。")] if c.live else
                      [("預覽・不送命令", "neutral")])
            if self.mv(sel) is not None and self.mv(sel).frame_active:   # the selected joint: driver already applied q
                badges.append(("關節座標 q・暫定姿態", "caution",
                               "關節座標 q（driver 已套用方向與零點）：關節角＝driver 回報的 q。\n"
                               "暫定姿態 PROVISIONAL：對應與機身姿態都未驗證。"))
            else:
                badges.append(("原始座標未標定・暫定姿態", "caution",
                               "原始座標，未標定：關節角＝原始回授 p（direction／zero_offset 未套用，方向可能相反）。\n"
                               "暫定姿態 PROVISIONAL：對應與機身姿態都未驗證。"))
        lp = self.loaded_pose
        if lp is not None and not lp.urdf_matches:
            notes.append(("姿勢檔的 URDF 與目前不同（sha256）", "caution"))
        subtitle = f"已載入「{lp.name}」（只改預覽）" if lp is not None else "拖移關節（實際角度在右側面板與曲線）"
        key = (tuple(round(v, 5) for v in self.target.values()), sel, tuple(at_limit), c.live, c.held, tuple(pz.held),
               subtitle,
               tuple(badges),
               tuple(sorted(dict(c.rejected).items())), tilt,   # dict(): atomic copy, replies mutate it elsewhere
               tuple(sorted((j, round(v, 1)) for j, v in stale.items())), tuple(sorted(unknown)),
               tuple(sorted(unaligned)), tuple(notes), offline, corner)
        if key != self._target_key:
            self._target_key = key
            tv.title = "目標"
            tv.subtitle = subtitle
            tv.badges = badges
            tv.notes = list(reversed(notes))
            tv.offline_text = offline   # no /motor_status: the whole model fades, as the actual view did
            tv.corner_text, tv.corner_kind = corner
            tv.corner_tip = imu_tip
            tv.triad_caption = "暫定"
            tv.frame_kind = "warning" if c.live or pz.active else None
            tv.rejected = dict(c.rejected)
            tv.limits = {j: self.preview_range(j) for j in self.joints}
            tv.triad = triad   # IMU attitude, hidden while stale; the body stays level (target = joint angles only)
            tv.set_state(selected=sel, at_limit=at_limit, stale=stale, unknown=unknown | set(unaligned),
                         held=set(c.held) | set(pz.held))
            tv.set_pose(self.target)

    def _update_inspector(self, now, actual, stale) -> None:
        ins, c, sel = self.inspector, self.controller, self.selected
        ins.combo.blockSignals(True)
        ins.combo.setCurrentIndex(max(0, ins.combo.findData(sel)))
        ins.combo.blockSignals(False)
        ins.empty.setVisible(sel is None)
        ins.body.setVisible(sel is not None)
        hj = c.joint(sel)
        held = hj is not None
        gate = self.pose.why_unavailable() or self.pose.caution()
        released = f"上次姿勢模式放力：{self.pose.last_release}" if self.pose.last_release and not self.pose.active else None
        note = "\n".join(x for x in (gate, released) if x)
        ins.pose_note.setText(note)
        ins.pose_note.setVisible(bool(note))
        if sel is None:
            return
        mv = self.mv(sel)
        # single mode never applies a calibration (MOCK has one); a driver frame_active status is already joint q
        ins.calib.setVisible(mv is not None and not mv.frame_active)
        ok = mv is not None and mv.fresh and self.fresh_status()
        a = actual.get(sel)
        if mv is None or mv.motor_id is None:
            ins.actual.set(None, "無回授")
        elif sel in stale:
            ins.actual.set(None, f"無資料 {stale[sel]:.1f} 秒", stale=True)
        elif a is None:
            ins.actual.set(None, "需重新對齊：按「目標＝實際」", stale=True)
        else:
            ins.actual.set(a, "")
        tgt = self.target[sel]
        ins.target.set(tgt, "")
        ins.target.caption.setText("目標（送出中）" if held else "目標（預覽）")
        lo, hi = self.preview_range(sel)
        band = self.sendable_range(sel)
        ins.slider.configure(lo, hi, band, a, tgt, abs(tgt - lo) < 1e-6 or abs(tgt - hi) < 1e-6)
        src = "實測限位" if mv is not None and mv.frame_active and mv.min_position is not None else "URDF，未標定"
        ins.range_info.setToolTip(f"灰軌＝範圍 {deg(lo)} ～ {deg(hi)}（{src}）" +
                                  (f"\n藍帶＝可送範圍 {deg(band[0])} ～ {deg(band[1])}（driver 原始限位換算）" if band
                                   else "\n沒有可送範圍（沒有新鮮回授或錨點）") + "\n▲＝實際　●＝目標（拖動或用 ←／→）")
        ins.sync.setEnabled(mv is not None and mv.fresh and self.fresh_status() and not held)
        ins.sync_note.setText("出力中：按住 1 秒「放掉力矩」後才能改錨點" if held else "")
        ins.sync.setToolTip("出力中不能改錨點：先按住 1 秒「放掉力矩」" if held else
                            "只改預覽：把目標設成目前實際角度；回授中斷過時改為重新對齊")
        err = ok and (mv.fault or mv.error_code not in (None, 0))   # 0 = "Normal" (motor_model.ERROR_DISPLAY_NAMES)
        ins.error.setVisible(bool(err))
        ins.error.setText(f"錯誤碼 {mv.error_code}（{mv.error_text}）{'・fault' if mv.fault else ''}" if err else "")
        # live output
        reason = c.why_not(sel) or (None if held else c.range_reason(sel))
        leg = c.leg_joints(sel)
        leg_held = bool(leg) and all(j in c.held for j in leg)
        leg_reason = c.why_not_leg(sel) if c.live and not leg_held else None
        if held:
            ins.out_state.set("已暫停重送（driver 保持最後位置）" if hj.paused else "出力中・20 Hz 保持", "warning", "warn")
        elif c.pending == sel:
            ins.out_state.set("等待 driver 回覆…", "neutral")
        elif sel in c.rejected:
            ins.out_state.set("被拒・只預覽", "danger", "cross")
        elif c.live:
            ins.out_state.set("未出力", "neutral")
        else:
            ins.out_state.set("預覽", "neutral")
        ins.confirm.setVisible(c.live and not held)
        ins.confirm.setText(f"按住 1 秒：讓 {short(sel)} 出力")
        ins.confirm.setEnabled(reason is None and not held)
        ins.confirm_leg.setVisible(c.live and bool(leg) and not leg_held)
        ins.confirm_leg.setEnabled(leg_reason is None)
        ins.confirm_leg.setToolTip(f"不能整腿出力：{leg_reason}" if leg_reason else
                                   "依序 Enable：" + "→".join(short(j) for j in leg))
        ins.send.setVisible(c.live)
        ins.send.setEnabled(held and reason is None)
        ins.release_one.setVisible(held)
        # only what the operator must act on now; the how-to text lives behind the 出力 (i)
        if not c.live:
            w = c.why_not_live()
            text = f"不能進入即時：{w}" if w else ""
        elif reason:
            text = reason
        elif leg_reason and leg:
            text = f"整腿出力：{leg_reason}"
        elif (msg := c.rejected.get(sel)) is not None and not held:
            text = f"上次被拒（driver 原文）：{msg}"
        else:
            text = ""
        ins.reason.setText(text)
        ins.reason.setVisible(bool(text))
        flags = []
        if hj and hj.ramping:
            flags.append("限速中（≤ 15°/s）")
        if hj and hj.at_range_edge:
            flags.append("目標已夾到 driver 原始限位")
        ins.flags.setText("　".join(flags))
        ins.flags.setVisible(bool(flags))

    def _update_pose_panel(self) -> None:
        pp, pz = self.pose_panel, self.pose
        with pz._lock:   # replies and _clear run on the ROS executor thread: read one consistent copy
            p_cmd, pending, rejected, at_edge = dict(pz.p_cmd), set(pz.pending), dict(pz.rejected), set(pz.at_edge)
        lp = self.loaded_pose
        pp.pose_name.setText(f"目標：「{lp.name}」" if lp else "目標：未存的預覽")
        pp.pose_name.setToolTip(f"{lp.path}（{lp.created}）：只載入預覽，沒有送出" if lp else
                                "拖移、載入、重置都只改預覽")
        notes = []
        if lp is not None:
            if not lp.urdf_matches:
                notes.append("姿勢檔的 URDF 與目前不同（sha256 不符），角度可能對不上：改過目標或載入別的姿勢前不能送出")
            if lp.clamped:
                notes.append(f"超出模型範圍，已夾住：{'、'.join(short(j) for j in lp.clamped)}")
            if lp.unknown:
                notes.append(f"檔案裡模型沒有的關節（忽略）：{'、'.join(lp.unknown)}")
            if lp.missing:
                notes.append(f"檔案缺 {len(lp.missing)} 個關節，保留目前預覽：{'、'.join(short(j) for j in lp.missing)}")
        pp.file_note.setText("\n".join(notes))
        pp.file_note.setVisible(bool(notes))
        if pending:
            pp.state.set(f"等待 Enable 回覆 {len(pending)} 顆", "neutral")
        elif pz.moving:
            pp.state.set(f"移動中 {pz.s * pz.duration:.1f}／{pz.duration:.1f} 秒", "warning", "warn")
        elif pz.stopped:
            pp.state.set("已停住・保持中", "warning", "warn")
        elif pz.held:
            pp.state.set("出力中・20 Hz 保持", "warning", "warn")
        else:
            pp.state.set("未出力", "neutral")
        members = pz.members or tuple(pz.candidates())
        fresh = self.fresh_status()
        for j, (_name, st, act, tgt) in pp.rows.items():
            mv = self.mv(j)
            why = why_not_member(mv)
            if j in p_cmd:
                text, tok = ("已停住" if pz.stopped else "移動中" if pz.moving else "出力中"), "warning_text"
            elif j in pending:
                text, tok = "等待 Enable", "text_secondary"
            elif j in rejected:
                text, tok = "被拒", "danger_text"
            elif why is None and j in members:
                text, tok = ("參與", "accent") if fresh and mv.fresh else ("參與・無回授", "caution_text")
            else:
                text, tok = f"只預覽・{why or '名單已凍結'}", "text_tertiary"
            paint_label(st, text, tok)
            st.setToolTip(rejected.get(j, ""))
            a = pz.actual_q(j)
            paint_label(act, "—" if a is None else deg(a), "text" if a is not None else "stale")
            edge = j in at_edge
            paint_label(tgt, deg(self.target[j]) + ("＊" if edge else ""),
                        "warning_text" if edge else "text" if j in members else "text_tertiary")
        pp.count.setText(f"參與 {len(members)}／{len(pp.rows)}")
        names = "、".join(slot_joint(j) for j in members)
        if pz.held:
            pp.names.setText(f"出力中：{names}")
        else:
            pp.names.setText(f"會送 /motor/enable：{names}" if members else "沒有可出力的關節")
        pp.confirm.setVisible(not pz.held)
        pp.confirm.setText(f"按住 1 秒：讓 {len(members)} 顆出力" if members else "按住 1 秒：讓參與的關節出力")
        confirm_why = pz.why_not_confirm()
        pp.confirm.setEnabled(confirm_why is None)
        file_block = self._pose_file_block()
        send_why = file_block or pz.why_not_send()
        pp.send.setEnabled(send_why is None)
        flags = []
        if at_edge:
            flags.append(f"＊目標已夾到 driver 原始限位：{'、'.join(short(j) for j in sorted(at_edge))}")
        if not pz.held:
            text = confirm_why or "按住上方按鈕讓關節出力後，才能送出姿勢"
        elif send_why and not file_block:   # the file note above already says why
            text = send_why
        elif (msg := next(iter(rejected.values()), None)) is not None:
            text = f"被拒（driver 原文）：{msg}"
        else:
            text = ""
        pp.reason.setText("\n".join(([text] if text else []) + flags))
        pp.reason.setVisible(bool(text or flags))

    def _update_curves(self, now: float) -> None:
        c, sel, d = self.controller, self.selected, self.curves
        mv = self.mv(sel)
        ok = mv is not None and mv.fresh and self.fresh_status()
        hj = c.joint(sel)
        f = hj.last_fields if hj else None
        tgt = self.controller.anchors.raw(sel, self.target[sel]) if sel else None
        d.pos.title = "位置 關節 q" if mv is not None and mv.frame_active else "位置 原始 p"
        d.pos.add(now, {"actual": mv.position if ok else None, "command": f["position"] if f else None,
                        "target": tgt})
        d.vel.add(now, {"actual": mv.velocity if ok else None, "command": f["velocity"] if f else None})
        d.tau.add(now, {"actual": mv.torque if ok else None})
        imu = self.imu_view.rpy_deg if self._imu_fresh(now) else (None, None)
        d.imu.add(now, {"roll": imu[0], "pitch": imu[1]})
        for chart in (d.pos, d.vel, d.tau):
            chart.title = chart.title.split("・")[0] + (f"・{short(sel)}" if sel else "")
            chart.note = "" if ok else "無資料"
        d.imu.note = "" if imu[0] is not None else "IMU 無資料"
        for chart in (d.pos, d.vel, d.tau, d.imu):
            chart.update()

    def _refresh_table(self, now: float) -> None:
        t, s = self.table_page.table, self.status
        fresh = self.fresh_status()
        rows = sorted(s.motors.values(), key=lambda m: m.slot_index) + list(s.detected) if s else []
        t.setRowCount(len(rows))
        self.table_page.note.setText("" if fresh else (f"　離線：沒有 /motor_status {s.age(now):.1f} 秒，數值不顯示" if s
                                                       else "　還沒收到 /motor_status"))
        for r, m in enumerate(rows):
            ok = fresh and m.fresh
            staged = (f"{MODE_NAMES.get(m.mode, m.mode)} p {num(m.target_position)} Kp {m.target_kp:g} Kd {m.target_kd:g}"
                      if m.mode != DISABLED_MODE and fresh else "—")
            set_row(t, r, [
                m.joint_name if m.slot_index else f"偵測到 ID {m.motor_id}（未指派）",
                str(m.slot_index or "—"), "—" if m.motor_id is None else str(m.motor_id),
                m.state if fresh else "未知（離線）",
                "—" if m.feedback_age is None or not fresh else f"{m.feedback_age * 1000:.0f} ms",
                num(m.position) if ok else "—", num(m.velocity) if ok else "—", num(m.torque) if ok else "—",
                str(m.mos_temp_raw) if ok else "—", str(m.motor_temp_raw) if ok else "—",
                f"{m.error_code} {m.error_text}" if ok else "—",
                ("是" if m.requested_enable else "否") if fresh else "—", staged], stale=not ok)

    def _refresh_diag(self, now: float) -> None:
        p, s, c = self.diag_page, self.status, self.controller
        fresh = self.fresh_status()
        vals = {}
        if s and fresh:
            k = s.counters
            vals = {"backend": s.backend, "介面": s.interface or "（無）", "TX policy": s.tx_policy,
                    "TX 授權": "是" if s.tx_authorized else "否", "operstate": s.operstate, "CAN 狀態": s.bus_state,
                    "bitrate": "未知" if s.bitrate is None else str(s.bitrate),
                    "RX／TX 頻率": f"{s.rx_rate:.1f}／{s.tx_rate:.1f} Hz", "RX／TX 總數": f"{s.rx_total}／{s.tx_total}",
                    "bus_error_count": str(k.get("bus_error_count")),
                    "RX／TX 錯誤": f"{k.get('rx_errors')}／{k.get('tx_errors')}",
                    "RX／TX 丟棄": f"{k.get('rx_dropped')}／{k.get('tx_dropped')}"}
        for name, w in p.bus.items():
            w.setText(vals.get(name, "—"))
        iv = list(self.intervals)[-100:]
        p.timing["/motor_status 間隔"].setText(
            f"中位數 {statistics.median(iv) * 1000:.0f} ms・最大 {max(iv) * 1000:.0f} ms（近 {len(iv)} 筆）" if iv else "—")
        p.timing["命令實際重送率"].setText(f"{c.resend_hz():.0f} Hz（目標 20；受回覆延遲限制）" if c.held else "—（沒有出力）")
        p.timing["最後一筆"].setText("從未收到" if s is None else f"{s.age(now) * 1000:.0f} ms 前")
        p.timing["時間戳差"].setText("—" if self.stamp_diff is None else f"{self.stamp_diff * 1000:+.0f} ms（含時鐘差）")
        p.timing["IMU 最後一筆"].setText("從未收到" if self.imu_view is None else
                                       f"{(now - self.imu_view.received) * 1000:.0f} ms 前")
        lines = []
        for service, d in sorted(list(self.source.rtt.items())):
            v = list(d)
            lines.append(f"{service}　{statistics.median(v) * 1000:.1f}／{max(v) * 1000:.1f} ms／{len(v)} 次")
        p.rtt.setText("\n".join(lines) or "尚無呼叫")
        busy = c.held or c.pending
        for b in (p.poll_on,):
            b.setEnabled(not busy)
        names = "、".join(slot_joint(j) for j in c.held) or slot_joint(c.pending or "")   # c.held is a tuple; slot_joint takes one name
        p.poll_reason.setText(f"出力中（{names}）：安全輪詢停用。先按住 1 秒「放掉力矩」。" if busy else "")
        p.poll_reason.setVisible(bool(busy))
        rows = sorted(s.motors.values(), key=lambda m: m.slot_index) if s else []
        p.motors.setRowCount(len(rows))
        for r, m in enumerate(rows):
            j = f"{m.joint_name}_joint"
            ev = [t for t in self.fb_events.get(j, ()) if t > now - 2.0]
            ok = fresh and m.fresh
            set_row(p.motors, r, [m.joint_name, "—" if m.motor_id is None else str(m.motor_id),
                                  ("是" if m.online else "否") if fresh else "—",
                                  "—" if m.feedback_age is None or not fresh else f"{m.feedback_age * 1000:.0f} ms",
                                  f"約 {len(ev) / 2.0:.0f} Hz（估計）" if fresh and m.motor_id is not None else "—",
                                  m.state if fresh else "未知（離線）"], stale=not ok)
        kv = [(d["name"], k, v) for d in self.diag_rows for k, v in [("level／message", f"{d['level']}／{d['message']}"),
                                                                    *d["values"].items()]]
        p.raw.setRowCount(len(kv))
        for r, row in enumerate(kv):
            set_row(p.raw, r, list(row))

    def _refresh_imu(self, now: float) -> None:
        p = self.imu_page
        topics = {"euler": (self.imu_view, self.imu_times, self._imu_fresh(now)),
                  "data": (self.imu_data, self.imu_data_times, self._imu_data_fresh(now))}
        for key, (view, times, fresh) in topics.items():
            hz = sum(1 for t in times if t > now - 2.0) / 2.0
            if fresh:
                text, kind = f"正常・{hz:.0f} Hz（估計）・{(now - view.received) * 1000:.0f} ms 前", "neutral"
            else:
                text, kind = ("無資料・從未收到" if view is None else
                              f"無資料・{now - view.received:.1f} 秒沒有更新"), "stale"
            for group in (("euler",) if key == "euler" else ("gyro", "accel")):
                p.state[group].set(text, kind, None if fresh else "info")
        e = self.imu_view.rpy_deg if self._imu_fresh(now) else (None, None, None)
        d = self.imu_data if self._imu_data_fresh(now) else None
        rows = {"euler": (e, 2), "gyro": (d.gyro_dps if d else (None,) * 3, 2),
                "accel": (d.accel if d else (None,) * 3, 3)}
        for group, (vals, digits) in rows.items():
            for w, v in zip(p.values[group], vals):
                w.setText(num(v, digits))
                if w.property("stale") != (v is None):   # restyle only on change: setStyleSheet is slow
                    w.setProperty("stale", v is None)
                    w.setStyleSheet(f"color: {T['text' if v is not None else 'stale']}; background: transparent;")
        p.att.note = p.yaw.note = "" if e[0] is not None else "/imu/euler 無資料"
        p.gyro.note = p.accel.note = "" if d else "/imu/data 無資料"

    def _refresh_advanced(self, now: float) -> None:
        a, c = self.adv_page, self.controller
        joint = a.combo.currentData()
        mv = self.mv(joint)
        hj = c.joint(joint)
        held = hj is not None
        reason = c.why_not(joint) if joint else "沒有關節"
        a.confirm.setVisible(c.live and not held)
        a.confirm.setText(f"按住 1 秒：讓 {short(joint)} 出力" if joint else "按住 1 秒：讓這顆出力")
        a.confirm.setEnabled(reason is None and not held)
        a.send.setEnabled(c.live and held and reason is None and a.spins["position"].isEnabled())
        if not c.live:
            text = "預覽模式：不送命令。切到「即時」後，先按住確認讓這顆出力，再按「送出並保持」。"
        elif reason:
            text = reason
        elif not held:
            text = "按住上方按鈕 1 秒：送 /motor/enable，成功後從目前位置開始 20 Hz 保持。"
        else:
            text = "出力中：改數值後按「送出並保持」。Esc 回零點。"
        a.reason.setText(text)
        if held:
            a.out_state.set(f"出力中 {short(joint)}・20 Hz 保持", "warning", "warn")
        elif joint in c.rejected:
            a.out_state.set("被拒・只預覽", "danger", "cross")
        else:
            a.out_state.set("未出力" if c.live else "預覽", "neutral" if c.live else "accent")
        f = hj.last_fields if hj else None
        ok = mv is not None and mv.fresh and self.fresh_status()
        e = a.echo
        e["送出 p"].setText(num(f["position"], 4, " rad") if f else "—")
        e["送出 v"].setText(num(f["velocity"], 3, " rad/s") if f else "—")
        e["送出 Kp"].setText(f"{f['kp']:g}" if f else "—")
        e["送出 Kd"].setText(f"{f['kd']:g}" if f else "—")
        e["送出 τ_ff"].setText(num(f["torque_ff"], 3, " Nm") if f else "—")
        e["mode"].setText(MODE_NAMES.get(f["mode"], "?") if f else "—")
        e["driver 暫存 p"].setText(num(mv.target_position, 4, " rad") if mv and mv.mode != DISABLED_MODE and
                                  self.fresh_status() else "—")
        e["driver 暫存 Kp／Kd"].setText(f"{mv.target_kp:g}／{mv.target_kd:g}" if mv and mv.target_kp is not None and
                                      self.fresh_status() else "—")
        e["實際 p"].setText(num(mv.position, 4, " rad") if ok else "—")
        e["追蹤誤差"].setText(num(f["position"] - mv.position, 4, " rad") if f and ok else "—")
        e["實際 v"].setText(num(mv.velocity, 3, " rad/s") if ok else "—")
        e["實際 τ"].setText(num(mv.torque, 3, " Nm") if ok else "—")
        flags = []
        if hj and hj.ramping:
            flags.append("位置限速中（≤ 15°/s）")
        if hj and hj.at_range_edge:
            flags.append("位置已夾到 driver 原始限位")
        a.flags.setText("　".join(flags))
        if not a.spins["position"].isEnabled() and ok:
            self._adv_load_position()
        elif a.spins["position"].isEnabled() and not ok:
            self._adv_load_position()

    def _refresh_log(self) -> None:
        p = self.log_page
        p.path.setText(f"檔案：{self.oplog.path}　｜　本次寫入 {self.oplog.count} 筆" +
                       (f"　｜　寫入失敗：{self.oplog.error}" if self.oplog.error else ""))
        p.table.setRowCount(len(self.log_rows))
        for r, (stamp, ev) in enumerate(self.log_rows):
            set_row(p.table, r, [stamp, ev["event"], ev.get("joint") or "", ev.get("service", ""),
                                 "" if ev.get("success") is None else ("成功" if ev["success"] else "失敗"),
                                 ev.get("origin", ""), ev.get("message", "")])

    # ---- calibration page: reads /motor_status, writes files, never calls a send_* --------------------------------
    @staticmethod
    def _calib_views(s: DriverStatus) -> dict:
        return {slot_joint(j): mv for j, mv in s.motors.items()}

    def _calib_fresh_views(self, session: CalibrationSession) -> dict:
        """Views for a capture: empty unless /motor_status is fresh (the last message stays in self.status forever)."""
        if not self.fresh_status() or self.status is None:
            return {}
        self._calib_stamp(session, self.status)
        return self._calib_views(self.status)

    def _calib_stamp(self, session: CalibrationSession, s: DriverStatus) -> None:
        """Backend and interface verbatim from the status the data came from (leg_candidate refuses non-SOCKETCAN).
        A change of backend or interface drops what this session captured before (see CalibrationSession.stamp)."""
        if session.stamp(s.backend, s.interface):
            self.calib_notice = (f"driver 的 backend／介面變了（現在 {s.backend}／{s.interface or '無'}）："
                                 "先前擷取的站立姿勢、方向和行程已清除，請重新量")

    def _calib_hazard(self, s: DriverStatus | None) -> str | None:
        """Why the selected leg may be powered (hand-sweeping is unsafe and travel would be commanded motion)."""
        c, pz = self.controller, self.pose
        if c.held or c.pending or pz.active:
            return "GUI 正在出力或等待 Enable（單顆／姿勢模式）"
        names = [n for n in self.calib[self.calib_leg].joints
                 if s is not None and (mv := s.motors.get(urdf_joint(n))) is not None
                 and (mv.requested_enable or mv.mode != DISABLED_MODE)]
        return f"driver 回報 {'、'.join(names)} 已要求 Enable 或有暫存命令" if names else None

    def _calib_stand_q(self, leg: str) -> tuple[dict[str, float], str | None]:
        """Stand angles (rad, URDF joint angle) per slot joint from the proposal file; empty plus the reason if absent."""
        _, note = self._calib_report(leg)   # loads the proposal once
        doc = self.calib_proposal[0] if self.calib_proposal else None
        try:
            q = {n: float(j["stand_q_rad"]) for n, j in doc["legs"][leg]["joints"].items()}
            if not all(math.isfinite(v) for v in q.values()):
                raise ValueError("stand_q_rad is not finite")
            return q, None
        except (KeyError, TypeError, ValueError):
            return {}, note or f"提案檔沒有 {leg} 的站立角度（stand_q_rad），無法擷取"

    def _calib_p_max(self) -> dict[str, float | None]:
        """mit_p_max per joint name from motors.json (read-only; empty when unreadable, so every joint shows UNKNOWN)."""
        try:
            if self.calib_p_max is None:   # read once per calibration visit (the timer calls this 20x/s; the driver may be mid-write)
                self.calib_p_max = {c.joint_name: c.mit_p_max for c in load_motor_configs(self.calib_motors_path)}
        except (OSError, ValueError):
            return {}
        return self.calib_p_max

    def _calib_report(self, leg: str) -> tuple[dict, str | None]:
        if self.calib_proposal is None:
            path = self.calib_proposal_path
            try:
                self.calib_proposal = (json.loads(path.read_text(encoding="utf-8")), None)
            except FileNotFoundError:
                self.calib_proposal = (None, f"提案檔不存在：{path}")
            except (OSError, ValueError) as exc:
                self.calib_proposal = (None, f"提案檔讀取失敗：{type(exc).__name__}: {exc}")
        doc, note = self.calib_proposal
        joints = {}
        if doc is not None:
            try:
                joints = doc["legs"][leg]["joints"]
            except (KeyError, TypeError):
                note = f"提案檔沒有 {leg} 這條腿：{self.calib_proposal_path}"
        session = self.calib[leg]
        try:
            return session.report(joints, p_max_by_joint=self._calib_p_max()), note
        except (KeyError, TypeError, ValueError, IndexError) as exc:   # a malformed joint entry in the proposal
            return session.report({}, p_max_by_joint=self._calib_p_max()), f"提案檔格式錯誤（{leg}）：{type(exc).__name__}: {exc}"

    def calib_set_leg(self, leg: str) -> None:
        """Switching leg stops recording: the other leg is standing still and would get a fake (zero-width) travel."""
        if leg == self.calib_leg:
            return
        self.calib_leg = leg
        self.calib_result = "換腿：「記錄行程」已關閉" if self.calib_recording else ""
        self.calib_recording = False
        self.refresh()

    def calib_set_recording(self, on: bool) -> None:
        self.calib_recording = on
        self.refresh()

    def _calib_hazard_now(self) -> str | None:
        return self._calib_hazard(self.status if self.fresh_status() else None)

    def calib_capture(self) -> None:
        leg = self.calib_leg
        session = self.calib[leg]
        if hazard := self._calib_hazard_now():   # same rule as recording: touch no session data while powered
            self.calib_result = f"{leg} 沒有擷取：{hazard}（馬達可能出力，不要用手擺）"
            self.refresh()
            return
        stand_q, stand_note = self._calib_stand_q(leg)
        if not stand_q:   # no stand angles: touch nothing (a capture would wipe the references already taken)
            self.calib_result = f"{leg} 沒有擷取：{stand_note}"
            self.refresh()
            return
        done = session.capture_reference(self._calib_fresh_views(session), stand_q)
        ref = {n: session.joints[n].ref_p for n, ok in done.items() if ok}
        missed = [n for n, ok in done.items() if not ok]
        notice, self.calib_notice = self.calib_notice, None
        if stand_note:
            notice = f"{notice}。{stand_note}" if notice else stand_note
        msg = (notice + "。" if notice else "") + f"{leg} 擷取站立姿勢：{len(ref)}／{len(done)} 顆"
        absent = [n for n in missed if n not in stand_q]
        if absent:
            msg += f"；沒有擷取（提案檔缺這些關節的站立角度）：{'、'.join(absent)}"
        if len(absent) < len(missed):
            msg += f"；沒有擷取（沒有新鮮的原始回授）：{'、'.join(n for n in missed if n in stand_q)}"
        if missed:
            msg += "（這些關節先前的站立姿勢已清除）"
        self.calib_result = msg
        # event name kept from before the stand-pose change: oplog readers match on it
        self.event_signal.emit({"event": "calib_zero", "service": "校準・擷取站立姿勢", "success": bool(ref),
                                "origin": "GUI", "message": msg, "leg": leg, "ref_p": ref})
        self.refresh()

    def calib_direction(self, name: str) -> None:
        if hazard := self._calib_hazard_now():
            self.calib_result = f"{name} 沒有量方向：{hazard}（馬達可能出力，不要用手轉）"
            self.refresh()
            return
        session = self.calib[self.calib_leg]
        outcome = session.capture_positive(name, self._calib_fresh_views(session))
        c = session.joints[name]
        msg = (f"{name} 方向：{c.direction:+d}（實測）".replace("-", "−") if outcome == "OK" else
               f"{name} 沒有量到方向：{CALIB_OUTCOME[outcome]}")
        self.calib_result = msg
        self.event_signal.emit({"event": "calib_direction", "service": "校準・量方向", "success": outcome == "OK",
                                "origin": "GUI", "joint": name, "outcome": outcome, "direction": c.direction,
                                "message": msg})
        self.refresh()

    def calib_clear(self) -> None:
        leg = self.calib_leg
        self.calib[leg].clear_travel()
        self.calib_result = f"{leg} 行程已清除（站立姿勢與方向保留；繞回疑慮一併清除，重掃一次）"
        self.event_signal.emit({"event": "calib_clear", "service": "校準・清除行程", "success": True, "origin": "GUI",
                                "message": self.calib_result, "leg": leg})
        self.refresh()

    def calib_save(self) -> None:
        leg = self.calib_leg
        session = self.calib[leg]
        report, note = self._calib_report(leg)
        data = session.to_dict()
        mock = self.source.label != "ROS" or not is_bench_source(data.get("backend"), data.get("interface"))   # as to_dict
        data["gui_source"] = self.source.label
        if mock:   # the session's category text says bench capture; simulated data must never read as a measurement
            data["category"] = f"{self.source.label} simulated data (offline); NOT a bench measurement; " \
                               "NOT approved for config/motors.json"
        header = ["# 手動台架量測，GUI 唯讀，尚未核准寫入 config/motors.json" if not mock
                  else "# 模擬或未標示來源的資料，不是台架量測；尚未核准寫入 config/motors.json",
                  f"# 腿 {leg}・資料來源 {self.source.label}" +
                  f"・backend {data.get('backend') or 'UNKNOWN'}・介面 {data.get('interface') or '（無）'}",
                  f"# 時間 {data['created']}",
                  f"# 模擬提案：{note or self.calib_proposal_path}",
                  f"# q = ref_q + direction × (p − ref_p)（站立姿勢）；有效限位內縮 {report['margin_deg']:g}°", ""]
        folder = self.oplog.folder
        base = folder / f"calibration_{leg}_{time.strftime('%Y%m%d_%H%M%S')}"
        out = base.with_suffix(".json")
        try:
            folder.mkdir(mode=0o700, parents=True, exist_ok=True)
            with out.open("x", encoding="utf-8") as fh:   # "x": never overwrite an earlier save
                fh.write(json.dumps(data, indent=2, ensure_ascii=False) + "\n")
            with base.with_suffix(".txt").open("x", encoding="utf-8") as fh:
                fh.write("\n".join(header) + format_report(report) + "\n")
        except OSError as exc:
            self.calib_result = f"儲存失敗：{type(exc).__name__}: {exc}"
            self.event_signal.emit({"event": "calib_save_failed", "service": "校準・儲存", "success": False,
                                    "origin": "GUI", "message": self.calib_result, "leg": leg})
            self.refresh()
            return
        self.calib_saved[leg] = out
        self.calib_result = f"已存 {out.name} 與 .txt（完整路徑在下方指令）"
        self.event_signal.emit({"event": "calib_saved", "service": "校準・儲存", "success": True, "origin": "GUI",
                                "message": f"已存校準：{out}（與 .txt）", "leg": leg, "path": str(out)})
        self.refresh()

    # ---- three-capture calibration of one joint (2026-10-14) -------------------------------------------------
    def _sweep_hazard(self, s: DriverStatus | None, joint: str) -> str | None:
        """Why this joint may be powered: it is then not at rest, and a capture would not be the rest position."""
        c, pz = self.controller, self.pose
        if c.held or c.pending or pz.active:
            return "GUI 正在出力或等待 Enable"
        mv = s.motors.get(joint) if s is not None else None
        if mv is not None and (mv.requested_enable or mv.mode != DISABLED_MODE):
            return f"driver 回報 {slot_joint(joint)} 已要求 Enable 或有暫存命令"
        return None

    def _sweep_event(self, event: str, ok: bool, message: str) -> None:
        self.event_signal.emit({"event": event, "service": "校準・三點擷取", "success": ok, "origin": "GUI",
                                "message": message, "joint": slot_joint(self.sweep_joint or "")})

    def _sweep_clear(self) -> None:
        self.sweep_caps, self.sweep_motor_id = {}, None
        self.sweep_result = self.sweep_slots = None
        self.sweep_done = ""

    def sweep_select(self, joint: str | None) -> None:
        if joint == self.sweep_joint:
            return
        self.sweep_joint = joint
        self.sweep_window.clear()
        self._sweep_clear()
        self.sweep_msg = ""
        self.calib_page.sw_in1.clear()   # the angle typed for the previous joint
        self.refresh()

    def _sweep_angle_input(self) -> tuple[float | None, str | None]:
        """The joint angle typed for 零位 (deg), as the 3D model shows it: the same input for hip, thigh and calf."""
        try:
            v = float(self.calib_page.sw_in1.text().strip().replace("−", "-"))
        except ValueError:
            return None, "零位的關節角度要填度數（數字）"
        if not math.isfinite(v):
            return None, "零位的關節角度要填有限的數字"
        return v, None

    def sweep_capture(self, key: str) -> None:
        """Capture one end of the selected joint (key: plus, minus or zero). Still joint only; replaces that row only."""
        j = self.sweep_joint
        s = self.status if self.fresh_status() else None
        mv = s.motors.get(j) if s is not None and j else None
        why = ("先選關節" if j is None else
               "沒有新鮮的 /motor_status：先到診斷頁開安全輪詢" if s is None else
               f"{slot_joint(j)} 沒有新鮮回授" if mv is None or not mv.fresh or raw_p(mv) is None else
               f"{slot_joint(j)} 沒有指派馬達 ID" if mv.motor_id is None else
               self._sweep_hazard(s, j))
        extra: dict = {}
        if why is None and key == "zero":
            angle, why = self._sweep_angle_input()
            if why is None:
                extra = {"angle_deg": angle, "inputs_deg": [angle]}
        p = None
        if why is None:
            p, why = capture_p(self.sweep_window, now=self.controller.clock())
        if why is not None:
            self.sweep_msg = f"{SWEEP_NAMES[key]} 沒有擷取：{why}"
            self.refresh()
            return
        if self.sweep_motor_id is not None and mv.motor_id != self.sweep_motor_id:
            self._sweep_clear()                      # another motor: the captures made before are not of this one
        if any((c["backend"], c["interface"]) != (s.backend, s.interface) for c in self.sweep_caps.values()):
            self._sweep_clear()                      # another driver backend or CAN interface: not the same bus
        self.sweep_caps[key] = {"p": p, "t": s.received, "motor_id": mv.motor_id, "backend": s.backend,
                                "interface": s.interface, **extra}
        self.sweep_motor_id = mv.motor_id
        self.sweep_msg = ""
        self.sweep_done = ""
        self._sweep_solve()
        name = slot_joint(j)
        self._sweep_event("sweep_capture", True, f"{name} {SWEEP_NAMES[key]} 擷取 p {p:+.4f} rad")
        if self.sweep_result is not None:
            r = self.sweep_result
            self._sweep_event("sweep_result", r.ok, f"{name} 結果：" + (
                f"direction {r.direction}、zero_offset {r.zero_offset}、限位 {r.min_position}／{r.max_position}"
                if r.ok else f"不可用：{'；'.join(r.errors)}"))
        self.refresh()

    def _sweep_solve(self) -> None:
        """The result once the three captures exist; recomputed after every capture (the approval uses it)."""
        j, caps = self.sweep_joint, self.sweep_caps
        self.sweep_result = self.sweep_slots = None
        if j is None or not all(k in caps for k in ("plus", "minus", "zero")):
            return
        name = slot_joint(j)
        try:
            p_max = {c.joint_name: c.mit_p_max for c in load_motor_configs(self.sweep_config_path)}.get(name)
        except (OSError, ValueError) as exc:
            self.sweep_result = SweepResult(errors=[f"讀不到 config：{type(exc).__name__}: {exc}"])
            return
        if self.urdf is None:
            self.sweep_result = SweepResult(errors=[f"URDF 讀不到，不能算零點：{self.urdf_error}"])
            return
        r = solve(name, p_plus=caps["plus"]["p"], p_minus=caps["minus"]["p"], p_zero=caps["zero"]["p"],
                  zero_angle_deg=caps["zero"]["angle_deg"], p_max=p_max, model=self.urdf)
        if r.ok:
            try:
                data = json.loads(self.sweep_config_path.read_text(encoding="utf-8"))
                old = next(x for x in data if x.get("joint_name") == name)
                self.sweep_slots = (old, proposed_slot(old, r))
            except StopIteration:
                r.errors.append(f"config 沒有 {name} 的 slot：不能寫入")
            except (OSError, ValueError) as exc:
                r.errors.append(f"讀不到 config：{type(exc).__name__}: {exc}")
        self.sweep_result = r

    def sweep_apply(self) -> None:
        """The operator's 1 s approval: write the proposed slot to config/motors.json (backup, validated, atomic)."""
        j, r = self.sweep_joint, self.sweep_result
        if j is None or r is None or not r.ok or self.sweep_slots is None:
            self.sweep_msg = "沒有可寫入的結果：先擷取＋端、−端、零位三點"
            self.refresh()
            return
        name, path = slot_joint(j), self.sweep_config_path
        try:
            old, new, backup = apply_slot(path, name, r, motor_id=self.sweep_motor_id, expect_old=self.sweep_slots[0])
        except (OSError, ValueError) as exc:
            self.sweep_msg = f"沒有寫入：{exc}"
            self._sweep_event("sweep_apply", False, self.sweep_msg)
            self.refresh()
            return
        record = self.oplog.folder / f"sweep_{name}_{time.strftime('%Y%m%d_%H%M%S')}.json"
        try:
            self.oplog.folder.mkdir(mode=0o700, parents=True, exist_ok=True)
            with record.open("x", encoding="utf-8") as fh:
                fh.write(json.dumps({"joint": name, "motor_id": self.sweep_motor_id, "source": self.source.label,
                                     "config": str(path), "backup": str(backup), "old": old, "new": new,
                                     "warnings": r.warnings, "captures": self.sweep_caps}, ensure_ascii=False) + "\n")
            where = f"紀錄 {record}"
        except OSError as exc:
            where = f"紀錄沒有存成（{type(exc).__name__}: {exc}）"
        self.sweep_done = (f"已寫入 {path}（備份 {backup.name}）。driver 只在啟動時讀設定：重啟 driver 才會生效。"
                           f"這個檔在這台電腦上；driver 在 IPC 時，要先把它複製到 IPC 的 config/motors.json 再重啟 driver（見說明書第 7 節）。{where}")
        self._sweep_event("sweep_apply", True, f"{name} 寫入 config：{self.sweep_done}")
        self.sweep_result = self.sweep_slots = None   # one approval writes once
        self.calib_p_max = None
        self.refresh()

    def _refresh_sweep(self) -> None:
        p, j = self.calib_page, self.sweep_joint
        s = self.status if self.fresh_status() else None
        mv = s.motors.get(j) if s is not None and j else None
        rp = raw_p(mv) if mv is not None and mv.fresh else None
        hazard = self._sweep_hazard(s, j) if j else None
        caps, r = self.sweep_caps, self.sweep_result
        if r is None:
            p.sw_state.set(f"已擷取 {len(caps)}/3", "neutral")
        elif self.sweep_slots is not None:
            p.sw_state.set("結果可寫入", "neutral", None)
        else:
            p.sw_state.set("結果不可用", "danger", "cross")
        now = f"目前原始 p：{deg(rp)}（{rp:+.4f} rad）" if rp is not None else "目前原始 p：—（沒有新鮮回授）"
        p.sw_now.setText(now)
        for key, btn in (("plus", p.sw_plus), ("minus", p.sw_minus), ("zero", p.sw_zero)):
            btn.setEnabled(j is not None and rp is not None and hazard is None)
            cap = caps.get(key)
            text = "—　尚未擷取" if cap is None else f"✓　{cap['p']:+.4f} rad（{deg(cap['p'])}）"
            if cap is not None and "angle_deg" in cap:
                text += f"　｜　3D 關節角 {cap['angle_deg']:+.1f}°"
            p.sw_val[key].setText(text)
        p.sw_convention.setText(SWEEP_CONVENTION)
        lines = [self.sweep_msg] if self.sweep_msg else []
        if r is not None:
            lines += [f"不可用：{e}" for e in r.errors] + [f"注意：{w}" for w in r.warnings]
        if hazard:
            lines.append(f"不能擷取：{hazard}（馬達可能出力，不要用手掃）")
        p.sw_reason.setText("\n".join(lines))
        p.sw_reason.setVisible(bool(lines))
        diff = []
        if self.sweep_slots is not None:
            old, new = self.sweep_slots

            def show(k, v):
                if isinstance(v, float) and k in ("zero_offset", "min_position", "max_position"):
                    return f"{v:+.4f} rad（{deg(v)}）"
                return "null" if v is None else str(v)
            diff = [f"{k}: {show(k, old.get(k))} → {show(k, new[k])}" for k in new if old.get(k) != new[k]]
            diff.insert(0, f"{self.sweep_config_path}　slot {new.get('slot_index')}　{new.get('joint_name')}（舊值 → 新值）")
        p.sw_diff.setText("\n".join(diff))
        p.sw_diff.setVisible(bool(diff))
        p.sw_apply.setVisible(self.sweep_slots is not None)
        p.sw_apply.setEnabled(self.sweep_slots is not None)
        p.sw_done.setText(self.sweep_done)
        p.sw_done.setVisible(bool(self.sweep_done))

    def _refresh_calib(self, now: float) -> None:
        self._refresh_sweep()
        p, leg, s = self.calib_page, self.calib_leg, self.status
        session = self.calib[leg]
        fresh = self.fresh_status()
        report, note = self._calib_report(leg)
        bench = self.source.label == "ROS" and (s is None or is_bench_source(s.backend, s.interface))
        p.source.set(self.source.label, "neutral" if bench else "caution", None if bench else "warn")
        p.source.setToolTip("" if bench else "不是接真實 SocketCAN 的 ROS driver：這一頁的資料不是台架量測")
        p.leg.buttons[leg].setChecked(True)
        p.record.buttons["on" if self.calib_recording else "off"].setChecked(True)
        if fresh:
            p.feed.set(f"回授新鮮・{s.backend}", "neutral")
        else:
            p.feed.set("沒有新鮮回授・" + ("從未收到 /motor_status" if s is None else
                                       f"/motor_status {s.age(now):.1f} 秒沒更新"), "stale")
        hazard = self._calib_hazard(s if fresh else None)
        if not self.calib_recording:
            p.rec.set("行程：未記錄", "neutral")
        elif hazard:
            p.rec.set(f"記錄暫停・{leg}", "caution", "warn")
        elif not fresh:
            p.rec.set(f"記錄中・等待新鮮回授・{leg}", "stale")
        else:
            p.rec.set(f"記錄行程中・{leg}", "neutral", "poll")
        p.hazard_note.setText(f"{hazard}：馬達可能出力，不要用手掃。" + ("記錄行程暫停中。" if self.calib_recording else "")
                              if hazard else "")
        p.hazard_note.setVisible(bool(hazard))
        views = self._calib_views(s) if fresh else {}
        framed = [n for n in session.joints if (mv := views.get(n)) is not None and mv.frame_active]
        p.frame_note.setText(f"此關節 driver 已套用標定，位置不是原始 p，無法在這頁校準：{'、'.join(framed)}" if framed else "")
        p.frame_note.setVisible(bool(framed))
        has_zero = any(c.ref_p is not None for c in session.joints.values())
        has_travel = any(c.p_min is not None for c in session.joints.values())
        stand_q, stand_note = self._calib_stand_q(leg)
        p.capture.setEnabled(fresh and bool(stand_q) and not hazard)
        p.clear.setEnabled(has_travel)
        p.save.setEnabled(has_zero or has_travel)
        reasons = []
        if not fresh:
            reasons.append("沒有新鮮回授：「擷取站立姿勢」與「量方向」停用（不會用舊的回授）。靜止的馬達可能不回授："
                           "到診斷頁開安全輪詢（MIT 模式會放掉力矩，先確認沒有馬達承重）。")
        if not has_zero:
            reasons.append("「量方向」要先擷取站立姿勢；「儲存」要先有站立姿勢或行程。")
        p.reason.setText("\n".join(reasons))
        p.reason.setVisible(bool(reasons))
        shown = self.calib_result   # a reset notice from recording / direction shows at once, not at the next capture
        if self.calib_notice and self.calib_notice not in shown:
            shown = self.calib_notice + ("。" + shown if shown else "")
        p.result.setText(shown)
        p.result.setVisible(bool(shown))
        p.proposal_note.setText(note or f"模擬提案：{repo_relative(self.calib_proposal_path)}")
        p.stand_step.setText(
            "把腿用手擺成站立姿勢（URDF 關節角，腿不承重）：" +
            "、".join(f"{kind} {math.degrees(q):+.0f}°" if (q := stand_q.get(f'{leg}_{kind}')) is not None else f"{kind} 缺"
                      for kind in CALIB_KINDS) +
            "。提案檔 stand 區塊寫有腳底位置與膝蓋方向，擺的時候對照 3D 目標窗。" if stand_q else f"提案檔沒有站立角度，無法擷取：{stand_note}")
        saved = self.calib_saved.get(leg)
        p.saved.setVisible(saved is not None)
        p.hint.setText(f"python3 -m can_control.leg_candidate --leg {leg} --calibration {shlex.quote(str(saved))}"
                       if saved else "")
        p.hint.setVisible(saved is not None)
        for kind, cells in p.rows.items():
            name = f"{leg}_{kind}"
            c, r = session.joints[name], report["joints"][name]
            mv = views.get(name)
            live = mv is not None and mv.fresh and not mv.frame_active
            paint_label(cells["joint"], name, "text")
            cells["joint"].setToolTip(joint_zh(urdf_joint(name)))
            paint_label(cells["p"], cnum(mv.position) if live else "--", "text" if live else "stale")
            cells["p"].setToolTip("" if live else "沒有新鮮回授" if mv is None or not mv.fresh else
                                  "driver 已套用標定：位置是 q，不是原始 p")
            paint_label(cells["zero"], cnum(c.ref_p), "text")
            paint_label(cells["dir"], "--" if c.direction is None else f"{c.direction:+d}".replace("-", "−"), "text")
            src = {"MEASURED": ("實測", "neutral", "check"),
                   "DERIVED_UNVERIFIED": ("推導・未驗證", "caution", "warn")}.get(c.direction_source)
            cells["dir_src"].setVisible(src is not None)
            if src:
                cells["dir_src"].set(*src)
                cells["dir_src"].setToolTip(c.direction_source)
            paint_label(cells["p_range"], "--" if c.p_min is None or c.p_max is None else
                        f"{num(c.p_min, 3)}～{num(c.p_max, 3)}", "text")
            for key, field in (("q_range", "observed_q_rad"), ("prop", "proposed_q_limit_rad"),
                               ("eff", "effective_q_limit_rad")):
                paint_label(cells[key], cdeg_range(r.get(field)), "text")
            flags = r["flags"]
            paint_label(cells["flags"], "、".join(CALIB_FLAGS.get(f, f) for f in flags) or "齊全",
                        "caution_text" if flags else "text_secondary")
            cells["flags"].setToolTip("\n".join(flags) or "OK")
            m = cells["measure"]
            why = ("沒有新鮮回授" if not fresh else "先擷取站立姿勢" if c.ref_p is None else
                   "沒有新鮮的原始回授" if not live else "馬達可能出力，不要用手轉" if hazard else None)
            m.setEnabled(why is None)
            m.setToolTip(why or f"{name} 往 URDF 正方向轉一下、停住後按：比較目前 p 與站立 p 的正負")

    def closeEvent(self, e) -> None:  # noqa: N802
        if self._finished:   # a second close (Ctrl-C twice) must not shut the source down twice
            return super().closeEvent(e)
        if self._powering() and not self._closed:   # return to URDF 0 first; the window stays open meanwhile
            if not self._closing:
                self._closing, self._close_t0 = True, time.monotonic()
                self.controller.return_to_zero("關閉視窗：回零點")
                self.pose.zero_all("關閉視窗：回零點")
            e.ignore()          # no Disable on the way: the driver holds the last command; _close_step closes later
            return
        if not self._closing and (only := self.controller.driver_only_enabled):   # this GUI powers nothing: notify only
            # parentless and kept referenced: a parented box is not a primary window, so Qt may quit before it is shown.
            # Non-modal: a modal box here would block the offscreen runs (test_hmi_app closes such a window).
            self._driver_notice = QMessageBox(QMessageBox.Icon.Information, "driver 仍在出力", (
                f"這個視窗沒有出力，關閉時不會放掉。driver 仍顯示下列關節為出力中：{'、'.join(slot_joint(j) for j in only)}。"
                "要放掉請到出力中的視窗按住 1 秒「放掉力矩」，或按實體急停。"), QMessageBox.StandardButton.Ok)
            self._driver_notice.show()
        self._finished = self._closed = True
        QApplication.instance().removeEventFilter(self.keys)   # Esc and F12 stay live during the return above
        if left := self._wait_releases():   # Disables still pending from an earlier release (e.g. F12) are awaited
            self._warn_release_unconfirmed(left)
        self.timer.stop()
        self.source.shutdown()
        super().closeEvent(e)
        if self.quit_on_close:   # the signal path: quit the loop only once the window is really gone
            QApplication.quit()

    @property
    def returning_to_zero(self) -> bool:
        """The window is closing and waits for the joints to return to URDF 0 (no Disable is sent meanwhile)."""
        return self._closing and not self._closed

    def force_close(self) -> None:
        """A second close request while the return runs (a second Ctrl-C): stop waiting; still no Disable."""
        self._closed = True
        self.close()

    def _close_step(self) -> None:
        """Called from refresh (20 Hz) while closing: the window closes once every joint is at URDF 0 (within 1 deg),
        nothing powers any more (F12), or the cap ran out."""
        if not self.returning_to_zero:
            return
        waiting = self.controller.zero_left() + self.pose.zero_left()
        if waiting and self._powering() and time.monotonic() - self._close_t0 < self.close_cap_s:
            return
        self._closed = True
        self.close()

    def _powering(self) -> bool:
        """This GUI powers or is powering a joint (the same condition as set_page): only then does it release."""
        c = self.controller
        return bool(c.live or c.held or c.pending or c.enabled or self.pose.active)

    def _wait_releases(self) -> list[str]:
        """Close: a Disable is confirmed only by a fresh /motor_status (requested_enable False); the tick resends it.
        Waits up to release_wait_s and returns the slot names still unconfirmed."""
        end = time.monotonic() + self.release_wait_s
        while True:
            left = [*self.controller.release_pending, *list(self.pose._release_pending)]
            if not left or time.monotonic() >= end:
                return [slot_joint(j) for j in dict.fromkeys(left)]
            QApplication.processEvents()   # the sim ticks on a Qt timer in this thread; the ROS executor ticks itself
            time.sleep(TICK_S)

    def _warn_release_unconfirmed(self, joints: list[str]) -> None:
        QMessageBox.warning(self, "放掉沒有被確認", f"放掉沒有被 driver 確認：{'、'.join(joints)} 可能仍在出力。請按實體急停。")


# ---- entry -----------------------------------------------------------------------------------------
def make_app(dark: bool = False) -> QApplication:
    app = QApplication.instance() or QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    app.setPalette(theme.forced_dark_palette() if dark else theme.light_palette())
    theme.register_qss_images()
    app.setFont(theme.app_font())
    app.setStyleSheet(theme.qss())
    return app


def make_source(kind: str) -> BaseSource:
    if kind == "mock":
        return SimSource()
    try:
        from .ros_bridge import RosSource
        return RosSource()
    except Exception as exc:   # no rclpy / dexmart_msgs / ROS context: keep the window, report it verbatim
        return NullSource(f"{type(exc).__name__}: {exc}")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="DEXMART quadruped operator HMI (ROS client; never opens CAN)")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--mock", action="store_true", help="simulated driver, no ROS (MOCK)")
    src.add_argument("--ros", action="store_true", help="client of the running driver (sourced workspace)")
    ap.add_argument("--allow-pose-ros", action="store_true",
                    help="open pose mode to the real driver (needs --ros; NOT verified on hardware: on one occasion "
                         "(2026-10-01, MIT mode) the driver sent no stop frame (FD) after the last command until it was "
                         "shut down 19 s later, cause unknown; the default command_timeout_action=hold keeps torque after "
                         "the last command by design; keep the physical E-stop at hand)")
    ap.add_argument("--size", default="1366x768")
    ap.add_argument("--log-dir", type=Path, help="operation log folder (default ~/dexmart_hmi_logs)")
    args = ap.parse_args(argv)
    if args.allow_pose_ros and not args.ros:
        ap.error("--allow-pose-ros needs --ros")
    app = make_app()
    source = make_source("mock" if args.mock else "ros")
    log = OpLog(args.log_dir, source=source.label) if args.log_dir else OpLog(source=source.label)
    win = MainWindow(source, oplog=log, allow_pose_ros=args.allow_pose_ros)
    w, h = (int(v) for v in args.size.split("x"))
    win.resize(w, h)
    win.show()
    # Ctrl-C, kill, SSH hang-up: close the window through closeEvent (joints still holding return to URDF 0 first, and
    # no Disable is sent; rclpy leaves signals to us). The handler only schedules this, on the event loop; closeEvent
    # quits the loop once the window is really gone, so the return is not cut short.
    def on_signal() -> None:
        win.quit_on_close = True
        if win.returning_to_zero:   # a second signal while the return runs: stop waiting, still no Disable
            win.force_close()
        else:
            win.close()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: QTimer.singleShot(0, on_signal))
    wake = QTimer(win)                 # Python signal handlers only run when the interpreter gets control
    wake.timeout.connect(lambda: None)
    wake.start(200)
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
