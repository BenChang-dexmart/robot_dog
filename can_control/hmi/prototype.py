"""Phase-1 HMI prototype window: two layout variants, mock data only, offscreen screenshots and measurements.

No ROS, no CAN, no driver: every value comes from mock_source and is labelled MOCK.
Run from the project root with the cleaned environment (docs/checklists/ros_gui_clean.sh explains why):
  env -u GTK_PATH ... QT_QPA_PLATFORM=offscreen /usr/bin/python3 -m can_control.hmi.prototype --help
"""

from __future__ import annotations

import time

T0 = time.perf_counter()  # cold-load clock starts before the heavy imports

import argparse  # noqa: E402
import math  # noqa: E402
import statistics  # noqa: E402
import sys  # noqa: E402
from pathlib import Path  # noqa: E402

import numpy as np  # noqa: E402
from PySide6.QtCore import QPointF, QRectF, QSize, Qt, QTimer, Signal  # noqa: E402
from PySide6.QtGui import (  # noqa: E402
    QColor, QFont, QImage, QKeySequence, QPainter, QPen, QPixmap, QShortcut)
from PySide6.QtWidgets import (  # noqa: E402
    QApplication, QButtonGroup, QCheckBox, QComboBox, QDialog, QFrame, QHBoxLayout, QLabel, QLineEdit, QListView,
    QMainWindow, QMenu, QSpinBox,
    QPushButton, QScrollArea, QSizePolicy, QToolButton, QToolTip, QVBoxLayout, QWidget)

from . import mock_source, theme  # noqa: E402
from .robot_view import QUICK_VIEW_LABELS, RobotAssets, RobotView, paint_shadow  # noqa: E402
from .theme import FS, SP, T  # noqa: E402
from .urdf_model import axis_angle, clamp, display_angle, raw_delta_range  # noqa: E402
from .widgets import (  # noqa: E402,F401  (moved to widgets.py for phase 2)
    Banner, Chip, HoldButton, JointSlider, Readout, Segmented, deg, joint_zh, label, rule, short)
from vtkmodules.util.numpy_support import vtk_to_numpy  # noqa: E402

T_IMPORTS = time.perf_counter()
NON_MOVING_POLICIES = ("RX_ONLY", "FD_ONLY")  # any other reported policy string is shown as a warning


class Inspector(QWidget):
    """Right panel: the selected joint only."""

    targetChanged = Signal(str, float)
    jointChosen = Signal(object)

    def __init__(self, joints: list[str], parent=None) -> None:
        super().__init__(parent)
        self.joint: str | None = None
        lay = QVBoxLayout(self)
        lay.setContentsMargins(SP["l"], SP["l"], SP["l"], SP["l"])
        lay.setSpacing(SP["m"])
        lay.addWidget(label("選中關節", "section"))
        self.combo = QComboBox()  # the selector doubles as the panel title
        self.combo.setObjectName("jointSelect")
        self.combo.setView(QListView())  # plain view: popup items use the body font, not the title-size field font
        self.combo.addItem("選擇關節…", None)
        for j in joints:
            self.combo.addItem(f"{short(j)}　{joint_zh(j)}", j)
        self.combo.setMinimumContentsLength(8)
        self.combo.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.combo.currentIndexChanged.connect(lambda i: self.jointChosen.emit(self.combo.itemData(i)))
        lay.addWidget(self.combo)

        self.empty = label("在 3D 視窗點選關節，或從上方清單選擇。", "secondary", wrap=True)
        lay.addWidget(self.empty)
        self.body = QWidget()
        b = QVBoxLayout(self.body)
        b.setContentsMargins(0, 0, 0, 0)
        b.setSpacing(SP["m"])
        facts_row = QHBoxLayout()
        self.facts = label("", "caption", wrap=True)
        facts_row.addWidget(self.facts, 1)
        self.calib = Chip("原始座標，未標定", "caution", "warn")
        facts_row.addWidget(self.calib)
        b.addLayout(facts_row)
        b.addWidget(rule())
        vals = QHBoxLayout()
        self.actual = Readout("實際")
        self.target = Readout("目標", editable=True)
        self.target.edited.connect(self._typed)
        vals.addWidget(self.actual, 1)
        vals.addWidget(self.target, 1)
        b.addLayout(vals)
        self.delta = label("", "caption")
        b.addWidget(self.delta)
        self.slider = JointSlider()
        self.slider.targetChanged.connect(lambda v: self.joint and self.targetChanged.emit(self.joint, v))
        b.addWidget(self.slider)
        self.range_model = label("", "caption", wrap=True)
        self.range_band = label("", "caption", wrap=True)
        b.addWidget(self.range_model)
        b.addWidget(self.range_band)
        self.sync = QPushButton("目標＝實際")
        self.sync.setToolTip("把這個關節的目標設成目前的實際角度")
        b.addWidget(self.sync, 0, Qt.AlignmentFlag.AlignLeft)
        b.addWidget(rule())
        stiff_row = QHBoxLayout()
        stiff_row.addWidget(label("硬度（全部關節）", "section"))
        self.stiff = Segmented([("soft", "軟"), ("mid", "中"), ("hard", "硬")], "soft", expand=True)
        stiff_row.addWidget(self.stiff, 1)
        b.addLayout(stiff_row)
        b.addWidget(label("Kp／Kd 數值待定（TBD），上限依 driver 回報。", "reason", wrap=True))
        lay.addWidget(self.body)
        lay.addStretch(1)
        self.body.hide()

    def _typed(self, rad: float) -> None:
        if self.joint:
            try:
                self.targetChanged.emit(self.joint, clamp(rad, self.slider.lo, self.slider.hi))
            except ValueError:
                self.target.sub.setText("請輸入數字（度）")

    def show_joint(self, joint, slot, urdf_range, band, actual, target, at_limit, stale_s) -> None:
        self.joint = joint
        self.combo.blockSignals(True)
        self.combo.setCurrentIndex(max(0, self.combo.findData(joint)))
        self.combo.blockSignals(False)
        self.empty.setVisible(joint is None)
        self.body.setVisible(joint is not None)
        if joint is None:
            return
        if slot is None:
            facts = "沒有對應的 slot（motors.json 沒有這個 joint_name）"
        else:
            mid = "無" if slot.motor_id is None else str(slot.motor_id)
            facts = f"slot {slot.slot_index}・馬達 ID {mid}"
        self.facts.setText(facts)
        self.calib.setVisible(slot is not None and not slot.calibrated)
        if slot is None or slot.motor_id is None:
            self.actual.set(None, "無回授")
        elif stale_s is not None:
            self.actual.set(actual, f"無資料 {stale_s:.1f} 秒", stale=True)
        elif actual is None:  # fresh again after a gap: the old anchor was dropped
            self.actual.set(None, "需重新對齊：按「目標＝實際」", stale=True)
        else:
            self.actual.set(actual, f"原始 p = {slot.position:+.3f} rad".replace("-", "−"))
        self.target.set(target, f"{target:+.3f} rad・雙擊輸入".replace("-", "−"))
        if actual is not None and stale_s is None:
            self.delta.setText(f"目標 − 實際 = {deg(target - actual)}（差距，不是錯誤）")
        else:
            self.delta.setText("")
        self.slider.configure(urdf_range[0], urdf_range[1], band, actual if stale_s is None else None,
                              target, at_limit)
        self.range_model.setText(f"灰軌＝模型範圍（URDF）{deg(urdf_range[0])} ～ {deg(urdf_range[1])}")
        self.range_band.setVisible(band is not None)
        if band:
            self.range_band.setText(f"藍帶＝可送範圍 {deg(band[0])} ～ {deg(band[1])}（馬達限位換算）")
        self.sync.setEnabled(slot is not None and slot.online and slot.position is not None and stale_s is None)


class ReplyBar(QFrame):
    def __init__(self, parent=None) -> None:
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
        self.message = QLabel("")
        self.message.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.message.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        lay.addWidget(self.message, 1)
        self.source = Chip("MOCK", "neutral")
        lay.addWidget(self.source)

    def show_reply(self, reply, source: str) -> None:
        self.verdict.setVisible(bool(reply))
        if not reply:
            self.time.setText("")
            self.what.setText("")
            self.message.setText("尚無命令回覆（預覽不送命令）")
            self.message.setToolTip("")
            return
        stamp, service, joint, ok, message, origin = reply
        self.verdict.set("已接受" if ok else "被拒", "accent" if ok else "danger", "check" if ok else "cross")
        self.time.setText(stamp)
        self.what.setText(f"{service}　{joint}")
        self.message.setText(message)
        self.message.setToolTip(f"driver 原文；來源：{origin}")
        self.source.set(source, "neutral")


class StatusBar(QFrame):
    estopPressed = Signal()

    def __init__(self, variant: str, parent=None) -> None:
        super().__init__(parent)
        self.setProperty("bar", "top")
        self.setFixedHeight(52 if variant == "A" else 48)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(SP["l"] if variant == "A" else SP["m"], 0, SP["m"], 0)
        lay.setSpacing(SP["s"])
        title = label("姿勢控制", "title")
        title.setFont(theme.app_font(FS["title"], QFont.Weight.DemiBold))
        lay.addWidget(title)
        lay.addSpacing(SP["s"])
        self.conn, self.tx, self.estop, self.mode, self.imu = (Chip() for _ in range(5))
        for c in (self.conn, self.tx, self.estop, self.mode, self.imu):
            lay.addWidget(c)
        lay.addStretch(1)
        self.release = QPushButton("釋放　Esc")
        self.release.setIcon(theme.icon("release", T["text"]))
        self.release.setToolTip("讓持續出力的關節放鬆（送 Disable）。第一階段沒有持續中的命令。")
        lay.addWidget(self.release)
        self.stop = QPushButton("軟體急停　F12")
        self.stop.setProperty("kind", "danger")
        self.stop.setIcon(theme.icon("stop", T["on_solid"]))
        self.stop.setToolTip("軟體急停不是實體急停；實體急停按鈕仍需在手邊。")
        self.stop.clicked.connect(self.estopPressed)
        lay.addWidget(self.stop)
        note = label("非實體急停", "caption")
        lay.addWidget(note)

    def show_status(self, snap: mock_source.Snapshot) -> None:
        policy = snap.tx_policy
        if not snap.connected:  # no /motor_status: backend, policy and E-stop state are unknown
            self.conn.set(f"離線・無 /motor_status {snap.status_age:.1f} 秒", "stale", "plug")
            self.tx.set("TX 未知", "stale")
            self.estop.set("急停狀態未知", "stale")
        else:
            self.conn.set(f"backend {snap.backend}（{snap.source} 畫面）", "neutral", "plug")
            self.tx.set(f"TX {policy}", "neutral" if policy in NON_MOVING_POLICIES else "warning",
                        None if policy in NON_MOVING_POLICIES else "warn")
            self.estop.set("急停已鎖住" if snap.estop_latched else "急停未鎖",
                           "danger" if snap.estop_latched else "neutral", "lock" if snap.estop_latched else None)
        self.mode.set("即時" if snap.live else "預覽", "warning" if snap.live else "accent",
                      "warn" if snap.live else None)
        if snap.imu_rpy_deg is None:
            self.imu.set(f"IMU 無資料 {snap.imu_age:.1f} 秒", "stale", "imu")
        else:
            self.imu.set("IMU 正常", "neutral", "imu")


class NavRail(QFrame):
    ITEMS = [("pose", "pose", "姿勢"), ("discover", "discover", "探測"), ("poll", "poll", "輪詢"),
             ("diag", "diag", "診斷"), ("map", "map", "對應"), ("log", "log", "日誌")]

    def __init__(self, variant: str, parent=None) -> None:
        super().__init__(parent)
        self.setProperty("bar", "rail")
        width = 76 if variant == "A" else 64
        self.setFixedWidth(width)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(SP["s"], SP["m"], SP["s"], SP["m"])
        lay.setSpacing(SP["xs"])
        mark = QLabel("四足")
        mark.setAlignment(Qt.AlignmentFlag.AlignCenter)
        mark.setFixedHeight(36)
        mark.setFont(theme.app_font(FS["caption"], QFont.Weight.Bold))
        mark.setStyleSheet(f"color: {T['on_accent']}; background: {T['accent']}; border-radius: 10px;")
        lay.addWidget(mark)
        lay.addSpacing(SP["m"])
        group = QButtonGroup(self)
        for key, icon_name, text in self.ITEMS:
            b = QToolButton()
            b.setText(text)
            b.setIcon(theme.icon(icon_name, T["text_secondary"], T["accent"], 22))
            b.setIconSize(QSize(22, 22))
            b.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextUnderIcon)
            b.setCheckable(True)
            b.setChecked(key == "pose")
            b.setProperty("nav", True)
            b.setFixedSize(width - 2 * SP["s"], 56)
            if key != "pose":
                b.setToolTip(f"{text}：同樣風格重做，第一階段未實作")
            group.addButton(b)
            lay.addWidget(b)
        lay.addStretch(1)
        lang = QToolButton()
        lang.setText("繁中")
        lang.setProperty("nav", True)
        lang.setFixedSize(width - 2 * SP["s"], 32)
        lang.setToolTip("語言：繁體中文／English（未實作）")
        lay.addWidget(lang)


class Canvas(QWidget):
    """Root background; paints soft shadows under child widgets marked shadow=True (variant A)."""

    M = 12  # shadow margin around a card

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self._cache: dict[tuple[int, int], QPixmap] = {}
        self.cards: list[QWidget] = []  # widgets that get a shadow (set once by the window)

    def _shadow(self, w: int, h: int) -> QPixmap:
        """Shadow bitmap per card size: painted once, then only blitted."""
        if (w, h) not in self._cache:
            pm = QPixmap(w + 2 * self.M, h + 2 * self.M)
            pm.fill(Qt.GlobalColor.transparent)
            sp = QPainter(pm)
            sp.setRenderHint(QPainter.RenderHint.Antialiasing)
            paint_shadow(sp, QRectF(self.M, self.M, w, h), 12)
            sp.end()
            self._cache[(w, h)] = pm
        return self._cache[(w, h)]

    def paintEvent(self, e) -> None:  # noqa: N802
        p = QPainter(self)
        p.fillRect(e.rect(), QColor(T["canvas"]))
        for w in self.cards:
            if w.isVisible():
                top_left = w.mapTo(self, w.rect().topLeft())
                area = QRectF(top_left.x() - self.M, top_left.y() - self.M, w.width() + 2 * self.M,
                              w.height() + 2 * self.M)
                if area.intersects(QRectF(e.rect())):
                    p.drawPixmap(area.topLeft(), self._shadow(w.width(), w.height()))


class LiveEntryDialog(QDialog):
    """Design mock of the live-mode entry (phase 1: nothing is sent; confirm only closes)."""

    def __init__(self, rows, parent=None) -> None:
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
        lay.addWidget(label("即時模式下，在目標視窗拖移會送命令給馬達。馬達以每秒最多 15° 跟隨（待確認），"
                            "放開滑鼠會停在當下位置並繼續出力。", "secondary", wrap=True))
        lay.addWidget(label("會送出命令的關節（是否接受由 driver 決定）", "section"))
        for joint, actual, target, note in rows:
            row = QHBoxLayout()
            name = QLabel(short(joint))
            name.setFont(theme.app_font(FS["body"], QFont.Weight.DemiBold))
            row.addWidget(name)
            vals = QLabel(f"實際 {actual}　→　目標 {target}")
            vals.setFont(theme.number_font(FS["body"], QFont.Weight.Normal))
            row.addWidget(vals, 1)
            row.addWidget(label(note, "caption"))
            lay.addLayout(row)
        gap = QHBoxLayout()
        gap.addWidget(label("目標與實際的差距", "section"))
        self.gap = Segmented([("sync", "目標＝實際（不動）"), ("ramp", "限速走過去")], "sync")  # safe default
        gap.addWidget(self.gap, 1)
        lay.addLayout(gap)
        lay.addWidget(rule())
        for key, value in (("硬度", "軟（Kp／Kd 數值待定）"), ("座標", "原始座標＋拖曳變化量（未標定，方向未套用）"),
                           ("跟隨", "每秒最多 15°（待確認），不超過 driver 的 max_velocity")):
            row = QHBoxLayout()
            k = label(key, "caption")
            k.setFixedWidth(40)
            row.addWidget(k)
            row.addWidget(label(value, "secondary", wrap=True), 1)
            lay.addLayout(row)
        warn = Chip("確認腳懸空、沒有承重，實體急停在手邊", "warning", "warn")
        lay.addWidget(warn)
        row = QHBoxLayout()
        cancel = QPushButton("取消")
        cancel.clicked.connect(self.reject)
        self.hold = HoldButton("按住 1 秒：進入即時")
        self.hold.setMinimumSize(220, 40)
        self.hold.confirmed.connect(self.accept)
        row.addStretch(1)
        row.addWidget(cancel)
        row.addWidget(self.hold)
        lay.addLayout(row)
        lay.addWidget(label("第一階段原型：確認後不會送出任何命令（MOCK）。", "reason"))


# ---- main window -------------------------------------------------------------------------------
class MainWindow(QMainWindow):
    def __init__(self, assets: RobotAssets, variant: str = "A") -> None:
        super().__init__()
        self.variant = variant
        self.assets = assets
        self.model = assets.model
        self.setWindowTitle("DEXMART 四足 — 姿勢控制（原型，MOCK）")
        self.setMinimumSize(1280, 720)
        self.joints = self.model.revolute
        self.target = {j: 0.0 for j in self.joints}  # page entry: URDF zero
        self.selected: str | None = None
        self.snap = mock_source.snapshot("normal")
        self.anchor: dict[str, tuple[float, float]] = {}  # joint -> (q_anchor, p_anchor), raw + delta frame
        self.anchored_once: set[str] = set()  # the automatic anchor is taken once per page entry
        self.linked = True
        self._build()
        self._shortcuts()
        self.apply(self.snap)

    # -- layout --
    def _build(self) -> None:
        a = self.variant == "A"
        root = Canvas()
        root.setObjectName("root")
        self.setCentralWidget(root)
        outer = QHBoxLayout(root)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)
        self.rail = NavRail(self.variant)
        outer.addWidget(self.rail)
        col = QVBoxLayout()
        col.setContentsMargins(0, 0, 0, 0)
        col.setSpacing(0)
        outer.addLayout(col, 1)
        self.status = StatusBar(self.variant)
        self.status.estopPressed.connect(self.software_estop)
        col.addWidget(self.status)
        self.live_banner = Banner("warning", "warn",
                                  "即時模式：在目標視窗拖移會送命令，馬達以每秒最多 15° 跟隨。　Esc 釋放　F12 急停",
                                  "回到預覽")
        self.estop_banner = Banner("danger", "lock",
                                   "軟體急停已鎖住（不是實體急停）：driver 會拒絕所有命令。重設要在確認安全後由操作員進行。",
                                   "重設急停…")
        col.addWidget(self.live_banner)
        col.addWidget(self.estop_banner)

        self.actual_view = RobotView(self.assets, draggable=False)
        self.target_view = RobotView(self.assets, draggable=True)
        self.target_view.set_background(T["scene_target_top"], T["scene_target_bottom"])
        self.target_view.share_camera(self.actual_view.camera)
        for v in (self.actual_view, self.target_view):
            v.jointClicked.connect(self.select)
            v.cameraChanged.connect(self._camera_moved)
        self.target_view.jointDragged.connect(self.set_target)

        toolbar = QWidget()
        tb = QHBoxLayout(toolbar)
        tb.setContentsMargins(0, 0, 0, 0)
        tb.setSpacing(SP["s"])
        self.views_seg = Segmented([(k, v) for k, v in QUICK_VIEW_LABELS.items()], "oblique")
        self.views_seg.changed.connect(self.quick_view)
        tb.addWidget(self.views_seg)
        tb.addSpacing(SP["s"])
        self.link_btn = QToolButton()
        self.link_btn.setCheckable(True)
        self.link_btn.setChecked(True)
        self.link_btn.setText("連動")
        self.link_btn.setIcon(theme.icon("link", T["text_secondary"], T["accent"]))
        self.link_btn.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        self.link_btn.setProperty("seg", True)
        self.link_btn.setProperty("first", True)
        self.link_btn.setProperty("last", True)
        self.link_btn.setToolTip("兩窗視角一起轉；按一下解除")
        self.link_btn.toggled.connect(self.set_linked)
        tb.addWidget(self.link_btn)
        tb.addStretch(1)
        self.presets = QToolButton()
        self.presets.setText("目標姿勢")
        self.presets.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
        pm = QMenu(self.presets)
        pm.addAction("回到零位（URDF）", self.reset_target)
        pm.addAction("站立（數值待定）").setEnabled(False)
        pm.addAction("趴下（數值待定）").setEnabled(False)
        self.presets.setMenu(pm)
        self.presets.setToolTip("只改目標預覽；確認後才由馬達限速走過去")
        tb.addWidget(self.presets)
        tb.addSpacing(SP["s"])
        self.mode_seg = Segmented([("preview", "預覽"), ("live", "即時")], "preview")
        self.mode_seg.buttons["live"].setEnabled(False)
        tb.addWidget(self.mode_seg)
        self.more = QToolButton()
        self.more.setIcon(theme.icon("more", T["text_secondary"]))
        self.more.setProperty("kind", "ghost")
        self.more.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
        self.menu = QMenu(self.more)
        self.menu.addAction("重設視角（斜前方）", lambda: self.quick_view("oblique"))
        grid = self.menu.addAction("顯示地面格線")
        grid.setCheckable(True)
        grid.setChecked(True)
        grid.toggled.connect(self._toggle_grid)
        self.menu.addSeparator()
        self.menu.addAction("截圖存證據（待設計）").setEnabled(False)
        self.more.setMenu(self.menu)
        self.more.setToolTip("更多")
        tb.addWidget(self.more)

        self.inspector = Inspector(self.joints)
        self.inspector.targetChanged.connect(self.set_target)
        self.inspector.jointChosen.connect(self.select)
        self.inspector.sync.clicked.connect(self.sync_target)
        self.status.release.clicked.connect(self.release)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(self.inspector)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)

        body = QHBoxLayout()
        body.setSpacing(SP["l"] if a else 0)
        if a:
            body.setContentsMargins(SP["l"], SP["m"], SP["l"], SP["l"])
            views_col = QVBoxLayout()
            views_col.setSpacing(SP["m"])
            views_col.addWidget(toolbar)
            pair = QHBoxLayout()
            pair.setSpacing(SP["l"])
            for v in (self.actual_view, self.target_view):
                card = QFrame()
                card.setProperty("card", True)
                card.setProperty("shadow", True)
                cl = QVBoxLayout(card)
                cl.setContentsMargins(1, 1, 1, 1)
                cl.addWidget(v)
                v.corner_radius = 11.0
                pair.addWidget(card, 1)
            views_col.addLayout(pair, 1)
            body.addLayout(views_col, 7)
            panel = QFrame()
            panel.setProperty("card", True)
            panel.setProperty("shadow", True)
            pl = QVBoxLayout(panel)
            pl.setContentsMargins(1, 1, 1, 1)
            pl.addWidget(scroll)
            panel.setMinimumWidth(320)
            panel.setMaximumWidth(400)
            body.addWidget(panel, 3)
            self.panel = panel
        else:
            body.setContentsMargins(0, 0, 0, 0)
            stage = QWidget()
            sl = QVBoxLayout(stage)
            sl.setContentsMargins(0, 0, 0, 0)
            sl.setSpacing(0)
            strip = QFrame()
            strip.setProperty("bar", "top")
            st = QHBoxLayout(strip)
            st.setContentsMargins(SP["m"], SP["s"], SP["m"], SP["s"])
            st.addWidget(toolbar)
            sl.addWidget(strip)
            pair = QHBoxLayout()
            pair.setSpacing(0)
            pair.addWidget(self.actual_view, 1)
            divider = QFrame()
            divider.setFixedWidth(1)
            divider.setStyleSheet(f"background: {T['border']};")
            pair.addWidget(divider)
            pair.addWidget(self.target_view, 1)
            sl.addLayout(pair, 1)
            body.addWidget(stage, 7)
            panel = QFrame()
            panel.setProperty("bar", "inspector")
            pl = QVBoxLayout(panel)
            pl.setContentsMargins(0, 0, 0, 0)
            pl.addWidget(scroll)
            panel.setMinimumWidth(320)
            panel.setMaximumWidth(380)
            body.addWidget(panel, 3)
            self.panel = panel
        col.addLayout(body, 1)
        root.cards = [w for w in root.findChildren(QFrame) if w.property("shadow")]
        self.reply = ReplyBar()
        col.addWidget(self.reply)

    def _shortcuts(self) -> None:
        for key, slot in ((Qt.Key.Key_Escape, self.release), (Qt.Key.Key_F12, self.software_estop)):
            sc = QShortcut(QKeySequence(key), self)
            sc.setContext(Qt.ShortcutContext.ApplicationShortcut)  # also inside dialogs and editors
            sc.activated.connect(slot)

    # -- state --
    def slot(self, joint: str):
        return self.snap.slots.get(joint)

    def fresh(self, joint: str) -> bool:
        s = self.slot(joint)
        return self.snap.connected and s is not None and s.online and s.position is not None

    def actual_angle(self, joint: str) -> float | None:
        """Displayed actual angle = q_anchor + (p - p_anchor); None without fresh data or without an anchor."""
        s = self.slot(joint)
        if not self.fresh(joint):
            self.anchor.pop(joint, None)  # a gap breaks the delta chain: re-anchor only on an operator action
            return None
        if joint not in self.anchor and joint not in self.anchored_once:
            self.anchor[joint] = (0.0, s.position)  # page entry: URDF zero <-> current raw p
            self.anchored_once.add(joint)
        if joint not in self.anchor:
            return None
        q_anchor, p_anchor = self.anchor[joint]
        return display_angle(s.position, q_anchor, p_anchor)

    def stale_seconds(self, joint: str) -> float | None:
        s = self.slot(joint)
        if not self.snap.connected:
            return self.snap.status_age
        if s is not None and s.motor_id is not None and not s.online:
            return s.feedback_age
        return None

    def preview_range(self, joint: str) -> tuple[float, float]:
        """Every joint is draggable in preview within its URDF limits."""
        j = self.model.joints[joint]
        return j.lower, j.upper

    def sendable_range(self, joint: str) -> tuple[float, float] | None:
        """Blue band only: None without fresh data and an anchor, without driver raw limits, or without overlap."""
        j, s = self.model.joints[joint], self.slot(joint)
        if s is None or self.actual_angle(joint) is None:
            return None
        return raw_delta_range(j.lower, j.upper, s.min_position, s.max_position, *self.anchor[joint])

    def apply(self, snap: mock_source.Snapshot) -> None:
        self.snap = snap
        self.status.show_status(snap)
        self.live_banner.setVisible(snap.live)
        self.estop_banner.setVisible(snap.estop_latched)
        self.reply.show_reply(snap.replies[-1] if snap.replies else None, snap.source)
        unknown = {j for j in self.joints if self.slot(j) is None or self.slot(j).motor_id is None}
        unaligned = [j for j in self.joints if self.fresh(j) and self.actual_angle(j) is None]
        stale = {j: s for j in self.joints if (s := self.stale_seconds(j)) is not None and j not in unknown}
        if not snap.connected:
            stale = {j: snap.status_age for j in self.joints if j not in unknown}
        actual = {j: a for j in self.joints if (a := self.actual_angle(j)) is not None}
        base = np.eye(4)
        if snap.imu_rpy_deg is not None:  # PROVISIONAL: IMU mounting vs body axes is UNKNOWN (REP-103 assumed)
            roll, pitch = (math.radians(v) for v in snap.imu_rpy_deg[:2])
            c = self.assets.centre
            shift, back = np.eye(4), np.eye(4)
            shift[:3, 3], back[:3, 3] = c, -c
            base = shift @ axis_angle(np.array([1.0, 0, 0]), pitch) @ axis_angle(np.array([0, -1.0, 0]), roll) @ back
        self.actual_view.set_pose(actual, base)
        no_motor = [short(j) for j in self.joints if self.slot(j) is not None and self.slot(j).motor_id is None]
        no_slot = [short(j) for j in self.joints if self.slot(j) is None]
        parts = ([f"{'、'.join(no_motor)}（無馬達）"] if no_motor else []) + \
                ([f"{'、'.join(no_slot)}（無 slot）"] if no_slot else [])
        self.actual_view.notes = [("無回授：" + part, "neutral") for part in reversed(parts)]
        if unaligned:
            self.actual_view.notes.insert(0, (f"需重新對齊：{'、'.join(short(j) for j in unaligned)}（按「目標＝實際」）",
                                              "caution"))
        self.actual_view.offline_text = "" if snap.connected else \
            f"離線：沒有 /motor_status {snap.status_age:.1f} 秒，實際姿勢未知"
        if snap.connected:
            self.actual_view.notes = [(f"{short(j)} 無資料 {sec:.1f} 秒", "stale") for j, sec in stale.items()] \
                + self.actual_view.notes
        last = snap.replies[-1] if snap.replies else None
        self.target_view.rejected = {} if not last or last[3] else {mock_source.urdf_joint(last[2]): last[4]}
        self.mode_seg.buttons["live"].setEnabled(snap.live)
        self.mode_seg.buttons["live" if snap.live else "preview"].setChecked(True)
        self.actual_view.title, self.actual_view.subtitle = "實際", "只能看・回授"
        self.actual_view.badges = [("原始座標，未標定", "caution"), ("暫定姿態 PROVISIONAL", "caution")]
        if snap.imu_rpy_deg is None:
            self.actual_view.corner_text, self.actual_view.corner_kind = f"IMU 無資料 {snap.imu_age:.1f} 秒・機身回正", "stale"
        else:
            r, p, _ = snap.imu_rpy_deg
            self.actual_view.corner_text, self.actual_view.corner_kind = f"Roll {r:+.1f}°　Pitch {p:+.1f}°", "neutral"
        self.target_view.title, self.target_view.subtitle = "目標", "拖移關節轉動・從 URDF 零位開始"
        self.target_view.badges = [("即時：拖移會送命令", "warning")] if snap.live else [
            ("預覽：不送命令", "accent"), ("即時需 driver 連線、硬度數值", "neutral")]
        self.target_view.frame_kind = "warning" if snap.live else None
        self._unknown, self._stale, self._actual = unknown | set(unaligned), stale, actual
        self._refresh_selection()

    def _refresh_selection(self, light: bool = False) -> None:
        """``light``: only the target angle of the selected joint changed (drag path)."""
        sel = self.selected
        at_limit = set()
        if sel:
            lo, hi = self.preview_range(sel)
            if abs(self.target[sel] - lo) < 1e-6 or abs(self.target[sel] - hi) < 1e-6:
                at_limit.add(sel)
        if not light:
            self.actual_view.set_state(selected=sel, stale=self._stale, unknown=self._unknown)
            self.target_view.limits = {j: self.preview_range(j) for j in self.joints}
        if not light or at_limit != self.target_view.at_limit:
            self.target_view.set_state(selected=sel, at_limit=at_limit)
        self.target_view.set_pose(self.target)
        if sel is None:
            self.inspector.show_joint(None, None, None, None, None, None, False, None)
            return
        self.inspector.show_joint(sel, self.slot(sel), self.preview_range(sel), self.sendable_range(sel),
                                  self._actual.get(sel), self.target[sel], sel in at_limit, self._stale.get(sel))

    # -- actions --
    def select(self, joint) -> None:
        self.selected = joint
        self._refresh_selection()

    def set_target(self, joint: str, value: float) -> None:
        """Preview only: changes the target pose, never sends (phase 2 sends through one commit path)."""
        self.target[joint] = clamp(value, *self.preview_range(joint))  # raises on NaN/inf
        light = joint == self.selected
        self.selected = joint
        self._refresh_selection(light)

    def sync_target(self) -> None:
        """「目標＝實際」: target := actual, or after a data gap re-anchor so that actual := target."""
        j = self.selected
        if not j or not self.fresh(j):
            return
        if self.actual_angle(j) is None:
            self.anchor[j] = (self.target[j], self.slot(j).position)
            self.apply(self.snap)
        else:
            self.set_target(j, self.actual_angle(j))

    def reset_target(self) -> None:
        self.target = {j: 0.0 for j in self.joints}
        self._refresh_selection()

    def release(self) -> None:
        """Esc (global). Phase 1 holds nothing, so this does nothing; in phase 2 (app.py on_esc) every holding joint
        returns to URDF 0 and keeps holding (an Enable still unanswered is cancelled with a Disable); otherwise only 「放掉力矩」 and F12 send Disable. It never closes a dialog."""

    def software_estop(self) -> None:
        """F12. Phase 1: display only (MOCK); the live design calls /motor/e_stop."""
        snap = self.snap
        snap.estop_latched = True
        snap.replies = [(time.strftime("%H:%M:%S.000"), *mock_source.estop_reply(snap.backend, snap.tx_policy))]
        self.apply(snap)

    def quick_view(self, name: str) -> None:
        self.views_seg.buttons[name].setChecked(True)
        self.actual_view.set_quick_view(name)
        if not self.linked:
            self.target_view.set_quick_view(name)

    def set_linked(self, on: bool) -> None:
        self.linked = on
        self.link_btn.setText("連動" if on else "獨立")
        self.link_btn.setIcon(theme.icon("link" if on else "unlink", T["text_secondary"], T["accent"]))
        if on:
            self.target_view._preset = self.actual_view._preset  # no surprise re-framing on the next resize
        self.target_view.share_camera(self.actual_view.camera if on else None)

    def _camera_moved(self) -> None:
        if self.linked:
            if getattr(self.sender(), "_preset", "") is None:  # user moved the shared camera: stop refitting
                self.actual_view._preset = self.target_view._preset = None
            self.actual_view.request_render()
            self.target_view.request_render()

    def _toggle_grid(self, on: bool) -> None:
        for v in (self.actual_view, self.target_view):
            v.grid_actor.SetVisibility(on)
            v.request_render()

    def render_views_now(self) -> None:
        for v in (self.actual_view, self.target_view):
            v.render_now()


# ---- offscreen helpers (screenshots, measurements, sweep) ---------------------------------------
def make_app(dark: bool = False) -> QApplication:
    app = QApplication.instance() or QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    app.setPalette(theme.forced_dark_palette() if dark else theme.light_palette())
    theme.register_qss_images()
    app.setFont(theme.app_font())
    app.setStyleSheet(theme.qss())
    return app


def settle(app: QApplication, win: MainWindow | None = None) -> None:
    for _ in range(3):
        app.processEvents()
    if win is not None:
        win.render_views_now()
        app.processEvents()


def shot(win: MainWindow, path: Path) -> None:
    app = QApplication.instance()
    settle(app, win)
    win.grab().save(str(path))


def frame_stats(values: list[float]) -> str:
    v = sorted(values)
    return f"median {statistics.median(v):.1f} ms, p95 {v[int(0.95 * (len(v) - 1))]:.1f} ms (n={len(v)})"


def measure(app: QApplication, assets: RobotAssets, variant: str, sizes: list[tuple[int, int]]) -> None:
    for w, h in sizes:
        t0 = time.perf_counter()  # warm: Qt, VTK and the meshes are already loaded in this process
        win = MainWindow(assets, variant)
        win.resize(w, h)
        win.show()
        win.select("FR_calf_joint")
        settle(app, win)
        warm_ms = (time.perf_counter() - t0) * 1e3
        tv, av = win.target_view, win.actual_view
        for v in (tv, av):
            v.timings.clear()
            v._paint_ms.clear()
        # orbit: camera change re-renders both linked views
        for i in range(120):
            tv.camera.Azimuth(1.5)
            for v in (av, tv):
                v.render_now()
                v.repaint()
        res = {name: v.timings[:] for name, v in (("actual", av), ("target", tv))}
        paint = av._paint_ms[:] + tv._paint_ms[:]
        print(f"[{variant} {w}x{h}] view size {tv.width()}x{tv.height()} px (DPR {tv.devicePixelRatioF():g}); "
              f"warm load (new window + first frame of both views, meshes already loaded): {warm_ms:.0f} ms")
        for name, t in res.items():
            print(f"  orbit {name}: render {frame_stats([x['render_ms'] for x in t])}; "
                  f"readback {frame_stats([x['readback_ms'] for x in t])}; "
                  f"total {frame_stats([x['render_ms'] + x['readback_ms'] for x in t])}")
        print(f"  paint (image + overlays, both views): {frame_stats(paint)}")
        # proxy for approach (a): render only, no readback, same context
        only = []
        for i in range(60):
            tv.camera.Azimuth(1.5)
            t0 = time.perf_counter()
            tv.rw.Render()
            tv.rw.WaitForCompletion()
            only.append((time.perf_counter() - t0) * 1e3)
        print(f"  render only, no readback (proxy for approach a): {frame_stats(only)}")
        # drag: joint angle change -> FK + matrices + target render + readback + paint
        tv.timings.clear()
        steps = []
        pts = vtk_to_numpy(assets.poly["FR_calf"].GetPoints().GetData())
        vertex = pts[np.argmin(np.linalg.norm(pts - pts.mean(0), axis=1))]
        pos = tv.project((tv.frames["FR_calf"] @ np.append(vertex, 1.0))[:3])
        t0 = time.perf_counter()
        link, point = tv.pick(pos)
        pick_ms = (time.perf_counter() - t0) * 1e3
        local = np.linalg.inv(tv.frames[link]) @ np.append(point, 1.0) if link else None
        for i in range(120):
            t0 = time.perf_counter()
            if local is not None:
                angle = tv.drag_angle("FR_calf_joint", link, local, (2.0, 1.0 if i % 40 < 20 else -1.0))
            else:
                angle = math.sin(i / 10) * 0.5
            win.set_target("FR_calf_joint", angle)
            tv.render_now()
            tv.repaint()
            steps.append((time.perf_counter() - t0) * 1e3)
        print(f"  pick on the FR_calf mesh: link={link} {pick_ms:.1f} ms")
        print(f"  drag step (angle + FK + render + readback + paint, target view): {frame_stats(steps)}")
        win.close()
        win.deleteLater()
        app.processEvents()


def sweep_sheet(app: QApplication, assets: RobotAssets, path: Path) -> None:
    """Each revolute joint at lower / zero / upper. Hips seen from the front (front legs) or the rear (rear
    legs); thigh and calf from the leg's own side, so the swept leg is nearest to the camera."""
    cell_w, cell_h, label_w, head_h = 250, 180, 170, 44
    joints = assets.model.revolute
    order = [j for leg in ("FR", "FL", "RR", "RL") for j in joints if j.startswith(leg)]
    sheet = QImage(label_w + 3 * cell_w, head_h + len(order) * cell_h, QImage.Format.Format_RGB32)
    sheet.fill(QColor(T["surface"]))
    p = QPainter(sheet)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    p.setFont(theme.app_font(FS["body"], QFont.Weight.DemiBold))
    p.setPen(QColor(T["text"]))
    for i, head in enumerate(("下限 lower", "零位 0", "上限 upper")):
        p.drawText(QRectF(label_w + i * cell_w, 0, cell_w, head_h), Qt.AlignmentFlag.AlignCenter, head)
    view = RobotView(assets, draggable=False)
    view.resize(cell_w, cell_h)
    view.show_joint_label = False  # the cell title already carries the angle; a chip would hide the leg
    for row, joint in enumerate(order):
        j = assets.model.joints[joint]
        leg = joint[:2]
        if joint.endswith("hip_joint"):
            preset = "front" if leg in ("FR", "FL") else "rear"
        else:
            preset = "side" if leg in ("FR", "RR") else "left"
        view.set_quick_view(preset)
        view.set_state(selected=joint)
        y = head_h + row * cell_h
        p.setFont(theme.app_font(FS["body"], QFont.Weight.DemiBold))
        p.setPen(QColor(T["text"]))
        p.drawText(QRectF(12, y + 40, label_w - 16, 24), Qt.AlignmentFlag.AlignLeft, short(joint))
        p.setFont(theme.app_font(FS["caption"]))
        p.setPen(QColor(T["text_tertiary"]))
        side = {"front": "前視（畫面左＝機器狗右）", "rear": "後視（畫面右＝機器狗右）",
                "side": "右側視（畫面右＝前）", "left": "左側視（畫面左＝前）"}[preset]
        p.drawText(QRectF(12, y + 66, label_w - 16, 60), Qt.AlignmentFlag.AlignLeft | Qt.TextFlag.TextWordWrap,
                   f"軸 {tuple(int(a) for a in j.axis)}\n{side}\n{math.degrees(j.lower):+.0f}° / {math.degrees(j.upper):+.0f}°")
        for col, q in enumerate((j.lower, 0.0, j.upper)):
            view.title = f"{math.degrees(q):+.0f}°"
            view.subtitle = ""
            view.set_pose({joint: q})
            view.render_now()
            p.drawImage(QPointF(label_w + col * cell_w, y), view.grab().toImage())
        p.setPen(QPen(QColor(T["border"]), 1))
        p.drawLine(QPointF(0, y), QPointF(sheet.width(), y))
    p.end()
    sheet.save(str(path))


STATE_SHEET = [  # (state, caption, pieces, select, target)
    ("normal", "原始座標，未標定・暫定姿態（PROVISIONAL）・無回授的關節", ("actual_view", "panel"),
     "FR_calf_joint", "FR_calf_joint=20"),
    ("stale", "回授中斷：淡化＋虛線框＋「無資料 3.2 秒」（RR_calf；MOCK：socketcan、FD_ONLY 安全輪詢中）",
     ("status", "actual_view"), "", ""),
    ("offline", "離線：沒有 /motor_status（整窗無資料）", ("status", "actual_view"), "FR_calf_joint", ""),
    ("estop", "軟體急停已鎖住（不是實體急停）；回覆列是 /motor/e_stop 的回覆（MOCK）",
     ("status", "estop_banner", "reply"), "FR_calf_joint", ""),
    ("rejected", "命令被拒：即時模式第一次拖 FR_thigh 時 Enable 被拒，回覆列顯示 driver 原文（MOCK）",
     ("live_banner", "target_view", "reply"), "FR_thigh_joint", "FR_thigh_joint=8"),
    ("live", "即時模式：橙色橫幅＋目標窗橙框（MOCK：socketcan、TX FD_ONLY，driver 拒絕 Enable）",
     ("status", "live_banner", "target_view", "reply"), "FR_calf_joint", "FR_calf_joint=20"),
    ("imu_none", "IMU 無資料：機身回正，角落標示", ("status", "actual_view"), "", ""),
    ("loading", "載入中", ("actual_view",), "", ""),
]


def states_sheet(app: QApplication, assets: RobotAssets, variant: str, path: Path) -> None:
    cells = []
    for state, caption, pieces, select, target in STATE_SHEET:
        win = MainWindow(assets, variant)
        win.resize(1366, 768)
        win.show()
        for item in filter(None, target.split(",")):
            joint, value = item.split("=")
            win.set_target(joint, math.radians(float(value)))
        win.select(select or None)
        win.apply(mock_source.snapshot(state))
        if state == "loading":
            win.actual_view.loading = True
        settle(app, win)
        images = []
        for name in pieces:
            img = getattr(win, name).grab().toImage()
            if img.width() > 860:
                img = img.copy(0, 0, 860, img.height())
            images.append(img)
        cells.append((caption, images))
        win.close()
        win.deleteLater()
        app.processEvents()
    pad, cap_h, col_w = 20, 34, 880
    def side_by_side(imgs) -> bool:
        return sum(i.width() + 8 for i in imgs) <= col_w

    heights = [cap_h + (max(i.height() for i in imgs) if side_by_side(imgs) else sum(i.height() + 8 for i in imgs))
               for _, imgs in cells]
    rows = [max(heights[i:i + 2]) for i in range(0, len(cells), 2)]
    sheet = QImage(pad + 2 * (col_w + pad), pad + sum(h + pad for h in rows), QImage.Format.Format_RGB32)
    sheet.fill(QColor(T["canvas"]))
    p = QPainter(sheet)
    y = pad
    for r, row_h in enumerate(rows):
        for c in range(2):
            idx = 2 * r + c
            if idx >= len(cells):
                break
            caption, imgs = cells[idx]
            x = pad + c * (col_w + pad)
            p.setFont(theme.app_font(FS["body"], QFont.Weight.DemiBold))
            p.setPen(QColor(T["text"]))
            p.drawText(QRectF(x, y, col_w, cap_h - 8), Qt.AlignmentFlag.AlignVCenter, caption)
            xx, yy = x, y + cap_h
            for img in imgs:
                p.drawImage(QPointF(xx, yy), img)
                if side_by_side(imgs):
                    xx += img.width() + 8
                else:
                    yy += img.height() + 8
        y += row_h + pad
    p.end()
    sheet.save(str(path))


def controls_probe(app: QApplication) -> QWidget:
    """Every remaining widget type the theme claims to cover, normal and disabled, for the dark-palette diff."""
    probe = QWidget()
    probe.setObjectName("root")
    lay = QVBoxLayout(probe)
    lay.setContentsMargins(SP["l"], SP["l"], SP["l"], SP["l"])
    lay.setSpacing(SP["s"])
    row = QHBoxLayout()
    for enabled in (True, False):
        sb = QSpinBox()
        sb.setValue(12)
        sb.setEnabled(enabled)
        row.addWidget(sb)
    edit = QLineEdit("可編輯文字")
    edit.selectAll()
    row.addWidget(edit)
    lay.addLayout(row)
    row = QHBoxLayout()
    for text, kind, enabled in (("一般", None, True), ("主要", "primary", True), ("停用", None, False)):
        b = QPushButton(text)
        if kind:
            b.setProperty("kind", kind)
        b.setEnabled(enabled)
        row.addWidget(b)
    lay.addLayout(row)
    row = QHBoxLayout()
    for text, checked, enabled in (("勾選", True, True), ("未勾選", False, True), ("停用", True, False)):
        c = QCheckBox(text)
        c.setChecked(checked)
        c.setEnabled(enabled)
        row.addWidget(c)
    combo = QComboBox()
    combo.addItem("停用的下拉")
    combo.setEnabled(False)
    row.addWidget(combo)
    lay.addLayout(row)
    readout = Readout("目標（雙擊後的輸入框）", editable=True)
    readout.set(0.349, "+0.349 rad")
    lay.addWidget(readout)
    scroll = QScrollArea()
    scroll.setFixedHeight(70)
    scroll.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOn)
    tall = QLabel("\n".join(f"捲動內容第 {i} 行" for i in range(12)))
    scroll.setWidget(tall)
    lay.addWidget(scroll)
    probe.resize(440, 330)
    probe.show()
    settle(app)
    readout.mouseDoubleClickEvent(None)  # open the inline editor
    settle(app)
    return probe


def popups_sheet(app: QApplication, win: MainWindow, path: Path) -> None:
    """Combo popup, menu, tooltip and the live-entry dialog: grab() of the main window misses them."""
    images = []
    win.inspector.combo.showPopup()
    settle(app)
    images.append(("下拉清單", win.inspector.combo.view().window().grab().toImage()))
    win.inspector.combo.hidePopup()
    win.menu.popup(win.more.mapToGlobal(win.more.rect().bottomLeft()))
    settle(app)
    images.append(("選單", win.menu.grab().toImage()))
    win.menu.hide()
    QToolTip.showText(win.status.stop.mapToGlobal(win.status.stop.rect().center()), win.status.stop.toolTip(),
                      win.status.stop)
    settle(app)
    tips = [w for w in QApplication.topLevelWidgets() if w.metaObject().className() == "QTipLabel" and w.isVisible()]
    if tips:
        images.append(("提示", tips[0].grab().toImage()))
    QToolTip.hideText()
    rows = [("FR_calf_joint", "+0.0°", "+20.0°", "slot 6・ID 6"), ("FR_hip_joint", "+0.0°", "+8.0°", "slot 4・ID 4")]
    dlg = LiveEntryDialog(rows, win)
    dlg.hold.progress = 0.6
    dlg.adjustSize()
    images.append(("進入即時模式（按住 60%）", dlg.grab().toImage()))
    images.append(("其他控件（含停用）", controls_probe(app).grab().toImage()))
    pad = 24
    width = sum(img.width() for _, img in images) + pad * (len(images) + 1)
    height = max(img.height() for _, img in images) + 60
    sheet = QImage(width, height, QImage.Format.Format_RGB32)
    sheet.fill(QColor(T["canvas"]))
    p = QPainter(sheet)
    x = pad
    for title, img in images:
        p.setFont(theme.app_font(FS["caption"], QFont.Weight.DemiBold))
        p.setPen(QColor(T["text_secondary"]))
        p.drawText(QRectF(x, 8, img.width() + 100, 24), Qt.AlignmentFlag.AlignLeft, title)
        p.drawImage(QPointF(x, 40), img)
        x += img.width() + pad
    p.end()
    sheet.save(str(path))


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Phase-1 HMI prototype (MOCK data only, no ROS, no CAN)")
    ap.add_argument("--variant", choices=("A", "B"), default="A")
    ap.add_argument("--size", default="1366x768")
    ap.add_argument("--state", default="normal",
                    choices=("normal", "stale", "offline", "estop", "rejected", "live", "imu_none", "loading"))
    ap.add_argument("--select", default="FR_calf_joint", help="joint to select ('' for none)")
    ap.add_argument("--target", default="", help="joint=deg,... preview target, e.g. FR_calf_joint=20")
    ap.add_argument("--view", default="oblique", choices=tuple(QUICK_VIEW_LABELS))
    ap.add_argument("--dark", action="store_true", help="force a dark desktop palette (theme leak check)")
    ap.add_argument("--shot", type=Path, help="save a screenshot and exit")
    ap.add_argument("--popups", type=Path, help="save combo/menu/tooltip/dialog sheet and exit")
    ap.add_argument("--sweep", type=Path, help="save the joint-sweep contact sheet and exit")
    ap.add_argument("--states-sheet", type=Path, help="save the states sheet (1366x768 crops) and exit")
    ap.add_argument("--measure", action="store_true", help="print load and frame timings and exit")
    args = ap.parse_args(argv)

    app = make_app(args.dark)
    t_app = time.perf_counter()
    assets = RobotAssets()
    t_assets = time.perf_counter()
    if args.sweep:
        sweep_sheet(app, assets, args.sweep)
        return 0
    if args.states_sheet:
        states_sheet(app, assets, args.variant, args.states_sheet)
        return 0
    w, h = (int(v) for v in args.size.split("x"))
    win = MainWindow(assets, args.variant)
    win.resize(w, h)
    win.show()
    for item in filter(None, args.target.split(",")):
        joint, deg = item.split("=")
        win.set_target(joint, math.radians(float(deg)))
    win.select(args.select or None)
    win.quick_view(args.view)
    snap = mock_source.snapshot(args.state)
    win.anchor, win.anchored_once = {}, set()  # page entry happens with the chosen mock state
    win.apply(snap)
    if args.state == "loading":
        for v in (win.actual_view, win.target_view):
            v.loading = True
    settle(app, win)
    t_first = time.perf_counter()
    if args.measure:
        print(f"cold/warm load (this process): imports {(T_IMPORTS - T0) * 1e3:.0f} ms, QApplication "
              f"{(t_app - T_IMPORTS) * 1e3:.0f} ms, assets {(t_assets - t_app) * 1e3:.0f} ms "
              f"({assets.triangles} triangles), window + first frame of both views "
              f"{(t_first - t_assets) * 1e3:.0f} ms, total to first frame {(t_first - T0) * 1e3:.0f} ms")
        print(f"GL: {win.target_view.rw.GetClassName()}")
        win.close()
        measure(app, assets, args.variant, [(1366, 768), (1920, 1080)])
        return 0
    if args.popups:
        popups_sheet(app, win, args.popups)
        return 0
    if args.shot:
        shot(win, args.shot)
        return 0
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
