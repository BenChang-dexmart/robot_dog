"""Shared painted widgets for the HMI (no VTK import, so the main window opens even when 3D cannot).

Every widget paints with theme tokens or is covered by theme.qss(); none reads the desktop palette.
"""

from __future__ import annotations

import math
import time

from PySide6.QtCore import QPointF, QRectF, QSize, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import (
    QButtonGroup, QFrame, QHBoxLayout, QLabel, QLineEdit, QPushButton, QSizePolicy, QToolButton, QVBoxLayout, QWidget)

from . import mock_source, theme
from .theme import FS, SP, T
from .urdf_model import clamp

def deg(rad: float, digits: int = 1) -> str:
    """Signed degrees with a real minus sign (U+2212) for display."""
    return f"{math.degrees(rad):+.{digits}f}°".replace("-", "−")


def short(joint: str) -> str:
    return joint.removesuffix("_joint")


def joint_zh(joint: str) -> str:
    leg, part = short(joint).split("_")
    return f"{mock_source.LEG_ZH[leg]}腿・{mock_source.PART_ZH[part]}"


# ---- small painted widgets (they never read the palette) ----------------------------------------
class Chip(QWidget):
    def __init__(self, text: str = "", kind: str = "neutral", icon: str | None = None, parent=None) -> None:
        super().__init__(parent)
        self._text, self._kind, self._icon = text, kind, icon
        self.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)

    def set(self, text: str, kind: str = "neutral", icon: str | None = None) -> None:
        if (text, kind, icon) == (self._text, self._kind, self._icon):
            return                                   # refresh() sets every chip at 20 Hz: no-op when unchanged
        old = self.sizeHint()
        self._text, self._kind, self._icon = text, kind, icon
        if self.sizeHint() != old:
            self.updateGeometry()                    # relayout only when the width really changes
        self.update()

    def sizeHint(self) -> QSize:  # noqa: N802
        return QSize(math.ceil(theme.chip_width(self._text, self._icon)), theme.CHIP_H)

    def paintEvent(self, _event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        theme.paint_chip(p, 0, 0, self._text, self._kind, self._icon, self.devicePixelRatioF())


def label(text: str, role: str | None = None, wrap: bool = False) -> QLabel:
    w = QLabel(text)
    if role:
        w.setProperty("role", role)
    w.setWordWrap(wrap)
    return w


def info_tip(tip: str) -> QLabel:
    """Small (i) mark whose tooltip carries the explanation that used to be on screen (painted icon, no palette)."""
    w = QLabel()
    w.setPixmap(theme.icon_pixmap("info", T["text_tertiary"], 16, 2.0))
    w.setToolTip(tip)
    w.setCursor(Qt.CursorShape.WhatsThisCursor)
    return w


def rule() -> QFrame:
    f = QFrame()
    f.setProperty("rule", "h")
    return f


class Segmented(QWidget):
    changed = Signal(str)

    def __init__(self, items: list[tuple[str, str]], current: str, expand: bool = False, parent=None) -> None:
        super().__init__(parent)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)
        self.group = QButtonGroup(self)
        self.buttons: dict[str, QToolButton] = {}
        for i, (key, text) in enumerate(items):
            b = QToolButton()
            b.setText(text)
            b.setCheckable(True)
            b.setProperty("seg", True)
            b.setProperty("first", i == 0)
            b.setProperty("last", i == len(items) - 1)
            b.setChecked(key == current)
            b.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
            self.group.addButton(b)
            b.clicked.connect(lambda _=False, k=key: self.changed.emit(k))
            if expand:
                b.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
            lay.addWidget(b)
            self.buttons[key] = b
        if not expand:
            lay.addStretch(1)


class JointSlider(QWidget):
    """URDF range track, sendable band (raw limits shifted by the anchor), actual marker, target thumb."""

    targetChanged = Signal(float)

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(64)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.lo, self.hi = -1.0, 1.0
        self.band: tuple[float, float] | None = None
        self.actual: float | None = None
        self.target = 0.0
        self.at_limit = False
        self.enabled_reason = ""

    def configure(self, lo, hi, band, actual, target, at_limit) -> None:
        self.lo, self.hi, self.band, self.actual, self.target, self.at_limit = lo, hi, band, actual, target, at_limit
        self.update()

    def _x(self, v: float) -> float:
        m = 14.0
        return m + (v - self.lo) / (self.hi - self.lo) * (self.width() - 2 * m)

    def _v(self, x: float) -> float:
        m = 14.0
        return self.lo + (x - m) / max(self.width() - 2 * m, 1) * (self.hi - self.lo)

    def _emit(self, x: float) -> None:  # preview: the whole URDF range; the band is information only
        self.targetChanged.emit(clamp(self._v(x), self.lo, self.hi))

    def mousePressEvent(self, e) -> None:  # noqa: N802
        self._emit(e.position().x())

    def mouseMoveEvent(self, e) -> None:  # noqa: N802
        self._emit(e.position().x())

    def keyPressEvent(self, e) -> None:  # noqa: N802
        step = math.radians(1.0) * (1 if e.key() == Qt.Key.Key_Right else -1 if e.key() == Qt.Key.Key_Left else 0)
        if step:
            self.targetChanged.emit(clamp(self.target + step, self.lo, self.hi))
        else:
            super().keyPressEvent(e)

    def paintEvent(self, _e) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        cy = 26.0
        x0, x1 = self._x(self.lo), self._x(self.hi)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor(T["surface_sunken"]))
        p.drawRoundedRect(QRectF(x0, cy - 3, x1 - x0, 6), 3, 3)
        if self.band:
            b0, b1 = self._x(self.band[0]), self._x(self.band[1])
            p.setBrush(QColor(T["accent_subtle"]))
            p.setPen(QPen(QColor(T["accent"]), 1))
            p.drawRoundedRect(QRectF(b0, cy - 5, b1 - b0, 10), 5, 5)
        p.setPen(QPen(QColor(T["border_strong"]), 1))
        zx = self._x(0.0)
        p.drawLine(QPointF(zx, cy - 9), QPointF(zx, cy + 9))
        if self.actual is not None:
            ax = self._x(min(self.hi, max(self.lo, self.actual)))
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QColor(T["text_secondary"]))
            p.drawPolygon([QPointF(ax, cy + 7), QPointF(ax - 6, cy + 15), QPointF(ax + 6, cy + 15)])
        tx = self._x(self.target)
        p.setPen(QPen(QColor(T["surface"]), 2.5))
        p.setBrush(QColor(T["warning" if self.at_limit else "accent"]))
        p.drawEllipse(QPointF(tx, cy), 8.5, 8.5)
        if self.hasFocus():
            p.setPen(QPen(QColor(T["accent"]), 2))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawEllipse(QPointF(tx, cy), 12, 12)
        p.setFont(theme.number_font(FS["caption"], QFont.Weight.Normal))
        p.setPen(QColor(T["text_tertiary"]))
        h = self.height()
        p.drawText(QRectF(0, h - 18, 120, 18), Qt.AlignmentFlag.AlignLeft, deg(self.lo))
        p.drawText(QRectF(self.width() - 120, h - 18, 120, 18), Qt.AlignmentFlag.AlignRight, deg(self.hi))
        p.drawText(QRectF(zx - 30, h - 18, 60, 18), Qt.AlignmentFlag.AlignHCenter, "0°")


class Readout(QWidget):
    """Caption, big degrees, small rad. ``editable`` turns into a line edit on double click."""

    edited = Signal(float)

    def __init__(self, caption: str, editable: bool = False, px: int = FS["value"], parent=None) -> None:
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(2)
        self.caption = label(caption, "caption")
        self.value = QLabel("—")
        self.value.setFont(theme.number_font(px, QFont.Weight.Medium))
        self.value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.sub = label("", "caption")
        self.editor = QLineEdit()
        self.editor.setFont(theme.number_font(FS["title"]))
        self.editor.hide()
        self.editor.returnPressed.connect(self._commit)
        self.editor.editingFinished.connect(self._close)
        for w in (self.caption, self.value, self.editor, self.sub):
            lay.addWidget(w)
        self.editable = editable
        if editable:
            self.value.setToolTip("雙擊可輸入角度（度）")

    def set(self, rad: float | None, sub: str = "", stale: bool = False) -> None:
        self.value.setText("—" if rad is None else deg(rad))
        if self.value.property("stale") != stale:  # restyle only on change (setStyleSheet is slow)
            self.value.setProperty("stale", stale)
            self.value.setStyleSheet(f"color: {T['stale'] if stale else T['text']}; background: transparent;")
        self.sub.setText(sub)
        self.sub.setVisible(bool(sub))   # no empty line under the number in the normal case

    def mouseDoubleClickEvent(self, _e) -> None:  # noqa: N802
        if not self.editable:
            return
        self.editor.setText(self.value.text().rstrip("°"))
        self.value.hide()
        self.editor.show()
        self.editor.setFocus()
        self.editor.selectAll()

    def _commit(self) -> None:
        try:
            value = math.radians(float(self.editor.text().replace("°", "").replace("−", "-")))
            if not math.isfinite(value):  # float() accepts "nan" and "inf"
                raise ValueError(value)
            self.edited.emit(value)
        except ValueError:
            self.sub.setText("請輸入數字（度）")
        self._close()

    def _close(self) -> None:
        self.editor.hide()
        self.value.show()


class Banner(QFrame):
    def __init__(self, kind: str, icon: str, text: str, action: str | None = None, parent=None) -> None:
        super().__init__(parent)
        bg, fg, edge = {"warning": ("warning_subtle", "warning_text", "warning"),
                        "danger": ("danger_subtle", "danger_text", "danger")}[kind]
        self.setStyleSheet(f"QFrame {{ background: {T[bg]}; border: none; border-left: 4px solid {T[edge]}; }}"
                           f"QLabel {{ color: {T[fg]}; background: transparent; border: none; }}")
        lay = QHBoxLayout(self)
        lay.setContentsMargins(SP["m"], SP["s"], SP["m"], SP["s"])
        ic = QLabel()
        ic.setPixmap(theme.icon_pixmap(icon, T[fg], 18, 2.0))
        lay.addWidget(ic)
        self.msg = QLabel(text)
        self.msg.setFont(theme.app_font(FS["body"], QFont.Weight.Medium))
        self.msg.setWordWrap(True)
        self.msg.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        lay.addWidget(self.msg, 1)
        self.action: QWidget | None = None
        if action:
            self.action = QPushButton(action)
            lay.addWidget(self.action)

    def set_action(self, widget: QWidget) -> None:
        """Replace the plain action button (e.g. by a HoldButton)."""
        if self.action is not None:
            self.action.setParent(None)
        self.action = widget
        self.layout().addWidget(widget)


class HoldButton(QPushButton):
    """Press and hold the LEFT button for ``hold_s`` to confirm; the fill shows progress.

    Releasing early, leaving the button or losing the press cancels. The inherited ``clicked`` signal is never
    emitted (press/release are not passed to QPushButton), so a click or the space bar can never confirm.
    """

    confirmed = Signal()

    def __init__(self, text: str, hold_s: float = 1.0, kind: str = "warning", parent=None) -> None:
        super().__init__(text, parent)
        self.hold_s, self.progress, self.kind = hold_s, 0.0, kind
        self._t = QTimer(self)
        self._t.setInterval(16)
        self._t.timeout.connect(self._tick)
        self._start = 0.0
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)

    def _cancel(self) -> None:
        self._t.stop()
        self.progress = 0.0
        self.update()

    def mousePressEvent(self, e) -> None:  # noqa: N802
        if e.button() == Qt.MouseButton.LeftButton and self.isEnabled():
            self._start = time.perf_counter()
            self._t.start()
        e.accept()

    def mouseReleaseEvent(self, e) -> None:  # noqa: N802
        self._cancel()
        e.accept()

    def leaveEvent(self, e) -> None:  # noqa: N802
        self._cancel()
        super().leaveEvent(e)

    def keyPressEvent(self, e) -> None:  # noqa: N802
        e.ignore()  # no keyboard confirmation (Esc must keep reaching the global shortcut)

    def changeEvent(self, e) -> None:  # noqa: N802
        if not self.isEnabled():
            self._cancel()
        super().changeEvent(e)

    def _tick(self) -> None:
        self.progress = min(1.0, (time.perf_counter() - self._start) / self.hold_s)
        self.update()
        if self.progress >= 1.0:
            self._t.stop()
            self.progress = 0.0
            self.confirmed.emit()

    def paintEvent(self, e) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        r = QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5)
        k = self.kind
        if not self.isEnabled():
            edge, bg, fill, fg = T["border"], T["surface_sunken"], T["border"], T["text_disabled"]
        else:
            edge, bg, fill, fg = T[k], T[f"{k}_subtle"], T[k], T[f"{k}_text"]
        p.setPen(QPen(QColor(edge), 1))
        p.setBrush(QColor(bg))
        p.drawRoundedRect(r, 6, 6)
        if self.progress > 0:
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QColor(fill))
            p.drawRoundedRect(QRectF(r.left(), r.top(), r.width() * self.progress, r.height()), 6, 6)
        p.setFont(theme.app_font(FS["body"], QFont.Weight.DemiBold))
        split = r.left() + r.width() * self.progress
        for colour, clip in ((fg, QRectF(split, r.top(), r.right() - split, r.height())),
                             (T["on_solid"], QRectF(r.left(), r.top(), split - r.left(), r.height()))):
            p.save()
            p.setClipRect(clip)
            p.setPen(QColor(colour))
            p.drawText(r, Qt.AlignmentFlag.AlignCenter, self.text())
            p.restore()
