"""Strip chart painted with QPainter (no QtCharts / pyqtgraph on this machine).

One y axis per chart; a gap (None) breaks the line, never interpolated; series differ by line style as well as
colour; the legend carries the latest value in text ink. Palette checked with the dataviz validator (light).
"""

from __future__ import annotations

import math
from collections import deque

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QFont, QPainter, QPainterPath, QPen
from PySide6.QtWidgets import QWidget

from . import theme
from .theme import FS, T

SERIES_STYLE = {  # (colour token or hex, pen style, width)
    "actual": (T["accent"], Qt.PenStyle.SolidLine, 2.0),
    "command": (T["text_secondary"], Qt.PenStyle.DashLine, 1.6),
    "target": (T["text_disabled"], Qt.PenStyle.DotLine, 1.6),
    "roll": (T["accent"], Qt.PenStyle.SolidLine, 2.0),
    "pitch": ("#0A8F6A", Qt.PenStyle.DashLine, 2.0),
    "yaw": (T["accent"], Qt.PenStyle.SolidLine, 2.0),
    "x": (T["axis_x"], Qt.PenStyle.SolidLine, 2.0),
    "y": (T["axis_y"], Qt.PenStyle.DashLine, 2.0),
    "z": (T["axis_z"], Qt.PenStyle.DotLine, 2.0),
}


class StripChart(QWidget):
    def __init__(self, title: str, unit: str, series: list[tuple[str, str]], window_s: float = 10.0,
                 y_range: tuple[float, float] | None = None, parent=None) -> None:
        super().__init__(parent)
        self.title, self.unit, self.window_s = title, unit, window_s
        self.y_range = y_range                          # fixed axis (e.g. yaw +-180); None = auto-scale
        self.series = series                            # [(key, legend text)]
        self.data = {k: deque(maxlen=2000) for k, _ in series}
        self.now = 0.0
        self.note = ""                                  # e.g. "無資料 3.2 秒"
        self.setMinimumSize(180, 120)
        self.setAttribute(Qt.WidgetAttribute.WA_OpaquePaintEvent)   # paints its whole rect: parents need no repaint

    def clear(self) -> None:
        for d in self.data.values():
            d.clear()

    def add(self, t: float, values: dict[str, float | None]) -> None:
        self.now = t
        for key, d in self.data.items():
            v = values.get(key)
            d.append((t, v if v is not None and math.isfinite(v) else None))
            while d and d[0][0] < t - self.window_s - 1:
                d.popleft()

    def paintEvent(self, _e) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(self.rect(), QColor(T["surface"]))
        p.setFont(theme.app_font(FS["caption"], QFont.Weight.DemiBold))
        p.setPen(QColor(T["text_secondary"]))
        p.drawText(QRectF(8, 2, w - 16, 18), Qt.AlignmentFlag.AlignVCenter, f"{self.title}（{self.unit}）")
        # legend with latest values (text ink; a line sample carries identity)
        p.setFont(theme.number_font(FS["caption"], QFont.Weight.Normal))
        lx, ly = 8.0, 22.0
        for key, text in self.series:
            colour, style, width = SERIES_STYLE[key]
            last = self.data[key][-1][1] if self.data[key] else None   # a gap shows "—", never the old value
            label = f"{text} {'—' if last is None else f'{last:+.3f}'.replace('-', '−')}"
            tw = p.fontMetrics().horizontalAdvance(label)
            if lx > 8 and lx + 20 + tw > w - 8:   # wrap before drawing, never clip a value
                lx, ly = 8.0, ly + 16
            p.setPen(QPen(QColor(colour), width, style))
            p.drawLine(QPointF(lx, ly + 8), QPointF(lx + 16, ly + 8))
            p.setPen(QColor(T["text"]))
            p.drawText(QRectF(lx + 20, ly, tw + 2, 16), Qt.AlignmentFlag.AlignVCenter, label)
            lx += 20 + tw + 12
        plot = QRectF(44, ly + 28, w - 52, h - ly - 28 - 18)
        if plot.height() < 20:
            return
        pts = [v for d in self.data.values() for t, v in d if v is not None and t >= self.now - self.window_s]
        if self.y_range:
            lo, hi = self.y_range
        elif pts:
            lo, hi = min(pts), max(pts)
            pad = max((hi - lo) * 0.15, 0.02)
            lo, hi = lo - pad, hi + pad
        else:
            lo, hi = -1.0, 1.0
        # recessive grid: 3 horizontal lines with labels, no vertical grid
        p.setFont(theme.number_font(FS["caption"], QFont.Weight.Normal))
        digits = 0 if hi - lo >= 100 else 2   # "−180.00" does not fit the 40 px label column
        for i in range(3):
            v = lo + (hi - lo) * i / 2
            y = plot.bottom() - (v - lo) / (hi - lo) * plot.height()
            p.setPen(QPen(QColor(T["border"]), 1))
            p.drawLine(QPointF(plot.left(), y), QPointF(plot.right(), y))
            p.setPen(QColor(T["text_tertiary"]))
            p.drawText(QRectF(0, y - 8, plot.left() - 4, 16), Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter,
                       f"{v:+.{digits}f}".replace("-", "−"))
        p.setPen(QColor(T["text_tertiary"]))
        p.drawText(QRectF(plot.left(), plot.bottom() + 2, plot.width(), 16), Qt.AlignmentFlag.AlignLeft,
                   f"−{self.window_s:.0f} s")
        p.drawText(QRectF(plot.left(), plot.bottom() + 2, plot.width(), 16), Qt.AlignmentFlag.AlignRight, "現在")
        p.save()
        p.setClipRect(plot)
        for key, _ in self.series:
            colour, style, width = SERIES_STYLE[key]
            p.setPen(QPen(QColor(colour), width, style, Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin))
            path, pen_down = QPainterPath(), False
            for t, v in self.data[key]:
                if v is None:
                    pen_down = False   # gap: break the line
                    continue
                x = plot.right() - (self.now - t) / self.window_s * plot.width()
                y = plot.bottom() - (v - lo) / (hi - lo) * plot.height()
                if pen_down:
                    path.lineTo(x, y)
                else:
                    path.moveTo(x, y)
                    pen_down = True
            p.drawPath(path)
        p.restore()
        if self.note:
            fw = theme.chip_width(self.note, "info")
            theme.paint_chip(p, plot.center().x() - fw / 2, plot.center().y() - 13, self.note, "stale", "info",
                             self.devicePixelRatioF())
