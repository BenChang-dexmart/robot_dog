"""Light visual system for the operator HMI: role tokens, type scale, QSS, palettes, icons.

Every widget type used by the HMI gets an explicit foreground AND background here, so a dark
desktop palette cannot leak in (checked with --dark screenshots, see prototype.py).
Red / orange / yellow are reserved for warnings and are never the only signal.
"""

from __future__ import annotations

from functools import lru_cache

from PySide6.QtCore import QByteArray, QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QFont, QFontMetrics, QIcon, QPainter, QPalette, QPen, QPixmap
from PySide6.QtSvg import QSvgRenderer

# ---- colour roles (light) -------------------------------------------------------------------
T = {
    "canvas": "#F3F5F8",          # app background
    "surface": "#FFFFFF",         # cards, panels, bars
    "surface_sunken": "#EDF0F4",  # inputs, tracks, inactive segments
    "surface_hover": "#F6F8FB",
    "surface_tint": "#F2F5F9",    # quiet section blocks inside white panels (hierarchy, not status)
    "border": "#D5DBE3",          # hairlines (decorative)
    "border_strong": "#848FA0",   # input outlines, >= 3:1 on white
    "text": "#1A2230",            # 16:1 on white
    "text_secondary": "#475266",  # 7.9:1
    "text_tertiary": "#5F6B7D",   # 5.4:1 (captions, units)
    "text_disabled": "#8A94A3",
    "accent": "#1F57B5",          # steady blue: interactive + selection, 6.8:1 on white
    "accent_hover": "#1A4C9E",
    "accent_pressed": "#163F84",
    "accent_subtle": "#E8EFFB",
    "on_accent": "#FFFFFF",
    "danger": "#C0262D",          # red: E-stop latched, rejected command
    "danger_subtle": "#FDEDED",
    "danger_text": "#A11D23",
    "warning": "#B04E00",         # orange: live mode, at limit
    "warning_subtle": "#FFF0E0",
    "warning_text": "#9A4A00",
    "caution": "#A67C00",         # yellow/amber: uncalibrated, provisional, unverified
    "caution_subtle": "#FFF6D1",
    "caution_text": "#6E5200",
    "stale": "#6B7380",           # gray + dashed + timer: no data
    "on_solid": "#FFFFFF",
    # 3D scene (shaded, not text)
    "scene_top": "#F7F9FB",
    "scene_bottom": "#E3E8EE",
    "scene_grid": "#CBD3DD",
    "scene_target_top": "#F5F8FD",   # the target (plan) window is tinted slightly blue
    "scene_target_bottom": "#DEE6F2",
    "model_body": "#98A3B0",
    "model_link": "#D2D8DF",
    "model_foot": "#4E5866",
    "model_selected": "#2F6FDB",
    "model_hover": "#7FA6EA",
    "model_limit": "#E07B1A",
    "model_held": "#8E44AD",          # joint holding (20 Hz output) in live/pose mode: distinct from limit orange
    "model_stale": "#A9B0BA",
    # IMU axis triad and x/y/z curves (dataviz validator, light: all PASS, worst CVD dE 8.1 + line styles).
    # The x red is deliberately not the E-stop red (danger).
    "axis_x": "#D1453B",
    "axis_y": "#0A8F6A",
    "axis_z": "#1F57B5",
}

# ---- type scale: minor third (1.2) on a 15 px body. "display" (32) is only the inspector's actual/target pair;
# the pose page then uses caption/body/title/display, other pages caption/body/title/value. -----------
FS = {"caption": 13, "body": 15, "title": 18, "value": 26, "display": 32}
FONT_FAMILIES = ["Noto Sans CJK TC", "Noto Sans TC", "Microsoft JhengHei UI", "Microsoft JhengHei",
                 "PingFang TC", "Heiti TC", "WenQuanYi Micro Hei"]
SP = {"xs": 4, "s": 8, "m": 12, "l": 16, "xl": 24, "xxl": 32}   # 4 px grid
RADIUS = {"control": 6, "card": 12, "chip": 11}


def app_font(px: int = FS["body"], weight: QFont.Weight = QFont.Weight.Normal) -> QFont:
    f = QFont()
    f.setFamilies(FONT_FAMILIES)
    f.setPixelSize(px)
    f.setWeight(weight)
    f.setHintingPreference(QFont.HintingPreference.PreferNoHinting)
    return f


def number_font(px: int, weight: QFont.Weight = QFont.Weight.Medium) -> QFont:
    f = app_font(px, weight)
    f.setFeature(QFont.Tag("tnum"), 1)  # tabular digits so values do not jitter
    return f


def light_palette() -> QPalette:
    p = QPalette()
    for group in (QPalette.ColorGroup.Active, QPalette.ColorGroup.Inactive, QPalette.ColorGroup.Disabled):
        dis = group == QPalette.ColorGroup.Disabled
        p.setColor(group, QPalette.ColorRole.Window, QColor(T["canvas"]))
        p.setColor(group, QPalette.ColorRole.WindowText, QColor(T["text_disabled" if dis else "text"]))
        p.setColor(group, QPalette.ColorRole.Base, QColor(T["surface"]))
        p.setColor(group, QPalette.ColorRole.AlternateBase, QColor(T["surface_hover"]))
        p.setColor(group, QPalette.ColorRole.Text, QColor(T["text_disabled" if dis else "text"]))
        p.setColor(group, QPalette.ColorRole.Button, QColor(T["surface"]))
        p.setColor(group, QPalette.ColorRole.ButtonText, QColor(T["text_disabled" if dis else "text"]))
        p.setColor(group, QPalette.ColorRole.Highlight, QColor(T["accent"]))
        p.setColor(group, QPalette.ColorRole.HighlightedText, QColor(T["on_accent"]))
        p.setColor(group, QPalette.ColorRole.ToolTipBase, QColor(T["text"]))
        p.setColor(group, QPalette.ColorRole.ToolTipText, QColor(T["surface"]))
        p.setColor(group, QPalette.ColorRole.PlaceholderText, QColor(T["text_tertiary"]))
        p.setColor(group, QPalette.ColorRole.Link, QColor(T["accent"]))
    return p


def forced_dark_palette() -> QPalette:
    """What a dark desktop theme hands an unstyled widget; used only to prove nothing leaks."""
    p = QPalette()
    for role, colour in {
        QPalette.ColorRole.Window: "#2B2B2B", QPalette.ColorRole.WindowText: "#F0F0F0",
        QPalette.ColorRole.Base: "#1E1E1E", QPalette.ColorRole.AlternateBase: "#262626",
        QPalette.ColorRole.Text: "#F0F0F0", QPalette.ColorRole.Button: "#353535",
        QPalette.ColorRole.ButtonText: "#F0F0F0", QPalette.ColorRole.Highlight: "#8E44AD",
        QPalette.ColorRole.HighlightedText: "#FFFFFF", QPalette.ColorRole.ToolTipBase: "#000000",
        QPalette.ColorRole.ToolTipText: "#FFFF00", QPalette.ColorRole.PlaceholderText: "#777777",
    }.items():
        p.setColor(role, QColor(colour))
    return p


def qss() -> str:
    t, fs, r = T, FS, RADIUS
    return f"""
* {{ outline: 0; }}
QWidget {{ color: {t['text']}; background: transparent; }}
QMainWindow, QDialog, QWidget#root {{ background: {t['canvas']}; }}
QDialog {{ background: {t['surface']}; }}
QLabel {{ background: transparent; color: {t['text']}; }}
QLabel:disabled {{ color: {t['text_disabled']}; }}
QLabel[role="caption"] {{ color: {t['text_tertiary']}; font-size: {fs['caption']}px; }}
QLabel[role="secondary"] {{ color: {t['text_secondary']}; }}
QLabel[role="title"] {{ font-size: {fs['title']}px; font-weight: 600; }}
QLabel[role="section"] {{ color: {t['text_secondary']}; font-size: {fs['caption']}px; font-weight: 600; }}
QLabel[role="reason"] {{ color: {t['text_secondary']}; font-size: {fs['caption']}px; }}

QFrame[card="true"] {{ background: {t['surface']}; border: 1px solid {t['border']}; border-radius: {r['card']}px; }}
QFrame[bar="top"] {{ background: {t['surface']}; border: none; border-bottom: 1px solid {t['border']}; }}
QFrame[bar="bottom"] {{ background: {t['surface']}; border: none; border-top: 1px solid {t['border']}; }}
QFrame[bar="rail"] {{ background: {t['surface']}; border: none; border-right: 1px solid {t['border']}; }}
QFrame[bar="inspector"] {{ background: {t['surface']}; border: none; border-left: 1px solid {t['border']}; }}
QFrame[card="section"] {{ background: {t['surface_tint']}; border: none; border-radius: 10px; }}
QLabel[role="eyebrow"] {{ color: {t['text_tertiary']}; font-size: {fs['caption']}px; font-weight: 600;
  letter-spacing: 0.5px; }}
QToolButton[kind="disclosure"] {{ background: transparent; color: {t['text_secondary']}; border: none;
  padding: 4px 2px; font-size: {fs['caption']}px; font-weight: 600; }}
QToolButton[kind="disclosure"]:hover {{ color: {t['text']}; }}
QToolButton[kind="disclosure"]:focus {{ border: none; padding: 4px 2px; color: {t['accent']}; }}
QFrame[rule="h"] {{ background: {t['border']}; border: none; max-height: 1px; min-height: 1px; }}

QPushButton, QToolButton {{
  background: {t['surface']}; color: {t['text']}; border: 1px solid {t['border_strong']};
  border-radius: {r['control']}px; padding: 5px 12px; min-height: 22px;
}}
QPushButton:hover, QToolButton:hover {{ background: {t['surface_hover']}; }}
QPushButton:pressed, QToolButton:pressed {{ background: {t['surface_sunken']}; }}
QPushButton:focus, QToolButton:focus {{ border: 2px solid {t['accent']}; padding: 4px 11px; }}
QPushButton:disabled, QToolButton:disabled {{
  background: {t['surface_sunken']}; color: {t['text_disabled']}; border: 1px solid {t['border']};
}}
QPushButton[kind="primary"] {{ background: {t['accent']}; color: {t['on_accent']}; border: 1px solid {t['accent']}; }}
QPushButton[kind="primary"]:hover {{ background: {t['accent_hover']}; }}
QPushButton[kind="primary"]:pressed {{ background: {t['accent_pressed']}; }}
QPushButton[kind="primary"]:disabled {{ background: {t['surface_sunken']}; color: {t['text_disabled']};
  border: 1px solid {t['border']}; }}
QPushButton[kind="danger"] {{ background: {t['danger']}; color: {t['on_solid']}; border: 1px solid {t['danger']};
  font-weight: 600; }}
QPushButton[kind="danger"]:hover {{ background: {t['danger_text']}; }}
QPushButton[kind="ghost"], QToolButton[kind="ghost"] {{ background: transparent; border: 1px solid transparent; }}
QPushButton[kind="ghost"]:hover, QToolButton[kind="ghost"]:hover {{ background: {t['surface_sunken']}; }}
QToolButton[seg="true"] {{
  background: {t['surface_sunken']}; color: {t['text_secondary']}; border: 1px solid {t['border']};
  border-radius: 0px; padding: 4px 10px; min-height: 22px;
}}
QToolButton[seg="true"][first="true"] {{ border-top-left-radius: {r['control']}px; border-bottom-left-radius: {r['control']}px; }}
QToolButton[seg="true"][last="true"] {{ border-top-right-radius: {r['control']}px; border-bottom-right-radius: {r['control']}px; }}
QToolButton[seg="true"]:checked {{ background: {t['surface']}; color: {t['accent']}; border: 1px solid {t['accent']};
  font-weight: 600; }}
QToolButton[seg="true"]:disabled {{ color: {t['text_disabled']}; background: {t['surface_sunken']}; }}
QToolButton[nav="true"] {{
  background: transparent; color: {t['text_secondary']}; border: none; border-radius: 10px;
  padding: 6px 2px; font-size: {fs['caption']}px;
}}
QToolButton[nav="true"]:hover {{ background: {t['surface_sunken']}; }}
QToolButton[nav="true"]:checked {{ background: {t['accent_subtle']}; color: {t['accent']}; font-weight: 600; }}
QToolButton::menu-indicator {{ image: none; width: 0px; }}

QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox {{
  background: {t['surface']}; color: {t['text']}; border: 1px solid {t['border_strong']};
  border-radius: {r['control']}px; padding: 4px 8px; min-height: 22px;
  selection-background-color: {t['accent']}; selection-color: {t['on_accent']};
}}
QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus {{ border: 2px solid {t['accent']}; padding: 3px 7px; }}
QLineEdit:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled, QComboBox:disabled {{
  background: {t['surface_sunken']}; color: {t['text_disabled']}; border: 1px solid {t['border']};
}}
QSpinBox::up-button, QSpinBox::down-button, QDoubleSpinBox::up-button, QDoubleSpinBox::down-button {{
  background: {t['surface_sunken']}; border: none; width: 16px;
}}
QSpinBox::up-arrow, QDoubleSpinBox::up-arrow {{ image: url(hmiimg:chevron_up.png); width: 10px; height: 10px; }}
QSpinBox::down-arrow, QDoubleSpinBox::down-arrow {{ image: url(hmiimg:chevron.png); width: 10px; height: 10px; }}
QSpinBox::up-arrow:disabled, QDoubleSpinBox::up-arrow:disabled,
QSpinBox::down-arrow:disabled, QDoubleSpinBox::down-arrow:disabled {{ image: none; }}
QComboBox#jointSelect {{ font-size: {fs['title']}px; font-weight: 600; min-height: 30px; padding: 4px 10px; }}
QComboBox#jointSelect:focus {{ padding: 3px 9px; }}
QComboBox::drop-down {{ background: transparent; border: none; width: 22px; }}
QComboBox::down-arrow {{ image: url(hmiimg:chevron.png); width: 12px; height: 12px; }}
QComboBox QAbstractItemView, QListView, QTreeView {{
  background: {t['surface']}; color: {t['text']}; border: 1px solid {t['border']};
  selection-background-color: {t['accent_subtle']}; selection-color: {t['text']}; outline: 0;
}}
QComboBox QAbstractItemView::item {{ min-height: 26px; padding: 2px 8px; }}
QComboBox QAbstractItemView::item:selected {{ background: {t['accent']}; color: {t['on_accent']}; }}
QComboBox QAbstractItemView::item:disabled {{ color: {t['text_disabled']}; }}

QCheckBox, QRadioButton {{ background: transparent; color: {t['text']}; spacing: 8px; }}
QCheckBox:disabled, QRadioButton:disabled {{ color: {t['text_disabled']}; }}
QCheckBox::indicator {{ width: 16px; height: 16px; border: 1px solid {t['border_strong']}; border-radius: 4px;
  background: {t['surface']}; }}
QCheckBox::indicator:checked {{ background: {t['accent']}; border: 1px solid {t['accent']}; image: url(hmiimg:check.png); }}
QCheckBox::indicator:disabled {{ background: {t['surface_sunken']}; border: 1px solid {t['border']}; }}
QCheckBox::indicator:checked:disabled {{ background: {t['text_disabled']}; border: 1px solid {t['text_disabled']}; }}

QMenu {{ background: {t['surface']}; color: {t['text']}; border: 1px solid {t['border']}; padding: 4px; }}
QMenu::item {{ background: transparent; color: {t['text']}; padding: 6px 24px 6px 12px; border-radius: 4px; }}
QMenu::item:selected {{ background: {t['accent_subtle']}; color: {t['text']}; }}
QMenu::item:disabled {{ color: {t['text_disabled']}; }}
QMenu::separator {{ height: 1px; background: {t['border']}; margin: 4px 8px; }}
QMenu::indicator {{ width: 14px; height: 14px; }}

QToolTip {{ background: {t['text']}; color: {t['surface']}; border: none; padding: 5px 8px;
  font-size: {fs['caption']}px; }}

QScrollBar:vertical {{ background: {t['canvas']}; width: 10px; margin: 0; border: none; }}
QScrollBar:horizontal {{ background: {t['canvas']}; height: 10px; margin: 0; border: none; }}
QScrollBar::handle {{ background: {t['border_strong']}; border-radius: 4px; min-height: 24px; min-width: 24px; }}
QScrollBar::add-line, QScrollBar::sub-line {{ width: 0; height: 0; border: none; background: transparent; }}
QScrollBar::add-page, QScrollBar::sub-page {{ background: transparent; }}
QScrollArea {{ background: transparent; border: none; }}
QScrollArea > QWidget > QWidget {{ background: transparent; }}

QProgressBar {{ background: {t['surface_sunken']}; color: {t['text']}; border: none; border-radius: 3px;
  height: 6px; text-align: center; }}
QProgressBar::chunk {{ background: {t['accent']}; border-radius: 3px; }}
QMessageBox {{ background: {t['surface']}; }}
QMessageBox QLabel {{ color: {t['text']}; }}

QTableWidget, QTableView {{
  background: {t['surface']}; alternate-background-color: {t['surface_hover']}; color: {t['text']};
  border: 1px solid {t['border']}; border-radius: {r['card']}px; gridline-color: {t['border']};
  selection-background-color: {t['accent_subtle']}; selection-color: {t['text']};
}}
QTableWidget::item, QTableView::item {{ padding: 2px 6px; border: none; }}
QHeaderView {{ background: {t['surface']}; border: none; }}
QHeaderView::section {{
  background: {t['surface']}; color: {t['text_secondary']}; border: none; border-bottom: 1px solid {t['border']};
  padding: 6px 6px; font-size: {fs['caption']}px; font-weight: 600;
}}
QTableCornerButton::section {{ background: {t['surface']}; border: none; }}
QPlainTextEdit, QTextEdit {{ background: {t['surface']}; color: {t['text']}; border: 1px solid {t['border']};
  border-radius: {r['control']}px; selection-background-color: {t['accent']}; selection-color: {t['on_accent']}; }}
QTabBar::tab {{ background: {t['surface_sunken']}; color: {t['text_secondary']}; padding: 6px 12px; border: none; }}
QTabBar::tab:selected {{ background: {t['surface']}; color: {t['accent']}; font-weight: 600; }}
QFrame[card="flat"] {{ background: {t['surface']}; border: 1px solid {t['border']}; border-radius: {r['card']}px; }}
QLabel[role="mono"] {{ font-family: "Noto Sans Mono CJK TC", "DejaVu Sans Mono", monospace; color: {t['text']}; }}
QLabel[role="value"] {{ color: {t['text']}; }}
QLabel[role="stale"] {{ color: {t['stale']}; }}
"""


# ---- icons (tiny inline SVG, stroke icons on a 24 px grid) ------------------------------------
_SVG = {
    "pose": '<path d="M12 3l8 4.5v9L12 21l-8-4.5v-9z M12 12l8-4.5 M12 12v9 M12 12L4 7.5"/>',
    "discover": '<circle cx="12" cy="12" r="3"/><path d="M5 12a7 7 0 0 1 7-7 M19 12a7 7 0 0 1-7 7"/>'
                '<path d="M2 12a10 10 0 0 1 10-10 M22 12a10 10 0 0 1-10 10"/>',
    "poll": '<path d="M3 12h4l3-7 4 14 3-7h4"/>',
    "diag": '<rect x="4" y="4" width="16" height="16" rx="3"/><path d="M8 15v-3 M12 15V9 M16 15v-5"/>',
    "map": '<path d="M9 7H6a4 4 0 0 0 0 8h3 M15 7h3a4 4 0 0 1 0 8h-3 M8 11h8"/>',
    "log": '<path d="M7 3h7l4 4v14H7z M14 3v4h4 M10 12h6 M10 16h6"/>',
    "warn": '<path d="M12 3l10 18H2z"/><path d="M12 10v5 M12 18v.5"/>',
    "check": '<path d="M5 12.5l4.5 4.5L19 7.5"/>',
    "cross": '<path d="M6 6l12 12 M18 6L6 18"/>',
    "info": '<circle cx="12" cy="12" r="9"/><path d="M12 11v6 M12 7.5v.5"/>',
    "link": '<path d="M10 14a4 4 0 0 0 5.7 0l3-3a4 4 0 0 0-5.7-5.7l-1 1 M14 10a4 4 0 0 0-5.7 0l-3 3a4 4 0 0 0 5.7 5.7l1-1"/>',
    "unlink": '<path d="M10 14a4 4 0 0 0 5.7 0l3-3a4 4 0 0 0-5.7-5.7 M14 10a4 4 0 0 0-5.7 0l-3 3a4 4 0 0 0 5.7 5.7 M4 4l16 16"/>',
    "stop": '<path d="M8 3h8l5 5v8l-5 5H8l-5-5V8z"/><path d="M9 12h6"/>',
    "lock": '<rect x="5" y="11" width="14" height="10" rx="2"/><path d="M8 11V8a4 4 0 0 1 8 0v3"/>',
    "chevron": '<path d="M6 9l6 6 6-6"/>',
    "chevron_up": '<path d="M6 15l6-6 6 6"/>',
    "chevron_right": '<path d="M9 6l6 6-6 6"/>',
    "more": '<path d="M6 12h.5 M12 12h.5 M18 12h.5"/>',
    "release": '<path d="M7 11V6a2 2 0 0 1 4 0v5 M11 10V5a2 2 0 0 1 4 0v6 M15 9a2 2 0 0 1 4 0v5a7 7 0 0 1-7 7 '
               '7 7 0 0 1-6-3.5L3.5 13a2 2 0 0 1 3.5-2z"/>',
    "plug": '<path d="M9 3v5 M15 3v5 M6 8h12v3a6 6 0 0 1-12 0z M12 17v4"/>',
    "imu": '<circle cx="12" cy="12" r="8"/><path d="M4 12h16 M12 4c3 3 3 13 0 16"/>',
    "reset": '<path d="M4 12a8 8 0 1 0 2.4-5.7 M4 4v4h4"/>',
    "calib": '<path d="M3 18h18 M3 18a9 9 0 0 1 18 0"/><path d="M12 18l4.5-5.5 M12 9v2 M5.6 11.6l1.4 1.4 '
             'M18.4 11.6l-1.4 1.4"/>',   # protractor + needle: the calibration page
}


@lru_cache(maxsize=256)  # SVG rendering per paint was ~40 % of the 3D overlay cost
def icon_pixmap(name: str, colour: str, px: int = 18, dpr: float = 1.0, stroke: float = 1.8) -> QPixmap:
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24" fill="none" stroke="{colour}" '
           f'stroke-width="{stroke}" stroke-linecap="round" stroke-linejoin="round">{_SVG[name]}</svg>')
    pm = QPixmap(int(px * dpr), int(px * dpr))
    pm.fill(Qt.GlobalColor.transparent)
    painter = QPainter(pm)
    painter.setRenderHint(QPainter.RenderHint.Antialiasing)
    QSvgRenderer(QByteArray(svg.encode())).render(painter, QRectF(0, 0, px * dpr, px * dpr))
    painter.end()
    pm.setDevicePixelRatio(dpr)
    return pm


def icon(name: str, colour: str = T["text_secondary"], checked_colour: str | None = None, px: int = 20) -> QIcon:
    ic = QIcon(icon_pixmap(name, colour, px, 2.0))
    if checked_colour:
        ic.addPixmap(icon_pixmap(name, checked_colour, px, 2.0), QIcon.Mode.Normal, QIcon.State.On)
    # explicit disabled pixmap: Qt would otherwise derive it from the desktop palette (dark-palette leak)
    for state in (QIcon.State.Off, QIcon.State.On):
        ic.addPixmap(icon_pixmap(name, T["text_disabled"], px, 2.0), QIcon.Mode.Disabled, state)
    return ic


_QSS_DIR = None  # private per-process folder, deleted at interpreter exit


def register_qss_images() -> None:
    """QSS needs image files (combo and spin arrows, check mark): render them once into a private temp folder."""
    global _QSS_DIR
    if _QSS_DIR is not None:
        return
    import tempfile
    from pathlib import Path

    from PySide6.QtCore import QDir

    _QSS_DIR = tempfile.TemporaryDirectory(prefix="dexmart_hmi_qss_")  # mode 0700, removed at exit
    folder = Path(_QSS_DIR.name)
    for name, colour in (("chevron", T["text_secondary"]), ("chevron_up", T["text_secondary"]),
                         ("check", T["on_accent"])):
        icon_pixmap(name, colour, 16, 2.0).save(str(folder / f"{name}.png"))
    QDir.addSearchPath("hmiimg", str(folder))


# ---- chips: rounded status labels; colour always comes with words (and an icon for warnings) ------
CHIP = {  # kind: (foreground, background, border)
    "neutral": ("text_secondary", "surface", "border"),
    "accent": ("accent", "accent_subtle", "accent_subtle"),
    "caution": ("caution_text", "caution_subtle", "caution"),
    "warning": ("warning_text", "warning_subtle", "warning"),
    "danger": ("danger_text", "danger_subtle", "danger"),
    "stale": ("stale", "surface", "stale"),  # dashed border
}
CHIP_H = 26


def chip_width(text: str, icon: str | None) -> float:
    fm = QFontMetrics(app_font(FS["caption"], QFont.Weight.Medium))
    return fm.horizontalAdvance(text) + 20 + (18 if icon else 0)


@lru_cache(maxsize=512)
def chip_pixmap(text: str, kind: str = "neutral", icon: str | None = None, dpr: float = 1.0) -> QPixmap:
    """Chips are painted once per (text, kind, icon, dpr) and then blitted: CJK text shaping is slow."""
    fg, bg, border = (T[k] for k in CHIP[kind])
    w = chip_width(text, icon)
    pm = QPixmap(int(w * dpr + 1), int(CHIP_H * dpr + 1))
    pm.setDevicePixelRatio(dpr)
    pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    p.setPen(QPen(QColor(border), 1, Qt.PenStyle.DashLine if kind == "stale" else Qt.PenStyle.SolidLine))
    p.setBrush(QColor(bg))
    p.drawRoundedRect(QRectF(0.5, 0.5, w - 1, CHIP_H - 1), CHIP_H / 2, CHIP_H / 2)
    tx = 10.0
    if icon:
        p.drawPixmap(QPointF(tx, 6), icon_pixmap(icon, fg, 14, dpr, 2.0))
        tx += 18
    p.setFont(app_font(FS["caption"], QFont.Weight.Medium))
    p.setPen(QColor(fg))
    p.drawText(QRectF(tx, 0, w - tx, CHIP_H), Qt.AlignmentFlag.AlignVCenter, text)
    p.end()
    return pm


def paint_chip(p: QPainter, x: float, y: float, text: str, kind: str = "neutral", icon: str | None = None,
               dpr: float = 1.0) -> float:
    pm = chip_pixmap(text, kind, icon, dpr)
    p.drawPixmap(QPointF(x, y), pm)
    return pm.width() / dpr
