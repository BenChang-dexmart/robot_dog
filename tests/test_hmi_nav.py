"""Offscreen tests of the NavRail: two primary pages plus one 「進階」 toggle that reveals the rest.

Mock source only. No ROS, no CAN, no driver.
"""

import os

import pytest

pytest.importorskip("PySide6")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from can_control.hmi.app import MainWindow, NavRail, make_app  # noqa: E402
from can_control.hmi.oplog import OpLog  # noqa: E402
from can_control.hmi.sim_source import SimSource  # noqa: E402

PRIMARY = ("pose", "imu")
SECONDARY = ("table", "diag", "calib", "advanced", "log")


@pytest.fixture(scope="module")
def app():
    return make_app()


def no_3d():
    raise RuntimeError("no 3D in this test")


@pytest.fixture
def win(app, tmp_path):
    src = SimSource(autostart=False)
    w = MainWindow(src, oplog=OpLog(tmp_path / "logs", source=src.label), view_factory=no_3d,
                   poses_dir=tmp_path / "poses")
    w.resize(1280, 720)
    w.show()
    app.processEvents()
    yield w
    w.close()


def test_default_shows_only_primary_pages(win):
    rail = win.rail
    assert not rail.buttons["pose"].isHidden()
    assert not rail.buttons["imu"].isHidden()
    for key in SECONDARY:
        assert rail.buttons[key].isHidden(), key
    assert not rail.more.isChecked()


def test_toggle_reveals_and_hides_secondary_pages(win):
    rail = win.rail
    rail.more.click()
    assert rail.more.isChecked()
    for key in SECONDARY:
        assert not rail.buttons[key].isHidden(), key
    rail.more.click()
    assert not rail.more.isChecked()
    for key in SECONDARY:
        assert rail.buttons[key].isHidden(), key


def test_toggle_is_not_in_the_exclusive_group(win):
    assert win.rail.more not in win.rail.group.buttons()
    assert all(win.rail.buttons[k] in win.rail.group.buttons() for k in PRIMARY + SECONDARY)


def test_set_page_from_code_reveals_the_secondary_page(win):
    win.set_page("diag")
    rail = win.rail
    assert rail.more.isChecked()
    assert not rail.buttons["diag"].isHidden()
    assert rail.buttons["diag"].isChecked()


def test_reveal_primary_key_does_not_open_the_toggle(win):
    win.rail.reveal("imu")
    assert not win.rail.more.isChecked()
    assert win.rail.buttons["diag"].isHidden()


def test_items_keep_all_seven_keys_in_original_order():
    assert [k for k, _icon, _text in NavRail.ITEMS] == [
        "pose", "table", "diag", "calib", "imu", "advanced", "log"]
    assert NavRail.PRIMARY == PRIMARY
