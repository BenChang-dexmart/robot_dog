"""Offline: the USB2CAN udev rules and the dexmart-usb2can@ template unit, read as text (no udevadm, no systemd)."""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RULES = ROOT / "deploy" / "ipc" / "81-dexmart-usb2can.rules"
UNIT = ROOT / "deploy" / "ipc" / "dexmart-usb2can@.service"
OLD_UNIT = ROOT / "deploy" / "ipc" / "dexmart-usb2can.service"
INSTALL = ROOT / "deploy" / "ipc" / "install.sh"


def test_rules_map_both_serials_to_symlinks_and_stop_modem_manager() -> None:
    text = RULES.read_text()
    for serial, link in (("394F354B3035", "dexmart_usb2can0"), ("397E354C3035", "dexmart_usb2can1")):
        line = next(ln for ln in text.splitlines() if f'ATTRS{{serial}}=="{serial}"' in ln)
        assert f'SYMLINK+="{link}"' in line
        assert "ID_MM_DEVICE_IGNORE" in line
    assert "397D35583035" not in text


def test_template_unit_bridges_both_channels_with_tx() -> None:
    text = UNIT.read_text()
    exec_line = next(ln for ln in text.splitlines() if ln.startswith("ExecStart="))
    assert "--tx" in exec_line
    assert "--ch1 vcan%i1" in exec_line
    assert "--ch2 vcan%i2" in exec_line
    assert "BindsTo=dev-dexmart_usb2can%i.device" in text


def test_old_single_bridge_unit_is_gone() -> None:
    assert not OLD_UNIT.exists()


def test_template_unit_starts_before_the_robot_driver() -> None:
    # the bridge must stop after the driver, so the driver's shutdown FD still reaches the adapter
    assert "Before=dexmart-robot.service" in UNIT.read_text().splitlines()


def test_install_starts_existing_boards_after_udev_trigger() -> None:
    # udev starts the instance only on a later plug-in or boot; an adapter already plugged in needs an explicit start
    lines = INSTALL.read_text().splitlines()
    trigger = next(i for i, ln in enumerate(lines) if ln.startswith("udevadm trigger --subsystem-match=tty"))
    tail = "\n".join(lines[trigger + 1:])
    assert "[ -e \"/dev/dexmart_usb2can$N\" ]" in tail
    assert "systemctl start --no-block \"dexmart-usb2can@$N.service\"" in tail
    assert "for N in 0 1" in tail


BUNDLE = ROOT / "deploy" / "bundle" / "build_bundle.sh"


def test_bundle_allowlist_ships_code_and_manual_but_no_internal_docs() -> None:
    # step 3 of build_bundle.sh: the customer bundle ships SHIPPED_PATHS only, read as text (no git, no build)
    body = BUNDLE.read_text().split("SHIPPED_PATHS=(", 1)[1].split(")", 1)[0]
    paths = body.split()
    for shipped in ("can_control", "deploy", "docs/manual", "tests"):
        assert shipped in paths
    for shipped in ("ros2_ws", "config", "resource", "setup.py", "setup.cfg", "package.xml"):
        assert shipped in paths   # the ROS 2 package the robot driver is built from
    assert "LICENSE" in paths
    # only these top-level entries ship (no internal top-level file, no dot-directory); of docs/ only the manual and
    # two checklist files
    assert {p.split("/")[0] for p in paths} == {
        "can_control", "ros2_ws", "config", "deploy", "tests", "resource", "setup.py",
        "setup.cfg", "package.xml", "requirements.txt", "LICENSE", "docs"}, paths
    for p in paths:
        assert p.split("/")[0] != "docs" or p == "docs/manual" or p.startswith("docs/checklists/"), p
