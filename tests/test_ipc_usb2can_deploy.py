"""Offline: the USB2CAN udev rules and the dexmart-usb2can@ template unit, read as text (no udevadm, no systemd)."""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RULES = ROOT / "deploy" / "ipc" / "81-dexmart-usb2can.rules"
UNIT = ROOT / "deploy" / "ipc" / "dexmart-usb2can@.service"
OLD_UNIT = ROOT / "deploy" / "ipc" / "dexmart-usb2can.service"


def test_rules_map_both_serials_to_symlinks_and_stop_modem_manager() -> None:
    text = RULES.read_text()
    for serial, link in (("397E35543035", "dexmart_usb2can0"), ("397E354C3035", "dexmart_usb2can1")):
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
