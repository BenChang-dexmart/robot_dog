"""Offline: parse_interface_status against the real ``ip -json -details -statistics`` output of the bench adapter.

Fixture ``tests/fixtures/can0_gs_usb_error_passive_2026-09-30.json`` was captured 2026-09-30 17:5x from ``can0``
(gs_usb, ERROR-PASSIVE, 321 error-passive transitions, RX 509 / TX 252) after the first RX-only ROS run. iproute2 reports the
CAN controller counters under ``linkinfo.info_xstats``; the parser used to look elsewhere and reported
``bus_error_count`` as unknown. No CAN I/O here.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from can_control.interface_status import CLIError, parse_interface_status

FIXTURE = Path(__file__).parent / "fixtures" / "can0_gs_usb_error_passive_2026-09-30.json"


def _load() -> list:
    return json.loads(FIXTURE.read_text(encoding="utf-8"))


def test_real_gs_usb_output_parses_with_controller_counters_from_info_xstats():
    status = parse_interface_status("can0", json.dumps(_load()))
    assert status.operstate == "UP"
    assert status.bitrate == 1_000_000
    assert status.can_state == "ERROR-PASSIVE"
    assert status.listen_only is False  # ctrlmode omitted while LISTEN-ONLY is supported = off
    assert (status.rx_packets, status.tx_packets) == (509, 252)
    assert status.bus_error_count == 0  # a real 0, not "unknown"
    assert status.error_passive_count == 321
    assert status.bus_off_count == 0
    assert status.restarts == 0


def test_counters_stay_unknown_without_info_xstats():
    stripped = _load()
    del stripped[0]["linkinfo"]["info_xstats"]
    status = parse_interface_status("can0", json.dumps(stripped))
    assert status.bus_error_count is None
    assert status.error_passive_count is None
    assert status.bus_off_count is None
    assert status.restarts is None


def test_a_hung_ip_raises_instead_of_blocking(monkeypatch):
    # The driver inspects the interface from its single-threaded executor: a hung ``ip`` would also hang /motor/e_stop.
    import subprocess
    from can_control import interface_status

    def hang(cmd, **kwargs):
        assert kwargs.get("timeout") == interface_status.IP_TIMEOUT_SEC
        raise subprocess.TimeoutExpired(cmd, kwargs["timeout"])

    monkeypatch.setattr(interface_status.subprocess, "run", hang)
    monkeypatch.setattr(interface_status, "SocketCANTransport", lambda channel: None)
    try:
        interface_status.inspect_interface("can99")
    except interface_status.CLIError as exc:
        assert "did not answer" in str(exc)
    else:
        raise AssertionError("expected CLIError")


IPC_FIXTURE = Path(__file__).parent / "fixtures" / "ipc_can_motor_iproute2_5.15_2026-10-08.json"


def test_iproute2_5_15_without_ctrlmode_means_listen_only_off():
    """IPC (Ubuntu 22.04, iproute2 5.15): neither ctrlmode nor ctrlmode_supported when no mode is on."""
    status = parse_interface_status("can_motor", IPC_FIXTURE.read_text(encoding="utf-8"))
    assert (status.operstate, status.can_state, status.bitrate, status.listen_only) == ("UP", "ERROR-ACTIVE", 1_000_000, False)


def test_iproute2_5_15_with_listen_only_on_is_detected():
    links = json.loads(IPC_FIXTURE.read_text(encoding="utf-8"))
    links[0]["linkinfo"]["info_data"]["ctrlmode"] = ["LISTEN-ONLY"]   # what the IPC printed with listen-only on
    assert parse_interface_status("can_motor", json.dumps(links)).listen_only is True


def test_can_details_without_bittiming_const_stay_unknown():
    links = json.loads(IPC_FIXTURE.read_text(encoding="utf-8"))
    del links[0]["linkinfo"]["info_data"]["bittiming_const"]
    assert parse_interface_status("can_motor", json.dumps(links)).listen_only is None


# --- virtual CAN (vcan/vxcan, bridged from the USB2CAN adapter 2026-10-12): administratively UP is the health signal
VCAN_LINK = [{"ifname": "vcan0", "link_type": "can", "operstate": "UNKNOWN", "flags": ["NOARP", "UP", "LOWER_UP"],
              "linkinfo": {"info_kind": "vcan"}}]


def test_vcan_up_is_virtual_and_reported_up_without_bitrate_or_controller_state():
    status = parse_interface_status("vcan0", json.dumps(VCAN_LINK))
    assert status.virtual is True
    assert status.operstate == "UP"
    assert (status.bitrate, status.can_state, status.listen_only) == (None, None, None)


def test_vcan_without_up_flag_is_not_up():
    links = json.loads(json.dumps(VCAN_LINK))
    links[0]["flags"] = ["NOARP"]
    status = parse_interface_status("vcan0", json.dumps(links))
    assert status.virtual is True
    assert status.operstate != "UP"


def test_vxcan_is_virtual_too():
    links = json.loads(json.dumps(VCAN_LINK))
    links[0]["linkinfo"]["info_kind"] = "vxcan"
    assert parse_interface_status("vcan0", json.dumps(links)).virtual is True


def test_real_can_is_not_virtual():
    assert parse_interface_status("can0", json.dumps(_load())).virtual is False


def test_other_link_kinds_still_rejected():
    links = json.loads(json.dumps(VCAN_LINK))
    links[0]["linkinfo"]["info_kind"] = "bridge"
    with pytest.raises(CLIError):
        parse_interface_status("vcan0", json.dumps(links))

