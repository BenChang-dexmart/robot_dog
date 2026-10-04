"""Offline: parse_interface_status against the real ``ip -json -details -statistics`` output of the bench adapter.

Fixture ``tests/fixtures/can0_gs_usb_error_passive_2026-09-30.json`` was captured 2026-09-30 17:5x from ``can0``
(gs_usb, ERROR-PASSIVE, 321 error-passive transitions, RX 509 / TX 252) after ROS Gate A. iproute2 reports the
CAN controller counters under ``linkinfo.info_xstats``; the parser used to look elsewhere and reported
``bus_error_count`` as unknown. No CAN I/O here.
"""

from __future__ import annotations

import json
from pathlib import Path

from can_control.interface_status import parse_interface_status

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
