"""Tests for the read-only CAN trace analyzer.

Frames marked REAL are copied from docs/evidence/. Frames marked SYNTHETIC are
hand-built parser inputs; their expected decoded values always come from the
project's own decoders, never from hard-coded physical values.
"""

from __future__ import annotations

import json
from pathlib import Path
import sys

import pytest

SKILL_DIR = Path(__file__).resolve().parents[1]
PROJECT_ROOT = Path(__file__).resolve().parents[4]
EVIDENCE = PROJECT_ROOT / "docs" / "evidence"
sys.path.insert(0, str(SKILL_DIR))
sys.path.insert(0, str(PROJECT_ROOT))

import analyze_trace as at  # noqa: E402
from can_control.drive_ranges import load_preflight  # noqa: E402
from can_control.mit_codec import DEFAULT_LIMITS, ERROR_NAMES, decode_feedback  # noqa: E402

# REAL: docs/evidence/2026-09-23_node6_canopen_bootup_listen_only.jsonl line 1
REAL_LISTEN_LINE = (
    '{"arbitration_id": 1798, "bitrate_switch": false, "channel": "can0", "data": "00", '
    '"decode_rejected": "unsupported motor ID: 0x6F6", "dlc": 1, "error_state_indicator": false, '
    '"is_error_frame": false, "is_extended_id": false, "is_fd": false, "is_remote_frame": false, '
    '"received_monotonic_ns": 5639622291871, "timestamp": 1790131698.730533}'
)
# REAL: docs/evidence/2026-09-24_node6_sdo_preflight.jsonl lines 1, 2 and 4
REAL_PREFLIGHT_START = '{"event": "PREFLIGHT_START", "channel": "can0", "bitrate": 1000000, "node_id": 6}'
REAL_SDO_TX = (
    '{"can_id": "0x606", "data": "40 08 10 00 00 00 00 00", "dlc": 8, '
    '"event": "SDO_TX_ATTEMPT", "label": "1008:00"}'
)
REAL_SDO_RX = (
    '{"can_id": "0x586", "data": "41 08 10 00 1C 00 00 00", "dlc": 8, "event": "CAN_RX", '
    '"is_error_frame": false, "is_extended_id": false, "is_fd": false, "is_remote_frame": false, '
    '"label": "1008:00", "received_monotonic_ns": 7567770113837, "timestamp": 1790216995.9730248}'
)
# SYNTHETIC Motor 6 feedback payload: error 0, node nibble 6.
SYNTH_FEEDBACK = bytes.fromhex("06 80 00 80 08 00 20 21")


def candump(ts: float, can_id: str, data: str) -> str:
    return f"({ts:.6f}) can0 {can_id}#{data}"


# --- parsing -----------------------------------------------------------------

def test_parses_candump_log_line():
    frame = at.parse_line("(1790131698.730533) can0 016#0680008008002021")
    assert frame.arbitration_id == 0x016
    assert frame.data == SYNTH_FEEDBACK
    assert frame.timestamp == pytest.approx(1790131698.730533)
    assert frame.channel == "can0"
    assert not (frame.is_extended_id or frame.is_remote_frame or frame.is_fd)


def test_parses_candump_remote_fd_and_extended_frames():
    assert at.parse_line("(1.0) can0 123#R").is_remote_frame
    fd = at.parse_line("(1.0) can0 123##1AABB")
    assert fd.is_fd and fd.data == bytes.fromhex("AABB")
    ext = at.parse_line("(1.0) can0 12345678#00")
    assert ext.is_extended_id and ext.arbitration_id == 0x12345678


def test_parses_real_listen_jsonl_line():
    frame = at.parse_line(REAL_LISTEN_LINE)
    assert frame.arbitration_id == 0x706
    assert frame.data == b"\x00"
    assert frame.direction == "rx"


def test_parses_real_preflight_events_and_skips_non_frames():
    assert at.parse_line(REAL_PREFLIGHT_START) is None
    assert at.parse_line("") is None
    rx = at.parse_line(REAL_SDO_RX)
    assert (rx.arbitration_id, rx.direction) == (0x586, "rx")
    assert rx.data == bytes.fromhex("41 08 10 00 1C 00 00 00")
    tx = at.parse_line(REAL_SDO_TX)
    assert (tx.arbitration_id, tx.direction) == (0x606, "tx_logged")


def test_rejects_unrecognized_line():
    with pytest.raises(at.TraceFormatError):
        at.parse_line("this is not a CAN log line")


# --- classification and decoding --------------------------------------------

def test_real_bootup_frame_is_canopen_heartbeat_not_mit():
    report = at.analyze([at.parse_line(REAL_LISTEN_LINE)])
    entry = report["ids"]["0x706"]
    assert entry["category"] == "canopen_heartbeat"
    assert entry["node_id"] == 6
    assert entry["last_decoded"] == {"nmt_state": "boot-up"}


def test_feedback_decoded_with_project_decoder_and_nominal_label():
    report = at.analyze([at.parse_line(candump(1.0, "016", SYNTH_FEEDBACK.hex()))])
    expected = decode_feedback(0x016, SYNTH_FEEDBACK, DEFAULT_LIMITS)
    decoded = report["ids"]["0x016"]["last_decoded"]
    assert report["ids"]["0x016"]["category"] == "mit_feedback"
    assert decoded["p"] == pytest.approx(expected.p)
    assert decoded["v"] == pytest.approx(expected.v)
    assert decoded["t"] == pytest.approx(expected.t)
    assert decoded["motor_temperature_raw"] == expected.motor_temperature_raw
    assert "NOMINAL" in report["limits_source"]


def test_feedback_uses_preflight_limits_when_given():
    preflight = EVIDENCE / "2026-09-24_user_connected_node6_readonly_sdo.jsonl"
    if not preflight.exists():
        pytest.skip("preflight evidence not present")
    limits, _ = load_preflight(preflight)
    report = at.analyze(
        [at.parse_line(candump(1.0, "016", SYNTH_FEEDBACK.hex()))],
        limits=limits,
        limits_source=str(preflight),
    )
    expected = decode_feedback(0x016, SYNTH_FEEDBACK, limits)
    assert report["ids"]["0x016"]["last_decoded"]["p"] == pytest.approx(expected.p)
    assert report["limits_source"] == str(preflight)


def test_feedback_error_code_raises_alert_with_documented_name():
    data = bytes([0xA6]) + SYNTH_FEEDBACK[1:]
    report = at.analyze([at.parse_line(candump(1.0, "016", data.hex()))])
    alert = next(a for a in report["alerts"] if a["code"] == "MIT_FEEDBACK_ERROR_CODE")
    assert ERROR_NAMES[0xA] in alert["message"]


def test_high_motor_id_feedback_is_marked_unresolved():
    report = at.analyze([at.parse_line(candump(1.0, "031", SYNTH_FEEDBACK.hex()))])
    assert report["ids"]["0x031"]["category"] == "SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK"


def test_special_frames_on_command_id_raise_alerts():
    frames = [
        at.parse_line(candump(1.0, "006", "FFFFFFFFFFFFFFFC")),
        at.parse_line(candump(2.0, "006", "FFFFFFFFFFFFFFFD")),
    ]
    report = at.analyze(frames)
    codes = {a["code"] for a in report["alerts"]}
    assert {"MIT_SPECIAL_ENTER_MOTOR_MODE", "MIT_SPECIAL_EXIT_MOTOR_MODE"} <= codes


def test_ordinary_command_frame_raises_motion_command_alert():
    report = at.analyze([at.parse_line(candump(1.0, "006", "7FFF81F0003337FF"))])
    assert report["ids"]["0x006"]["category"] == "mit_command"
    assert any(a["code"] == "MIT_COMMAND_FRAMES_OBSERVED" for a in report["alerts"])


def test_imu_decoded_only_for_configured_node():
    tpdo2 = "0A00F6FF6400"
    report = at.analyze(
        [at.parse_line(candump(1.0, "288", tpdo2)), at.parse_line(candump(1.0, "186", tpdo2))],
        imu_node_id=8,
    )
    assert report["ids"]["0x288"]["category"] == "hi14_tpdo2"
    assert "angular_rate_dps" in report["ids"]["0x288"]["last_decoded"]
    assert report["ids"]["0x186"]["category"] == "canopen_tpdo1"


def test_period_statistics():
    frames = [at.parse_line(candump(t, "706", "05")) for t in (10.0, 10.01, 10.03)]
    period = at.analyze(frames)["ids"]["0x706"]["period_ms"]
    assert period["min"] == pytest.approx(10.0)
    assert period["max"] == pytest.approx(20.0)
    assert period["mean"] == pytest.approx(15.0)


def test_decode_error_is_counted_not_fatal():
    report = at.analyze([at.parse_line(candump(1.0, "016", "0680"))])
    assert report["ids"]["0x016"]["decode_errors"] == 1
    assert any(a["code"] == "DECODE_ERRORS" for a in report["alerts"])


# --- evidence discipline and safety -----------------------------------------

def test_report_carries_offline_evidence_label():
    report = at.analyze([at.parse_line(REAL_LISTEN_LINE)])
    assert "OFFLINE" in report["evidence"]
    assert "did not open" in report["evidence"]


def test_analyzer_source_has_no_transmit_or_bus_access():
    source = (SKILL_DIR / "analyze_trace.py").read_text(encoding="utf-8")
    for forbidden in ("import can\n", "import can ", "can.Bus", "can.interface", "socket",
                      "SocketCANTransport", ".send(", "subprocess"):
        assert forbidden not in source, forbidden


def test_cli_json_on_real_evidence_capture(capsys):
    capture = EVIDENCE / "2026-09-23_node6_canopen_bootup_listen_only.jsonl"
    if not capture.exists():
        pytest.skip("capture evidence not present")
    assert at.main([str(capture), "--json"]) == 0
    report = json.loads(capsys.readouterr().out)
    assert list(report["ids"]) == ["0x706"]
    assert report["ids"]["0x706"]["count"] == report["frames"]
    assert report["ids"]["0x706"]["last_decoded"] == {"nmt_state": "boot-up"}


def test_cli_text_output_mentions_evidence_label(tmp_path, capsys):
    log = tmp_path / "trace.log"
    log.write_text(candump(1.0, "706", "05") + "\n", encoding="utf-8")
    assert at.main([str(log)]) == 0
    assert "OFFLINE" in capsys.readouterr().out
