"""Offline analyzer for operator-captured CAN traces.

Accepts ``candump -L`` logs and the DEXMART JSONL capture/preflight formats in
docs/evidence/. It only reads a file: no CAN interface is opened and nothing is
transmitted. Decoding reuses the project's own decoders.
"""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from dataclasses import dataclass
import json
from pathlib import Path
import re
import statistics
import sys

PROJECT_ROOT = Path(__file__).resolve().parents[3]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from can_control.drive_ranges import DriveRangeError, load_preflight  # noqa: E402
from can_control.imu_canopen import CanopenImuDecodeError, decode_imu_canopen_tpdo  # noqa: E402
from can_control.mit_codec import (  # noqa: E402
    DEFAULT_LIMITS,
    ERROR_NAMES,
    MITCodecError,
    MITLimits,
    SpecialCommand,
    decode_feedback,
    pack_special_command,
)

EVIDENCE_LABEL = (
    "OFFLINE decode of an operator-supplied capture. The analyzer only read a file; "
    "it did not open a CAN interface or transmit. Results describe what the capture "
    "contains, not the live hardware state."
)
NOMINAL_LIMITS_LABEL = (
    "NOMINAL protocol-document ranges (UNVERIFIED for this drive); pass --preflight "
    "<SDO preflight JSONL> for drive-specific P/V/T scaling"
)
TEMPERATURE_NOTE = "MIT temperatures are raw bytes; physical scaling is UNKNOWN."

# CiA 301 NMT state byte carried by heartbeat / boot-up frames.
NMT_STATES = {0x00: "boot-up", 0x04: "stopped", 0x05: "operational", 0x7F: "pre-operational"}

_MOTOR_ID_BLOCKS = (range(0x01, 0x10), range(0x21, 0x30), range(0x41, 0x50), range(0x61, 0x70))
_SPECIAL_BY_PAYLOAD = {pack_special_command(0x01, cmd): cmd for cmd in SpecialCommand}
_PDO_FUNCTIONS = {
    0x180: "tpdo1", 0x280: "tpdo2", 0x380: "tpdo3", 0x480: "tpdo4",
    0x200: "rpdo1", 0x300: "rpdo2", 0x400: "rpdo3", 0x500: "rpdo4",
}
_OTHER_FUNCTIONS = {
    0x080: "canopen_emcy",
    0x580: "canopen_sdo_response",
    0x600: "canopen_sdo_request",
    0x700: "canopen_heartbeat",
}
_CANDUMP_RE = re.compile(
    r"^\((?P<ts>\d+(?:\.\d+)?)\)\s+(?P<ch>\S+)\s+"
    r"(?P<id>[0-9A-Fa-f]{8}|[0-9A-Fa-f]{3})(?P<sep>##|#)(?P<rest>\S*)$"
)
_CAN_ERR_FLAG = 0x20000000


class TraceFormatError(ValueError):
    """A line is neither a recognized frame record nor a skippable event."""


@dataclass(frozen=True)
class Frame:
    arbitration_id: int
    data: bytes
    timestamp: float | None = None
    channel: str | None = None
    is_extended_id: bool = False
    is_remote_frame: bool = False
    is_error_frame: bool = False
    is_fd: bool = False
    direction: str = "bus"


def _hex_bytes(text: str) -> bytes:
    try:
        return bytes.fromhex(text)
    except ValueError as exc:
        raise TraceFormatError(f"invalid hex payload: {text!r}") from exc


def _parse_candump(match: re.Match[str]) -> Frame:
    raw_id = int(match["id"], 16)
    extended = len(match["id"]) == 8
    error = extended and bool(raw_id & _CAN_ERR_FLAG)
    rest = match["rest"]
    fd = match["sep"] == "##"
    remote = not fd and rest[:1] in ("R", "r")
    if fd:
        data = _hex_bytes(rest[1:])
    elif remote:
        data = b""
    else:
        data = _hex_bytes(rest)
    return Frame(
        arbitration_id=raw_id & 0x1FFFFFFF if extended else raw_id,
        data=data,
        timestamp=float(match["ts"]),
        channel=match["ch"],
        is_extended_id=extended and not error,
        is_remote_frame=remote,
        is_error_frame=error,
        is_fd=fd,
    )


def _parse_json(record: dict) -> Frame | None:
    if "arbitration_id" in record:
        arbitration_id = record["arbitration_id"]
        direction = "rx"
    elif "can_id" in record and "data" in record:
        arbitration_id = int(str(record["can_id"]), 0)
        event = str(record.get("event", ""))
        direction = "rx" if event == "CAN_RX" else ("tx_logged" if "TX" in event else "unknown")
    else:
        return None
    if isinstance(arbitration_id, bool) or not isinstance(arbitration_id, int):
        raise TraceFormatError("arbitration ID must be an integer")
    timestamp = record.get("timestamp")
    return Frame(
        arbitration_id=arbitration_id,
        data=_hex_bytes(str(record.get("data", ""))),
        timestamp=float(timestamp) if isinstance(timestamp, (int, float)) else None,
        channel=record.get("channel"),
        is_extended_id=bool(record.get("is_extended_id", False)),
        is_remote_frame=bool(record.get("is_remote_frame", False)),
        is_error_frame=bool(record.get("is_error_frame", False)),
        is_fd=bool(record.get("is_fd", False)),
        direction=direction,
    )


def parse_line(line: str) -> Frame | None:
    """Parse one log line; returns None for blank lines and non-frame events."""

    text = line.strip()
    if not text:
        return None
    if text.startswith("{"):
        try:
            record = json.loads(text)
        except ValueError as exc:
            raise TraceFormatError(f"invalid JSON line: {exc}") from exc
        if not isinstance(record, dict):
            raise TraceFormatError("JSON line must be an object")
        return _parse_json(record)
    match = _CANDUMP_RE.match(text)
    if match is None:
        raise TraceFormatError(f"unrecognized line: {text[:80]!r}")
    return _parse_candump(match)


def _is_motor_id(value: int) -> bool:
    return any(value in block for block in _MOTOR_ID_BLOCKS)


def classify(frame: Frame, imu_node_id: int) -> tuple[str, int | None]:
    """Return (category, node or motor ID) using the project's ID conventions."""

    if frame.is_error_frame:
        return "error_frame", None
    if frame.is_extended_id:
        return "extended_id", None
    if frame.is_remote_frame:
        return "remote_frame", None
    aid = frame.arbitration_id
    if _is_motor_id(aid) and len(frame.data) == 8:
        category = "mit_special" if frame.data in _SPECIAL_BY_PAYLOAD else "mit_command"
        return category, aid
    if _is_motor_id(aid - 0x10):
        if aid - 0x10 <= 0x0F:
            return "mit_feedback", aid - 0x10
        return "SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK", aid - 0x10
    if aid == 0x000:
        return "canopen_nmt", None
    if aid == 0x080:
        return "canopen_sync", None
    function, node = aid & 0x780, aid & 0x7F
    if node:
        if function in _PDO_FUNCTIONS:
            name = _PDO_FUNCTIONS[function]
            if name.startswith("tpdo") and node == imu_node_id:
                return f"hi14_{name}", node
            return f"canopen_{name}", node
        if function in _OTHER_FUNCTIONS:
            return _OTHER_FUNCTIONS[function], node
    return "unclassified", None


def _flags(frame: Frame) -> dict:
    return {
        "is_extended_id": frame.is_extended_id,
        "is_remote_frame": frame.is_remote_frame,
        "is_error_frame": frame.is_error_frame,
        "is_fd": frame.is_fd,
    }


def _decode(frame: Frame, category: str, limits: MITLimits) -> dict | None:
    if category == "mit_feedback":
        fb = decode_feedback(frame.arbitration_id, frame.data, limits, **_flags(frame))
        return {
            "error_code": fb.error_code,
            "error_name": ERROR_NAMES.get(fb.error_code, "UNKNOWN"),
            "p": fb.p,
            "v": fb.v,
            "t": fb.t,
            "p_raw": fb.p_raw,
            "v_raw": fb.v_raw,
            "t_raw": fb.t_raw,
            "mos_temperature_raw": fb.mos_temperature_raw,
            "motor_temperature_raw": fb.motor_temperature_raw,
        }
    if category.startswith("hi14_"):
        sample = decode_imu_canopen_tpdo(frame.arbitration_id, frame.data, **_flags(frame))
        fields = ("acceleration_mg", "angular_rate_dps", "euler_deg", "quaternion_wxyz")
        return {name: list(getattr(sample, name)) for name in fields if getattr(sample, name) is not None}
    if category == "canopen_heartbeat":
        if len(frame.data) != 1:
            raise ValueError(f"heartbeat DLC must be 1, got {len(frame.data)}")
        state = frame.data[0]
        return {"nmt_state": NMT_STATES.get(state, f"unknown(0x{state:02X})")}
    if category == "mit_special":
        return {"special": _SPECIAL_BY_PAYLOAD[frame.data].name}
    return None


def _id_key(frame: Frame) -> str:
    width = 8 if frame.is_extended_id else 3
    return f"0x{frame.arbitration_id:0{width}X}"


def analyze(
    frames,
    limits: MITLimits | None = None,
    limits_source: str | None = None,
    imu_node_id: int = 8,
) -> dict:
    """Summarize frames per arbitration ID and collect safety-relevant alerts."""

    limits = limits or DEFAULT_LIMITS
    entries: dict[str, dict] = {}
    timestamps: dict[str, list[float]] = defaultdict(list)
    directions: Counter[str] = Counter()
    specials: Counter[tuple[str, str]] = Counter()
    feedback_errors: Counter[tuple[str, int]] = Counter()
    command_ids: Counter[str] = Counter()
    total = 0

    for frame in frames:
        if frame is None:
            continue
        total += 1
        directions[frame.direction] += 1
        key = _id_key(frame)
        category, node = classify(frame, imu_node_id)
        entry = entries.setdefault(key, {
            "category": category,
            "node_id": node,
            "count": 0,
            "dlcs": set(),
            "decode_errors": 0,
            "first_decode_error": None,
            "last_raw": None,
            "last_decoded": None,
        })
        entry["count"] += 1
        entry["dlcs"].add(len(frame.data))
        entry["last_raw"] = frame.data.hex(" ")
        if frame.timestamp is not None:
            timestamps[key].append(frame.timestamp)
        try:
            decoded = _decode(frame, category, limits)
        except (MITCodecError, CanopenImuDecodeError, ValueError) as exc:
            entry["decode_errors"] += 1
            entry["first_decode_error"] = entry["first_decode_error"] or str(exc)
            continue
        if decoded is not None:
            entry["last_decoded"] = decoded
        if category == "mit_special":
            specials[(decoded["special"], key)] += 1
        elif category == "mit_command":
            command_ids[key] += 1
        elif category == "mit_feedback" and decoded["error_code"]:
            feedback_errors[(key, decoded["error_code"])] += 1

    for key, entry in entries.items():
        entry["dlcs"] = sorted(entry["dlcs"])
        stamps = timestamps.get(key, [])
        gaps = [(b - a) * 1000.0 for a, b in zip(stamps, stamps[1:])]
        entry["period_ms"] = (
            {"mean": statistics.fmean(gaps), "min": min(gaps), "max": max(gaps)} if gaps else None
        )

    alerts = []
    for (name, key), count in sorted(specials.items()):
        alerts.append({"level": "warning", "code": f"MIT_SPECIAL_{name}",
                       "message": f"{count} frame(s) with the {name} payload on {key}."})
    if command_ids:
        alerts.append({"level": "warning", "code": "MIT_COMMAND_FRAMES_OBSERVED",
                       "message": f"{sum(command_ids.values())} MIT command frame(s) on "
                                  f"{', '.join(sorted(command_ids))}: something on this bus "
                                  "was commanding motors during the capture."})
    for (key, code), count in sorted(feedback_errors.items()):
        alerts.append({"level": "warning", "code": "MIT_FEEDBACK_ERROR_CODE",
                       "message": f"{key}: error 0x{code:X} ({ERROR_NAMES.get(code, 'UNKNOWN')}) "
                                  f"in {count} feedback frame(s)."})
    for key, entry in sorted(entries.items()):
        if entry["decode_errors"]:
            alerts.append({"level": "warning", "code": "DECODE_ERRORS",
                           "message": f"{key}: {entry['decode_errors']} frame(s) failed to decode; "
                                      f"first: {entry['first_decode_error']}"})
    if directions.get("tx_logged"):
        alerts.append({"level": "info", "code": "TX_LOGGED_FRAMES",
                       "message": f"{directions['tx_logged']} frame(s) were logged by the capture "
                                  "tool as its own transmit attempts."})

    return {
        "evidence": EVIDENCE_LABEL,
        "limits_source": limits_source or NOMINAL_LIMITS_LABEL,
        "notes": [TEMPERATURE_NOTE],
        "frames": total,
        "directions": dict(directions),
        "ids": {key: entries[key] for key in sorted(entries, key=lambda k: int(k, 16))},
        "alerts": alerts,
    }


def _format_text(report: dict, source: str) -> str:
    lines = [
        f"# CAN trace analysis: {source}",
        "",
        f"Evidence: {report['evidence']}",
        f"MIT scaling: {report['limits_source']}",
        f"Notes: {' '.join(report['notes'])}",
        f"Frames: {report['frames']} {report['directions']}"
        + (f", unparsed lines: {report['unparsed_lines']}" if report.get("unparsed_lines") else ""),
        "",
        "| ID | Category | Node | Count | Period ms mean/min/max | Decode errors | Last decoded |",
        "|---|---|---|---|---|---|---|",
    ]
    for key, entry in report["ids"].items():
        period = entry["period_ms"]
        period_text = (f"{period['mean']:.3f}/{period['min']:.3f}/{period['max']:.3f}"
                       if period else "-")
        decoded = json.dumps(entry["last_decoded"], ensure_ascii=False) if entry["last_decoded"] else "-"
        node = entry["node_id"] if entry["node_id"] is not None else "-"
        lines.append(f"| {key} | {entry['category']} | {node} | {entry['count']} | {period_text} "
                     f"| {entry['decode_errors']} | {decoded} |")
    lines += ["", "## Alerts"]
    lines += [f"- [{a['level']}] {a['code']}: {a['message']}" for a in report["alerts"]] or ["- none"]
    return "\n".join(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Offline, read-only CAN trace analysis.")
    parser.add_argument("trace", help="candump -L log or DEXMART JSONL capture")
    parser.add_argument("--preflight", help="Node 6 SDO preflight JSONL for drive-specific MIT scaling")
    parser.add_argument("--imu-node", type=int, default=8,
                        help="HI14 CANopen node ID (default 8, per config/system.yaml imu_node_id)")
    parser.add_argument("--json", action="store_true", help="emit the full report as JSON")
    args = parser.parse_args(argv)

    limits, source = DEFAULT_LIMITS, None
    try:
        if args.preflight:
            limits, _ = load_preflight(args.preflight)
            source = str(args.preflight)
        text = Path(args.trace).read_text(encoding="utf-8")
    except (OSError, DriveRangeError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    frames, unparsed = [], 0
    for line in text.splitlines():
        try:
            frames.append(parse_line(line))
        except TraceFormatError:
            unparsed += 1
    report = analyze(frames, limits=limits, limits_source=source, imu_node_id=args.imu_node)
    report["unparsed_lines"] = unparsed
    if unparsed:
        report["alerts"].append({"level": "warning", "code": "UNPARSED_LINES",
                                 "message": f"{unparsed} line(s) were not recognized and were skipped."})
    print(json.dumps(report, indent=2, ensure_ascii=False) if args.json else _format_text(report, args.trace))
    return 0


if __name__ == "__main__":
    sys.exit(main())
