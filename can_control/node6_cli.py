"""Gated Node 6 MIT feedback monitor and one-shot mode commands."""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
import math
import sys
import time
from typing import Sequence

from .mit_codec import DEFAULT_LIMITS, ERROR_NAMES, MITCodecError, MITFeedback, MITLimits, SpecialCommand, decode_feedback, pack_special_command
from .drive_ranges import DriveRangeError, load_preflight
from .interface_status import (
    CLIError,
    InterfaceStatus,
    inspect_interface,
    parse_interface_status,
    require_ready_interface as _require_ready_interface,
    require_transmit_ready_interface as _require_transmit_ready_interface,
)
from .socketcan_transport import CANFrame, SocketCANTransport, TransportError
from .sdo_preflight import SDOPreflightError, run_preflight

def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="node6-cli",
        description="Node 6 MIT diagnostics. The monitor never transmits CAN frames. "
                    "Needs a physical CAN interface with a bitrate; it refuses vcan/vxcan interfaces (no bitrate), including the USB2CAN bridges on the IPC.",
    )
    commands = parser.add_subparsers(dest="command", required=True)

    decode = commands.add_parser("decode", help="decode one captured feedback frame offline")
    decode.add_argument("--can-id", required=True, type=_parse_int)
    decode.add_argument("--data", required=True, help="8 payload bytes in hex, with or without spaces")
    decode.add_argument("--preflight", help="Node 6 SDO preflight JSONL for actual P/V/T scaling")

    listen = commands.add_parser("listen", help="monitor raw frames and decode valid Node 6 feedback")
    listen.add_argument("--channel", required=True)
    listen.add_argument("--confirm-bitrate", required=True, type=_parse_int)
    listen.add_argument("--poll-ms", type=_positive_int, default=100)
    listen.add_argument("--preflight", help="Node 6 SDO preflight JSONL; without it frames remain raw")

    preflight = commands.add_parser("preflight", help="read-only SDO identity and MIT parameter inventory of one confirmed node (1-15)")
    preflight.add_argument("--channel", required=True)
    preflight.add_argument("--confirm-bitrate", required=True, type=_positive_int)
    preflight.add_argument("--confirm-node-id", required=True, type=_parse_int)
    preflight.add_argument("--allow-unknown-identity", action="store_true",
                           help="continue if the device string is not the known bench drive; recorded in the evidence")
    preflight.add_argument("--output", required=True, help="new JSONL evidence file; existing files are preserved")
    preflight.add_argument("--timeout-seconds", type=_positive_float, default=1.0)

    special = commands.add_parser("special", help="submit exactly one guarded Node 6 mode command")
    special.add_argument("action", choices=("enable", "disable"),
                         help="enable sends Enter Motor Mode and exits: the motor stays in motor mode until special disable is sent")
    special.add_argument("--channel", required=True)
    special.add_argument("--confirm-bitrate", required=True, type=_parse_int)
    special.add_argument("--confirm-node-id", required=True, type=_parse_int)
    special.add_argument("--confirm-mode-mit", action="store_true")
    special.add_argument("--fixture-secured", action="store_true")
    special.add_argument("--other-can-senders-stopped", action="store_true")
    special.add_argument("--enable-target-behavior-confirmed", action="store_true")
    special.add_argument("--watch-seconds", type=_nonnegative_float, default=1.0)
    special.add_argument("--preflight", required=True, help="successful SDO preflight with 01-11=6")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        if args.command == "decode":
            return _decode_offline(args.can_id, args.data, args.preflight)
        if args.command == "listen":
            return _listen(args)
        if args.command == "preflight":
            return _preflight(args)
        if args.command == "special":
            return _send_special(args)
        parser.error("unknown command")
    except (CLIError, MITCodecError, TransportError, SDOPreflightError, DriveRangeError, OSError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    return 2


def _decode_offline(can_id: int, hex_data: str, preflight: str | None = None) -> int:
    try:
        data = bytes.fromhex(hex_data)
    except ValueError as exc:
        raise CLIError("--data must contain hexadecimal bytes") from exc
    try:
        limits = load_preflight(preflight)[0] if preflight else DEFAULT_LIMITS
        feedback = decode_feedback(can_id, data, limits)
    except MITCodecError as exc:
        print(
            json.dumps(
                {"can_id": can_id, "data": data.hex(" "), "decode_rejected": str(exc)},
                sort_keys=True,
            )
        )
        return 1
    print(json.dumps(_feedback_json(feedback, limits), sort_keys=True))
    return 0


def _listen(args: argparse.Namespace) -> int:
    status = inspect_interface(args.channel)
    _require_ready_interface(status, args.confirm_bitrate)
    limits = load_preflight(args.preflight)[0] if args.preflight else None
    listen_only_label = {True: "on", False: "off", None: "unknown"}[status.listen_only]
    print(
        f"Listening on {status.channel} at {status.bitrate} bit/s. "
        f"No application frames will be sent; hardware listen-only is {listen_only_label}. "
        "When off, the CAN controller may ACK traffic.",
        file=sys.stderr,
        flush=True,
    )
    try:
        with SocketCANTransport(status.channel) as transport:
            while True:
                frame = transport.receive(timeout=args.poll_ms / 1000.0)
                if frame is not None:
                    print(json.dumps(_frame_json(frame, limits=limits), sort_keys=True), flush=True)
    except KeyboardInterrupt:
        print("Stopped listening.", file=sys.stderr)
        return 0


def _send_special(args: argparse.Namespace) -> int:
    _validate_special_confirmations(args)
    if not sys.stdin.isatty():
        raise CLIError("special commands require an interactive terminal confirmation")

    status = inspect_interface(args.channel)
    _require_transmit_ready_interface(status, args.confirm_bitrate)
    limits, mode = load_preflight(args.preflight)
    if mode != 6:
        raise CLIError(f"preflight 01-11={mode}; raw MIT mode 6 is required")
    action = SpecialCommand.ENTER_MOTOR_MODE if args.action == "enable" else SpecialCommand.EXIT_MOTOR_MODE
    phrase = f"SEND {args.action.upper()} NODE 6"
    if args.action == "enable":
        print(
            "Enable may reuse a retained motor command. Confirmed target behavior and a secured fixture are required.",
            file=sys.stderr,
        )
        print(
            "This command exits without sending Exit Motor Mode: the motor stays in motor mode, and special disable must follow.",
            file=sys.stderr,
        )
    else:
        print(
            "Disable may remove motor torque. Confirm the fixture can safely support the resulting state.",
            file=sys.stderr,
        )
    print("Stop every other CAN sender and keep a physical stop method available.", file=sys.stderr)
    print(f"To submit exactly one frame, type: {phrase}", file=sys.stderr)
    if input("> ").strip() != phrase:
        print("No frame submitted.", file=sys.stderr)
        return 1

    # Re-read link state immediately before opening the bus to catch changes
    # between confirmation and the requested action.
    status = inspect_interface(args.channel)
    _require_transmit_ready_interface(status, args.confirm_bitrate)
    payload = pack_special_command(6, action)
    with SocketCANTransport(status.channel) as transport:
        receipt = transport.send(0x006, payload)
        print(
            json.dumps(
                {
                    "event": "TX_SUBMITTED",
                    "meaning": "host submission only; motor execution is unconfirmed",
                    "channel": receipt.channel,
                    "can_id": f"0x{receipt.arbitration_id:03X}",
                    "data": receipt.data.hex(" ").upper(),
                    "submitted_monotonic_ns": receipt.submitted_monotonic_ns,
                },
                sort_keys=True,
            ),
            flush=True,
        )
        _watch_feedback(transport, args.watch_seconds, limits)
    return 0


def _require_preflight_node(node_id: int) -> None:
    if not 1 <= node_id <= 15:
        raise CLIError("preflight needs an explicitly confirmed Node ID in 1..15")


def _preflight(args: argparse.Namespace) -> int:
    _require_preflight_node(args.confirm_node_id)
    status = inspect_interface(args.channel)
    _require_transmit_ready_interface(status, args.confirm_bitrate)
    if status.bitrate != 1_000_000:
        raise CLIError("this bench preflight requires the confirmed 1 Mbps bitrate")
    try:
        with open(args.output, "x", encoding="utf-8") as log:
            log.write(json.dumps({"event": "PREFLIGHT_START", "channel": status.channel,
                                  "bitrate": status.bitrate, "node_id": args.confirm_node_id}) + "\n")
            log.flush()
            try:
                with SocketCANTransport(status.channel) as transport:
                    result = run_preflight(transport, log, timeout=args.timeout_seconds,
                                           node_id=args.confirm_node_id,
                                           allow_unknown_identity=args.allow_unknown_identity)
            except (SDOPreflightError, TransportError) as exc:
                log.write(json.dumps({"event": "PREFLIGHT_FAIL", "error": str(exc)}) + "\n")
                log.flush()
                raise
    except (SDOPreflightError, TransportError) as exc:
        raise CLIError(f"preflight failed; partial raw evidence is in {args.output}: {exc}") from exc
    print(json.dumps(result, sort_keys=True))
    print(f"Raw SDO evidence: {args.output}", file=sys.stderr)
    return 0


def _validate_special_confirmations(args: argparse.Namespace) -> None:
    if args.confirm_node_id != 6:
        raise CLIError("this CLI only supports an explicitly confirmed Node 6")
    if args.confirm_bitrate <= 0:
        raise CLIError("confirmed bitrate must be a positive integer")
    if not args.confirm_mode_mit:
        raise CLIError("confirm the drive is in MIT mode before a special command")
    if not args.fixture_secured:
        raise CLIError("confirm the motor is secured in a suitable fixture")
    if not args.other_can_senders_stopped:
        raise CLIError("confirm that every other CAN sender is stopped")
    if args.action == "enable" and not args.enable_target_behavior_confirmed:
        raise CLIError("confirm Enable target-retention behavior before enabling")


def _watch_feedback(transport: SocketCANTransport, seconds: float, limits: MITLimits) -> None:
    if seconds <= 0:
        return
    deadline = time.monotonic() + seconds
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return
        frame = transport.receive(timeout=min(remaining, 0.1))
        if frame is not None:
            print(json.dumps(_frame_json(frame, limits=limits), sort_keys=True), flush=True)


def _frame_json(frame: CANFrame, *, limits: MITLimits | None = DEFAULT_LIMITS) -> dict[str, object]:
    raw = asdict(frame)
    raw["data"] = frame.data.hex(" ").upper()
    if limits is None:
        raw["decode_unavailable"] = "load Node 6 drive preflight to scale P/V/T"
        return raw
    try:
        feedback = decode_feedback(
            frame.arbitration_id,
            frame.data,
            limits,
            is_extended_id=frame.is_extended_id,
            is_remote_frame=frame.is_remote_frame,
            is_error_frame=frame.is_error_frame,
            is_fd=frame.is_fd,
        )
    except MITCodecError as exc:
        raw["decode_rejected"] = str(exc)
    else:
        raw["feedback"] = _feedback_json(feedback, limits)
        raw["decode_limits"] = "loaded drive preflight" if limits != DEFAULT_LIMITS else "protocol nominal; actual drive ranges unconfirmed"
    return raw


def _feedback_json(feedback: MITFeedback, limits: MITLimits = DEFAULT_LIMITS) -> dict[str, object]:
    values = asdict(feedback)
    values["error_name"] = ERROR_NAMES[feedback.error_code]
    values["decode_limits"] = "loaded drive preflight" if limits != DEFAULT_LIMITS else "protocol nominal; actual drive ranges unconfirmed"
    return values


def _parse_int(value: str) -> int:
    try:
        return int(value, 0)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("expected an integer (decimal or 0x-prefixed)") from exc


def _positive_int(value: str) -> int:
    parsed = _parse_int(value)
    if parsed <= 0:
        raise argparse.ArgumentTypeError("value must be positive")
    return parsed


def _nonnegative_float(value: str) -> float:
    try:
        parsed = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("expected a number") from exc
    if not math.isfinite(parsed) or parsed < 0:
        raise argparse.ArgumentTypeError("value must be finite and non-negative")
    return parsed


def _positive_float(value: str) -> float:
    parsed = _nonnegative_float(value)
    if parsed == 0:
        raise argparse.ArgumentTypeError("value must be positive")
    return parsed


if __name__ == "__main__":
    raise SystemExit(main())
