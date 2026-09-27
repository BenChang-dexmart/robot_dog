"""Read-only CANopen SDO inventory for the single Node 6 bench drive.

The only application frames emitted here are SDO upload requests (0x40) and
upload segment requests (0x60/0x70). No parameter download is implemented.
"""

from __future__ import annotations

import json
import time
from typing import TextIO

from .socketcan_transport import CANFrame, SocketCANTransport


class SDOPreflightError(RuntimeError):
    """An SDO response is absent, malformed, or belongs to another node."""


NODE = 6
REQUEST_ID = 0x600 + NODE
RESPONSE_ID = 0x580 + NODE
PARAMETERS = (
    ("01-11", 0x3001, 0x0B),
    ("01-29", 0x3001, 0x1D),
    ("01-30", 0x3001, 0x1E),
    ("01-31", 0x3001, 0x1F),
    ("07-23", 0x3007, 0x17),
    ("07-24", 0x3007, 0x18),
    ("07-25", 0x3007, 0x19),
    ("09-19", 0x3009, 0x13),
    ("09-22", 0x3009, 0x16),
    ("09-32", 0x3009, 0x20),
)


def _record(log: TextIO, **fields: object) -> None:
    log.write(json.dumps(fields, sort_keys=True, ensure_ascii=False) + "\n")
    log.flush()


def _frame_record(frame: CANFrame) -> dict[str, object]:
    return {
        "can_id": f"0x{frame.arbitration_id:03X}",
        "data": frame.data.hex(" ").upper(),
        "dlc": frame.dlc,
        "timestamp": frame.timestamp,
        "received_monotonic_ns": frame.received_monotonic_ns,
        "is_extended_id": frame.is_extended_id,
        "is_remote_frame": frame.is_remote_frame,
        "is_error_frame": frame.is_error_frame,
        "is_fd": frame.is_fd,
    }


def _send(transport: SocketCANTransport, payload: bytes, log: TextIO, label: str) -> None:
    _record(log, event="SDO_TX_ATTEMPT", label=label, can_id=f"0x{REQUEST_ID:03X}",
            dlc=8, data=payload.hex(" ").upper())
    receipt = transport.send(REQUEST_ID, payload)
    _record(log, event="SDO_TX_SUBMITTED", label=label,
            submitted_monotonic_ns=receipt.submitted_monotonic_ns)


def _receive(transport: SocketCANTransport, log: TextIO, label: str, timeout: float) -> bytes:
    deadline = time.monotonic() + timeout
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise SDOPreflightError(f"SDO timeout waiting for {label} from Node 6")
        frame = transport.receive(timeout=remaining)
        if frame is None:
            continue
        _record(log, event="CAN_RX", label=label, **_frame_record(frame))
        can_id = frame.arbitration_id
        if 0x580 <= can_id <= 0x5FF and can_id != RESPONSE_ID:
            raise SDOPreflightError(f"SDO response for wrong node: 0x{can_id:03X}, expected 0x{RESPONSE_ID:03X}")
        if can_id != RESPONSE_ID:
            continue
        if (frame.is_extended_id or frame.is_remote_frame or frame.is_error_frame or frame.is_fd
                or frame.dlc != 8 or len(frame.data) != 8):
            raise SDOPreflightError(f"malformed SDO response for {label}")
        if frame.data[0] == 0x80:
            code = int.from_bytes(frame.data[4:8], "little")
            raise SDOPreflightError(f"SDO abort for {label}: 0x{code:08X}")
        return frame.data


def read_object(transport: SocketCANTransport, index: int, subindex: int,
                log: TextIO, *, timeout: float = 1.0) -> bytes:
    """Upload one object with exact index, subindex, size and toggle checks."""
    label = f"{index:04X}:{subindex:02X}"
    key = index.to_bytes(2, "little") + bytes([subindex])
    _send(transport, b"\x40" + key + bytes(4), log, label)
    response = _receive(transport, log, label, timeout)
    if response[1:4] != key:
        raise SDOPreflightError(f"SDO index/subindex mismatch for {label}: got {response[1:4].hex(' ')}")
    command = response[0]
    if command & 0xE0 != 0x40:
        raise SDOPreflightError(f"unexpected SDO upload command 0x{command:02X} for {label}")
    expedited = bool(command & 0x02)
    sized = bool(command & 0x01)
    if expedited:
        if not sized:
            raise SDOPreflightError(f"unsized expedited SDO response for {label}")
        size = 4 - ((command >> 2) & 0x03)
        return response[4:4 + size]
    if command != 0x41:
        raise SDOPreflightError(f"unsupported segmented SDO response 0x{command:02X} for {label}")
    size = int.from_bytes(response[4:8], "little")
    if size > 128:
        raise SDOPreflightError(f"SDO object {label} exceeds 128-byte identity limit")
    collected = bytearray()
    toggle = 0
    while True:
        _send(transport, bytes([0x60 | (toggle << 4)]) + bytes(7), log, label)
        segment = _receive(transport, log, label, timeout)
        command = segment[0]
        if command & 0xE0 != 0x00 or (command >> 4) & 1 != toggle:
            raise SDOPreflightError(f"SDO segment toggle/command mismatch for {label}")
        unused = (command >> 1) & 7
        last = bool(command & 1)
        if unused and not last:
            raise SDOPreflightError(f"nonfinal SDO segment has unused bytes for {label}")
        collected.extend(segment[1:8 - unused])
        if len(collected) > size:
            raise SDOPreflightError(f"SDO segment exceeds announced size for {label}")
        if last:
            if len(collected) != size:
                raise SDOPreflightError(f"SDO size mismatch for {label}: {len(collected)} != {size}")
            return bytes(collected)
        toggle ^= 1


def run_preflight(transport: SocketCANTransport, log: TextIO, *, timeout: float = 1.0) -> dict[str, object]:
    """Inventory the known bench identity and MIT parameters without writes."""
    identity: dict[str, str] = {}
    for name, index in (("device", 0x1008), ("hardware", 0x1009), ("firmware", 0x100A)):
        value = read_object(transport, index, 0, log, timeout=timeout)
        try:
            identity[name] = value.rstrip(b"\x00 ").decode("ascii")
        except UnicodeDecodeError as exc:
            raise SDOPreflightError(f"non-ASCII identity object {name}") from exc
        _record(log, event="IDENTITY", name=name, value=identity[name])
    if identity["device"] != "01-OMS2C-N015RE" or identity["hardware"] != "02" or not identity["firmware"].startswith("OMS2MD1"):
        raise SDOPreflightError(f"unexpected bench drive identity: {identity}")

    parameters: dict[str, int] = {}
    # Read the configured node first, so a wrong target fails before the rest.
    ordered = (PARAMETERS[-3],) + PARAMETERS[:-3] + PARAMETERS[-2:]
    for name, index, subindex in ordered:
        value = read_object(transport, index, subindex, log, timeout=timeout)
        if len(value) != 2:
            raise SDOPreflightError(f"{name} expected unsigned16, got {len(value)} bytes")
        parameters[name] = int.from_bytes(value, "little")
        _record(log, event="PARAMETER", name=name, value=parameters[name], raw=value.hex(" ").upper())
        if name == "09-19" and parameters[name] != NODE:
            raise SDOPreflightError(f"09-19 reports Node {parameters[name]}, expected Node 6")
    if parameters["09-22"] != 4 or parameters["09-32"] != 1:
        raise SDOPreflightError("drive CAN route or 1 Mbps setting differs from known bench values")
    result: dict[str, object] = {"identity": identity, "parameters": parameters,
                                 "mode": "MIT" if parameters["01-11"] == 6 else "not MIT"}
    _record(log, event="PREFLIGHT_PASS", **result)
    return result
