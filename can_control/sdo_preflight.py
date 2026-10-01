"""Read-only CANopen SDO inventory for one explicitly confirmed drive node.

The only application frames emitted here are SDO upload requests (0x40) and
upload segment requests (0x60/0x70). No parameter download is implemented.
Node 6 is the default; other nodes (1-15) must be passed explicitly.
"""

from __future__ import annotations

import json
import time
from typing import TextIO

from .socketcan_transport import CANFrame, SocketCANTransport


class SDOPreflightError(RuntimeError):
    """An SDO response is absent, malformed, or belongs to another node."""


class SDOAbort(SDOPreflightError):
    """The drive answered with an SDO abort (for example, no such object)."""


class SDOTimeout(SDOPreflightError):
    """No SDO response arrived before the timeout."""


DEFAULT_NODE = 6
KNOWN_DEVICE = "01-OMS2C-N015RE"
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
# Optional reads for comparing drives. A failure here never fails the preflight.
# Indices are EEP objects from the vendor tables (CANopen v8 p.87-88); meanings of
# 01-04 and 01-12 are UNKNOWN in the vendor documents.
EXTRA_PARAMETERS = (
    ("01-04", 0x3001, 0x04),
    ("01-12", 0x3001, 0x0C),
    ("03-05", 0x3003, 0x05),
    ("05-30", 0x3005, 0x1E),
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


def _check_node(node_id: int) -> int:
    if type(node_id) is not int or not 1 <= node_id <= 15:
        raise SDOPreflightError(f"node id must be an integer in 1..15, got {node_id!r}")
    return node_id


def _send(transport: SocketCANTransport, payload: bytes, log: TextIO, label: str, node_id: int) -> None:
    request_id = 0x600 + node_id
    _record(log, event="SDO_TX_ATTEMPT", label=label, can_id=f"0x{request_id:03X}",
            dlc=8, data=payload.hex(" ").upper())
    receipt = transport.send(request_id, payload)
    _record(log, event="SDO_TX_SUBMITTED", label=label,
            submitted_monotonic_ns=receipt.submitted_monotonic_ns)


def _receive(transport: SocketCANTransport, log: TextIO, label: str, timeout: float,
             node_id: int) -> bytes:
    response_id = 0x580 + node_id
    deadline = time.monotonic() + timeout
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise SDOTimeout(f"SDO timeout waiting for {label} from Node {node_id}")
        frame = transport.receive(timeout=remaining)
        if frame is None:
            continue
        _record(log, event="CAN_RX", label=label, **_frame_record(frame))
        can_id = frame.arbitration_id
        if 0x580 <= can_id <= 0x5FF and can_id != response_id:
            raise SDOPreflightError(f"SDO response for wrong node: 0x{can_id:03X}, expected 0x{response_id:03X}")
        if can_id != response_id:
            continue
        if (frame.is_extended_id or frame.is_remote_frame or frame.is_error_frame or frame.is_fd
                or frame.dlc != 8 or len(frame.data) != 8):
            raise SDOPreflightError(f"malformed SDO response for {label}")
        if frame.data[0] == 0x80:
            code = int.from_bytes(frame.data[4:8], "little")
            raise SDOAbort(f"SDO abort for {label}: 0x{code:08X}")
        return frame.data


def read_object(transport: SocketCANTransport, index: int, subindex: int,
                log: TextIO, *, timeout: float = 1.0, node_id: int = DEFAULT_NODE) -> bytes:
    """Upload one object with exact index, subindex, size and toggle checks."""
    _check_node(node_id)
    label = f"{index:04X}:{subindex:02X}"
    key = index.to_bytes(2, "little") + bytes([subindex])
    _send(transport, b"\x40" + key + bytes(4), log, label, node_id)
    response = _receive(transport, log, label, timeout, node_id)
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
        _send(transport, bytes([0x60 | (toggle << 4)]) + bytes(7), log, label, node_id)
        segment = _receive(transport, log, label, timeout, node_id)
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


def run_preflight(transport: SocketCANTransport, log: TextIO, *, timeout: float = 1.0,
                  node_id: int = DEFAULT_NODE,
                  allow_unknown_identity: bool = False) -> dict[str, object]:
    """Inventory the drive identity and MIT parameters of one node without writes.

    A device string other than the known bench drive aborts unless the caller
    passes ``allow_unknown_identity``; the override is recorded in the evidence.
    """
    _check_node(node_id)
    identity: dict[str, str] = {}
    for name, index in (("device", 0x1008), ("hardware", 0x1009), ("firmware", 0x100A)):
        value = read_object(transport, index, 0, log, timeout=timeout, node_id=node_id)
        try:
            identity[name] = value.rstrip(b"\x00 ").decode("ascii")
        except UnicodeDecodeError as exc:
            raise SDOPreflightError(f"non-ASCII identity object {name}") from exc
        _record(log, event="IDENTITY", name=name, value=identity[name])
    known = (identity["device"] == KNOWN_DEVICE and identity["hardware"] == "02"
             and identity["firmware"].startswith("OMS2MD1"))
    if not known:
        if not allow_unknown_identity:
            raise SDOPreflightError(f"unexpected bench drive identity: {identity}")
        _record(log, event="IDENTITY_OVERRIDE", node_id=node_id, identity=identity,
                note="operator allowed a device other than the known bench drive")

    parameters: dict[str, int] = {}
    # Read the configured node first, so a wrong target fails before the rest.
    ordered = (PARAMETERS[-3],) + PARAMETERS[:-3] + PARAMETERS[-2:]
    for name, index, subindex in ordered:
        value = read_object(transport, index, subindex, log, timeout=timeout, node_id=node_id)
        if len(value) != 2:
            raise SDOPreflightError(f"{name} expected unsigned16, got {len(value)} bytes")
        parameters[name] = int.from_bytes(value, "little")
        _record(log, event="PARAMETER", name=name, value=parameters[name], raw=value.hex(" ").upper())
        if name == "09-19" and parameters[name] != node_id:
            raise SDOPreflightError(f"09-19 reports Node {parameters[name]}, expected Node {node_id}")
    if parameters["09-22"] != 4 or parameters["09-32"] != 1:
        raise SDOPreflightError("drive CAN route or 1 Mbps setting differs from known bench values")
    extra: dict[str, int] = {}
    unavailable: list[str] = []
    for position, (name, index, subindex) in enumerate(EXTRA_PARAMETERS):
        try:
            value = read_object(transport, index, subindex, log, timeout=timeout, node_id=node_id)
            if len(value) != 2:
                raise SDOAbort(f"{name} expected unsigned16, got {len(value)} bytes")
        except (SDOAbort, SDOTimeout) as exc:
            # Stop at the first failure: after a timeout a late reply could be
            # mistaken for the next object's answer.
            unavailable = [n for n, _, _ in EXTRA_PARAMETERS[position:]]
            _record(log, event="PARAMETER_UNAVAILABLE", name=name, error=str(exc), skipped=unavailable[1:])
            break
        extra[name] = int.from_bytes(value, "little")
        _record(log, event="EXTRA_PARAMETER", name=name, value=extra[name], raw=value.hex(" ").upper())
    result: dict[str, object] = {"node_id": node_id, "identity": identity, "parameters": parameters,
                                 "extra_parameters": extra,
                                 "mode": "MIT" if parameters["01-11"] == 6 else "not MIT"}
    if unavailable:
        result["extra_unavailable"] = unavailable
    if not known:
        result["identity_override"] = True
    _record(log, event="PREFLIGHT_PASS", **result)
    return result
