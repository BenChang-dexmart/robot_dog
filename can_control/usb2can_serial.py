"""Pure offline codec for the DingLAB (SOULDE Studio) USB2CAN serial protocol.

The adapter is a USB CDC-ACM device (VID 1483, PID 1110-1113), not a SocketCAN
netdev.  This module only converts bytes; it opens no tty and sends nothing.

Frame layout (17 bytes, both directions), taken from the vendor
``libusb_can.so`` ``sendUSBCAN``/``readUSBCAN`` disassembly, 2026-10-08:

    [0] header  0xA8 host->module, 0xA9 module->host
    [1] channel 1 or 2
    [2:6] CAN ID, uint32 little-endian
    [6] frame type, 0 standard / 1 extended
    [7] data length 0..8
    [8:16] data, zero padded to 8 bytes
    [16] CRC8 (Maxim table, init 0xFF) over bytes 0..15

The manual's 13-byte example is abridged; the vendor library always writes 17.
UNVERIFIED on hardware: that module->host frames also carry a valid CRC8 (the
vendor library does not check it).  ``verify_crc=False`` is the knob if not.
"""

from __future__ import annotations

from dataclasses import dataclass
import struct
from typing import Final

TX_HEADER: Final = 0xA8
RX_HEADER: Final = 0xA9
FRAME_LEN: Final = 17
_STD_MAX: Final = 0x7FF
_EXT_MAX: Final = 0x1FFFFFFF


class Usb2CanError(ValueError):
    """Raised when a frame does not match the USB2CAN serial contract."""


def crc8(data: bytes, crc: int = 0xFF) -> int:
    """Reflected CRC8, poly 0x8C (same table as the manual appendix)."""
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8C if crc & 1 else crc >> 1
    return crc


@dataclass(frozen=True)
class Usb2CanFrame:
    channel: int
    can_id: int
    extended: bool
    data: bytes


def _check(frame: Usb2CanFrame) -> None:
    if frame.channel not in (1, 2):
        raise Usb2CanError(f"channel must be 1 or 2, got {frame.channel}")
    limit = _EXT_MAX if frame.extended else _STD_MAX
    if not 0 <= frame.can_id <= limit:
        raise Usb2CanError(f"CAN ID 0x{frame.can_id:X} out of range")
    if len(frame.data) > 8:
        raise Usb2CanError(f"data length {len(frame.data)} > 8")


def encode_frame(frame: Usb2CanFrame, header: int = TX_HEADER) -> bytes:
    _check(frame)
    body = struct.pack(
        "<BBIBB8s",
        header,
        frame.channel,
        frame.can_id,
        int(frame.extended),
        len(frame.data),
        bytes(frame.data),
    )
    return body + bytes([crc8(body)])


def decode_frame(raw: bytes, verify_crc: bool = True) -> Usb2CanFrame:
    if len(raw) != FRAME_LEN:
        raise Usb2CanError(f"frame must be {FRAME_LEN} bytes, got {len(raw)}")
    if raw[0] != RX_HEADER:
        raise Usb2CanError(f"header 0x{raw[0]:02X} is not 0x{RX_HEADER:02X}")
    if verify_crc and crc8(raw[:16]) != raw[16]:
        raise Usb2CanError("CRC8 mismatch")
    _, channel, can_id, ftype, length, data = struct.unpack("<BBIBB8s", raw[:16])
    if ftype not in (0, 1):
        raise Usb2CanError(f"frame type {ftype} is not 0 or 1")
    if length > 8:
        raise Usb2CanError(f"data length {length} > 8")
    frame = Usb2CanFrame(channel, can_id, bool(ftype), data[:length])
    _check(frame)
    return frame


class Usb2CanDeframer:
    """Splits a module->host byte stream into frames, resyncing on bad bytes."""

    def __init__(self, verify_crc: bool = True) -> None:
        self._buf = bytearray()
        self._verify_crc = verify_crc
        self.crc_errors = 0
        self.dropped_bytes = 0

    def feed(self, chunk: bytes) -> list[Usb2CanFrame]:
        self._buf += chunk
        frames = []
        while True:
            start = self._buf.find(RX_HEADER)
            if start < 0:
                self.dropped_bytes += len(self._buf)
                self._buf.clear()
                return frames
            if start:
                self.dropped_bytes += start
                del self._buf[:start]
            if len(self._buf) < FRAME_LEN:
                return frames
            try:
                frames.append(decode_frame(bytes(self._buf[:FRAME_LEN]), self._verify_crc))
            except Usb2CanError as exc:
                if "CRC" in str(exc):
                    self.crc_errors += 1
                self.dropped_bytes += 1
                del self._buf[:1]  # resync from the next 0xA9
                continue
            del self._buf[:FRAME_LEN]
