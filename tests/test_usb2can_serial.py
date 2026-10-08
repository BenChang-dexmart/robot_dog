"""Offline tests for the DingLAB USB2CAN serial codec (no tty, no CAN)."""

import pytest

from can_control.usb2can_serial import (
    FRAME_LEN,
    RX_HEADER,
    TX_HEADER,
    Usb2CanDeframer,
    Usb2CanError,
    Usb2CanFrame,
    crc8,
    decode_frame,
    encode_frame,
)


def _rx(frame: Usb2CanFrame) -> bytes:
    return encode_frame(frame, header=RX_HEADER)


def test_crc8_matches_manual_example():
    # Manual v2.5 example: "A8 01 FF 07 00 00 00 04 FF FF 00 82 E1", CRC E1.
    assert crc8(bytes.fromhex("A801FF0700000004FFFF0082")) == 0xE1


def test_encode_is_fixed_17_bytes_like_vendor_sendUSBCAN():
    # Layout taken from libusb_can.so sendUSBCAN: header, channel, id u32 LE,
    # frame type, length, 8 data bytes (zero padded), CRC8 over bytes 0..15.
    raw = encode_frame(Usb2CanFrame(1, 0x7FF, False, b"\xff\xff\x00\x82"))
    assert len(raw) == FRAME_LEN == 17
    assert raw[:16] == bytes.fromhex("A801FF0700000004FFFF008200000000")
    assert raw[0] == TX_HEADER
    assert raw[16] == crc8(raw[:16])


def test_round_trip_standard_and_extended():
    for frame in (
        Usb2CanFrame(1, 0x00B, False, bytes(range(8))),
        Usb2CanFrame(2, 0x1FFFFFFF, True, b""),
    ):
        assert decode_frame(_rx(frame)) == frame


@pytest.mark.parametrize(
    "frame",
    [
        Usb2CanFrame(0, 1, False, b""),
        Usb2CanFrame(3, 1, False, b""),
        Usb2CanFrame(1, 0x800, False, b""),
        Usb2CanFrame(1, 0x20000000, True, b""),
        Usb2CanFrame(1, 1, False, bytes(9)),
    ],
)
def test_encode_rejects_invalid(frame):
    with pytest.raises(Usb2CanError):
        encode_frame(frame)


def test_decode_rejects_bad_crc_header_and_length():
    raw = bytearray(_rx(Usb2CanFrame(1, 0x10, False, b"\x01")))
    with pytest.raises(Usb2CanError):
        decode_frame(bytes(raw[:-1]))
    bad = bytearray(raw)
    bad[-1] ^= 0xFF
    with pytest.raises(Usb2CanError):
        decode_frame(bytes(bad))
    with pytest.raises(Usb2CanError):
        decode_frame(encode_frame(Usb2CanFrame(1, 0x10, False, b"\x01")))  # 0xA8 is TX
    bad = bytearray(raw)
    bad[7] = 9  # length > 8
    bad[16] = crc8(bytes(bad[:16]))
    with pytest.raises(Usb2CanError):
        decode_frame(bytes(bad))


def test_deframer_handles_split_garbage_and_corruption():
    a = Usb2CanFrame(1, 0x00A, False, b"\x01\x02")
    b = Usb2CanFrame(2, 0x188, False, bytes(8))
    corrupt = bytearray(_rx(a))
    corrupt[10] ^= 0x55
    stream = b"\x00\xa9\x13" + bytes(corrupt) + _rx(a) + _rx(b)
    d = Usb2CanDeframer()
    out = []
    for i in range(0, len(stream), 5):  # arbitrary USB chunking
        out += d.feed(stream[i : i + 5])
    assert out == [a, b]
    assert d.crc_errors >= 1
    assert d.dropped_bytes >= 3
    assert d.feed(b"") == []


def test_bridge_packs_linux_can_frame_and_routes_by_channel():
    import socket
    import struct

    from can_control.usb2can_bridge import pump, to_can_frame

    ext = Usb2CanFrame(2, 0x123456, True, b"\xaa")
    can_id, dlc, data = struct.unpack("=IB3x8s", to_can_frame(ext))
    assert can_id == 0x123456 | socket.CAN_EFF_FLAG and dlc == 1 and data[:1] == b"\xaa"

    class Sink:
        def __init__(self):
            self.sent = []

        def send(self, raw):
            self.sent.append(raw)

    motor = Sink()
    std = Usb2CanFrame(1, 0x00B, False, bytes(8))
    stream = _rx(std) + _rx(ext)  # channel 2 unmapped: dropped, not misrouted
    assert pump(stream, Usb2CanDeframer(), {1: motor}) == 1
    assert motor.sent == [to_can_frame(std)]


def test_bridge_main_loop_over_pty_forwards_and_never_writes(monkeypatch):
    """End to end over a pty standing in for the adapter tty (no CAN socket)."""
    import os
    import select
    import threading

    from can_control import usb2can_bridge as bridge

    bound = threading.Event()
    sent = []

    class FakeSocket:
        def __init__(self, *args):
            pass

        def bind(self, addr):
            assert addr == ("vcan0",)
            bound.set()

        def send(self, raw):
            sent.append(raw)

    monkeypatch.setattr(bridge, "is_virtual_netdev", lambda name: True)
    monkeypatch.setattr(bridge.socket, "socket", FakeSocket)
    master, slave = os.openpty()
    result = []
    t = threading.Thread(
        target=lambda: result.append(bridge.main(["--tty", os.ttyname(slave), "--ch1", "vcan0"])),
        daemon=True,
    )
    t.start()
    assert bound.wait(5)  # bind happens after setraw: echo is off from here on
    frame = Usb2CanFrame(1, 0x016, False, bytes(range(8)))
    os.write(master, b"\x00" + _rx(frame) + _rx(Usb2CanFrame(2, 0x188, False, b"")))
    for _ in range(50):
        if sent:
            break
        select.select([], [], [], 0.05)
    assert sent == [bridge.to_can_frame(frame)]  # channel 2 unmapped
    assert select.select([master], [], [], 0.2)[0] == []  # nothing written back
    os.close(slave)
    os.close(master)  # adapter unplugged: read fails, bridge exits non-zero
    t.join(5)
    assert result == [1]


def test_bridge_refuses_real_netdevs(tmp_path):
    from can_control.usb2can_bridge import is_virtual_netdev

    virt = tmp_path / "devices/virtual/net/vcan_motor"
    real = tmp_path / "devices/pci0000:00/usb1/1-1/net/can_motor"
    lo = tmp_path / "devices/virtual/net/lo"
    for d, kind in ((virt, "280"), (real, "280"), (lo, "772")):
        d.mkdir(parents=True)
        (d / "type").write_text(kind + "\n")
    cls = tmp_path / "class/net"
    cls.mkdir(parents=True)
    (cls / "vcan_motor").symlink_to(virt)
    (cls / "can_motor").symlink_to(real)
    (cls / "lo").symlink_to(lo)
    assert is_virtual_netdev("vcan_motor", str(cls))
    assert not is_virtual_netdev("can_motor", str(cls))
    assert not is_virtual_netdev("lo", str(cls))
    assert not is_virtual_netdev("missing", str(cls))
