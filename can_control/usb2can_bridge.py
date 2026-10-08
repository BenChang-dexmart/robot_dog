"""RX-only bridge: DingLAB USB2CAN serial tty -> Linux vcan interfaces.

Frames the adapter receives on CAN channel 1/2 are re-injected into the vcan
named for that channel, so the DEXMART drivers, candump and the TX fence keep
working on SocketCAN.  There is deliberately no vcan -> tty path: the tty is
opened read-only and nothing is ever written to the adapter.  Adding TX needs
an operator decision and a guard update first.

Run (operator): python3 -m can_control.usb2can_bridge --tty /dev/USB2CAN0 \
    --ch1 vcan0 --ch2 vcan1
Every target must be a virtual CAN netdev (vcan/vxcan, under
/sys/devices/virtual/net); a real adapter such as gs_usb ``can_motor`` is
refused, because injecting there would bypass the TX fence and could loop
frames back onto the motor bus.  The vcan interfaces must exist and be UP.
Exits non-zero when the tty disappears so systemd can restart it.

Residual risk: cdc-acm starts with ECHO/ONLCR termios, so bytes that arrive
between open() and setraw() can be echoed back to the adapter.  setraw uses
TCSANOW and the queues are flushed right after, which narrows but does not
remove that window.
"""

from __future__ import annotations

import argparse
import os
import select
import socket
import struct
import sys
import termios
import time
import tty

from can_control.usb2can_serial import Usb2CanDeframer, Usb2CanFrame


def to_can_frame(frame: Usb2CanFrame) -> bytes:
    """Linux ``struct can_frame`` bytes for one received frame."""
    can_id = frame.can_id | (socket.CAN_EFF_FLAG if frame.extended else 0)
    return struct.pack("=IB3x8s", can_id, len(frame.data), frame.data)


def is_virtual_netdev(name: str, sysfs: str = "/sys/class/net") -> bool:
    """True only for CAN netdevs (ARPHRD_CAN 280) under /sys/devices/virtual/net."""
    real = os.path.realpath(os.path.join(sysfs, name))
    if "/devices/virtual/net/" not in real + "/":
        return False
    try:
        with open(os.path.join(real, "type")) as f:
            return f.read().strip() == "280"
    except OSError:
        return False


def pump(chunk: bytes, deframer: Usb2CanDeframer, sinks: dict) -> int:
    """Forward every complete frame in ``chunk``; return frames forwarded."""
    sent = 0
    for frame in deframer.feed(chunk):
        sink = sinks.get(frame.channel)
        if sink is not None:
            sink.send(to_can_frame(frame))
            sent += 1
    return sent


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--tty", required=True)
    ap.add_argument("--ch1", default="", help="vcan for adapter channel 1")
    ap.add_argument("--ch2", default="", help="vcan for adapter channel 2")
    ap.add_argument("--no-crc", action="store_true", help="accept frames with bad CRC8")
    args = ap.parse_args(argv)
    if not (args.ch1 or args.ch2):
        ap.error("map at least one channel")
    for name in (args.ch1, args.ch2):
        if name and not is_virtual_netdev(name):
            ap.error(f"{name} is not a virtual netdev (vcan/vxcan); refusing")

    fd = os.open(args.tty, os.O_RDONLY | os.O_NOCTTY)
    tty.setraw(fd, termios.TCSANOW)
    termios.tcflush(fd, termios.TCIOFLUSH)
    sinks = {}
    for channel, name in ((1, args.ch1), (2, args.ch2)):
        if name:
            sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            sock.bind((name,))
            sinks[channel] = sock

    deframer = Usb2CanDeframer(verify_crc=not args.no_crc)
    forwarded = 0
    last_report = time.monotonic()
    print(
        f"usb2can_bridge: {args.tty} RX-only, ch1={args.ch1 or '-'} ch2={args.ch2 or '-'} "
        f"crc={'off' if args.no_crc else 'on'}",
        file=sys.stderr,
        flush=True,
    )
    try:
        while True:
            if select.select([fd], [], [], 10.0)[0]:
                chunk = os.read(fd, 4096)
                if not chunk:
                    print("usb2can_bridge: tty closed", file=sys.stderr)
                    return 1
                forwarded += pump(chunk, deframer, sinks)
            now = time.monotonic()
            if now - last_report >= 10.0:
                print(
                    f"usb2can_bridge: forwarded={forwarded} "
                    f"crc_errors={deframer.crc_errors} dropped_bytes={deframer.dropped_bytes}",
                    file=sys.stderr,
                    flush=True,
                )
                last_report = now
    except OSError as exc:
        print(f"usb2can_bridge: {exc}", file=sys.stderr)
        return 1
    finally:
        os.close(fd)


if __name__ == "__main__":
    sys.exit(main())
