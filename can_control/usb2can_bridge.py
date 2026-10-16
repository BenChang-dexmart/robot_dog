"""USB2CAN serial tty <-> Linux vcan bridge (DingLAB / SOULDE adapter).

RX (always): frames the adapter receives on CAN channel 1/2 are re-injected into the vcan named for that channel,
so the DEXMART drivers, candump and the TX fence keep working on SocketCAN.  Without ``--tx`` the tty is opened
read-only (flock-ed, so it cannot run next to a TX instance) and nothing is ever written to the adapter.

TX (``--tx``, operator-approved 2026-10-12, off by default): frames written to a bridged vcan are forwarded to the
adapter channel that vcan maps to.  Only classic standard-ID data frames with DLC 0-8 are forwarded (the adapter
length byte carries the DLC); extended frames (CAN_EFF_FLAG), RTR (CAN_RTR_FLAG), error frames (CAN_ERR_FLAG) and
DLC > 8 are dropped and counted (``tx_dropped``).  UNVERIFIED on hardware: DLC < 8 frames through the adapter.

TX queue (``TxQueue``): every frame read from a vcan is queued; ``step()`` writes at most one frame per loop pass,
at least TX_MIN_GAP_S after the previous write attempt.  Each write is one write() of exactly 17 bytes.
- "Special" frames are payload ``FF FF FF FF FF FF FF`` + last byte FC (enter), FD (exit) or FE (set zero).  They are
  never coalesced by a later MIT command and keep their arrival order.
- An Exit-Motor-Mode frame (FD) is never dropped by a failed write: it is put back at the front and written again,
  whole, on a later pass.  A newer FD for the same (channel, id) replaces the older one, removes queued non-FD frames
  for that id (``tx_stale`` is not counted for these), and is deduplicated.
- An MIT command (any other payload) replaces the queued non-special frame for the same (channel, id): the queue
  holds at most one MIT per motor, so after a stall only the newest command goes out (removed ones count in
  ``tx_stale``).  Frames older than TX_MAX_AGE_S are stale and discarded (``tx_stale``) instead of being replayed late.
- A write that fails with BlockingIOError or another OSError drops a non-FD frame (``tx_errors``) and puts an FD back.
The TX socket is the same AF_CAN raw socket as RX.  CAN_RAW does not deliver a socket's own sent frames back to it
(CAN_RAW_RECV_OWN_MSGS is left off), so frames the bridge injects on RX are not written back to the adapter.

Exit: when the tty disappears the bridge exits non-zero and FDs still queued are LOST, because nothing can be
written to a gone tty.  The ROS driver therefore does not trust a vcan send: on a virtual bus it re-sends the FD of
a motor it enabled at 10 Hz until feedback from that motor confirms it (``MitMotorRuntime._send_exit_locked``).

Tools on the vcan: the per-id coalescing treats every non-special frame as an MIT command, except NMT (CAN id 0x000)
and SDO requests (CAN id 0x600-0x67F), which are queued in arrival order and never coalesced, so each one is sent.
Two MIT frames with the same CAN id sent back to back still lose the older one (``tx_stale``).  Not exempt: NMT and
SDO requests can still be dropped by the 50 ms stale discard or by a failed non-FD write (``tx_stale`` / ``tx_errors``).

Auto Pre-operational (``--tx`` only; on by default, ``--no-auto-preop`` turns it off).  A TPDO received on a mapped
adapter channel X (the default TPDO1-4 COB-IDs, the same test as mit_hmi ``_is_tpdo_cob``) queues NMT Enter
Pre-operational on channel X itself, not via the vcan: NMT command 0x80 with node ID 0, which addresses every node on
that channel.  The first TPDO sends at once, then at most once per PREOP_GAP_S (1 s) per channel.  Nothing is sent at
start-up.  Each queued send is logged at INFO with its channel.  Why: a CiA402 drive streams TPDO1 every 10 ms and the
adapter drops one of two near-simultaneous frames (docs/evidence/2026-10-15_soulde_cia402_pdo_loss.md).  UNVERIFIED on
hardware: the broadcast reaches every drive on that channel, MIT-mode drives included; its effect on MIT, FC and FD
frames is UNKNOWN.

The TX fence stays in the ROS driver (``MitMotorRuntime._send_locked``).  The bridge forwards whatever arrives on
the vcan, so anything that can write to that vcan reaches the motors.

Run (operator): python3 -m can_control.usb2can_bridge --tty /dev/USB2CAN0 \
    --ch1 vcan0 --ch2 vcan1 [--tx] [--no-auto-preop]
Every target must be a virtual CAN netdev (vcan/vxcan, under
/sys/devices/virtual/net); a real adapter such as gs_usb ``can_motor`` is
refused, because injecting there would bypass the TX fence and could loop
frames back onto the motor bus.  With ``--tx`` each target must be a plain vcan
(not one end of a vxcan pair), and ``--ch1`` and ``--ch2`` must differ.  The vcan
interfaces must exist and be UP.  Exits non-zero when the tty disappears so systemd can restart it.

Residual risk: cdc-acm starts with ECHO/ONLCR termios, so bytes that arrive
between open() and setraw() can be echoed back to the adapter.  setraw uses
TCSANOW and the queues are flushed right after, which narrows but does not
remove that window.  A short write is never resumed or retried: the frame is dropped, ``tx_errors`` is counted and
the bridge exits non-zero (``ShortWrite``).  The ROS driver re-sends an unconfirmed FD at 10 Hz on a virtual bus, so
the release is not lost by this exit.
"""

from __future__ import annotations

import argparse
import fcntl
import logging
import os
import select
import socket
import struct
import sys
import termios
import time
import tty
from typing import Callable

from can_control.usb2can_serial import Usb2CanDeframer, Usb2CanFrame, encode_frame

log = logging.getLogger(__name__)

# Tuning knob from the bench (same value as mit_hmi soulde_serial._MIN_GAP, 2026-10-12): minimum time between the
# starts of two adapter writes.  More than 4 back-to-back frames were dropped silently at smaller gaps; raise it if
# frames go missing under load.
TX_MIN_GAP_S = 0.001
# ponytail: tuning knob. 2.5 control cycles at 50 Hz; non-FD frames older than this are stale and discarded.
TX_MAX_AGE_S = 0.05
TX_RCVBUF = 1 << 20  # SO_RCVBUF on TX channel sockets, so a short stall does not overflow and lose an FD
FD_PAYLOAD = b"\xff" * 7 + b"\xfd"  # Exit Motor Mode
_SPECIAL_PREFIX = b"\xff" * 7  # special: prefix + FC (enter), FD (exit) or FE (set zero)
_SPECIAL_LAST = (0xFC, 0xFD, 0xFE)
CAN_FRAME_LEN = 16  # Linux struct can_frame
_CAN_FMT = "=IB3x8s"
_STD_ID_MAX = 0x7FF  # CAN_EFF_FLAG, CAN_RTR_FLAG and CAN_ERR_FLAG all lie above this, so one check covers them
PREOP_RAW = struct.pack(_CAN_FMT, 0x000, 2, b"\x80\x00" + bytes(6))  # NMT Enter Pre-operational, node 0 = every node
PREOP_GAP_S = 1.0  # at least this long between two auto Pre-operational frames on one channel (mit_hmi _PREOP_GAP)


def to_can_frame(frame: Usb2CanFrame) -> bytes:
    """Linux ``struct can_frame`` bytes for one received frame."""
    can_id = frame.can_id | (socket.CAN_EFF_FLAG if frame.extended else 0)
    return struct.pack("=IB3x8s", can_id, len(frame.data), frame.data)


def from_can_frame(raw: bytes, channel: int) -> Usb2CanFrame | None:
    """Usb2CanFrame for one Linux ``struct can_frame`` to send to adapter ``channel``, or None when it is not
    forwardable: not 16 bytes, extended, RTR, error frame, ID above 0x7FF, or DLC above 8."""
    if len(raw) != CAN_FRAME_LEN:
        return None
    can_id, dlc, data = struct.unpack(_CAN_FMT, raw)
    if can_id > _STD_ID_MAX or dlc > 8:
        return None
    return Usb2CanFrame(channel, can_id, False, bytes(data[:dlc]))


def is_tpdo(frame: Usb2CanFrame) -> bool:
    """Default TPDO1-4 COB-IDs of nodes 1..127, the same test as mit_hmi ``_is_tpdo_cob``: 0x181-0x1FF, 0x281-0x2FF,
    0x381-0x3FF, 0x481-0x4FF.  The RPDO bands (0x201.., 0x301.., 0x401..) are not TPDOs."""
    band = frame.can_id & 0x780
    return not frame.extended and band in (0x180, 0x280, 0x380, 0x480) and (frame.can_id & 0x7F) != 0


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


def is_plain_vcan(name: str, sysfs: str = "/sys/class/net") -> bool:
    """True when the netdev is not a vxcan pair end: a vxcan's iflink (peer index) differs from its ifindex."""
    try:
        with open(os.path.join(sysfs, name, "ifindex")) as f:
            index = f.read().strip()
        with open(os.path.join(sysfs, name, "iflink")) as f:
            link = f.read().strip()
    except OSError:
        return False
    return index == link


def pump(
    chunk: bytes,
    deframer: Usb2CanDeframer,
    sinks: dict,
    on_tpdo: Callable[[int, int], None] | None = None,
) -> int:
    """Forward every complete frame in ``chunk``; return frames forwarded.  ``on_tpdo(channel, can_id)`` runs for each
    TPDO on a mapped channel."""
    sent = 0
    for frame in deframer.feed(chunk):
        sink = sinks.get(frame.channel)
        if sink is not None:
            sink.send(to_can_frame(frame))
            sent += 1
            if on_tpdo is not None and is_tpdo(frame):
                on_tpdo(frame.channel, frame.can_id)
    return sent


def _is_fd(frame: Usb2CanFrame) -> bool:
    return frame.data == FD_PAYLOAD


def _is_special(frame: Usb2CanFrame) -> bool:
    return len(frame.data) == 8 and frame.data[:7] == _SPECIAL_PREFIX and frame.data[7] in _SPECIAL_LAST


def _is_ordered(frame: Usb2CanFrame) -> bool:
    # ponytail: these are never coalesced, so a stalled adapter with an SDO flood grows the queue; cap it if that happens
    return frame.can_id == 0x000 or 0x600 <= frame.can_id <= 0x67F  # NMT and SDO requests


class ShortWrite(OSError):
    """A write() accepted fewer than 17 bytes.  The frame is dropped and the bridge exits: never resumed."""


class TxQueue:
    """vcan -> adapter: a queue of forwardable frames, at most one write per ``step()``.  ``write`` takes the 17
    bytes and returns the number written; ``clock`` is injectable.  See the module docstring for the rules."""

    def __init__(
        self,
        write: Callable[[bytes], int],
        clock: Callable[[], float] = time.monotonic,
        min_gap: float = TX_MIN_GAP_S,
    ) -> None:
        self._write = write
        self._clock = clock
        self._min_gap = min_gap
        self._queue: list[tuple[float, Usb2CanFrame]] = []  # (arrival time, frame), front = next to write
        self._last_start = float("-inf")
        self.tx_forwarded = 0
        self.tx_dropped = 0  # filtered out by from_can_frame
        self.tx_errors = 0  # failed or short write attempts
        self.tx_stale = 0  # non-FD frames older than TX_MAX_AGE_S, discarded before a write

    @property
    def pending(self) -> int:
        return len(self._queue)

    @property
    def fd_pending(self) -> int:
        return sum(1 for _, frame in self._queue if _is_fd(frame))

    def offer(self, raw: bytes, channel: int, now: float) -> bool:
        """Filter one ``struct can_frame`` and queue it.  An FD replaces queued frames for its (channel, id)."""
        frame = from_can_frame(raw, channel)
        if frame is None:
            self.tx_dropped += 1
            return False
        key = (frame.channel, frame.can_id)
        if _is_ordered(frame):  # NMT / SDO request: arrival order, never coalesced or replaced
            self._queue.append((now, frame))
            return True
        if not _is_special(frame):  # MIT command: the newest one per motor replaces the older queued ones
            before = len(self._queue)
            self._queue = [(t, f) for t, f in self._queue if _is_special(f) or (f.channel, f.can_id) != key]
            self.tx_stale += before - len(self._queue)
            self._queue.append((now, frame))
            return True
        if not _is_fd(frame):  # FC / FE: keep their place and order
            self._queue.append((now, frame))
            return True
        self._queue = [(t, f) for t, f in self._queue if _is_fd(f) or (f.channel, f.can_id) != key]
        if any(_is_fd(f) and (f.channel, f.can_id) == key for _, f in self._queue):
            return True
        pos = 0
        while pos < len(self._queue) and _is_fd(self._queue[pos][1]):
            pos += 1  # behind other queued FDs, keeping FD arrival order
        self._queue.insert(pos, (now, frame))
        return True

    def step(self) -> float:
        """Write at most one frame.  Returns the seconds still to wait for the pacing gap (0.0 when none)."""
        if not self._queue:
            return 0.0
        wait = self._last_start + self._min_gap - self._clock()
        if wait > 0:
            return wait
        entry = None
        while self._queue:
            t, cand = self._queue.pop(0)
            if _is_fd(cand) or self._clock() - t <= TX_MAX_AGE_S:
                entry = (t, cand)
                break
            self.tx_stale += 1
        if entry is None:
            return 0.0
        t, frame = entry
        data = encode_frame(frame)
        self._last_start = self._clock()  # stamped before every attempt, failed ones included
        try:
            written = self._write(data)
        except OSError:  # BlockingIOError or another OSError: nothing was written
            self.tx_errors += 1
            if _is_fd(frame):
                self._queue.insert(0, (t, frame))  # never dropped: whole frame again on a later step
            return 0.0
        if written != len(data):
            self.tx_errors += 1
            raise ShortWrite(f"short write {written}/{len(data)} bytes; frame dropped, bridge exits")
        self.tx_forwarded += 1
        return 0.0


class AutoPreop:
    """SOULDE auto Pre-operational (mit_hmi ``Controller._preop_on_tpdo``): a TPDO on a mapped channel queues NMT Enter
    Pre-operational on that same channel through the TxQueue, the first at once, then at most once per PREOP_GAP_S."""

    def __init__(self, tx: TxQueue, clock: Callable[[], float] = time.monotonic) -> None:
        self._tx = tx
        self._clock = clock
        self._sent_at: dict[int, float] = {}  # channel -> time of its last queued Pre-operational

    def on_tpdo(self, channel: int, can_id: int) -> None:
        now = self._clock()
        last = self._sent_at.get(channel)
        if last is not None and now - last < PREOP_GAP_S:
            return
        self._sent_at[channel] = now
        self._tx.offer(PREOP_RAW, channel, now)
        log.info("auto NMT Pre-operational on CAN channel %d: TPDO COB-ID 0x%03X arrived", channel, can_id)


def open_tty_rw(port: str) -> int:
    """TX mode tty open: one owner (flock + TIOCEXCL), raw mode, 4 Mbit/s, input flushed.  Follows mit_hmi
    soulde_serial._open_tty.  Raises OSError when the port is in use or is not a serial port."""
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(fd, termios.TIOCEXCL)
        except OSError as exc:
            raise OSError(f"{port} is in use by another program: {exc}") from exc
        tty.setraw(fd)
        attrs = termios.tcgetattr(fd)
        attrs[2] |= termios.CLOCAL | termios.CREAD
        attrs[4] = attrs[5] = termios.B4000000
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIFLUSH)
    except BaseException:
        os.close(fd)
        raise
    return fd


def open_tty_ro(port: str) -> int:
    """RX-only tty open: flock so an RX instance and a TX instance cannot share one adapter."""
    fd = os.open(port, os.O_RDONLY | os.O_NOCTTY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as exc:
        os.close(fd)
        raise OSError(f"{port} is in use by another program: {exc}") from exc
    try:
        tty.setraw(fd, termios.TCSANOW)
        termios.tcflush(fd, termios.TCIOFLUSH)
    except BaseException:
        os.close(fd)
        raise
    return fd


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--tty", required=True)
    ap.add_argument("--ch1", default="", help="vcan for adapter channel 1")
    ap.add_argument("--ch2", default="", help="vcan for adapter channel 2")
    ap.add_argument("--no-crc", action="store_true", help="accept frames with bad CRC8")
    ap.add_argument("--tx", action="store_true", help="also forward vcan frames to the adapter (off by default)")
    ap.add_argument(
        "--no-auto-preop", action="store_true", help="with --tx: no NMT Pre-operational on a TPDO (on by default)"
    )
    args = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="usb2can_bridge: %(message)s")
    if not (args.ch1 or args.ch2):
        ap.error("map at least one channel")
    if args.ch1 and args.ch1 == args.ch2:
        ap.error("--ch1 and --ch2 must be different vcans; refusing")
    for name in (args.ch1, args.ch2):
        if name and not is_virtual_netdev(name):
            ap.error(f"{name} is not a virtual netdev (vcan/vxcan); refusing")
        if args.tx and name and not is_plain_vcan(name):
            ap.error(f"{name} is one end of a vxcan pair, not a plain vcan; refusing --tx")

    try:
        fd = open_tty_rw(args.tty) if args.tx else open_tty_ro(args.tty)
    except OSError as exc:
        print(f"usb2can_bridge: {exc}", file=sys.stderr)
        return 1
    sinks = {}
    for channel, name in ((1, args.ch1), (2, args.ch2)):
        if name:
            sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            sock.bind((name,))
            if args.tx:
                try:
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, TX_RCVBUF)
                except OSError:
                    pass  # kernel cap (rmem_max) is lower: keep the default buffer
            sinks[channel] = sock

    deframer = Usb2CanDeframer(verify_crc=not args.no_crc)
    tx = TxQueue(lambda data: os.write(fd, data))
    auto = AutoPreop(tx) if args.tx and not args.no_auto_preop else None
    # TX reads the same sockets that RX writes to; only the mapped channels are watched
    watched = [fd, *sinks.values()] if args.tx else [fd]
    channel_of = {sock: channel for channel, sock in sinks.items()}
    forwarded = 0
    last_report = time.monotonic()
    wait = 0.0
    mode = "TX enabled" if args.tx else "RX-only"
    print(
        f"usb2can_bridge: {args.tty} {mode}, ch1={args.ch1 or '-'} ch2={args.ch2 or '-'} "
        f"crc={'off' if args.no_crc else 'on'} auto-preop={'on' if auto else 'off'}",
        file=sys.stderr,
        flush=True,
    )
    try:
        while True:
            timeout = 10.0 if tx.pending == 0 else max(0.0, wait)
            ready = select.select(watched, [], [], timeout)[0]
            now = time.monotonic()
            for r in ready:
                if r is fd:
                    try:
                        chunk = os.read(fd, 4096)
                    except BlockingIOError:  # O_NONBLOCK in TX mode: nothing to read after all
                        continue
                    if not chunk:
                        print("usb2can_bridge: tty closed", file=sys.stderr)
                        return 1
                    forwarded += pump(chunk, deframer, sinks, auto.on_tpdo if auto else None)
                else:
                    channel = channel_of[r]
                    while True:  # drain the socket completely
                        try:
                            raw = r.recv(CAN_FRAME_LEN, socket.MSG_DONTWAIT)
                        except BlockingIOError:
                            break
                        tx.offer(raw, channel, now)
            wait = tx.step()
            now = time.monotonic()
            if now - last_report >= 10.0:
                print(
                    f"usb2can_bridge: forwarded={forwarded} "
                    f"crc_errors={deframer.crc_errors} dropped_bytes={deframer.dropped_bytes} "
                    f"tx_forwarded={tx.tx_forwarded} tx_dropped={tx.tx_dropped} tx_errors={tx.tx_errors} "
                    f"tx_stale={tx.tx_stale} tx_fd_pending={tx.fd_pending}",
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
