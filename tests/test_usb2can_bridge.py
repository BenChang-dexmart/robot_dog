"""Offline tests for the USB2CAN bridge TX path (vcan -> tty, behind --tx). No CAN socket, no real tty:
the tty part runs over a pty pair, the queue uses a fake clock and a scripted writer."""

import os
import select
import socket
import struct
import sys
import time

import pytest

from can_control.usb2can_bridge import (
    TX_MAX_AGE_S,
    TX_MIN_GAP_S,
    ShortWrite,
    TxQueue,
    from_can_frame,
    is_plain_vcan,
    pump,
)
from can_control.usb2can_serial import (
    FRAME_LEN,
    RX_HEADER,
    Usb2CanDeframer,
    Usb2CanFrame,
    crc8,
    decode_frame,
    encode_frame,
)

CAN_FMT = "=IB3x8s"  # struct can_frame
FD = b"\xff" * 7 + b"\xfd"  # Exit Motor Mode
FC = b"\xff" * 7 + b"\xfc"  # Enter Motor Mode


def can_raw(can_id: int, dlc: int = 8, data: bytes = bytes(range(8))) -> bytes:
    return struct.pack(CAN_FMT, can_id, dlc, data.ljust(8, b"\0"))


def expected(can_id: int, data: bytes, channel: int = 1) -> bytes:
    return encode_frame(Usb2CanFrame(channel, can_id, False, data.ljust(8, b"\0")))


def test_from_can_frame_standard_dlc8_maps_to_the_channel_and_round_trips():
    frame = from_can_frame(can_raw(0x016), 2)
    assert frame == Usb2CanFrame(2, 0x016, False, bytes(range(8)))
    assert decode_frame(encode_frame(frame, header=RX_HEADER)) == frame


@pytest.mark.parametrize(
    "raw",
    [
        can_raw(0x016 | socket.CAN_EFF_FLAG),  # extended frame
        can_raw(0x016 | socket.CAN_RTR_FLAG),  # remote request
        can_raw(0x016 | socket.CAN_ERR_FLAG),  # error frame
        can_raw(0x800),  # standard ID above 0x7FF
        can_raw(0x016, dlc=9),  # DLC above 8 (contract changed 2026-10-16: DLC 0-8 are forwarded)
        can_raw(0x016)[:15],  # not a struct can_frame
    ],
)
def test_from_can_frame_refuses_everything_but_standard_dlc_0_to_8(raw):
    assert from_can_frame(raw, 1) is None


class FakeClock:
    def __init__(self):
        self.now = 1000.0

    def clock(self) -> float:
        return self.now


class ScriptedWriter:
    """Each call pops the next outcome: an int (bytes written) or an exception to raise. Empty script = full write."""

    def __init__(self, outcomes=()):
        self.outcomes = list(outcomes)
        self.calls = []

    def __call__(self, data: bytes) -> int:
        self.calls.append(data)
        if not self.outcomes:
            return len(data)
        out = self.outcomes.pop(0)
        if isinstance(out, BaseException):
            raise out
        return out


def run_until_idle(tx: TxQueue, clock: FakeClock, limit: int = 200) -> None:
    for _ in range(limit):
        if tx.pending == 0:
            return
        clock.now += 0.002
        tx.step()
    raise AssertionError("queue did not drain")


def test_each_frame_is_one_17_byte_write_and_starts_at_least_the_min_gap_apart():
    clock = FakeClock()
    writes, starts = [], []

    def write(data):
        writes.append(data)
        starts.append(clock.now)
        return len(data)

    tx = TxQueue(write, clock=clock.clock)
    frames = [can_raw(0x100 + i, data=bytes([i]) * 8) for i in range(5)]
    for raw in frames:
        assert tx.offer(raw, 1, clock.now)
    # step at the same instant: only the first goes out, the rest wait for the gap
    for _ in range(5):
        tx.step()
        clock.now += 0.0001
    assert len(writes) == 1
    run_until_idle(tx, clock)
    assert writes == [expected(0x100 + i, bytes([i]) * 8) for i in range(5)]
    assert all(len(w) == FRAME_LEN == 17 and w[16] == crc8(w[:16]) for w in writes)
    assert all(b - a >= TX_MIN_GAP_S - 1e-9 for a, b in zip(starts, starts[1:]))
    assert (tx.tx_forwarded, tx.tx_errors, tx.tx_dropped, tx.tx_stale) == (5, 0, 0, 0)


def test_step_returns_the_wait_while_paced_and_zero_when_idle():
    clock = FakeClock()
    tx = TxQueue(ScriptedWriter(), clock=clock.clock)
    assert tx.step() == 0.0  # empty queue
    tx.offer(can_raw(0x016), 1, clock.now)
    tx.offer(can_raw(0x017), 1, clock.now)
    assert tx.step() == 0.0  # first write
    assert tx.step() == pytest.approx(TX_MIN_GAP_S)  # paced: caller uses this as the select timeout


@pytest.mark.parametrize(
    "failure",
    [BlockingIOError(11, "EAGAIN"), OSError(5, "EIO")],
    ids=["eagain", "eio"],
)
def test_fd_is_never_dropped_and_is_rewritten_whole_until_it_goes_out(failure):
    clock = FakeClock()
    writer = ScriptedWriter([failure, failure, failure])
    tx = TxQueue(writer, clock=clock.clock)
    tx.offer(can_raw(0x003, data=FD), 1, clock.now)
    run_until_idle(tx, clock)
    assert writer.calls == [expected(0x003, FD)] * 4  # three failures, then the full frame
    assert (tx.tx_forwarded, tx.tx_errors, tx.pending) == (1, 3, 0)


def test_short_write_of_an_fd_is_not_retried_and_stops_the_bridge():
    clock = FakeClock()
    writer = ScriptedWriter([16])
    tx = TxQueue(writer, clock=clock.clock)
    tx.offer(can_raw(0x003, data=FD), 1, clock.now)
    with pytest.raises(ShortWrite):
        tx.step()
    assert len(writer.calls) == 1
    assert (tx.tx_errors, tx.tx_forwarded, tx.pending) == (1, 0, 0)


def test_short_write_of_an_mit_frame_also_stops_the_bridge():
    clock = FakeClock()
    tx = TxQueue(ScriptedWriter([16]), clock=clock.clock)
    tx.offer(can_raw(0x016, data=b"\x01" * 8), 1, clock.now)
    with pytest.raises(ShortWrite):
        tx.step()
    assert (tx.tx_errors, tx.tx_forwarded) == (1, 0)


def test_five_mit_per_motor_coalesce_to_the_newest_one_per_id():
    clock = FakeClock()
    writer = ScriptedWriter()
    tx = TxQueue(writer, clock=clock.clock)
    for i in range(5):
        tx.offer(can_raw(0x003, data=bytes([0x10 + i]) * 8), 1, clock.now)
    for i in range(5):
        tx.offer(can_raw(0x004, data=bytes([0x20 + i]) * 8), 1, clock.now)
    assert tx.pending == 2 and tx.tx_stale == 8
    run_until_idle(tx, clock)
    assert writer.calls == [expected(0x003, b"\x14" * 8), expected(0x004, b"\x24" * 8)]


def test_old_mit_is_replaced_but_fc_between_them_keeps_its_place():
    clock = FakeClock()
    writer = ScriptedWriter()
    tx = TxQueue(writer, clock=clock.clock)
    tx.offer(can_raw(0x003, data=b"\x01" * 8), 1, clock.now)  # MIT old
    tx.offer(can_raw(0x003, data=FC), 1, clock.now)
    tx.offer(can_raw(0x003, data=b"\x02" * 8), 1, clock.now)  # MIT new
    assert tx.tx_stale == 1
    run_until_idle(tx, clock)
    assert writer.calls == [expected(0x003, FC), expected(0x003, b"\x02" * 8)]


def test_fe_is_kept_like_fc_and_not_coalesced_by_mit():
    clock = FakeClock()
    writer = ScriptedWriter()
    tx = TxQueue(writer, clock=clock.clock)
    fe = b"\xff" * 7 + b"\xfe"
    tx.offer(can_raw(0x003, data=fe), 1, clock.now)
    tx.offer(can_raw(0x003, data=FC), 1, clock.now)
    tx.offer(can_raw(0x003, data=b"\x01" * 8), 1, clock.now)
    assert tx.tx_stale == 0 and tx.pending == 3
    run_until_idle(tx, clock)
    assert writer.calls == [expected(0x003, fe), expected(0x003, FC), expected(0x003, b"\x01" * 8)]


def test_non_fd_frame_that_fails_once_is_dropped_and_the_next_one_goes():
    clock = FakeClock()
    writer = ScriptedWriter([OSError(5, "EIO")])
    tx = TxQueue(writer, clock=clock.clock)
    tx.offer(can_raw(0x016, data=b"\x01" * 8), 1, clock.now)
    tx.offer(can_raw(0x017, data=b"\x02" * 8), 1, clock.now)
    run_until_idle(tx, clock)
    assert writer.calls == [expected(0x016, b"\x01" * 8), expected(0x017, b"\x02" * 8)]
    assert (tx.tx_errors, tx.tx_forwarded, tx.pending) == (1, 1, 0)


def test_offer_counts_filtered_frames_and_queues_only_forwardable_ones():
    clock = FakeClock()
    writer = ScriptedWriter()
    tx = TxQueue(writer, clock=clock.clock)
    assert not tx.offer(can_raw(0x016 | socket.CAN_EFF_FLAG), 1, clock.now)
    assert tx.offer(can_raw(0x016), 1, clock.now)
    assert tx.tx_dropped == 1 and tx.pending == 1
    run_until_idle(tx, clock)
    assert tx.tx_forwarded == 1 and len(writer.calls) == 1


def test_fd_jumps_ahead_of_queued_frames_for_its_id_only_and_keeps_the_rest_in_order():
    clock = FakeClock()
    writer = ScriptedWriter()
    tx = TxQueue(writer, clock=clock.clock)
    for i in range(3):
        tx.offer(can_raw(0x003, data=bytes([0x10 + i]) * 8), 1, clock.now)  # MIT, id 3
    for i in range(2):
        tx.offer(can_raw(0x004, data=bytes([0x20 + i]) * 8), 1, clock.now)  # MIT, id 4
    tx.offer(can_raw(0x003, data=FD), 1, clock.now)
    assert tx.pending == 2 and tx.fd_pending == 1  # id-3 MIT frames are gone, id-4 kept at newest only
    run_until_idle(tx, clock)
    assert writer.calls == [
        expected(0x003, FD),
        expected(0x004, b"\x21" * 8),
    ]


def test_second_fd_for_the_same_id_is_not_queued_twice():
    clock = FakeClock()
    tx = TxQueue(ScriptedWriter(), clock=clock.clock)
    tx.offer(can_raw(0x003, data=FD), 1, clock.now)
    tx.offer(can_raw(0x003, data=FD), 1, clock.now)
    assert tx.fd_pending == 1


def test_order_is_kept_for_fd_then_reenable_then_mit():
    clock = FakeClock()
    writer = ScriptedWriter()
    tx = TxQueue(writer, clock=clock.clock)
    tx.offer(can_raw(0x003, data=FD), 1, clock.now)
    tx.offer(can_raw(0x003, data=FC), 1, clock.now)
    tx.offer(can_raw(0x003, data=b"\x01" * 8), 1, clock.now)
    run_until_idle(tx, clock)
    assert writer.calls == [expected(0x003, FD), expected(0x003, FC), expected(0x003, b"\x01" * 8)]


def test_non_fd_frame_older_than_max_age_is_stale_and_fd_never_expires():
    clock = FakeClock()
    writer = ScriptedWriter()
    tx = TxQueue(writer, clock=clock.clock)
    tx.offer(can_raw(0x016, data=b"\x01" * 8), 1, clock.now)
    clock.now += 0.06
    assert TX_MAX_AGE_S < 0.06
    tx.step()
    assert writer.calls == [] and tx.tx_stale == 1 and tx.pending == 0

    tx.offer(can_raw(0x003, data=FD), 1, clock.now)
    clock.now += 10
    tx.step()
    assert writer.calls == [expected(0x003, FD)] and tx.tx_stale == 1


def test_frames_are_written_at_least_the_min_gap_apart_even_after_a_failed_attempt():
    clock = FakeClock()
    starts = []

    def write(data):
        starts.append(clock.now)
        if len(starts) == 1:
            raise BlockingIOError(11, "EAGAIN")
        return len(data)

    tx = TxQueue(write, clock=clock.clock)
    tx.offer(can_raw(0x003, data=FD), 1, clock.now)
    tx.offer(can_raw(0x004, data=b"\x01" * 8), 1, clock.now)
    for _ in range(100):
        clock.now += 0.0001
        tx.step()
        if tx.tx_forwarded == 2:
            break
    assert len(starts) == 3  # failed FD, FD retry, id-4 frame
    assert starts[1] - starts[0] >= TX_MIN_GAP_S - 1e-9
    assert starts[2] - starts[1] >= TX_MIN_GAP_S - 1e-9


@pytest.mark.skipif(sys.platform == "win32", reason="pty")
def test_tx_open_over_pty_writes_one_paced_frame_and_reads_one_rx_frame():
    import termios

    from can_control.usb2can_bridge import open_tty_rw

    if not hasattr(termios, "B4000000"):
        pytest.skip("termios has no B4000000 on this platform")
    try:
        master, slave = os.openpty()
    except OSError as exc:
        pytest.skip(f"no pty: {exc}")
    path = os.ttyname(slave)
    fd = None
    try:
        fd = open_tty_rw(path)  # the real TX open path: flock, TIOCEXCL, raw, B4000000
        tx = TxQueue(lambda data: os.write(fd, data))
        assert tx.offer(can_raw(0x016), 1, time.monotonic())
        tx.step()
        assert tx.tx_forwarded == 1
        raw = b""
        for _ in range(100):  # the slave side is read asynchronously by the pty
            if len(raw) >= FRAME_LEN:
                break
            if select.select([master], [], [], 0.05)[0]:
                raw += os.read(master, 4096)
        assert raw == encode_frame(Usb2CanFrame(1, 0x016, False, bytes(range(8))))

        os.write(master, encode_frame(Usb2CanFrame(2, 0x188, False, b"\x01"), header=RX_HEADER))
        sink = FakeSink()
        chunk = b""
        for _ in range(100):
            if select.select([fd], [], [], 0.05)[0]:
                chunk += os.read(fd, 4096)
            if len(chunk) >= FRAME_LEN:
                break
        assert pump(chunk, Usb2CanDeframer(), {2: sink}) == 1
        assert sink.sent == [struct.pack(CAN_FMT, 0x188, 1, b"\x01".ljust(8, b"\0"))]
    finally:
        if fd is not None:
            os.close(fd)
        os.close(slave)
        os.close(master)


class FakeSink:
    def __init__(self):
        self.sent = []

    def send(self, raw):
        self.sent.append(raw)


def test_main_refuses_the_same_channel_twice(monkeypatch):
    from can_control import usb2can_bridge as bridge

    monkeypatch.setattr(bridge, "is_virtual_netdev", lambda name: True)
    for extra in ([], ["--tx"]):
        with pytest.raises(SystemExit) as exc:
            bridge.main(["--tty", "/dev/null", "--ch1", "vcan0", "--ch2", "vcan0", *extra])
        assert exc.value.code == 2


def test_is_plain_vcan_refuses_a_vxcan_pair_end(tmp_path):
    cls = tmp_path / "class/net"
    cls.mkdir(parents=True)
    for name, ifindex, iflink in (("vcan0", "7", "7"), ("vxcan_motor", "9", "10")):
        d = tmp_path / "devices" / name
        d.mkdir(parents=True)
        (d / "ifindex").write_text(ifindex + "\n")
        (d / "iflink").write_text(iflink + "\n")
        (cls / name).symlink_to(d)
    assert is_plain_vcan("vcan0", str(cls))
    assert not is_plain_vcan("vxcan_motor", str(cls))
    assert not is_plain_vcan("missing", str(cls))


@pytest.mark.parametrize("dlc", range(9))
def test_from_can_frame_keeps_the_dlc_length_for_0_to_8(dlc):
    assert from_can_frame(can_raw(0x016, dlc=dlc), 1) == Usb2CanFrame(1, 0x016, False, bytes(range(8))[:dlc])


def test_nmt_dlc2_host_to_bus_is_written_as_a_two_byte_frame():
    clock = FakeClock()
    writer = ScriptedWriter()
    tx = TxQueue(writer, clock=clock.clock)
    assert tx.offer(can_raw(0x000, dlc=2, data=b"\x80\x00"), 1, clock.now)
    run_until_idle(tx, clock)
    assert writer.calls == [encode_frame(Usb2CanFrame(1, 0x000, False, b"\x80\x00"))]
    assert writer.calls[0][7] == 2  # the adapter length byte is the DLC, not 8


def test_sdo_requests_and_nmt_are_not_coalesced_and_go_out_in_order():
    clock = FakeClock()
    writer = ScriptedWriter()
    tx = TxQueue(writer, clock=clock.clock)
    sdo_a = b"\x40\x18\x10\x01\x00\x00\x00\x00"
    sdo_b = b"\x40\x19\x10\x01\x00\x00\x00\x00"
    tx.offer(can_raw(0x606, data=sdo_a), 1, clock.now)
    tx.offer(can_raw(0x606, data=sdo_b), 1, clock.now)
    tx.offer(can_raw(0x000, dlc=2, data=b"\x80\x00"), 1, clock.now)
    tx.offer(can_raw(0x000, dlc=2, data=b"\x01\x00"), 1, clock.now)
    assert (tx.pending, tx.tx_stale) == (4, 0)
    run_until_idle(tx, clock)
    assert writer.calls == [
        expected(0x606, sdo_a),
        expected(0x606, sdo_b),
        encode_frame(Usb2CanFrame(1, 0x000, False, b"\x80\x00")),
        encode_frame(Usb2CanFrame(1, 0x000, False, b"\x01\x00")),
    ]


def test_dlc7_frame_that_starts_with_ff_is_an_ordinary_frame_not_a_special_one():
    clock = FakeClock()
    writer = ScriptedWriter()
    tx = TxQueue(writer, clock=clock.clock)
    assert tx.offer(can_raw(0x003, dlc=7, data=b"\xff" * 7), 1, clock.now)
    run_until_idle(tx, clock)
    assert writer.calls == [encode_frame(Usb2CanFrame(1, 0x003, False, b"\xff" * 7))]


@pytest.mark.parametrize(
    ("can_id", "dlc"),
    [(0x188, 6), (0x288, 6), (0x388, 6), (0x488, 8), (0x081, 8), (0x701, 1), (0x188, 0)],
)
def test_bus_to_host_frames_with_dlc_below_8_are_forwarded_with_their_length(can_id, dlc):
    # characterization: pump() never filtered by DLC, so this is green before the change too; it pins the RX contract
    sink = FakeSink()
    stream = encode_frame(Usb2CanFrame(1, can_id, False, bytes(range(dlc))), header=RX_HEADER)
    assert pump(stream, Usb2CanDeframer(), {1: sink}) == 1
    assert sink.sent == [struct.pack(CAN_FMT, can_id, dlc, bytes(range(dlc)).ljust(8, b"\0"))]


@pytest.mark.parametrize(
    ("can_id", "expected_tpdo"),
    [
        (0x181, True), (0x188, True), (0x1FF, True), (0x288, True), (0x388, True), (0x488, True), (0x4FF, True),
        (0x180, False), (0x201, False), (0x301, False), (0x401, False), (0x086, False), (0x586, False),
        (0x706, False), (0x016, False), (0x000, False),
    ],
)
def test_is_tpdo_is_the_default_tpdo_cob_ids_of_nodes_1_to_127(can_id, expected_tpdo):
    from can_control.usb2can_bridge import is_tpdo

    assert is_tpdo(Usb2CanFrame(1, can_id, False, b"\x01")) is expected_tpdo
    assert not is_tpdo(Usb2CanFrame(1, 0x188, True, b"\x01"))  # extended frame with the same number


def test_pump_reports_tpdos_on_mapped_channels_only():
    seen = []
    sink = FakeSink()
    stream = encode_frame(Usb2CanFrame(2, 0x188, False, bytes(6)), header=RX_HEADER)  # channel 2 is not mapped
    stream += encode_frame(Usb2CanFrame(1, 0x188, False, bytes(6)), header=RX_HEADER)
    assert pump(stream, Usb2CanDeframer(), {1: sink}, on_tpdo=lambda ch, cid: seen.append((ch, cid))) == 1
    assert seen == [(1, 0x188)]


def test_tpdo_queues_one_preop_on_its_own_channel_and_waits_one_second_before_the_next():
    from can_control.usb2can_bridge import AutoPreop

    clock = FakeClock()
    writer = ScriptedWriter()
    tx = TxQueue(writer, clock=clock.clock)
    auto = AutoPreop(tx, clock=clock.clock)
    preop = encode_frame(Usb2CanFrame(2, 0x000, False, b"\x80\x00"))
    auto.on_tpdo(2, 0x188)  # first TPDO: at once
    tx.step()  # the bridge loop writes it on the same pass (no clock advance: a late write would be stale)
    assert writer.calls == [preop]
    auto.on_tpdo(2, 0x188)  # same instant: nothing
    clock.now += 0.5
    auto.on_tpdo(2, 0x188)  # 0.5 s later: nothing
    assert tx.pending == 0
    clock.now += 0.5
    auto.on_tpdo(2, 0x188)  # 1.0 s after the first: sent again
    tx.step()
    assert writer.calls == [preop, preop]


def test_each_channel_has_its_own_one_second_window():
    from can_control.usb2can_bridge import AutoPreop

    clock = FakeClock()
    writer = ScriptedWriter()
    tx = TxQueue(writer, clock=clock.clock)
    auto = AutoPreop(tx, clock=clock.clock)
    auto.on_tpdo(1, 0x181)
    auto.on_tpdo(2, 0x281)  # channel 2 has its own window
    assert tx.pending == 2
    run_until_idle(tx, clock)
    assert [data[1] for data in writer.calls] == [1, 2]


def test_each_auto_preop_send_is_logged_once_at_info_with_its_channel(caplog):
    import logging

    from can_control.usb2can_bridge import AutoPreop

    clock = FakeClock()
    tx = TxQueue(ScriptedWriter(), clock=clock.clock)
    auto = AutoPreop(tx, clock=clock.clock)
    with caplog.at_level(logging.INFO, logger="can_control.usb2can_bridge"):
        auto.on_tpdo(2, 0x188)
        auto.on_tpdo(2, 0x188)  # skipped: no log line
    assert len(caplog.records) == 1
    assert caplog.records[0].levelno == logging.INFO
    assert "channel 2" in caplog.records[0].getMessage()


@pytest.mark.skipif(sys.platform == "win32", reason="pty")
@pytest.mark.parametrize(
    ("extra", "preop_expected"),
    [([], True), (["--no-auto-preop"], False)],
    ids=["default-on", "no-auto-preop"],
)
def test_tx_main_sends_preop_on_the_tpdo_channel_only_unless_disabled(monkeypatch, extra, preop_expected):
    import termios
    import threading

    from can_control import usb2can_bridge as bridge

    if not hasattr(termios, "B4000000"):
        pytest.skip("termios has no B4000000 on this platform")
    bound = threading.Event()

    class FakeCanSocket:  # a pipe gives select() a real fd; nothing is ever written to it
        def __init__(self, *args):
            self._r, self._w = os.pipe()

        def bind(self, addr):
            bound.set()

        def setsockopt(self, *args):
            pass

        def fileno(self):
            return self._r

        def recv(self, size, flags=0):
            raise BlockingIOError(11, "EAGAIN")

        def send(self, raw):
            pass

    monkeypatch.setattr(bridge, "is_virtual_netdev", lambda name: True)
    monkeypatch.setattr(bridge, "is_plain_vcan", lambda name: True)
    monkeypatch.setattr(bridge.socket, "socket", FakeCanSocket)
    try:
        master, slave = os.openpty()
    except OSError as exc:
        pytest.skip(f"no pty: {exc}")
    result = []
    t = threading.Thread(
        target=lambda: result.append(bridge.main(["--tty", os.ttyname(slave), "--ch1", "vcan0", "--tx", *extra])),
        daemon=True,
    )
    t.start()
    try:
        assert bound.wait(5)  # bind happens after setraw
        assert select.select([master], [], [], 0.2)[0] == []  # nothing is written at start-up
        os.write(master, encode_frame(Usb2CanFrame(1, 0x188, False, bytes(6)), header=RX_HEADER))  # TPDO on channel 1
        raw = b""
        for _ in range(10):
            if select.select([master], [], [], 0.05)[0]:
                raw += os.read(master, 4096)
            if len(raw) >= FRAME_LEN:
                break
        if preop_expected:
            assert raw == encode_frame(Usb2CanFrame(1, 0x000, False, b"\x80\x00"))
        else:
            assert raw == b""
    finally:
        os.close(slave)
        os.close(master)  # adapter unplugged: the bridge exits non-zero
        t.join(5)
    assert result == [1]
