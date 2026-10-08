"""Offline tests for the Direct Debug FD-only TX fence (fake transport, no CAN, no hardware).

The worker is exercised through its private methods without starting the QThread.
"""

from __future__ import annotations

import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest

pytest.importorskip("PySide6")   # the M2 backend imports Qt; the IPC has no GUI stack

from can_control.interface_status import InterfaceStatus
from can_control.m2_can_backend import (
    EXIT_MOTOR_MODE_PAYLOAD,
    FdOnlyTransmitter,
    M2BackendError,
    SocketCANWorker,
    bus_health_from_status,
)

FD = bytes.fromhex("FF FF FF FF FF FF FF FD")


def _status(**over) -> InterfaceStatus:
    base = dict(channel="can0", operstate="UP", bitrate=1_000_000, listen_only=False, can_state="ERROR-ACTIVE",
                rx_packets=0, tx_packets=0, rx_errors=0, tx_errors=0, rx_dropped=0, tx_dropped=0,
                bus_error_count=0)
    base.update(over)
    return InterfaceStatus(**base)


class FakeTransport:
    def __init__(self) -> None:
        self.sent: list[tuple[int, bytes]] = []

    def send(self, arbitration_id: int, payload: bytes) -> None:
        self.sent.append((arbitration_id, bytes(payload)))


def _worker(status: InterfaceStatus):
    state = {"status": status}
    worker = SocketCANWorker("can0", status_reader=lambda _channel: state["status"])
    transport = FakeTransport()
    worker._transport = transport
    worker._tx = FdOnlyTransmitter(transport)
    worker._refresh_health()
    return worker, transport, state


def test_payload_constant_is_the_documented_fd_frame():
    assert EXIT_MOTOR_MODE_PAYLOAD == FD


def test_transmitter_only_ever_sends_fd_to_ids_1_to_15():
    transport = FakeTransport()
    tx = FdOnlyTransmitter(transport)
    for motor_id in range(1, 16):
        tx.exit_mode(motor_id)
    assert [arb for arb, _ in transport.sent] == list(range(1, 16))
    assert {payload for _, payload in transport.sent} == {FD}


@pytest.mark.parametrize("bad", [0, 16, 0x21, -1, True, "6", 6.0, None])
def test_transmitter_rejects_anything_but_a_supported_integer_id(bad):
    transport = FakeTransport()
    with pytest.raises(M2BackendError):
        FdOnlyTransmitter(transport).exit_mode(bad)
    assert transport.sent == []


def test_transmitter_exposes_no_arbitrary_send_api():
    tx = FdOnlyTransmitter(FakeTransport())
    public = [name for name in dir(tx) if not name.startswith("_")]
    assert public == ["exit_mode"]


def test_worker_sends_fd_when_the_bus_is_ready():
    worker, transport, _ = _worker(_status())
    assert worker._send_fd(6, "test") is True
    assert transport.sent == [(6, FD)]


@pytest.mark.parametrize("over", [
    dict(operstate="DOWN"), dict(bitrate=500_000), dict(bitrate=None), dict(listen_only=True),
    dict(listen_only=None), dict(can_state="ERROR-PASSIVE"), dict(can_state="BUS-OFF"),
])
def test_worker_locks_tx_when_the_interface_is_not_ready(over):
    worker, transport, _ = _worker(_status(**over))
    assert bus_health_from_status(_status(**over)).transmit_ready is False
    assert worker._send_fd(6, "test") is False
    assert transport.sent == []


def test_worker_locks_tx_when_the_interface_query_fails():
    worker = SocketCANWorker("can0", status_reader=lambda _c: (_ for _ in ()).throw(OSError("gone")))
    transport = FakeTransport()
    worker._transport = transport
    worker._tx = FdOnlyTransmitter(transport)
    worker._refresh_health()
    assert worker._send_fd(6, "test") is False
    assert transport.sent == []


def test_estop_sends_fd_to_every_requested_id_and_ignores_invalid_ones():
    worker, transport, _ = _worker(_status())
    worker.request_estop([1, 2, 99, 6])
    worker._process_commands()
    assert sorted(arb for arb, _ in transport.sent) == [1, 2, 6]
    assert {payload for _, payload in transport.sent} == {FD}


def test_error_counter_increase_stops_polling_and_discovery():
    worker, transport, state = _worker(_status())
    worker.request_start_poll([6])
    worker._process_commands()
    assert worker._poll_ids == (6,)
    state["status"] = _status(tx_errors=3)  # a counter jump looks like a possible ID collision
    worker._refresh_health()
    assert worker._poll_ids == ()


def test_discovery_only_transmits_fd_to_ids_1_to_15():
    worker, transport, _ = _worker(_status())
    worker.request_discovery()
    worker._process_commands()
    now = 0.0
    for _ in range(40):
        worker._advance_discovery(now)
        now += 1.0  # step past every probe response window
    assert sorted({arb for arb, _ in transport.sent}) == list(range(1, 16))
    assert {payload for _, payload in transport.sent} == {FD}
