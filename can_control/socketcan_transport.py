"""SocketCAN transport built on python-can.

Opening this transport binds a socket to an existing Linux CAN interface. It
does not bring the interface up or choose its bitrate. Sending a frame only
reports successful submission to python-can; it does not prove motor receipt
or execution.
"""

from __future__ import annotations

from dataclasses import dataclass
import fcntl
import math
from numbers import Real
import os
from pathlib import Path
import tempfile
import time
from typing import Callable, Final

import can


class TransportError(RuntimeError):
    """Raised when a SocketCAN operation fails or the transport is closed."""


@dataclass(frozen=True)
class CANFrame:
    """One received raw CAN frame with source flags and both timestamps."""

    channel: str
    arbitration_id: int
    is_extended_id: bool
    is_remote_frame: bool
    is_error_frame: bool
    is_fd: bool
    bitrate_switch: bool
    error_state_indicator: bool
    dlc: int
    data: bytes
    timestamp: float
    received_monotonic_ns: int


@dataclass(frozen=True)
class TxSubmission:
    """Host-side submission result; it is not evidence of motor execution."""

    channel: str
    arbitration_id: int
    is_extended_id: bool
    is_fd: bool
    dlc: int
    data: bytes
    submitted_monotonic_ns: int


_OPEN_OPTIONS: Final = {
    "interface": "socketcan",
    "receive_own_messages": False,
}


class SocketCANTransport:
    """Explicitly opened SocketCAN channel; no automatic interface setup."""

    def __init__(
        self,
        channel: str,
        *,
        bus_factory: Callable[..., object] | None = None,
        monotonic_ns: Callable[[], int] = time.monotonic_ns,
    ) -> None:
        self.channel = _validate_channel(channel)
        self._bus_factory = bus_factory
        self._monotonic_ns = monotonic_ns
        self._bus: object | None = None
        self._owner_lock = None

    @property
    def is_open(self) -> bool:
        return self._bus is not None

    def open(self) -> None:
        """Bind to the already configured channel without transmitting."""

        if self.is_open:
            return
        factory = self._bus_factory or can.Bus
        self._acquire_owner_lock()
        try:
            self._bus = factory(channel=self.channel, **_OPEN_OPTIONS)
        except Exception as exc:
            self._release_owner_lock()
            raise TransportError(f"Failed to open SocketCAN channel {self.channel}") from exc

    def close(self) -> None:
        """Close the bus, even when the backend reports a shutdown error."""

        bus, self._bus = self._bus, None
        try:
            if bus is not None:
                bus.shutdown()  # type: ignore[attr-defined]
        except Exception as exc:
            raise TransportError(f"Failed to close SocketCAN channel {self.channel}") from exc
        finally:
            self._release_owner_lock()

    def receive(self, timeout: float | None = 0.0) -> CANFrame | None:
        """Receive one raw frame; ``None`` means no frame arrived before timeout.

        The default is non-blocking. Pass ``timeout=None`` for an indefinite
        wait, which should be run outside a GUI thread.
        """

        timeout = _validate_timeout(timeout, "receive timeout")
        bus = self._require_open()
        try:
            message = bus.recv(timeout=timeout)  # type: ignore[attr-defined]
            if message is None:
                return None
            return CANFrame(
                channel=self.channel,
                arbitration_id=message.arbitration_id,
                is_extended_id=message.is_extended_id,
                is_remote_frame=message.is_remote_frame,
                is_error_frame=message.is_error_frame,
                is_fd=message.is_fd,
                bitrate_switch=message.bitrate_switch,
                error_state_indicator=message.error_state_indicator,
                dlc=message.dlc,
                data=bytes(message.data),
                timestamp=message.timestamp,
                received_monotonic_ns=self._monotonic_ns(),
            )
        except Exception as exc:
            raise TransportError(f"Failed to receive from SocketCAN channel {self.channel}") from exc

    def send(
        self,
        arbitration_id: int,
        data: bytes | bytearray | memoryview,
        *,
        is_extended_id: bool = False,
        is_fd: bool = False,
        bitrate_switch: bool = False,
        error_state_indicator: bool = False,
        timeout: float | None = None,
    ) -> TxSubmission:
        """Submit a data frame and return host submission metadata only."""

        bus = self._require_open()
        timeout = _validate_timeout(timeout, "send timeout")
        _validate_flag(is_extended_id, "is_extended_id")
        _validate_flag(is_fd, "is_fd")
        _validate_flag(bitrate_switch, "bitrate_switch")
        _validate_flag(error_state_indicator, "error_state_indicator")
        if not isinstance(data, (bytes, bytearray, memoryview)):
            raise TransportError("CAN data must be bytes-like")
        payload = bytes(data)
        try:
            message = can.Message(
                arbitration_id=arbitration_id,
                data=payload,
                is_extended_id=is_extended_id,
                is_fd=is_fd,
                bitrate_switch=bitrate_switch,
                error_state_indicator=error_state_indicator,
                check=True,
            )
            bus.send(message, timeout=timeout)  # type: ignore[attr-defined]
        except Exception as exc:
            raise TransportError(
                f"Failed to submit CAN frame on SocketCAN channel {self.channel}"
            ) from exc

        return TxSubmission(
            channel=self.channel,
            arbitration_id=arbitration_id,
            is_extended_id=is_extended_id,
            is_fd=is_fd,
            dlc=len(payload),
            data=payload,
            submitted_monotonic_ns=self._monotonic_ns(),
        )

    def _require_open(self) -> object:
        if self._bus is None:
            raise TransportError(f"SocketCAN channel {self.channel} is not open")
        return self._bus

    def _acquire_owner_lock(self) -> None:
        """Exclusively own this interface among DEXMART SocketCAN processes.

        This advisory lock prevents this repository's ROS and direct-debug
        applications from becoming simultaneous bus owners. It does not lock
        out unrelated tools such as ``cansend`` or third-party CAN software.
        """

        runtime_dir = Path(os.environ.get("XDG_RUNTIME_DIR") or tempfile.gettempdir())
        lock_path = runtime_dir / f"dexmart_socketcan_{self.channel}.lock"
        flags = os.O_CREAT | os.O_RDWR | getattr(os, "O_CLOEXEC", 0)
        flags |= getattr(os, "O_NOFOLLOW", 0)
        try:
            descriptor = os.open(lock_path, flags, 0o600)
        except OSError as exc:
            raise TransportError(
                f"Cannot create SocketCAN ownership lock for {self.channel}: {exc}"
            ) from exc
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            os.close(descriptor)
            raise TransportError(
                f"SocketCAN channel {self.channel} already has a DEXMART transport owner"
            ) from exc
        except OSError as exc:
            os.close(descriptor)
            raise TransportError(
                f"Cannot lock SocketCAN channel {self.channel}: {exc}"
            ) from exc
        self._owner_lock = os.fdopen(descriptor, "a+")

    def _release_owner_lock(self) -> None:
        lock_file, self._owner_lock = self._owner_lock, None
        if lock_file is None:
            return
        try:
            fcntl.flock(lock_file.fileno(), fcntl.LOCK_UN)
        finally:
            lock_file.close()

    def __enter__(self) -> SocketCANTransport:
        self.open()
        return self

    def __exit__(self, exc_type: object, exc: object, traceback: object) -> None:
        self.close()

    def __del__(self) -> None:
        # A forgotten close must not leave this process holding the per-channel
        # ownership lock. Callers should still use close()/the context manager.
        try:
            self.close()
        except Exception:
            pass


def _validate_channel(channel: object) -> str:
    if not isinstance(channel, str) or not channel:
        raise TransportError("SocketCAN channel must be a non-empty interface name")
    try:
        encoded = channel.encode("ascii")
    except UnicodeEncodeError as exc:
        raise TransportError("SocketCAN channel must be an ASCII interface name") from exc
    if len(encoded) > 15 or any(char.isspace() for char in channel) or "/" in channel:
        raise TransportError("Invalid SocketCAN interface name")
    return channel


def _validate_timeout(timeout: object, label: str) -> float | None:
    if timeout is None:
        return None
    if isinstance(timeout, bool) or not isinstance(timeout, Real):
        raise TransportError(f"{label} must be a finite non-negative number or None")
    value = float(timeout)
    if not math.isfinite(value) or value < 0:
        raise TransportError(f"{label} must be a finite non-negative number or None")
    return value


def _validate_flag(value: object, label: str) -> None:
    if not isinstance(value, bool):
        raise TransportError(f"{label} must be a boolean")
