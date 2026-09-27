"""python-can transport for gs_usb USB-CAN adapters on Windows/Linux/macOS.

The backend opens an already selected USB adapter and configures the supplied
bitrate. It does not send a CAN frame when opening the adapter.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from numbers import Real
import time
from typing import Callable, Final

import can

from .socketcan_transport import CANFrame, TransportError, TxSubmission


_OPEN_OPTIONS: Final = {
    "interface": "gs_usb",
    "receive_own_messages": False,
}


class GsUsbTransport:
    """Open one gs_usb device by its zero-based index."""

    def __init__(
        self,
        channel: str | int,
        *,
        bitrate: int = 1_000_000,
        bus_factory: Callable[..., object] | None = None,
        monotonic_ns: Callable[[], int] = time.monotonic_ns,
    ) -> None:
        self.index = _validate_index(channel)
        self.bitrate = _validate_bitrate(bitrate)
        self.channel = f"gs_usb:{self.index}"
        self._bus_factory = bus_factory
        self._monotonic_ns = monotonic_ns
        self._bus: object | None = None

    @property
    def is_open(self) -> bool:
        return self._bus is not None

    @staticmethod
    def detect_device_count() -> int:
        """Count compatible devices without opening a CAN channel."""

        try:
            import usb.core
            from gs_usb.gs_usb import GsUsb

            devices = usb.core.find(
                find_all=True,
                custom_match=GsUsb.is_gs_usb_device,
            )
            return len(list(devices or ()))
        except Exception as exc:
            raise TransportError(
                "Could not enumerate gs_usb devices; check the USB backend and driver"
            ) from exc

    def open(self) -> None:
        """Open the adapter at the requested bitrate without transmitting."""

        if self.is_open:
            return
        factory = self._bus_factory or can.Bus
        try:
            self._bus = factory(
                channel=self.index,
                bitrate=self.bitrate,
                **_OPEN_OPTIONS,
            )
        except Exception as exc:
            raise TransportError(
                f"Failed to open gs_usb device {self.index} at {self.bitrate} bit/s"
            ) from exc

    def close(self) -> None:
        bus, self._bus = self._bus, None
        if bus is None:
            return
        try:
            bus.shutdown()  # type: ignore[attr-defined]
        except Exception as exc:
            raise TransportError(f"Failed to close gs_usb device {self.index}") from exc

    def receive(self, timeout: float | None = 0.0) -> CANFrame | None:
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
            raise TransportError(f"Failed to receive from gs_usb device {self.index}") from exc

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
                f"Failed to submit CAN frame on gs_usb device {self.index}"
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
            raise TransportError(f"gs_usb device {self.index} is not open")
        return self._bus


def _validate_index(value: object) -> int:
    if isinstance(value, bool):
        raise TransportError("gs_usb channel must be a zero-based device index")
    try:
        index = int(value)
    except (TypeError, ValueError) as exc:
        raise TransportError("gs_usb channel must be a zero-based device index") from exc
    if str(value).strip() != str(index) or index < 0:
        raise TransportError("gs_usb channel must be a non-negative whole number")
    return index


def _validate_bitrate(value: object) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise TransportError("bitrate must be a positive integer")
    return value


def _validate_timeout(value: object, label: str) -> float | None:
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, Real):
        raise TransportError(f"{label} must be a finite non-negative number or None")
    result = float(value)
    if not math.isfinite(result) or result < 0:
        raise TransportError(f"{label} must be a finite non-negative number or None")
    return result


def _validate_flag(value: object, label: str) -> None:
    if not isinstance(value, bool):
        raise TransportError(f"{label} must be a boolean")
