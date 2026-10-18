"""Operator "hold" for the ROS GUI: re-send a staged command until told to stop.

The motor driver stages one validated command per ``/motor/set_command`` call.
When that command is older than ``command_timeout_sec`` (0.35 s by default),
the driver's ``command_timeout_action`` decides: ``hold`` (default) keeps the
last position under torque, ``release`` disables the motor (MIT: Exit Motor Mode, FD;
CiA402: controlword 0x00, Disable Voltage).
``CommandHold`` re-sends the
operator's command at a fixed rate so the driver timeout only trips on a real
loss of the GUI, the network or the tunnel.

Fail-safe rules (deliberate):
- a rejected command releases the hold (no retry loop against a safety limit
  or a latched E-stop);
- an unavailable service releases the hold and it is *not* resumed when the
  service comes back; the operator must press Hold again.

This module has no ROS, Qt or CAN dependency; the caller supplies ``send``.
"""

from __future__ import annotations

import threading
import time
from collections.abc import Callable
from typing import Any

# send(fields, on_result) -> bool. Return False if the request could not be
# issued (for example the service is not ready). Otherwise call
# on_result(success, message) exactly once when the reply arrives.
SendFn = Callable[[dict, Callable[[bool, str], None]], bool]
StoppedFn = Callable[[str, str], None]


class CommandHold:
    def __init__(
        self,
        send: SendFn,
        *,
        on_stopped: StoppedFn | None = None,
        reply_timeout_s: float = 0.25,   # < the driver's 0.35 s command timeout: one lost reply must not release
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._send = send
        self._on_stopped = on_stopped
        self._reply_timeout_s = float(reply_timeout_s)
        self._clock = clock
        self._lock = threading.RLock()
        self._fields: dict[str, dict[str, Any]] = {}
        self._inflight: dict[str, tuple[float, int]] = {}   # joint -> (sent time, request token)
        self._seq = 0

    def start(self, joint: str, fields: dict) -> None:
        """Begin (or replace) the held command for ``joint`` and send it now."""

        with self._lock:
            self._fields[joint] = dict(fields)
            self._inflight.pop(joint, None)
        self._send_one(joint)

    def update(self, joint: str, fields: dict) -> bool:
        """Replace the held command only if ``joint`` is already held."""

        with self._lock:
            if joint not in self._fields:
                return False
            self._fields[joint] = dict(fields)
        return True

    def stop(self, joint: str | None = None) -> None:
        """Release one joint, or every joint when ``joint`` is None."""

        with self._lock:
            if joint is None:
                self._fields.clear()
                self._inflight.clear()
            else:
                self._fields.pop(joint, None)
                self._inflight.pop(joint, None)

    def is_holding(self, joint: str) -> bool:
        with self._lock:
            return joint in self._fields

    def holding(self) -> tuple[str, ...]:
        with self._lock:
            return tuple(self._fields)

    def awaiting_reply(self, joint: str) -> bool:
        """True while the last request for ``joint`` has no reply yet (re-sends after a timeout keep it True)."""
        with self._lock:
            return joint in self._inflight

    def tick(self) -> None:
        """Call at the resend rate (for example a 20 Hz ROS timer)."""

        for joint in self.holding():
            self._send_one(joint)

    def _send_one(self, joint: str) -> None:
        with self._lock:
            fields = self._fields.get(joint)
            if fields is None:
                return
            now = self._clock()
            pending = self._inflight.get(joint)
            if pending is not None and now - pending[0] < self._reply_timeout_s:
                return  # previous request still pending; never queue behind it
            self._seq += 1
            token = self._seq
            self._inflight[joint] = (now, token)
            fields = dict(fields)

        def on_result(success: bool, message: str) -> None:
            with self._lock:
                # A stop()/restart between send and reply must not be undone, and neither may a late reply to an
                # older request (before a restart or a reply-timeout resend) release the current hold.
                current = self._inflight.get(joint)
                if joint not in self._fields or current is None or current[1] != token:
                    return
                self._inflight.pop(joint, None)
            if not success:
                self._release(joint, message or "command rejected")

        try:
            issued = self._send(fields, on_result)
        except Exception as exc:  # the hold must fail closed, never raise into a timer
            self._release(joint, f"send failed: {exc}")
            return
        if not issued:
            self._release(joint, "service unavailable")

    def _release(self, joint: str, reason: str) -> None:
        with self._lock:
            held = self._fields.pop(joint, None) is not None
            self._inflight.pop(joint, None)
        if held and self._on_stopped is not None:
            self._on_stopped(joint, reason)
