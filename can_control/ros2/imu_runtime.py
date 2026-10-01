"""Host-timestamped HI14 TPDO state and ROS field-order helpers."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import threading
import time

from ..imu_canopen import CanopenImuDecodeError, CanopenImuTpdo, decode_imu_canopen_tpdo


def tpdo_cob_ids(node_id: int) -> tuple[int, int, int, int]:
    """COB-IDs of TPDO1-4 for one HI14 node (0x180/0x280/0x380/0x480 + node id)."""

    return tuple(base + node_id for base in (0x180, 0x280, 0x380, 0x480))  # type: ignore[return-value]


@dataclass(frozen=True)
class TpdoSnapshot:
    sample: CanopenImuTpdo
    last_rx_monotonic: float
    count: int
    rate_hz: float
    age_sec: float


class HI14Telemetry:
    """Thread-safe TPDO1-4 accumulator for one explicitly configured HI14 node."""

    def __init__(self, *, node_id: int = 8, stale_timeout_sec: float = 0.25,
                 clock=time.monotonic) -> None:
        if isinstance(node_id, bool) or not isinstance(node_id, int) or not 1 <= node_id <= 126:
            raise ValueError("node_id must be in [1, 126]")
        if not math.isfinite(stale_timeout_sec) or stale_timeout_sec <= 0:
            raise ValueError("stale_timeout_sec must be finite and positive")
        self.node_id = node_id
        self.stale_timeout_sec = float(stale_timeout_sec)
        self._clock = clock
        self._lock = threading.RLock()
        self._latest: dict[int, CanopenImuTpdo] = {}
        self._last_rx: dict[int, float] = {}
        self._counts = {n: 0 for n in range(1, 5)}
        self._recent: dict[int, deque[float]] = {n: deque() for n in range(1, 5)}
        self._malformed = 0
        self._foreign_node = 0
        self._last_publish = 0.0

    def receive(self, can_id: int, data: bytes, *, received_at: float | None = None,
                is_extended_id: bool = False, is_remote_frame: bool = False,
                is_error_frame: bool = False, is_fd: bool = False) -> CanopenImuTpdo | None:
        try:
            sample = decode_imu_canopen_tpdo(
                can_id, data,
                is_extended_id=is_extended_id,
                is_remote_frame=is_remote_frame,
                is_error_frame=is_error_frame,
                is_fd=is_fd,
            )
        except CanopenImuDecodeError:
            with self._lock:
                self._malformed += 1
            return None
        if sample is None:
            return None
        if sample.node_id != self.node_id:
            with self._lock:
                self._foreign_node += 1
            return None
        timestamp = self._clock() if received_at is None else float(received_at)
        if not math.isfinite(timestamp):
            with self._lock:
                self._malformed += 1
            return None
        number = sample.tpdo_number
        with self._lock:
            self._latest[number] = sample
            self._last_rx[number] = timestamp
            self._counts[number] += 1
            recent = self._recent[number]
            recent.append(timestamp)
            cutoff = timestamp - 2.0
            while recent and recent[0] < cutoff:
                recent.popleft()
        return sample

    def snapshots(self, *, now: float | None = None) -> dict[int, TpdoSnapshot]:
        timestamp = self._clock() if now is None else float(now)
        with self._lock:
            return {
                number: TpdoSnapshot(
                    sample=self._latest[number],
                    last_rx_monotonic=self._last_rx[number],
                    count=self._counts[number],
                    rate_hz=self._rate_locked(number),
                    age_sec=max(0.0, timestamp - self._last_rx[number]),
                )
                for number in self._latest
            }

    def fresh_snapshot(self, *, now: float | None = None) -> dict[int, TpdoSnapshot] | None:
        values = self.snapshots(now=now)
        if set(values) != {1, 2, 3, 4}:
            return None
        if any(value.age_sec > self.stale_timeout_sec for value in values.values()):
            return None
        return values

    def rates(self) -> dict[int, float]:
        with self._lock:
            return {number: self._rate_locked(number) for number in range(1, 5)}

    def diagnostics(self, *, now: float | None = None) -> dict[str, object]:
        values = self.snapshots(now=now)
        return {
            "node_id": self.node_id,
            "counts": {n: self._counts[n] for n in range(1, 5)},
            "rates_hz": {n: self._rate_locked(n) for n in range(1, 5)},
            "ages_sec": {n: values[n].age_sec if n in values else math.inf for n in range(1, 5)},
            "malformed_frames": self._malformed,
            "foreign_node_frames": self._foreign_node,
            "quaternion_norm": self.quaternion_norm(),
            "stale": self.fresh_snapshot(now=now) is None,
        }

    def quaternion_norm(self) -> float | None:
        with self._lock:
            sample = self._latest.get(4)
            if sample is None or sample.quaternion_wxyz is None:
                return None
            return math.sqrt(sum(value * value for value in sample.quaternion_wxyz))

    @staticmethod
    def ros_quaternion_xyzw(sample: CanopenImuTpdo) -> tuple[float, float, float, float]:
        if sample.quaternion_wxyz is None:
            raise ValueError("TPDO4 quaternion sample required")
        w, x, y, z = sample.quaternion_wxyz
        return x, y, z, w

    @staticmethod
    def euler_xyz(sample: CanopenImuTpdo) -> tuple[float, float, float]:
        if sample.euler_deg is None:
            raise ValueError("TPDO3 Euler sample required")
        return sample.euler_deg

    def mark_published(self, monotonic_time: float | None = None) -> None:
        with self._lock:
            self._last_publish = self._clock() if monotonic_time is None else monotonic_time

    def _rate_locked(self, number: int) -> float:
        recent = self._recent[number]
        if len(recent) < 2:
            return 0.0
        span = recent[-1] - recent[0]
        return 0.0 if span <= 0 else (len(recent) - 1) / span

