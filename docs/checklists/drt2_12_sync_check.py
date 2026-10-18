#!/usr/bin/env python3
"""Timestamp check: /imu/data and /joint_states share one clock and are stamped when the CAN frame arrives.

Receive-only ROS 2 subscriber; it sends nothing on CAN and calls no service. Run it next to a running driver
(same ROS_DOMAIN_ID), for example:

    /usr/bin/python3 docs/checklists/drt2_12_sync_check.py --seconds 30 --output <dir>/drt2_12_sync.json

Reports per topic the message rate and the stamp lag (arrival time on this host minus header.stamp), and for
every /joint_states message the distance to the nearest /imu/data stamp. PASS (operator 2026-10-08, tolerance
10 ms): both topics present; p95 of the joint-to-nearest-IMU distance <= 10 ms (the timestamp alignment); p95
stamp lag <= 50 ms on both topics. The lag is delivery latency (driver queue drain, DDS), not stamping error; the
50 ms bound only shows that both topics are stamped on this host's ROS clock (a foreign time base is off by far
more). The max values are reported, not judged: one dropped IMU sample widens the nearest distance.
"""

from __future__ import annotations

import argparse
import bisect
import json
import time
from pathlib import Path

TOLERANCE_S = 0.010        # alignment between the topics (operator 2026-10-08)
SAME_CLOCK_LAG_S = 0.050   # stamp-to-arrival bound that shows one shared clock


def _stats(values: list[float]) -> dict:
    if not values:
        return {"n": 0}
    s = sorted(values)
    pick = lambda q: s[min(len(s) - 1, int(q * (len(s) - 1) + 0.5))]   # noqa: E731
    return {"n": len(s), "p50_ms": round(pick(0.5) * 1e3, 3), "p95_ms": round(pick(0.95) * 1e3, 3),
            "max_ms": round(s[-1] * 1e3, 3), "min_ms": round(s[0] * 1e3, 3)}


def _rate(stamps: list[float]) -> float:
    return 0.0 if len(stamps) < 2 else round((len(stamps) - 1) / (stamps[-1] - stamps[0]), 2)


def summarize(imu: list[tuple[float, float]], joint: list[tuple[float, float]]) -> dict:
    # /joint_states is published at 50 Hz even when no new feedback arrived, repeating the last stamp; only the
    # first arrival of each stamp measures delivery (a repeat measures the feedback's age instead).
    seen: set[float] = set()
    joint = [(s, a) for s, a in joint if not (s in seen or seen.add(s))]
    imu_stamps = sorted(s for s, _ in imu)
    pair = []
    for stamp, _ in joint:
        i = bisect.bisect_left(imu_stamps, stamp)
        near = [abs(imu_stamps[j] - stamp) for j in (i - 1, i) if 0 <= j < len(imu_stamps)]
        if near:
            pair.append(min(near))
    report = {
        "imu": {"rate_hz": _rate(imu_stamps), "stamp_lag": _stats([a - s for s, a in imu])},
        "joint_states": {"rate_hz": _rate(sorted(s for s, _ in joint)), "stamp_lag": _stats([a - s for s, a in joint])},
        "joint_to_nearest_imu": _stats(pair),
        "tolerance_ms": TOLERANCE_S * 1e3,
    }
    checks = {
        "both_topics_present": bool(imu) and bool(joint),
        "imu_on_this_clock": 0 <= report["imu"]["stamp_lag"].get("p95_ms", -1) <= SAME_CLOCK_LAG_S * 1e3,
        "joint_on_this_clock": 0 <= report["joint_states"]["stamp_lag"].get("p95_ms", -1) <= SAME_CLOCK_LAG_S * 1e3,
        "alignment_p95_within_tolerance": report["joint_to_nearest_imu"].get("p95_ms", 1e9) <= TOLERANCE_S * 1e3,
    }
    report["checks"] = checks
    report["result"] = "PASS" if all(checks.values()) else "FAIL"
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seconds", type=float, default=30.0)
    parser.add_argument("--output", type=Path, help="write the JSON report here (a new file; never overwritten)")
    args = parser.parse_args()
    import rclpy   # imported here so summarize() can be tested without a ROS environment
    from rclpy.node import Node
    from sensor_msgs.msg import Imu, JointState

    class SyncProbe(Node):
        def __init__(self) -> None:
            super().__init__("drt2_12_sync_check")
            self.samples: dict[str, list[tuple[float, float]]] = {"imu": [], "joint": []}   # (stamp, arrival)
            self.create_subscription(Imu, "/imu/data", lambda m: self._add("imu", m), 50)
            self.create_subscription(JointState, "/joint_states", lambda m: self._add("joint", m), 50)

        def _add(self, key: str, message) -> None:
            arrival = self.get_clock().now().nanoseconds * 1e-9
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            self.samples[key].append((stamp, arrival))

    rclpy.init()
    node = SyncProbe()
    end = time.monotonic() + args.seconds
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        report = summarize(node.samples["imu"], node.samples["joint"])
        report["seconds"] = args.seconds
        node.destroy_node()
        rclpy.shutdown()
    text = json.dumps(report, indent=2, ensure_ascii=False)
    print(text)
    if args.output is not None:
        with args.output.open("x", encoding="utf-8") as handle:   # "x": evidence is append-only
            handle.write(text + "\n")
    return 0 if report["result"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
