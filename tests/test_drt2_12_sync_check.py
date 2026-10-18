"""Offline: the timestamp-check report logic (docs/checklists/drt2_12_sync_check.py). Synthetic stamps, no ROS, no CAN."""

from __future__ import annotations

import importlib.util
from pathlib import Path

_PATH = Path(__file__).resolve().parents[1] / "docs/checklists/drt2_12_sync_check.py"
_spec = importlib.util.spec_from_file_location("drt2_12_sync_check", _PATH)
sync = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(sync)


def _stream(rate_hz: float, seconds: float, offset: float = 0.0, lag: float = 0.002):
    n = int(rate_hz * seconds)
    return [(offset + i / rate_hz, offset + i / rate_hz + lag) for i in range(n)]


def test_aligned_50_hz_streams_pass():
    report = sync.summarize(_stream(50, 2), _stream(50, 2, offset=0.004))
    assert report["result"] == "PASS"
    assert report["imu"]["rate_hz"] == 50.0 and report["joint_to_nearest_imu"]["max_ms"] == 4.0


def test_delivery_lag_alone_does_not_fail_but_a_foreign_clock_does():
    assert sync.summarize(_stream(50, 2), _stream(50, 2, lag=0.015))["result"] == "PASS"
    report = sync.summarize(_stream(50, 2), _stream(50, 2, lag=-3.0))           # stamps from another host's clock
    assert report["result"] == "FAIL" and not report["checks"]["joint_on_this_clock"]


def test_a_clock_offset_between_the_topics_fails():
    report = sync.summarize(_stream(50, 2), _stream(50, 2, offset=10.0))   # joint stamps on another time base
    assert report["result"] == "FAIL" and not report["checks"]["alignment_p95_within_tolerance"]


def test_a_missing_topic_fails():
    assert sync.summarize([], _stream(50, 1))["result"] == "FAIL"


def test_repeated_joint_stamps_count_once():
    """10 Hz feedback republished at 50 Hz: repeats measure feedback age, not delivery (review 2026-10-08)."""

    joint = [(i // 5 * 0.1 + 0.004, i * 0.02 + 0.006) for i in range(100)]   # each stamp sent 5 times, 20 ms apart
    report = sync.summarize(_stream(50, 2), joint)
    assert report["joint_states"]["stamp_lag"]["n"] == 20 and report["joint_states"]["stamp_lag"]["max_ms"] < 5
    assert report["result"] == "PASS"
