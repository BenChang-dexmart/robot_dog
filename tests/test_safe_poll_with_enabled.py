"""Offline: the FD-only safe poll keeps running for the motors that are NOT enabled (2026-10-06).

Hardware run 2026-10-06 11:00-11:17 (docs/evidence/2026-10-06_ros_rr_multi_live_motion_110013_logs/): the first
Enable stopped the safe poll (decision A1, 2026-09-30); the drives answer only when polled (P-34), so every other
joint went stale after 0.35 s and its Enable was refused "motor is offline; fresh feedback is required". The fake
drive below answers ONLY a frame addressed to it, like the real one; the older fakes kept feedback fresh forever,
which is why the multi-joint live mode passed offline and failed on the bench.

Rules pinned here: the poll never sends FD to a motor that is enabled or has a staged command (that FD would drop
a held joint); a skipped ID still takes its time slot (no ID is polled faster than rate_hz); a second start does
not add a second poll thread. Motor IDs and joint names are test fixtures. Mock/offline only.
"""

from __future__ import annotations

import threading
import types

from can_control.motor_model import ControlMode, MotorCommand, MotorConfig, default_motor_configs
from can_control.ros2.motor_runtime import MitMotorRuntime

FD = bytes.fromhex("FF FF FF FF FF FF FF FD")
FC = bytes.fromhex("FF FF FF FF FF FF FF FC")
JOINTS = {1: "RR_hip", 2: "RR_thigh", 3: "RR_calf"}


def _configs() -> list[MotorConfig]:
    mine = {
        mid: MotorConfig(
            slot_index=mid, joint_name=name, motor_id=mid, min_position=-1.0, max_position=1.0,
            max_velocity=1.0, max_torque=3.0, max_kp=20.0, max_kd=2.0, enabled_in_config=True,
            mapping_confirmed=True, mit_p_max=3.2, mit_v_max=65.0, mit_t_max=60.0,
        )
        for mid, name in JOINTS.items()
    }
    return [mine.get(c.slot_index, c) for c in default_motor_configs()]


class PolledDrives:
    """Fake bus: a drive answers once for each frame addressed to it, and never on its own."""

    def __init__(self) -> None:
        self.sent: list[tuple[int, bytes]] = []
        self._owed: list[int] = []

    def send(self, arbitration_id: int, payload: bytes) -> None:
        self.sent.append((arbitration_id, bytes(payload)))
        if arbitration_id in JOINTS:
            self._owed.append(arbitration_id)

    def answer(self, rt: MitMotorRuntime, t: float) -> None:
        owed, self._owed = self._owed, []
        for mid in owed:
            rt.receive_frame(types.SimpleNamespace(
                arbitration_id=0x10 + mid, data=bytes([mid, 0x80, 0x00, 0x7F, 0xF7, 0xFF, 0x00, 0x00]),
                is_extended_id=False, is_remote_frame=False, is_error_frame=False, is_fd=False,
            ), received_at=t)

    def close(self) -> None:
        pass


class CountingStop:
    """Stands in for the poll's stop Event: counts the waits and stops the loop after ``limit`` of them."""

    def __init__(self, limit: int, on_wait=None) -> None:
        self.waits, self.limit, self._set, self.on_wait = 0, limit, False, on_wait

    def is_set(self) -> bool:
        return self._set

    def set(self) -> None:
        self._set = True

    def clear(self) -> None:
        self._set = False

    def wait(self, timeout: float | None = None) -> bool:
        self.waits += 1
        if self.on_wait is not None:
            self.on_wait()
        if self.waits >= self.limit:
            self._set = True
        return self._set


class World:
    def __init__(self) -> None:
        self.t = 100.0
        self.rt = MitMotorRuntime(_configs(), backend="socketcan", interface="can1", tx_policy="MOTION",
                                  clock=lambda: self.t)
        self.bus = PolledDrives()
        self.rt._transport = self.bus
        self.rt._transmit_ready = True
        self.rt._fd_ready = True
        self.rt._bus_healthy = True
        self.rt._running.set()

    def poll_cycles(self, cycles: int, *, answer: bool = True) -> CountingStop:
        """Run the real poll loop for ``cycles`` full passes over IDs 1-3 at 10 Hz (simulated time)."""
        def tick() -> None:
            self.t += 1.0 / 10.0 / len(JOINTS)
            if answer:
                self.bus.answer(self.rt, self.t)
        stop = CountingStop(cycles * len(JOINTS), on_wait=tick)
        self.rt._safe_poll_stop = stop
        self.rt._safe_poll_active = True
        self.rt._safe_poll_loop((1, 2, 3), 10.0, stop)
        return stop

    def fd_to(self, mid: int) -> int:
        return sum(1 for a, p in self.bus.sent if a == mid and p == FD)


def test_second_joint_can_enable_after_the_first_one_holds_for_longer_than_the_feedback_timeout():
    w = World()
    w.poll_cycles(2)                               # all three fresh
    w.rt.enable_motor("RR_hip")
    w.rt._safe_poll_active = True                  # the poll thread keeps running after an Enable
    w.poll_cycles(10)                              # 1 s > feedback_timeout_s (0.35 s)
    w.rt.enable_motor("RR_thigh")                  # refused "motor is offline" on 2026-10-06
    assert w.rt.manager.records[2].state.requested_enable


def test_enable_no_longer_stops_the_safe_poll():
    w = World()
    w.poll_cycles(1)
    w.rt._safe_poll_active = True
    w.rt._safe_poll_stop = threading.Event()
    w.rt.enable_motor("RR_hip")
    assert w.rt.safe_poll_active is True
    assert not w.rt._safe_poll_stop.is_set()


def test_poll_never_sends_fd_to_an_enabled_or_commanded_motor():
    w = World()
    w.poll_cycles(1)
    w.rt.enable_motor("RR_hip")
    w.rt.enable_motor("RR_calf")
    w.rt.apply_command("RR_calf", MotorCommand(mode=ControlMode.POSITION, position=0.0, velocity=0.0,
                                               kp=10.0, kd=1.0, torque_ff=0.0))
    w.bus.sent.clear()
    w.poll_cycles(20)
    assert w.fd_to(1) == 0 and w.fd_to(3) == 0     # an FD here would drop a held joint
    assert w.fd_to(2) == 20                         # the free joint stays live (one per cycle)


def test_poll_resumes_for_a_joint_after_it_is_released():
    w = World()
    w.poll_cycles(1)
    w.rt.enable_motor("RR_hip")
    w.rt.disable_motor("RR_hip")                    # explicit FD
    w.bus.sent.clear()
    w.poll_cycles(3)
    assert w.fd_to(1) == 3


def test_poll_still_releases_an_armed_motor_whose_enable_flag_was_cleared():
    w = World()
    w.poll_cycles(1)
    w.rt.enable_motor("RR_hip")
    w.rt.manager.records[1].state.requested_enable = False   # cleared without FD (Gate C2 path)
    w.bus.sent.clear()
    w.poll_cycles(1)
    assert w.fd_to(1) == 1                          # not skipped: this FD is the owed release


def test_a_skipped_id_still_takes_its_time_slot():
    w = World()
    w.poll_cycles(1)
    w.rt.enable_motor("RR_hip")
    w.rt.enable_motor("RR_thigh")
    w.bus.sent.clear()
    stop = w.poll_cycles(5)
    assert stop.waits == 15                         # 3 waits per cycle although two IDs are skipped
    assert w.fd_to(3) == 5                          # so ID 3 gets 10 Hz, not 30 Hz


def test_second_start_does_not_add_a_second_poll_thread():
    w = World()
    w.rt._known_supported_ids = lambda: {1, 2, 3}  # type: ignore[method-assign]
    gate = threading.Event()
    w.rt._safe_poll_loop = lambda ids, rate, stop: gate.wait(2.0)   # type: ignore[method-assign]
    try:
        w.rt.start_safe_feedback_poll(rate_hz=5.0)
        first = w.rt._safe_poll_thread
        w.rt.start_safe_feedback_poll(rate_hz=5.0)   # the GUI calls this after every release-all
        assert w.rt._safe_poll_thread is first        # still one thread: 5 Hz per ID, not 10
    finally:
        gate.set()


def test_an_old_poll_thread_exits_when_a_new_poll_starts():
    w = World()
    old = threading.Event()
    w.rt._safe_poll_stop = old
    w.rt.stop_safe_feedback_poll()
    assert old.is_set()
    w.rt._known_supported_ids = lambda: {1, 2, 3}  # type: ignore[method-assign]
    w.rt._safe_poll_loop = lambda ids, rate, stop: None   # type: ignore[method-assign]
    w.rt.start_safe_feedback_poll(rate_hz=5.0)
    assert old.is_set()                             # not cleared: the old thread still sees its own stop
    assert w.rt._safe_poll_stop is not old


def test_start_while_polling_and_a_motor_is_enabled_keeps_the_poll():
    """Review 2026-10-06 🟢: a repeated start must not raise (multibus rollback would stop a running poll)."""
    w = World()
    w.poll_cycles(1)
    w.rt._known_supported_ids = lambda: {1, 2, 3}  # type: ignore[method-assign]
    gate = threading.Event()
    w.rt._safe_poll_loop = lambda ids, rate, stop: gate.wait(2.0)   # type: ignore[method-assign]
    try:
        w.rt.start_safe_feedback_poll(rate_hz=5.0)
        w.rt.enable_motor("RR_hip")
        w.rt.start_safe_feedback_poll(rate_hz=5.0)   # no "all motors must be disabled": already polling
        assert w.rt.safe_poll_active
    finally:
        gate.set()
