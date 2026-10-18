"""Offline: the CiA402 runtime (motor_protocol=cia402) against a fake drive. No CAN, no hardware.

The TX fence matrix lives in tests/test_tx_policy_fence.py. This file covers the protocol: the enable sequence,
the joint <-> inc conversion, refusal without calibration, disable, E-stop, feedback, discovery and the owed 0x00.
"""

from __future__ import annotations

import math
from dataclasses import replace

import pytest

from can_control import fence_stamp
from can_control.motor_model import (
    ControlMode,
    MotorCommand,
    MotorConfig,
    MotorModelError,
    default_motor_configs,
    load_motor_configs,
)
from can_control.ros2.cia402_runtime import Cia402MotorRuntime, calibration_gaps
from can_control.ros2.motor_runtime import MitMotorRuntime, MotorRuntimeError
from can_control.ros2.multibus_runtime import MOTOR_PROTOCOLS, MultiBusMotorRuntime, motor_protocol_class

ROOT = fence_stamp.PROJECT_ROOT
INC_AT_MIT_ZERO = 1000   # test value for the slot's cia402_inc_at_mit_zero
N = 180000.0             # test value for cia402_inc_per_output_rev (the node default; UNVERIFIED on the bench)
NODE = 6
RX = 0x580 + NODE
TX = 0x600 + NODE
ENABLE_SEQUENCE = [
    (0x6040, "2B 40 60 00 06 00 00 00"),   # shutdown
    (0x6040, "2B 40 60 00 07 00 00 00"),   # switch on
    (0x6060, "2F 60 60 00 01 00 00 00"),   # profile position
    (0x6081, "23 81 60 00 E8 03 00 00"),   # profile velocity 1000 inc/s
    (0x6083, "23 83 60 00 D0 07 00 00"),   # accel 2000
    (0x6084, "23 84 60 00 D0 07 00 00"),   # decel 2000
    (0x6040, "2B 40 60 00 0F 00 00 00"),   # enable operation
]


def _b(hex_text: str) -> bytes:
    return bytes.fromhex(hex_text)


DISABLE_FRAME = (TX, _b("2B 40 60 00 00 00 00 00"))      # controlword 0x00
QUICK_STOP_FRAME = (TX, _b("2B 40 60 00 02 00 00 00"))   # controlword 0x02
STATUSWORD_READ = (TX, _b("40 41 60 00 00 00 00 00"))    # SDO upload of 6041h
# statusword the FakeDrive shows after a controlword (low nibble); a lost or refused word leaves it unchanged
CONTROLWORD_STATUS = {0x0: 0x0040, 0x2: 0x0007, 0x6: 0x0021, 0x7: 0x0023, 0xF: 0x0027}


class Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


class Frame:
    def __init__(self, arbitration_id: int, data: bytes) -> None:
        self.arbitration_id = arbitration_id
        self.data = data
        self.is_extended_id = False
        self.is_remote_frame = False
        self.is_error_frame = False
        self.is_fd = False


class FakeDrive:
    """One bus with CiA402 nodes: answers each SDO request at once, keeps the objects, records every frame sent."""

    def __init__(self, clock: Clock, nodes=(NODE,), inc: int = INC_AT_MIT_ZERO, statusword: int = 0x0021) -> None:
        self.clock = clock
        self.sent: list[tuple[int, bytes]] = []
        self.replies: list[Frame] = []
        self.objects = {(n, 0x6041, 0): statusword for n in nodes}
        self.objects.update({(n, 0x6064, 0): inc for n in nodes})
        self.nodes = set(nodes)
        self.silent: set[int] = set()
        self.lost_controlwords: list[int] = []      # 0x6040 downloads that never reach the drive: no reply, no effect
        self.refused_controlwords: list[int] = []   # 0x6040 downloads that are answered but change nothing

    def open(self) -> None:
        pass

    def close(self) -> None:
        pass

    def send(self, arbitration_id: int, payload: bytes) -> None:
        data = bytes(payload)
        self.sent.append((arbitration_id, data))
        node = arbitration_id - 0x600
        if node not in self.nodes or node in self.silent or len(data) != 8:
            return
        index, sub = data[1] | data[2] << 8, data[3]
        if data[0] == 0x40:
            value = self.objects.get((node, index, sub), 0)
            size = 2 if index == 0x6041 else 4
            reply = bytes([0x40 | ((4 - size) << 2) | 0x03]) + data[1:4] + (value & ((1 << 8 * size) - 1)).to_bytes(
                size, "little").ljust(4, b"\0")
        elif data[0] in (0x23, 0x2B, 0x2F):
            size = {0x23: 4, 0x2B: 2, 0x2F: 1}[data[0]]
            value = int.from_bytes(data[4:4 + size], "little")
            if index == 0x6040 and value in self.lost_controlwords:
                self.lost_controlwords.remove(value)
                return
            self.objects[(node, index, sub)] = value
            if index == 0x6040 and value in self.refused_controlwords:
                self.refused_controlwords.remove(value)
            elif index == 0x6040 and value & 0x0F in CONTROLWORD_STATUS:
                self.objects[(node, 0x6041, 0)] = CONTROLWORD_STATUS[value & 0x0F]
            reply = bytes([0x60]) + data[1:4] + bytes(4)
        else:
            return
        self.replies.append(Frame(0x580 + node, reply))

    def receive(self, timeout: float | None = 0.0):
        if self.replies:
            return self.replies.pop(0)
        self.clock.t += timeout or 0.0   # silence costs the time asked for, so no SDO wait can spin forever
        return None


def calibrated_configs(**slot6) -> list[MotorConfig]:
    """Default slots, slot 6 = FR_calf on node 6 with MIT calibration and the two cia402 fields (test values)."""

    fields = dict(
        mapping_confirmed=True, enabled_in_config=True, direction=1, zero_offset=0.0, min_position=-1.0,
        max_position=1.0, max_velocity=1.0, max_torque=3.0, max_kp=20.0, max_kd=2.0, mit_p_max=12.5,
        mit_v_max=65.0, mit_t_max=18.0, cia402_inc_at_mit_zero=INC_AT_MIT_ZERO, cia402_inc_sign=1,
    )
    fields.update(slot6)
    configs = []
    for config in default_motor_configs():
        if config.slot_index == 6:
            config = replace(config, joint_name="FR_calf", motor_id=NODE, **fields)
        configs.append(config)
    return configs


def _runtime(*, policy: str = "MOTION", configs=None, clock: Clock | None = None, nodes=(NODE,), **kwargs):
    clock = clock or Clock()
    drive = FakeDrive(clock, nodes=nodes)
    runtime = Cia402MotorRuntime(configs if configs is not None else calibrated_configs(), backend="socketcan",
                                 interface="can0", tx_policy=policy, clock=clock, **kwargs)
    runtime._transport = drive
    runtime._transmit_ready = True
    runtime._running.set()
    return runtime, drive


def _enabled(policy: str = "MOTION", **kwargs):
    """Calibrated slot 6 with fresh feedback (poll once) and enabled through the full sequence."""

    runtime, drive = _runtime(policy=policy, **kwargs)
    runtime.start_safe_feedback_poll(rate_hz=5.0)
    runtime.step_bus_once()
    runtime.enable_motor("FR_calf")
    return runtime, drive


# ----------------------------------------------------------------- refusal without calibration
MISSING = [
    ({"mapping_confirmed": False}, "mapping_confirmed"),
    ({"enabled_in_config": False}, "enabled_in_config"),
    ({"direction": None, "zero_offset": None}, "direction"),
    ({"min_position": None, "max_position": None}, "min_position"),
    ({"max_velocity": None}, "max_velocity"),
    ({"max_torque": None}, "max_torque"),
    ({"max_kp": None}, "max_kp"),
    ({"max_kd": None}, "max_kd"),
    ({"mit_p_max": None, "mit_v_max": None, "mit_t_max": None}, "mit_p_max"),
    ({"cia402_inc_at_mit_zero": None}, "cia402_inc_at_mit_zero"),
    ({"cia402_inc_sign": None}, "cia402_inc_sign"),
]


@pytest.mark.parametrize("fields, name", MISSING, ids=[name for _, name in MISSING])
def test_enable_is_refused_for_each_missing_calibration_field(fields, name):
    gaps = calibration_gaps(next(c for c in calibrated_configs(**fields) if c.slot_index == 6))
    assert any(name in gap for gap in gaps)
    runtime, drive = _runtime(configs=calibrated_configs(**fields))
    with pytest.raises(MotorRuntimeError, match=name):
        runtime.enable_motor("FR_calf")
    assert drive.sent == []


def test_default_config_is_not_calibrated_for_cia402():
    gaps = calibration_gaps(next(c for c in default_motor_configs() if c.slot_index == 6))
    assert "cia402_inc_at_mit_zero" in gaps and "cia402_inc_sign" in gaps


def test_repo_motor_config_cia402_calibration_matches_the_2026_10_16_measurement():
    # hardware reads 2026-10-16 (rear and front legs, MIT p vs 6064h); slot 4 (FR_hip) deliberately not set
    configs = load_motor_configs(ROOT / "config/motors.json")
    for c in configs:
        if c.motor_id in (1, 2, 3, 7, 8, 9, 10, 11, 12):
            assert (c.cia402_inc_at_mit_zero, c.cia402_inc_sign) == (90000, 1), c.joint_name
        else:
            assert c.cia402_inc_at_mit_zero is None and c.cia402_inc_sign is None, c.joint_name


def test_cia402_fields_are_validated():
    with pytest.raises(MotorModelError, match="cia402_inc_sign"):
        calibrated_configs(cia402_inc_sign=2)
    with pytest.raises(MotorModelError, match="cia402_inc_at_mit_zero"):
        calibrated_configs(cia402_inc_at_mit_zero=1.5)


def test_enable_is_refused_under_fd_only_before_any_frame():
    runtime, drive = _runtime(policy="FD_ONLY")
    runtime.start_safe_feedback_poll(rate_hz=5.0)
    runtime.step_bus_once()
    drive.sent.clear()
    with pytest.raises(MotorRuntimeError, match="FD_ONLY"):
        runtime.enable_motor("FR_calf")
    assert drive.sent == []


# ----------------------------------------------------------------- enable sequence
def test_enable_sends_exactly_the_cia402_sequence_and_reads_the_statusword_after_0x0F():
    runtime, drive = _runtime()
    runtime.start_safe_feedback_poll(rate_hz=5.0)
    runtime.step_bus_once()
    drive.sent.clear()
    runtime.enable_motor("FR_calf")
    expected = [STATUSWORD_READ] + [(TX, _b(hex_text)) for _, hex_text in ENABLE_SEQUENCE] + [STATUSWORD_READ]
    assert drive.sent == expected
    assert runtime.snapshots()[5].state.requested_enable is True


def test_enable_refused_when_the_drive_reports_a_fault_writes_nothing():
    runtime, drive = _runtime()
    runtime.start_safe_feedback_poll(rate_hz=5.0)
    runtime.step_bus_once()                        # fresh feedback, no fault latched yet
    drive.objects[(NODE, 0x6041, 0)] = 0x0008      # bit 3 = fault appears before the enable
    drive.sent.clear()
    with pytest.raises(MotorRuntimeError, match="fault"):
        runtime.enable_motor("FR_calf")
    assert [data[0] for _, data in drive.sent] == [0x40]   # the status read only, no write
    assert runtime.metrics().armed_ids == ()


def test_enable_refused_without_fresh_feedback():
    runtime, drive = _runtime()
    with pytest.raises(MotorRuntimeError, match="offline|stale"):
        runtime.enable_motor("FR_calf")
    assert drive.sent == []


# ----------------------------------------------------------------- feedback conversion
def test_feedback_converts_inc_to_joint_position():
    runtime, drive = _runtime()
    drive.objects[(NODE, 0x6064, 0)] = INC_AT_MIT_ZERO + 1000   # 1000 inc past MIT raw zero
    runtime.start_safe_feedback_poll(rate_hz=5.0)
    runtime.step_bus_once()
    ((name, position, velocity, effort),) = runtime.joint_feedback()
    assert name == "FR_calf"
    assert position == pytest.approx(1000 * 2 * math.pi / N)   # direction 1, zero_offset 0.0
    assert math.isnan(velocity) and math.isnan(effort)


def test_feedback_older_than_the_timeout_is_not_published():
    runtime, drive = _runtime()
    runtime.start_safe_feedback_poll(rate_hz=5.0)
    runtime.step_bus_once()
    assert len(runtime.joint_feedback()) == 1
    runtime._clock.t += 1.0   # the timeout is 0.35 s
    assert runtime.joint_feedback() == ()


def test_uncalibrated_slot_publishes_no_joint_value():
    runtime, drive = _runtime(configs=default_motor_configs())
    runtime.manager.configure_motor_mapping(6, NODE, "FR_calf", mapping_confirmed=True)
    runtime.start_safe_feedback_poll(rate_hz=5.0)
    runtime.step_bus_once()
    assert runtime.joint_feedback() == ()


# ----------------------------------------------------------------- silent idle nodes: back-off
def test_silent_idle_node_is_not_polled_again_until_the_retry_window_passes():
    runtime, drive = _runtime()
    runtime.start_safe_feedback_poll(rate_hz=5.0)
    drive.silent.add(NODE)
    t0 = runtime._clock.t
    runtime.step_bus_once()   # first poll: no reply, the service raises, the idle node is backed off
    drive.sent.clear()
    runtime._clock.t = t0 + 0.25   # past the 0.2 s poll interval, still inside the back-off window
    runtime.step_bus_once()
    assert [arb for arb, _ in drive.sent if arb == TX] == []
    runtime._clock.t = t0 + 1.9
    runtime.step_bus_once()
    assert [arb for arb, _ in drive.sent if arb == TX] == []
    runtime._clock.t = t0 + 2.05   # the window has passed: polled again
    runtime.step_bus_once()
    assert [arb for arb, _ in drive.sent if arb == TX]


def test_answering_node_is_polled_at_every_due_step_while_another_idle_node_is_silent():
    silent = 7
    configs = [replace(c, motor_id=silent) if c.slot_index == silent else c for c in calibrated_configs()]
    runtime, drive = _runtime(configs=configs, nodes=(NODE, silent))
    assert runtime.manager.records[silent].config.runtime_supported
    runtime.start_safe_feedback_poll(rate_hz=5.0)
    drive.silent.add(silent)
    t0 = runtime._clock.t
    runtime.step_bus_once()   # both are due: node 6 answers, silent node 7 is backed off after this pass
    drive.sent.clear()
    for k in range(1, 6):
        runtime._clock.t = t0 + 0.25 * k   # each step is past the 0.2 s poll interval
        runtime.step_bus_once()
    assert sum(1 for arb, _ in drive.sent if arb == TX) == 2 * 5   # 6041h and 6064h at every step
    assert [arb for arb, _ in drive.sent if arb == 0x600 + silent] == []


def test_enabled_node_that_stops_answering_is_disabled_and_its_0x00_is_still_resent():
    runtime, drive = _enabled()
    drive.silent.add(NODE)
    drive.sent.clear()
    runtime._clock.t += 0.05   # busy-node interval (20 ms at 50 Hz) has passed
    runtime.step_bus_once()    # the enabled slot's service raises: disabled as before, 0x00 owed
    assert runtime.snapshots()[5].state.requested_enable is False
    assert runtime.metrics().scheduler_faults == 1
    assert DISABLE_FRAME in drive.sent
    assert runtime.metrics().armed_ids == (NODE,)
    owed_before = drive.sent.count(DISABLE_FRAME)
    runtime._clock.t += 0.25
    runtime.step_bus_once()    # the stop re-send goes out again: the idle back-off does not throttle _release_owed
    assert drive.sent.count(DISABLE_FRAME) > owed_before


# ----------------------------------------------------------------- POSITION
@pytest.mark.parametrize("direction, zero_offset, joint_rad, expected_inc", [
    (1, 0.0, 0.01, 1286),   # 1000 + 0.01 rad * 180000 / 2 pi = 1286.48
    (-1, 0.5, 0.45, 2432),  # raw = 0.5 - 0.45 = 0.05 rad: 1000 + 1432.39
])
def test_position_command_is_converted_and_sent_as_607a_then_setpoint(direction, zero_offset, joint_rad, expected_inc):
    runtime, drive = _enabled(configs=calibrated_configs(direction=direction, zero_offset=zero_offset))
    runtime.apply_command("FR_calf", MotorCommand(mode=ControlMode.POSITION, position=joint_rad))
    drive.sent.clear()
    runtime._clock.t += 0.05   # the busy-node interval (20 ms at 50 Hz) has passed
    runtime.step_bus_once()
    target =" ".join(f"{b:02X}" for b in expected_inc.to_bytes(4, "little"))
    assert drive.sent[-2:] == [(TX, _b(f"23 7A 60 00 {target}")), (TX, _b("2B 40 60 00 3F 00 00 00"))]


def test_setpoint_bit_is_cleared_at_the_next_service():
    runtime, drive = _enabled()
    runtime.apply_command("FR_calf", MotorCommand(mode=ControlMode.POSITION, position=0.01))
    runtime._clock.t += 0.05
    runtime.step_bus_once()                       # 607Ah and 0x3F go out
    assert drive.sent[-1] == (TX, _b("2B 40 60 00 3F 00 00 00"))
    drive.sent.clear()
    runtime._clock.t += 0.05
    runtime.step_bus_once()                       # next service: bit 4 back to 0
    assert drive.sent[-1] == (TX, _b("2B 40 60 00 2F 00 00 00"))


def test_position_outside_the_safety_range_is_refused_and_not_staged():
    runtime, drive = _enabled()
    with pytest.raises(MotorRuntimeError, match="safety range"):
        runtime.apply_command("FR_calf", MotorCommand(mode=ControlMode.POSITION, position=1.5))
    assert 6 not in runtime._dirty


def test_position_step_larger_than_the_limit_is_refused():
    runtime, drive = _enabled()
    with pytest.raises(MotorRuntimeError, match="max_position_step_rad"):
        runtime.apply_command("FR_calf", MotorCommand(mode=ControlMode.POSITION, position=0.3))
    assert 6 not in runtime._dirty


@pytest.mark.parametrize("mode", [ControlMode.VELOCITY, ControlMode.RAW_MIT])
def test_velocity_and_raw_mit_are_refused(mode):
    runtime, drive = _enabled()
    with pytest.raises(MotorRuntimeError, match="POSITION only"):
        runtime.apply_command("FR_calf", MotorCommand(mode=mode, position=0.0))


def test_position_needs_an_enabled_motor():
    runtime, drive = _runtime()
    runtime.start_safe_feedback_poll(rate_hz=5.0)
    runtime.step_bus_once()
    with pytest.raises(MotorRuntimeError, match="enable the motor"):
        runtime.apply_command("FR_calf", MotorCommand(mode=ControlMode.POSITION, position=0.0))


def test_position_refused_by_field_name_when_the_inc_sign_is_missing():
    runtime, drive = _enabled()
    runtime.manager.records[6].config = replace(runtime.manager.records[6].config, cia402_inc_sign=None)
    with pytest.raises(MotorRuntimeError, match="cia402_inc_sign"):
        runtime.apply_command("FR_calf", MotorCommand(mode=ControlMode.POSITION, position=0.01))


def test_command_timeout_hold_keeps_the_target_and_release_sends_0x00():
    runtime, drive = _enabled(command_timeout_action="hold")
    runtime.apply_command("FR_calf", MotorCommand(mode=ControlMode.POSITION, position=0.01))
    runtime.step_bus_once()
    drive.sent.clear()
    runtime._clock.t += 0.5
    runtime.step_bus_once()
    assert (TX, _b("2B 40 60 00 00 00 00 00")) not in drive.sent
    assert "FR_calf" in runtime.command_holds()

    runtime, drive = _enabled(command_timeout_action="release")
    runtime.apply_command("FR_calf", MotorCommand(mode=ControlMode.POSITION, position=0.01))
    runtime.step_bus_once()
    drive.sent.clear()
    runtime._clock.t += 0.5
    runtime.step_bus_once()
    assert (TX, _b("2B 40 60 00 00 00 00 00")) in drive.sent
    assert runtime.snapshots()[5].state.requested_enable is False


# ----------------------------------------------------------------- disable, E-stop, release
def test_disable_sends_controlword_zero_and_reports_pending_until_confirmed():
    runtime, drive = _enabled()
    drive.sent.clear()
    runtime.disable_motor("FR_calf")
    assert drive.sent == [DISABLE_FRAME]
    assert runtime.release_status("FR_calf") == "pending"   # sent, not yet confirmed by 6041h
    assert runtime.snapshots()[5].state.requested_enable is False


def test_disable_under_fd_only_reports_blocked_by_policy():
    runtime, drive = _runtime(policy="FD_ONLY")
    runtime._armed.add(NODE)
    runtime.disable_motor("FR_calf")
    assert runtime.release_status("FR_calf") == "blocked_by_policy"
    assert all(data[0] == 0x40 for _, data in drive.sent)   # no download went out under FD_ONLY


def test_estop_quick_stops_every_enabled_motor_under_motion():
    runtime, drive = _enabled()
    drive.sent.clear()
    runtime.emergency_stop()
    assert drive.sent == [(TX, _b("2B 40 60 00 02 00 00 00"))]
    assert runtime.manager.estop_latched is True
    assert runtime.snapshots()[5].state.requested_enable is False


@pytest.mark.parametrize("policy", ["RX_ONLY", "FD_ONLY"])
def test_estop_only_latches_without_motion_policy(policy):
    runtime, drive = _runtime(policy=policy)
    runtime.manager.records[6].state.requested_enable = True
    runtime._armed.add(NODE)
    runtime.emergency_stop()
    assert drive.sent == []
    assert runtime.manager.estop_latched is True
    assert runtime.metrics().armed_ids == (NODE,)


def test_owed_0x00_after_feedback_lapses_is_sent_and_kept_until_the_statusword_confirms():
    runtime, drive = _enabled()
    runtime._clock.t += 1.0   # feedback lapses: snapshots() clears requested_enable, the drive may still be enabled
    assert runtime.snapshots()[5].state.requested_enable is False
    drive.sent.clear()
    runtime.step_bus_once()   # the stop loop reads 6041h (0x0027) and sends the owed 0x00
    assert drive.sent.count(DISABLE_FRAME) == 1
    assert runtime.metrics().armed_ids == (NODE,)
    runtime._clock.t += 0.2
    runtime.step_bus_once()   # 6041h reads 0x0040 now: confirmed, discarded, no second 0x00
    assert drive.sent.count(DISABLE_FRAME) == 1
    assert runtime.metrics().armed_ids == ()


def _enabled_quiet(**kwargs):
    """_enabled() with the feedback poll off, so the stop loop is the only SDO traffic left."""

    runtime, drive = _enabled(**kwargs)
    runtime.stop_safe_feedback_poll()
    return runtime, drive


# ----------------------------------------------------------------- stop frames: armed until the statusword confirms
def test_disable_stays_armed_until_the_statusword_confirms_off():
    runtime, drive = _enabled_quiet()
    drive.sent.clear()
    runtime.disable_motor("FR_calf")
    assert drive.sent == [DISABLE_FRAME]
    assert runtime.release_status("FR_calf") == "pending"
    assert runtime.metrics().armed_ids == (NODE,)
    runtime._clock.t += 0.2
    runtime.step_bus_once()   # 6041h reads 0x0040 (the 0x00 landed): confirmed, discarded
    assert runtime.metrics().armed_ids == ()
    assert runtime.release_status("FR_calf") == "sent"
    assert drive.sent == [DISABLE_FRAME, STATUSWORD_READ]


@pytest.mark.parametrize("statusword", [0x0040, 0x0021, 0x0000, 0x0008], ids=lambda word: f"0x{word:04X}")
def test_statusword_off_states_confirm_the_stop_and_discard_the_node(statusword):
    runtime, drive = _enabled_quiet()
    runtime.disable_motor("FR_calf")
    drive.objects[(NODE, 0x6041, 0)] = statusword
    runtime._clock.t += 0.2
    runtime.step_bus_once()
    assert runtime.metrics().armed_ids == ()


@pytest.mark.parametrize("statusword", [0x0027, 0x0023, 0x000F, 0x0007], ids=lambda word: f"0x{word:04X}")
def test_other_statusword_states_keep_the_node_armed_and_resend_0x00(statusword):
    runtime, drive = _enabled_quiet()
    runtime.disable_motor("FR_calf")
    drive.objects[(NODE, 0x6041, 0)] = statusword
    drive.sent.clear()
    runtime._clock.t += 0.2
    runtime.step_bus_once()
    assert drive.sent.count(DISABLE_FRAME) == 1
    assert runtime.metrics().armed_ids == (NODE,)


def test_vcan_send_without_reply_keeps_the_node_armed_and_resends_0x00():
    runtime, drive = _enabled_quiet()
    drive.silent.add(NODE)   # the frames are sent, but the drive never answers and never applies them
    drive.sent.clear()
    runtime.disable_motor("FR_calf")
    assert drive.sent == [DISABLE_FRAME]
    runtime._clock.t += 0.05
    runtime.step_bus_once()   # 0.05 s after the 0x00: no read and no re-send yet
    assert drive.sent.count(DISABLE_FRAME) == 1
    runtime._clock.t += 0.2
    runtime.step_bus_once()   # the 6041h read gets no reply: unconfirmed, so 0x00 goes out again
    assert drive.sent.count(DISABLE_FRAME) == 2
    assert runtime.metrics().armed_ids == (NODE,)
    runtime._clock.t += 0.2
    runtime.step_bus_once()
    assert drive.sent.count(DISABLE_FRAME) == 3
    assert runtime.metrics().armed_ids == (NODE,)


def test_estop_quick_stop_that_is_lost_is_sent_again():
    runtime, drive = _enabled_quiet()
    drive.lost_controlwords.append(0x02)   # on the bus, never applied, never answered
    drive.sent.clear()
    runtime.emergency_stop()
    assert drive.sent == [QUICK_STOP_FRAME]
    runtime._clock.t += 0.2
    runtime.step_bus_once()   # 6041h still reads 0x0027: 0x02 goes out again
    assert drive.sent.count(QUICK_STOP_FRAME) == 2
    assert drive.sent.count(DISABLE_FRAME) == 0
    assert runtime.metrics().armed_ids == (NODE,)


def test_estop_owes_0x00_only_after_the_grace_counted_from_the_first_0x02():
    runtime, drive = _enabled_quiet()
    runtime.emergency_stop()   # applied: 6041h reads 0x0007 (quick stop active)
    drive.sent.clear()
    runtime._clock.t += 0.2
    runtime.step_bus_once()   # quick stop seen, grace not over: only the read
    assert drive.sent == [STATUSWORD_READ]
    runtime._clock.t += 1.1
    runtime.step_bus_once()   # grace over: the owed 0x00 goes out
    assert drive.sent.count(DISABLE_FRAME) == 1
    assert runtime.metrics().armed_ids == (NODE,)
    runtime._clock.t += 0.2
    runtime.step_bus_once()   # 6041h reads 0x0040: confirmed, discarded
    assert drive.sent.count(DISABLE_FRAME) == 1
    assert runtime.metrics().armed_ids == ()


def test_estop_with_the_drive_switched_on_owes_0x00_after_the_grace():
    runtime, drive = _enabled_quiet()
    runtime.emergency_stop()
    drive.objects[(NODE, 0x6041, 0)] = 0x0023   # switched on: 0x02 may have no effect here (UNVERIFIED), so it is not re-sent
    drive.sent.clear()
    runtime._clock.t += 0.2
    runtime.step_bus_once()
    assert drive.sent.count(QUICK_STOP_FRAME) == 0
    assert drive.sent.count(DISABLE_FRAME) == 0
    runtime._clock.t += 1.1
    runtime.step_bus_once()
    assert drive.sent.count(DISABLE_FRAME) == 1


# ----------------------------------------------------------------- enable: 0x0F check, quick-stop start, velocity
def test_enable_refused_when_0x0F_does_not_reach_operation_enabled():
    runtime, drive = _runtime()
    runtime.start_safe_feedback_poll(rate_hz=5.0)
    runtime.step_bus_once()
    drive.refused_controlwords.append(0x0F)   # acknowledged, but the drive stays switched on
    drive.sent.clear()
    with pytest.raises(MotorRuntimeError, match="operation_enabled"):
        runtime.enable_motor("FR_calf")
    assert drive.sent[-1] == DISABLE_FRAME   # the 0x00 goes out and the node stays armed
    assert runtime.metrics().armed_ids == (NODE,)
    assert runtime.snapshots()[5].state.requested_enable is False


def test_enable_from_quick_stop_active_sends_0x00_and_waits_for_switch_on_disabled_before_0x06():
    runtime, drive = _runtime()
    drive.objects[(NODE, 0x6041, 0)] = 0x0007   # quick stop active
    runtime.start_safe_feedback_poll(rate_hz=5.0)
    runtime.step_bus_once()
    drive.sent.clear()
    runtime.enable_motor("FR_calf")
    writes = [data for _, data in drive.sent if data[0] != 0x40]   # SDO writes only, no reads
    assert writes == [DISABLE_FRAME[1]] + [_b(hex_text) for _, hex_text in ENABLE_SEQUENCE]
    assert runtime.snapshots()[5].state.requested_enable is True


def test_enable_from_quick_stop_is_refused_before_0x06_when_switch_on_disabled_is_not_reached():
    runtime, drive = _runtime()
    drive.objects[(NODE, 0x6041, 0)] = 0x0007
    runtime.start_safe_feedback_poll(rate_hz=5.0)
    runtime.step_bus_once()
    drive.lost_controlwords.append(0x00)   # the first 0x00 never reaches the drive
    drive.sent.clear()
    with pytest.raises(MotorRuntimeError, match="switch_on_disabled"):
        runtime.enable_motor("FR_calf")
    writes = [data for _, data in drive.sent if data[0] != 0x40]
    assert writes and all(data == DISABLE_FRAME[1] for data in writes)   # no 0x06, no 0x07, no 0x0F
    assert runtime.metrics().armed_ids == (NODE,)


def test_enable_refused_when_the_profile_velocity_is_above_max_velocity():
    runtime, drive = _runtime(profile_velocity_inc_s=30000)   # 30000 inc/s = 1.047 rad/s at 180000 inc per rev
    runtime.start_safe_feedback_poll(rate_hz=5.0)
    runtime.step_bus_once()
    drive.sent.clear()
    with pytest.raises(MotorRuntimeError, match="max_velocity"):
        runtime.enable_motor("FR_calf")
    assert drive.sent == []


# ----------------------------------------------------------------- discovery
def test_discovery_uploads_1000h_to_nodes_1_to_15_and_marks_the_answering_node():
    runtime, drive = _runtime(policy="FD_ONLY", nodes=(NODE,))
    drive.sent.clear()
    runtime._discovery_loop(0.0)
    assert sorted(arb for arb, _ in drive.sent) == [0x600 + n for n in range(1, 16)]
    assert all(data == _b("40 00 10 00 00 00 00 00") for _, data in drive.sent)
    assert NODE in runtime.manager.discovered_motors


def test_discovery_is_refused_under_rx_only():
    runtime, drive = _runtime(policy="RX_ONLY")
    runtime.set_bus_health(operstate="UP", bitrate=1_000_000, expected_bitrate=1_000_000, can_state="ERROR-ACTIVE",
                           listen_only=False)
    with pytest.raises(MotorRuntimeError, match="not transmit-ready"):
        runtime.start_motor_discovery()
    assert drive.sent == []


# ----------------------------------------------------------------- mock, multibus, selection, launch defaults
def test_mock_backend_enable_and_position_need_no_transport():
    clock = Clock()
    runtime = Cia402MotorRuntime(calibrated_configs(), backend="mock", clock=clock)
    runtime.start()
    runtime.mock_feedback_tick()
    runtime.enable_motor("FR_calf")
    runtime.apply_command("FR_calf", MotorCommand(mode=ControlMode.POSITION, position=0.01))
    assert runtime.transport is None
    assert runtime.snapshots()[5].state.requested_enable is True


def test_multibus_builds_one_cia402_runtime_per_bus():
    runtime = MultiBusMotorRuntime(
        default_motor_configs(), buses={"front": "can0", "rear": "can1"}, backend="socketcan", tx_policy="RX_ONLY",
        runtime_class=Cia402MotorRuntime, runtime_kwargs={"inc_per_output_rev": N})
    assert all(isinstance(bus, Cia402MotorRuntime) for bus in runtime.buses.values())
    assert {bus.tx_policy for bus in runtime.buses.values()} == {"RX_ONLY"}


def test_multibus_default_is_still_the_mit_runtime():
    runtime = MultiBusMotorRuntime(default_motor_configs(), buses={"front": "can0"}, backend="socketcan")
    assert all(isinstance(bus, MitMotorRuntime) for bus in runtime.buses.values())


def test_motor_protocol_selection_is_exact():
    assert motor_protocol_class("cia402") is Cia402MotorRuntime
    assert motor_protocol_class("mit") is MitMotorRuntime
    assert set(MOTOR_PROTOCOLS) == {"cia402", "mit"}
    for bad in ("CIA402", "", "mit ", "can"):
        with pytest.raises(ValueError):
            motor_protocol_class(bad)


def test_motor_protocol_default_is_cia402_in_node_and_launch_and_not_in_yaml():
    node = (ROOT / "can_control/ros2/motor_node.py").read_text(encoding="utf-8")
    launch = (ROOT / "ros2_ws/src/dexmart_bringup/launch/system.launch.py").read_text(encoding="utf-8")
    yaml_code = "\n".join(line.split("#", 1)[0] for line in
                          (ROOT / "ros2_ws/src/dexmart_bringup/config/system.yaml").read_text(encoding="utf-8").splitlines())
    assert 'declare_parameter("motor_protocol", "cia402")' in node
    assert 'DeclareLaunchArgument("motor_protocol", default_value="cia402"' in launch
    assert "motor_protocol" not in yaml_code
