"""Offline tests for the multi-bus motor runtime (fake transports, simulated clock).

Mock/offline only: no SocketCAN, no hardware. The bus names, interface names
and which joint sits on which bus are test fixtures, not hardware facts.
"""

from __future__ import annotations

from dataclasses import replace
import types

import pytest

from can_control.motor_model import (
    ControlMode,
    MotorCommand,
    MotorConfig,
    MotorModelError,
    default_motor_configs,
    load_motor_configs,
)
from can_control.ros2.motor_runtime import MotorRuntimeError
from can_control.ros2.multibus_runtime import MultiBusMotorRuntime, parse_bus_spec
from test_tx_policy_fence import VIRTUAL_UP

FD = bytes.fromhex("FF FF FF FF FF FF FF FD")
ENTER = bytes.fromhex("FF FF FF FF FF FF FF FC")


def _frame(motor_id: int):
    return types.SimpleNamespace(
        arbitration_id=0x10 + motor_id, data=bytes([motor_id, 0x80, 0x00, 0x7F, 0xF7, 0xFF, 0x00, 0x00]),
        is_extended_id=False, is_remote_frame=False, is_error_frame=False, is_fd=False,
    )


class FakeTransport:
    def __init__(self) -> None:
        self.sent: list[tuple[int, bytes]] = []

    def send(self, arbitration_id: int, payload: bytes) -> None:
        self.sent.append((arbitration_id, bytes(payload)))

    def close(self) -> None:
        pass


def _config(slot: int, joint: str, motor_id: int, bus: str | None) -> MotorConfig:
    return MotorConfig(
        slot_index=slot, joint_name=joint, motor_id=motor_id, min_position=-1.0, max_position=0.3,
        max_velocity=1.0, max_torque=3.0, max_kp=20.0, max_kd=2.0, enabled_in_config=True,
        mapping_confirmed=True, mit_p_max=3.2, mit_v_max=65.0, mit_t_max=60.0, bus=bus,
    )


def _configs(bus_front: str | None = "front", bus_rear: str | None = "rear") -> list[MotorConfig]:
    by_slot = {6: _config(6, "FR_calf", 6, bus_front), 3: _config(3, "RR_calf", 3, bus_rear)}
    return [by_slot.get(c.slot_index, c) for c in default_motor_configs()]


class World:
    def __init__(self, **kwargs) -> None:
        self.t = 100.0
        self.rt = MultiBusMotorRuntime(
            _configs(), buses={"front": "can0", "rear": "can1"}, backend="socketcan", tx_policy="MOTION",
            clock=lambda: self.t, **kwargs,
        )
        self.bus = {}
        for name, runtime in self.rt.buses.items():
            self.bus[name] = FakeTransport()
            runtime._transport = self.bus[name]
            runtime._transmit_ready = True
            runtime._fd_ready = True
            runtime._bus_healthy = True
        self.feed()
        self.rt.enable_motor("FR_calf")
        self.rt.enable_motor("RR_calf")
        for transport in self.bus.values():
            transport.sent.clear()

    def feed(self) -> None:
        self.rt.buses["front"].receive_frame(_frame(6), received_at=self.t)
        self.rt.buses["rear"].receive_frame(_frame(3), received_at=self.t)

    def command(self, position: float = 0.1) -> MotorCommand:
        return MotorCommand(mode=ControlMode.POSITION, position=position, velocity=0.0, kp=10.0, kd=1.0,
                            torque_ff=0.0)

    def step(self, dt: float = 0.02, *, feedback: bool = True) -> None:
        self.t += dt
        if feedback:
            self.feed()
        for runtime in self.rt.buses.values():
            runtime.step_scheduler_once(now=self.t)

    def requested(self, joint: str) -> bool:
        return next(r for r in self.rt.snapshots() if r.config.joint_name == joint).state.requested_enable

    def ids(self, bus: str) -> set[int]:
        return {arb for arb, _ in self.bus[bus].sent}


# ---------------------------------------------------------------- configuration
def test_parse_bus_spec():
    assert parse_bus_spec("front=can0, rear=can1") == {"front": "can0", "rear": "can1"}
    assert parse_bus_spec("") == {}
    assert parse_bus_spec("front,rear") == {"front": "", "rear": ""}  # mock-only: no interfaces
    with pytest.raises(ValueError):
        parse_bus_spec("=can0")
    with pytest.raises(ValueError):
        parse_bus_spec("a=can0,a=can1")


def test_config_bus_field_round_trips_and_old_files_still_load(tmp_path):
    import json
    entries = [{k: v for k, v in c.__dict__.items() if k not in ("bus",)} for c in _configs()]
    path = tmp_path / "motors.json"
    path.write_text(json.dumps(entries))
    assert all(c.bus is None for c in load_motor_configs(path))
    assert _config(1, "x", 1, "front").bus == "front"
    with pytest.raises(MotorModelError):
        _config(1, "x", 1, "  ")


def test_assigned_motor_needs_a_bus_when_several_buses_are_configured():
    with pytest.raises(MotorRuntimeError, match="no bus"):
        MultiBusMotorRuntime(_configs(bus_front=None), buses={"front": "can0", "rear": "can1"}, backend="mock")
    # single bus: the bus can be omitted
    rt = MultiBusMotorRuntime(_configs(None, None), buses={"only": "can0"}, backend="mock")
    assert {rt.bus_of_slot(3), rt.bus_of_slot(6)} == {"only"}


def test_unknown_bus_duplicate_interface_and_duplicate_id_are_rejected():
    with pytest.raises(MotorRuntimeError, match="unknown bus"):
        MultiBusMotorRuntime(_configs(bus_front="nope"), buses={"front": "can0", "rear": "can1"}, backend="mock")
    with pytest.raises(MotorRuntimeError, match="share one CAN interface"):
        MultiBusMotorRuntime(_configs(), buses={"front": "can0", "rear": "can0"}, backend="socketcan")
    dup = [replace(c, motor_id=6) if c.slot_index == 3 else c for c in _configs()]
    with pytest.raises(MotorRuntimeError, match="more than one slot"):
        MultiBusMotorRuntime(dup, buses={"front": "can0", "rear": "can1"}, backend="mock")


# ---------------------------------------------------------------------- routing
def test_commands_go_only_to_their_own_bus():
    world = World()
    world.rt.apply_command("RR_calf", world.command())
    for _ in range(5):
        world.step()
    assert 0x03 in world.ids("rear")
    assert world.ids("front") == set()  # FR_calf has no command staged; nothing on the front bus
    world.rt.apply_command("FR_calf", world.command())
    world.bus["rear"].sent.clear()
    for _ in range(5):
        world.step()
    assert 0x06 in world.ids("front")
    assert 0x06 not in world.ids("rear")


def test_foreign_id_on_the_wrong_bus_never_drives_the_owner_record():
    world = World()
    # Motor 6 (front) shows up on the rear bus: reported as detected/unassigned there.
    world.rt.buses["rear"].receive_frame(_frame(6), received_at=world.t)
    assert 6 in world.rt.manager.discovered_motors
    front_record = next(r for r in world.rt.snapshots() if r.config.joint_name == "FR_calf")
    assert front_record.state.online  # its own bus keeps feeding it
    rear_view = world.rt.buses["rear"].manager.get_motor_by_id(6)
    assert rear_view is None  # rear has no assigned record for ID 6


def test_snapshots_cover_twelve_slots_once_with_owner_records():
    world = World()
    snaps = world.rt.snapshots()
    assert [r.config.slot_index for r in snaps] == list(range(1, 13))
    assert next(r for r in snaps if r.config.slot_index == 6).config.bus == "front"
    assert {name for name, _ in world.rt.joint_feedback()[:0]} == set()
    assert {n for n, *_ in world.rt.joint_feedback()} == {"FR_calf", "RR_calf"}


# ----------------------------------------------------------------- timeouts
def test_command_timeout_disables_only_the_stale_motor():
    world = World(command_timeout_action="release")
    world.rt.apply_command("FR_calf", world.command())
    world.rt.apply_command("RR_calf", world.command())
    for i in range(30):  # 0.6 s; refresh only the rear command
        world.step()
        if i % 2 == 0:
            world.rt.apply_command("RR_calf", world.command())
    assert not world.requested("FR_calf")
    assert world.requested("RR_calf")
    assert world.bus["front"].sent[-1][1] == FD
    assert world.bus["rear"].sent[-1][1] != FD


def test_command_timeout_holds_only_the_stale_motor_on_its_own_bus():
    world = World()
    world.rt.apply_command("FR_calf", world.command())
    world.rt.apply_command("RR_calf", world.command())
    for i in range(30):  # 0.6 s; refresh only the front command
        world.step()
        if i % 2 == 0:
            world.rt.apply_command("FR_calf", world.command())
    assert world.requested("FR_calf")
    assert world.requested("RR_calf")
    assert world.bus["rear"].sent[-1][1] != FD          # held, not released
    assert world.bus["front"].sent[-1][1] != FD
    assert set(world.rt.command_holds()) == {"RR_calf"}


def test_command_timeout_action_reaches_every_bus_runtime():
    assert {r.command_timeout_action for r in World().rt.buses.values()} == {"hold"}
    release = World(command_timeout_action="release")
    assert {r.command_timeout_action for r in release.rt.buses.values()} == {"release"}
    assert release.rt.command_timeout_action == "release"


# -------------------------------------------------------------------- E-stop
def test_estop_reaches_every_bus_and_blocks_commands():
    world = World()
    world.rt.apply_command("FR_calf", world.command())
    world.rt.apply_command("RR_calf", world.command())
    world.rt.emergency_stop()
    assert world.rt.manager.estop_latched
    assert all(rt.manager.estop_latched for rt in world.rt.buses.values())
    assert world.bus["front"].sent[-1] == (0x06, FD)
    assert world.bus["rear"].sent[-1] == (0x03, FD)
    for joint in ("FR_calf", "RR_calf"):
        assert not world.requested(joint)
    with pytest.raises(MotorRuntimeError):
        world.rt.enable_motor("FR_calf")
    world.rt.reset_estop()
    assert not world.rt.manager.estop_latched


def test_estop_continues_on_other_buses_when_one_bus_fails():
    world = World()

    def boom():
        raise MotorRuntimeError("front exploded")

    world.rt.buses["front"].emergency_stop = boom
    with pytest.raises(MotorRuntimeError, match="front"):
        world.rt.emergency_stop()
    assert world.rt.buses["rear"].manager.estop_latched
    assert world.bus["rear"].sent[-1] == (0x03, FD)


# ----------------------------------------------------------------- bus health
BAD = dict(operstate="DOWN", bitrate=None, expected_bitrate=1_000_000, can_state="BUS-OFF", listen_only=False)
GOOD = dict(operstate="UP", bitrate=1_000_000, expected_bitrate=1_000_000, can_state="ERROR-ACTIVE",
            listen_only=False)


def test_isolate_policy_stops_only_the_failed_bus():
    world = World(bus_fault_policy="isolate")
    world.rt.apply_command("FR_calf", world.command())
    world.rt.apply_command("RR_calf", world.command())
    world.rt.set_bus_health(bus="front", **BAD)
    assert not world.requested("FR_calf")
    assert world.requested("RR_calf")
    assert not world.rt.manager.estop_latched
    assert not world.rt.metrics().transmit_ready  # aggregate is not ready while a bus is down


def test_all_stop_policy_latches_the_estop_everywhere():
    world = World(bus_fault_policy="all_stop")
    world.rt.apply_command("FR_calf", world.command())
    world.rt.apply_command("RR_calf", world.command())
    world.rt.set_bus_health(bus="front", **BAD)
    assert world.rt.manager.estop_latched
    assert not world.requested("RR_calf")
    assert world.bus["rear"].sent[-1] == (0x03, FD)


def test_healthy_report_keeps_running_and_bus_is_required_with_several_buses():
    world = World()
    world.rt.apply_command("RR_calf", world.command())
    assert world.rt.set_bus_health(bus="rear", **GOOD)
    assert world.requested("RR_calf")
    with pytest.raises(MotorRuntimeError, match="bus is required"):
        world.rt.set_bus_health(**GOOD)
    with pytest.raises(MotorRuntimeError, match="unknown bus"):
        world.rt.set_bus_health(bus="side", **GOOD)


# ---------------------------------------------------------------- mapping
def test_mapping_changes_stay_globally_unique_and_need_a_bus():
    world = World()
    world.rt.disable_motor("RR_calf")
    world.rt.disable_motor("FR_calf")
    with pytest.raises(MotorRuntimeError, match="more than one slot"):
        world.rt.configure_motor_mapping(3, 6, "RR_calf")  # ID 6 already lives on the front bus
    with pytest.raises(MotorRuntimeError, match="no bus"):
        world.rt.configure_motor_mapping(1, 1, "RR_hip")  # slot 1 has no bus in this config
    world.rt.configure_motor_mapping(3, 3, "RR_knee")  # rename within its own bus
    assert world.rt.bus_of_slot(3) == "rear"
    assert next(r for r in world.rt.snapshots() if r.config.slot_index == 3).config.joint_name == "RR_knee"
    assert world.rt.buses["front"].manager.records[3].config.joint_name == "RR_knee"  # placeholder in step
    with pytest.raises(MotorRuntimeError, match="mapping_confirmed"):   # set_mapping never confirms (2026-10-05)
        world.rt.enable_motor("RR_knee")  # lookups by the new name still route to the rear bus (its manager answers)
    world.rt.configure_motor_mapping(3, 3, "RR_knee", mapping_confirmed=True)   # only an explicit caller confirms
    world.rt.enable_motor("RR_knee")


# -------------------------------------------------------------- discovery/poll
def test_discovery_is_all_or_nothing_across_buses():
    world = World()
    world.rt.disable_motor("FR_calf")
    world.rt.disable_motor("RR_calf")
    for runtime in world.rt.buses.values():
        runtime._running.set()
    world.rt.buses["rear"]._transmit_ready = False  # rear bus not ready
    with pytest.raises(MotorRuntimeError, match="not started on all buses"):
        world.rt.start_motor_discovery(response_window_s=0.001)
    front_thread = world.rt.buses["front"]._discovery_thread
    if front_thread is not None:
        front_thread.join(timeout=2.0)
    # Only FD frames may ever have been sent by discovery.
    assert all(payload == FD for _, payload in world.bus["front"].sent)
    for runtime in world.rt.buses.values():
        runtime._running.clear()


# ---------------------------------------------------------------- aggregation
def test_metrics_aggregate_across_buses():
    world = World()
    world.rt.apply_command("FR_calf", world.command())
    world.rt.apply_command("RR_calf", world.command())
    for _ in range(3):
        world.step()
    per_bus = world.rt.bus_metrics()
    total = world.rt.metrics()
    assert total.tx_total == sum(m.tx_total for m in per_bus.values()) > 0
    assert total.rx_total == sum(m.rx_total for m in per_bus.values())
    assert world.rt.interface == "front=can0,rear=can1"


def test_single_bus_composite_behaves_like_one_runtime():
    rt = MultiBusMotorRuntime(_configs(None, None), buses={"only": "can0"}, backend="mock", clock=lambda: 1.0)
    rt.mock_feedback_tick(now=1.0)
    # The mock fixture is re-addressed to every assigned slot, so both configured joints get feedback.
    assert {n for n, *_ in rt.joint_feedback()} == {"FR_calf", "RR_calf"}
    assert rt.set_bus_health(operstate="UP", bitrate=1_000_000, expected_bitrate=1_000_000,
                             can_state="ERROR-ACTIVE", listen_only=False) in (True, False)


def test_release_status_unconfirmed_bus_outranks_a_sent_bus():
    """vcan bus with a sent-but-unconfirmed FD is reported as 'unconfirmed'; the other bus stays 'sent'."""
    world = World()
    world.rt.buses["front"].set_bus_health(**VIRTUAL_UP)
    world.rt.disable_motor("FR_calf")
    assert world.rt.release_status("FR_calf") == "unconfirmed"
    assert world.rt.release_status("RR_calf") == "sent"
    assert world.rt.release_status() == "unconfirmed"


def test_release_status_of_one_joint_is_not_the_worst_of_its_bus():
    """Review 2026-10-13: with a joint name, the owning bus must answer for that joint only."""
    t = 100.0
    rt = MultiBusMotorRuntime(_configs(bus_front="front", bus_rear="front"), buses={"front": "can0", "rear": "can1"},
                              backend="socketcan", tx_policy="MOTION", clock=lambda: t)
    bus = rt.buses["front"]
    bus._transport = FakeTransport()
    bus._transmit_ready = True
    bus._fd_ready = True
    bus._bus_healthy = True
    bus.set_bus_health(**VIRTUAL_UP)
    bus.receive_frame(_frame(6), received_at=t)
    rt.enable_motor("FR_calf")   # armed: a virtual-bus release is then pending until feedback confirms it
    rt.disable_motor("FR_calf")
    assert rt.release_status("FR_calf") == "unconfirmed"
    assert rt.release_status("RR_calf") == "sent"
