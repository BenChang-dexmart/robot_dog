"""Several CAN buses, one safety model: a thin composite of ``MitMotorRuntime``.

Each bus keeps its own single-bus ``MitMotorRuntime`` (one SocketCAN owner,
its own scheduler, TX-policy fence, command/feedback timeouts and bus health).
This class only routes by bus and fans out the operations that must reach
every bus (E-stop, reset, shutdown). It adds no CAN frame of its own and does
not weaken any per-bus check.

Every sub-runtime keeps the full 12-slot registry. Slots that live on another
bus appear there as unassigned placeholders (``motor_id=None``), so a frame
with a foreign ID that shows up on the wrong bus is reported as a detected
unassigned motor instead of driving anything.

Motor IDs must stay globally unique across buses (checked at construction and
on every mapping change). The bus of an assigned slot comes from
``MotorConfig.bus``; nothing here infers or guesses which motor is on which bus.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import replace
import time
from typing import Iterable

from ..motor_manager import MotorManagerError, MotorRecord
from ..motor_model import MotorCommand, MotorConfig, MotorModelError, validate_motor_configs
from .cia402_runtime import Cia402MotorRuntime
from .motor_runtime import MitMotorRuntime, MotorRuntimeError, RuntimeMetrics

BUS_FAULT_POLICIES = ("isolate", "all_stop")
# motor_protocol (motor_node.py): the runtime class every bus is built from. MitMotorRuntime stays the class default.
MOTOR_PROTOCOLS = {"mit": MitMotorRuntime, "cia402": Cia402MotorRuntime}


def motor_protocol_class(name: str) -> type:
    if name not in MOTOR_PROTOCOLS:
        raise ValueError(f"motor_protocol must be one of {sorted(MOTOR_PROTOCOLS)}, not {name!r}")
    return MOTOR_PROTOCOLS[name]


class _ManagerView:
    """Read-mostly stand-in for ``runtime.manager`` used by the ROS node."""

    def __init__(self, owner: "MultiBusMotorRuntime") -> None:
        self._owner = owner

    @property
    def estop_latched(self) -> bool:
        return any(rt.manager.estop_latched for rt in self._owner.buses.values())

    @property
    def discovered_motors(self) -> dict:
        merged: dict = {}
        for runtime in self._owner.buses.values():
            merged.update(runtime.manager.discovered_motors)
        return merged

    @property
    def records(self) -> dict[int, MotorRecord]:
        return {record.config.slot_index: record for record in self._owner.snapshots()}

    def get_motor(self, slot_index: int) -> MotorRecord:
        try:
            return self.records[slot_index]
        except KeyError as exc:
            raise MotorManagerError(f"unknown slot_index {slot_index}") from exc


class MultiBusMotorRuntime:
    def __init__(
        self,
        configs: Iterable[MotorConfig],
        *,
        buses: Mapping[str, str],
        backend: str = "mock",
        control_rate_hz: float = 50.0,
        feedback_timeout_s: float = 0.35,
        command_timeout_s: float = 0.35,
        command_timeout_action: str = "hold",
        tx_policy: str | None = None,
        bus_fault_policy: str = "isolate",
        keepalive_hz: float = 5.0,
        max_position_step_rad: float = 0.1745,
        transport_factory: Callable[[str], object] | None = None,
        clock: Callable[[], float] = time.monotonic,
        runtime_class: type = MitMotorRuntime,
        runtime_kwargs: Mapping[str, object] | None = None,
    ) -> None:
        if not buses:
            raise MotorRuntimeError("at least one CAN bus must be configured")
        names = [str(name).strip() for name in buses]
        if any(not name for name in names) or len(set(names)) != len(names):
            raise MotorRuntimeError("bus names must be non-empty and unique")
        interfaces = [str(buses[name]).strip() for name in buses]
        if backend == "socketcan":
            if any(not iface for iface in interfaces):
                raise MotorRuntimeError("every bus needs an explicit CAN interface for SocketCAN")
            if len(set(interfaces)) != len(interfaces):
                raise MotorRuntimeError("two buses cannot share one CAN interface")
        if bus_fault_policy not in BUS_FAULT_POLICIES:
            raise MotorRuntimeError(f"bus_fault_policy must be one of {BUS_FAULT_POLICIES}")
        try:
            normalized = validate_motor_configs(configs)
        except MotorModelError as exc:
            raise MotorRuntimeError(str(exc)) from exc

        self.bus_fault_policy = bus_fault_policy
        self._interfaces = {name: str(buses[name]).strip() for name in names}
        default_bus = names[0]
        self._config_bus: dict[int, str | None] = {}
        self._owner: dict[int, str] = {}
        for config in normalized:
            self._config_bus[config.slot_index] = config.bus
            if config.bus is not None and config.bus not in self._interfaces:
                raise MotorRuntimeError(
                    f"slot {config.slot_index} ({config.joint_name}) names unknown bus {config.bus!r}; "
                    f"configured buses: {sorted(self._interfaces)}"
                )
            if config.motor_id is not None and config.bus is None and len(names) > 1:
                raise MotorRuntimeError(
                    f"slot {config.slot_index} ({config.joint_name}) has motor_id {config.motor_id} but no bus; "
                    f"set 'bus' to one of {sorted(self._interfaces)}"
                )
            self._owner[config.slot_index] = config.bus if config.bus is not None else default_bus

        self.buses: dict[str, MitMotorRuntime | Cia402MotorRuntime] = {}
        for name in names:
            per_bus = [
                config if self._owner[config.slot_index] == name
                else replace(config, motor_id=None, enabled_in_config=False, mapping_confirmed=False)
                for config in normalized
            ]
            self.buses[name] = runtime_class(
                per_bus,
                backend=backend,
                interface=self._interfaces[name],
                control_rate_hz=control_rate_hz,
                feedback_timeout_s=feedback_timeout_s,
                command_timeout_s=command_timeout_s,
                command_timeout_action=command_timeout_action,
                tx_policy=tx_policy,
                keepalive_hz=keepalive_hz,
                max_position_step_rad=max_position_step_rad,
                transport_factory=transport_factory,
                clock=clock,
                **dict(runtime_kwargs or {}),
            )
        for name, runtime in self.buses.items():
            runtime.on_bus_fault = lambda bus=name: self._on_bus_fault(bus)
        first = self.buses[default_bus]
        self.backend = first.backend
        self.tx_policy = first.tx_policy
        self.control_rate_hz = first.control_rate_hz
        self.feedback_timeout_s = first.feedback_timeout_s
        self.command_timeout_s = first.command_timeout_s
        self.command_timeout_action = first.command_timeout_action
        self.keepalive_hz = first.keepalive_hz
        self.max_position_step_rad = first.max_position_step_rad
        self.manager = _ManagerView(self)

    # ------------------------------------------------------------------ info
    @property
    def interface(self) -> str:
        return ",".join(f"{name}={iface}" for name, iface in self._interfaces.items())

    def bus_interface(self, bus: str) -> str:
        return self._interfaces[bus]

    def bus_of_slot(self, slot_index: int) -> str:
        try:
            return self._owner[slot_index]
        except KeyError as exc:
            raise MotorRuntimeError(f"unknown slot_index {slot_index}") from exc

    def _bus_has_motors(self, bus: str) -> bool:
        return any(
            record.config.motor_id is not None
            for slot, record in self.buses[bus].manager.records.items()
            if self._owner[slot] == bus
        )

    def _active_buses(self) -> list[str]:
        active = [name for name in self.buses if self._bus_has_motors(name)]
        return active or list(self.buses)

    def _resolve_bus(self, bus: str | None) -> str:
        if bus is None:
            if len(self.buses) == 1:
                return next(iter(self.buses))
            raise MotorRuntimeError("bus is required when several buses are configured")
        if bus not in self.buses:
            raise MotorRuntimeError(f"unknown bus {bus!r}")
        return bus

    def _bus_of_joint(self, joint_name: str) -> str:
        matches = [
            self._owner[slot]
            for slot, record in self.manager.records.items()
            if record.config.joint_name == joint_name and record.config.motor_id is not None
        ]
        if len(matches) == 1:
            return matches[0]
        unassigned = [
            slot for slot, record in self.manager.records.items()
            if record.config.joint_name == joint_name
        ]
        if len(unassigned) == 1:
            return self._owner[unassigned[0]]  # let the bus runtime raise its precise error
        raise MotorRuntimeError(f"unknown or ambiguous joint_name {joint_name!r}")

    # -------------------------------------------------------------- lifecycle
    def start(self) -> None:
        started: list[MitMotorRuntime] = []
        try:
            for runtime in self.buses.values():
                runtime.start()
                started.append(runtime)
        except Exception:
            # All-or-nothing: do not leave one bus live if another cannot open.
            for runtime in started:
                try:
                    runtime.shutdown(best_effort_disable=True)
                except Exception:
                    pass
            raise

    def shutdown(self, *, best_effort_disable: bool = True, join_timeout_s: float = 1.0) -> None:
        errors: list[str] = []
        for name, runtime in self.buses.items():
            try:
                runtime.shutdown(best_effort_disable=best_effort_disable, join_timeout_s=join_timeout_s)
            except Exception as exc:  # keep shutting the other buses down
                errors.append(f"{name}: {exc}")
        if errors:
            raise MotorRuntimeError("shutdown failed on " + "; ".join(errors))

    def set_bus_health(
        self,
        *,
        bus: str | None = None,
        operstate: str,
        bitrate: int | None,
        expected_bitrate: int,
        can_state: str | None,
        listen_only: bool | None,
        virtual: bool = False,
    ) -> bool:
        name = self._resolve_bus(bus)
        runtime = self.buses[name]
        was_healthy = runtime.bus_healthy
        ready = runtime.set_bus_health(
            operstate=operstate, bitrate=bitrate, expected_bitrate=expected_bitrate,
            can_state=can_state, listen_only=listen_only, virtual=virtual,
        )
        if (
            self.bus_fault_policy == "all_stop"
            and was_healthy
            and not runtime.bus_healthy
            and self._bus_has_motors(name)
        ):
            self.emergency_stop()
        return ready

    def _on_bus_fault(self, bus: str) -> None:
        """A bus's receive thread died (it already stopped its own motors); apply the fault policy."""

        if self.bus_fault_policy == "all_stop" and self._bus_has_motors(bus):
            self.emergency_stop()

    def mock_feedback_tick(self, *, now: float | None = None) -> None:
        for runtime in self.buses.values():
            runtime.mock_feedback_tick(now=now)

    # ------------------------------------------------------------ per-joint ops
    def apply_command(self, joint_name: str, command: MotorCommand) -> None:
        self.buses[self._bus_of_joint(joint_name)].apply_command(joint_name, command)

    def enable_motor(self, joint_name: str) -> None:
        self.buses[self._bus_of_joint(joint_name)].enable_motor(joint_name)

    def disable_motor(self, joint_name: str) -> None:
        self.buses[self._bus_of_joint(joint_name)].disable_motor(joint_name)

    _RELEASE_RANK = ("sent", "unconfirmed", "mock", "pending", "bus_not_ready", "blocked_by_policy")

    def release_status(self, joint_name: str | None = None) -> str:
        """Worst release outcome over the joint's bus (or every bus when no joint is given, E-stop reaches all of them)."""

        names = [self._bus_of_joint(joint_name)] if joint_name else list(self.buses)
        return max((self.buses[n].release_status(joint_name) for n in names), key=self._RELEASE_RANK.index, default="sent")

    # ---------------------------------------------------------------- fan-out
    def emergency_stop(self) -> None:
        """Latch the E-stop on every bus even if one bus raises."""

        errors: list[str] = []
        for name, runtime in self.buses.items():
            try:
                runtime.emergency_stop()
            except Exception as exc:
                errors.append(f"{name}: {exc}")
        if errors:
            raise MotorRuntimeError("E-stop error on " + "; ".join(errors))

    def reset_estop(self) -> None:
        errors: list[str] = []
        for name, runtime in self.buses.items():
            try:
                runtime.reset_estop()
            except Exception as exc:
                errors.append(f"{name}: {exc}")
        if errors:
            raise MotorRuntimeError("E-stop reset error on " + "; ".join(errors))

    def start_motor_discovery(self, *, response_window_s: float = 0.08) -> None:
        """FD-only scan on every bus, all-or-nothing (a bus that cannot scan cancels the rest)."""

        started: list[MitMotorRuntime] = []
        try:
            for runtime in self.buses.values():
                runtime.start_motor_discovery(response_window_s=response_window_s)
                started.append(runtime)
        except Exception as exc:
            for runtime in started:
                runtime.stop_motor_discovery()
            raise MotorRuntimeError(f"discovery not started on all buses: {exc}") from exc

    def start_safe_feedback_poll(self, *, rate_hz: float = 5.0) -> None:
        started: list[MitMotorRuntime] = []
        try:
            for runtime in self.buses.values():
                if not self._bus_has_motors_for(runtime) and not runtime.manager.discovered_motors:
                    continue  # nothing known on this bus to poll
                runtime.start_safe_feedback_poll(rate_hz=rate_hz)
                started.append(runtime)
        except Exception as exc:
            for runtime in started:
                runtime.stop_safe_feedback_poll()
            raise MotorRuntimeError(f"safe polling not started on all buses: {exc}") from exc
        if not started:
            raise MotorRuntimeError("discover or configure supported motor IDs before safe polling")

    def _bus_has_motors_for(self, runtime: MitMotorRuntime) -> bool:
        name = next(n for n, rt in self.buses.items() if rt is runtime)
        return self._bus_has_motors(name)

    def stop_safe_feedback_poll(self) -> None:
        for runtime in self.buses.values():
            runtime.stop_safe_feedback_poll()

    def configure_motor_mapping(self, slot_index: int, motor_id: int, joint_name: str,
                                *, mapping_confirmed: bool | None = None) -> None:
        """Change a slot's ID/name on its own bus; the bus itself is never changed here."""

        bus = self.bus_of_slot(slot_index)
        if motor_id != 0 and self._config_bus[slot_index] is None and len(self.buses) > 1:
            raise MotorRuntimeError(
                f"slot {slot_index} has no bus in the motor config; set 'bus' before assigning an ID"
            )
        # Global uniqueness (each bus only sees its own real motors).
        proposed = []
        for record in self.manager.records.values():
            config = record.config
            if config.slot_index == slot_index:
                config = replace(config, motor_id=None if motor_id == 0 else motor_id, joint_name=joint_name)
            proposed.append(config)
        try:
            validate_motor_configs(proposed)
        except MotorModelError as exc:
            raise MotorRuntimeError(str(exc)) from exc
        self.buses[bus].configure_motor_mapping(
            slot_index, motor_id, joint_name, mapping_confirmed=mapping_confirmed
        )
        for name, runtime in self.buses.items():
            if name != bus:  # keep placeholder names in step so joint lookups stay unambiguous
                record = runtime.manager.records[slot_index]
                record.config = replace(record.config, joint_name=joint_name)

    # ------------------------------------------------------------- read models
    def snapshots(self) -> tuple[MotorRecord, ...]:
        per_bus = {name: {r.config.slot_index: r for r in rt.snapshots()} for name, rt in self.buses.items()}
        return tuple(per_bus[self._owner[slot]][slot] for slot in sorted(self._owner))

    def joint_feedback(self) -> tuple[tuple[str, float, float, float], ...]:
        values: list[tuple[str, float, float, float]] = []
        for runtime in self.buses.values():
            values.extend(runtime.joint_feedback())
        return tuple(values)

    def command_holds(self) -> dict[str, float]:
        holds: dict[str, float] = {}
        for runtime in self.buses.values():
            holds.update(runtime.command_holds())
        return holds

    def bus_metrics(self) -> dict[str, RuntimeMetrics]:
        return {name: runtime.metrics() for name, runtime in self.buses.items()}

    def metrics(self) -> RuntimeMetrics:
        per_bus = self.bus_metrics()
        considered = [per_bus[name] for name in self._active_buses()]
        states = {m.bus_state for m in considered}
        if len(states) == 1:
            bus_state = next(iter(states))
        else:
            bus_state = "MIXED " + ",".join(
                f"{name}={per_bus[name].bus_state}" for name in self._active_buses()
            )
        return RuntimeMetrics(
            backend=self.backend,
            tx_policy=self.tx_policy,
            transmit_ready=all(m.transmit_ready for m in considered),
            bus_state=bus_state,
            rx_rate_hz=sum(m.rx_rate_hz for m in per_bus.values()),
            tx_rate_hz=sum(m.tx_rate_hz for m in per_bus.values()),
            rx_total=sum(m.rx_total for m in per_bus.values()),
            tx_total=sum(m.tx_total for m in per_bus.values()),
            malformed_rx=sum(m.malformed_rx for m in per_bus.values()),
            unknown_rx=sum(m.unknown_rx for m in per_bus.values()),
            transport_errors=sum(m.transport_errors for m in per_bus.values()),
            scheduler_running=all(m.scheduler_running for m in considered),
            scheduler_faults=sum(m.scheduler_faults for m in per_bus.values()),
            fd_pending_ids=tuple(sorted({i for m in per_bus.values() for i in m.fd_pending_ids})),
            armed_ids=tuple(sorted({i for m in per_bus.values() for i in m.armed_ids})),
        )


def parse_bus_spec(spec: str) -> dict[str, str]:
    """Parse ``"front=can0,rear=can1"`` into an ordered ``{name: interface}`` mapping.

    A bare name (``"front,rear"``) gives an empty interface, which only the mock
    backend accepts.
    """

    result: dict[str, str] = {}
    for part in (item.strip() for item in spec.split(",")):
        if not part:
            continue
        name, _sep, interface = part.partition("=")
        name, interface = name.strip(), interface.strip()
        if not name:
            raise ValueError(f"bad bus entry {part!r}; expected name=interface")
        if name in result:
            raise ValueError(f"duplicate bus name {name!r}")
        result[name] = interface
    return result


__all__ = ["BUS_FAULT_POLICIES", "MOTOR_PROTOCOLS", "MultiBusMotorRuntime", "motor_protocol_class", "parse_bus_spec"]
