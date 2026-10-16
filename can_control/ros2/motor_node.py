"""ROS 2 PJI106 driver: Raw MIT, one SocketCAN owner, 12-slot safety model."""

from __future__ import annotations

import math
import os
from pathlib import Path
import signal
import threading
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from dexmart_msgs.msg import MotorCommand as MotorCommandMsg
from dexmart_msgs.msg import MotorCommandArray, MotorStatus, MotorStatusArray
from dexmart_msgs.srv import (
    DiscoverMotors,
    SetEStop,
    SetMotorCommand,
    SetMotorEnable,
    SetMotorMapping,
    SetSafePoll,
)

from ..fence_stamp import stamp_status
from ..interface_status import CLIError, InterfaceStatus, inspect_interface, interface_exists
from ..mit_codec import MITCodecError
from ..motor_model import (
    ControlMode,
    ERROR_DISPLAY_NAMES,
    MotorCommand,
    MotorConfig,
    load_motor_configs,
    save_motor_configs,
)
from .cia402_runtime import Cia402MotorRuntime
from .motor_runtime import MitMotorRuntime, MotorRuntimeError
from .multibus_runtime import BUS_FAULT_POLICIES, MultiBusMotorRuntime, motor_protocol_class, parse_bus_spec


MODE_TO_WIRE = {
    ControlMode.DISABLED: MotorCommandMsg.DISABLED,
    ControlMode.POSITION: MotorCommandMsg.POSITION,
    ControlMode.VELOCITY: MotorCommandMsg.VELOCITY,
    ControlMode.RAW_MIT: MotorCommandMsg.RAW_MIT,
}
WIRE_TO_MODE = {value: key for key, value in MODE_TO_WIRE.items()}


def default_motor_config_path() -> Path:
    override = os.environ.get("DEXMART_MOTOR_CONFIG")
    if override:
        return Path(override).expanduser()
    try:
        return Path(get_package_share_directory("can_control")) / "config" / "motors.json"
    except Exception:
        return Path(__file__).resolve().parents[2] / "config" / "motors.json"


class MotorDriverNode(Node):
    """Motor ROS boundary. Default backend is mock and real TX is opt-in."""

    def __init__(self) -> None:
        super().__init__("dexmart_motor_driver")
        self.declare_parameter("backend", "mock")
        self.declare_parameter("motor_can_interface", "")
        # Several motor buses: "front=can0,rear=can1" (bus names match "bus" in the joint config).
        self.declare_parameter("motor_can_interfaces", "")
        self.declare_parameter("bus_fault_policy", "isolate")
        self.declare_parameter("motor_can_bitrate", 1_000_000)
        self.declare_parameter("motor_tx_policy", "RX_ONLY")
        self.declare_parameter("control_rate_hz", 50.0)
        self.declare_parameter("feedback_timeout_sec", 0.35)
        self.declare_parameter("command_timeout_sec", 0.35)
        # "hold": a stale POSITION/RAW_MIT command holds the last position with torque; "release": FD (old behaviour).
        self.declare_parameter("command_timeout_action", "hold")
        self.declare_parameter("joint_config_path", str(default_motor_config_path()))
        self.declare_parameter("publish_rate_hz", 50.0)
        self.declare_parameter("diagnostic_rate_hz", 1.0)
        # FC re-send rate for an enabled motor with no staged command (0 disables); see
        # MitMotorRuntime._keepalive_locked. Only the MOTION policy can send it.
        self.declare_parameter("enable_keepalive_hz", 5.0)
        # Largest move of one staged POSITION/RAW_MIT target (MitMotorRuntime._check_position_step_locked);
        # 10 deg covers the GUI ramp and a reply stall. Bench value, UNVERIFIED on the robot.
        self.declare_parameter("max_position_step_rad", 0.1745)
        # motor_protocol: cia402 (CiA402 Profile Position over SDO, the default) or mit (Raw MIT). Set by the launch
        # argument; system.yaml does not repeat it, because node-scoped YAML values override launch arguments.
        self.declare_parameter("motor_protocol", "cia402")
        # CiA402 only. UNVERIFIED on the robot: inc per output rev is a desk eyeball (2026-10-16), not a measurement.
        self.declare_parameter("cia402_inc_per_output_rev", 180000.0)
        self.declare_parameter("cia402_sdo_timeout_sec", 0.05)
        self.declare_parameter("cia402_profile_velocity_inc_s", 1000)
        self.declare_parameter("cia402_profile_accel_inc_s2", 2000)

        backend = str(self.get_parameter("backend").value).strip().lower()
        interface = str(self.get_parameter("motor_can_interface").value).strip()
        bitrate = int(self.get_parameter("motor_can_bitrate").value)
        tx_policy = str(self.get_parameter("motor_tx_policy").value)   # exact: no case or whitespace folding
        rate = float(self.get_parameter("control_rate_hz").value)
        feedback_timeout = float(self.get_parameter("feedback_timeout_sec").value)
        command_timeout = float(self.get_parameter("command_timeout_sec").value)
        command_timeout_action = str(self.get_parameter("command_timeout_action").value)   # exact match, like tx_policy
        config_path = Path(str(self.get_parameter("joint_config_path").value)).expanduser()
        publish_rate = float(self.get_parameter("publish_rate_hz").value)
        diagnostic_rate = float(self.get_parameter("diagnostic_rate_hz").value)
        keepalive_hz = float(self.get_parameter("enable_keepalive_hz").value)
        max_step = float(self.get_parameter("max_position_step_rad").value)
        protocol = str(self.get_parameter("motor_protocol").value)   # exact match, like tx_policy
        protocol_class = motor_protocol_class(protocol)   # ValueError for any other value
        if protocol == "cia402":
            runtime_kwargs = {
                "inc_per_output_rev": float(self.get_parameter("cia402_inc_per_output_rev").value),
                "sdo_timeout_s": float(self.get_parameter("cia402_sdo_timeout_sec").value),
                "profile_velocity_inc_s": int(self.get_parameter("cia402_profile_velocity_inc_s").value),
                "profile_accel_inc_s2": int(self.get_parameter("cia402_profile_accel_inc_s2").value),
            }
        else:
            runtime_kwargs = {}
        if bitrate <= 0:
            raise ValueError("motor_can_bitrate must be positive")
        if not math.isfinite(publish_rate) or publish_rate <= 0:
            raise ValueError("publish_rate_hz must be finite and positive")
        if not math.isfinite(diagnostic_rate) or diagnostic_rate <= 0:
            raise ValueError("diagnostic_rate_hz must be finite and positive")
        if not math.isfinite(keepalive_hz) or not 0 <= keepalive_hz <= 10:
            raise ValueError("enable_keepalive_hz must be in [0, 10]")

        buses = parse_bus_spec(str(self.get_parameter("motor_can_interfaces").value))
        bus_fault_policy = str(self.get_parameter("bus_fault_policy").value).strip().lower()
        if buses and interface:
            raise ValueError("set either motor_can_interface or motor_can_interfaces, not both")
        if bus_fault_policy not in BUS_FAULT_POLICIES:
            raise ValueError(f"bus_fault_policy must be one of {BUS_FAULT_POLICIES}")
        if command_timeout_action not in {"hold", "release"}:
            raise ValueError("command_timeout_action must be 'hold' or 'release'")
        # Every parameter is read exactly once, here. A later `ros2 param set` would be silently ignored,
        # and a runtime change of motor_tx_policy must never look as if it took effect, so freeze them.
        for name in (
            "backend", "motor_can_interface", "motor_can_interfaces", "bus_fault_policy", "motor_can_bitrate",
            "motor_tx_policy", "control_rate_hz", "feedback_timeout_sec", "command_timeout_sec",
            "command_timeout_action",
            "joint_config_path", "publish_rate_hz", "diagnostic_rate_hz", "enable_keepalive_hz",
            "max_position_step_rad", "motor_protocol", "cia402_inc_per_output_rev", "cia402_sdo_timeout_sec",
            "cia402_profile_velocity_inc_s", "cia402_profile_accel_inc_s2",
        ):
            current = self.get_parameter(name)
            self.set_descriptor(name, ParameterDescriptor(type=current.type_.value, read_only=True))

        self.configs = load_motor_configs(config_path)
        self.configs_path = config_path
        self.backend = backend
        self._motor_protocol = protocol   # cia402 or mit; _release_message and _set_enable word their replies by it
        self.buses = buses
        self.interface = ",".join(f"{n}={i}" for n, i in buses.items()) if buses else interface
        self.bitrate = bitrate
        self._io_lock = threading.RLock()
        self._last_interface_status: InterfaceStatus | None = None
        self._bus_status: dict[str, InterfaceStatus] = {}
        self._interface_error = ""
        self._bus_health_notes: dict[str, str] = {}
        self._command_rejections = 0
        self._holding: dict[str, float] = {}   # joint -> monotonic time its command hold started (logging only)
        self._mock_phase = 0
        self._shutdown_called = False
        self._connected = False   # True once runtime.start() has opened the bus(es); see _try_connect

        self.runtime: MitMotorRuntime | Cia402MotorRuntime | MultiBusMotorRuntime
        if buses:
            self.runtime = MultiBusMotorRuntime(
                self.configs,
                buses=buses,
                backend=backend,
                control_rate_hz=rate,
                feedback_timeout_s=feedback_timeout,
                command_timeout_s=command_timeout,
                command_timeout_action=command_timeout_action,
                tx_policy=tx_policy,
                bus_fault_policy=bus_fault_policy,
                keepalive_hz=keepalive_hz,
                max_position_step_rad=max_step,
                runtime_class=protocol_class,
                runtime_kwargs=runtime_kwargs,
            )
        else:
            self.runtime = protocol_class(
                self.configs,
                backend=backend,
                interface=interface,
                control_rate_hz=rate,
                feedback_timeout_s=feedback_timeout,
                command_timeout_s=command_timeout,
                command_timeout_action=command_timeout_action,
                tx_policy=tx_policy,
                keepalive_hz=keepalive_hz,
                max_position_step_rad=max_step,
                **runtime_kwargs,
            )
        if backend == "socketcan":
            if not interface and not buses:
                raise ValueError("motor_can_interface must be explicitly configured for socketcan backend")
            # The PreToolUse guard checks the stamp only for launches Claude types; the driver checks it too so a
            # launch from any terminal cannot put changed TX-path code on a real bus without the fence tests.
            stamp_ok, stamp_detail = stamp_status()
            if not stamp_ok:
                raise MotorRuntimeError(
                    f"socketcan backend refused: {stamp_detail}. Run "
                    "`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_tx_policy_fence.py -q` first.")
            self._try_connect()
            if self._connected:
                self._refresh_interface_status()
        elif backend == "mock":
            self.runtime.start()
        else:
            raise ValueError("backend parameter must be 'mock' or 'socketcan'")

        self.joint_state_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.motor_status_pub = self.create_publisher(MotorStatusArray, "/motor_status", 10)
        self.diagnostics_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.create_subscription(MotorCommandArray, "/motor_commands", self._command_array, 10)
        self.enable_service = self.create_service(SetMotorEnable, "/motor/enable", self._set_enable)
        self.command_service = self.create_service(SetMotorCommand, "/motor/set_command", self._set_command)
        self.estop_service = self.create_service(SetEStop, "/motor/e_stop", self._set_estop)
        self.discovery_service = self.create_service(
            DiscoverMotors, "/motor/discover", self._discover_motors
        )
        self.safe_poll_service = self.create_service(
            SetSafePoll, "/motor/safe_feedback_poll", self._set_safe_poll
        )
        self.mapping_service = self.create_service(
            SetMotorMapping, "/motor/set_mapping", self._set_mapping
        )

        self._publish_timer = self.create_timer(1.0 / publish_rate, self._publish_state)
        self._diagnostic_timer = self.create_timer(1.0 / diagnostic_rate, self._publish_diagnostics)
        self._mock_timer = None
        if backend == "mock":
            self._mock_timer = self.create_timer(0.02, self._mock_tick)
        elif backend == "socketcan":
            self._health_timer = self.create_timer(0.5, self._refresh_interface_status)
        self.get_logger().info(
            f"Motor driver ready: backend={backend}, interface={self.interface or 'none'}, "
            f"slots={len(self.configs)}, control_rate={rate:g} Hz"
        )

    def _note_bus_health(self, key: str, message: str, *, level: str = "warning") -> bool:
        """Log a bus-health message only when it changes for ``key``; returns True when it was logged.

        The interface poll runs every 0.5 s and mostly finds the same thing; one line per change gives
        the operator the ERROR-ACTIVE/ERROR-PASSIVE timeline without 100+ identical warnings a minute.
        """

        if self._bus_health_notes.get(key) == message:
            return False
        self._bus_health_notes[key] = message
        # Two call sites on purpose: rclpy refuses a severity change at one call site.
        if level == "info":
            self.get_logger().info(message)
        else:
            self.get_logger().warning(message)
        return True

    def _report_bus_health(self, key: str, status: InterfaceStatus, *, healthy: bool, ready: bool) -> None:
        if status.virtual:
            link = f"{status.channel} virtual CAN (no controller state), link={status.operstate}"
        else:
            link = (f"{status.channel} state={status.can_state}, link={status.operstate}, "
                    f"bitrate={status.bitrate}, listen_only={status.listen_only}")
        if not healthy:
            self._note_bus_health(key, f"Motor CAN bus {key} unhealthy: {link}; motor TX interlocked")
        else:
            tx = f"TX authorized ({self.runtime.tx_policy})" if ready else f"TX locked by {self.runtime.tx_policy} policy"
            self._note_bus_health(key, f"Motor CAN bus {key} healthy: {link}; {tx}", level="info")

    def _refresh_multibus_status(self) -> None:
        """Read-only check of every motor bus; each bus is health-gated on its own."""

        runtime = self.runtime
        assert isinstance(runtime, MultiBusMotorRuntime)
        statuses: dict[str, InterfaceStatus] = {}
        errors: list[str] = []
        for bus, interface in self.buses.items():
            try:
                status = inspect_interface(interface)
            except (CLIError, OSError) as exc:
                errors.append(f"{bus}({interface}): {exc}")
                runtime.set_bus_health(
                    bus=bus, operstate="DOWN", bitrate=None, expected_bitrate=self.bitrate,
                    can_state="UNKNOWN", listen_only=None,
                )
                continue
            statuses[bus] = status
            ready = runtime.set_bus_health(
                bus=bus,
                operstate=status.operstate,
                bitrate=status.bitrate,
                expected_bitrate=self.bitrate,
                can_state=status.can_state,
                listen_only=status.listen_only,
                virtual=status.virtual,
            )
            self._report_bus_health(bus, status, healthy=runtime.buses[bus].bus_healthy, ready=ready)
        with self._io_lock:
            self._bus_status = statuses
            self._last_interface_status = None if errors else self._aggregate_status(statuses)
            self._interface_error = "; ".join(errors)
        if errors:
            self.get_logger().warning("Read-only CAN interface diagnostic failed: " + "; ".join(errors))

    def _aggregate_status(self, statuses: dict[str, InterfaceStatus]) -> InterfaceStatus:
        """One summary for the single-bus fields of /motor_status (per-bus detail is in /diagnostics)."""

        items = list(statuses.values())

        def common(values: list):
            unique = set(values)
            return next(iter(unique)) if len(unique) == 1 else None

        def total(name: str) -> int | None:
            values = [getattr(s, name) for s in items]
            return None if any(v is None for v in values) else sum(values)

        operstates = [s.operstate for s in items]
        bitrate: int | None = common([s.bitrate for s in items])
        listen_only: bool | None = common([s.listen_only for s in items])
        can_state: str | None = common([s.can_state for s in items])
        return InterfaceStatus(
            channel=self.interface,
            operstate="UP" if all(o.upper() == "UP" for o in operstates)
            else next(o for o in operstates if o.upper() != "UP"),
            bitrate=bitrate,
            listen_only=listen_only,
            can_state=can_state or "MIXED",
            rx_packets=total("rx_packets"), tx_packets=total("tx_packets"),
            rx_errors=total("rx_errors"), tx_errors=total("tx_errors"),
            rx_dropped=total("rx_dropped"), tx_dropped=total("tx_dropped"),
            bus_error_count=total("bus_error_count"),
            error_passive_count=total("error_passive_count"), bus_off_count=total("bus_off_count"),
            restarts=total("restarts"),
        )

    def _try_connect(self) -> None:
        """Start the runtime once every configured CAN interface exists; until then nothing is opened or sent."""

        names = list(self.buses.values()) if self.buses else [self.interface]
        missing = [name for name in names if not interface_exists(name)]
        if missing:
            message = f"waiting for CAN interface {', '.join(missing)}"
            with self._io_lock:
                self._interface_error = message
            self._note_bus_health("waiting", message)   # one warning, not one per 0.5 s tick
            return
        self.runtime.start()   # an error here propagates: a partly opened multi-bus runtime is not retried
        self._connected = True
        with self._io_lock:
            self._interface_error = ""
        self.get_logger().info(f"Motor CAN interface {', '.join(names)} present: connected")

    def _refresh_interface_status(self) -> None:
        if not self._connected:
            self._try_connect()
            if not self._connected:
                return
        if self.buses:
            self._refresh_multibus_status()
            return
        try:
            status = inspect_interface(self.interface)
        except (CLIError, OSError) as exc:
            with self._io_lock:
                self._last_interface_status = None
                self._interface_error = str(exc)
            self.runtime.set_bus_health(
                operstate="DOWN", bitrate=None, expected_bitrate=self.bitrate,
                can_state="UNKNOWN", listen_only=None,
            )
            self.get_logger().warning(f"Read-only CAN interface diagnostic failed: {exc}")
            return
        with self._io_lock:
            self._last_interface_status = status
            self._interface_error = ""
        ready = self.runtime.set_bus_health(
            operstate=status.operstate,
            bitrate=status.bitrate,
            expected_bitrate=self.bitrate,
            can_state=status.can_state,
            listen_only=status.listen_only,
            virtual=status.virtual,
        )
        self._report_bus_health(self.interface, status, healthy=self.runtime.bus_healthy, ready=ready)

    def _mock_tick(self) -> None:
        self._mock_phase += 1
        self.runtime.mock_feedback_tick()

    def _waiting_for_bus(self) -> bool:
        """True while a SocketCAN driver waits for its interface: a Disable is not handed to the runtime,
        otherwise it would owe an FD that is sent the moment the bus appears (connecting sends no frame)."""

        return self.backend == "socketcan" and not self._connected

    def _waiting_release_message(self, head: str) -> str:
        return (f"{head}; CAN interface not up yet ({self.interface}): nothing sent, no FD is owed. "
                "Nothing could have been enabled while waiting.")

    def _command_array(self, message: MotorCommandArray) -> None:
        for command_msg in message.commands:
            try:
                command = self._from_message(command_msg)
                if command.mode is ControlMode.DISABLED and self._waiting_for_bus():
                    self._command_rejections += 1   # counted, not sent (see _waiting_release_message)
                    continue
                self.runtime.apply_command(command_msg.joint_name, command)
            except (MotorRuntimeError, ValueError, TypeError) as exc:
                self._command_rejections += 1
                self.get_logger().warning(f"Rejected /motor_commands entry: {exc}", throttle_duration_sec=1.0)

    def _set_command(self, request: SetMotorCommand.Request, response: SetMotorCommand.Response):
        try:
            command = self._from_message(request.command)
            if command.mode is ControlMode.DISABLED and self._waiting_for_bus():
                response.success = True
                response.message = self._waiting_release_message("Disable")
                return response
            self.runtime.apply_command(request.command.joint_name, command)
            response.success = True
            response.message = "Command validated and staged for the cyclic scheduler."
        except (MotorRuntimeError, ValueError, TypeError) as exc:
            self._command_rejections += 1
            response.success = False
            response.message = str(exc)
        return response

    @staticmethod
    def _from_message(message: MotorCommandMsg) -> MotorCommand:
        try:
            mode = WIRE_TO_MODE[message.mode]
        except KeyError as exc:
            raise ValueError(f"unsupported motor mode value {message.mode}") from exc
        values = (message.position, message.velocity, message.kp, message.kd, message.torque_ff)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("motor command contains NaN or infinity")
        return MotorCommand(
            mode=mode,
            position=message.position,
            velocity=message.velocity,
            kp=message.kp,
            kd=message.kd,
            torque_ff=message.torque_ff,
        )

    def _release_message(self, status: str, head: str) -> str:
        text = {
            "mock": "mock backend, no physical CAN frame was sent.",
            "sent": "FD (Exit Motor Mode) sent.",
            "unconfirmed": "FD (Exit Motor Mode) sent on the virtual bus; not yet confirmed by feedback "
                           "(re-sent at 10 Hz).",
            "pending": "FD 未送出 (send failed, retried at 10 Hz until it goes out); watch /diagnostics fd_pending_ids.",
            "bus_not_ready": "FD 未送出: CAN bus is not transmit-ready; FD goes out once the bus is UP and no longer bus-off "
                             "(/diagnostics armed_ids lists IDs still owing FD). Use the physical E-stop if hardware must stop.",
            "blocked_by_policy": "FD 未送出: RX_ONLY policy blocked all CAN TX. Use the physical E-stop if hardware must stop.",
        }
        if self._motor_protocol == "cia402":   # CiA402 sends controlword 0x00/0x02 over SDO, never FD; mock keeps the MIT text
            text.update({
                # no stop owed: release_status is "sent" only with no armed node (_armed), which is empty after a 6041h OFF
                # or when this node never enabled the drive; a 0x00 may not have gone out in this call
                "sent": "no stop owed by this node: 6041h confirmed the drive off, or this node never enabled it.",
                "unconfirmed": "controlword 0x00/0x02 sent on the virtual bus; not yet confirmed by 6041h (re-sent every 0.1 s).",
                "pending": "stop owed: controlword 0x00/0x02 queued and re-sent every 0.1 s until 6041h confirms the drive off "
                           "(a failed send is retried, not reported here); watch /diagnostics armed_ids.",
                "bus_not_ready": "Disable not sent: CAN bus is not transmit-ready; it goes out once the bus is ready. "
                                 "Use the physical E-stop if hardware must stop.",
                "blocked_by_policy": "Disable not sent: the TX policy blocked it. Use the physical E-stop if hardware must stop.",
            })
        return f"{head}; {text[status]}"

    def _set_enable(self, request: SetMotorEnable.Request, response: SetMotorEnable.Response):
        try:
            if request.enable:
                self.runtime.enable_motor(request.joint_name)
                if self._motor_protocol != "cia402":
                    response.message = "Enable requested; actual servo state is not reported by MIT feedback."
                elif self.backend == "socketcan":   # _enable_sequence_locked reads 6041h after 0x0F; mock sends nothing
                    response.message = "Enable done; 6041h reports operation enabled."
                else:
                    response.message = "Enable requested."
            elif self._waiting_for_bus():
                response.message = self._waiting_release_message("Disable")
            else:
                self.runtime.disable_motor(request.joint_name)
                response.message = self._release_message(self.runtime.release_status(request.joint_name), "Disable")
            response.success = True
        except (MotorRuntimeError, ValueError) as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _set_estop(self, request: SetEStop.Request, response: SetEStop.Response):
        try:
            if request.stop:
                self.runtime.emergency_stop()
                response.message = self._release_message(self.runtime.release_status(), "Software E-stop latched, targets cleared")
            else:
                self.runtime.reset_estop()
                response.message = "Software E-stop reset; motors remain disabled."
            response.success = True
        except MotorRuntimeError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _discover_motors(self, _request: DiscoverMotors.Request,
                         response: DiscoverMotors.Response):
        try:
            self.runtime.start_motor_discovery()
            response.success = True
            response.message = (
                "MOCK backend: no CAN frame was sent; discovery is a SocketCAN-only FD scan." if self.backend == "mock"
                else "FD-only discovery started for IDs 0x01-0x0F; no Enable, Zero or MIT motion is sent."
            )
        except MotorRuntimeError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _set_safe_poll(self, request: SetSafePoll.Request,
                       response: SetSafePoll.Response):
        try:
            if request.enable:
                self.runtime.start_safe_feedback_poll(rate_hz=5.0)
                response.message = (
                    "MOCK backend: no CAN frame was sent; safe polling is a SocketCAN-only FD poll." if self.backend == "mock"
                    else "Safe disabled polling active at 5 Hz per known motor; FD only."
                )
            else:
                self.runtime.stop_safe_feedback_poll()
                response.message = "Safe disabled polling stopped."
            response.success = True
        except MotorRuntimeError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _set_mapping(self, request: SetMotorMapping.Request,
                     response: SetMotorMapping.Response):
        if not 1 <= request.slot_index <= 12:
            response.success = False
            response.message = "slot_index must be in [1, 12]"
            return response
        try:
            old = self.runtime.manager.get_motor(request.slot_index).config
            self.runtime.configure_motor_mapping(
                request.slot_index,
                int(request.motor_id),
                request.joint_name,
            )
            try:
                save_motor_configs(
                    self.configs_path,
                    [record.config for record in self.runtime.snapshots()],
                )
            except OSError:
                self.runtime.configure_motor_mapping(
                    request.slot_index,
                    0 if old.motor_id is None else old.motor_id,
                    old.joint_name,
                    mapping_confirmed=old.mapping_confirmed,
                )
                raise
            response.success = True
            response.message = (
                "Local joint_name/motor_id mapping saved with mapping_confirmed=false (Enable stays refused until the operator "
                "confirms the wiring in motors.json); no drive ID or EEPROM parameter was written."
            )
        except (MotorRuntimeError, OSError, ValueError) as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _log_command_holds(self) -> None:
        """WARN once when a joint starts holding on a stale command, INFO once when it leaves the hold."""

        holds = self.runtime.command_holds()
        if not holds and not self._holding:
            return
        now = time.monotonic()
        records = {r.config.joint_name: r for r in self.runtime.snapshots()}
        for joint, since in holds.items():
            if joint in self._holding:
                continue
            self._holding[joint] = now
            position = records[joint].command.position if joint in records else None
            p_text = "unknown" if position is None else f"{position:.4f} rad"
            self.get_logger().warning(
                f"command stale: {joint} holding position at p={p_text} "
                f"(no command for {since + self.runtime.command_timeout_s:.2f} s)")
        for joint in sorted(set(self._holding) - set(holds)):
            started = self._holding.pop(joint)
            record = records.get(joint)
            if record is not None and not record.state.requested_enable:
                self.get_logger().info(f"{joint} left hold: disabled after {now - started:.2f} s")
            else:
                self.get_logger().info(f"command resumed for {joint} after {now - started:.2f} s")

    def _publish_state(self) -> None:
        try:
            self._log_command_holds()
        except Exception as exc:   # a logging fault must not end the publish timer (rclpy.spin would stop)
            self.get_logger().error(f"command hold logging failed: {exc}", throttle_duration_sec=1.0)
        now = self.get_clock().now().to_msg()
        snapshots = self.runtime.snapshots()
        metrics = self.runtime.metrics()
        status_array = MotorStatusArray()
        status_array.header.stamp = now
        status_array.backend = "MOCK" if self.backend == "mock" else "SOCKETCAN"
        status_array.bus_interface = self.interface
        status_array.tx_policy = self.runtime.tx_policy
        status_array.bus_state = metrics.bus_state
        status_array.interface_operstate = "MOCK" if self.backend == "mock" else "UNKNOWN"
        # Report the observed Linux link bitrate in REAL CAN mode. Keep the
        # configured value only for the clearly labelled mock backend.
        status_array.bitrate = self.bitrate if self.backend == "mock" else 0
        status_array.interface_rx_packets = 0
        status_array.interface_tx_packets = 0
        status_array.bus_error_count = 0
        status_array.tx_authorized = metrics.transmit_ready
        status_array.estop_latched = self.runtime.manager.estop_latched
        status_array.scheduler_running = metrics.scheduler_running
        status_array.configured_count = sum(1 for r in snapshots if r.config.motor_id is not None)
        status_array.rx_rate_hz = metrics.rx_rate_hz
        status_array.tx_rate_hz = metrics.tx_rate_hz
        status_array.rx_total = metrics.rx_total
        status_array.tx_total = metrics.tx_total
        status_array.rx_errors = 0
        status_array.tx_errors = 0
        status_array.rx_dropped = 0
        status_array.tx_dropped = 0
        with self._io_lock:
            interface_status = self._last_interface_status
        if interface_status is not None:
            status_array.interface_operstate = interface_status.operstate
            status_array.bitrate = interface_status.bitrate or 0
            status_array.interface_rx_packets = interface_status.rx_packets or 0
            status_array.interface_tx_packets = interface_status.tx_packets or 0
            status_array.bus_error_count = interface_status.bus_error_count or 0
            status_array.rx_errors = interface_status.rx_errors or 0
            status_array.tx_errors = interface_status.tx_errors or 0
            status_array.rx_dropped = interface_status.rx_dropped or 0
            status_array.tx_dropped = interface_status.tx_dropped or 0
        slot_statuses = [self._motor_status(record) for record in snapshots]
        assigned_ids = {r.config.motor_id for r in snapshots if r.config.motor_id is not None}
        discovered_statuses = [
            self._detected_status(motor_id, state)
            for motor_id, state in sorted(self.runtime.manager.discovered_motors.items())
            if motor_id not in assigned_ids
        ]
        all_statuses = slot_statuses + discovered_statuses
        status_array.online_count = sum(1 for item in all_statuses if item.online)
        status_array.fault_count = sum(1 for item in all_statuses if item.fault_latched)
        status_array.motors = all_statuses

        joint_state = JointState()
        joint_state.header.stamp = now
        # Publish only feedback that actually exists in the selected backend.
        # In MOCK, the golden fixture, re-addressed to each assigned slot, flows through
        # the same MIT decoder; unassigned/offline slots remain visible in MotorStatus,
        # but are never represented by fabricated zero-position feedback. A cycle
        # with no fresh joint publishes nothing rather than an empty message.
        for name, position, velocity, effort in self.runtime.joint_feedback():
            joint_state.name.append(name)
            joint_state.position.append(position)
            joint_state.velocity.append(velocity)
            joint_state.effort.append(effort)
        if joint_state.name:
            joint_state.header.stamp = self._feedback_stamp(joint_state.name, snapshots)
            self.joint_state_pub.publish(joint_state)
        self.motor_status_pub.publish(status_array)

    def _feedback_stamp(self, names, snapshots):
        """ROS time at which the newest published feedback frame was received (DRT2-12), not the publish time.

        The runtime keeps receive times on time.monotonic (its default clock); the age of the newest frame is
        subtracted from the ROS clock, the same clock the IMU node stamps its frames with on receive. Joints in
        one message can be up to feedback_timeout_sec older than the stamp.
        """

        times = [r.state.last_feedback_time for r in snapshots
                 if r.config.joint_name in names and r.state.last_feedback_time is not None]
        now = self.get_clock().now()
        if not times:
            return now.to_msg()
        newest = max(times)
        cached = getattr(self, "_stamp_cache", None)
        if cached is not None and cached[0] == newest:
            return cached[1]   # the same frame keeps exactly the same stamp (a fresh conversion jitters by µs)
        age = min(max(0.0, time.monotonic() - newest), self.runtime.feedback_timeout_s)
        stamp = (now - Duration(nanoseconds=int(age * 1e9))).to_msg()
        self._stamp_cache = (newest, stamp)
        return stamp

    def _motor_status(self, record) -> MotorStatus:
        config, state, command = record.config, record.state, record.command
        result = MotorStatus()
        result.slot_index = config.slot_index
        result.joint_name = config.joint_name
        result.motor_id = config.motor_id or 0
        result.assigned = config.motor_id is not None
        result.enabled_in_config = config.enabled_in_config
        limit_fields = ("min_position", "max_position", "max_velocity", "max_torque", "max_kp", "max_kd")
        result.safety_limits_configured = all(getattr(config, name) is not None for name in limit_fields)
        for name in limit_fields:
            setattr(result, name, 0.0 if getattr(config, name) is None else getattr(config, name))
        # Everything the operator sees is in joint coordinates (identity until the
        # frame is configured); the limits are stored raw and shown converted.
        joint_limits = config.joint_position_limits()
        if joint_limits is not None:
            result.min_position, result.max_position = joint_limits
        result.feedback_valid = bool(
            state.position_rad is not None
            and state.velocity_rad_s is not None
            and state.torque_nm is not None
            and state.last_feedback_time is not None
        )
        age = 0.0 if state.last_feedback_time is None else max(0.0, time.monotonic() - state.last_feedback_time)
        result.feedback_age_sec = age
        result.position_delta_rad = 0.0 if state.position_delta_rad is None else config.signed(state.position_delta_rad)
        result.feedback_stale = result.feedback_valid and age > self.runtime.feedback_timeout_s
        result.online = bool(state.online and not result.feedback_stale)
        if self.backend == "mock" and not result.assigned:
            result.state = "MOCK / UNASSIGNED"
        elif config.motor_id is None:
            result.state = "UNASSIGNED / NOT PRESENT"
        elif not result.online:
            result.state = "OFFLINE"
        elif state.fault_latched or state.error_code != 0:
            result.state = "FAULT"
        elif not config.mapping_confirmed:
            result.state = "ONLINE / MAPPING UNCONFIRMED"
        else:
            result.state = "ONLINE"
        result.position_rad = 0.0 if state.position_rad is None else config.joint_position(state.position_rad)
        result.velocity_rad_s = 0.0 if state.velocity_rad_s is None else config.signed(state.velocity_rad_s)
        result.torque_nm = 0.0 if state.torque_nm is None else config.signed(state.torque_nm)
        result.mos_temp_raw = 0 if state.mos_temp_raw is None else state.mos_temp_raw
        result.motor_temp_raw = 0 if state.motor_temp_raw is None else state.motor_temp_raw
        result.error_code = state.error_code
        result.error_text = ERROR_DISPLAY_NAMES.get(state.error_code, "Unknown")
        result.fault_latched = state.fault_latched
        result.requested_enable = state.requested_enable
        result.actual_enable_known = False
        result.actual_enabled = False
        result.mode = MODE_TO_WIRE[command.mode]
        result.target_position = 0.0 if command.position is None else config.joint_position(command.position)
        result.target_velocity = config.signed(command.velocity)
        result.target_kp = command.kp
        result.target_kd = command.kd
        result.target_torque_ff = config.signed(command.torque_ff)
        # Unset frame: direction 0 / zero_offset 0.0 and frame_active False (the values above are raw p).
        result.frame_active = config.frame_active
        result.direction = 0 if config.direction is None else config.direction
        result.zero_offset = 0.0 if config.zero_offset is None else config.zero_offset
        result.mapping_confirmed = config.mapping_confirmed
        return result

    def _detected_status(self, motor_id: int, state) -> MotorStatus:
        result = MotorStatus()
        result.slot_index = 0
        result.joint_name = "Detected motor"
        result.motor_id = motor_id
        result.assigned = False
        result.enabled_in_config = False
        age = 0.0 if state.last_feedback_time is None else max(0.0, time.monotonic() - state.last_feedback_time)
        result.feedback_age_sec = age
        result.feedback_valid = state.last_feedback_time is not None and state.position_rad is not None
        result.feedback_stale = result.feedback_valid and age > self.runtime.feedback_timeout_s
        result.online = bool(state.online and not result.feedback_stale)
        result.state = "DETECTED / UNASSIGNED" if result.online else "OFFLINE / UNASSIGNED"
        result.position_rad = 0.0 if state.position_rad is None else state.position_rad
        result.position_delta_rad = 0.0 if state.position_delta_rad is None else state.position_delta_rad
        result.velocity_rad_s = 0.0 if state.velocity_rad_s is None else state.velocity_rad_s
        result.torque_nm = 0.0 if state.torque_nm is None else state.torque_nm
        result.mos_temp_raw = 0 if state.mos_temp_raw is None else state.mos_temp_raw
        result.motor_temp_raw = 0 if state.motor_temp_raw is None else state.motor_temp_raw
        result.error_code = state.error_code
        result.error_text = ERROR_DISPLAY_NAMES.get(state.error_code, "Unknown")
        result.fault_latched = state.fault_latched
        result.requested_enable = False
        result.actual_enable_known = False
        result.actual_enabled = False
        result.mode = MotorCommandMsg.DISABLED
        return result

    def _publish_diagnostics(self) -> None:
        metrics = self.runtime.metrics()
        with self._io_lock:
            interface_status = self._last_interface_status
            interface_error = self._interface_error
        status = DiagnosticStatus()
        status.name = "dexmart/motor_can"
        status.hardware_id = self.interface or "mock"
        configured = sum(1 for r in self.runtime.snapshots() if r.config.motor_id is not None)
        online = sum(1 for r in self.runtime.snapshots() if r.state.online)
        faults = sum(1 for r in self.runtime.snapshots() if r.state.fault_latched)
        if faults:
            status.level = DiagnosticStatus.ERROR
            status.message = f"{faults} motor fault(s) latched"
        elif self.backend == "mock":
            status.level = DiagnosticStatus.OK
            status.message = "MOCK backend; no physical CAN access"
        elif "RX ERROR" in metrics.bus_state:
            # A receive thread died: its motors were disabled and TX is interlocked until restart.
            status.level = DiagnosticStatus.ERROR
            status.message = f"CAN receive failed ({metrics.bus_state}); motors disabled, restart the node"
        elif self._interface_error or metrics.bus_state not in {"ERROR-ACTIVE", "VIRTUAL"}:
            status.level = DiagnosticStatus.WARN
            status.message = self._interface_error or (
                f"CAN state {metrics.bus_state}; MIT/FC interlocked (FD release still sent in ERROR-WARNING/PASSIVE; "
                "not when bus-off, stopped, down, listen-only or bitrate mismatch)")
        else:
            status.level = DiagnosticStatus.OK
            status.message = "SocketCAN motor RX active; motion remains explicitly gated"
        status.values = [
            KeyValue(key="backend", value=metrics.backend),
            KeyValue(key="tx_policy", value=metrics.tx_policy),
            KeyValue(key="tx_authorized", value=str(metrics.transmit_ready).lower()),
            KeyValue(key="interface", value=self.interface or "unconfigured"),
            KeyValue(key="interface_operstate", value=(
                "MOCK" if self.backend == "mock"
                else "UNKNOWN" if interface_status is None else interface_status.operstate
            )),
            KeyValue(key="can_state", value=metrics.bus_state),
            KeyValue(key="bitrate", value=str(
                self.bitrate if self.backend == "mock" else
                ("unknown" if interface_status is None or interface_status.bitrate is None
                 else interface_status.bitrate)
            )),
            KeyValue(key="expected_bitrate", value=str(self.bitrate)),
            KeyValue(key="control_rate_hz", value=f"{self.runtime.control_rate_hz:g}"),
            KeyValue(key="rx_rate_hz", value=f"{metrics.rx_rate_hz:.3f}"),
            KeyValue(key="tx_rate_hz", value=f"{metrics.tx_rate_hz:.3f}"),
            KeyValue(key="rx_total", value=str(metrics.rx_total)),
            KeyValue(key="tx_total", value=str(metrics.tx_total)),
            KeyValue(key="malformed_rx", value=str(metrics.malformed_rx)),
            KeyValue(key="unknown_rx", value=str(metrics.unknown_rx)),
            KeyValue(key="transport_errors", value=str(metrics.transport_errors)),
            KeyValue(key="configured_motors", value=str(configured)),
            KeyValue(key="online_motors", value=str(online)),
            KeyValue(key="faulted_motors", value=str(faults)),
            KeyValue(key="estop_latched", value=str(self.runtime.manager.estop_latched).lower()),
            KeyValue(key="scheduler_running", value=str(metrics.scheduler_running).lower()),
            KeyValue(key="scheduler_faults", value=str(metrics.scheduler_faults)),
            KeyValue(key="fd_pending_ids", value=",".join(f"{i:#04x}" for i in metrics.fd_pending_ids) or "none"),
            KeyValue(key="armed_ids", value=",".join(f"{i:#04x}" for i in metrics.armed_ids) or "none"),
            KeyValue(key="transmit_ready", value=str(metrics.transmit_ready).lower()),
            KeyValue(key="enable_keepalive_hz", value=f"{self.runtime.keepalive_hz:g}"),
            KeyValue(key="max_position_step_rad", value=f"{self.runtime.max_position_step_rad:g}"),
            KeyValue(key="command_hold_joints", value=",".join(sorted(self.runtime.command_holds()))),
            KeyValue(key="rejected_commands", value=str(self._command_rejections)),
        ]
        if interface_status is not None:
            for key, value in (
                ("interface_rx_packets", interface_status.rx_packets),
                ("interface_tx_packets", interface_status.tx_packets),
                ("interface_rx_errors", interface_status.rx_errors),
                ("interface_tx_errors", interface_status.tx_errors),
                ("interface_rx_dropped", interface_status.rx_dropped),
                ("interface_tx_dropped", interface_status.tx_dropped),
                ("bus_error_count", interface_status.bus_error_count),
                ("error_passive_count", interface_status.error_passive_count),
                ("bus_off_count", interface_status.bus_off_count),
                ("restarts", interface_status.restarts),
            ):
                status.values.append(KeyValue(key=key, value="unknown" if value is None else str(value)))
        if interface_error:
            status.values.append(KeyValue(key="interface_diagnostic", value=interface_error))
        multibus = self.runtime
        if isinstance(multibus, MultiBusMotorRuntime):
            with self._io_lock:
                per_bus_status = dict(self._bus_status)
            for bus, bus_metrics in multibus.bus_metrics().items():
                bus_link = per_bus_status.get(bus)
                for key, value in (
                    ("interface", self.buses[bus] or "unconfigured"),
                    ("can_state", bus_metrics.bus_state),
                    ("operstate", "unknown" if bus_link is None else bus_link.operstate),
                    ("bitrate", "unknown" if bus_link is None or bus_link.bitrate is None else bus_link.bitrate),
                    ("error_passive_count", "unknown" if bus_link is None or bus_link.error_passive_count is None
                     else bus_link.error_passive_count),
                    ("tx_authorized", str(bus_metrics.transmit_ready).lower()),
                    ("rx_rate_hz", f"{bus_metrics.rx_rate_hz:.3f}"),
                    ("tx_rate_hz", f"{bus_metrics.tx_rate_hz:.3f}"),
                    ("transport_errors", bus_metrics.transport_errors),
                ):
                    status.values.append(KeyValue(key=f"bus.{bus}.{key}", value=str(value)))
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [status]
        self.diagnostics_pub.publish(array)

    def destroy_node(self):
        if not getattr(self, "_shutdown_called", False):
            self._shutdown_called = True
            # REAL backend does best-effort FD disable at process shutdown.
            # runtime is absent if __init__ failed before creating it.
            if getattr(self, "runtime", None) is not None:
                self.runtime.shutdown(best_effort_disable=True)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = MotorDriverNode()
        rclpy.spin(node)
    except (ValueError, OSError, MotorRuntimeError) as exc:
        if node is not None:
            node.get_logger().fatal(str(exc))
        else:
            print(f"Motor driver could not start: {exc}")
        raise
    except KeyboardInterrupt:
        pass
    finally:
        # launch may repeat SIGINT while child processes are cleaning up.
        # Keep runtime shutdown and ROS entity destruction atomic with respect
        # to that second interrupt.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            if node is not None:
                node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
            # rclpy.shutdown() restores the process's pre-init handlers.
            signal.signal(signal.SIGINT, signal.SIG_IGN)
