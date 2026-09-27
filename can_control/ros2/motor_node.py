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

from ..interface_status import CLIError, InterfaceStatus, inspect_interface
from ..mit_codec import MITCodecError
from ..motor_model import (
    ControlMode,
    ERROR_DISPLAY_NAMES,
    MotorCommand,
    MotorConfig,
    load_motor_configs,
    save_motor_configs,
)
from .motor_runtime import MitMotorRuntime, MotorRuntimeError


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
        self.declare_parameter("motor_can_bitrate", 1_000_000)
        self.declare_parameter("motor_tx_policy", "RX_ONLY")
        self.declare_parameter("control_rate_hz", 50.0)
        self.declare_parameter("feedback_timeout_sec", 0.35)
        self.declare_parameter("command_timeout_sec", 0.35)
        self.declare_parameter("joint_config_path", str(default_motor_config_path()))
        self.declare_parameter("publish_rate_hz", 50.0)
        self.declare_parameter("diagnostic_rate_hz", 1.0)

        backend = str(self.get_parameter("backend").value).strip().lower()
        interface = str(self.get_parameter("motor_can_interface").value).strip()
        bitrate = int(self.get_parameter("motor_can_bitrate").value)
        tx_policy = str(self.get_parameter("motor_tx_policy").value).strip().upper()
        rate = float(self.get_parameter("control_rate_hz").value)
        feedback_timeout = float(self.get_parameter("feedback_timeout_sec").value)
        command_timeout = float(self.get_parameter("command_timeout_sec").value)
        config_path = Path(str(self.get_parameter("joint_config_path").value)).expanduser()
        publish_rate = float(self.get_parameter("publish_rate_hz").value)
        diagnostic_rate = float(self.get_parameter("diagnostic_rate_hz").value)
        if bitrate <= 0:
            raise ValueError("motor_can_bitrate must be positive")
        if not math.isfinite(publish_rate) or publish_rate <= 0:
            raise ValueError("publish_rate_hz must be finite and positive")
        if not math.isfinite(diagnostic_rate) or diagnostic_rate <= 0:
            raise ValueError("diagnostic_rate_hz must be finite and positive")

        self.configs = load_motor_configs(config_path)
        self.configs_path = config_path
        self.backend = backend
        self.interface = interface
        self.bitrate = bitrate
        self._io_lock = threading.RLock()
        self._last_interface_status: InterfaceStatus | None = None
        self._interface_error = ""
        self._command_rejections = 0
        self._mock_phase = 0
        self._shutdown_called = False

        self.runtime = MitMotorRuntime(
            self.configs,
            backend=backend,
            interface=interface,
            control_rate_hz=rate,
            feedback_timeout_s=feedback_timeout,
            command_timeout_s=command_timeout,
            tx_policy=tx_policy,
        )
        if backend == "socketcan":
            if not interface:
                raise ValueError("motor_can_interface must be explicitly configured for socketcan backend")
            self._refresh_interface_status()
            self.runtime.start()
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
            f"Motor driver ready: backend={backend}, interface={interface or 'none'}, "
            f"slots={len(self.configs)}, control_rate={rate:g} Hz"
        )

    def _refresh_interface_status(self) -> None:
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
        )
        if not ready:
            self.get_logger().warning(
                f"Motor CAN TX locked: {status.channel} state={status.can_state}, "
                f"link={status.operstate}, bitrate={status.bitrate}, "
                f"listen_only={status.listen_only}"
            )

    def _mock_tick(self) -> None:
        self._mock_phase += 1
        self.runtime.mock_feedback_tick()

    def _command_array(self, message: MotorCommandArray) -> None:
        for command_msg in message.commands:
            try:
                command = self._from_message(command_msg)
                self.runtime.apply_command(command_msg.joint_name, command)
            except (MotorRuntimeError, ValueError, TypeError) as exc:
                self._command_rejections += 1
                self.get_logger().warning(f"Rejected /motor_commands entry: {exc}")

    def _set_command(self, request: SetMotorCommand.Request, response: SetMotorCommand.Response):
        try:
            command = self._from_message(request.command)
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

    def _set_enable(self, request: SetMotorEnable.Request, response: SetMotorEnable.Response):
        try:
            if request.enable:
                self.runtime.enable_motor(request.joint_name)
                response.message = "Enable requested; actual servo state is not reported by MIT feedback."
            else:
                self.runtime.disable_motor(request.joint_name)
                if self.backend == "socketcan" and self.runtime.tx_policy == "RX_ONLY":
                    response.message = (
                        "Requested state cleared; RX_ONLY policy blocked all CAN TX, so no FD disable was sent."
                    )
                elif self.backend == "mock":
                    response.message = "Mock requested state cleared; no physical CAN frame was sent."
                else:
                    response.message = "Disable requested; best-effort MIT Exit Motor Mode is subject to bus readiness."
            response.success = True
        except (MotorRuntimeError, ValueError) as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _set_estop(self, request: SetEStop.Request, response: SetEStop.Response):
        try:
            if request.stop:
                self.runtime.emergency_stop()
                if self.backend == "mock":
                    response.message = "Mock software E-stop latched and targets cleared; no physical CAN frame was sent."
                elif self.runtime.tx_policy == "RX_ONLY":
                    response.message = (
                        "Software E-stop latched and targets cleared; RX_ONLY policy blocked all CAN TX, "
                        "so no FD disable was sent. Use the physical E-stop if hardware must stop."
                    )
                else:
                    response.message = "Software E-stop latched, targets cleared, best-effort FD disable requested."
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
                "FD-only discovery started for IDs 0x01-0x0F; no Enable, Zero or MIT motion is sent."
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
                response.message = "Safe disabled polling active at 5 Hz per known motor; FD only."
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
                "Local joint_name/motor_id mapping saved; no drive ID or EEPROM parameter was written."
            )
        except (MotorRuntimeError, OSError, ValueError) as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _publish_state(self) -> None:
        now = self.get_clock().now().to_msg()
        snapshots = self.runtime.snapshots()
        status_array = MotorStatusArray()
        status_array.header.stamp = now
        status_array.backend = "MOCK" if self.backend == "mock" else "SOCKETCAN"
        status_array.bus_interface = self.interface
        status_array.tx_policy = self.runtime.tx_policy
        status_array.bus_state = self.runtime.metrics().bus_state
        status_array.interface_operstate = "MOCK" if self.backend == "mock" else "UNKNOWN"
        # Report the observed Linux link bitrate in REAL CAN mode. Keep the
        # configured value only for the clearly labelled mock backend.
        status_array.bitrate = self.bitrate if self.backend == "mock" else 0
        status_array.interface_rx_packets = 0
        status_array.interface_tx_packets = 0
        status_array.bus_error_count = 0
        status_array.tx_authorized = self.runtime.metrics().transmit_ready
        status_array.estop_latched = self.runtime.manager.estop_latched
        status_array.scheduler_running = self.runtime.metrics().scheduler_running
        status_array.configured_count = sum(1 for r in snapshots if r.config.motor_id is not None)
        metrics = self.runtime.metrics()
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
        # In MOCK, the configured Node 6 golden fixture flows through the same
        # MIT decoder; unassigned/offline slots remain visible in MotorStatus,
        # but are never represented by fabricated zero-position feedback.
        for name, position, velocity, effort in self.runtime.joint_feedback():
            joint_state.name.append(name)
            joint_state.position.append(position)
            joint_state.velocity.append(velocity)
            joint_state.effort.append(effort)
        self.joint_state_pub.publish(joint_state)
        self.motor_status_pub.publish(status_array)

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
        result.feedback_valid = bool(
            state.position_rad is not None
            and state.velocity_rad_s is not None
            and state.torque_nm is not None
            and state.last_feedback_time is not None
        )
        age = 0.0 if state.last_feedback_time is None else max(0.0, time.monotonic() - state.last_feedback_time)
        result.feedback_age_sec = age
        result.position_delta_rad = 0.0 if state.position_delta_rad is None else state.position_delta_rad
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
        result.position_rad = 0.0 if state.position_rad is None else state.position_rad
        result.velocity_rad_s = 0.0 if state.velocity_rad_s is None else state.velocity_rad_s
        result.torque_nm = 0.0 if state.torque_nm is None else state.torque_nm
        result.mos_temp_raw = 0 if state.mos_temp_raw is None else state.mos_temp_raw
        result.motor_temp_raw = 0 if state.motor_temp_raw is None else state.motor_temp_raw
        result.error_code = state.error_code
        result.error_text = ERROR_DISPLAY_NAMES.get(state.error_code, "Unknown")
        result.fault_latched = state.fault_latched
        result.requested_enable = state.requested_enable
        result.actual_enable_known = False
        result.actual_enabled = False
        result.mode = MODE_TO_WIRE[command.mode]
        result.target_position = 0.0 if command.position is None else command.position
        result.target_velocity = command.velocity
        result.target_kp = command.kp
        result.target_kd = command.kd
        result.target_torque_ff = command.torque_ff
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
        elif self._interface_error or metrics.bus_state not in {"ERROR-ACTIVE"}:
            status.level = DiagnosticStatus.WARN
            status.message = self._interface_error or f"CAN state {metrics.bus_state}; motor TX interlocked"
        else:
            status.level = DiagnosticStatus.OK
            status.message = "SocketCAN motor RX active; motion remains explicitly gated"
        status.values = [
            KeyValue(key="backend", value=metrics.backend),
            KeyValue(key="tx_policy", value=metrics.tx_policy),
            KeyValue(key="tx_authorized", value=str(metrics.transmit_ready).lower()),
            KeyValue(key="interface", value=self.interface or "unconfigured"),
            KeyValue(key="interface_operstate", value="MOCK" if self.backend == "mock" else "UNKNOWN"),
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
            KeyValue(key="rejected_commands", value=str(self._command_rejections)),
        ]
        if interface_status is not None:
            status.values.append(KeyValue(key="interface_operstate", value=interface_status.operstate))
            for key, value in (
                ("interface_rx_packets", interface_status.rx_packets),
                ("interface_tx_packets", interface_status.tx_packets),
                ("interface_rx_errors", interface_status.rx_errors),
                ("interface_tx_errors", interface_status.tx_errors),
                ("interface_rx_dropped", interface_status.rx_dropped),
                ("interface_tx_dropped", interface_status.tx_dropped),
                ("bus_error_count", interface_status.bus_error_count),
            ):
                status.values.append(KeyValue(key=key, value="unknown" if value is None else str(value)))
        if interface_error:
            status.values.append(KeyValue(key="interface_diagnostic", value=interface_error))
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [status]
        self.diagnostics_pub.publish(array)

    def destroy_node(self):
        if not self._shutdown_called:
            self._shutdown_called = True
            # REAL backend does best-effort FD disable at process shutdown.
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
