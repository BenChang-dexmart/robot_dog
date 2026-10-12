"""Read-only HI14 TPDO receiver publishing sensor_msgs/Imu."""

from __future__ import annotations

from collections import deque
import math
import os
import queue
import signal
import threading
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Vector3Stamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import Imu

from ..interface_status import CLIError, InterfaceStatus, inspect_interface, interface_exists
from ..imu_canopen import acceleration_mg_to_m_s2, angular_rate_dps_to_rad_s
from ..socketcan_transport import SocketCANTransport, TransportError
from .imu_runtime import HI14Telemetry, tpdo_cob_ids


MOCK_TPDO_FIXTURES = (
    (0x188, bytes.fromhex("01001000E603")),
    (0x288, bytes.fromhex("0000FDFF0000")),
    (0x388, bytes.fromhex("F4FF5D004600")),
    (0x488, bytes.fromhex("0C275200F6FF3D00")),
)


class HI14ImuNode(Node):
    """Receive one HI14 node from a single SocketCAN socket; never transmits."""

    def __init__(self) -> None:
        super().__init__("dexmart_hi14_imu_driver")
        self.declare_parameter("backend", "mock")
        self.declare_parameter("imu_can_interface", "")
        self.declare_parameter("imu_can_bitrate", 500_000)
        self.declare_parameter("imu_node_id", 8)
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("feedback_timeout_sec", 0.25)
        self.declare_parameter("mock_rate_hz", 100.0)
        self.declare_parameter("diagnostic_rate_hz", 2.0)
        # /imu/data rate (DRT2-11; operator 2026-10-08: 50 Hz = the motor control loop). The HI14 sends TPDO4 at about
        # 100 Hz; a sample is published when at least 90 % of the period has passed since the last one, so 50 Hz takes
        # every second sample and a rate at or above the TPDO rate publishes every sample.
        self.declare_parameter("imu_publish_rate_hz", 50.0)

        self.backend = str(self.get_parameter("backend").value).strip().lower()
        self.interface = str(self.get_parameter("imu_can_interface").value).strip()
        self.bitrate = int(self.get_parameter("imu_can_bitrate").value)
        self.node_id = int(self.get_parameter("imu_node_id").value)
        self.frame_id = str(self.get_parameter("frame_id").value).strip()
        self.timeout_sec = float(self.get_parameter("feedback_timeout_sec").value)
        mock_rate = float(self.get_parameter("mock_rate_hz").value)
        diagnostic_rate = float(self.get_parameter("diagnostic_rate_hz").value)
        self.publish_rate_hz = float(self.get_parameter("imu_publish_rate_hz").value)
        if self.backend not in {"mock", "socketcan"}:
            raise ValueError("backend parameter must be 'mock' or 'socketcan'")
        if self.backend == "socketcan" and not self.interface:
            raise ValueError("imu_can_interface must be explicitly configured for socketcan backend")
        if self.bitrate <= 0 or not self.frame_id:
            raise ValueError("imu_can_bitrate must be positive and frame_id non-empty")
        if not math.isfinite(mock_rate) or mock_rate <= 0:
            raise ValueError("mock_rate_hz must be finite and positive")
        if not math.isfinite(diagnostic_rate) or diagnostic_rate <= 0:
            raise ValueError("diagnostic_rate_hz must be finite and positive")
        if not math.isfinite(self.publish_rate_hz) or self.publish_rate_hz <= 0:
            raise ValueError("imu_publish_rate_hz must be finite and positive")
        # Parameters are read once; a later `ros2 param set` would be silently ignored, so freeze them.
        for name in ("backend", "imu_can_interface", "imu_can_bitrate", "imu_node_id", "frame_id",
                     "feedback_timeout_sec", "mock_rate_hz", "diagnostic_rate_hz", "imu_publish_rate_hz"):
            current = self.get_parameter(name)
            self.set_descriptor(name, ParameterDescriptor(type=current.type_.value, read_only=True))

        self.telemetry = HI14Telemetry(node_id=self.node_id, stale_timeout_sec=self.timeout_sec)
        self.imu_pub = self.create_publisher(Imu, "/imu/data", 20)
        self.euler_pub = self.create_publisher(Vector3Stamped, "/imu/euler", 20)
        self.diagnostics_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self._rx_queue: queue.Queue[tuple[int, bytes, bool, bool, bool, bool, float, object]] = queue.Queue()
        self._transport = None
        self._rx_thread: threading.Thread | None = None
        self._running = threading.Event()
        self._mock_sequence = 0
        self._interface_status: InterfaceStatus | None = None
        self._interface_error = ""
        # Sticky: a dead receive thread is never revived, and the read-only interface poll must not
        # hide it. Only a node restart clears it.
        self._rx_failed = False
        self._rx_error = ""
        self._last_frame_ros_stamp = None
        self._last_imu_publish_at: float | None = None   # monotonic receive time of the last published sample

        if self.backend == "socketcan":
            self._try_connect()
        self._diagnostic_timer = self.create_timer(1.0 / diagnostic_rate, self._publish_diagnostics)
        self._poll_timer = None
        self._interface_timer = None
        self._mock_timer = None
        if self.backend == "mock":
            self._mock_timer = self.create_timer(1.0 / mock_rate, self._mock_tick)
        else:
            # The RX thread only queues frames. Drain every 10 ms (one HI14 TPDO cycle): at most 10 ms extra latency,
            # far below feedback_timeout_sec (0.25 s); a 2 ms poll cost 500 executor wake-ups/s. The mock drains itself.
            self._poll_timer = self.create_timer(0.01, self._drain_rx_queue)
            self._interface_timer = self.create_timer(0.5, self._read_interface_status)
        self.get_logger().info(
            f"HI14 driver ready: backend={self.backend}, interface={self.interface or 'none'}, "
            f"node_id={self.node_id}, frame_id={self.frame_id}; receive-only"
        )

    def _receive_loop(self) -> None:
        while self._running.is_set():
            try:
                frame = self._transport.receive(timeout=0.05)
            except Exception as exc:
                self._rx_error = f"SocketCAN RX failed: {exc}"
                self._rx_failed = True
                self.get_logger().error(self._rx_error)
                self._running.clear()
                return
            if frame is None:
                continue
            ros_stamp = self.get_clock().now().to_msg()
            self._rx_queue.put((
                frame.arbitration_id, frame.data, frame.is_extended_id,
                frame.is_remote_frame, frame.is_error_frame, frame.is_fd,
                time.monotonic(), ros_stamp,
            ))

    def _mock_tick(self) -> None:
        self._mock_sequence += 1
        timestamp = time.monotonic()
        ros_stamp = self.get_clock().now().to_msg()
        for can_id, payload in MOCK_TPDO_FIXTURES:
            self._rx_queue.put((can_id, payload, False, False, False, False, timestamp, ros_stamp))
        self._drain_rx_queue()

    def _drain_rx_queue(self) -> None:
        while True:
            try:
                can_id, data, extended, remote, error, fd, monotonic_stamp, ros_stamp = self._rx_queue.get_nowait()
            except queue.Empty:
                return
            sample = self.telemetry.receive(
                can_id, data, received_at=monotonic_stamp,
                is_extended_id=extended, is_remote_frame=remote,
                is_error_frame=error, is_fd=fd,
            )
            if sample is None:
                continue
            self._last_frame_ros_stamp = ros_stamp
            if sample.tpdo_number == 3:
                self._publish_euler(sample, ros_stamp)
            if sample.tpdo_number == 4 and self._imu_due(monotonic_stamp) and self._publish_imu(ros_stamp):
                self._last_imu_publish_at = monotonic_stamp

    def _imu_due(self, received_at: float) -> bool:
        last = self._last_imu_publish_at
        return last is None or received_at - last >= 0.9 / self.publish_rate_hz

    def _publish_imu(self, ros_stamp) -> bool:
        fresh = self.telemetry.fresh_snapshot()
        if fresh is None:
            return False
        acceleration = fresh[1].sample.acceleration_mg
        angular_rate = fresh[2].sample.angular_rate_dps
        quaternion_sample = fresh[4].sample
        if acceleration is None or angular_rate is None:
            return False
        ax, ay, az = acceleration_mg_to_m_s2(acceleration)
        gx, gy, gz = angular_rate_dps_to_rad_s(angular_rate)
        qx, qy, qz, qw = self.telemetry.ros_quaternion_xyzw(quaternion_sample)
        message = Imu()
        message.header.stamp = ros_stamp
        message.header.frame_id = self.frame_id
        message.orientation.x = qx
        message.orientation.y = qy
        message.orientation.z = qz
        message.orientation.w = qw
        message.angular_velocity.x = gx
        message.angular_velocity.y = gy
        message.angular_velocity.z = gz
        message.linear_acceleration.x = ax
        message.linear_acceleration.y = ay
        message.linear_acceleration.z = az
        # HI14 output covariance has not been established. Keep ROS defaults
        # and do not claim a calibrated covariance or body-axis transform.
        self.imu_pub.publish(message)
        self.telemetry.mark_published()
        return True

    def _publish_euler(self, sample, ros_stamp) -> None:
        if sample.euler_deg is None:
            return
        message = Vector3Stamped()
        message.header.stamp = ros_stamp
        message.header.frame_id = self.frame_id
        message.vector.x, message.vector.y, message.vector.z = sample.euler_deg
        self.euler_pub.publish(message)

    def _try_connect(self) -> None:
        """Open the receive socket once the interface exists; until then nothing is opened (receive-only anyway)."""

        if not interface_exists(self.interface):
            message = f"waiting for CAN interface {self.interface}"
            if self._interface_error != message:   # one warning, not one per 0.5 s tick
                self._interface_error = message
                self.get_logger().warning(message)
            return
        self._transport = SocketCANTransport(self.interface)
        self._transport.open()
        self._running.set()
        self._rx_thread = threading.Thread(
            target=self._receive_loop, name="hi14-socketcan-rx", daemon=True
        )
        self._rx_thread.start()
        self._interface_error = ""
        self.get_logger().info(f"IMU CAN interface {self.interface} present: connected")

    def _read_interface_status(self) -> None:
        if self._transport is None and self.backend == "socketcan":
            self._try_connect()
            if self._transport is None:
                return
        try:
            self._interface_status = inspect_interface(self.interface)
            self._interface_error = ""
        except (CLIError, OSError) as exc:
            self._interface_status = None
            self._interface_error = str(exc)
            self.get_logger().warning(f"Read-only IMU CAN diagnostics failed: {exc}")

    def _publish_diagnostics(self) -> None:
        values = self.telemetry.diagnostics()
        status = DiagnosticStatus()
        status.name = "dexmart/hi14_canopen"
        status.hardware_id = self.interface or "mock-node-8"
        all_tpdos = len(self.telemetry.snapshots()) == 4
        stale = bool(values["stale"])
        if self._rx_failed:
            status.level = DiagnosticStatus.ERROR
            status.message = f"{self._rx_error}; receive thread stopped, restart the node"
        else:
            status.level = DiagnosticStatus.WARN if stale or self._interface_error else DiagnosticStatus.OK
            status.message = (
                "waiting for all TPDO1-4 / stale feedback" if stale
                else "MOCK TPDO reception" if self.backend == "mock"
                else "HI14 TPDO1-4 RX active"
            )
        if self._interface_error:
            status.message += f"; {self._interface_error}"
        status.values = [
            KeyValue(key="backend", value=self.backend.upper()),
            KeyValue(key="interface", value=self.interface or "unconfigured"),
            KeyValue(key="node_id", value=str(self.node_id)),
            KeyValue(key="frame_id", value=self.frame_id),
            KeyValue(key="tpdo_ids", value=",".join(f"0x{cob_id:03X}" for cob_id in tpdo_cob_ids(self.node_id))),
            KeyValue(key="all_tpdos_seen", value=str(all_tpdos).lower()),
            KeyValue(key="rx_thread_failed", value=str(self._rx_failed).lower()),
            KeyValue(key="malformed_frames", value=str(values["malformed_frames"])),
            KeyValue(key="foreign_node_frames", value=str(values["foreign_node_frames"])),
            KeyValue(key="quaternion_norm", value="unknown" if values["quaternion_norm"] is None else f"{values['quaternion_norm']:.6f}"),
            KeyValue(key="stale", value=str(stale).lower()),
        ]
        for tpdo in range(1, 5):
            status.values.append(KeyValue(key=f"tpdo{tpdo}_rate_hz", value=f"{values['rates_hz'][tpdo]:.3f}"))
            age = values["ages_sec"][tpdo]
            status.values.append(KeyValue(key=f"tpdo{tpdo}_age_sec", value="unknown" if not math.isfinite(age) else f"{age:.6f}"))
        if self._interface_status is not None:
            status.values.extend([
                KeyValue(key="can_state", value=self._interface_status.can_state or "UNKNOWN"),
                KeyValue(key="bitrate", value=str(self._interface_status.bitrate or "unknown")),
                KeyValue(key="rx_packets", value=str(self._interface_status.rx_packets or 0)),
                KeyValue(key="tx_packets", value=str(self._interface_status.tx_packets or 0)),
                KeyValue(key="rx_errors", value=str(self._interface_status.rx_errors or 0)),
                KeyValue(key="tx_errors", value=str(self._interface_status.tx_errors or 0)),
                KeyValue(key="rx_dropped", value=str(self._interface_status.rx_dropped or 0)),
                KeyValue(key="tx_dropped", value=str(self._interface_status.tx_dropped or 0)),
            ])
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [status]
        self.diagnostics_pub.publish(array)

    def destroy_node(self):
        self._running.clear()
        thread = self._rx_thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)
        if self._transport is not None:
            try:
                self._transport.close()
            except Exception as exc:
                self.get_logger().warning(f"SocketCAN close failed: {exc}")
            self._transport = None
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = HI14ImuNode()
        rclpy.spin(node)
    except (ValueError, OSError, TransportError) as exc:
        if node is not None:
            node.get_logger().fatal(str(exc))
        else:
            print(f"HI14 driver could not start: {exc}")
        raise
    except KeyboardInterrupt:
        pass
    finally:
        # launch sends SIGINT to children and may repeat it while they are
        # unwinding. Ignore further interrupts for the short cleanup window so
        # destroy_node() and rclpy.shutdown() can finish deterministically.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            if node is not None:
                node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
            # rclpy.shutdown() restores the process's pre-init handlers.
            # Keep repeated launch SIGINTs ignored until this process exits.
            signal.signal(signal.SIGINT, signal.SIG_IGN)
