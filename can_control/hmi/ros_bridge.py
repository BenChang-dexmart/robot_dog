"""ROS 2 source for the HMI: a client of the running driver. It opens no CAN socket and starts no driver.

Subscribes /motor_status, /imu/euler, /imu/data, /diagnostics; calls /motor/enable, /motor/set_command, /motor/e_stop,
/motor/safe_feedback_poll. The 20 Hz ticker (ramp + CommandHold re-send) runs on the ROS executor thread so a
slow Qt frame (3D drag up to ~120 ms p95 measured) cannot delay the re-send. Every message and reply reaches
Qt through queued signals (QObject signals emitted from another thread are queued by Qt).
rclpy and dexmart_msgs are imported only when this source is created, so the GUI runs without ROS (--mock).
"""

from __future__ import annotations

import threading
import time

from .live import TRANSPORT_FAILED
from .model import ImuView, imu_data_from_msg, status_from_msg
from .sim_source import BaseSource

TICK_S = 0.05


def build_request(service: str, *, joint: str = "", on: bool = False, fields: dict | None = None):
    """The service request for one send (tested with the real dexmart_msgs classes, no node)."""
    from dexmart_msgs.msg import MotorCommand
    from dexmart_msgs.srv import SetEStop, SetMotorCommand, SetMotorEnable, SetSafePoll
    if service == "/motor/enable":
        return SetMotorEnable.Request(joint_name=joint, enable=on)
    if service == "/motor/set_command":
        return SetMotorCommand.Request(command=MotorCommand(**fields))
    if service == "/motor/e_stop":
        return SetEStop.Request(stop=on)
    if service == "/motor/safe_feedback_poll":
        return SetSafePoll.Request(enable=on)
    raise ValueError(service)


class RosSource(BaseSource):
    label = "ROS"

    def __init__(self, node_name: str = "dexmart_hmi") -> None:
        super().__init__()
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray
        from dexmart_msgs.msg import MotorStatusArray
        from dexmart_msgs.srv import SetEStop, SetMotorCommand, SetMotorEnable, SetSafePoll
        from geometry_msgs.msg import Vector3Stamped
        from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import Imu

        self._rclpy = rclpy
        if not rclpy.ok():
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Qt owns SIGINT
        self.node = rclpy.create_node(node_name)
        n = self.node
        n.create_subscription(MotorStatusArray, "/motor_status", self._on_status, 10)
        n.create_subscription(Vector3Stamped, "/imu/euler",
                              lambda m: self.imu.emit(ImuView(time.monotonic(), (m.vector.x, m.vector.y, m.vector.z))), 10)
        n.create_subscription(Imu, "/imu/data",   # imu_node publishes sensor_msgs/Imu here (TPDO4)
                              lambda m: self.imu_data.emit(imu_data_from_msg(m, time.monotonic())), 10)
        n.create_subscription(DiagnosticArray, "/diagnostics", lambda m: self.diagnostics.emit([
            {"name": s.name, "level": int.from_bytes(s.level, "little") if isinstance(s.level, bytes) else int(s.level),
             "message": s.message, "values": {kv.key: kv.value for kv in s.values}} for s in m.status]), 10)
        self.clients = {
            "/motor/enable": n.create_client(SetMotorEnable, "/motor/enable"),
            "/motor/set_command": n.create_client(SetMotorCommand, "/motor/set_command"),
            "/motor/e_stop": n.create_client(SetEStop, "/motor/e_stop"),
            "/motor/safe_feedback_poll": n.create_client(SetSafePoll, "/motor/safe_feedback_poll"),
        }
        n.create_timer(TICK_S, lambda: self._ticker and self._ticker())
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(n)

        def spin() -> None:
            # a raising callback must not end the thread: the stale-status release and the Disables run here
            while self._rclpy.ok():
                try:
                    self.executor.spin()
                    return                          # executor shut down
                except ExternalShutdownException:
                    return
                except Exception as exc:  # noqa: BLE001
                    self.node.get_logger().error(f"HMI executor callback raised: {type(exc).__name__}: {exc}")

        self.thread = threading.Thread(target=spin, name="dexmart-hmi-ros", daemon=True)
        self.thread.start()

    def _on_status(self, msg) -> None:
        status = status_from_msg(msg, time.monotonic())
        if self.observer is not None:
            self.observer(status)        # the 20 Hz tick on this thread sees it even when Qt is busy
        self.status.emit(status)

    def _call(self, service: str, request, cb) -> bool:
        client = self.clients[service]
        if not client.service_is_ready():
            return False
        t0 = time.monotonic()
        future = client.call_async(request)

        def done(f) -> None:
            self._rtt(service, time.monotonic() - t0)
            try:
                r = f.result()
                ok, message = bool(r.success), str(r.message)
            except Exception as exc:  # a failed call is a reply too; never raise into the executor
                ok, message = False, f"{TRANSPORT_FAILED}{type(exc).__name__}: {exc}"
            cb(ok, message)

        future.add_done_callback(done)
        return True

    def send_enable(self, joint: str, on: bool, cb) -> bool:
        return self._call("/motor/enable", build_request("/motor/enable", joint=joint, on=on), cb)

    def send_command(self, fields: dict, cb) -> bool:
        return self._call("/motor/set_command", build_request("/motor/set_command", fields=fields), cb)

    def send_estop(self, stop: bool, cb) -> bool:
        return self._call("/motor/e_stop", build_request("/motor/e_stop", on=stop), cb)

    def send_poll(self, on: bool, cb) -> bool:
        return self._call("/motor/safe_feedback_poll", build_request("/motor/safe_feedback_poll", on=on), cb)

    def shutdown(self, grace_s: float = 0.5) -> None:
        time.sleep(grace_s)     # let the Disable requests issued on close leave before the executor stops
        try:
            self.executor.shutdown(timeout_sec=2.0)
            self.thread.join(timeout=2.0)
            self.node.destroy_node()
        finally:
            if self._rclpy.ok():
                self._rclpy.shutdown()
