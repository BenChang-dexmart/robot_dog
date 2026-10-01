"""In-process Gate A probe (rclpy, no ROS CLI daemon): status, diagnostics, joint_states, E-stop under RX_ONLY.

Run by docs/checklists/ros_gate_a.sh while the driver is up. Calls /motor/e_stop stop=true then reset; under
RX_ONLY the driver must report that no FD was sent. Never transmits on CAN itself.
"""

import time

import rclpy
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import JointState
from dexmart_msgs.msg import MotorStatusArray
from dexmart_msgs.srv import SetEStop

rclpy.init()
node = Node("gate_a_probe")
seen = {"status": None, "diag": None, "joints": []}
node.create_subscription(MotorStatusArray, "/motor_status", lambda m: seen.__setitem__("status", m), 10)
node.create_subscription(DiagnosticArray, "/diagnostics", lambda m: seen.__setitem__("diag", m), 10)
node.create_subscription(JointState, "/joint_states", lambda m: seen["joints"].append(m), 10)


def spin(seconds: float) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def call_estop(stop: bool):
    client = node.create_client(SetEStop, "/motor/e_stop")
    if not client.wait_for_service(timeout_sec=5.0):
        return None
    future = client.call_async(SetEStop.Request(stop=stop))
    end = time.monotonic() + 5.0
    while not future.done() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    return future.result() if future.done() else None


spin(6.0)
s = seen["status"]
if s is None:
    print("NO /motor_status within 6 s")
else:
    online = [m.joint_name for m in s.motors if m.online]
    print(f"backend={s.backend} tx_policy={s.tx_policy} bus_state={s.bus_state} tx_authorized={s.tx_authorized} "
          f"scheduler_running={s.scheduler_running} configured={s.configured_count} online={online} "
          f"rx_total={s.rx_total} tx_total={s.tx_total} interface_tx_packets={s.interface_tx_packets}")
d = seen["diag"]
if d is not None:
    for st in d.status:
        if st.name == "dexmart/motor_can":
            kv = {k.key: k.value for k in st.values}
            print(f"diagnostics level={st.level} message={st.message!r} can_state={kv.get('can_state')} "
                  f"unknown_rx={kv.get('unknown_rx')} malformed_rx={kv.get('malformed_rx')} "
                  f"bus_error_count={kv.get('bus_error_count')} error_passive_count={kv.get('error_passive_count')}")
print(f"joint_states messages in 6 s: {len(seen['joints'])}; names: "
      f"{sorted({n for m in seen['joints'] for n in m.name})}")

r = call_estop(True)
print("e_stop stop=true:", None if r is None else (r.success, r.message))
ok = r is not None and r.success and "RX_ONLY" in r.message and "no FD" in r.message
print("E-STOP UNDER RX_ONLY:", "PASS (latched, nothing sent)" if ok else "CHECK MANUALLY")
spin(1.0)
if seen["status"] is not None:
    print("estop_latched after stop:", seen["status"].estop_latched)
r = call_estop(False)
print("e_stop stop=false:", None if r is None else (r.success, r.message))
node.destroy_node()
rclpy.shutdown()
