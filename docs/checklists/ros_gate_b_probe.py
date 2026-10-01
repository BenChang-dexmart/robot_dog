"""In-process Gate B probe (rclpy, no ROS CLI daemon): Discover, safe polling, /joint_states, E-stop under FD_ONLY.

Run by docs/checklists/ros_gate_b.sh while the driver runs with motor_tx_policy FD_ONLY. Everything these calls make
the driver send is the FD frame (Exit Motor Mode); the probe itself never opens a CAN socket.
Usage: ros_gate_b_probe.py [poll_seconds=10]
"""

import sys
import time

import rclpy
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import JointState
from dexmart_msgs.msg import MotorStatusArray
from dexmart_msgs.srv import DiscoverMotors, SetEStop, SetSafePoll

POLL_S = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0

rclpy.init()
node = Node("gate_b_probe")
seen = {"status": None, "diag": None, "joints": []}
node.create_subscription(MotorStatusArray, "/motor_status", lambda m: seen.__setitem__("status", m), 10)
node.create_subscription(DiagnosticArray, "/diagnostics", lambda m: seen.__setitem__("diag", m), 10)
node.create_subscription(JointState, "/joint_states", lambda m: seen["joints"].append(m), 10)


def spin(seconds: float) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def call(srv_type, name: str, request):
    client = node.create_client(srv_type, name)
    if not client.wait_for_service(timeout_sec=5.0):
        return None
    future = client.call_async(request)
    end = time.monotonic() + 5.0
    while not future.done() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    return future.result() if future.done() else None


def result(r) -> str:
    return "NO RESPONSE" if r is None else f"success={r.success} {r.message!r}"


def show(tag: str) -> None:
    s = seen["status"]
    if s is None:
        print(f"[{tag}] NO /motor_status")
        return
    online = {m.motor_id: round(m.feedback_age_sec, 2) for m in s.motors if m.feedback_valid}   # valid = ever heard; age > 0.35 s = stale
    print(f"[{tag}] tx_policy={s.tx_policy} bus_state={s.bus_state} tx_authorized={s.tx_authorized} "
          f"feedback_valid(id: age_s)={online} rx_total={s.rx_total} tx_total={s.tx_total} "
          f"interface_tx_packets={s.interface_tx_packets}")
    for st in seen["diag"].status if seen["diag"] is not None else []:
        if st.name == "dexmart/motor_can":
            kv = {k.key: k.value for k in st.values}
            print(f"[{tag}] diagnostics level={st.level} message={st.message!r} can_state={kv.get('can_state')} "
                  f"error_passive_count={kv.get('error_passive_count')} bus_off_count={kv.get('bus_off_count')}")


spin(6.0)
show("start")
print("discover:", result(call(DiscoverMotors, "/motor/discover", DiscoverMotors.Request())))
# Discovery scans IDs 0x01-0x0F in a driver thread (about 1.2 s); the driver refuses polling until it has finished.
r = None
for _ in range(20):
    spin(0.5)
    r = call(SetSafePoll, "/motor/safe_feedback_poll", SetSafePoll.Request(enable=True))
    if r is None or r.success or "discovery" not in r.message:
        break
print("safe poll on:", result(r))
show("after discovery")
seen["joints"].clear()
spin(POLL_S)
show(f"after {POLL_S:.0f} s polling")
names = sorted({n for m in seen["joints"] for n in m.name})
print(f"joint_states: {len(seen['joints'])} messages in {POLL_S:.0f} s; joints: {names}")
print("safe poll off:", result(call(SetSafePoll, "/motor/safe_feedback_poll", SetSafePoll.Request(enable=False))))
# Whether an idle drive keeps sending feedback without polling is UNKNOWN (Gate A 2026-09-30: silent).
spin(3.0)
show("3 s after polling stopped")
print("e_stop stop=true:", result(call(SetEStop, "/motor/e_stop", SetEStop.Request(stop=True))))
spin(1.0)
if seen["status"] is not None:
    print("estop_latched after stop:", seen["status"].estop_latched)
print("e_stop stop=false:", result(call(SetEStop, "/motor/e_stop", SetEStop.Request(stop=False))))
node.destroy_node()
rclpy.shutdown()
