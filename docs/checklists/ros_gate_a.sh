#!/bin/bash
# ROS Gate A runner: ROS 2 motor driver on a real CAN interface, RX_ONLY (zero TX, including shutdown FD).
# Usage: docs/checklists/ros_gate_a.sh <seconds> <ros_domain_id> <interface>   e.g. 60 77 can1
#   No default interface: since 2026-10-06 can0 is the SDK bench and can1 the robot dog (audit 2026-10-07 #11).
# Writes a new dated folder under docs/evidence/ (append-only). Standing permission 2026-09-30 covers this.
#
# Recommended bench sequence: start this script, wait for "Motor driver ready" in launch.log, THEN power the
# motors on. Every CANopen node sends one boot-up frame (0x700+ID, data 00) at power-up, so the candump log
# shows which IDs are on the bus without anything being transmitted. Whether an idle drive sends MIT feedback
# on its own is UNKNOWN (vendor docs); if the bus stays silent, the /joint_states check belongs to Gate B.
set +u   # the ROS setup scripts reference unset variables
SECS=${1:-60}; DOMAIN=${2:-77}; IFACE=${3:-}
[ -n "$IFACE" ] || { echo "ABORT: name the interface (third argument), e.g. $0 60 77 can1"; exit 2; }
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
OUT="$ROOT/docs/evidence/$(date +%F)_ros_gate_a_$(date +%H%M%S)_logs"   # created only after the checks below
cd "$ROOT"
source /opt/ros/lyrical/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=$DOMAIN ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1} ROS_AUTOMATIC_DISCOVERY_RANGE=${DEXMART_DISCOVERY_RANGE:-LOCALHOST}   # Humble reads the first, Lyrical only the second (its setup.bash sets SUBNET)
# /usr/bin/python3 is used below: the shell python3 on this machine is a venv without rclpy (PROJECT_MEMORY P-18)

/usr/bin/python3 -c "from can_control import fence_stamp; ok, d = fence_stamp.stamp_status(); print('fence stamp:', d); raise SystemExit(0 if ok else 1)" \
  || { echo "ABORT: fence stamp invalid; run the offline test suite first"; exit 1; }
if pgrep -f 'dexmart_(motor|imu)_driver --ros-args' >/dev/null; then echo "ABORT: a DEXMART driver is already running"; exit 1; fi
mkdir -p "$(dirname "$OUT")" && mkdir "$OUT" || { echo "ABORT: cannot create $OUT (evidence is append-only)"; exit 1; }

stat() {
  echo "== $IFACE $1 $(date +%T)"
  ip -details -statistics link show "$IFACE" | grep -E "can state|re-started"
  ip -details -statistics link show "$IFACE" | grep -A1 "re-started" | tail -1
  ip -statistics link show "$IFACE" | tail -4
}
stat before | tee "$OUT/${IFACE}_before.txt"

# Error frames included (#FFFFFFFF error mask): a change to ERROR-PASSIVE is logged as an error frame whose
# second data byte says whether the receive or the transmit counter caused it.
candump -L "$IFACE,0:0,#FFFFFFFF" > "$OUT/candump_${IFACE}.log" 2>"$OUT/candump.err" &
CD=$!
sleep 1
timeout -s INT "$SECS" ros2 launch dexmart_bringup system.launch.py \
  motor_backend:=socketcan motor_can_interface:="$IFACE" imu_backend:=mock motor_tx_policy:=RX_ONLY \
  > "$OUT/launch.log" 2>&1 &
LP=$!
sleep 12
echo "== nodes in ROS domain $DOMAIN (must be only this gate's two drivers)"; ros2 node list 2>/dev/null | tee "$OUT/nodes.txt"
/usr/bin/python3 "$ROOT/docs/checklists/ros_gate_a_probe.py" 2>&1 | tee "$OUT/probe.txt"
wait $LP; echo "launch rc=$? (124 = timeout sent SIGINT)"
sleep 2
for p in $(pgrep -f 'dexmart_(motor|imu)_driver --ros-args'); do echo "leftover driver $p, SIGINT"; kill -INT "$p"; done
kill -INT $CD 2>/dev/null; wait $CD 2>/dev/null
stat after | tee "$OUT/${IFACE}_after.txt"
echo "== candump lines: $(wc -l < "$OUT/candump_${IFACE}.log") (frames or error frames seen on $IFACE during the run)"
echo "== bus-health log lines (one per change): $(grep -c 'Motor CAN bus' "$OUT/launch.log")"
echo "== evidence written to $OUT"
