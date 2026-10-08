#!/bin/bash
# One terminal instead of A/B/C: candump + motor driver + HMI, evidence folder, ordered shutdown.
# Usage: docs/checklists/bench_up.sh <name> <FD_ONLY|MOTION> [interface=can1] [ros_domain_id=78]
#   e.g. docs/checklists/bench_up.sh rl_sweep FD_ONLY
# Operator's own terminal only. With MOTION the driver can make motors run: that is the operator's call (CLAUDE.md).
# Close the GUI window (or Ctrl+C here) to stop: GUI -> driver (SIGINT, its shutdown sends FD) -> candump.
# Evidence: docs/evidence/<date>_ros_<name>_<policy>_<time>_logs/ (candump, launch.log, motors.json, command.txt).
set -u
NAME=${1:-}; POLICY=${2:-}; IFACE=${3:-can1}; DOMAIN=${4:-78}
case "$NAME" in ""|*[!a-z0-9_]*) echo "ABORT: name must be lowercase letters, digits, _ (got '$NAME')"; exit 2;; esac
case "$POLICY" in FD_ONLY|MOTION) ;; *) echo "ABORT: policy must be FD_ONLY or MOTION (got '$POLICY')"; exit 2;; esac
case "$IFACE" in can[0-9]) ;; *) echo "ABORT: interface must be can0..can9 (got '$IFACE')"; exit 2;; esac
case "$DOMAIN" in ""|*[!0-9]*) echo "ABORT: ros_domain_id must be an integer"; exit 2;; esac
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT" || exit 1
set +u
source /opt/ros/lyrical/setup.bash
source ros2_ws/install/setup.bash
set -u
export ROS_DOMAIN_ID=$DOMAIN ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1} ROS_AUTOMATIC_DISCOVERY_RANGE=${DEXMART_DISCOVERY_RANGE:-LOCALHOST}   # Humble reads the first, Lyrical only the second (its setup.bash sets SUBNET)

/usr/bin/python3 -c "from can_control import fence_stamp; ok, d = fence_stamp.stamp_status(); print('fence stamp:', d); raise SystemExit(0 if ok else 1)" \
  || { echo "ABORT: fence stamp invalid; run the offline test suite first"; exit 1; }
if pgrep -f '[d]exmart_(motor|imu)_driver --ros-args' >/dev/null; then echo "ABORT: a DEXMART driver is already running"; exit 1; fi
READY=$(/usr/bin/python3 -c "from can_control.interface_status import inspect_interface as i; s = i('$IFACE'); print(s.operstate, s.can_state, s.bitrate, s.listen_only)" 2>&1)
if [ "$READY" != "UP ERROR-ACTIVE 1000000 False" ]; then
  echo "ABORT: $IFACE is '$READY', must be 'UP ERROR-ACTIVE 1000000 False'. Reset it:"
  echo "  sudo ip link set $IFACE down && sudo ip link set $IFACE type can bitrate 1000000 && sudo ip link set $IFACE up"
  exit 1
fi

D="docs/evidence/$(date +%F)_ros_${NAME}_$(echo "$POLICY" | tr 'A-Z' 'a-z')_$(date +%H%M%S)_logs"
mkdir -p docs/evidence && mkdir "$D" || { echo "ABORT: cannot create $D (exists? evidence is append-only)"; exit 1; }
cp config/motors.json "$D/"
echo "$0 $* | $(date -Is) | iface=$IFACE tx_policy=$POLICY domain=$DOMAIN" > "$D/command.txt"
echo "== evidence: $D"

CD=""; LP=""
stop_all() {
  trap - EXIT INT TERM
  echo "== stopping driver (SIGINT; shutdown sends FD)"
  [ -n "$LP" ] && kill -INT "$LP" 2>/dev/null
  for _ in $(seq 20); do pgrep -f '[d]exmart_(motor|imu)_driver --ros-args' >/dev/null || break; sleep 0.5; done
  for p in $(pgrep -f '[d]exmart_(motor|imu)_driver --ros-args'); do echo "leftover driver $p, SIGINT"; kill -INT "$p"; done
  sleep 1   # the driver's shutdown FD must still land in the capture
  [ -n "$CD" ] && kill -INT "$CD" 2>/dev/null
  wait 2>/dev/null
  ip -details link show "$IFACE" | grep 'can state' | tee "$D/${IFACE}_after.txt"
  echo "== done: $D"
}
trap stop_all EXIT INT TERM

candump -L "$IFACE,0:0,#FFFFFFFF" > "$D/candump_${IFACE}.log" 2>"$D/candump.err" &
CD=$!
sleep 0.5
# timeout -s INT: a plain background "ros2 launch &" ignores SIGINT on this machine (session pitfall 2026-09-30)
timeout -s INT 86400 ros2 launch dexmart_bringup system.launch.py motor_backend:=socketcan imu_backend:=mock \
  motor_can_interface:="$IFACE" motor_tx_policy:="$POLICY" start_gui:=false > "$D/launch.log" 2>&1 &
LP=$!

for _ in $(seq 40); do grep -q "Motor driver ready" "$D/launch.log" && break; sleep 0.5; done
grep -E "healthy|unhealthy|ready|ERROR|Error" "$D/launch.log" | sed 's/^/   /'
if ! grep -q "Motor driver ready" "$D/launch.log" || grep -q "unhealthy" "$D/launch.log"; then
  echo "ABORT: driver not ready or bus unhealthy; see $D/launch.log"; exit 1
fi
echo "== driver ready ($POLICY on $IFACE). Starting GUI; close its window to stop everything."
docs/checklists/hmi_clean.sh "$DOMAIN" --ros
