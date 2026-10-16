#!/bin/bash
# Start the motor driver and, when IMU_CAN_INTERFACE is set, the HI14 IMU driver, from /etc/dexmart/robot.env (dexmart-robot.service, as aaeon).
set -u
[ -n "${DEXMART_ROOT:-}" ] && [ -n "${ROS_SETUP:-}" ] || { echo "dexmart-robot: set DEXMART_ROOT and ROS_SETUP"; exit 2; }
case "${MOTOR_TX_POLICY:-}" in RX_ONLY|FD_ONLY|MOTION) ;; *) echo "dexmart-robot: bad MOTOR_TX_POLICY"; exit 2;; esac
PROTO="${MOTOR_PROTOCOL:-cia402}"
case "$PROTO" in cia402|mit) ;; *) echo "dexmart-robot: bad MOTOR_PROTOCOL"; exit 2;; esac
if [ -n "${MOTOR_CAN_INTERFACES:-}" ] && [ -n "${MOTOR_CAN_INTERFACE:-}" ]; then echo "dexmart-robot: set MOTOR_CAN_INTERFACES or MOTOR_CAN_INTERFACE, not both"; exit 2; fi
set +u
source "$ROS_SETUP"
source "$DEXMART_ROOT/ros2_ws/install/setup.bash"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-78}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${DEXMART_DISCOVERY_RANGE:-SUBNET}"
[ "$ROS_AUTOMATIC_DISCOVERY_RANGE" = LOCALHOST ] && export ROS_LOCALHOST_ONLY=1 || export ROS_LOCALHOST_ONLY=0
MOTOR_ARGS=(motor_backend:=mock)
if [ -n "${MOTOR_CAN_INTERFACES:-}" ]; then
  MOTOR_ARGS=(motor_backend:=socketcan "motor_can_interfaces:=$MOTOR_CAN_INTERFACES")
elif [ -n "${MOTOR_CAN_INTERFACE:-}" ]; then
  MOTOR_ARGS=(motor_backend:=socketcan "motor_can_interface:=$MOTOR_CAN_INTERFACE")
else
  echo "dexmart-robot: MOTOR_CAN_INTERFACE blank, motor driver on the MOCK backend"
fi
IMU_ARGS=(start_imu:=false)
if [ -n "${IMU_CAN_INTERFACE:-}" ]; then
  IMU_ARGS=(imu_backend:=socketcan "imu_can_interface:=$IMU_CAN_INTERFACE")
else
  echo "dexmart-robot: IMU_CAN_INTERFACE blank, IMU driver not started"
fi
# DDS does not rescan interfaces, and network-online.target is reached before the Ethernet link has carrier:
# wait for an IPv4 address first, or the nodes stay invisible to other computers until the service is restarted.
# Only a UP interface counts (ip state UP = carrier). Bridges (docker0, br-*, virbr0, l4tbr0 = AAEON USB bridge), veths,
# CAN, vcan, tunnels and lo never count. DEXMART_NET_IF names the one interface to wait for, whatever its name.
net_pick() {
  local name state addr
  while read -r name state addr; do
    name="${name%%@*}"   # veth and VLAN names print as name@peer
    [ "$state" = UP ] && [ -n "$addr" ] || continue
    if [ -n "${DEXMART_NET_IF:-}" ]; then
      [ "$name" = "$DEXMART_NET_IF" ] && { echo "$name"; return 0; }
      continue
    fi
    case "$name" in lo|docker*|br-*|veth*|virbr*|l4tbr*|vcan*|can*|tun*|wg*) continue ;; esac
    echo "$name"; return 0
  done < <(ip -br -4 addr)
  return 1
}
if [ "$ROS_AUTOMATIC_DISCOVERY_RANGE" != LOCALHOST ]; then
  net_wait_s="${DEXMART_NET_WAIT_S:-120}"; net_t=0
  case "$net_wait_s" in ''|*[!0-9]*) net_wait_s=120 ;; esac
  while :; do
    if net_if=$(net_pick); then echo "dexmart-robot: network address on $net_if after $net_t s"; break; fi
    if [ "$net_t" -ge "$net_wait_s" ]; then echo "dexmart-robot: no network address after $net_t s, starting anyway (other computers will not see the nodes until: sudo systemctl restart dexmart-robot)"; break; fi
    sleep 1; net_t=$((net_t + 1))
  done
fi
cd "$DEXMART_ROOT" || exit 1
exec ros2 launch dexmart_bringup system.launch.py "${MOTOR_ARGS[@]}" "${IMU_ARGS[@]}" \
  "motor_tx_policy:=$MOTOR_TX_POLICY" "motor_protocol:=$PROTO" start_gui:=false
