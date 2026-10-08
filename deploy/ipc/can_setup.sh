#!/bin/bash
# Bring the CAN interfaces named in /etc/dexmart/robot.env up at their bitrates (dexmart-can.service, as root).
# Configures CAN interfaces only; touches no other network interface. Sends nothing on the bus.
set -u
setup() {   # setup <interface> <bitrate>
  local iface=$1 rate=$2
  [ -n "$iface" ] || return 0
  for _ in $(seq 30); do ip link show "$iface" >/dev/null 2>&1 && break; sleep 1; done   # USB adapters enumerate late
  ip link show "$iface" >/dev/null 2>&1 || { echo "dexmart-can: $iface not present"; return 1; }
  # 280 = ARPHRD_CAN: never take down a non-CAN interface named here by mistake (it may carry SSH/DDS)
  [ "$(cat "/sys/class/net/$iface/type" 2>/dev/null)" = 280 ] || { echo "dexmart-can: $iface is not a CAN interface"; return 1; }
  ip link set "$iface" down
  ip link set "$iface" type can bitrate "$rate" || return 1
  ip link set "$iface" up || return 1
  echo "dexmart-can: $iface up at $rate"
}
rc=0
setup "${MOTOR_CAN_INTERFACE:-}" "${MOTOR_CAN_BITRATE:-1000000}" || rc=1
setup "${IMU_CAN_INTERFACE:-}" "${IMU_CAN_BITRATE:-500000}" || rc=1
exit $rc
