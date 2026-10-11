#!/bin/bash
# Start the motor driver and, when IMU_CAN_INTERFACE is set, the HI14 IMU driver, from /etc/dexmart/robot.env (dexmart-robot.service, as aaeon).
set -u
[ -n "${DEXMART_ROOT:-}" ] && [ -n "${ROS_SETUP:-}" ] || { echo "dexmart-robot: set DEXMART_ROOT and ROS_SETUP"; exit 2; }
case "${MOTOR_TX_POLICY:-}" in RX_ONLY|FD_ONLY|MOTION) ;; *) echo "dexmart-robot: bad MOTOR_TX_POLICY"; exit 2;; esac
set +u
source "$ROS_SETUP"
source "$DEXMART_ROOT/ros2_ws/install/setup.bash"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-78}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${DEXMART_DISCOVERY_RANGE:-SUBNET}"
[ "$ROS_AUTOMATIC_DISCOVERY_RANGE" = LOCALHOST ] && export ROS_LOCALHOST_ONLY=1 || export ROS_LOCALHOST_ONLY=0
MOTOR_ARGS=(motor_backend:=mock)
if [ -n "${MOTOR_CAN_INTERFACE:-}" ]; then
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
cd "$DEXMART_ROOT" || exit 1
exec ros2 launch dexmart_bringup system.launch.py "${MOTOR_ARGS[@]}" "${IMU_ARGS[@]}" \
  "motor_tx_policy:=$MOTOR_TX_POLICY" start_gui:=false
