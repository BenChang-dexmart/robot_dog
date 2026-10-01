#!/bin/bash
# Gate A run 3: socketcan RX_ONLY on can0, IMU mock, isolated ROS domain, probes at t+12s.
set +u
S=/tmp/claude-1294801159/-home-ben-chang-dexmart-local----Dexmart-------/51101125-fc80-44cf-a701-c915168ea135/scratchpad/gateA
cd "/home/ben.chang@dexmart.local/桌面/Dexmart/中研院機器狗/ros2_ws"
source /opt/ros/lyrical/setup.bash
source install/setup.bash
cd ..
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
stat() { echo "== can0 $1 $(date +%T)"; ip -details -statistics link show can0 | sed -n 3p; ip -statistics link show can0 | tail -4; }
stat before
timeout -s INT 60 ros2 launch dexmart_bringup system.launch.py motor_backend:=socketcan motor_can_interface:=can0 imu_backend:=mock motor_tx_policy:=RX_ONLY > "$S/launch_gateA_run3.log" 2>&1 &
LP=$!
sleep 12
echo "== nodes"; ros2 node list
echo "== params"; for p in backend motor_tx_policy motor_can_interface motor_can_bitrate; do echo -n "$p: "; ros2 param get /dexmart_motor_driver $p; done
echo "== topics"; ros2 topic list
echo "== motor_status hz (6s)"; timeout 6 ros2 topic hz /motor_status 2>&1 | tail -3
echo "== motor_status once"; timeout 8 ros2 topic echo /motor_status --once 2>&1 | head -70
echo "== joint_states once (5s)"; timeout 5 ros2 topic echo /joint_states --once 2>&1 | head -5; echo "joint_states rc=$?"
echo "== diagnostics once"; timeout 8 ros2 topic echo /diagnostics --once 2>&1 | grep -E "message|can_state|rx_total|tx_total|tx_rate|rx_rate|scheduler|transport_errors|hardware_id|backend|online_motors|interface_(rx|tx)_packets"
echo "== e_stop service under RX_ONLY"; T=$(ros2 service type /motor/e_stop); echo "type=$T"; timeout 8 ros2 service call /motor/e_stop "$T" "{}" 2>&1 | tail -5
stat during
wait $LP
echo "launch rc=$?"
stat after
echo "== candump lines: $(wc -l < "$S/candump_gateA.log")"
