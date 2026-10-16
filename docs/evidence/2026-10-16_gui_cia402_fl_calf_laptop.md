# 2026-10-16 GUI with motor_protocol=cia402, FL_calf on the laptop (hardware, operator ran every motion step)

**Category:** hardware for the driver; the GUI result is the operator's manual observation (no screenshots, no CSV). The bridge, driver (motion TX policy) and GUI were started by the operator in their own terminals; Claude created the empty `vcan2`/`vcan3`, wrote a temporary joint config and measured `/motor_status` gaps (read-only subscriber).

## Conditions

- Laptop Ubuntu, ROS 2 Lyrical, code `717ebe9` (CiA402 runtime as in `f81adc8`). Front SOULDE board `394F354B3035` moved from the AAEON to the laptop; bridge `--ch1 vcan0 --ch2 vcan1 --tx`.
- GUI: `docs/checklists/hmi_clean.sh 78` (LOCALHOST). Dog raised; only FL_calf enabled.

## Finding 1: `/motor_status` starves when configured motors do not answer

- First run: repo `config/motors.json`, `motor_can_interfaces:=FR=vcan0,FL=vcan1,RR=vcan2,RL=vcan3` (RR/RL empty vcan, FR 6 not mounted, so motors 1-3, 6, 7-9 never answer).
- GUI status flipped between offline and MOTION (operator). Measured with an rclpy subscriber over 8 s: **3 messages, max gap 3.282 s, 2 gaps > 0.5 s** (GUI freshness limit `STATUS_STALE_S` = 0.5 s).
- Second run: same, but `joint_config_path:=scratch/motors_laptop_front_only_20261016.json` (repo config with `motor_id`/`bus` set to null for 1, 2, 3, 6, 7, 8, 9; nothing else changed) and `motor_can_interfaces:=FR=vcan0,FL=vcan1`: **249 messages in 8 s, max gap 0.088 s, 0 gaps > 0.5 s**.
- Cause (from the code, not instrumented): the CiA402 bus thread holds the runtime lock for each node's SDO reads, and a node that does not answer holds it for the full timeout and retries; `/motor_status` publishing waits for the same lock.

## Finding 2: GUI drives FL_calf under CiA402

Operator's report: enabling FL_calf from the GUI succeeded, the calf followed the GUI target, everything normal.

## Not verified

- GUI return-to-zero, whole-leg enable, E-stop from the GUI under CiA402; angles and replies were not recorded.
- GUI against the AAEON driver over the network.
- The status starvation on the AAEON with only motor 6 missing (an average of 46.2 Hz was measured there earlier; gaps were not measured).
