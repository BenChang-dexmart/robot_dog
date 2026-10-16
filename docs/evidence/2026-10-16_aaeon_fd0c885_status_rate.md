# 2026-10-16 AAEON on fd0c885: driver up, profile 5000, /motor_status gaps (hardware, read-only + safe poll)

**Category:** hardware. The operator installed `itri-delivery-20261014-32-gfd0c885-20261016` (`RESULT: PASS`) and rebooted; Claude scheduled a detached check script on the IPC (link drops after a few minutes) and read its log. No motion command was sent; `/motor/safe_feedback_poll` (SDO uploads of 6041h/6064h) was turned on by the script, as approved by the operator earlier the same day.

## Conditions

- AAEON BOXER-8652AI-B1, ROS 2 Humble, `/etc/dexmart/robot.env` unchanged by the install (`MOTOR_TX_POLICY` = motion policy, set by the operator), `MOTOR_CAN_INTERFACES=FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12`, `config/motors.json` identical to the bundle's. IPC clock wrong (shows Oct 15).
- Motors on the buses: 1-4, 7-12; motor 6 is configured but not mounted (silent); slot 5 has no motor_id.
- Measurement: an rclpy subscriber counting `/motor_status` messages for 8 s (`scratch`-side script `gaps.py`, copied to `/tmp` on the IPC).

## Results (log `~/check_fd0c885.log` on the IPC)

| Item | Value |
|---|---|
| Driver | `Motor driver ready` after the 120 s network wait (no network address) |
| `cia402_profile_velocity_inc_s` / `cia402_profile_accel_inc_s2` | 5000 / 5000 |
| `motor_protocol` / `motor_tx_policy` | cia402 / motion policy |
| `/motor_status`, safe poll off | 340 msgs in 8 s, max gap 0.115 s, 0 gaps > 0.5 s |
| `/motor_status`, safe poll on | 106 msgs in 8 s, max gap 0.239 s, 0 gaps > 0.5 s |
| `online_count` | 10 |
| `/imu/data` | 50.0 Hz |

## Conclusions (limited to these conditions)

- With one silent configured motor (6) and polling on, `/motor_status` stayed within the GUI's 0.5 s freshness limit.
- With polling on the rate drops to about 13 Hz (max gap 0.239 s): about half the margin to 0.5 s.

## Not verified

- Several silent motors with the fixed code (the laptop case with 7 silent motors was not re-run).
- Motion at the 5000 inc/s profile.
- GUI over the network to this IPC.
