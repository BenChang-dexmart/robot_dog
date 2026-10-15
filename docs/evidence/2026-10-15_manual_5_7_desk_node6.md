# 2026-10-15 11:08-11:22 CST — USER_MANUAL 5.7 (ros2 MIT commands) on a desk motor (hardware)

## Conditions

- Bench laptop (Ubuntu 26.04.1, ROS 2 Lyrical, `ros2_ws` symlink install). Driver code identical to `7b14341`
  (`git diff --stat 7b14341 HEAD -- can_control ros2_ws config deploy` is empty).
- One SOULDE USB2CAN board on `/dev/ttyACM0`; bridge run by the operator in their own terminal:
  `python3 -m can_control.usb2can_bridge --tty /dev/ttyACM0 --ch1 vcan0 --ch2 vcan1 --tx`
  (the guard refused it for Claude). Board CAN1 = `vcan0`.
- One motor on the desk, no linkage, no load. Not one of the dog's motors.
- Joint config `scratch/bench_5_7/motors_desk_id6.json` (not in git; `config/motors.json` untouched): copy of
  `config/motors.json` with every slot unassigned except slot 1 `RR_hip` = motor ID 6, direction +1, zero_offset 0.0,
  min/max position -1.84/-0.79 rad (current position +-30 deg, a desk-test envelope, not a measured joint limit),
  max_kp 20, max_kd 2, max_torque 3, max_velocity 1 (copied from `RR_hip`), mit ranges 12.5/65/18 (read below).
- Operator launched the driver with `motor_tx_policy:=MOTION` in their own terminal and ran the 5.7 commands
  (Lyrical setup lines, `ROS_DOMAIN_ID=78`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`).

## Claude, before MOTION (SDO reads and FD only)

SDO upload 1000h to IDs 1-15 on `vcan0` and `vcan1` (30 requests): one reply, ID 6 on `vcan0`:

```
(1792033718.491324) vcan0 586#4300100092010200
```

07-23/24/25 (3007h:17h/18h/19h) of ID 6 = 0/0/0, i.e. defaults +-12.5 rad, +-65 rad/s, +-18 Nm. This differs from
the ID 6 read on 2026-09-30 (32/0/600), so this desk motor is a different unit with the same ID.

```
(1792033760.595972) vcan0 586#4B07301700000000
(1792033760.801276) vcan0 586#4B07301800000000
(1792033761.007007) vcan0 586#4B07301900000000
```

Driver `FD_ONLY` (Claude, 11:09-11:10) with safe polling: 25 FD, 25 replies; position -1.3151 rad.
`node6_cli preflight` refused `vcan0` ("vcan0 has no active bitrate"), so no preflight JSONL was written.

## Operator run, MOTION (11:17-11:22)

First attempt (before 11:17) failed with `motor is offline; fresh feedback is required`: the bridge was not running,
so the FDs never reached the board. Bridge restarted, driver restarted, then (operator terminal, pasted):

- `/motor_status`: `tx_policy: MOTION`, `online: true`, `position_rad: -1.3151369497215217`, no fault.
- `/motor/enable` RR_hip: `success=True, message='Enable requested; actual servo state is not reported by MIT feedback.'`
- `/motor/set_command` position -1.26 (+3 deg), kp 10, kd 0.5: `success=True, message='Command validated and staged for the cyclic scheduler.'`

Claude read-only checks during the hold (11:19): MIT frames at 50 Hz, every frame answered, error code 0;
target raw 0x7318 = -1.260 rad, feedback 0x7291 = -1.3117 rad, torque about +0.45 Nm. With kp 10 the joint stopped
about 0.052 rad short of the target (friction; it moved about 0.2 deg).

```
(1792034342.062741) vcan0 006#73187FF0511997FF
(1792034342.063630) vcan0 016#0672917FF833211D
```

Operator then re-sent -1.26 with kp 20 (11:20:24), ran the 6b over-step command, the 20 Hz `ros2 topic pub`
(11:21:01-11:21:36) and Disable (11:21:49). Driver log (`~/.ros/log/python3_916957_1792034225081.log`, verbatim):

```
[INFO] [1792034225.163897003] [dexmart_motor_driver]: Motor CAN interface vcan0 present: connected
[INFO] [1792034225.169745153] [dexmart_motor_driver]: Motor CAN bus vcan0 healthy: vcan0 virtual CAN (no controller state), link=UP; TX authorized (MOTION)
[INFO] [1792034225.246252653] [dexmart_motor_driver]: Motor driver ready: backend=socketcan, interface=vcan0, slots=12, control_rate=50 Hz
[WARN] [1792034306.606138216] [dexmart_motor_driver]: command stale: RR_hip holding position at p=-1.2600 rad (no command for 0.35 s)
[INFO] [1792034424.846568544] [dexmart_motor_driver]: command resumed for RR_hip after 118.24 s
[WARN] [1792034425.205928479] [dexmart_motor_driver]: command stale: RR_hip holding position at p=-1.2600 rad (no command for 0.37 s)
[INFO] [1792034461.445930238] [dexmart_motor_driver]: command resumed for RR_hip after 36.24 s
[WARN] [1792034496.465932547] [dexmart_motor_driver]: command stale: RR_hip holding position at p=-1.2600 rad (no command for 0.37 s)
[INFO] [1792034509.006120141] [dexmart_motor_driver]: RR_hip left hold: disabled after 12.54 s
```

After Disable (Claude, 11:22): `requested_enable: false`, `position_rad: -1.254863813229571` (kp 20 reached the
target within 0.005 rad), only 5 Hz FD polling on the bus:

```
(1792034530.966801) vcan0 006#FFFFFFFFFFFFFFFD
(1792034530.967716) vcan0 016#0673267FF841221D
```

## Result

- OBSERVED (hardware, desk motor): Enable accepted; one MIT command via `/motor/set_command` moves the joint
  (kp 20 reached a +3 deg target; kp 10 stalled on friction); 20 Hz `/motor_commands` accepted; after the stream
  stops the driver holds the last position (`command stale ... holding`); Disable leaves the hold and only FD is sent.
- NOT RECORDED: the 6b reply text (`exceeds max_position_step_rad` expected; a rejected command is not logged by the
  driver); the rotation direction seen from the shaft; whether the shaft turned freely by hand after Disable.
- UNVERIFIED: 5.7 on the dog (loaded joints), on the IPC (ROS 2 Humble), on any motor other than this desk unit.
