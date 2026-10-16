# 2026-10-16 AAEON ROS 2 driver CiA402 FL_calf single step (hardware, operator ran every motion call)

**Category:** hardware. The operator ran every service call in their own SSH session on the AAEON and pasted the output; Claude read it. Claude's own calls on the IPC were read-only plus `/motor/safe_feedback_poll` (SDO reads, operator approved).

## Conditions

- AAEON BOXER-8652AI-B1, ROS 2 Humble, bundle `itri-delivery-20261014-23-g623dd25-20261016` (code = `f81adc8`, after the review rework: stops re-sent until 6041h confirms, Enable verified by 6041h).
- `/etc/dexmart/robot.env`: `MOTOR_TX_POLICY` set by the operator to the motion policy; `MOTOR_PROTOCOL` unset (default cia402); `MOTOR_CAN_INTERFACES=FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12`.
- IMU and both SOULDE boards on the IPC. Safe poll on: `online_count: 10` (RR 1-3, FR_hip 4, RL 7-9, FL 10-12; FR 5, 6 not mounted). Dog raised (operator).
- IPC clock wrong (journal shows Oct 15); times below are laptop time, approximate.

## Steps and replies (verbatim from the operator's terminal)

| Step | Reply / reading |
|---|---|
| `/joint_states` before | FL_calf not captured (the command Claude gave cut the output after FL_thigh); the read-only check about 5 min earlier showed −0.1559 rad |
| `/motor/enable FL_calf true` | `success=True, message='Enable done; 6041h reports operation enabled.'` |
| `/motor/set_command` POSITION −0.106 | `success=True, message='Command validated and staged for the cyclic scheduler.'` |
| `/motor/enable FL_calf false` | `success=True, message='Disable; stop owed: controlword 0x00/0x02 queued and re-sent every 0.1 s until 6041h confirms the drive off …'` |
| `/motor/e_stop true` (afterwards) | `success=True, message='Software E-stop latched, targets cleared; no stop owed by this node: 6041h confirmed the drive off, or this node never enabled it.'` |
| `/motor/e_stop false`, safe poll on, `/joint_states` | FL_calf **−0.10605** rad (target −0.106) |

All nine joints after the run: FL 0.2985 / −0.2113 / −0.1061; RL −0.0388 / 0.3425 / 0.2126; RR −0.0580 / 0.4199 / 0.2804 rad.

## Conclusions (limited to these conditions)

- Enable on the IPC returned only after 6041h read operation enabled; the position target was reached (error 0.00005 rad, read after the stop).
- After Disable the drive was armed; the later E-stop reply reported no stop owed, i.e. the armed set was empty, which the runtime clears only after 6041h reads an off state.

## Not verified

- Direction and size of the movement as seen on the leg (operator did not report); whether the calf dropped after Disable.
- The FL_calf reading between the move and the Disable (not captured).
- RL and RR readings differ from the read-only check about 5 min earlier by up to 1.14 rad (RL_hip 1.026 → −0.039, RR_hip −1.200 → −0.058); cause `UNKNOWN` (legs moved by hand was not reported). Only FL_calf was enabled.
- SSH over the wired link dropped mid-session again (`ros2 topic echo --once` hung while the E-stop had stopped polling and the link was down).
