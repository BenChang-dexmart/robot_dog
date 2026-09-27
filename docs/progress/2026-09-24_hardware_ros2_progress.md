# 2026-09-24 Engineering Progress

> This is a status snapshot for 2026-09-24. It combines repository evidence with the operator's reported bench observations. Hardware results are not ROS 2 end-to-end acceptance results. No CAN interface was opened and no CAN frame was sent while preparing this document.

## 1. Executive Summary

- ROS 2 R1–R5 offline/mock implementation is reported complete. The repository contains the motor/HI14 nodes, ROS-aware GUI, launch/configuration and offline tests. The latest recorded colcon build completed all three packages successfully.
- HI14 CANopen TPDO1–4 receive/decode passed a separate physical RX-only Gate A on `can0` at 500 kbps, with the motors disconnected.
- PJI106/OMS2 Motor ID 6 has passed manual Raw MIT CAN communication and has shown physical velocity-driven motion, including a reported 60 RPM command at one joint position.
- A joint-position-dependent stop/lock behavior remains unexplained. `JOINT_LIMIT_SOURCE_UNRESOLVED` is a commissioning blocker. Do not increase speed, Kd or torque feedforward before the joint range and stop behavior are understood.
- The 12 motor modules are now reported present in the hardware inventory. The CAN expansion connector has not arrived, so 12-node discovery, duplicate-ID checking and simultaneous-bus operation remain blocked.
- This work log does not mark the production ROS 2 motor path as hardware-validated. The recorded physical motor tests used manual CAN commands; they were not issued by the ROS 2 driver or GUI.

## 2. ROS 2 Current State

### Repository implementation

The primary runtime architecture is:

```text
PySide6 GUI
    ↓ ROS 2 topics / services
Motor Manager + Safety ───── HI14 ROS 2 Driver
    ↓                             ↓
MIT codec / scheduler         HI14 TPDO decoder
    ↓                             ↓
SocketCAN motor bus           SocketCAN IMU bus
```

The production GUI uses ROS 2 and does not own the production CAN socket. Direct CAN UI/CLI functionality is commissioning/debug functionality. Motor runtime is Raw MIT, not CANopen CiA402/RPDO/TPDO. HI14 reception uses CANopen TPDOs without NMT/SDO configuration.

The workspace is `ros2_ws/`. It contains three colcon packages: `can_control` (a symlink to the reusable project package), `dexmart_msgs`, and `dexmart_bringup`. The recorded development environment is ROS 2 Lyrical with Python 3.14. Build logs from the prior primary checkout recorded return code 0 for all three packages; those generated logs were removed during the 2026-09-25 workspace cleanup and do not prove that this handover copy has been rebuilt.

Implemented offline/mock capabilities include 12 generic motor slots, configurable interfaces/bitrates, Raw MIT feedback routing, cyclic scheduler (50 Hz default), command timeout, stale/fault handling, E-stop latch, mock/SocketCAN backend selection, ROS GUI pages, diagnostics and HI14 message conversion. The configured motor TX policy defaults to `RX_ONLY`; launch backend defaults to `mock`.

### ROS interfaces

| Name | Type | Current role |
|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | Fresh feedback from assigned/online joints; missing real feedback is not synthesized. |
| `/motor_status` | `dexmart_msgs/msg/MotorStatusArray` | 12-slot state, feedback freshness, errors and bus status. |
| `/motor_commands` | `dexmart_msgs/msg/MotorCommandArray` | Desired motor state, validated below the ROS API boundary. |
| `/imu/data` | `sensor_msgs/msg/Imu` | HI14 acceleration, angular rate and quaternion. |
| `/imu/euler` | `geometry_msgs/msg/Vector3Stamped` | Euler debug telemetry in degrees. |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Motor/IMU rates, freshness, counters and faults. |

Motor services in the source include `/motor/enable`, `/motor/set_command`, `/motor/e_stop`, `/motor/discover`, `/motor/safe_feedback_poll` and `/motor/set_mapping`.

### Offline verification status

- The operator-provided prior status is **144 offline tests passed**. A static AST inventory at that time found 144 `test_` methods across 17 modules. The test sources were removed during the 2026-09-25 workspace cleanup; this is a historical result, not a rerunnable suite in the current copy.
- The operator-provided prior mock launch check reported `/joint_states` and `/imu/data` data and clean shutdown. The raw launch transcript is not stored with the repository evidence.
- This documentation-only pass did not run unit tests, launch files or hardware checks.
- ROS 2 motor-to-hardware operation remains **NOT_STARTED**. Manual Raw MIT CAN testing below does not validate the ROS 2 TX path.

## 3. HI14 CANopen Hardware Validation

**Gate A: PASS (standalone RX-only validation).** The test used `can0` at 500 kbps while the motors were unplugged. This is not the final simultaneous bus assignment.

| Item | Recorded result |
|---|---|
| Device | HI14, CANopen Node ID 8 |
| CAN state | UP / ERROR-ACTIVE; bitrate 500,000 bit/s |
| TPDO1 | COB-ID `0x188`, DLC 6, acceleration |
| TPDO2 | COB-ID `0x288`, DLC 6, gyroscope/angular velocity |
| TPDO3 | COB-ID `0x388`, DLC 6, Euler angles |
| TPDO4 | COB-ID `0x488`, DLC 8, quaternion source order WXYZ |
| Capture/rate | Approximately 12.16 s; each TPDO approximately 99.6–99.7 Hz |
| CAN health | RX/TX errors 0; dropped 0 |
| TX check | TX packet counter was 101 before and after the GUI RX-only capture |
| Physical response | Rotating the IMU produced changing orientation/gyro/acceleration; quaternion norm approximately 1 |
| Prohibited actions | No NMT, SDO, configuration write or CAN TX |

Existing image evidence is in [`hi14_canopen_gate_a.png`](../evidence/hi14_canopen_gate_a.png) and [`hi14_canopen_gate_a_rotation.png`](../evidence/hi14_canopen_gate_a_rotation.png). The raw 12.16-second frame capture is not present in the current evidence directory; detailed duration/rate values are recorded from the operator-provided test result.

ROS conversion implemented offline:

- Acceleration: `m/s² = mg * 9.80665 / 1000`.
- Angular velocity: `rad/s = deg/s * pi / 180`.
- Source quaternion WXYZ maps to ROS fields `x=X`, `y=Y`, `z=Z`, `w=W`.
- Timestamp is host RX/ROS time; the TPDO format provides no sensor-origin timestamp. `frame_id` is configurable and currently uses placeholder `imu_link`.
- No axis remapping, mounting transform, calibration or body-frame claim is made.

Reported decoded example: acceleration `(1, 16, 998) mg`; angular velocity `(0, -0.3, 0) deg/s`; Euler `(-0.12, 0.93, 0.70) deg`; quaternion `(0.9996, 0.0082, -0.0010, 0.0061)` in WXYZ order.

## 4. Raw MIT Motor 6 Hardware Validation

### Identified device and bus

| Item | Confirmed/read back |
|---|---|
| Joint module / drive | PJI106 / OMS2; read identity `01-OMS2C-N015RE`, HW `02`, FW `OMS2MD1V100b 2026070210T11` |
| Motor ID | `6` (`09-19=6`) |
| Runtime mode | Raw MIT; readback `01-11=6` |
| CAN path | CAN selection readback `09-32=1` |
| Bitrate | `09-22=4`, corresponding to 1 Mbps per the parameter reference |
| Bench interface | `can0`, 1 Mbps; development adapter used `gs_usb` |
| Command CAN ID | `0x006` |
| Feedback CAN ID | `0x016` |

The exact device/parameter reads are preserved in [`2026-09-24_node6_sdo_preflight.jsonl`](../evidence/2026-09-24_node6_sdo_preflight.jsonl) and [`2026-09-24_user_connected_node6_readonly_sdo.jsonl`](../evidence/2026-09-24_user_connected_node6_readonly_sdo.jsonl). Safety parameter reads are in [`2026-09-24_user_connected_mit_safety_params.jsonl`](../evidence/2026-09-24_user_connected_mit_safety_params.jsonl). These records contain read-only SDO uploads; no EEPROM parameter writes are recorded.

### Raw MIT communication

- Exit Motor Mode (FD) on ID `0x006` produced a valid feedback response on `0x016`; an operator-provided example was `06 AE D1 7F F8 10 25 21`. Byte 0 `0x06` decodes as error code 0 and motor ID 6.
- Enter Motor Mode (FC) was sent explicitly during a separate manual test, followed by feedback with error code 0.
- Set Zero (FE) was not used.
- Raw MIT feedback and command behavior has been exercised outside the ROS 2 driver. Feedback error code 0 does not independently prove servo enable state.

## 5. 60 RPM Motion Test

MIT velocity-style control used `Kp=0`, `Kd=1.0`, and `tau_ff=0`, following the documented MIT control law. The earlier 50 Hz baseline command was `v_des=+1 rad/s`, payload `7F FF 81 F0 00 33 37 FF`.

An approximately 2-second run of 100 frames at approximately 50 Hz was reported. Feedback position changed from raw `0xAEC7` to `0xAF23`, approximately `+0.035 rad` (about 2 degrees). This is evidence of small real movement, not a safe-range certification.

A later brief 60 RPM test used:

- `60 RPM = 1 rev/s ≈ 6.283 rad/s`.
- `Kp=0`, `Kd=1.0`, `tau_ff=0`.
- Approximately 10 cyclic frames over 0.2 s, with explicit FC before and FD after.
- Reported payload: `7F FF 8C 50 00 33 37 FF`.

At one joint position, the response was small (a light click and slight position change). After the operator manually moved the joint to another position, the same 60 RPM command produced clearly visible, fast physical movement. This demonstrates that the Raw MIT velocity path can produce motion and that the response depends on joint position. The physical joint identity, direction and exact angles remain unknown.

An additional short repeat immediately before this documentation request sent FC, 25 copies of the `+1 rad/s` payload at 20 ms intervals, then FD. Read-only `ip -details -statistics link show can0` results before/after were:

| Counter/state | Before | After |
|---|---:|---:|
| Interface / bitrate / CAN state | UP / 1 Mbps / ERROR-ACTIVE | UP / 1 Mbps / ERROR-ACTIVE |
| TX packets | 128 | 155 |
| RX packets | 4,841,431 | 4,841,485 |
| RX errors/drops | 0 / 0 | 0 / 0 |
| TX errors | 0 | 0 |
| Historical error-pass / bus-off counters | 468 / 37 | 468 / 37 |

The TX increase of 27 corresponds to FC + 25 MIT frames + FD. The `+1 rad/s` repeat's visual motion result was not reported before this documentation request; treat that specific repeat's physical motion outcome as **UNKNOWN**. The historic error-pass/bus-off values are cumulative counters, not the live state; the live state at both snapshots was ERROR-ACTIVE.

## 6. Joint Limit Behavior Investigation

**Issue: `JOINT_LIMIT_SOURCE_UNRESOLVED`.** The operator reported that the joint can be moved by hand while disabled, but reaches a particular angle where it feels locked in one direction. At some positions MIT commands produce a click/torque response and little movement; at another position the same velocity command produces visible motion.

Possible explanations remain open: a mechanical stop, drive-side software limit, IO mapping/NET-IO behavior, MIT PMax/protection behavior or another parameter. None has been established.

Read-only drive-parameter evidence available in the repository:

| Parameter | Captured value | Interpretation / limit |
|---|---:|---|
| `03-05` Digital Duty | 100 | Raw readback; its role as the cause of the observed stop is **UNVERIFIED**. |
| `05-30` MIT Mode Protection | 1 | Raw readback; the parameter reference defines bit 0 as position protection enable. It does not identify the observed stop source. |
| `07-23` MIT_PMax | 32 | Raw readback. Existing parameter notes interpret this as ±3.2 rad; it is not a commissioned joint range. |
| `07-24` MIT_VMax | 0 | Raw readback; the referenced default behavior is ±65 rad/s. Not a robot safe limit. |
| `07-25` MIT_TMax | 600 | Raw readback; existing parameter notes interpret this as ±60 Nm. Not a robot safe limit. |

During the reported movement tests, feedback byte 0 remained `0x06` (error code 0, motor ID 6); no PMax fault code `0x6` was reported. This does not exclude a mechanical stop, an unreported software limit, or an IO/drive-side limit. A historical feedback position near 4.59 rad and the parameter-note interpretation of PMax ±3.2 rad are not reconciled; the exact relation to the zero/reference and the current drive limit remains **UNRESOLVED**.

The raw Digital Duty value and the position-dependent movement observations do not establish Digital Duty as the primary cause. Do not change these settings during startup or use EEPROM writes as a debugging step.

## 7. Current Hardware Inventory

| Subsystem | Current record | Commissioning status |
|---|---|---|
| Robot compute | Linux computer used for development/bench testing. Exact production Robot Linux model, serial and kernel inventory: **UNKNOWN**. | Not fully inventoried. |
| Joint modules | 12 PJI106/OMS2 motors reported present in the current equipment inventory. | Motor CAN expansion connector has not arrived; full-bus connection/discovery is not yet possible. |
| Motor IDs | Motor ID 6 confirmed. Other 11 IDs are **UNKNOWN**. | Not all discovered. |
| Physical mapping | Motor 6 to physical leg/joint: **UNKNOWN**. | Not commissioned. |
| HI14 | Node 8, CANopen; tested at 500 kbps. | Standalone RX-only Gate A passed. |
| LiDAR | Current hardware information says CANopen. Vendor/model, interface, bitrate, node ID, object dictionary, PDO mapping/data format and rate are **UNKNOWN/TBD**. | ROS 2/CAN integration not started. |
| Cameras | Intel RealSense D435f ×3, USB, per current hardware inventory. | Formal ROS 2 integration not started. |
| Radar | None in current robot scope. | Do not plan or refer to a radar subsystem. |

## 8. CAN Bus Architecture Notes

- Motor 6 bench path: Linux → USB-CAN `gs_usb` adapter → SocketCAN `can0` at 1 Mbps → Raw MIT → OMS2/PJI106. `gs_usb` is the development/commissioning adapter, not a production dependency.
- HI14 Gate A used `can0` at 500 kbps while the motors were unplugged. This does not establish simultaneous operation or a final interface assignment.
- Motor and HI14 bitrates are 1 Mbps and 500 kbps respectively; they cannot share the same physical Classical CAN bus at those settings. Final interface names remain configurable; `can0`/`can1` are not permanent assignments.
- Production direction remains ROS 2 driver → SocketCAN → configurable Linux CAN interface → hardware. Native/onboard CAN connector deployment and exact physical bus assignment are **UNKNOWN**.
- Keep identifiers distinct: `motor_id`, `canopen_node_id`, and `can_arbitration_id`. Motor 8 would use MIT command/feedback IDs `0x008`/`0x018`; HI14 Node 8 uses TPDO IDs `0x188`, `0x288`, `0x388`, `0x488`. The numerical node IDs do not collide at arbitration-ID level, but the bitrate difference prevents sharing one bus as currently configured.

## 9. Verified / Unverified Matrix

Only the requested status vocabulary is used in the status column.

| Item | Status | Evidence / remaining boundary |
|---|---|---|
| ROS 2 mock architecture | IMPLEMENTED_OFFLINE | Three packages, launch/config, nodes and GUI are in the workspace; no real ROS-to-motor CAN acceptance. |
| 12 motor modules in equipment inventory | OBSERVED | Operator reports all 12 present; expansion connector pending, so this is not a bus discovery result. |
| HI14 TPDO decode | VERIFIED | Existing decoder/tests and supplied hardware capture. |
| HI14 physical RX-only Gate A | VERIFIED | `can0`/500 kbps, TPDO1–4, approximately 100 Hz, TX counter unchanged. |
| Motor 6 Raw MIT communication | VERIFIED | Command ID `0x006`, feedback ID `0x016`, valid feedback. |
| Motor 6 FC | VERIFIED | Explicitly sent; normal feedback observed. Actual enable state is not independently reported by feedback. |
| Motor 6 FD | VERIFIED | Explicitly sent; subsequent feedback observed. |
| Motor 6 cyclic MIT command | VERIFIED | Repeated 50 Hz Raw MIT frames were transmitted and feedback/activity observed. |
| Motor 6 50 Hz baseline | VERIFIED | 50 Hz manual command cycle used successfully. |
| Motor 6 60 RPM movement | OBSERVED | Approximately 6.283 rad/s command moved the joint visibly at one manually selected position. |
| Motor 6 high-speed physical movement | OBSERVED | Operator reported clearly visible fast movement at the alternate joint position. Speed/angle envelope is not commissioned. |
| Motor 6 reverse direction | UNVERIFIED | Negative-direction motion has not been physically verified. |
| Motor 6 physical joint mapping | UNKNOWN | No physical leg/joint identity is established. |
| 12-motor discovery | BLOCKED | CAN expansion connector not yet available; IDs beyond 6 unknown. |
| 12 motors on one simultaneous bus | BLOCKED | No full 12-node connection/unique-ID/bus test; connector pending. |
| Joint mechanical/software limits | UNRESOLVED | Position-dependent stop behavior has no confirmed source or safe range. |
| Joint zero/reference | UNKNOWN | Set Zero not performed; reference-to-mechanics not established. |
| LiDAR CANopen ROS integration | NOT_STARTED | CANopen is the reported interface family; device/protocol details unknown. |
| 3× D435f ROS integration | NOT_STARTED | Hardware reported present; ROS pipeline not commissioned. |
| Native CAN production deployment | UNKNOWN | Current bench uses gs_usb; production interface hardware and assignment TBD. |
| ROS 2 security/authentication | NOT_STARTED | No security policy or hardware-network validation recorded. |
| Motor ROS 2 hardware TX path | NOT_STARTED | Manual `cansend` tests do not validate the ROS 2 driver path. |

## 10. Known Issues

1. `JOINT_LIMIT_SOURCE_UNRESOLVED`: a position-dependent physical stop/lock has been observed; source and safe range are unknown.
2. `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK`: software supports runtime IDs `0x01`–`0x0F`; feedback encoding above `0x0F` remains ambiguous.
3. Motor 6 is the only confirmed motor ID. Its physical joint, direction, zero and mechanical/software limits are not commissioned.
4. Full 12-motor discovery is blocked by the missing CAN expansion connector.
5. 1 Mbps motor and 500 kbps HI14 tests were performed on one interface at different times with the other device disconnected; simultaneous buses are unverified.
6. LiDAR is reported CANopen, but all model-specific protocol and timing details remain unknown. No Radar subsystem is in scope.
7. The last short repeated +1 rad/s run's visual motion outcome is unknown; frame counters alone do not prove movement.

## 11. Hardware Blockers

- CAN expansion connector/cabling required to connect all 12 motors is not yet available.
- Motor IDs 1–5, 7–15 and all other applicable IDs have not been inventoried or duplicate-checked.
- No physical motor-to-joint mapping, positive/negative direction, zero, mechanical clearance or safe limits have been established, including for Motor 6.
- The observed joint stop must be identified before extending movement duration or raising velocity, Kd or torque feedforward.
- Production Robot Linux identity, native CAN hardware, final bus interface names and simultaneous Motor/HI14 topology are not recorded.
- LiDAR model/protocol details and D435f serial/port mappings are not commissioned.

## 12. Next Hardware Integration Steps

After the expansion connector arrives, and only under a separately approved on-hardware procedure:

1. Record actual Linux CAN interfaces, bitrate, state, adapter/physical bus mapping and CAN error/drop counters. Do not auto-configure the interface from the application.
2. Connect the 12-motor bus with power/motor safety conditions reviewed; first receive passively, then use only an explicitly approved FD-only discovery probe if feedback requires a request. Record all observed IDs; do not assume IDs `1..12`.
3. Check for duplicate IDs, no-response devices and bus errors. If IDs are unique, keep the motors connected; isolate a motor only to investigate a duplicate, missing response or wiring fault.
4. Commission one motor at a time. Select a generic Joint Slot, manually move one physical joint with the servo disabled, compare live feedback position deltas, and manually assign the ID. Confirm positive/negative direction and identify mechanical stops without approaching unsafe travel.
5. Establish verified zero/reference and conservative software limits from approved mechanical/drive information. Do not use Set Zero as routine debugging.
6. Record only commissioned fields in the ROS 2 YAML/configuration; keep all remaining IDs/mappings/limits `UNKNOWN` or `TBD`.
7. Validate the ROS 2 real-CAN RX path first. Validate ROS-driven movement only after the limit issue, safety fixture/physical stop plan, operator gate and single-motor limits are resolved.
8. Consider multi-motor operation only after every motor has individual identity/mapping/direction/limit evidence. Do not start by enabling 12 motors together.

## 13. Evidence / Commands Used

### Repository evidence

- Node 6 read-only SDO/identity and parameter evidence: [`2026-09-24_node6_sdo_preflight.jsonl`](../evidence/2026-09-24_node6_sdo_preflight.jsonl), [`2026-09-24_user_connected_node6_readonly_sdo.jsonl`](../evidence/2026-09-24_user_connected_node6_readonly_sdo.jsonl), [`2026-09-24_user_connected_mit_safety_params.jsonl`](../evidence/2026-09-24_user_connected_mit_safety_params.jsonl).
- HI14 screenshots: [`Gate A capture`](../evidence/hi14_canopen_gate_a.png) and [`rotation capture`](../evidence/hi14_canopen_gate_a_rotation.png). No raw HI14 frame log was found in the evidence directory.
- ROS build log: `ros2_ws/log/build_2026-09-24_17-20-56/`; each package job returned code 0.
- Motor movement observations and feedback deltas are operator-reported. A dedicated raw MIT movement JSONL/video artifact was not found in the repository.

### Historical manual CAN commands

The following commands are recorded to identify what was used in the manual bench tests. **They are historical evidence only, not a run instruction or hardware authorization. Do not copy/re-run them from this document.**

```bash
cansend can0 006#FFFFFFFFFFFFFFFD
cansend can0 006#FFFFFFFFFFFFFFFC
for i in $(seq 1 100); do
    cansend can0 006#7FFF81F0003337FF
    sleep 0.02
done
cansend can0 006#FFFFFFFFFFFFFFFD
```

The later 60 RPM test used payload `7F FF 8C 50 00 33 37 FF`, approximately 10 frames over 0.2 s, with explicit FC/FD around the test. The most recent short repeat used the `+1 rad/s` payload 25 times at 20 ms intervals, then FD; its pre/post counters are recorded in Section 5.

No Set Zero/FE or EEPROM write was performed as part of the reported motion tests. No hardware action was performed for this documentation update.

## 14. Safety Notes

- Motor 6 has demonstrated fast physical movement. Unmapped/unknown joint travel must not be treated as a safe test range.
- Do not extend high-speed tests or increase RPM, Kd or torque feedforward before the joint limit behavior is understood and a safe range is commissioned.
- Set Zero/FE is an explicit reference-changing operation, not a normal debugging command. It was not used today.
- Do not increase torque in an unknown mechanical range.
- Each future motion test requires a tested FD/disable path and an operator-defined physical stop plan. Software disable is not a physical emergency stop.
- Software E-stop does not replace a physical E-stop.
- Production GUI control stays above ROS 2; it must not independently own/send on the production CAN bus.
- Real backend startup must not enable or move a motor. `RX_ONLY` remains the default motor TX policy.
- EEPROM/drive parameters must not be rewritten at startup or as part of the runtime loop.
- CAN interface changes, parameter writes, Set Zero and additional movement tests are outside this documentation-only task.

## OUTDATED_INFORMATION_FOUND

| File / location | Old statement or implication | Current correct status | Safe to update now? |
|---|---|---|---|
| `README.md` hardware inventory | 9 motors available and 3 unavailable | Operator now reports all 12 modules in the equipment inventory. Full CAN connection/discovery is still blocked by the expansion connector. Updated. | Yes; documentation only. |
| `README.md` scope and limitations | LiDAR/radar listed together as outside scope; Radar implied in project inventory | LiDAR is reported CANopen, details unknown; no Radar in scope. Cameras/LiDAR are not ROS-integrated in this motor/HI14 milestone. Updated. | Yes; documentation only. |
| `docs/PROJECT_PLAN.md` inventory, commissioning and hardware-gate wording | 9/12 availability; manual motor/IMU tests described as not yet run | 12 modules are now reported present; standalone HI14 RX-only and Motor 6 Raw MIT physical tests have occurred. ROS 2 driver-to-hardware validation remains pending. Updated. | Yes; documentation only. |
| `docs/archive/task_list.md` M1/M3 current-state note | Robot Linux host still awaited; no MIT movement accepted | Linux bench work and physical Motor 6/HI14 testing have occurred; production host inventory and ROS hardware integration remain open. Updated. | Yes; documentation only. |
| `docs/archive/task_list.md` M12 and downstream HMI/acceptance text | EtherCAT Radar subsystem | No Radar; LiDAR is reported CANopen with details TBD. M12 Radar tasks are marked retired and LiDAR references corrected. | Yes; documentation only. |
| `docs/archive/T016-T021_DESK_FINDINGS.md` T021 snapshot | At that investigation snapshot no Enable/MIT movement had been tested | Later on 2026-09-24, manual Raw MIT/velocity movement was performed. Original snapshot is retained and annotated with a superseding link. | Yes; add a date-scoped note, preserve historical finding. |
| `docs/archive/BRINGUP_CHECKLIST.md`, `docs/archive/2026-09-23_mit_gsusb_bringup_research.md` | Historical `can0`, `gs_usb`, mode-0/no-motion state | These are explicitly dated/archived 2026-09-23 records; do not treat them as current status. No rewrite needed. | No; retain as historical evidence. |
| `config/motors.json` and development example | Generic `Joint 01` temporarily carries motor ID 6 | `mapping_confirmed=false`, `enabled_in_config=false`; no physical joint mapping is asserted. This status is called out in the README/log; config is not changed. | No; keep pending commissioning. |
| Production CAN interface/adapter | `can0`/`gs_usb` appear in bench evidence | Bench-only values; production CAN interface and native hardware remain unknown/configurable. README/project plan retain this distinction. | No source change; do not hard-code bench values. |
| Production GUI CAN ownership | Older single-motor notes describe a direct CAN panel | Current README and ROS GUI place production control above ROS 2; direct CAN remains commissioning/debug. No active production-path conflict was found. | No change needed beyond explicit status in this log. |

The repository search did not find a current configuration that hard-codes `can0` or requires `gs_usb` for production. Existing `system.yaml` leaves both CAN interface names blank. The old `can0`/`gs_usb` references are bench-specific or historical.
