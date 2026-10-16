# Robot Linux ROS 2 Acceptance Plan

**Current driver acceptance priority:** ROS 2 architecture, Raw MIT PJI106 motor control for 12 logical joints, HI14 CANopen TPDO receive/decode, and an operator GUI integrated above the ROS drivers. The hardware inventory also reports a CANopen LiDAR and three USB RealSense D435f cameras; their integration is not part of the current motor/HI14 implementation milestone. No Radar subsystem is in scope.

## Confirmed facts and remaining commissioning data

| Item | Status |
|---|---|
| Robot model count | 12 PJI106 / OMS2 joints; retain 12 configuration slots and 12-axis interfaces. |
| Current motor inventory and per-motor state | Not maintained here: see `docs/HANDOFF.md` §4 (which IDs answer, which slot is commissioned, what is `UNKNOWN`) and `docs/motor_can_params.md` (drive parameters read over CAN). Plan invariant: 12 configuration slots are kept even though fewer physical motors exist. |
| Raw MIT motor ID 6 | Manually verified on a bench (2026-09-24): command CAN ID `0x006`, feedback CAN ID `0x016`; FC/FD and cyclic MIT velocity movement were observed. Its manual travel envelope was recorded on 2026-09-29 (`docs/evidence/2026-09-29_id6_bench_joint_limits.md`); the source of the position-dependent stop (`JOINT_LIMIT_SOURCE_UNRESOLVED`) is still unknown. Its joint identity (`FR_calf`) is operator-stated, `UNVERIFIED`. |
| Motor bitrate | 1 Mbps was used on the confirmed single-motor bench setup. The final Robot Linux interface must be checked. |
| Motor runtime | Raw MIT CAN frames. No CANopen/CiA402/RPDO/TPDO motor runtime. |
| Motor 6 command regression | At 50 Hz, `v=+1 rad/s`, `Kp=0`, `Kd=1`, `tau_ff=0` encodes `7F FF 81 F0 00 33 37 FF`. Manual bench tests have demonstrated movement; the joint travel/limit behavior is unresolved. This does not validate the ROS 2 hardware TX path. |
| Supported motor feedback IDs | `0x01`–`0x0F`. Higher ID feedback is `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK`. |
| HI14 | Node ID 8; TPDO1–4 COB-IDs `0x188`, `0x288`, `0x388`, `0x488`; observed ~100 Hz each. Existing decoder is reused. |
| HI14 measurement | 2026-09-24 standalone RX-only Gate A at 500 kbps received TPDO1–4 at about 99.6–99.7 Hz each; rotation changed decoded orientation. No ROS-driver hardware validation was performed. |
| Interface assignment | Configurable. The earlier HI14 capture used `can0` while motors were unplugged. Final motor/IMU interface names are not fixed. |
| LiDAR and cameras | LiDAR is reported as CANopen; model, bitrate, Node ID, PDO mapping and data format are unknown. Three RealSense D435f USB cameras are reported present; ROS 2 integration has not started. No Radar is in scope. |
| Safety settings | Per-drive MIT PMax/VMax/TMax (`07-23/24/25`) were read for the nine present motors and copied into `config/motors.json` (`docs/motor_can_params.md`). Physical joint limits, direction and zero offset are commissioning evidence and exist only for slot 6 (manual bench, provisional). No value is invented or written to EEPROM. |
| ROS environment | ROS 2 Lyrical, Python 3.14, detected locally. No ROS upgrade was performed. |

## Architecture

```text
ROS-aware PySide6 GUI
       │ ROS topics / services
       ├───────────────────┐
       ▼                   ▼
Motor Driver Node      HI14 IMU Node
Motor Manager          Existing TPDO decoder
Safety validation      Host RX timestamping
50 Hz MIT scheduler    sensor_msgs/Imu conversion
MIT codec              
       │                   │
one SocketCAN owner   one RX-only SocketCAN owner
       │                   │
motor CAN, configurable   IMU CAN, configurable
       │                   │
PJI106 / OMS2 ×12      HI14 Node 8
```

The Python codec, model, safety and transport remain below ROS and can be tested independently. The GUI has no production CAN socket. The cyclic scheduler owns timing; ROS callbacks only validate/stage desired state. One socket is used per physical CAN bus, not per motor. A per-interface advisory file lock blocks concurrent DEXMART SocketCAN owners; unrelated external tools are not covered. The IMU driver receives broadcast TPDOs without adding NMT/SDO setup.

**Multiple motor buses (2026-09-30; offline/mock only, no hardware verification).** The operator reports the motors sit on two separate CAN buses (front and rear, up to 6 per expansion connector), plus the IMU on a third channel; which motor is on which bus is `UNKNOWN`. `MultiBusMotorRuntime` (`can_control/ros2/multibus_runtime.py`) holds one single-bus `MitMotorRuntime` per bus, so each bus keeps its own SocketCAN owner, scheduler, TX-policy fence, timeouts and bus-health gate. E-stop, reset and shutdown fan out to every bus. A bus fault stops only that bus by default (`bus_fault_policy=isolate`) or E-stops every bus (`all_stop`); which one is wanted for a standing robot is an open operator decision. `/motor_status` stays one message with aggregated bus fields; per-bus detail is in `/diagnostics` (`bus.<name>.*`). Motor IDs stay globally unique across buses.

**Command hold.** One `/motor/set_command` keeps a command fresh for `command_timeout_sec` (0.35 s). What happens after that is `command_timeout_action` (commit `71bc627`, 2026-10-13; mock/offline only, not yet run with torque on the robot):
- `hold` (default): a POSITION or RAW_MIT joint with kp > 0 keeps its last sent position (v=0, tff=0, same kp/kd) under torque until commands resume. The driver logs entry and exit and reports the joints in `/diagnostics` (`command_hold_joints`).
- `release`: the scheduler disables the motor (FD) after `command_timeout_sec`, the behaviour before 2026-10-13.
- VELOCITY joints and joints with kp = 0 are released (FD) on a command timeout under either setting.
- Feedback loss, faults, E-stop and Disable always release (FD).

The GUI re-sends a held command at 20 Hz (`command_hold.py`). A refused target falls back to the last accepted target and pauses after a second refusal within 1 s. Stop behaviour (operator decision 2026-10-14; GUI only, the driver is unchanged): a normal stop (Esc, 「這顆回零點」 for one joint, leaving live or pose mode, a page change) ramps every holding joint to URDF 0 rad at no more than 10°/s and keeps holding there until the next command. When 0 is outside a joint's limits the joint stops at the nearest limit; a joint without calibration holds in place. A new target during the ramp replaces it. A refused or timed-out Enable cancels only the joint that was not holding yet; the holding joints return to 0. Only the 「放掉力矩」 button (hold 1 s), F12 (software E-stop) and the physical E-stop release torque. On a lost `/motor_status` link or a stalled GUI, live and pose mode hold in place and send nothing; when the link is back the holding joints return to 0 by themselves. Lost feedback on one joint holds every joint in place and that joint is not returned. Closing the window returns the joints to 0 first (at most 30 s), then closes without Disable; the driver keeps holding (`command_timeout_action: hold`). Precondition: the dog hangs with its feet off the ground. Consequence: if the laptop or GUI link drops while a joint has torque, that leg stays stiff until the physical E-stop, power off, or reconnect plus 「放掉力矩」. Not verified on hardware: the return to 0 (direction, speed), Esc, 「放掉力矩」, the automatic return after a link loss, the close wait, and whether a held position survives a power cycle (`UNKNOWN`).

**Enable keep-alive (2026-09-30; offline only, drive response `UNVERIFIED`).** `enable_motor` checks feedback freshness and sends FC under one lock; since 2026-10-06 the FD-only safe poll keeps running and skips every motor that is enabled or has a staged command, so the other motors stay fresh (the drives answer only when polled; the 2026-09-30 version stopped the poll here, see `docs/PROJECT_MEMORY.md` §5). An enabled motor with no staged command sends nothing while its feedback is fresh; once the feedback is older than 0.1 s the driver re-sends FC at no more than `enable_keepalive_hz` (5 Hz default, 0 disables, MOTION policy only, `MitMotorRuntime._keepalive_locked`), and feedback older than `feedback_timeout_sec` disables the motor with a best-effort FD. The vendor documents do not specify feedback timing or the response to a repeated FC; Gate C must confirm it before it is relied on.

## ROS packages and topic/service contract

```text
ros2_ws/src/
├── can_control -> ../..       # Existing Python backend, ROS nodes and GUI
├── dexmart_msgs/              # Native ROS IDL command/status and service types
└── dexmart_bringup/           # Launch and mock-first parameters
```

| ROS name | Type | Meaning |
|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | Only fresh assigned feedback is published; no fabricated real-mode values. |
| `/motor_status` | `dexmart_msgs/msg/MotorStatusArray` | All 12 configured slots, detected IDs, requested state, freshness, faults, limits and CAN health. Servo state remains unknown. Per slot `frame_active`/`direction`/`zero_offset`/`mapping_confirmed`: when `frame_active` is true, position, limits, targets, velocity and torque in the message are already joint coordinates (`q = direction*(p_raw - zero_offset)`) and `/motor/set_command` takes joint coordinates too; a client must not convert again. Unset frame: `frame_active` false, `direction` 0, `zero_offset` 0.0, values are raw. |
| `/motor_commands` | `dexmart_msgs/msg/MotorCommandArray` | Desired commands; every entry is checked below ROS at the motor safety boundary. |
| `/imu/data` | `sensor_msgs/msg/Imu` | Acceleration mg→m/s², angular velocity deg/s→rad/s, quaternion WXYZ→ROS XYZW. |
| `/imu/euler` | `geometry_msgs/msg/Vector3Stamped` | Debug Euler XYZ in degrees. |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Rates, age, error/drop counters, stale/fault/E-stop and quaternion norm. |

Motor services: `/motor/enable`, `/motor/set_command`, `/motor/e_stop`, `/motor/discover`, `/motor/safe_feedback_poll`, `/motor/set_mapping`. `Set Zero` is not exposed. The Disable and E-stop replies say whether FD went out (`FD 未送出` when RX_ONLY blocks it, the bus is not transmit-ready, or the send failed and is being retried); an explicit Disable always sends FD, at most 10 Hz per ID, and one that cannot go out is sent when the bus is ERROR-ACTIVE again. `/diagnostics` of the motor node carries `fd_pending_ids`, `armed_ids` (IDs sent FC with no FD since) and `transmit_ready`. Under `motor_protocol=cia402` the replies name controlword 0x00/0x02 instead of FD: `pending` while the stop is re-sent until 6041h confirms the drive off, `Disable not sent` when the policy or the bus blocks it (the GUI treats both `FD 未送出` and `Disable not sent` as not sent). Motor configuration persistence is local JSON only; no drive EEPROM writes are performed.

## Defaults and safety boundary

- `backend=mock`; real hardware is never auto-selected.
- CAN interfaces default blank. Bitrates default to motor 1,000,000 and IMU 500,000. HI14 node ID defaults 8. Control rate defaults 50 Hz.
- `motor_tx_policy=RX_ONLY`: real SocketCAN may be opened for RX and interface diagnostics, but every transmit path including shutdown is blocked.
- `FD_ONLY`: central transport fence permits exactly `FF FF FF FF FF FF FF FD`; no FC, FE or MIT command payload can pass.
- `MOTION`: explicit transmit policy for a separately authorized motion gate. Enable/command still require configured slot, `mapping_confirmed`, fresh feedback, no fault, limits and non-latched E-stop.
- Enter Motor Mode is a deliberate Enable service action. Movement is a separate command. Enable never reuses a stale target.
- Position target initialization uses current position. NaN/Inf and all unconfigured/out-of-range safety values are rejected.
- Feedback faults latch, clear desired state and block new movement. Missing IDs remain unassigned. Actual enable status is not inferred from feedback.
- E-stop is software-only. Under RX_ONLY it clears and latches software state but cannot send FD; the GUI reports that distinction. It does not replace physical E-stop.
- No interface configuration, `sudo`, EEPROM/drive-parameter writes, zeroing or CANopen IMU configuration occurs at startup.
- Node parameters are read once at startup and then read-only; `ros2 param set` is rejected instead of being silently ignored (a runtime change of `motor_tx_policy` never takes effect either way).

### Motor configuration (`config/motors.json`)

Twelve slots, `slot_index` 1–12. Slots 1–10 are named `{leg}_{joint}` (`FL/FR/RL/RR` × `hip/thigh/calf`, inner to outer; as of 2026-10-08 the file holds RR 1–3, FR 4–6, RL 7–9, FL 10–12; `default_motor_configs` makes all twelve generic `Joint NN`). Per slot:

- `motor_id` — CAN node ID (command `0x00N`, feedback `0x01N`), or null when no motor is assigned. IDs are globally unique across buses.
- `enabled_in_config` — the only gate that lets the driver Enable or command the slot. `mapping_confirmed` records that the physical joint identity was verified; `enable_motor` refuses a slot without it (since 2026-10-05). `/motor/set_mapping` only changes `motor_id`/`joint_name` and always writes `mapping_confirmed` false; the operator confirms wiring by editing the file.
- `min_position`/`max_position`/`max_velocity`/`max_torque`/`max_kp`/`max_kd` — safety limits in the **raw** motor position frame. Null means uncommissioned: every command is rejected and Enable is refused (all six must be non-null). `VELOCITY` commands must have `kp` 0 and are also bounded by the position limits (feedback must be inside them; at a boundary no command may push outward).
- `mit_p_max`/`mit_v_max`/`mit_t_max` — the drive's MIT quantization ranges (`07-23/24/25`, from a CAN read or an A_HMI export). The runtime encodes and decodes with them; null means unread and refuses Enable and commands instead of assuming a default.
- `direction`/`zero_offset` — joint frame `q = direction*(p − zero_offset)` used for `/joint_states` and joint-frame commands. They must be set together; both null = identity. Limits are not transformed.
- `bus` — optional bus name for `motor_can_interfaces`; unset means the single motor bus.

Derived or provisional values never go into this file: `can_control/joint_frame_derivation.py` writes them to `config/motors.derived_proposal.json` and leaves unmeasured values `UNKNOWN_NEEDS_BENCH`. Which slots are filled at any time is recorded in `docs/HANDOFF.md` §4.

## GUI scope

Primary mode is ROS 2: subscribe to motor/IMU/diagnostic topics and issue commands/services only through the driver. The GUI has 12 slots, selected-motor controls, manual mapping/commissioning with feedback delta, HI14 telemetry, diagnostics, E-stop and English/Traditional Chinese selection. It labels MOCK, REAL CAN `RX_ONLY`, `FD_ONLY`, or `MOTION` policy. Temperature bytes are raw NTC values, not °C. Discovered CAN IDs do not imply physical-joint identity.

## Workspace build and mock run

```bash
source /opt/ros/lyrical/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
cd ..
ros2 launch dexmart_bringup system.launch.py backend:=mock start_gui:=true
```

The original offline test suite was removed during the 2026-09-25 workspace cleanup (last recorded: 144 passed on 2026-09-24). `tests/` was rebuilt from 2026-09-29 (offline, fake transports, no CAN; command in `CLAUDE.md`); the latest count is recorded in `docs/HANDOFF.md` §3. These are mock/offline results, not hardware acceptance.

The native IDL package avoids the installed Lyrical ROS adapter's non-ASCII source-path tuple corruption. Mock ROS nodes use literal feedback fixtures and do not open SocketCAN. The launch GUI is opt-in; launch defaults `start_gui=false` for headless operation.

## 12-motor commissioning status

The robot has 12 joints but fewer physical motors (no motor with ID 5, 11 or 12 exists; operator-stated, 2026-09-30). Nine motors (IDs 1–4, 6–10) answer on a bench bus and their drive parameters were read; their physical joint mapping is operator-stated and `UNVERIFIED`, and a duplicate-ID check with every motor on one bus has not been done. Whether the CAN expansion connectors have arrived and which motor sits on which bus are `UNKNOWN`; the current per-motor state is in `docs/HANDOFF.md` §4. Commissioning proceeds one motor at a time once full-bus wiring is available: confirm interface/state/bitrate; discover IDs under an approved gate; observe live position while manually moving one disabled joint; assign the observed ID to a generic slot; confirm direction, reference and mechanical/drive limits. Do not enable all motors together before individual verification.
## Hardware gates — ROS 2 hardware acceptance remains pending

Offline ROS implementation, builds, mock launch checks and tests are separate from the manual hardware work recorded on 2026-09-24. Standalone HI14 RX-only Gate A passed, and Motor 6 Raw MIT motion was manually observed outside ROS 2. The ROS 2 driver/GUI has not yet been validated against real motor CAN; these manual tests do not prove the ROS runtime path.

1. **ROS Gate A — RX only:** with confirmed motor/IMU interface names and a current TX fence stamp (`can_control/fence_stamp.py`), launch `backend:=socketcan`, `motor_tx_policy:=RX_ONLY`. Check interface counters/state in GUI/diagnostics, receive HI14 TPDOs and any passive motor feedback. This ROS-driver gate sends no CAN frame, including during shutdown. It is distinct from the completed standalone HI14 Gate A. Covered by the operator's standing permission of 2026-09-30 (no per-run approval).
2. **Gate B — disable-only discovery:** set `motor_tx_policy:=FD_ONLY` and explicitly invoke Discover. Verify every TX payload equals the fixed FD frame, and record discovered IDs. Optional safe polling stays at or below 10 Hz per ID and FD only. Covered by the same standing permission; before any FD, no motor may be holding a load, because FD releases torque.
3. **Gate C — single-motor ROS motion:** operator-only. Only after mechanical clearance/physical-stop plan and joint mapping/direction/limits are verified, and a separate operator approval is given may `motor_tx_policy:=MOTION` be considered. Start with one commissioned motor; require explicit Enable and then explicit movement. A manually successful vector is regression evidence, not an approved default command.
4. **12-motor commissioning:** the CAN expansion connector must first arrive. Discover and commission one ID/joint at a time; only after unique IDs and per-joint identity/mapping/direction/limits are verified may multi-motor behavior be considered. Current inventory does not establish 12 motors connected to one bus. With several motor buses, every gate above is run per bus, and the IMU channel is gated separately. Every motion step is operator-only.

Gate procedure notes (2026-09-30, after the first ROS Gate A run): run every hardware gate in its own ROS domain (`ROS_DOMAIN_ID` unused by any other session, `ROS_LOCALHOST_ONLY=1`) and confirm `ros2 node list` shows only the gate's nodes before recording; a mock launch from another session on the default domain corrupted the first Gate A round. Record the bus with error frames enabled (`candump -L 'can0,0:0,#FFFFFFFF'`) from before the launch, so a controller state change is captured with its cause. A motor powered on while the driver listens announces itself with its CANopen boot-up frame (`0x700+ID`, data `00`), which proves presence and ID with zero TX. Whether an idle drive sends MIT feedback unsolicited is `UNKNOWN`; the `/joint_states`-against-bench check is therefore part of Gate B (safe poll) unless a Gate A run happens to receive feedback. `docs/checklists/ros_gate_a.sh` implements this sequence. `/motor_status.bus_error_count` is 0 when the adapter reports no counter; `/diagnostics` distinguishes `unknown`.

The offline ROS implementation is complete for the current R1–R5 scope. The standalone HI14 and manual Motor 6 hardware results above are separate from ROS 2 driver acceptance. Gates A and B are covered by the operator's standing permission of 2026-09-30, which is limited to operations that cannot make a motor run (`docs/PROJECT_MEMORY.md`). Stop before Gate C and any other motion: each needs explicit operator approval, and the Motor 6 joint-limit behavior must be resolved before another movement test.

## CiA402 protocol (2026-10-16, offline only)

- Parameter `motor_protocol` (launch argument of the same name): `cia402` (default) or `mit` (the previous Raw MIT path, `MitMotorRuntime`, unchanged). The class is picked in `multibus_runtime.motor_protocol_class`; the CiA402 runtime is `can_control/ros2/cia402_runtime.py`.
- CiA402 parameters in `system.yaml`: `cia402_inc_per_output_rev` 180000 (UNVERIFIED, desk eyeball), `cia402_sdo_timeout_sec` 0.05, `cia402_profile_velocity_inc_s` 1000, `cia402_profile_accel_inc_s2` 2000.
- Per-slot calibration in `config/motors.json` (optional, null = not calibrated): `cia402_inc_at_mit_zero` (6064h reading at MIT raw p = 0) and `cia402_inc_sign` (±1). The rest is the MIT calibration. Enable and POSITION are refused, with the missing field named, unless the slot has `mapping_confirmed`, `enabled_in_config`, the MIT calibration (direction, zero_offset, min/max_position, max_velocity, max_torque, max_kp, max_kd, mit_p/v/t_max) and both cia402 fields.
- TX fence (`frame_allowed`, full matrix in `tests/test_tx_policy_fence.py`): RX_ONLY blocks everything. FD_ONLY passes SDO expedited uploads only (COB 0x601–0x67F, data[0] 0x40). MOTION also passes expedited downloads (0x23/0x2B/0x2F) to 6040h, 6060h, 607Ah, 6081h, 6083h and 6084h. NMT, SYNC, PDO, FD, FC, FE and MIT frames are refused under every policy.
- Offline only: the enable sequence, the 607Ah/0x3F set-point handshake and the rad-to-inc scaling are not verified on hardware.
