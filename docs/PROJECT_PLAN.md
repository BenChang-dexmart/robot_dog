# Robot Linux ROS 2 Acceptance Plan

**Current driver acceptance priority:** ROS 2 architecture, Raw MIT PJI106 motor control for 12 logical joints, HI14 CANopen TPDO receive/decode, and an operator GUI integrated above the ROS drivers. The hardware inventory also reports a CANopen LiDAR and three USB RealSense D435f cameras; their integration is not part of the current motor/HI14 implementation milestone. No Radar subsystem is in scope.

## Confirmed facts and remaining commissioning data

| Item | Status |
|---|---|
| Robot model count | 12 PJI106 / OMS2 joints; retain 12 configuration slots and 12-axis interfaces. |
| Current motor inventory | Operator reports 12 PJI106/OMS2 motor modules. The CAN expansion connector is pending; connection/discovery of all 12 on one bus is not yet verified. |
| Raw MIT motor ID 6 | Manually verified on a bench: command CAN ID `0x006`, feedback CAN ID `0x016`; FC/FD and cyclic MIT velocity movement were observed. It is not mapped to a known leg/joint. |
| Motor bitrate | 1 Mbps was used on the confirmed single-motor bench setup. The final Robot Linux interface must be checked. |
| Motor runtime | Raw MIT CAN frames. No CANopen/CiA402/RPDO/TPDO motor runtime. |
| Motor 6 command regression | At 50 Hz, `v=+1 rad/s`, `Kp=0`, `Kd=1`, `tau_ff=0` encodes `7F FF 81 F0 00 33 37 FF`. Manual bench tests have demonstrated movement; the joint travel/limit behavior is unresolved. This does not validate the ROS 2 hardware TX path. |
| Supported motor feedback IDs | `0x01`–`0x0F`. Higher ID feedback is `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK`. |
| HI14 | Node ID 8; TPDO1–4 COB-IDs `0x188`, `0x288`, `0x388`, `0x488`; observed ~100 Hz each. Existing decoder is reused. |
| HI14 measurement | 2026-09-24 standalone RX-only Gate A at 500 kbps received TPDO1–4 at about 99.6–99.7 Hz each; rotation changed decoded orientation. No ROS-driver hardware validation was performed. |
| Interface assignment | Configurable. The earlier HI14 capture used `can0` while motors were unplugged. Final motor/IMU interface names are not fixed. |
| LiDAR and cameras | LiDAR is reported as CANopen; model, bitrate, Node ID, PDO mapping and data format are unknown. Three RealSense D435f USB cameras are reported present; ROS 2 integration has not started. No Radar is in scope. |
| Safety settings | Physical joint limits, direction, zero offset, drive Digital Duty, MIT PMax/VMax/TMax and MIT protection still require commissioning evidence. No value is invented or written to EEPROM. |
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
| `/motor_status` | `dexmart_msgs/msg/MotorStatusArray` | All 12 configured slots, detected IDs, requested state, freshness, faults, limits and CAN health. Servo state remains unknown. |
| `/motor_commands` | `dexmart_msgs/msg/MotorCommandArray` | Desired commands; every entry is checked below ROS at the motor safety boundary. |
| `/imu/data` | `sensor_msgs/msg/Imu` | Acceleration mg→m/s², angular velocity deg/s→rad/s, quaternion WXYZ→ROS XYZW. |
| `/imu/euler` | `geometry_msgs/msg/Vector3Stamped` | Debug Euler XYZ in degrees. |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Rates, age, error/drop counters, stale/fault/E-stop and quaternion norm. |

Motor services: `/motor/enable`, `/motor/set_command`, `/motor/e_stop`, `/motor/discover`, `/motor/safe_feedback_poll`, `/motor/set_mapping`. `Set Zero` is not exposed. Motor configuration persistence is local JSON only; no drive EEPROM writes are performed.

## Defaults and safety boundary

- `backend=mock`; real hardware is never auto-selected.
- CAN interfaces default blank. Bitrates default to motor 1,000,000 and IMU 500,000. HI14 node ID defaults 8. Control rate defaults 50 Hz.
- `motor_tx_policy=RX_ONLY`: real SocketCAN may be opened for RX and interface diagnostics, but every transmit path including shutdown is blocked.
- `FD_ONLY`: central transport fence permits exactly `FF FF FF FF FF FF FF FD`; no FC, FE or MIT command payload can pass.
- `MOTION`: explicit transmit policy for a separately authorized motion gate. Enable/command still require configured slot, fresh feedback, no fault, limits and non-latched E-stop.
- Enter Motor Mode is a deliberate Enable service action. Movement is a separate command. Enable never reuses a stale target.
- Position target initialization uses current position. NaN/Inf and all unconfigured/out-of-range safety values are rejected.
- Feedback faults latch, clear desired state and block new movement. Missing IDs remain unassigned. Actual enable status is not inferred from feedback.
- E-stop is software-only. Under RX_ONLY it clears and latches software state but cannot send FD; the GUI reports that distinction. It does not replace physical E-stop.
- No interface configuration, `sudo`, EEPROM/drive-parameter writes, zeroing or CANopen IMU configuration occurs at startup.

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

The offline test suite was removed during the 2026-09-25 workspace cleanup. The 2026-09-24 progress report preserves the last recorded result: 144 tests passed. This checkout no longer contains test sources to rerun.

The native IDL package avoids the installed Lyrical ROS adapter's non-ASCII source-path tuple corruption. Mock ROS nodes use literal feedback fixtures and do not open SocketCAN. The launch GUI is opt-in; launch defaults `start_gui=false` for headless operation.

## 12-motor commissioning status

All 12 motor modules are reported in the current equipment inventory, but the CAN expansion connector has not arrived. Motor ID 6 is the only confirmed ID; the other IDs, duplicate-ID status and physical joint mapping are unknown. Commissioning proceeds one motor at a time after full-bus wiring is available: confirm interface/state/bitrate; discover IDs under an approved gate; observe live position while manually moving one disabled joint; assign the observed ID to a generic slot; confirm direction, reference and mechanical/drive limits. Do not enable all motors together before individual verification. The observed position-dependent stop remains a blocker before extending motion tests.

## Hardware gates — ROS 2 hardware acceptance remains pending

Offline ROS implementation, builds, mock launch checks and tests are separate from the manual hardware work recorded on 2026-09-24. Standalone HI14 RX-only Gate A passed, and Motor 6 Raw MIT motion was manually observed outside ROS 2. The ROS 2 driver/GUI has not yet been validated against real motor CAN; these manual tests do not prove the ROS runtime path.

1. **ROS Gate A — RX only:** with separate approval and operator-confirmed motor/IMU interface names, launch `backend:=socketcan`, `motor_tx_policy:=RX_ONLY`. Check interface counters/state in GUI/diagnostics, receive HI14 TPDOs and any passive motor feedback. This ROS-driver gate sends no CAN frame, including during shutdown. It is distinct from the completed standalone HI14 Gate A.
2. **Gate B — disable-only discovery:** only after separate approval, set `motor_tx_policy:=FD_ONLY` and explicitly invoke Discover. Verify every TX payload equals the fixed FD frame, and record discovered IDs. Optional safe polling stays at or below 10 Hz per ID and FD only.
3. **Gate C — single-motor ROS motion:** only after the position-dependent stop is understood, mechanical clearance/physical-stop plan and joint mapping/direction/limits are verified, and a separate operator approval is given may `motor_tx_policy:=MOTION` be considered. Start with one commissioned motor; require explicit Enable and then explicit movement. A manually successful vector is regression evidence, not an approved default command.
4. **12-motor commissioning:** the CAN expansion connector must first arrive. Discover and commission one ID/joint at a time; only after unique IDs and per-joint identity/mapping/direction/limits are verified may multi-motor behavior be considered. Current inventory does not establish 12 motors connected to one bus.

The offline ROS implementation is complete for the current R1–R5 scope. The standalone HI14 and manual Motor 6 hardware results above are separate from ROS 2 driver acceptance. Stop before any further hardware gate; obtain explicit operator approval for each new physical CAN operation, and resolve the Motor 6 joint-limit behavior before another movement test.
