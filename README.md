# DEXMART Quadruped ROS 2 Motor + HI14 Drivers

> 繁體中文交付整理與未完成項目：[`docs/HANDOVER_GUIDE_zh-TW.md`](docs/HANDOVER_GUIDE_zh-TW.md)。

This repository provides the current ROS 2 acceptance path for a 12-joint quadruped: PJI106 / OMS2 motors use **Raw MIT over SocketCAN**, and the HI14 is received as CANopen TPDO telemetry. The production GUI talks to ROS 2; it does not own CAN sockets. The active driver milestone is motors + HI14 + GUI. The current inventory also reports a CANopen LiDAR and three USB RealSense D435f cameras, but their ROS 2 integration has not started. There is no Radar subsystem in the current robot scope.

## Current implementation scope

- 12 joint slots (1–10 named `{leg}_{joint}`, 11–12 still generic) and one SocketCAN owner per motor bus — a single bus (`motor_can_interface`) or several (`motor_can_interfaces`, e.g. `front=can0,rear=can1`) with a per-bus fault policy.
- Reused Raw MIT codec, motor model, safety validation and SocketCAN transport; per-drive MIT quantization ranges; a raw-frame safety validator whose position limits also bound velocity commands; an optional joint frame `q = direction*(p − zero_offset)`.
- A GUI-side 20 Hz command hold. On a command timeout the driver holds the last position by default (`command_timeout_action=hold`); see `docs/PROJECT_PLAN.md`.
- Offline tests (`tests/`, fake transports, no CAN) and offline tools: joint-frame derivation into a proposal file, a stand-sequence ramp planner, `node6_cli` (decode / listen / read-only SDO preflight).
- ROS motor command arbitration, cyclic scheduling (default 50 Hz), `/joint_states`, status, diagnostics and explicit services.
- HI14 Node 8 TPDO1–4 receive/decode and `sensor_msgs/Imu` publication.
- Bilingual English / Traditional Chinese ROS-aware PySide6 GUI with motor, commissioning, IMU and diagnostics pages.
- Mock-first bringup.

Hardware status is not maintained in this file. The current per-motor state (which IDs answer, which slot is commissioned, open blockers) is in [`docs/HANDOFF.md`](docs/HANDOFF.md) §3–4; hardware results with their test conditions are in [`docs/progress/`](docs/progress/) and [`docs/evidence/`](docs/evidence/); drive parameters read over CAN are in [`docs/motor_can_params.md`](docs/motor_can_params.md). The ROS 2 driver has not been validated against real motor CAN; every hardware observation so far was a manual bench test outside ROS 2. No mapping, direction, zero offset or joint limit is invented: unknown values stay null / `UNKNOWN`.

The older `cra373_ws` CiA402 prototype is not part of this runtime. Motor CANopen, CiA402, RPDO and TPDO control are not used for PJI106 motors. The HI14 uses its own receive-only CANopen TPDO decoder.

## Architecture

```text
PySide6 ROS GUI
      │ ROS topics / services
      ▼
Motor Driver Node ───────── HI14 IMU Node
      │                          │
Motor Manager / Safety       HI14 decoder
      │                          │
50 Hz MIT scheduler          CANopen TPDO RX
      │                          │
MIT codec                   SocketCAN RX
      │                          │
one SocketCAN owner per bus  configurable IMU CAN interface
      │                          │
PJI106 / OMS2 × 12           HI14, Node 8
```

`can_control/mit_codec.py`, `socketcan_transport.py`, `motor_model.py`, `motor_manager.py`, `panel_safety.py` and `imu_canopen.py` remain the reusable protocol/backend layer. ROS callbacks validate and stage desired state; only the motor scheduler sends cyclic MIT commands. One socket per motor bus serves the motors configured on it (`MultiBusMotorRuntime` composes one unchanged single-bus runtime per bus, so the TX fence is the same on every bus). The IMU driver owns one separate receive socket and has no NMT/SDO/transmit path.

`SocketCANTransport` also takes a non-blocking per-interface advisory file lock. This prevents two DEXMART processes (for example, the ROS motor driver and Direct Debug tool) from opening the same interface concurrently. It does not prevent unrelated utilities or third-party programs from opening/transmitting on that CAN interface.

## ROS workspace

Recorded development environment: ROS 2 **Lyrical**, Python 3.14. From the project root, build the workspace:

```bash
cd ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
```

`dexmart_msgs` uses native ROS IDL inputs. The installed Lyrical `.msg/.srv` adapter corrupts IDL path tuples when the workspace is beneath a non-ASCII directory such as `桌面`; direct IDL generation builds correctly from this project path.

Start both mock drivers and the GUI:

```bash
# Run from the project root.
source /opt/ros/lyrical/setup.bash
source ros2_ws/install/setup.bash
ros2 launch dexmart_bringup system.launch.py backend:=mock start_gui:=true
```

The default launch has `backend=mock`, `start_gui=false`, blank CAN interfaces, 1 Mbps motor bitrate, 500 kbps IMU bitrate, HI14 node ID 8, and `motor_tx_policy=RX_ONLY`. It never configures Linux CAN interfaces. Interface names must be supplied only after they are confirmed on the target Robot Linux host. The full launch-argument list (`motor_backend`/`imu_backend`, `motor_can_interfaces`, `bus_fault_policy`, …) is in `CLAUDE.md`.

Offline tests: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests -q` (fake transports, no CAN). They are mock/offline results, not hardware verification; the mock backend does not run the scheduler. `tests/test_ros_nodes_mock.py` spins both nodes in-process with the mock backend and runs only with a sourced workspace and the system Python; it is skipped otherwise.

## ROS interfaces

| Interface | Type | Purpose |
|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | Fresh feedback from assigned, online motors only. In mock, every assigned slot receives the same literal MOCK frame fixture (only the ID nibble is re-addressed); missing joints are not fabricated as zero in this topic. |
| `/motor_status` | `dexmart_msgs/msg/MotorStatusArray` | 12 configured slots, detected IDs, requested state, feedback age, faults, limits and bus health. Actual servo enable is reported as unknown because MIT feedback does not confirm it. |
| `/motor_commands` | `dexmart_msgs/msg/MotorCommandArray` | Desired state input; all entries pass the same driver-side safety validation. |
| `/imu/data` | `sensor_msgs/msg/Imu` | HI14 acceleration (mg→m/s²), gyro (deg/s→rad/s), quaternion. |
| `/imu/euler` | `geometry_msgs/msg/Vector3Stamped` | HI14 debug Euler XYZ values in degrees. |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Motor CAN and HI14 rates, freshness, interface counters, faults and quaternion norm. |

Motor services: `/motor/enable`, `/motor/set_command`, `/motor/e_stop`, `/motor/discover`, `/motor/safe_feedback_poll`, `/motor/set_mapping`.

Motor command modes are `DISABLED`, `POSITION`, `VELOCITY` and `RAW_MIT`; torque-only mode is not exposed. `Set Zero` is intentionally not exposed. Interface/bitrate inspection is read-only; no node invokes `sudo ip link` or changes a CAN interface.

### Timestamp and axis policy

HI14 TPDOs contain no sensor-origin timestamp in the captured format. `/imu/data` and `/imu/euler` use the host ROS clock timestamp captured at RX. Motor freshness uses host monotonic RX time; `/joint_states` uses the ROS host clock at publication. No IMU axis remap, mounting transform or calibration is applied. HI14 quaternion source order is WXYZ and the ROS quaternion fields are assigned as X, Y, Z, W.

## Motor configuration and safety

`config/motors.json` has 12 slots. Field semantics are specified in [`docs/PROJECT_PLAN.md`](docs/PROJECT_PLAN.md) "Motor configuration"; the current contents are summarized in `docs/HANDOFF.md` §4. In short: `enabled_in_config` is the gate, and Enable also needs `mapping_confirmed`, all six safety limits and per-drive MIT ranges (`/motor/set_mapping` never confirms a mapping); joint limits stay in the raw motor frame; derived values go to `config/motors.derived_proposal.json`, never into this file.

Command validation rejects NaN/Inf, protocol overrange, absent per-joint limits, stale/offline feedback, faults, disabled configuration and E-stop. Enable stops the FD-only safe poll itself and sends FC under one lock; an enabled motor with no staged command is re-sent FC at most `enable_keepalive_hz` (5 Hz) once its feedback is older than 0.1 s, MOTION policy only, so the first command is not rejected as stale (drive response to a repeated FC is unverified on hardware; see `docs/PROJECT_PLAN.md`). Node parameters are read-only after startup. Position commands require configured joint position limits. Position UI mode starts at current feedback and has a Use Current Position action. A motor fault latches and blocks further motion. NTC bytes are displayed as raw values; no Celsius conversion is claimed. If a ROS E-stop arrives while TX is `RX_ONLY`, the node latches and clears commands but reports that no FD was sent. Software E-stop is not a physical emergency stop.

Motor 6 manual bench evidence (2026-09-24) includes Raw MIT communication, FC/FD, a 50 Hz cyclic velocity command and reported physical movement; its manual travel envelope was recorded on 2026-09-29 (`docs/evidence/2026-09-29_id6_bench_joint_limits.md`). The regression vector remains command ID `0x006`, feedback ID `0x016`; `v=+1 rad/s`, `Kp=0`, `Kd=1`, `tau_ff=0` encodes as `7F FF 81 F0 00 33 37 FF`. The ROS 2 driver/GUI controlled motor 6 on a real bus only in the operator-run Gate C on 2026-10-01 (`docs/evidence/2026-10-01_ros_gate_c_093606_logs/` and `..._gate_c2_120256_logs/`, single motor, tracking accuracy `UNVERIFIED`, the 19 s no-FD gap `UNKNOWN`); no other motor has been driven through ROS. See [2026-09-24 progress](docs/progress/2026-09-24_hardware_ros2_progress.md) for the hardware/software evidence boundary and the still-open `JOINT_LIMIT_SOURCE_UNRESOLVED` question (travel measured by hand; the source of the stop is unknown).

### Physical CAN transmit lock

The motor driver has an explicit `motor_tx_policy` parameter:

| Policy | Runtime boundary |
|---|---|
| `RX_ONLY` | Default. Opens and receives from SocketCAN; all CAN TX, including shutdown disable, is blocked. |
| `FD_ONLY` | Permits only `FF FF FF FF FF FF FF FD` through the central transport fence. Used for separately approved discovery/safe polling gates. |
| `MOTION` | Enables explicit operator-requested FC and cyclic MIT control, subject to all driver safety checks. Never the default. |

This is independent of `backend`. Both drivers default to `mock`; real hardware is never selected automatically. For a later **approved** RX-only gate, pass `backend:=socketcan`, confirmed `motor_can_interface:=...`, confirmed `imu_can_interface:=...`, and leave `motor_tx_policy:=RX_ONLY`. A separately approved FD-only gate may use `motor_tx_policy:=FD_ONLY`. `MOTION` must remain disabled until a separate movement gate is approved and commissioned limits are present.

## HI14 data verified from the supplied capture

Node ID 8 uses standard CAN TPDO IDs `0x188`, `0x288`, `0x388`, `0x488`, with DLC 6, 6, 6 and 8. Captured data represented approximately 100 Hz per TPDO and decoded to acceleration `(1, 16, 998) mg`, angular rate `(0, -0.3, 0) deg/s`, Euler `(-0.12, 0.93, 0.70) deg`, quaternion `(0.9996, 0.0082, -0.0010, 0.0061)` in WXYZ order. RX-only physical validation was performed earlier; this implementation does not repeat it.

The earlier HI14 validation used `can0` at 500 kbps while motors were unplugged. That is not the final bus assignment. `imu_can_interface` remains configurable; `can1` is only a possible future assignment and must be confirmed on the full robot.

## Package layout

```text
.                                  # Quadruped project root
├── can_control/                 # Reusable MIT, safety, CAN, HI14, ROS nodes and GUI
├── config/motors.json           # 12 slots; semantics in docs/PROJECT_PLAN.md "Motor configuration"
├── config/motors.derived_proposal.json  # offline proposal, never authoritative
├── tests/                       # offline tests (fake transports, no CAN)
├── docs/                        # plan, handoff, memory, progress, evidence, reviews
└── ros2_ws/src/
    ├── can_control -> ../..     # Existing package, reused in the workspace
    ├── dexmart_msgs/             # Motor/status messages and safety services
    └── dexmart_bringup/          # Mock-first launch and configurable parameters
```

## Current evidence and limitations

- Fewer than 12 physical motors exist (no ID 5, 11 or 12; operator-stated). Nine motors answer on a bench bus and their drive parameters were read; full-bus discovery under a ROS gate, duplicate-ID checking with every motor connected, and multi-motor operation have not been done.
- Motor ID 6 has manually demonstrated Raw MIT velocity movement, including visible movement under a short 60 RPM command at one joint position. This does not establish a safe velocity/limit profile for any joint.
- Slot 6 is the only slot with safety limits, and they are bench-derived and provisional (manual sweep on 2026-09-29, raw frame, zero unknown, valid for that power cycle); its joint identity, direction and zero are operator-stated or derived proposals, `UNVERIFIED`. No slot is commissioned in the sense of `docs/PROJECT_PLAN.md`. Every other motor's mapping, direction, zero and limits are `UNKNOWN`. Production Robot Linux identity, native CAN hardware, motor/IMU interface assignment, which motor sits on which bus, and the simultaneous bus topology remain to be confirmed.
- `tests/` results are mock/offline; the mock backend does not run the scheduler, so timeouts are only exercised with fake transports.
- HI14 Gate A passed as standalone RX-only on `can0` at 500 kbps while motors were disconnected. This is not a final interface assignment.
- Motor feedback IDs above `0x0F` remain `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK`; runtime support remains `0x01`–`0x0F`.
- The physical Motor 6 checks were manual bench tests outside the ROS 2 path. ROS 2 real-CAN motor control remains unverified; offline/mock tests do not count as hardware acceptance.
- LiDAR is reported as CANopen, but its model, bitrate, Node ID, PDO mapping and data format are unknown. Three D435f cameras are reported present; camera integration has not started. No Radar is in scope.
- No drive EEPROM write or Set Zero was performed in the documented tests. This documentation update did not open CAN or transmit frames.
