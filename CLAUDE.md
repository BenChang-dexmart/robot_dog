# CLAUDE.md: DEXMART Quadruped Robot Dog (中研院機器狗)

## Project Summary

This repository contains the ROS 2 control software for a 12-joint quadruped robot ("CRA-373") in development by Dexmart. The system architecture uses **Raw MIT protocol over SocketCAN** for PJI106/OMS2 motor control and **CANopen TPDO telemetry** for HI14 IMU feedback. The production GUI is ROS-2-only and never owns a CAN socket directly. The project includes three USB RealSense D435f cameras and a CANopen LiDAR in the inventory, but their ROS 2 integration has not started. No Radar is in scope (explicitly retired).

**Current active milestone:** Motor + HI14 + GUI; ROS 2 driver hardware acceptance remains pending pending explicit gate approvals.

---

## CRITICAL SAFETY RULES

These rules are **MANDATORY** for all work on this project. Violating any of these can compromise hardware safety or falsify acceptance evidence.

### NEVER rules

- **NEVER send CAN TX to real hardware without explicit operator approval** for that specific gate. The motor driver uses a three-tier TX policy fence (`RX_ONLY` default / `FD_ONLY` for discovery / `MOTION` for approved motion). All three tiers must be separately authorized; do not change the policy without documented approval.

- **NEVER claim or imply that a mock/offline test result is hardware verification or acceptance.** Distinguish explicitly:
  - `VERIFIED` = demonstrated on real hardware with evidence documented in `docs/evidence/` or `docs/progress/`.
  - `OBSERVED` = manual bench test outside the ROS 2 path (e.g., Motor 6 cyclic MIT movement via `cansend`).
  - Mock/offline = ROS 2 nodes running with `backend=mock`; test sources removed in 2026-09-25 cleanup.
  - These are three separate categories. Never conflate them.

- **NEVER invent or fabricate hardware values** (motor IDs, joint limits, zero offsets, directions, bitrates, CAN interface names, EEPROM parameters). If a value is unknown, mark it explicitly as `UNKNOWN`, `TBD`, or `UNRESOLVED`. Guessing hardware values is unsafe and corrupts commissioning evidence.

- **NEVER run `sudo ip link` or otherwise configure Linux CAN interfaces from code or launch scripts.** Interface setup is out of scope for the driver; it is the operator's responsibility on the target Robot Linux host.

- **NEVER enable all 12 motors together before individual per-motor commissioning verification.** Commissioning is one motor at a time after the full 12-motor bus wiring is available.

- **NEVER increase velocity, Kd, or torque commands beyond what has been individually verified in motion tests**, or suggest workarounds to bypass Motor 6's `JOINT_LIMIT_SOURCE_UNRESOLVED` blocker (see below).

### MUST rules

- **MUST treat Motor ID 6 as the only physically confirmed motor today.** The other 11 motor IDs, physical-joint mappings, directions, and zero offsets are unknown. No other motor is to be assumed present or functional.

- **MUST treat `docs/PROJECT_PLAN.md` as the authoritative source** for architecture, hardware gates, and commissioning status. The file `docs/archive/task_list.md` (M0–M19 / T001–T090) is a detailed but explicitly non-authoritative backlog reference. If they conflict, PROJECT_PLAN.md wins.

- **MUST acknowledge the current top blocker:** Motor 6 exhibits a position-dependent mechanical stop (free movement at some joint positions, feels locked/produces only a click at others). The cause remains `JOINT_LIMIT_SOURCE_UNRESOLVED` (could be mechanical stop, drive software limit, IO mapping, or MIT PMax/protection parameter). Do not extend motion tests or increase control torque until this is understood.

---

## Hardware Inventory & Status

| Component | Model / Spec | Status | Notes |
|---|---|---|---|
| **Motors** | PJI106 / OMS2, 12 modules | **Motor ID 6 only confirmed** | CAN expansion connector pending; other 11 IDs unknown. Manual bench: ID 6 showed Raw MIT velocity movement and visible joint motion. Only command ID `0x006` and feedback ID `0x016` verified. Bitrate 1 Mbps (bench-only). `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK` for IDs > `0x0F`. |
| **IMU** | HI14 (HI14R2-CAN-000) | Gate A passed (RX-only standalone) | Node ID 8, CANopen TPDO1–4 at COB-IDs `0x188`, `0x288`, `0x388`, `0x488`. ~100 Hz each. Observed on `can0` @ 500 kbps with motors disconnected. Final interface assignment TBD. |
| **Motor CAN adapter (bench only)** | gs_usb (InnoMaker, VID:PID `1d50:606f`) | Development tool only | Not a production dependency. |
| **LiDAR** | CANopen | Not integrated | Model, bitrate, Node ID, PDO mapping, data format all unknown. |
| **Cameras** | 3× Intel RealSense D435f (USB) | Not integrated | ROS 2 integration not started. |
| **Radar** | None | Explicitly retired | Was previously mistakenly referenced; no longer in scope. |

---

## Architecture

```
PySide6 ROS GUI (EN / Traditional Chinese)
      │ ROS topics / services
      ▼
Motor Driver Node ───────── HI14 IMU Node
      │                          │
Motor Manager / Safety       HI14 CANopen TPDO decoder
      │                          │
50 Hz MIT scheduler          SocketCAN RX (receive-only)
      │                          │
MIT codec                   configurable IMU interface
      │                          │
single SocketCAN owner       HI14 Node 8
      │
motor CAN (configurable)
      │
PJI106 / OMS2 ×12
```

**Key design principles:**
- One SocketCAN socket per physical CAN bus, not per motor.
- The cyclic scheduler owns timing; ROS callbacks only validate/stage desired state.
- A per-interface advisory file lock prevents concurrent DEXMART SocketCAN owners (e.g., ROS motor driver + Direct Debug CLI), but does not prevent unrelated utilities.
- The GUI has no production CAN socket; all CAN I/O flows through the ROS driver nodes.

### Package Layout

```
.                                  # Project root
├── CLAUDE.md                      # This file
├── README.md                      # Implementation summary & constraints
├── can_control/                   # Reusable Python backend & ROS nodes
│   ├── mit_codec.py               # Raw MIT encoder/decoder
│   ├── socketcan_transport.py     # SocketCAN interface owner
│   ├── gs_usb_transport.py        # USB-CAN adapter (dev/bench)
│   ├── motor_model.py             # Motor state + safety validation
│   ├── motor_manager.py           # 12-slot manager, 50 Hz scheduler
│   ├── panel_safety.py            # TX policy fence
│   ├── imu_canopen.py             # HI14 CANopen TPDO decoder
│   ├── m2_can_backend.py          # Mock vs. real backend
│   ├── mit_panel.py               # Direct-debug CLI GUI
│   ├── node6_cli.py               # Motor 6 regression test CLI
│   ├── drive_ranges.py            # Bitrate, encoding constants
│   ├── interface_status.py        # CAN interface diagnostics
│   ├── sdo_preflight.py           # CANopen SDO utilities (unused in Motor path)
│   └── ros2/                      # ROS 2 nodes & GUI
│       ├── motor_node.py          # Motor driver node
│       ├── motor_runtime.py       # 50 Hz motor loop
│       ├── imu_node.py            # IMU driver node
│       ├── imu_runtime.py         # IMU receive loop
│       └── gui.py                 # Production ROS-aware GUI
├── config/
│   ├── motors.json                # 12 generic joint slots; Motor ID 6 only provisionally assigned
│   └── motors.development.example.json  # Dev template (not real hardware config)
├── docs/
│   ├── README.md                  # Docs overview
│   ├── PROJECT_PLAN.md            # **AUTHORITATIVE** acceptance plan & gates
│   ├── HANDOVER_GUIDE_zh-TW.md    # Pre-delivery checklist (Traditional Chinese)
│   ├── M2_CAN_BACKEND.md          # CAN backend design notes
│   ├── progress/                  # Dated progress logs
│   ├── evidence/                  # Raw CAN captures, screenshots, JSON logs
│   └── archive/                   # Historical task_list.md, checklists, bringup notes
├── Robot dog tech file/           # Vendor spec PDFs
│   ├── DEXMART CANopen 說明-v8.pdf
│   ├── OMX MIT Mode-v7.pdf
│   ├── PJI106-T10R9N-DE-NB-CN-FS-A0.pdf  # Motor datasheet
│   └── hi14_datasheet_cn.pdf & imu_cum_cn.pdf  # IMU datasheets
├── ros2_ws/src/
│   ├── can_control                # **Symlink to project root** (reused in workspace)
│   ├── dexmart_msgs/              # Native ROS IDL messages & services
│   │   ├── msg/                   # MotorCommand, MotorCommandArray, MotorStatus, MotorStatusArray
│   │   └── srv/                   # SetMotorCommand, SetMotorEnable, SetEStop, Discover, SafePoll, SetMapping
│   └── dexmart_bringup/           # Launch & configurable parameters
│       ├── launch/system.launch.py
│       └── config/system.yaml
├── package.xml                    # Python/ROS package metadata (Proprietary)
├── setup.py / setup.cfg           # Python package config
├── requirements.txt               # Python dependencies
└── SHA256SUMS.txt                 # File integrity verification
```

### Non-ASCII Path & ROS IDL

This project is located at a path containing Chinese characters (`桌面/Dexmart/中研院機器狗`). The installed ROS 2 Lyrical `.msg/.srv` adapter corrupts IDL path tuples when the workspace is beneath a non-ASCII directory. `dexmart_msgs` uses **native ROS IDL inputs** (`.idl` files, not `.msg`/`.srv`) to build correctly from this path. This is a deliberate architectural choice, not a workaround.

---

## Build & Run

**Environment:** ROS 2 Lyrical, Python 3.14.

### Build

```bash
cd ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### Run (Mock)

```bash
cd ros2_ws
source install/setup.bash
ros2 launch dexmart_bringup system.launch.py backend:=mock start_gui:=true
```

### Default Parameters (Intentionally Maximally Safe)

- `backend=mock` — always. Real hardware is never auto-selected.
- `motor_tx_policy=RX_ONLY` — always. Every transmit path, including shutdown disable, is blocked by default.
- `start_gui=false` — headless by default.
- `motor_can_interface=""` — blank by default. Interface names must be supplied only after confirmed on the target Robot Linux host.
- `imu_can_interface=""` — blank by default.
- `motor_bitrate=1000000` — 1 Mbps (bench-verified for Motor 6).
- `imu_bitrate=500000` — 500 kbps (bench-verified for HI14).
- `hi14_node_id=8` — default CANopen Node ID.
- `control_rate_hz=50` — cyclic command frequency.

Do not change these defaults casually; they exist to prevent accidental hardware damage.

---

## ROS 2 Interfaces

### Topics

| Topic | Type | Purpose |
|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | Fresh feedback from assigned, online motors only. Mock Motor 6 uses a literal captured frame fixture; missing joints are not fabricated as zero. |
| `/motor_status` | `dexmart_msgs/msg/MotorStatusArray` | All 12 configured slots, detected IDs, requested state, feedback age, faults, limits, bus health. Actual servo enable is unknown (MIT feedback does not confirm it). |
| `/motor_commands` | `dexmart_msgs/msg/MotorCommandArray` | Desired state input; all entries pass driver-side safety validation. |
| `/imu/data` | `sensor_msgs/msg/Imu` | HI14 acceleration (mg→m/s²), gyro (deg/s→rad/s), quaternion XYZW. |
| `/imu/euler` | `geometry_msgs/msg/Vector3Stamped` | HI14 debug Euler XYZ in degrees. |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Motor CAN and HI14 rates, freshness, counters, faults, quaternion norm. |

### Services

| Service | Type | Purpose |
|---|---|---|
| `/motor/enable` | `SetMotorEnable` | Enable/disable a specific motor slot (Enter Motor Mode). |
| `/motor/set_command` | `SetMotorCommand` | Issue a command (DISABLED / POSITION / VELOCITY / RAW_MIT). |
| `/motor/e_stop` | `SetEStop` | Trigger software E-stop (clears state, blocks motion; does not send FD if TX is RX_ONLY). |
| `/motor/discover` | `DiscoverMotors` | Discover online motor IDs under `FD_ONLY` gate. |
| `/motor/safe_feedback_poll` | `SetSafePoll` | Receive feedback under `FD_ONLY` gate (non-blocking discovery polling). |
| `/motor/set_mapping` | `SetMotorMapping` | Assign a discovered CAN ID to a configuration slot. |

**Intentionally NOT exposed:** `Set Zero`, torque-only mode, EEPROM writes, interface/bitrate configuration.

### Timestamp & Axis Policy

- HI14 TPDOs contain no sensor-origin timestamp in the captured format. `/imu/data` and `/imu/euler` use host ROS clock time at RX.
- Motor freshness uses host monotonic RX time; `/joint_states` uses host ROS clock at publication.
- No IMU axis remap, mounting transform, or calibration is applied.
- HI14 quaternion source order is WXYZ; ROS quaternion fields are assigned as X, Y, Z, W.

---

## Motor TX Policy (Safety Fence)

The motor driver enforces an explicit **transmit policy** independent of `backend` (mock vs. real):

| Policy | TX Behavior | Use Case | Approval |
|---|---|---|---|
| `RX_ONLY` | Opens and receives from SocketCAN; all CAN TX, including shutdown disable, is blocked. | Default. Passive interface diagnostics and feedback observation. | Never needs approval (default). |
| `FD_ONLY` | Permits only the fixed disable frame `FF FF FF FF FF FF FF FD` through the central transport fence. No FC, FE, or MIT payload can pass. | Approved discovery gate; safe polling ≤10 Hz per motor ID. | Requires separate operator approval (Gate B). |
| `MOTION` | Enables explicit operator-requested FC and cyclic MIT control, subject to all driver safety checks. | Approved motion gate. Enable and cyclic movement. | Requires separate operator approval (Gate C). Must be paired with commissioned joint limits. Never the default. |

This fence is independent of `backend`. Both drivers default to `mock` and `RX_ONLY`.

---

## Hardware Gates & Acceptance Path

**Reference authority:** [`docs/PROJECT_PLAN.md`](docs/PROJECT_PLAN.md)

The ROS 2 hardware acceptance path is divided into explicit gates, each requiring separate operator approval before proceeding:

### Gate A: ROS-driven RX-only (Verified real hardware feedback)
- Operator confirms motor and IMU CAN interface names on the Robot Linux host.
- Launch: `backend:=socketcan`, `motor_can_interface:=<name>`, `imu_can_interface:=<name>`, `motor_tx_policy:=RX_ONLY`.
- Verify: GUI diagnostics show interface counters increasing, HI14 TPDOs received and decoded, any passive motor feedback visible.
- TX: None (not even shutdown disable).
- **Status:** BLOCKED (pending RX-only hardware environment confirmation).

### Gate B: FD-only discovery
- Only after Gate A approval and RX-only interface confirmation.
- Set `motor_tx_policy:=FD_ONLY`.
- Invoke Discover service; verify every TX payload equals exactly `FF FF FF FF FF FF FF FD`.
- Record discovered CAN IDs; optional safe polling ≤10 Hz per ID.
- **Status:** BLOCKED (no approval yet; requires Gate A first).

### Gate C: Single-motor ROS motion
- Only after Motor 6 `JOINT_LIMIT_SOURCE_UNRESOLVED` is resolved, mechanical clearance/physical-stop plan is verified, and joint mapping/direction/limits are confirmed.
- Obtain separate operator approval.
- Set `motor_tx_policy:=MOTION`.
- Enable one commissioned motor; issue explicit movement commands.
- Record motion evidence (CAN capture, position feedback).
- **Status:** BLOCKED (Gate A & B prerequisites not met; Motor 6 joint-limit blocker unresolved).

### 12-motor commissioning
- The CAN expansion connector must first arrive and be wired.
- Discover and commission one motor ID/joint at a time.
- Verify unique IDs, per-joint physical identity, mapping, direction, and limits.
- Only after individual verification may multi-motor behavior be considered.
- **Status:** BLOCKED (CAN expansion connector pending).

See [`docs/PROJECT_PLAN.md`](docs/PROJECT_PLAN.md) for the full gate definitions, safety validation rules, and rejection criteria.

---

## Motor Configuration & Safety

### Motor Configuration File

[`config/motors.json`](config/motors.json) contains 12 generic joint slots:
- **Slot 1** is provisionally assigned CAN ID 6 to record the known device.
- `mapping_confirmed=false`, `enabled_in_config=false` — the assignment is tentative; no mechanical/safety values are filled.
- **Slots 2–12** remain unassigned (IDs unknown).
- All mechanical/safety values (limits, zero offset, direction, Kp/Kd/TMax) remain `null` until commissioned.

`config/motors.development.example.json` is a template for development; it is not a real hardware config.

### Safety Validation

Command validation rejects:
- NaN / Inf values.
- Protocol overrange (MIT codec bit-width limits).
- Absent per-joint limits.
- Stale or offline feedback.
- Motor faults (fault state latches and blocks further motion).
- Disabled configuration slot.
- Software E-stop (latched).

Position commands require configured joint position limits. Position UI mode starts at current feedback; a "Use Current Position" action is available. NTC temperature bytes are displayed as raw values; no Celsius conversion is claimed.

### Motor 6 Regression Vector

Manual bench evidence for Motor 6:
- **Command CAN ID:** `0x006`
- **Feedback CAN ID:** `0x016`
- **Verified command:** `v=+1 rad/s`, `Kp=0`, `Kd=1`, `tau_ff=0` encodes as `7F FF 81 F0 00 33 37 FF`.
- **Observed:** cyclic 50 Hz MIT velocity commands, visible joint movement, including a short 60 RPM test at one position.
- **Last recorded offline tests:** 144 passed (2026-09-24); test sources removed during 2026-09-25 cleanup, so this checkout no longer contains rerunnable tests.
- **Current blocker:** `JOINT_LIMIT_SOURCE_UNRESOLVED` — position-dependent mechanical stop (free at some positions, locked/clicks at others). Cause unknown (mechanical stop vs. drive software limit vs. IO mapping vs. MIT safety parameter).

The ROS 2 driver/GUI has not yet controlled the real motor; offline/mock results do not count as hardware acceptance.

---

## Documentation Map

- **[`README.md`](README.md)** — Implementation summary, architecture diagram, ROS interfaces, default parameters, current evidence/limitations.
- **[`docs/PROJECT_PLAN.md`](docs/PROJECT_PLAN.md)** — **AUTHORITATIVE** for architecture, confirmed facts, hardware gates A/B/C, commissioning status, safety boundary.
- **[`docs/HANDOVER_GUIDE_zh-TW.md`](docs/HANDOVER_GUIDE_zh-TW.md)** — Pre-delivery checklist (Traditional Chinese). 6 pending items before formal handover to the receiving agency.
- **[`docs/README.md`](docs/README.md)** — Docs overview and reading guide.
- **[`docs/M2_CAN_BACKEND.md`](docs/M2_CAN_BACKEND.md)** — CAN backend design & testing notes.
- **[`docs/progress/`](docs/progress/)** — Dated progress logs (e.g., `2026-09-24_hardware_ros2_progress.md`).
- **[`docs/evidence/`](docs/evidence/)** — Raw CAN captures (.jsonl), photos, GUI screenshots, hardware test logs.
- **[`docs/archive/`](docs/archive/)** — Historical task lists (M0–M19 / T001–T090, non-authoritative backlog), bringup checklists, design notes.
- **[`Robot dog tech file/`](Robot%20dog%20tech%20file/)** — Vendor spec PDFs:
  - DEXMART CANopen spec (v8).
  - OMX MIT Mode spec (v7).
  - PJI106 motor datasheet.
  - HI14 IMU datasheets (Chinese).

---

## Terminology & Discipline

This codebase maintains a strict evidence boundary. When writing code comments, commit messages, documentation, or status reports, use these terms precisely:

- **`VERIFIED`** = confirmed behavior observed on real hardware with documented evidence in `docs/evidence/` or `docs/progress/`.
- **`OBSERVED`** = behavior observed in a manual bench test outside the ROS 2 driver path (e.g., Motor 6 velocity command via `cansend`).
- **`UNVERIFIED` / `UNKNOWN` / `TBD`** = property has not been confirmed; do not assume or invent a value.
- **Mock/offline** = ROS 2 nodes running with `backend=mock`; distinct from real hardware.
- **Hardware acceptance** = Gate approval + real CAN + documented evidence. Mock success ≠ hardware acceptance.

Never default to confident language when a value is unknown. Use the above categories strictly.

---

## Development Workflow

### Before making changes:
1. Check the current status in [`docs/PROJECT_PLAN.md`](docs/PROJECT_PLAN.md) to understand which gate is active and what is blocked.
2. If modifying safety-critical code (motor manager, TX policy, feedback validation, ROS-to-CAN path), review the corresponding safety rules above.
3. If adding hardware configuration defaults (bitrate, interface, motor ID, etc.), verify the value against the hardware inventory and docs; never invent.

### When creating a commit:
1. Distinguish `VERIFIED` vs `OBSERVED` vs mock/offline in the message.
2. If the change affects hardware behavior (even in a mock context), state that clearly.
3. Do not claim hardware acceptance unless a real gate has been approved and evidence is in `docs/evidence/`.

### When reporting issues or TODOs:
1. Use precise terminology: `JOINT_LIMIT_SOURCE_UNRESOLVED`, `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK`, etc., matching the conventions in the docs.
2. If unknown, mark as `UNKNOWN` or `TBD`; do not guess.
3. Link to relevant docs (PROJECT_PLAN.md, progress logs, evidence) for context.

---

## Frequently Needed Files & Commands

### Inspect hardware status
```bash
# Mock launch
ros2 launch dexmart_bringup system.launch.py backend:=mock start_gui:=true

# Real (after gate approval, with interface names)
ros2 launch dexmart_bringup system.launch.py backend:=socketcan \
  motor_can_interface:=<name> imu_can_interface:=<name> motor_tx_policy:=RX_ONLY \
  start_gui:=true
```

### View motor configuration
```bash
cat config/motors.json | python3 -m json.tool
```

### Check motor regression vector (Motor 6)
```bash
# Encode: v=+1 rad/s, Kp=0, Kd=1, tau_ff=0
python3 -c "from can_control.mit_codec import MITCodec; print(MITCodec.encode(0x006, 1, 0, 1, 0).hex().upper())"
# Expected: 7FFF81F0003337FF
```

### Review latest progress
```bash
ls -t docs/progress/
cat docs/progress/2026-09-24_hardware_ros2_progress.md
```

### Check authorititative gates & commissioning plan
```bash
cat docs/PROJECT_PLAN.md | grep -A 30 "Hardware gates"
```

---

## Contact & Support

This project is currently under development by Dexmart. For questions, refer to `docs/HANDOVER_GUIDE_zh-TW.md` for the pre-delivery checklist and pending formal handover items. The local contact `ben.chang@dexmart.local` is a placeholder and must be replaced with a real support contact before formal delivery.

---

**Last updated: 2026-09-28**  
**Project status:** ROS 2 mock implementation complete; real hardware acceptance gates A/B/C pending operator approval.  
**Current blocker:** Motor 6 `JOINT_LIMIT_SOURCE_UNRESOLVED`; CAN expansion connector pending.
