# CLAUDE.md — DEXMART Quadruped Robot Dog (中研院機器狗)

ROS 2 control software for a 12-joint quadruped. PJI106/OMS2 joint motors use **Raw MIT over SocketCAN**; the HI14 IMU is **received** as CANopen TPDO telemetry. The production GUI is a ROS 2 client and never owns a CAN socket. A CANopen LiDAR and three USB RealSense D435f cameras are in the hardware inventory but not integrated. No Radar is in scope.

This machine is the **hardware bench machine**: real motors may be on the bus. The harness (`.claude/`) enforces the rules below; read them before touching anything that can reach CAN.

## Safety rules (mandatory)

### NEVER
- **Transmit CAN frames to real hardware** without explicit operator approval for that specific gate. Claude never runs raw TX tools (`cansend`, `cangen`, `canplayer`, …); the operator does, in their own terminal.
- **Set `motor_tx_policy` to `MOTION`**, in a command, a launch argument, a params file or a config file. `MOTION` is Gate C and is operator-only.
- **Configure Linux CAN interfaces** (`ip link set`, `modprobe`, `slcand`, …) from code, launch files, or Claude commands.
- **Enter motor mode** (`node6_cli special enable`, FC payload `FF…FC`) or send set-zero (`FF…FE`) / EEPROM writes. Set Zero is intentionally not exposed.
- **Present mock/offline results as hardware verification.** Keep three categories separate: hardware evidence in `docs/evidence/` / `docs/progress/`; manual bench observation outside ROS 2; mock/offline runs.
- **Invent hardware values**: motor IDs, joint mapping, direction, zero offset, limits, bitrates, interface names. Unknown values stay `UNKNOWN`/`TBD`/null.
- **Modify or delete existing files in `docs/evidence/`.** Evidence is append-only; add a new dated file instead.
- **Enable several motors together** before each has been individually commissioned.

### MUST
- Treat **Motor ID 6** as the only physically confirmed motor. Its physical joint, direction, zero and safe limits are unknown; the other 11 IDs are unknown.
- Treat **`JOINT_LIMIT_SOURCE_UNRESOLVED`** (Motor 6 moves freely at some positions and locks/clicks at others; cause unknown) as a blocker: no further motion tests, no higher velocity/Kd/torque, no workarounds.
- Treat **`docs/PROJECT_PLAN.md`** as authoritative for architecture and gates. `docs/archive/task_list.md` is a non-authoritative backlog.
- Keep launch defaults safe: `backend=mock`, `motor_tx_policy=RX_ONLY`, blank CAN interfaces, `start_gui=false`.

## Harness (`.claude/`)

| File | Role |
|---|---|
| `.claude/settings.json` | Registers hooks; backup `deny` rules (`cansend`, `ip link set`); `allow` rules for safe commands (`colcon build`, `candump`, `ip -br link`, `pytest`). |
| `.claude/hooks/can_guard.py` | PreToolUse guard for Bash/Edit/Write/NotebookEdit. **deny**: raw CAN TX tools, interface configuration, any `motor_tx_policy` + `MOTION`, `node6_cli special enable`, writing `MOTION` into config, changing/removing existing evidence. **ask** (per-call operator approval): `backend socketcan`, `FD_ONLY`, `params_file:=`, `ros2 param set/load`, other `node6_cli` hardware subcommands, `dexmart_direct_gui`, `/motor/*` service calls, `sudo`, inline Python touching CAN sockets, edits to safety-critical files and to `.claude/` itself. Any internal error → ask (fail closed). |
| `.claude/hooks/session_context.py` | SessionStart: reports whether a CAN interface is currently present. |
| `.claude/hooks/test_can_guard.py` | `python3 -m pytest .claude/hooks -q` — run after any guard change. |

Known limits — the harness is a guard layer, not the safety system:
- It sees command strings, not script contents. A script Claude writes and then runs is only escalated to ask while a CAN interface is present.
- `.claude/settings.json` loads only when `claude` is started from this directory, not from the parent `Dexmart/`.
- If the hook itself cannot run (e.g. `python3` missing), Claude Code proceeds; only the backup `deny` rules remain.
- The real safety boundary is the code-level TX fence (`RX_ONLY` default) plus the physical E-stop.

## Hardware status (see `docs/PROJECT_PLAN.md`)

| Item | Status |
|---|---|
| Motors | 12 PJI106/OMS2 modules reported. CAN expansion connector not yet arrived; full-bus discovery not done. Only ID 6 confirmed: command `0x006`, feedback `0x016`, 1 Mbps on the bench. Feedback IDs above `0x0F` are `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK`. |
| HI14 IMU | Node 8, TPDO1–4 `0x188/0x288/0x388/0x488`, ~100 Hz each. Standalone RX-only Gate A passed on `can0` @ 500 kbps with motors unplugged; not the final interface assignment. |
| Bench USB-CAN | gs_usb adapter, development only (`docs/archive/BRINGUP_CHECKLIST.md`). |
| LiDAR | CANopen; model, bitrate, Node ID, PDO mapping unknown. Not integrated. |
| Cameras | 3× RealSense D435f (USB). Not integrated. |
| ROS 2 driver on real CAN | Not yet validated. Motor 6 movement was observed only in manual bench tests outside ROS 2. |

## Architecture

```
PySide6 ROS GUI (EN / 繁中)
      │ ROS topics / services
      ▼
Motor Driver Node ───────── HI14 IMU Node
  safety validation            TPDO decoder, host RX timestamps
  50 Hz MIT scheduler          RX-only SocketCAN owner
  MIT codec
  one SocketCAN owner per bus
      │                          │
PJI106 / OMS2 ×12             HI14 Node 8
```

ROS callbacks only validate and stage desired state; the scheduler owns timing. `SocketCANTransport` takes a per-interface advisory lock against concurrent DEXMART owners; it does not stop unrelated tools.

### Key files

| Path | Role |
|---|---|
| `can_control/ros2/motor_runtime.py` | Motor runtime; **TX policy fence** at `:670-672` (RX_ONLY blocks all TX; FD_ONLY passes only `FF FF FF FF FF FF FF FD`); default policy at `:81`. |
| `can_control/ros2/motor_node.py` | Motor ROS boundary; `backend` parameter defaults to `mock`. |
| `can_control/ros2/imu_node.py`, `imu_runtime.py` | HI14 ROS driver. |
| `can_control/ros2/gui.py` | Production ROS-aware GUI (`dexmart_ros_gui`). |
| `can_control/mit_codec.py` | Pure offline MIT codec (`encode_mit_command`, `pack_special_command`, `decode_feedback`). |
| `can_control/imu_canopen.py` | Read-only HI14 TPDO1–4 decoder. |
| `can_control/socketcan_transport.py` | SocketCAN transport (python-can). |
| `can_control/gs_usb_transport.py` | python-can transport for gs_usb adapters. |
| `can_control/interface_status.py` | Read-only SocketCAN interface inspection. |
| `can_control/mit_panel.py` | Direct Debug GUI (`dexmart_direct_gui`), MOCK and FD-only modes; bypasses ROS. |
| `can_control/m2_can_backend.py` | SocketCAN worker with a deliberately FD-only transmit surface (Direct Debug). |
| `can_control/motor_manager.py`, `motor_model.py`, `panel_safety.py` | Direct Debug 12-slot registry, state models, fail-closed operator interlocks. |
| `can_control/node6_cli.py` | Node 6 tool: `decode` (offline), `listen` (RX), `preflight` (SDO reads — transmits requests), `special enable/disable`. |
| `can_control/sdo_preflight.py`, `drive_ranges.py` | Node 6 SDO inventory → MIT quantization ranges. |
| `config/motors.json` | 12 generic slots; slot 1 provisionally ID 6, `mapping_confirmed=false`, `enabled_in_config=false`, safety values null. |
| `ros2_ws/src/dexmart_msgs/` | Native ROS IDL msgs/srvs. |
| `ros2_ws/src/dexmart_bringup/` | `launch/system.launch.py`, `config/system.yaml`. |
| `ros2_ws/src/can_control` | Symlink to the project root. |

`dexmart_msgs` uses `.idl` sources on purpose: the Lyrical `.msg/.srv` adapter corrupts paths under non-ASCII directories such as `桌面/…/中研院機器狗`.

## Build and run

ROS 2 Lyrical, Python 3.14.

```bash
cd ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
cd ..
ros2 launch dexmart_bringup system.launch.py backend:=mock start_gui:=true
```

Launch arguments: `backend` (mock), `start_gui` (false), `motor_can_interface` (""), `motor_tx_policy` (RX_ONLY), `imu_can_interface` (""), `joint_config_path`, `params_file`. `config/system.yaml` also sets `motor_can_bitrate: 1000000`, `imu_can_bitrate: 500000`, `imu_node_id: 8`, `control_rate_hz: 50.0`. No node runs `ip link` or changes a CAN interface.

The offline test suite was removed in the 2026-09-25 cleanup (last recorded: 144 passed on 2026-09-24). There are no project tests to rerun.

Motor 6 regression vector (offline check, no CAN):

```bash
python3 -c "from can_control.mit_codec import encode_mit_command; print(encode_mit_command(0.0, 1.0, 0.0, 1.0, 0.0).hex(' ').upper())"
# 7F FF 81 F0 00 33 37 FF   (p=0, v=+1 rad/s, Kp=0, Kd=1, tau_ff=0)
```

## ROS interfaces

| Topic | Type |
|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` — fresh assigned feedback only; missing joints are not fabricated. |
| `/motor_status` | `dexmart_msgs/msg/MotorStatusArray` — 12 slots; actual servo enable is unknown. |
| `/motor_commands` | `dexmart_msgs/msg/MotorCommandArray` — every entry passes driver-side validation. |
| `/imu/data` | `sensor_msgs/msg/Imu` — mg→m/s², deg/s→rad/s, quaternion WXYZ→ROS XYZW. |
| `/imu/euler` | `geometry_msgs/msg/Vector3Stamped` — debug Euler, degrees. |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` |

Services: `/motor/enable` (`SetMotorEnable`), `/motor/set_command` (`SetMotorCommand`), `/motor/e_stop` (`SetEStop`), `/motor/discover` (`DiscoverMotors`), `/motor/safe_feedback_poll` (`SetSafePoll`), `/motor/set_mapping` (`SetMotorMapping`). Command modes: `DISABLED`, `POSITION`, `VELOCITY`, `RAW_MIT`. Software E-stop is not a physical E-stop; under `RX_ONLY` it latches but cannot send FD.

## TX policy and hardware gates

| Policy | Behavior |
|---|---|
| `RX_ONLY` | Default. Receive only; every TX blocked, including shutdown FD. |
| `FD_ONLY` | Only `FF FF FF FF FF FF FF FD` passes. For approved discovery / safe polling (≤10 Hz per ID). |
| `MOTION` | FC + cyclic MIT, subject to all driver checks. Never default. Operator-only. |

Each gate needs its own explicit operator approval (details in `docs/PROJECT_PLAN.md`):
1. **ROS Gate A — RX only:** `backend:=socketcan`, operator-confirmed interface names, `motor_tx_policy:=RX_ONLY`. Pending approval and confirmed interface names.
2. **Gate B — FD-only discovery:** `motor_tx_policy:=FD_ONLY`, explicit Discover; every TX payload must equal the FD frame. Pending approval.
3. **Gate C — single-motor ROS motion:** requires the Motor 6 joint-limit behavior to be understood, verified mapping/direction/limits, a physical-stop plan, and separate approval. Blocked by those prerequisites.
4. **12-motor commissioning:** requires the CAN expansion connector; one ID/joint at a time.

## Documentation map

- `README.md` — implementation summary and evidence boundary.
- `docs/PROJECT_PLAN.md` — **authoritative** plan, safety boundary, gates.
- `docs/HANDOVER_GUIDE_zh-TW.md` — pre-delivery items for the receiving agency (繁中).
- `docs/progress/` — dated progress reports. `docs/evidence/` — raw captures and screenshots (append-only).
- `docs/archive/` — historical, non-authoritative (task list, bring-up checklists).
- `Robot dog tech file/` — vendor PDFs: DEXMART CANopen v8, OMX MIT Mode v7, PJI106 datasheet, HI14 datasheets.

## Writing conventions

Match the docs' evidence vocabulary (`UNKNOWN`, `TBD`, `UNVERIFIED`, `OBSERVED`, named blockers such as `JOINT_LIMIT_SOURCE_UNRESOLVED`). In commits, docs and reports, state whether a result came from hardware, a manual bench test, or mock/offline. Do not claim hardware acceptance without an approved gate and evidence in `docs/evidence/`.

`CLAUDE_zh-TW.md` is a human-readable translation of this file; keep them in sync.
