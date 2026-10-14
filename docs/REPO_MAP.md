# Repository map

Moved out of `CLAUDE.md` on 2026-10-01 to keep it short. Cite code by symbol name, not line number.

## Key files

| Path | Role |
|---|---|
| `can_control/ros2/motor_runtime.py` | Motor runtime; **TX policy fence** in `MitMotorRuntime._send_locked` (RX_ONLY blocks all TX; FD_ONLY passes only `FF FF FF FF FF FF FF FD`); the default policy (`RX_ONLY`) is set in `MitMotorRuntime.__init__`. An enabled motor with no staged command gets an FC keep-alive from `_keepalive_locked` (≤ `enable_keepalive_hz`, MOTION only; drive response `UNVERIFIED`, see `docs/PROJECT_PLAN.md`). The FD-only safe poll keeps running after an Enable and skips enabled or commanded motors (2026-10-06; `tests/test_safe_poll_with_enabled.py`). |
| `can_control/ros2/multibus_runtime.py` | `MultiBusMotorRuntime`: one `MitMotorRuntime` per CAN bus (`MotorConfig.bus`), E-stop/reset/shutdown fan out to every bus, `bus_fault_policy` (`isolate` default, or `all_stop`). Offline/mock only so far; which motor sits on which bus is `UNKNOWN`. |
| `can_control/ros2/command_hold.py` | GUI-side 20 Hz re-send of a staged command (on a command older than `command_timeout_sec`, 0.35 s, the driver holds the last position by default, `command_timeout_action=hold`; see `docs/PROJECT_PLAN.md`). A rejection or a lost service releases the hold; it never auto-resumes. |
| `can_control/joint_frame_derivation.py`, `can_control/stand_sequence.py` | Offline: derive a PROPOSED joint frame into `config/motors.derived_proposal.json` (never `motors.json`; unknown stays `UNKNOWN_NEEDS_BENCH`); ramp planner for a coordinated pose change. |
| `can_control/urdf_limits.py` | Offline (numpy, no CAN/ROS): joint-limit PROPOSAL per leg from the URDF kinematics and CAD meshes (point-cloud collision proxy, collision-free joint box around the stand pose `STAND_DEG`, 5° margin) into `config/motors.urdf_limits_proposal.json`. `PROVISIONAL`; never writes `motors.json`. Method and results: `docs/design/2026-10-04_urdf_sim_limits.md`. Test: `tests/test_urdf_limits.py`. |
| `can_control/hmi/calibrate.py`, `can_control/leg_candidate.py` | Bench calibration against the URDF stand pose (read-only: stand-pose capture `ref_p`/`ref_q`, measured direction, raw travel, comparison with the simulation proposal) and a CANDIDATE motor config built from a saved session (`config/motors.<LEG>_candidate.json` + notes; refuses to write `motors.json`; `enabled_in_config`/`mapping_confirmed` stay false unless the operator passes the flags). Test: `tests/test_hmi_calibrate.py`. Monday steps: `docs/checklists/2026-10-05_monday_rr_rl_bench.md`. |
| `can_control/fence_stamp.py`, `tests/conftest.py`, `tests/test_fence_stamp_session.py` | TX fence stamp: digest of the TX-path files, written by `conftest.py` only after a full passing run of `tests/test_tx_policy_fence.py` (a node id, one parameter per test or `--collect-only` writes nothing; `test_fence_stamp_session.py` checks that); read by the guard and by `MotorDriverNode` before a socketcan start. |
| `can_control/hmi/` | Operator HMI (PySide6; `python3 -m can_control.hmi.app`, started by `docs/checklists/hmi_clean.sh`): `app.py`, `screens.py`, `widgets.py`, `theme.py` (UI); `live.py` (live mode, the only path that sends commands; since 2026-10-05 several commissioned joints may hold at once, each confirmed separately, one failing releases all; since 2026-10-06 「整腿出力」 enables a leg hip→thigh→calf after checking all of them, and an Enable is refused early when the position is already outside the limits; tests `tests/test_hmi_live.py`, `tests/test_hmi_live_leg.py`), `sweep.py` (three-capture calibration of one joint on the 校準 page since 2026-10-14: +end, -end and a zero pose whose URDF joint angle the operator reads off the 3D view, giving direction, zero_offset = p_zero - direction*q, raw limits; writes one slot of `config/motors.json` only after the operator's 1 s approval, with a backup; tests `tests/test_sweep_calib.py`, `tests/test_hmi_sweep_page.py`), `pose.py`/`poses.py` (pose mode, ROS only with `--allow-pose-ros`), `ros_bridge.py`, `mock_source.py`, `sim_source.py` (data sources), `model.py`, `oplog.py`, `charts.py`, `robot_view.py`, `urdf_model.py`, `build_assets.py`, `prototype.py`; design: `DESIGN.md`, `docs/design/`. |
| `can_control/ros2/motor_node.py` | Motor ROS boundary; `backend` parameter defaults to `mock`; `motor_can_interface` (one bus) or `motor_can_interfaces` (`front=can0,rear=can1`), not both. |
| `can_control/ros2/imu_node.py`, `imu_runtime.py` | HI14 ROS driver. |
| `can_control/ros2/gui.py` | Production ROS-aware GUI (`dexmart_ros_gui`). |
| `can_control/mit_codec.py` | Pure offline MIT codec (`encode_mit_command`, `pack_special_command`, `decode_feedback`). |
| `can_control/imu_canopen.py` | Read-only HI14 TPDO1–4 decoder. |
| `can_control/socketcan_transport.py` | SocketCAN transport (python-can). |
| `can_control/gs_usb_transport.py` | python-can transport for gs_usb adapters. |
| `can_control/interface_status.py` | Read-only SocketCAN interface inspection. |
| `can_control/usb2can_serial.py`, `can_control/usb2can_bridge.py` | SOULDE／DingLAB USB2CAN serial codec and the tty <-> vcan bridge (`--tx` enables vcan -> adapter; default RX-only). Deploy: `deploy/ipc/81-dexmart-usb2can.rules`, `deploy/ipc/dexmart-usb2can@.service`. Tests: `tests/test_usb2can_serial.py`, `tests/test_usb2can_bridge.py`, `tests/test_ipc_usb2can_deploy.py`. |
| `can_control/mit_panel.py` | Direct Debug GUI (`dexmart_direct_gui`), MOCK and FD-only modes; bypasses ROS. |
| `can_control/m2_can_backend.py` | SocketCAN worker with a deliberately FD-only transmit surface (Direct Debug). |
| `can_control/motor_manager.py`, `motor_model.py`, `panel_safety.py` | 12-slot registry, state models and fail-closed command validation (`panel_safety.validate_motor_command`), shared by Direct Debug **and** the ROS driver (`MitMotorRuntime` → `MotorManager.request_enable` / `apply_command`). |
| `can_control/node6_cli.py` | Node 6 tool: `decode` (offline), `listen` (RX), `preflight` (read-only SDO reads — transmits requests; `--confirm-node-id` accepts 1–15, default drive identity check aborts unless `--allow-unknown-identity`), `special enable/disable` (Node 6 only). |
| `can_control/sdo_preflight.py`, `drive_ranges.py` | Node 6 SDO inventory → MIT quantization ranges. |
| `config/motors.json` | 12 slots named `{leg}_{joint}`. Field semantics (`enabled_in_config` is the real gate; `mit_p_max`/`mit_v_max`/`mit_t_max` per-drive ranges, null = unread → Enable and commands refused; `direction`/`zero_offset` set together, limits stay raw; optional `bus`) are specified in `docs/PROJECT_PLAN.md` "Motor configuration". Which slots are filled today: `docs/HANDOFF.md` §4. Never write derived or guessed values here; proposals go to `config/motors.derived_proposal.json`. |
| `ros2_ws/src/dexmart_msgs/` | Native ROS IDL msgs/srvs. |
| `ros2_ws/src/dexmart_bringup/` | `launch/system.launch.py`, `config/system.yaml`. |
| `ros2_ws/src/can_control` | Symlink to the project root. |

`dexmart_msgs` uses `.idl` sources on purpose: the Lyrical `.msg/.srv` adapter corrupts paths under non-ASCII directories such as `桌面/…/robot_dog` (formerly `中研院機器狗`).

## Offline test coverage

They cover the TX fence, per-drive MIT ranges, the command hold and the command timeout (`hold` default, `release`; see `docs/PROJECT_PLAN.md`), the Enable keep-alive, scheduler fault isolation, multi-bus routing/E-stop, the joint frame, the derivation tool, the ramp planner, the MIT codec, the Direct Debug FD-only fence and the HI14 decoder. Since 2026-10-01 also: the HMI (`tests/test_hmi_*.py`: app, live, pose, IMU, URDF, calibration page, three-capture calibration; they read the fixed snapshot `tests/fixtures/motors_20261001.json` through an autouse fixture in `tests/conftest.py`, not the bench `config/motors.json`), `leg_candidate`/`calibrate`/`urdf_limits` (`test_hmi_calibrate.py`), the fence-stamp session rule (`test_fence_stamp_session.py`), and the CAN guard (`.claude/hooks/test_can_guard*.py`, not part of `tests/`).

Motor 6 regression vector (offline check, no CAN):

```bash
python3 -c "from can_control.mit_codec import encode_mit_command; print(encode_mit_command(0.0, 1.0, 0.0, 1.0, 0.0).hex(' ').upper())"
# 7F FF 81 F0 00 33 37 FF   (p=0, v=+1 rad/s, Kp=0, Kd=1, tau_ff=0)
```

## Documentation inventory

Routing by question lives in `docs/CONTEXT_INDEX.md`; this list is only the file inventory (moved out of `CLAUDE.md` 2026-10-01).

- `README.md` — implementation summary and evidence boundary.
- `docs/PROJECT_PLAN.md` — **authoritative** plan, safety boundary, gates.
- `docs/CONTEXT_INDEX.md`, `docs/HANDOFF.md`, `docs/PROJECT_MEMORY.md` — context routing, current state, long-term memory.
- `docs/motor_can_params.md` — per-motor drive parameters read over CAN (registry; the raw JSONL stays in `docs/evidence/`).
- `docs/HANDOVER_GUIDE_zh-TW.md` — pre-delivery items for the receiving agency (繁中).
- `docs/manual/USER_MANUAL_zh-TW.md` — install and operation manual for outside users (繁中, draft 2026-10-10; screenshots in `docs/manual/img/` are MOCK).
- `docs/manual/ENVIRONMENT_zh-TW.md` — environment reference shipped with the bundle (acceptance checklist IPC #3): where each setting lives and its delivered value (IPC, PC, network), IPC OS/ROS 2/Python versions and installed packages read on the AAEON 2026-10-13, autostart files and enable/disable, IMU wiring (not configured on the delivered IPC), rebuilding an IPC.
- `docs/manual/MOTOR_5_6_SETUP_zh-TW.md` — procedure for the receiving site to mount motors 5 and 6 and calibrate the whole FR leg (slot 4 FR_hip, 5 FR_thigh, 6 FR_calf; operator decision 2026-10-13: slot 4 is left to ITRI): wiring, IDs, slot 5 fields, GUI three-capture calibration, copy to the IPC, single-joint test (2026-10-13; not run end to end on hardware).
- `deploy/bundle/` — offline installers: `build_bundle.sh ipc|pc` (bench machine, needs internet) packs debs, wheels and an allowlisted source tree (`SHIPPED_PATHS`: code, config, deploy, tests, `docs/manual/`, two checklist scripts; no internal docs or evidence, since 2026-10-13) into one `.run`; `install.sh` is the part that runs on the target. `deploy/pc/dexmart_gui.sh` starts the GUI on a PC as a client of the IPC driver. Status and what was tested: `docs/HANDOFF.md` §5.
- `deploy/windows/` — Windows 11 (WSL2) hand-over files: `setup_windows.ps1` via `1_setup.bat` sets mirrored networking and runs the PC bundle inside Ubuntu 22.04; `2_start_gui.bat`, `3_start_gui_mock.bat`; `build_bundle.sh pc` copies them into `dexmart-windows-<version>/`.
- `deploy/pc/README_zh-TW.txt` — README of the Ubuntu hand-over folder `dexmart-linux-<version>/` (`build_bundle.sh pc`); the installer writes two desktop launchers (GUI, GUI mock) on a non-WSL PC. `install.sh` picks offline (22.04) or online (24.04 Jazzy, 26.04 Lyrical) from the OS codename.
- `docs/progress/` — dated progress reports. `docs/evidence/` — raw captures and screenshots (append-only). `docs/reviews/` — dated review reports (offline).
- `docs/todolist.md`, `docs/checklists/` — operator to-do and bench preparation sheets; not evidence. Scripts there (`ros_gate_a.sh`, `ros_gate_b.sh`, `*_probe.py`, `hmi_clean.sh`, `ros_gui_clean.sh`, `can_bench_helpers.sh`) are bench helpers, not tests.
- `docs/design/` — HMI design notes, decisions and screenshots; `DESIGN.md` (root) — design-system summary for agents. `docs/acceptance/` — acceptance checklist draft. `config/motors.development.example.json` — example only.
- `docs/archive/` — historical, non-authoritative (task list, bring-up checklists). `docs/superpowers/plans/` — plans, not implementations.
- `Robot dog tech file/` — vendor PDFs: DEXMART CANopen v8, OMX MIT Mode v7, PJI106 datasheet, HI14 datasheets.
