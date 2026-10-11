# CLAUDE.md — DEXMART Quadruped Robot Dog (中研院機器狗)

ROS 2 control software for a 12-joint quadruped. PJI106/OMS2 joint motors use **Raw MIT over SocketCAN**; the HI14 IMU is **received** as CANopen TPDO telemetry. The production GUI is a ROS 2 client and never owns a CAN socket. A CANopen LiDAR and three USB RealSense D435f cameras are in the hardware inventory but not integrated. No Radar is in scope.

This machine is the **hardware bench machine**: real motors may be on the bus. The harness (`.claude/`) enforces the rules below; read them before touching anything that can reach CAN.

## Start here (context recovery)

Start `claude` from this directory (`robot_dog/`), not from the parent `Dexmart/` — see the launch-directory limit under Harness. At the start of a task read, in order, then load anything else only when needed:

1. This file — safety rules and the map.
2. `docs/CONTEXT_INDEX.md` — which document answers which question, what is authoritative vs historical, and the registered document conflicts.
3. `docs/HANDOFF.md` — current goal (may be "to be confirmed"), blockers, next step, checks run. It is volatile: check its date and `git status` first.
4. `docs/PROJECT_MEMORY.md` — when a past decision, preference or pitfall may matter.
5. `docs/WORKFLOW.md` — how a task is run (brief first, test red-then-green, self-verify, one diff-only review, stop-loss); operator request of 2026-10-04.

Then use the authority order: architecture and gates → `docs/PROJECT_PLAN.md`; implementation status → the code; hardware verification → `docs/progress/` §9 and `docs/evidence/` **including the test conditions**. A plan is not an implementation; a past pass is not a current re-test; outside the standing non-motion permission (Safety rules), a past hardware authorization is not authorization for the next operation.

## Safety rules (mandatory)

Operator policy of 2026-09-30 (`docs/PROJECT_MEMORY.md`): only signals that can make a motor run or hold torque are operator-only; everything else Claude may do without asking, and the operator does the final acceptance.

### NEVER
- **Send a CAN signal that can make a motor run or hold torque**, from a command, a script or a config: `motor_tx_policy` `MOTION` (Gate C; in a command, launch argument, params or config file), enter motor mode (`node6_cli special enable`, FC payload `FF…FC`), MIT command frames, set-zero (`FF…FE`; Set Zero is intentionally not exposed), EEPROM or drive-parameter writes (SDO download), CiA 402 controlword or target writes, NMT/SYNC/PDO frames. Claude prepares these commands; the operator runs them in their own terminal.
- **Transmit from code the guard cannot check**: scripts or inline code that call `send` on a CAN socket or shell out to CAN tools, `cangen`, `cangw`, `canfdtest`, `can_player`, `can_bridge`. Send with `cansend`/`canplayer` (every frame is checked) or the fenced tools.
- **Change non-CAN networking** (other interfaces, `networkctl`, `nmcli`): the operator's laptop reaches ROS 2 over SSH.
- **Present mock/offline results as hardware verification.** Keep three categories separate: hardware evidence in `docs/evidence/` / `docs/progress/`; manual bench observation outside ROS 2; mock/offline runs.
- **Invent hardware values**: motor IDs, joint mapping, direction, zero offset, limits, bitrates, interface names. Unknown values stay `UNKNOWN`/`TBD`/null.
- **Modify or delete existing files in `docs/evidence/`.** Evidence is append-only; add a new dated file instead.
- **Enable several motors together** before each has been individually commissioned.

### ALLOWED without asking (the guard checks each call)
- Read and listen: `candump`, `node6_cli listen` / `preflight` (SDO reads), interface state and statistics.
- Send Exit Motor Mode (FD) and SDO read requests: `cansend` (allowlist: FD to motor IDs 1–15, SDO upload requests to nodes 1–127), `canplayer -I <log>` when every frame passes the same allowlist, `node6_cli special disable`.
- Configure CAN interfaces `can*`, `vcan*`, `vxcan*`, `slcan*` (`ip link set … type can bitrate …`, CAN kernel modules, `slcand`), except while a DEXMART driver owns that interface.
- Run the ROS driver on real CAN with `motor_tx_policy` `RX_ONLY` or `FD_ONLY` (ROS Gates A/B), including `/motor/discover`, `/motor/safe_feedback_poll` and `/motor/e_stop`. A socketcan motor launch needs a current TX fence stamp: after any change to the TX path run `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_tx_policy_fence.py -q`.
- Edit safety-critical files. The fence stamp re-checks the TX path before the next hardware launch, and every Gate report lists the diff of these files since the last verified run.

### MUST
- Before sending FD (Discover, safe polling, E-stop, `special disable`), make sure no motor is holding a load: FD releases torque and a loaded joint drops.
- Treat a motor as commissioned **only** when its slot in `config/motors.json` has `mapping_confirmed`, non-null safety limits and `enabled_in_config` **and** that mapping, direction and those limits were verified under the gates in `docs/PROJECT_PLAN.md`. A value present in the file is not proof it was verified. Which slots meet this, which IDs answer on the bus and what is still `UNKNOWN` per motor is maintained in `docs/HANDOFF.md` §4 and `docs/motor_can_params.md`, not here.
- Treat **`docs/PROJECT_PLAN.md`** as authoritative for architecture and gates. `docs/archive/task_list.md` is a non-authoritative backlog.
- Keep launch defaults safe: `backend=mock`, `motor_tx_policy=RX_ONLY`, blank CAN interfaces, `start_gui=false`.

## Harness (`.claude/`)

`.claude/hooks/can_guard.py` is the PreToolUse guard that implements the Safety rules (never returns allow; any internal error → ask; audit log `~/.local/state/dexmart/guard.jsonl`). The global `~/claude-harness-v2` runs the same guard from any directory. Hook, skill and TX-fence file inventory, the guard's full deny/ask list and the guard tests: `docs/HARNESS.md`.

Known limits — the harness is a guard layer, not the safety system:
- This file and `.claude/settings.json` load only when `claude` starts in this directory (not in the parent `Dexmart/` or a subdirectory); `.claude/settings.local.json` is this repo's own local file (robot_dog has been its own git root since the 2026-10-03 split; the file is untracked via `.git/info/exclude`), so it also loads only from here.
- The guard sees command text plus the scripts and `python -m` modules a command names; it does not follow imports or generated code. If the hook cannot run, only the backup `deny` rules remain.
- Edits to the guard itself (`can_guard.py`, `~/claude-harness-v2/hook.py`, the settings files that register the hooks) ask the operator. Since 2026-10-08 the global hook turns every other guard `ask` into `deny` when the command shows any CAN word (interface name, transmit tool, AF_CAN, `import can`, `motor_tx_policy`) and into `allow` otherwise, so unattended work does not stop at dialogs (`docs/design/2026-10-08_can_guard_requirements.md`). The auto-mode classifier also refuses Claude's own harness changes (`[Self-Modification]`).
- The real safety boundary is the code-level TX fence (`RX_ONLY` default, `FD_ONLY` passes only FD), the fence stamp and the physical E-stop.
- Further limits (old-account sandbox, what the guard tests do not cover): `docs/HARNESS.md`.

## Hardware status

Not maintained in this file (it went stale within a week). Hardware results and the Verified/Unverified matrix: `docs/progress/` (latest dated report, §9) and `docs/evidence/`. Current per-motor state, open blockers and what is still `UNKNOWN`: `docs/HANDOFF.md` §3–4. Drive parameters read over CAN: `docs/motor_can_params.md`. Plan-level constants (feedback ID range, HI14 COB-IDs, bitrates): `docs/PROJECT_PLAN.md`.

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

Full file table: `docs/REPO_MAP.md`. The two that carry safety rules:

- `can_control/ros2/motor_runtime.py` — **TX policy fence** in `MitMotorRuntime._send_locked` (`RX_ONLY` blocks all TX; `FD_ONLY` passes only `FF FF FF FF FF FF FF FD`); the default policy (`RX_ONLY`) is set in `MitMotorRuntime.__init__`.
- `config/motors.json` — 12 slots; all 12 slots are named `{leg}_{joint}` (e.g. `RR_hip`; slot 11 `FL_thigh` since 2026-10-08, slot 12 `FL_calf`); `enabled_in_config` is the real gate. Never write derived or guessed values here; proposals go to `config/motors.derived_proposal.json`. Field semantics: `docs/PROJECT_PLAN.md` "Motor configuration"; filled slots today: `docs/HANDOFF.md` §4.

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

Launch arguments: `backend` (mock), `motor_backend` / `imu_backend` (default to `backend`; lets one node use `socketcan` while the other stays `mock`, e.g. with a single CAN adapter), `start_gui` (false), `start_imu` (true; false = no IMU node), `motor_can_interface` (""), `motor_can_interfaces` ("", e.g. `front=can0,rear=can1`), `bus_fault_policy` (isolate), `motor_tx_policy` (RX_ONLY), `imu_can_interface` (""), `joint_config_path`, `params_file`. `ros2_ws/src/dexmart_bringup/config/system.yaml` also sets `motor_can_bitrate: 1000000`, `imu_can_bitrate: 500000`, `imu_node_id: 8`, `control_rate_hz: 50.0`, `enable_keepalive_hz: 5.0` (0 disables the enabled-idle FC keep-alive). Parameters are read once at startup and are read-only afterwards. No node runs `ip link` or changes a CAN interface.

Offline tests (`tests/`, fake transports, no CAN; rebuilt from 2026-09-29 after the original suite was removed in the 2026-09-25 cleanup):

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests -q   # the variable keeps the ROS pytest plugins from failing on a missing `yaml`
```

They are mock/offline results, not hardware verification; the mock backend never runs the scheduler, so timeouts are only testable with a fake transport. `tests/test_ros_nodes_mock.py` runs only with a sourced workspace and `/usr/bin/python3` (the shell `python3` is a venv without `em`; `docs/PROJECT_MEMORY.md` P-18). A bare `pytest` is limited to `tests/` by `setup.cfg` (P-19). Suite coverage and the Motor 6 regression vector: `docs/REPO_MAP.md`; latest pass count and date: `docs/HANDOFF.md` §3, not here.

## ROS interfaces

Types, units and semantics: `docs/PROJECT_PLAN.md`, section "ROS packages and topic/service contract".

- Topics: `/joint_states`, `/motor_status`, `/motor_commands`, `/imu/data`, `/imu/euler`, `/diagnostics`. `/joint_states` carries only fresh assigned feedback; missing joints are not fabricated. Every `/motor_commands` entry passes driver-side validation.
- Services: `/motor/enable`, `/motor/set_command`, `/motor/e_stop`, `/motor/discover`, `/motor/safe_feedback_poll`, `/motor/set_mapping`. Command modes: `DISABLED`, `POSITION`, `VELOCITY`, `RAW_MIT`.
- Software E-stop is not a physical E-stop; under `RX_ONLY` it latches but cannot send FD.

## TX policy and hardware gates

| Policy | Behavior |
|---|---|
| `RX_ONLY` | Default. Receive only; every TX blocked, including shutdown FD. |
| `FD_ONLY` | Only `FF FF FF FF FF FF FF FD` passes. For discovery / safe polling (≤10 Hz per ID). |
| `MOTION` | FC + cyclic MIT, subject to all driver checks. Never default. Operator-only. |

Gates (details in `docs/PROJECT_PLAN.md`):
1. **ROS Gate A — RX only:** `backend:=socketcan`, confirmed interface names, `motor_tx_policy:=RX_ONLY`. Standing operator permission since 2026-09-30; needs a current fence stamp.
2. **Gate B — FD-only discovery:** `motor_tx_policy:=FD_ONLY`, explicit Discover; every TX payload must equal the FD frame (check with `candump`). Standing operator permission since 2026-09-30; no motor may be holding a load.
3. **Gate C — single-motor ROS motion:** operator-only; requires verified mapping/direction/limits, a physical-stop plan, and separate approval.
4. **12-motor commissioning:** requires the CAN expansion connector; one ID/joint at a time; every motion step is operator-only.

## Documentation map

Routing by question: `docs/CONTEXT_INDEX.md`. File inventory (code and documents): `docs/REPO_MAP.md`. Authoritative plan: `docs/PROJECT_PLAN.md`.

## Writing conventions

Match the docs' evidence vocabulary (`UNKNOWN`, `TBD`, `UNVERIFIED`, `OBSERVED`, named blockers such as `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK` or `JOINT_LIMIT_SOURCE_UNRESOLVED`). A named blocker is never deleted from a document; when its status changes, narrow it and add a row to the superseded table in `docs/PROJECT_MEMORY.md`. In commits, docs and reports, state whether a result came from hardware, a manual bench test, or mock/offline. Do not claim hardware acceptance without an approved gate and evidence in `docs/evidence/`.

`CLAUDE_zh-TW.md` is a human-readable translation of this file; keep them in sync.

## Maintaining context

These are conventions, not automation. The only automatic behavior in this repo is what the hooks in `.claude/` do (SessionStart reports CAN interfaces, bus owners and the fence stamp; PreToolUse guards commands and edits) and `tests/conftest.py`, which writes the fence stamp after a fully passing fence-test run. No hook updates any document; do not claim that memory updates itself.

**One owner per fact** — other documents link to it instead of copying:

| Kind of information | Owner |
|---|---|
| Rules, launch-directory limit, reading order | this file |
| Architecture, gates, ROS contract | `docs/PROJECT_PLAN.md` |
| Hardware results, Verified/Unverified matrix, blockers | `docs/progress/` (latest dated report) and `docs/evidence/` |
| Which document to read; document conflicts | `docs/CONTEXT_INDEX.md` |
| Current goal, next step, checks run, uncommitted state | `docs/HANDOFF.md` |
| Preferences, decisions and reasons, pitfalls, superseded conclusions | `docs/PROJECT_MEMORY.md` |
| Harness files, hooks, skills, guard rules in detail | `docs/HARNESS.md` |
| Code and document inventory, test coverage | `docs/REPO_MAP.md` |

**When to update:**
- **Start of a task:** read in the order under "Start here". If `docs/HANDOFF.md` says the goal is to be confirmed, ask the operator; do not infer it from the newest plan file.
- **During work:** update `docs/HANDOFF.md` when a decision is made, a blocker appears or clears, or a verification status changes — not only at the end. Put a durable decision or pitfall into `docs/PROJECT_MEMORY.md`.
- **End of a task or handover:** record in `docs/HANDOFF.md` what changed, which checks were actually run and their result (labelled hardware / manual bench / mock-offline), what remains, and the next concrete action.
- **A conclusion stops being true:** do not delete it. In the "被取代的結論" (superseded conclusions) table of `docs/PROJECT_MEMORY.md` record what replaced it, why, and the date. Never let a summary drop `UNKNOWN`, `UNVERIFIED` or a named blocker.
- **Hardware authorization:** the operator's standing permission of 2026-09-30 covers only operations that cannot make a motor run (Safety rules). Anything that can make a motor run is authorized by the operator per operation; never record such an authorization as standing permission.
- **Do not store:** secrets, credentials, unrelated personal information, raw chat, transient output, unverified guesses, one-off failures. Do not edit existing files in `docs/evidence/`; register a discrepancy in `docs/CONTEXT_INDEX.md` instead.
- **Keep this file short.** Details go to a linked document. Cite code by symbol name, not line number. Update `CLAUDE_zh-TW.md` in the same change.
