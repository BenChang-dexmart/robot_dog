# Harness reference

Moved out of `CLAUDE.md` on 2026-10-01 to keep it short. Owner of the harness details; the rules themselves stay in `CLAUDE.md` (Safety rules). Change `.claude/` only when the operator asks (guard `ask`).

## Files

| File | Role |
|---|---|
| `.claude/settings.json` | Registers hooks; backup `deny` rules for tools that are never allowed (`cangen`, `cangw`, `can_player`, `can_bridge`); `allow` rules for safe commands (`colcon build`, `candump`, `ip -br link`, `pytest`). |
| `.claude/hooks/can_guard.py` | PreToolUse guard for Bash/Edit/Write/NotebookEdit implementing the Safety rules. **deny**: `MOTION` anywhere, `special enable`, `cansend`/`canplayer` frames outside the FD / SDO-read allowlist, CAN tools whose frames it cannot check, code that transmits, non-CAN network changes; CAN interface or module changes and `/motor/enable`, `/motor/set_command`, `/motor/set_mapping`, `/motor_commands`, `ros2 bag play` while a DEXMART driver owns the bus (lock in `$XDG_RUNTIME_DIR` or `/tmp`); a socketcan motor launch without a current fence stamp; changes to existing evidence; hand-written fence stamps. **ask**: changes to the Claude Code harness (`.claude/` settings, hooks and skills, `~/.claude` settings, `~/claude-harness*`). Reads directly named scripts and `python -m` modules; relative paths resolve against the payload `cwd` and follow symlinks; here-document bodies are data unless a shell reads them. Never returns allow. Any internal error → ask (fail closed). Audit log: `~/.local/state/dexmart/guard.jsonl`. |
| `.claude/hooks/session_context.py` | SessionStart: CAN interfaces, DEXMART bus owners and the fence-stamp status. |
| `can_control/fence_stamp.py`, `tests/test_tx_policy_fence.py`, `tests/conftest.py` | TX fence tests. A fully passing run that includes every fence test writes the stamp (`~/.local/state/dexmart/fence_stamp.json`) over the TX-path files; the guard requires it for socketcan motor launches. It assumes the driver runs these source files, as after `colcon build --symlink-install`. |
| `.claude/hooks/test_can_guard.py`, `test_can_guard_paths.py` | `python3 -m pytest .claude/hooks -q` — run after any guard change. |

Skills (loaded when `claude` starts; the guard asks before any change to them):
- `can-trace-analysis` (`.claude/skills/`, in this repo) — offline analysis of captures already recorded (`candump -L` logs, `docs/evidence/` JSONL). Never captures or transmits.
- `dexmart-can` (`~/.claude/skills/`, this machine only) — Dexmart drive CAN protocol reference built from the vendor PDFs: OMX MIT frames, CANopen SDO/PDO/NMT, drive parameters and object indices.
- `ros2-engineering-skills` (third-party, https://github.com/dbwls99706/ros2-engineering-skills, Apache-2.0) — general ROS 2 engineering guidance: launch, QoS/DDS, colcon/ament, lifecycle, ros2_control, testing. Advisory only; it never overrides the Safety rules or the CAN guard. Installed 2026-09-30 as a knowledge-only copy (v1.6.1) in `~/.claude/skills/`, deliberately without the upstream plugin hooks; do not enable the `ros2-engineering` plugin as well. Its validators need PyYAML, which the system `python3` lacks.
- `qt-ui-design` (Qt Company, BSD-3-Clause or commercial) and `hmi-design-full` (timhok, MIT) — UI/UX and operator-HMI design rules for the GUI work and the `ui-designer` agent. Third-party, advisory only, knowledge-only copies in `.claude/skills/` with pinned commits and review notes in each `SOURCE.md` (installed 2026-10-01); never auto-updated. UI inputs and the existing URDF facts: `docs/design/ui_inputs.md`.

Agents (`.claude/agents/`, loaded when `claude` starts in this directory):
- `acceptance` (added 2026-10-02 at the operator's request) — independent, read-only acceptance inspector. It is called only when the operator asks for 驗收: (A) a task gate against the definition of done, or (B) delivery items against `docs/acceptance/acceptance_checklist.md`, which is still a draft. It re-runs offline tests and offscreen screenshots itself, to a temporary directory outside the repo, and never touches CAN or a driver.

## Known limits

The harness is a guard layer, not the safety system:
- It sees command text plus the scripts and `python -m` modules a command names directly; it does not follow imports or generated code.
- Reviewed 2026-10-04 (offline, by feeding the guard strings; nothing was sent). Fixed the same night at the operator's request: a CAN transmit tool named inside a subshell `( )`, `bash -lc`/`sh -ec`, `env -S`, an argument string for `ssh`/`eval`/`watch`/`flock`/`script`/`busybox`, a variable assignment, or split by backslash-newline is denied unless the string is one the guard parses itself (`bash -c`, `env -S` are, so an FD in them still passes); `. file.sh` and `bash < file.sh` scan the file like `source file.sh`; a params or config `.yaml`/`.yml`/`.json` whose `motor_tx_policy` value is not literally `RX_ONLY`/`FD_ONLY` (next-line value, YAML anchor/tag, escape) is denied; `ros2 service call` of `motor/enable|set_command|set_mapping` (relative or namespaced name, options such as `-r 1`) and `topic pub motor_commands` are matched in any spelling while a DEXMART driver owns a bus. **Still open (🟡, text-only limits, not fixed):** a launch file of your own (`x.py`, `x.launch.xml`) is not read; `canplayer` checks only the first `-I`; `motor_backend:=socket"can"` and other quoting/variable tricks (`X=cans; ${X}end`, `motor_tx_policy:=MOT""ION`) skip the stamp or policy check; a `.params` file written with the Write tool is not checked; the driver itself does not check the fence stamp.
- This file and `.claude/settings.json` load only when `claude` starts in this directory (not in the parent `Dexmart/` or a subdirectory). The global harness `~/claude-harness-v2` (installed 2026-09-30 into `~/.claude` with its `install.py`; `--uninstall` reverts it) runs this same guard from any directory. `.claude/settings.local.json` loads from the git root (`Dexmart/`).
- In auto mode a hook `ask` always prompts (the classifier may still deny, never silently approve). The classifier also reads this file, and it refuses Claude's own changes to the harness (`[Self-Modification]`) unless the operator explicitly asks for them.
- If the hook itself cannot run (e.g. `python3` missing), Claude Code proceeds; only the backup `deny` rules remain.
- The real safety boundary is the code-level TX fence (`RX_ONLY` default, `FD_ONLY` passes only FD), the fence stamp and the physical E-stop.
- The old account (`~/.claude-personal`) still uses `~/claude-harness` with a Bash sandbox; that sandbox hides `can0`, so hardware work runs in the new account (`~/.claude`, auto mode, no sandbox). Neither lives in this repo; do not assume them on another machine.
- `.claude/hooks/test_can_guard*.py` test only the guard's decisions. They are not a project test suite and say nothing about the ROS runtime.

