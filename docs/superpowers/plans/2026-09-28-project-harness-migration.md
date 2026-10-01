# 中研院機器狗 專案 harness 遷移計劃：改用共用 guard 引擎

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把 `.claude/hooks/can_guard.py` 的寫死 regex 改成「vendor 進來的共用引擎 + `hardware-can` profile + 專案自己的 `.claude/guard_rules.toml`」，行為完全不變，並補上「離線寫好、上線才跑的腳本」這個空窗。

**Architecture:** `~/claude-harness/install.sh --project` 把 `guardlib.py` 與 `hardware-can.toml` 複製到 `.claude/hooks/vendor/`。`can_guard.py` 變成約 30 行的薄包裝：載入兩個規則檔、呼叫引擎、import 失敗時輸出 `ask`。專案規則全部移到 `.claude/guard_rules.toml`。現有的 `test_can_guard.py` 一字不改，作為行為不變的回歸基準。

**Tech Stack:** Python 3.14（`tomllib`）、pytest、TOML。

**Spec:** 全域計劃書 `~/claude-harness/docs/superpowers/plans/2026-09-28-harness-profiles-engine.md` 的「設計決策」D1–D9。**本計劃依賴該計劃 Task 1–4 已完成並合併**：需要 `hooks/guardlib.py`、`profiles/hardware-can/rules.toml` 與 `install.sh --project`。

## Global Constraints

- **行為不變**：`.claude/hooks/test_can_guard.py` 不能修改，遷移後必須全部通過。
- Hook 輸出的 label 維持 `[can_guard]`；`.claude/settings.json` 的 hook 指令路徑不變（`python3 "$CLAUDE_PROJECT_DIR/.claude/hooks/can_guard.py"`）。
- `vendor/` 內的檔案只能用 `install.sh --project` 更新，不能手改；漂移由 `test_can_guard_vendor.py` 偵測。
- 專案必須自給自足：沒有 `~/claude-harness` 的機器 clone 這個 repo 時，hook 仍然能用；vendor 遺失時輸出 `ask`，不能 fail open。
- 本機是硬體基準機，**全部驗證都是離線的**（pytest、hook CLI、手動開 session）。不跑任何開 CAN socket 的指令，不改 `motor_tx_policy`，不動 `docs/evidence/`。結果一律標示為 mock/offline 或 manual observation，不是硬體驗證。
- 修改 `.claude/` 內任何檔案都會觸發 `can_guard` 的 ask，由操作員逐次核准。這是預期行為，不要繞過。
- git 根目錄是上層的 `Dexmart/`；stage 時用 `中研院機器狗/...` 的明確路徑，不用 `git add -A`；只在使用者要求時 push。
- `CLAUDE.md` 與 `CLAUDE_zh-TW.md` 要同步更新。

## Review Focus

1. **vendor 目錄遺失**（例如 `.gitignore` 誤排除、只複製 `can_guard.py`）→ `ask`。測試：Task 1 `test_hook_fails_closed_without_vendored_engine`。
2. **`guard_rules.toml` 遺失或語法錯誤** → `ask`，不能少掉專案規則繼續跑。測試：Task 1 `test_hook_fails_closed_when_project_rules_are_missing`、`test_hook_fails_closed_on_a_broken_rule_file`。
3. **vendor 副本和 `~/claude-harness` 不同步**（全域規則改了，專案沒重新 vendor）→ 測試失敗並提示重新執行的指令。測試：Task 1 `test_vendored_files_match_harness`。
4. **腳本內容掃描誤擋離線分析工具**（`can-trace-analysis` 的 `analyze_trace.py` import `mit_codec`）→ 必須照常放行。測試：Task 2 `test_offline_analysis_script_still_passes`。
5. **全域 guard 與專案 guard 同時執行**，兩者對同一指令的決定不一致 → Claude Code 取最嚴格的結果。沒辦法寫 unit test，在 Task 4 手動確認。

---

## 檔案結構（完成後）

```
中研院機器狗/.claude/
├── settings.json                  # 不變（Task 0 另外處理未 commit 的修改）
├── guard_rules.toml               # Task 1 新增：專案規則（原 can_guard.py 的 regex）
├── hooks/
│   ├── can_guard.py               # Task 1 改寫成薄包裝
│   ├── conftest.py                # Task 1 新增：隔離稽核 log
│   ├── session_context.py         # 不變
│   ├── test_can_guard.py          # 不變（回歸基準）
│   ├── test_can_guard_vendor.py   # Task 1 新增
│   ├── test_can_guard_scripts.py  # Task 2 新增
│   └── vendor/                    # Task 1 由 install.sh --project 產生
│       ├── guardlib.py
│       ├── hardware-can.toml
│       └── VERSION
└── skills/can-trace-analysis/     # 不變
```

---

### Task 0: 先處理目前未 commit 的 `.claude/` 修改（操作員決定）

目前 `git status` 顯示：
- `.claude/settings.json` 有未 commit 的修改：新增 `extraKnownMarketplaces`（`ros2-engineering-skills`，`v1.6.0`）與 `enabledPlugins`。
- `.claude/skills/can-trace-analysis/` 尚未加入版控。

這些修改和本計劃無關。先 commit 掉，遷移的 diff 才不會混在一起。

- [ ] **Step 1: 操作員確認這兩項要不要納入版控**

- [ ] **Step 2: 若同意，分兩個 commit（在 `Dexmart/` 根目錄執行）**

```bash
git add 中研院機器狗/.claude/skills/can-trace-analysis
git commit -m "Add can-trace-analysis skill for offline CAN capture analysis"
git add 中研院機器狗/.claude/settings.json
git commit -m "Enable ros2-engineering-skills plugin for the robot dog project"
```

`__pycache__/` 已被 `中研院機器狗/.gitignore` 排除。commit 前用 `git status --short 中研院機器狗/.claude` 確認沒有 `.pyc`。

---

### Task 1: vendor 引擎、搬規則、`can_guard.py` 改成薄包裝

**Files:**
- Create（由 install.sh 產生）：`.claude/hooks/vendor/guardlib.py`、`.claude/hooks/vendor/hardware-can.toml`、`.claude/hooks/vendor/VERSION`
- Create: `.claude/guard_rules.toml`
- Create: `.claude/hooks/conftest.py`
- Create: `.claude/hooks/test_can_guard_vendor.py`
- Modify: `.claude/hooks/can_guard.py`（整檔改寫）
- 不動：`.claude/hooks/test_can_guard.py`

**Interfaces:**
- Consumes（來自全域計劃）：`guardlib.load_rules(paths) -> RuleSet`、`guardlib.decide(rules, payload, can_live, extras=()) -> Decision`、`guardlib.run(label, decide_fn) -> int`、`guardlib.can_interfaces(sys_net=...)`、`Decision`
- Produces：`can_guard.decide(payload: dict, can_live: bool) -> Decision`（簽名與現行版本相同）、`can_guard.can_interfaces`、`can_guard.RULE_FILES`

- [ ] **Step 1: 確認回歸基準**

Run: `python3 -m pytest .claude/hooks -q -p no:cacheprovider`
Expected: 全部 PASS。記下通過數量，遷移後必須一致。

- [ ] **Step 2: 寫新測試**

`.claude/hooks/conftest.py`：

```python
import pytest


@pytest.fixture(autouse=True)
def _isolated_guard_log(tmp_path, monkeypatch):
    """Hook CLI tests must not append to the operator's real guard audit log."""
    monkeypatch.setenv("CLAUDE_GUARD_LOG", str(tmp_path / "guard-audit.jsonl"))
```

`.claude/hooks/test_can_guard_vendor.py`：

```python
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

HOOKS = Path(__file__).resolve().parent
VENDOR = HOOKS / "vendor"
HARNESS = Path.home() / "claude-harness"
GIT_STATUS = json.dumps({"tool_name": "Bash", "tool_input": {"command": "git status"}})


def run_hook(hook, stdin_text, env=None):
    return subprocess.run([sys.executable, str(hook)], input=stdin_text, capture_output=True,
                          text=True, timeout=10, env=env)


def copy_hook(tmp_path, with_vendor=True, rules_text=None):
    hooks = tmp_path / ".claude" / "hooks"
    if with_vendor:
        shutil.copytree(VENDOR, hooks / "vendor")
    hooks.mkdir(parents=True, exist_ok=True)
    shutil.copy(HOOKS / "can_guard.py", hooks / "can_guard.py")
    if rules_text is not None:
        (tmp_path / ".claude" / "guard_rules.toml").write_text(rules_text)
    return hooks / "can_guard.py"


def assert_asks(result):
    assert result.returncode == 0
    out = json.loads(result.stdout)["hookSpecificOutput"]
    assert out["permissionDecision"] == "ask"
    assert out["permissionDecisionReason"].startswith("[can_guard]")


def test_hook_fails_closed_without_vendored_engine(tmp_path):
    assert_asks(run_hook(copy_hook(tmp_path, with_vendor=False), GIT_STATUS))


def test_hook_fails_closed_when_project_rules_are_missing(tmp_path):
    assert_asks(run_hook(copy_hook(tmp_path), GIT_STATUS))


def test_hook_fails_closed_on_a_broken_rule_file(tmp_path):
    hook = copy_hook(tmp_path, rules_text='[[bash]]\naction = "deny"\npatern = "x"\nreason = "typo"\n')
    assert_asks(run_hook(hook, GIT_STATUS))


def test_decisions_are_audited_with_the_project_label(tmp_path):
    log = tmp_path / "audit.jsonl"
    stdin = json.dumps({"tool_name": "Bash", "tool_input": {"command": "ros2 param load /x p.yaml"}})
    run_hook(HOOKS / "can_guard.py", stdin, env={**os.environ, "CLAUDE_GUARD_LOG": str(log)})
    record = json.loads(log.read_text().splitlines()[-1])
    assert (record["guard"], record["decision"]) == ("can_guard", "ask")


@pytest.mark.skipif(not (HARNESS / "hooks" / "guardlib.py").is_file(),
                    reason="~/claude-harness is not installed on this machine")
@pytest.mark.parametrize("vendored, source", [
    ("guardlib.py", "hooks/guardlib.py"),
    ("hardware-can.toml", "profiles/hardware-can/rules.toml"),
])
def test_vendored_files_match_harness(vendored, source):
    assert (VENDOR / vendored).read_bytes() == (HARNESS / source).read_bytes(), (
        "vendored copy drifted; rerun: ~/claude-harness/install.sh --project <this project> --profile hardware-can")
```

- [ ] **Step 3: 確認新測試失敗**

Run: `python3 -m pytest .claude/hooks/test_can_guard_vendor.py -q -p no:cacheprovider`
Expected: FAIL，`FileNotFoundError`（`vendor/` 不存在）

- [ ] **Step 4: vendor 引擎（寫入 `.claude/`，操作員核准）**

在專案根目錄（`中研院機器狗/`）執行：

```bash
~/claude-harness/install.sh --project . --profile hardware-can
```

Expected：輸出 `vendored guard engine into ./.claude/hooks/vendor (<commit>): hardware-can`。`vendor/` 內有 `guardlib.py`、`hardware-can.toml`、`VERSION`。

- [ ] **Step 5: 建立 `.claude/guard_rules.toml`**

內容逐字搬自現行 `can_guard.py`。通用的 CAN deny、行內 Python `import can`、CAN 在線時執行腳本這幾條已經在 `vendor/hardware-can.toml`，這裡不重複：

```toml
# 中研院機器狗 project guard rules. Loaded after vendor/hardware-can.toml by .claude/hooks/can_guard.py.
# Python regexes in TOML literal strings ('...'; use '''...''' when the regex contains a single quote).
# Inline flags such as (?i) / (?s) go at the start of a pattern. Unknown keys are rejected at load time.
# After any change: python3 -m pytest .claude/hooks -q

# ---------------------------------------------------------------- deny

[[bash]]
action = "deny"
pattern = '(?s)\bnode6[_-]cli\b.*\bspecial\b.*\benable\b'
reason = "node6_cli 'special enable' enters motor mode (FC). Its confirmation flags are self-attested. The operator must run this in their own terminal; Claude may only prepare the command."

[[bash]]
action = "deny"
all = ['motor_tx_policy', '(?i)\bmotion\b']
reason = "motor_tx_policy MOTION is Gate C. The operator must run this in their own terminal; Claude may only prepare the command."

[[bash]]
action = "deny"
skip_read_only = false
pattern = '\b(rm|mv|truncate|shred)\b[^;&|\n]*?docs/evidence/'
reason = "docs/evidence/ is append-only; existing evidence must not be removed or modified."

# ---------------------------------------------------------------- ask (per-call operator approval)

[[bash]]
action = "ask"
pattern = '''(?i)\bbackend\s*(?::=|=|\s)\s*['"]?socketcan\b'''
reason = "Real-hardware backend (socketcan): hardware Gate A/B territory. Confirm the gate is approved."

[[bash]]
action = "ask"
pattern = '(?i)\bFD_ONLY\b'
reason = "FD_ONLY transmit policy: Gate B (disable-only discovery). Confirm separate operator approval."

[[bash]]
action = "ask"
pattern = '\bparams_file\s*:?='
reason = "Custom params_file can override backend / motor_tx_policy. Review the file before approving."

[[bash]]
action = "ask"
pattern = '\bros2\s+param\s+(set|load)\b'
reason = "Runtime ROS parameter change on a driver node. Review before approving."

[[bash]]
action = "ask"
pattern = '(?s)\bnode6[_-]cli\b.*\b(listen|preflight|special)\b'
reason = "node6_cli opens a real CAN interface (preflight sends SDO requests; special sends FD)."

[[bash]]
action = "ask"
pattern = '\b(dexmart_direct_gui|mit_panel)\b'
reason = "Direct-debug GUI owns a CAN socket and can transmit without the ROS TX policy."

[[bash]]
action = "ask"
pattern = '''\bros2\s+service\s+call\s+['"]?/motor/'''
reason = "Motor service call: with a real backend this can enable, command, or discover motors."

[[bash]]
action = "ask"
pattern = '\bsudo\b'
reason = "Privilege escalation."

[[bash]]
action = "ask"
pattern = '(?i)\bset[_ -]?zero\b|\beeprom\b|\bFF\s*FF\s*FF\s*FF\s*FF\s*FF\s*FF\s*F[CE]\b'
reason = "Set-zero / EEPROM / enter-motor-mode payloads are intentionally not exposed."

[[bash]]
action = "ask"
all = ['(?s)\bpython3?(?:\.\d+)?\b[^\n]*?(\s-c\b|<<)', 'AF_CAN|CAN_RAW|PF_CAN|\bimport\s+can\b|\bfrom\s+can\b|\bcan\.(Bus|interface)\b|SocketCANTransport|GsUsb|socketcan_transport|gs_usb_transport|m2_can_backend|ENTER_MOTOR_MODE']
reason = "Inline Python touching a CAN socket/transport."

[[bash]]
action = "ask"
skip_read_only = false
pattern = '(>>?|\btee\b|\bsed\s+-\S*i|\bcp\b|\bmv\b|\brm\b|\bln\b|\btruncate\b|\bchmod\b|\bshred\b)[^;&|\n]*?(\.claude/|docs/evidence/|system\.yaml|system\.launch\.py|motors\.json|SHA256SUMS)'
reason = "Shell write to a protected path (.claude/, docs/evidence/, safety defaults)."

# ---------------------------------------------------------------- file rules (Edit / Write / NotebookEdit)

[[file]]
action = "deny"
path = '/docs/evidence/'
must_exist = true
reason = "docs/evidence/ is append-only; create a new dated evidence file instead of modifying one."

[[file]]
action = "deny"
path = '\.(ya?ml|json)$|\.launch\.py$'
content = '(?i)motor_tx_policy[^\n]{0,60}?\bmotion\b'
reason = "Writing motor_tx_policy MOTION into a config/launch file is not allowed. The operator must run this in their own terminal; Claude may only prepare the command."

[[file]]
action = "ask"
path = '(^|/)\.claude(/|$)'
reason = "Change to the Claude Code harness (.claude/). Claude must not silently weaken its own guards."

[[file]]
action = "ask"
path = '(^|/)(can_control/ros2/motor_runtime\.py|can_control/ros2/motor_node\.py|can_control/socketcan_transport\.py|can_control/gs_usb_transport\.py|can_control/m2_can_backend\.py|can_control/panel_safety\.py|can_control/motor_model\.py|can_control/mit_codec\.py|can_control/node6_cli\.py|can_control/mit_panel\.py|dexmart_bringup/launch/system\.launch\.py|dexmart_bringup/config/system\.yaml|config/motors\.json|SHA256SUMS\.txt)$'
reason = "Safety-critical file (TX path, safety validation, or hardware defaults). Review before approving."
```

- [ ] **Step 6: 改寫 `.claude/hooks/can_guard.py`**

```python
#!/usr/bin/env python3
"""PreToolUse guard for CAN-bus hardware safety.

Engine: vendor/guardlib.py, copied from ~/claude-harness by `install.sh --project . --profile hardware-can`.
Do not edit vendor/ by hand. Rules: vendor/hardware-can.toml (copied) + ../guard_rules.toml (this project).
Fails closed: any internal error, missing engine or bad rule file -> "ask".
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

HOOKS = Path(__file__).resolve().parent
RULE_FILES = (HOOKS / "vendor" / "hardware-can.toml", HOOKS.parent / "guard_rules.toml")
LABEL = "can_guard"

try:
    sys.path.insert(0, str(HOOKS / "vendor"))
    from guardlib import Decision, load_rules, run
    from guardlib import can_interfaces  # noqa: F401  (re-exported for tests)
    from guardlib import decide as engine_decide
except Exception as exc:  # fail closed: a missing vendored engine must not let tool calls through
    if __name__ != "__main__":
        raise
    print(json.dumps({"hookSpecificOutput": {
        "hookEventName": "PreToolUse",
        "permissionDecision": "ask",
        "permissionDecisionReason": f"[{LABEL}] vendored guard engine unavailable ({type(exc).__name__}: {exc}); "
                                    "manual review required.",
    }}))
    sys.exit(0)


def decide(payload: dict, can_live: bool) -> Decision:
    return engine_decide(load_rules(RULE_FILES), payload, can_live)


if __name__ == "__main__":
    sys.exit(run(LABEL, decide))
```

- [ ] **Step 7: 跑全部 hook 測試**

Run: `python3 -m pytest .claude/hooks -q -p no:cacheprovider`
Expected: 全部 PASS。`test_can_guard.py` 的通過數量與 Step 1 相同，再加上 `test_can_guard_vendor.py` 的新測試。

- [ ] **Step 8: 用 hook CLI 做一次端對端確認（離線）**

把 payload 寫到 scratchpad，不要在指令字串裡直接寫危險指令：

`<scratchpad>/p_motion.json`：`{"tool_name": "Bash", "tool_input": {"command": "ros2 launch dexmart_bringup system.launch.py motor_tx_policy:=MOTION"}, "cwd": "/tmp"}`

```bash
CLAUDE_GUARD_LOG=<scratchpad>/audit.jsonl python3 .claude/hooks/can_guard.py < <scratchpad>/p_motion.json
```

Expected：`"permissionDecision": "deny"`，理由含 `Gate C`；`audit.jsonl` 有一行 `"guard": "can_guard"`。

- [ ] **Step 9: Commit（在 `Dexmart/` 根目錄）**

```bash
git add 中研院機器狗/.claude/hooks/vendor 中研院機器狗/.claude/guard_rules.toml 中研院機器狗/.claude/hooks/can_guard.py 中研院機器狗/.claude/hooks/conftest.py 中研院機器狗/.claude/hooks/test_can_guard_vendor.py
git commit -m "Move can_guard rules to guard_rules.toml on the vendored claude-harness engine

Behaviour unchanged: test_can_guard.py passes unmodified (offline pytest only, no CAN hardware)."
```

---

### Task 2: 專案層的腳本內容掃描

**Files:**
- Modify: `.claude/guard_rules.toml`（在 ask 區塊最後加一條）
- Create: `.claude/hooks/test_can_guard_scripts.py`

**Interfaces:**
- Consumes: Task 1 的 `can_guard.decide`；引擎的 `script_content` 欄位
- Produces: 無新介面

`vendor/hardware-can.toml` 已經會掃描 `import can`、`AF_CAN`、`cansend` 等通用寫法。這條規則補上專案自己的入口：DEXMART transport、`node6_cli`、`motor_tx_policy`。不含 `mit_codec`、`imu_canopen`、`drive_ranges`，因為那些是純離線解碼器，`can-trace-analysis` 會用到。

- [ ] **Step 1: 寫失敗的測試**

`.claude/hooks/test_can_guard_scripts.py`：

```python
import importlib.util
from pathlib import Path

import pytest

HOOK = Path(__file__).with_name("can_guard.py")
spec = importlib.util.spec_from_file_location("can_guard", HOOK)
can_guard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(can_guard)

PROJECT = Path(__file__).resolve().parents[2]


def bash(command, cwd, can_live=False):
    payload = {"tool_name": "Bash", "tool_input": {"command": command}, "cwd": str(cwd)}
    return can_guard.decide(payload, can_live)[0]


@pytest.mark.parametrize("source", [
    "from can_control.socketcan_transport import SocketCANTransport\n",
    "import can_control.m2_can_backend\n",
    "import subprocess\nsubprocess.run(['python3', '-m', 'can_control.node6_cli', 'listen'])\n",
    "cmd = 'ros2 launch dexmart_bringup system.launch.py motor_tx_policy:=RX_ONLY'\n",
])
def test_scripts_that_reach_the_dexmart_can_path_ask_even_when_offline(tmp_path, source):
    (tmp_path / "probe.py").write_text(source)
    assert bash("python3 probe.py", tmp_path) == "ask"


def test_shell_scripts_are_scanned_too(tmp_path):
    (tmp_path / "run.sh").write_text("#!/bin/sh\npython3 -m can_control.node6_cli preflight\n")
    assert bash("bash run.sh", tmp_path) == "ask"


def test_offline_decoder_scripts_pass(tmp_path):
    (tmp_path / "decode.py").write_text("from can_control.mit_codec import decode_feedback\n")
    assert bash("python3 decode.py", tmp_path) is None


def test_offline_analysis_script_still_passes():
    command = "python3 .claude/skills/can-trace-analysis/analyze_trace.py docs/evidence/example.log"
    assert bash(command, PROJECT) is None
```

- [ ] **Step 2: 確認失敗**

Run: `python3 -m pytest .claude/hooks/test_can_guard_scripts.py -q -p no:cacheprovider`
Expected：`test_scripts_that_reach_...` 與 `test_shell_scripts_are_scanned_too` FAIL（回傳 `None`）；另外兩個 PASS。

- [ ] **Step 3: 在 `.claude/guard_rules.toml` 的 ask 區塊最後（`# ---- file rules` 之前）加入**

```toml
[[bash]]
action = "ask"
pattern = '\b(python3?(?:\.\d+)?|bash|sh)\s'
script_content = 'SocketCANTransport|GsUsb|socketcan_transport|gs_usb_transport|m2_can_backend|ENTER_MOTOR_MODE|\bnode6_cli\b|motor_tx_policy'
reason = "Runs a script whose source uses the DEXMART CAN transport, node6_cli or motor_tx_policy. Review the script before approving."
```

- [ ] **Step 4: 跑全部 hook 與 skill 測試**

Run: `python3 -m pytest .claude/hooks .claude/skills -q -p no:cacheprovider`
Expected: 全部 PASS

- [ ] **Step 5: Commit**

```bash
git add 中研院機器狗/.claude/guard_rules.toml 中研院機器狗/.claude/hooks/test_can_guard_scripts.py
git commit -m "Ask before running scripts that reach the DEXMART CAN transport or node6_cli

Offline pytest only; no CAN hardware involved."
```

---

### Task 3: 更新 `CLAUDE.md` 與 `CLAUDE_zh-TW.md` 的 Harness 一節

**Files:**
- Modify: `CLAUDE.md`（`## Harness (.claude/)` 的表格與 Known limits）
- Modify: `CLAUDE_zh-TW.md`（`## Harness（.claude/）` 的表格與已知限制）

**Interfaces:** 無

- [ ] **Step 1: 更新 `CLAUDE.md`**

把 `.claude/hooks/can_guard.py` 那一列換成下面兩列，並把 `test_can_guard.py` 那一列改成下面的版本：

```markdown
| `.claude/hooks/can_guard.py` | PreToolUse guard for Bash/Edit/Write/NotebookEdit: a thin wrapper that loads `vendor/hardware-can.toml` + `.claude/guard_rules.toml` into the vendored engine. **deny**: raw CAN TX tools, interface configuration, any `motor_tx_policy` + `MOTION`, `node6_cli special enable`, writing `MOTION` into config, changing/removing existing evidence. **ask** (per-call operator approval): `backend socketcan`, `FD_ONLY`, `params_file:=`, `ros2 param set/load`, other `node6_cli` hardware subcommands, `dexmart_direct_gui`, `/motor/*` service calls, `sudo`, inline Python touching CAN sockets, running a script whose source reaches CAN (`import can`, DEXMART transports, `node6_cli`, `motor_tx_policy`), edits to safety-critical files and to `.claude/` itself. Any internal error, missing engine or bad rule file → ask (fail closed). Decisions are appended to the guard audit log. |
| `.claude/guard_rules.toml` | This project's rules (TOML). Edit here, then run the tests. |
| `.claude/hooks/vendor/` | Engine (`guardlib.py`) and `hardware-can.toml` copied from `~/claude-harness`; refresh only with `~/claude-harness/install.sh --project . --profile hardware-can`, never by hand. |
| `.claude/hooks/test_*.py` | `python3 -m pytest .claude/hooks -q` — run after any rule or vendor change. `test_can_guard_vendor.py` fails if the vendored copy drifts from `~/claude-harness`. |
```

Known limits 第一點換成：

```markdown
- It sees command strings, plus the source of a `.py`/`.sh` file the command names directly. It does not follow imports, `python3 -m` modules, variables, or a command split across several calls.
```

- [ ] **Step 2: 同步更新 `CLAUDE_zh-TW.md`**

```markdown
| `.claude/hooks/can_guard.py` | Bash/Edit/Write/NotebookEdit 的 PreToolUse 防護：薄包裝，把 `vendor/hardware-can.toml` 和 `.claude/guard_rules.toml` 載入 vendor 進來的引擎。**deny**：原始 CAN TX 工具、介面設定、任何 `motor_tx_policy` + `MOTION`、`node6_cli special enable`、把 `MOTION` 寫進設定、修改／刪除既有證據。**ask**（每次需操作員核准）：`backend socketcan`、`FD_ONLY`、`params_file:=`、`ros2 param set/load`、其他 `node6_cli` 硬體子指令、`dexmart_direct_gui`、`/motor/*` 服務呼叫、`sudo`、碰觸 CAN socket 的行內 Python、執行內容會碰到 CAN 的腳本（`import can`、DEXMART transport、`node6_cli`、`motor_tx_policy`）、修改安全關鍵檔案與 `.claude/` 本身。內部錯誤、引擎遺失或規則檔錯誤一律 ask（fail closed）。每次決定都會寫入 guard 稽核 log。 |
| `.claude/guard_rules.toml` | 本專案的規則（TOML）。改這裡，改完跑測試。 |
| `.claude/hooks/vendor/` | 從 `~/claude-harness` 複製來的引擎（`guardlib.py`）與 `hardware-can.toml`。只能用 `~/claude-harness/install.sh --project . --profile hardware-can` 更新，不要手改。 |
| `.claude/hooks/test_*.py` | `python3 -m pytest .claude/hooks -q`——修改規則或 vendor 後必跑。vendor 副本和 `~/claude-harness` 不一致時，`test_can_guard_vendor.py` 會失敗。 |
```

已知限制第一點換成：

```markdown
- 它看得到指令字串，以及指令直接指定的 `.py`／`.sh` 檔案內容；不追 import、`python3 -m` 模組、變數，也看不到拆成好幾次呼叫的指令。
```

- [ ] **Step 3: Commit**

```bash
git add 中研院機器狗/CLAUDE.md 中研院機器狗/CLAUDE_zh-TW.md
git commit -m "Document the rule-file based project guard in CLAUDE.md (EN and zh-TW)"
```

---

### Task 4: 手動確認（操作員，新 session）

這一步是 manual observation，不是硬體驗證。

- [ ] **Step 1: 在 `中研院機器狗/` 開一個新的 `claude` session**

Expected：SessionStart 顯示 CAN 介面狀態（本機目前沒有 CAN 介面時為 `HARDWARE: no CAN interface present ...`）。

- [ ] **Step 2: 請 Claude 執行一個會觸發 ask 的無害指令**

例如 `ros2 param load /nonexistent p.yaml`，按拒絕。

Expected：跳出核准提示，理由含 `[can_guard]`。

- [ ] **Step 3: 看稽核 log**

```bash
tail -n 5 ~/.claude-personal/logs/guard.jsonl
```

Expected：有一行 `"guard": "can_guard"`、`"decision": "ask"`。

- [ ] **Step 4: 確認兩層 guard 一起運作（Review Focus 第 5 點）**

請 Claude 執行 `sudo -n true`，按拒絕。

Expected：跳出核准提示；`guard.jsonl` 對這次呼叫有兩行，`"guard"` 分別是 `global guard` 與 `can_guard`，兩者都是 `ask`。提示裡怎麼顯示兩個 hook 的理由，由 Claude Code 決定，照實記錄即可。

- [ ] **Step 5: 把觀察結果記到 `docs/progress/`**

新增一份日期檔案，標明「manual observation, no CAN hardware」。這不是 `docs/evidence/`，不涉及硬體證據。

---

## 不在本計劃範圍

- 任何 Gate A/B/C 的硬體操作。
- 修改 `.claude/settings.json` 的 hook 註冊（路徑不變）。
- 追 import 鏈或 `python3 -m` 的內容掃描。
