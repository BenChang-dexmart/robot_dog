---
name: project-status
description: Big-picture project status report for the Dexmart quadruped (what is done, what the operator must confirm, blockers, next steps), built from the project's own documents and git state with fixed rules, not estimates. Use when the operator asks for progress, status, a PM summary, "做到哪了", "還缺什麼", or before planning the next bench day. Read-only; never runs tests, never touches CAN.
---

# Project status (read-only)

The operator wants the big picture in one screen. Every statement in the report
must come from a document or a command output, with its source. Where the
documents are silent the report says `UNKNOWN`; it never fills gaps with an
estimate, a probability, a percentage or a guessed date.

## 1. Collect facts (deterministic)

Run from `robot_dog/` (the script finds the project from its own path):

```bash
python3 .claude/skills/project-status/collect_status.py
```

It prints JSON: today, `HANDOFF.md` last-updated date, newest dated evidence and
progress files, last commit touching this project, uncommitted file counts, and
blocker candidates with every `file:line` where each appears. It judges nothing;
a fact it cannot establish is `"UNKNOWN"`.

- `evidence_newer_than_handoff`: `true` means `HANDOFF.md` may be stale; say so at
  the top and trust the newer evidence file for the item it covers. `"UNKNOWN"`
  means the check could not run; say that. It compares days only: evidence added
  later on the same day as the handoff is not caught.
- `blocker_candidates` is an index, not the blocker list. The authoritative list
  is `HANDOFF.md` §4 (including blockers written as prose, such as the CAN
  expansion connector being `UNKNOWN`). A candidate goes under 阻塞 only if a
  source describes it as open; a placeholder marker such as `UNKNOWN_NEEDS_BENCH`
  is not a blocker. Never drop a named blocker that §4 lists as open.

## 2. Read the sources (only what each workstream needs)

Owners follow `CLAUDE.md` "One owner per fact":

| Question | Source |
|---|---|
| Goal, deadline, current state, next steps, authorizations | `docs/HANDOFF.md` §1–§7 |
| Gates and their definitions | `docs/PROJECT_PLAN.md` "Hardware gates", "12-motor commissioning status" |
| Hardware results and test conditions | latest `docs/progress/*.md` §9, `docs/evidence/` |
| Narrowed or superseded conclusions, hardware damage, pitfalls | `docs/PROJECT_MEMORY.md` (superseded table, pitfalls) |
| Per-motor drive parameters | `docs/motor_can_params.md` |
| Registered document conflicts | `docs/CONTEXT_INDEX.md` §5 |
| Operator to-do | `docs/todolist.md`, `docs/checklists/` |

Do not read code, run tests, open a CAN interface or start a driver. If a status
cannot be settled from these documents, it is `UNKNOWN`; name the missing fact.

## 3. Workstreams (fixed list; report in this order)

| # | Workstream | Done means |
|---|---|---|
| W1 | 馬達清點與驅動器參數 | every motor in hand answers on CAN and its drive parameters are read (hardware) |
| W2 | 關節對應、方向、零點、限位 | each slot in `config/motors.json` has mapping, direction, zero and limits verified under the gates |
| W3 | 馬達資訊整合進 ROS 2（driver 軟體） | driver, topics and services implemented and covered by offline tests |
| W4 | ROS 2 硬體 Gate A／B／C | each gate run on real CAN with an evidence file; report A, B, C separately |
| W5 | 多 bus 與 12 顆 commissioning | per-bus ID assignment known; each motor commissioned one at a time |
| W6 | IMU（HI14） | ROS IMU node receives HI14 on real CAN with evidence |
| W7 | 遠端操作（筆電 GUI 經 SSH） | GUI on the laptop controls ROS 2 on the IPC over the tunnel, tested |
| W8 | 安全層（TX fence、guard） | fence and guard deployed with passing tests; physical E-stop plan exists |
| W9 | GUI 重新設計 | requirements agreed with the operator, redesigned GUI checked under a real `ros2 launch` |
| W10 | 馬達與 IMU 資料同步 | what "synchronized" means is defined by the operator, implemented and tested; until defined, `TBD` |
| W11 | 交付文件與版控 | changes committed; `docs/HANDOVER_GUIDE_zh-TW.md` items closed |

The operator's own open list (`HANDOFF.md` §5 item 8: ROS 2 control of motor 6,
zero calibration, GUI redesign, motor/IMU sync) must appear in the report; map
each to its workstream (W4 Gate C, W2, W9, W10).

LiDAR and the D435f cameras are in the inventory but not in the delivery scope:
mention them in one line only if the operator asks.

## 4. Status rules

Use the project's vocabulary (`docs/CONTEXT_INDEX.md` §4). Give each workstream
**exactly one status**: the highest level its sources prove. Then say what stops
the next level. When a source already labels an item with a §4 word
(`UNVERIFIED`, `TBD`, `UNRESOLVED`, …), copy that word; do not relabel it.

| Status | Rule |
|---|---|
| `VERIFIED` | a hardware evidence file or progress §9 says so; cite it with its date and conditions (bus, motor IDs, policy) |
| `OBSERVED` | a manual bench observation outside ROS 2 (`docs/README.md` "狀態解讀") |
| `IMPLEMENTED_OFFLINE` | code and mock/offline tests only; never call this done on hardware |
| `UNVERIFIED` | claimed or assumed, not yet checked on hardware |
| `NOT_STARTED` | a document says not started |
| `BLOCKED` | a named blocker or an unmet physical/technical prerequisite stops the next step; name it. A pending operator decision (for example a commit) is not `BLOCKED`; it goes under 需要你確認 |
| `UNKNOWN` | no source settles it |

- Mixed coverage is one status plus its scope, for example
  `VERIFIED（僅獨立 HI14，非 ROS 2 driver）`, never `OBSERVED／VERIFIED`.
- Partial coverage is stated by count from the source ("ID 6 only", "Gate A only"),
  never as a percentage.
- `NOT_STARTED` needs a source that says so; not finding a record is `UNKNOWN`.
- W4 is one line: `Gate A <status>；Gate B <status>；Gate C <status>`, each with its scope.
- Quote the deadline as `HANDOFF.md` §1 writes it (「10 月中」). Do not convert it
  to a date or compute the time left.
- A plan is not an implementation; a past pass is not a current re-test; a
  hardware result applies only to the motors, bus and policy it was run with.

## 5. What goes under 需要你確認

Only items that match one of these rules; tag each with the rule letter:

- (a) a document says the operator must decide or do it;
- (b) an `UNKNOWN` physical fact only the operator can supply (bus assignment,
  connector arrival, which motors are powered);
- (c) anything that can make a motor run or hold torque (Gate C, `MOTION`,
  enable): it needs the operator's per-operation authorization; never list it
  as something Claude will do;
- (d) an unresolved conflict registered in `docs/CONTEXT_INDEX.md` §5 that
  changes a status in this report;
- (e) uncommitted work waiting for a commit decision (use the collector's file counts);
- (f) `HANDOFF.md` stale against newer evidence.

## 6. Risk priority (fixed, no probability estimates)

- **P1:** safety (a motor can move unexpectedly, hardware already damaged) or it
  blocks the next gate on the delivery path.
- **P2:** blocks the delivery goal in `HANDOFF.md` §1 but not the next step.
- **P3:** everything else.

List at most five risks, P1 first. Each names its source. Do not append extra
risks outside the five; a named blocker that falls outside them still gets its
own line under 阻塞.

Before returning, count the lines. Over 30: cut detail inside lines (keep one
clause per 已完成 item), not items.

## 7. Output

Traditional Chinese; identifiers in English. **At most 30 lines**; if over,
shorten the 已完成 detail first, never drop a blocker or a 需要你確認 item. One
line per item, ending with a short source tag such as `〔HANDOFF §4〕` or
`〔evidence 2026-09-30_ros_gate_a_rx_only_rerun_1802〕` (cite real file names). No file lists, function names or
test counts unless one number decides a status.

```
**整體：** <goal and deadline, quoted from HANDOFF §1>；<one sentence on where the project stands>。
<if stale: ⚠ HANDOFF 最後更新 <date>，之後有 <newer evidence>>

**進度（大項）**
- W1 馬達清點與驅動器參數：<STATUS>，<what is proven / what stops the next level>〔source〕
- … W2–W11 …

**需要你確認**
- (<rule>) <item>：<why it waits>〔source〕

**阻塞／風險**
- P1 <named blocker or risk>：<status>〔source〕

**下一步**（最多三項，依 HANDOFF §5 的順序）
1. <item> — 你做／Claude 可做

依據：<documents with dates>；collector <today>。
未檢查：<what was not read or re-run>。
```

"Claude 可做" only for work inside the standing permission (reading, offline
work, Gate A/B with no motor holding a load). Anything that can make a motor run
is "你做".

## Limits

Read-only is enforced by these instructions, not by the tool settings: an agent
with Bash could still write through redirection. Run only the collector and
read-only commands (`git status`, `git log`, `ls`, `grep`). CAN safety comes
from the global guard, not from this skill.
