---
name: can-trace-analysis
description: Offline, read-only analysis of CAN captures the operator already recorded — candump -L logs or the DEXMART JSONL files in docs/evidence/. Use when asked to analyze, decode, summarize or compare a CAN trace, motor feedback frames, HI14 TPDO data, heartbeat/boot-up traffic, or bus timing. Never use it to capture, listen live, or transmit.
---

# CAN trace analysis (read-only)

`analyze_trace.py` reads one capture file and decodes it with the project's own
decoders (`can_control.mit_codec`, `can_control.imu_canopen`,
`can_control.drive_ranges`). It never opens a CAN interface and never transmits.

## Boundary

- The operator records traffic in their own terminal. Claude does not run
  `candump`, `node6_cli listen`, or anything that opens a bus. A typical operator
  command is `candump -L <interface> > docs/evidence/<YYYY-MM-DD>_<topic>.log`
  (a new dated file; existing evidence is never edited).
- Only analyze files that already exist.

## Run

```bash
python3 .claude/skills/can-trace-analysis/analyze_trace.py <trace> [--json]
python3 .claude/skills/can-trace-analysis/analyze_trace.py <trace> \
    --preflight docs/evidence/2026-09-24_user_connected_node6_readonly_sdo.jsonl
```

- Without `--preflight`, MIT feedback uses the protocol document's NOMINAL
  ranges, which are UNVERIFIED for the drive. With a `PREFLIGHT_PASS` file,
  P/V/T use that drive's ranges (`load_preflight` rejects a non-matching drive).
- `--imu-node` defaults to 8 (`ros2_ws/src/dexmart_bringup/config/system.yaml`). TPDOs from other nodes are
  reported as generic CANopen PDOs, not decoded as IMU data.

## Classification

| Arbitration ID | Category |
|---|---|
| motor ID (0x01–0x0F, 0x21–0x2F, 0x41–0x4F, 0x61–0x6F), DLC 8 | `mit_command`, or `mit_special` for FC/FD/FE payloads |
| 0x10 + motor ID ≤ 0x0F | `mit_feedback`, decoded |
| 0x10 + motor ID > 0x0F | `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK`, not decoded |
| 0x180/0x280/0x380/0x480 + IMU node | `hi14_tpdoN`, decoded |
| other CiA 301 ranges | `canopen_*` (NMT, SYNC, EMCY, PDO, SDO, heartbeat) |
| anything else | `unclassified` |

## Reporting rules

- Label results as an OFFLINE decode of an operator capture. They describe what
  the file contains, not live state, and they are not ROS 2 driver validation.
- Report alerts first: `MIT_SPECIAL_*` and `MIT_COMMAND_FRAMES_OBSERVED` mean
  something on the bus sent mode or motion commands during the capture.
- Temperatures are raw bytes; their scaling is UNKNOWN.
- Do not infer joint mapping, direction, zero offset or limits from a trace, and
  do not assign meaning to `unclassified` IDs without a vendor document.
- Heartbeat frames with state `boot-up` repeating at high rate are an observation
  to report, not a diagnosis.

## Tests

```bash
python3 -m pytest .claude/skills/can-trace-analysis/tests -q -p no:cacheprovider
```

Tests use real frames from `docs/evidence/` where available; synthetic payloads
are labeled and checked against the project decoders.
