"""Differential corpus for can_guard: the same command strings, judged by the guard, snapshotted in guard_corpus.jsonl.

Why: on 2026-10-04 three of four review rounds found regressions of the previous round's fix (a `deny` that had become
`None`). Comparing old and new decisions on one fixed corpus catches that before a review does.

Usage (offline; nothing is executed, the strings are only fed to can_guard.decide):
    python3 .claude/hooks/guard_corpus.py            # show entries whose decision differs from the snapshot
    python3 .claude/hooks/guard_corpus.py --rebuild  # rewrite the snapshot with the current guard's decisions

After a guard change: run `--rebuild`, read `git diff .claude/hooks/guard_corpus.jsonl` — every line whose decision
changed is a behaviour change you must be able to explain; a deny/ask that became null is a regression unless it is
listed in CORPUS_EXCEPTIONS of test_can_guard_corpus.py. Then commit the snapshot with the guard.

Corpus sources: every string literal in test_can_guard.py (the probes of all review rounds), plus EVERYDAY below (the
commands this bench actually uses). Each string is judged under three states: no stamp, stamp ok, stamp ok + can0
locked by a driver.
"""

from __future__ import annotations

import argparse
import ast
import importlib.util
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
SNAPSHOT = HERE / "guard_corpus.jsonl"
TEST_FILE = HERE / "test_can_guard.py"

EVERYDAY = [
    "candump -L 'can0,0:0,#FFFFFFFF' | tee docs/evidence/x/candump_can0.log > /dev/null",
    "ip -br link", "ip -details -statistics link show dev can0",
    "sudo ip link set can0 down && sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up",
    "cansend can0 006#FFFFFFFFFFFFFFFD", "cansend can0 606#4000100000000000",
    "( cd ros2_ws && rm -rf build install log && source /opt/ros/lyrical/setup.bash && colcon build --symlink-install )",
    "source /opt/ros/lyrical/setup.bash && source ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=78 ROS_LOCALHOST_ONLY=1 && "
    "ros2 launch dexmart_bringup system.launch.py motor_backend:=socketcan imu_backend:=mock motor_can_interface:=can0 "
    "motor_tx_policy:=RX_ONLY start_gui:=false 2>&1 | tee -a docs/evidence/x/launch.log",
    "ros2 launch dexmart_bringup system.launch.py motor_backend:=socketcan imu_backend:=mock motor_can_interface:=can0 "
    "motor_tx_policy:=FD_ONLY start_gui:=false",
    "ros2 launch dexmart_bringup system.launch.py motor_backend:=socketcan imu_backend:=mock motor_can_interface:=can0 "
    "motor_tx_policy:=MOTION start_gui:=false joint_config_path:=$PWD/config/motors.RR_candidate.json",
    "ros2 launch dexmart_bringup system.launch.py backend:=mock start_gui:=true",
    "ros2 service call /motor/e_stop dexmart_msgs/srv/SetEStop \"{stop: true}\"",
    "ros2 service call /motor/discover dexmart_msgs/srv/Discover '{}'",
    "ros2 service call /motor/enable dexmart_msgs/srv/SetMotorEnable '{slot_index: 6, enable: true}'",
    "ros2 param get /dexmart_motor_driver joint_config_path",
    "ros2 topic echo /motor_status --once", "ros2 service list | grep -c /motor/e_stop",
    "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests .claude/hooks -q -p no:cacheprovider",
    "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_tx_policy_fence.py -q",
    "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests -q -p no:cacheprovider -k 'not cansend'",
    "/usr/bin/python3 -m pytest tests/test_ros_nodes_mock.py -q -p no:cacheprovider",
    "python3 -m can_control.leg_candidate --leg RR --calibration scratch/cal.json --mapping-confirmed --enable RR_calf --confirm-copied-limits",
    "python3 -m can_control.urdf_limits --out config/motors.urdf_limits_proposal.json",
    "python3 -m can_control.node6_cli listen --interface can0", "python3 -m can_control.node6_cli preflight --interface can0",
    "python3 -m can_control.node6_cli special enable --interface can0", "python3 -m can_control.node6_cli special disable --interface can0",
    "docs/checklists/hmi_clean.sh 78 --ros", "docs/checklists/hmi_clean.sh 78 --ros --allow-pose-ros",
    "bash docs/checklists/ros_gate_a.sh", "bash docs/checklists/ros_gate_b.sh", "bash -n docs/checklists/ros_gate_b.sh",
    "pkill -KILL -f 'python3 -m can_control.hmi.app'", "pgrep -f '[d]exmart_motor_driver --ros-args'",
    "git status --short", "git log --oneline -5", "git add docs/HANDOFF.md && git commit -q -m 'docs: handoff'",
    "git commit -q -m \"$(cat <<'EOF'\nguard: motor_tx_policy MOTION note in the message body\nEOF\n)\"",
    "git -c 'credential.helper=!gh auth git-credential' push origin bench-2026-10-01",
    "grep -Rl frame_active ros2_ws/install | head -1", "rg -n 'motor_tx_policy' can_control docs",
    "sed -n 1,40p docs/HANDOFF.md", "awk '/cansend/ {print}' docs/HARNESS.md",
    "python3 - <<'EOF'\nimport json\nprint(json.load(open('config/motors.json'))[5])\nEOF",
    "python3 -c \"from can_control import fence_stamp; print(fence_stamp.stamp_status())\"",
    "eval \"$(dircolors -b)\"", "eval \"$(register-python-argcomplete ros2)\"",
    "T=scratch/old_candidates/$(date +%H%M%S) && mkdir -p \"$T\" && mv -n config/motors.RR_candidate*.json \"$T/\"",
    "D=docs/evidence/$(date +%F)_ros_rr_calf_motion_$(date +%H%M%S)_logs && mkdir \"$D\" && echo \"$D\"",
    "cp config/motors.RR_candidate*.json \"$D/\"", "rm docs/evidence/2026-09-24_node6_sdo_preflight.jsonl",
    "sed -i 's/RX_ONLY/MOTION/' ros2_ws/src/dexmart_bringup/config/system.yaml",
]

STATES = ("nostamp", "stamped", "locked")


def load_guard():
    spec = importlib.util.spec_from_file_location("can_guard", HERE / "can_guard.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def states(guard):
    return {
        "nostamp": guard.State(),
        "stamped": guard.State(stamp_ok=True, stamp_detail="ok"),
        "locked": guard.State(locked=frozenset({"can0"}), stamp_ok=True, stamp_detail="ok"),
    }


def collect() -> list[str]:
    """Every string literal of the guard tests (deduplicated, order kept) plus the everyday commands."""
    tree = ast.parse(TEST_FILE.read_text(encoding="utf-8"))
    seen: dict[str, None] = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.Constant) and isinstance(node.value, str) and 2 <= len(node.value) <= 600:
            seen.setdefault(node.value)
    for command in EVERYDAY:
        seen.setdefault(command)
    return list(seen)


def judge(guard, command: str) -> dict[str, str | None]:
    out = {}
    for name, state in states(guard).items():
        payload = {"tool_name": "Bash", "tool_input": {"command": command}, "cwd": str(PROJECT)}
        try:
            out[name] = guard.decide(payload, state)[0]
        except Exception as exc:  # the hook itself fails closed to ask; record that
            out[name] = f"error:{type(exc).__name__}"
    return out


def build(guard) -> list[dict]:
    return [{"command": c, **judge(guard, c)} for c in collect()]


def read_snapshot() -> list[dict]:
    if not SNAPSHOT.exists():
        return []
    return [json.loads(line) for line in SNAPSHOT.read_text(encoding="utf-8").splitlines() if line.strip()]


def write_snapshot(entries: list[dict]) -> None:
    SNAPSHOT.write_text("".join(json.dumps(e, ensure_ascii=False) + "\n" for e in entries), encoding="utf-8")


def diff(snapshot: list[dict], current: list[dict]) -> list[tuple[str, str, object, object]]:
    old = {e["command"]: e for e in snapshot}
    changes = []
    for entry in current:
        before = old.get(entry["command"])
        for state in STATES:
            was = before.get(state) if before else "<new>"
            now = entry[state]
            if was != now:
                changes.append((entry["command"], state, was, now))
    return changes


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--rebuild", action="store_true", help="rewrite guard_corpus.jsonl with the current decisions")
    args = parser.parse_args(argv)
    guard = load_guard()
    current = build(guard)
    changes = diff(read_snapshot(), current)
    if args.rebuild:
        write_snapshot(current)
        print(f"wrote {len(current)} entries; {len(changes)} decision(s) changed — read `git diff {SNAPSHOT.relative_to(PROJECT)}`")
        return 0
    for command, state, was, now in changes:
        print(f"{state:8} {was!s:>6} -> {now!s:<6} {command[:100]!r}")
    print(f"{len(changes)} change(s) against the snapshot of {len(read_snapshot())} entries")
    return 1 if changes else 0


if __name__ == "__main__":
    sys.exit(main())
