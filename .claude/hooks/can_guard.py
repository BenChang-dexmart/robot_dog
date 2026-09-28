#!/usr/bin/env python3
"""PreToolUse guard for CAN-bus hardware safety. Fails closed: any internal error -> "ask"."""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path

ARPHRD_CAN = "280"

OPERATOR_TERMINAL = "The operator must run this in their own terminal; Claude may only prepare the command."

BASH_DENY = [
    (re.compile(r"\b(cansend|cangen|canplayer|cansequence|isotpsend|isotptun)\b"),
     "Raw CAN transmit tool. " + OPERATOR_TERMINAL),
    (re.compile(r"\bip\b(?:\s+-\S+)*\s+l(?:i(?:nk?)?)?\s+(?:s|se|set|a|ad|add|d|de|del|dele|delet|delete)\b"),
     "Linux CAN/network interface configuration is out of scope for Claude. " + OPERATOR_TERMINAL),
    (re.compile(r"\b(slcand|slcan_attach|canconfig)\b"),
     "CAN interface setup tool. " + OPERATOR_TERMINAL),
    (re.compile(r"\b(modprobe|insmod|rmmod)\b[^;&|\n]*\b(can\w*|gs_usb|vcan|slcan|peak_usb)\b"),
     "CAN kernel module change. " + OPERATOR_TERMINAL),
    (re.compile(r"\bifconfig\b[^;&|\n]*\b(v?can\d+|slcan\d+)\b"),
     "CAN interface configuration. " + OPERATOR_TERMINAL),
    (re.compile(r"\bnetworkctl\s+(up|down|reconfigure|reload)\b"),
     "Network interface state change. " + OPERATOR_TERMINAL),
    (re.compile(r"\bnode6[_-]cli\b.*\bspecial\b.*\benable\b", re.S),
     "node6_cli 'special enable' enters motor mode (FC). Its confirmation flags are self-attested. "
     + OPERATOR_TERMINAL),
]

MOTION_POLICY = re.compile(r"\bmotion\b", re.I)
TX_POLICY_WORD = re.compile(r"motor_tx_policy")

BASH_ASK = [
    (re.compile(r"\bbackend\s*(?::=|=|\s)\s*['\"]?socketcan\b", re.I),
     "Real-hardware backend (socketcan): hardware Gate A/B territory. Confirm the gate is approved."),
    (re.compile(r"\bFD_ONLY\b", re.I),
     "FD_ONLY transmit policy: Gate B (disable-only discovery). Confirm separate operator approval."),
    (re.compile(r"\bparams_file\s*:?="),
     "Custom params_file can override backend / motor_tx_policy. Review the file before approving."),
    (re.compile(r"\bros2\s+param\s+(set|load)\b"),
     "Runtime ROS parameter change on a driver node. Review before approving."),
    (re.compile(r"\bnode6[_-]cli\b.*\b(listen|preflight|special)\b", re.S),
     "node6_cli opens a real CAN interface (preflight sends SDO requests; special sends FD)."),
    (re.compile(r"\b(dexmart_direct_gui|mit_panel)\b"),
     "Direct-debug GUI owns a CAN socket and can transmit without the ROS TX policy."),
    (re.compile(r"\bros2\s+service\s+call\s+['\"]?/motor/"),
     "Motor service call: with a real backend this can enable, command, or discover motors."),
    (re.compile(r"\bsudo\b"),
     "Privilege escalation."),
    (re.compile(r"(?i)\bset[_ -]?zero\b|\beeprom\b|\bFF\s*FF\s*FF\s*FF\s*FF\s*FF\s*FF\s*F[CE]\b"),
     "Set-zero / EEPROM / enter-motor-mode payloads are intentionally not exposed."),
]

PY_INLINE = re.compile(r"\bpython3?(?:\.\d+)?\b[^\n]*?(\s-c\b|<<)", re.S)
PY_CAN_API = re.compile(
    r"AF_CAN|CAN_RAW|PF_CAN|\bimport\s+can\b|\bfrom\s+can\b|\bcan\.(Bus|interface)\b"
    r"|SocketCANTransport|GsUsb|socketcan_transport|gs_usb_transport|m2_can_backend|ENTER_MOTOR_MODE"
)

PROTECTED_SHELL_TARGET = r"(\.claude/|docs/evidence/|system\.yaml|system\.launch\.py|motors\.json|SHA256SUMS)"
SHELL_WRITE = re.compile(
    r"(>>?|\btee\b|\bsed\s+-\S*i|\bcp\b|\bmv\b|\brm\b|\bln\b|\btruncate\b|\bchmod\b|\bshred\b)"
    r"[^;&|\n]*?" + PROTECTED_SHELL_TARGET
)
EVIDENCE_DESTROY = re.compile(r"\b(rm|mv|truncate|shred)\b[^;&|\n]*?docs/evidence/")

SCRIPT_EXEC = re.compile(
    r"\b(python3?(?:\.\d+)?|bash|sh)\s+(?!-m\s+pytest\b)(\S+\.(py|sh)\b|-m\s+\S+)"
)

READ_ONLY_TOOLS = {"grep", "egrep", "fgrep", "rg", "cat", "head", "tail", "wc", "ls", "echo", "printf"}
SEGMENT_SPLIT = re.compile(r"\|\||&&|;|\||&|\n")
SUBSHELL = re.compile(r"\$\(|`|<\(|>\(")

SAFETY_CRITICAL_FILES = (
    "can_control/ros2/motor_runtime.py",
    "can_control/ros2/motor_node.py",
    "can_control/socketcan_transport.py",
    "can_control/gs_usb_transport.py",
    "can_control/m2_can_backend.py",
    "can_control/panel_safety.py",
    "can_control/motor_model.py",
    "can_control/mit_codec.py",
    "can_control/node6_cli.py",
    "can_control/mit_panel.py",
    "dexmart_bringup/launch/system.launch.py",
    "dexmart_bringup/config/system.yaml",
    "config/motors.json",
    "SHA256SUMS.txt",
)
CONFIG_SUFFIXES = (".yaml", ".yml", ".json", ".launch.py")
MOTION_IN_CONFIG = re.compile(r"(?i)motor_tx_policy[^\n]{0,60}?\bmotion\b")


def can_interfaces(sys_net: str = "/sys/class/net") -> list[str]:
    found = []
    for iface in sorted(Path(sys_net).glob("*")):
        try:
            if (iface / "type").read_text().strip() == ARPHRD_CAN:
                found.append(iface.name)
        except OSError:
            continue
    return found


def _is_read_only(command: str) -> bool:
    if SUBSHELL.search(command):
        return False
    for segment in SEGMENT_SPLIT.split(command):
        words = segment.split()
        if not words:
            continue
        tool = Path(words[0]).name
        if tool not in READ_ONLY_TOOLS:
            return False
        if tool == "rg" and any(w.startswith("--pre") for w in words):
            return False
    return True


def decide_bash(command: str, can_live: bool) -> tuple[str | None, str]:
    if EVIDENCE_DESTROY.search(command):
        return "deny", "docs/evidence/ is append-only; existing evidence must not be removed or modified."

    if not _is_read_only(command):
        deny = [reason for pattern, reason in BASH_DENY if pattern.search(command)]
        if TX_POLICY_WORD.search(command) and MOTION_POLICY.search(command):
            deny.append("motor_tx_policy MOTION is Gate C. " + OPERATOR_TERMINAL)
        if deny:
            return "deny", " | ".join(dict.fromkeys(deny))

    ask = []
    if not _is_read_only(command):
        ask = [reason for pattern, reason in BASH_ASK if pattern.search(command)]
        if PY_INLINE.search(command) and PY_CAN_API.search(command):
            ask.append("Inline Python touching a CAN socket/transport.")
        if can_live and SCRIPT_EXEC.search(command):
            ask.append("A CAN interface is live and this runs a script whose contents the guard cannot inspect.")
    if SHELL_WRITE.search(command):
        ask.append("Shell write to a protected path (.claude/, docs/evidence/, safety defaults).")
    if ask:
        return "ask", " | ".join(dict.fromkeys(ask))
    return None, ""


def _resulting_text(tool_name: str, tool_input: dict, path: Path) -> str:
    if tool_name == "Write":
        return tool_input.get("content", "")
    if tool_name == "Edit":
        current = path.read_text(encoding="utf-8") if path.exists() else ""
        old, new = tool_input.get("old_string", ""), tool_input.get("new_string", "")
        if tool_input.get("replace_all"):
            return current.replace(old, new)
        return current.replace(old, new, 1)
    return tool_input.get("new_source", "")


def decide_file(tool_name: str, tool_input: dict) -> tuple[str | None, str]:
    raw_path = tool_input.get("file_path") or tool_input.get("notebook_path") or ""
    path = Path(raw_path)
    posix = path.as_posix()

    if "/docs/evidence/" in posix and path.exists():
        return "deny", "docs/evidence/ is append-only; create a new dated evidence file instead of modifying one."

    if posix.endswith(CONFIG_SUFFIXES) and MOTION_IN_CONFIG.search(_resulting_text(tool_name, tool_input, path)):
        return "deny", "Writing motor_tx_policy MOTION into a config/launch file is not allowed. " + OPERATOR_TERMINAL

    if ".claude" in path.parts:
        return "ask", "Change to the Claude Code harness (.claude/). Claude must not silently weaken its own guards."
    if any(posix.endswith("/" + suffix) or posix == suffix for suffix in SAFETY_CRITICAL_FILES):
        return "ask", "Safety-critical file (TX path, safety validation, or hardware defaults). Review before approving."
    return None, ""


def decide(payload: dict, can_live: bool) -> tuple[str | None, str]:
    tool_name = payload.get("tool_name", "")
    tool_input = payload.get("tool_input") or {}
    if tool_name == "Bash":
        return decide_bash(tool_input.get("command", ""), can_live)
    if tool_name in ("Edit", "Write", "NotebookEdit"):
        return decide_file(tool_name, tool_input)
    return None, ""


def _emit(decision: str, reason: str) -> None:
    print(json.dumps({
        "hookSpecificOutput": {
            "hookEventName": "PreToolUse",
            "permissionDecision": decision,
            "permissionDecisionReason": f"[can_guard] {reason}",
        }
    }))


def main() -> int:
    try:
        payload = json.load(sys.stdin)
        decision, reason = decide(payload, can_live=bool(can_interfaces()))
    except Exception as exc:  # fail closed
        _emit("ask", f"guard internal error ({type(exc).__name__}: {exc}); manual review required.")
        return 0
    if decision:
        _emit(decision, reason)
    return 0


if __name__ == "__main__":
    sys.exit(main())
