#!/usr/bin/env python3
"""PreToolUse guard for the Dexmart bench machine, where real CAN motors may be on the bus.

Operator policy of 2026-09-30 (docs/PROJECT_MEMORY.md): Claude may read, listen, send non-motion frames, configure
CAN interfaces and run the ROS driver with RX_ONLY / FD_ONLY without asking. Only signals that can make a motor run
are denied: the MOTION policy, enter-motor-mode (FC), MIT command frames, set-zero (FE), SDO writes (parameters,
EEPROM, CiA 402 controlword) and any frame outside the FD / SDO-read allowlist. A socketcan motor launch also needs
a current fence stamp (can_control/fence_stamp.py). Changes to the Claude Code harness itself ask.

The guard never returns "allow": whatever it does not deny or ask about goes through the normal permission flow.
It sees command text and the scripts a command names directly, not imports or generated code. Fails closed: any
internal error -> "ask".
"""

from __future__ import annotations

import importlib.util
import json
import os
import re
import shlex
import sys
import tempfile
import time
from functools import cached_property
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
HOME = Path.home()
ARPHRD_CAN = "280"
OPERATOR_ONLY = "Only the operator does this, in their own terminal."
FENCE_TEST_COMMAND = "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_tx_policy_fence.py -q"

# ---------------------------------------------------------------- CAN frames Claude may send

FD_PAYLOAD = bytes.fromhex("FF FF FF FF FF FF FF FD")
MOTOR_COMMAND_IDS = range(0x001, 0x010)   # MIT command IDs of motors 1-15
SDO_REQUEST_IDS = range(0x601, 0x680)     # SDO client -> server, nodes 1-127
SDO_UPLOAD_REQUESTS = {0x40, 0x60, 0x70}  # initiate upload; upload segment (toggle 0/1)
FRAME = re.compile(r"^(?P<id>[0-9A-Fa-f]{3}|[0-9A-Fa-f]{8})#(?P<data>(?:[0-9A-Fa-f]{2}\.?){0,8})$")
CAN_IFACE = re.compile(r"^(?:can|vcan|vxcan|slcan)\d+$")

# ---------------------------------------------------------------- command classes

UNVERIFIABLE_TX_TOOLS = {  # transmit frames the guard cannot check
    "cangen", "cangw", "canfdtest", "cansequence", "bcmserver", "isotpsend", "isotprecv", "isotpserver",
    "isotptun", "slcanpty", "j1939acd", "j1939cat", "j1939sr", "testj1939", "can_player", "can_bridge",
}
CHECKED_TX_TOOLS = {"cansend", "canplayer"}
TX_TOOLS = UNVERIFIABLE_TX_TOOLS | CHECKED_TX_TOOLS
TX_TOOL_WORD = re.compile(r"(?<![\w.-])(?:" + "|".join(sorted(TX_TOOLS)) + r")(?![\w-])")
TX_TOOL_LITERAL = re.compile(r"['\"](?:" + "|".join(sorted(TX_TOOLS)) + r")['\"]")
MENTION_ONLY_TOOLS = {  # commands that name a tool without running it
    "which", "type", "whereis", "command", "man", "info", "apropos", "whatis", "dpkg", "dpkg-query", "apt", "apt-get",
    "apt-cache", "ls", "stat", "file", "readlink", "realpath", "git", "echo", "printf", "grep", "egrep", "fgrep",
}
PY_CAN_TX_MODULES = {"can.player", "can.bridge"}
CAN_MODULES = {
    "can", "can_raw", "can_bcm", "can_gw", "can_dev", "can_isotp", "can_j1939", "vcan", "vxcan", "slcan", "gs_usb",
    "peak_usb", "peak_pci", "ems_usb", "esd_usb", "kvaser_usb", "mcp251x", "mcp251xfd", "usb_8dev", "ucan",
}
IP_OPTIONS_WITH_ARG = {"-n", "-netns", "-b", "-batch", "-rc", "-rcvbuf", "-f", "-family", "-l", "-loops"}
IP_LINK = {"l", "li", "lin", "link"}
IP_SET = {"s", "se", "set", "cha", "chan", "chang", "change"}
IP_ADD = {"a", "ad", "add"}
IP_DEL = {"d", "de", "del", "dele", "delet", "delete"}
IP_READ = {"sh", "sho", "show", "ls", "lst", "list", "help", "xstats", "afstats"}
IP_SET_WORDS = {
    "up", "down", "type", "can", "bitrate", "sample-point", "tq", "prop-seg", "phase-seg1", "phase-seg2", "sjw",
    "dbitrate", "dsample-point", "dtq", "dprop-seg", "dphase-seg1", "dphase-seg2", "dsjw", "tdcv", "tdco", "tdcf",
    "tdc-mode", "auto", "manual", "loopback", "listen-only", "triple-sampling", "one-shot", "berr-reporting", "fd",
    "fd-non-iso", "presume-ack", "cc-len8-dlc", "restart-ms", "restart", "termination", "on", "off", "txqueuelen",
    "qlen", "mtu",
}
IFCONFIG_WORDS = {"up", "down", "txqueuelen", "mtu"}
NUMBER = re.compile(r"^[0-9][0-9.xXa-fA-F]*$")

MOTION_WORD = re.compile(r"(?i)\bmotion\b")
MOTION_IN_CONFIG = re.compile(r"(?i)motor_tx_policy[^\n]{0,60}?\bmotion\b")
# shell commands and scripts (2026-10-08): MOTION counts only near motor_tx_policy: within 60 characters after it
# (across lines: `motor_tx_policy:\n  MOTION` in YAML, XML, dicts), or before it on the same line
MOTION_NEAR_POLICY = re.compile(r"(?i)motor_tx_policy[\s\S]{0,60}?\bmotion\b|\bmotion\b[^\n]{0,60}?motor_tx_policy")
MOTION_IN_CODE = re.compile(r"(?i)motor_tx_policy[^\n]{0,60}?\bmotion\b|tx_policy\s*=\s*['\"]motion['\"]")
SPECIAL_ENABLE = re.compile(r"\bnode6[_-]cli\b.*\bspecial\b.*\benable\b", re.S)
LAUNCHES_DRIVER = re.compile(r"\bros2\s+(?:launch|run)\b|\bdexmart_motor_driver\b|\bmotor_node\b")
MOTOR_SOCKETCAN = re.compile(r"(?<![\w-])(?:motor_)?backend\s*(?::=|=|\s)\s*['\"]?socketcan\b", re.I)
PARAMS_SOCKETCAN = re.compile(r"(?im)^\s*(?:motor_)?backend\s*:\s*['\"]?socketcan\b")
# Service and topic names may be relative (`motor/enable`), namespaced, or follow options such as `-r 1`.
MOTION_CALL = re.compile(r"\bros2\s+service\s+call\b[^;&|\n]*?(?<!\w)/?motor/(?:enable|set_command|set_mapping)\b"
                         r"|\bros2\s+topic\s+pub\b[^;&|\n]*?(?<!\w)/?motor_commands\b|\bros2\s+bag\s+play\b")
# The motor_tx_policy value in a params file must be literally RX_ONLY or FD_ONLY: a value on the next line, a YAML
# anchor/alias/tag or an escape sequence is refused instead of being parsed.
POLICY_KEY = re.compile(r"""(?<!\w)['"]?motor_tx_policy['"]?\s*[:=]""")  # a key, not a mention in prose or a URL
POLICY_VALUE = re.compile(r"""[\s:='"]*([^\s,}\]#'"]*)""")
SAFE_POLICIES = {"RX_ONLY", "FD_ONLY"}
HEX_ESCAPE = re.compile(r"\\[xXuU0-7]")  # \x79, y, \171: a key or value spelled with an escape is not parsed
# A CAN transmit tool named inside a string, variable or assignment (not as a path or a bare command word).
STRICT_TX_WORD = re.compile(r"(?<![\w./-])(?:" + "|".join(sorted(TX_TOOLS)) + r")(?![\w-])")
TOKEN_SPLIT = re.compile(r"""[\s;|&()=\"'`$<>{}\\]+""")
ANSI_C_ESCAPE = re.compile(r"\$'[^']*\\[xXuU0-7]")  # $'\x63ansend': the shell builds the command name from escapes
STDIN_READERS = {"at", "batch", "crontab"}  # take commands from stdin like `| bash`
STDIN_REDIRECT = re.compile(r"(?<!<)<(?![<(&])\s*([^\s<>&|;()]+)")  # `< F`, `0< F`, `3<F`; not `<<`, `<(`, `<&`
REDIRECT_WORD = re.compile(r"^(?:\d*[<>]|&>)")  # a word that starts a redirect: `<<EOF`, `2>&1`, `>out`
SHELL_C_FLAG = re.compile(r"^-[A-Za-z]*c[A-Za-z]*$")  # -c, -lc, -ec, ...
PY_INLINE = re.compile(r"\bpython3?(?:\.\d+)?\b[^\n]*?(\s-c\b|<<)", re.S)
CAN_API = re.compile(r"AF_CAN|CAN_RAW|PF_CAN|CAN_BCM|\bimport\s+can\b|\bfrom\s+can\b|\bcan\.(?:Bus|ThreadSafeBus|interface)\b"
                     r"|SocketCANTransport|GsUsb|socketcan_transport|gs_usb_transport|m2_can_backend"
                     r"|\bsocket\s*\(\s*(?:family\s*=\s*)?29\b")  # AF_CAN = 29 on Linux, written as a number
RUNS_COMMANDS = re.compile(r"subprocess|os\.(?:system|popen|exec\w*|spawn\w*)|pty\.spawn|create_subprocess|pexpect|\bsh\.\w+\(")
TX_CALL = re.compile(r"\.(?:send|sendto|sendall|sendmsg|send_periodic|makefile)\s*\(|\bos\.write\s*\(")
FENCED_ENTRY_POINTS = {  # governed by their command-line rules, not by a scan of their source
    "can_control/node6_cli.py", "can_control/mit_panel.py", "can_control/m2_can_backend.py",
    "can_control/socketcan_transport.py", "can_control/gs_usb_transport.py", "can_control/sdo_preflight.py",
}

EVIDENCE = "docs/evidence"
EVIDENCE_DESTROY = re.compile(r"\b(?:rm|mv|truncate|shred)\b[^;&|\n]*?docs/evidence/"
                              r"|\bgit\b[^;&|\n]*\b(?:checkout|restore|rm|mv|clean)\b[^;&|\n]*?docs/evidence/")
CONFIG_SUFFIXES = (".yaml", ".yml", ".json", ".launch.py", ".launch.xml", ".params")
LAUNCH_FILE_SUFFIXES = (".py", ".xml", ".yaml", ".yml")
# `motor_tx_policy:=VALUE` / `-p motor_tx_policy:=VALUE` as one shell word; the value must be literally safe.
POLICY_ARG = re.compile(r"(?<![\w])motor_tx_policy(?::=|=)(\S*)")
BACKEND_ARG = re.compile(r"(?<![\w-])(?:motor_)?backend(?::=|=)(\S*)", re.I)
VARIABLE_COMMAND = re.compile(r"^(?:\$\{?\w|\$\(|`)")
MOTION_ML = re.compile(r"(?i)motor_tx_policy[\s\S]{0,60}?\bmotion\b")
PROJECT_LAUNCH = "ros2_ws/src/dexmart_bringup/launch/system.launch.py"  # in the fence digest; not scanned as text
USER_CONFIG_FILES = {"settings.json", "settings.local.json", "CLAUDE.md", ".claude-harness.json",
                     ".claude-harness-v2.json"}
USER_CONFIG_DIRS = {"hooks", "skills", "commands", "agents", "rules", "output-styles", "plugins"}

# ---------------------------------------------------------------- shell parsing

READ_ONLY_TOOLS = {"grep", "egrep", "fgrep", "rg", "cat", "head", "tail", "wc", "ls", "echo", "printf", "cd", "cut"}
SEGMENT_SPLIT = re.compile(r"\|\||&&|;|\||&|\n")
SUBSHELL = re.compile(r"\$\(|`|<\(|>\(")
SUBSTITUTION = re.compile(r"\$\(([^()]*)\)|`([^`]*)`")
HEREDOC = re.compile(r"""(?<!<)<<(?!<)-?\s*((?:\\?[A-Za-z_]|'[^']*'|"[^"]*")(?:\\?\w|'[^']*'|"[^"]*")*)""")  # delimiter word, may be part-quoted; `<<3` is a shift
HARMLESS_REDIRECT = re.compile(r"\d*>&\d+|\d*>>?\s*/dev/null|&>\s*/dev/null")
REDIRECT = re.compile(r"(?:\d*|&)(>>|>\|?)(?!&)\s*(\"[^\"]*\"|'[^']*'|[^\s;&|<>'\"]+)")
ASSIGNMENT = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*=")
PYTHON = re.compile(r"^python3?(?:\.\d+)?$")
SHELLS = {"bash", "sh", "dash", "zsh", "rbash", "ksh", "mksh", "ash", "fish", "csh", "tcsh", "yash"}
SHELL_WORD = re.compile(r"^(?:/(?:[\w.+-]+/)*)?(?:" + "|".join(sorted(SHELLS)) + r")$")  # a shell by name or absolute path
STDIN_DEVICES = {"-", "/dev/stdin", "/proc/self/fd/0", "/dev/fd/0"}  # a script argument that means "read stdin"
SAFE_PRODUCERS = {"cat", "echo", "printf", "true", ":", "tee"}  # stages whose output a shell reads that need no reading
NOT_LAUNCHERS = {  # commands whose later arguments only name a shell: no extra unit is made from them
    "pkill", "pgrep", "killall", "ps", "chsh", "kill", "rg", "jq", "gh", "grep", "egrep", "fgrep", "cat", "head", "tail",
    "wc", "ls", "echo", "printf",
}
WRAPPERS = {"sudo", "doas", "env", "nice", "nohup", "time", "command", "exec", "stdbuf", "ionice", "timeout"}
WRAPPER_OPTIONS_WITH_ARG = {
    "sudo": {"-u", "-g", "-U", "-C", "-h", "-p", "-r", "-t", "-T", "-D", "-R"},
    "doas": {"-u", "-C"},
    "env": {"-u", "-C", "-S", "--unset", "--chdir"},
    "nice": {"-n", "--adjustment"},
    "ionice": {"-c", "-n", "-p", "-P", "-u"},
    "timeout": {"-s", "-k", "--signal", "--kill-after"},
    "stdbuf": {"-i", "-o", "-e"},
}
MAX_DEPTH = 3
MAX_SCRIPT_DEPTH = 6  # scripts that run scripts; deeper is not read, so it is asked about
MAX_SCRIPT_FILES = 40  # distinct files read for one command; more is asked about
MAX_TOTAL_SCRIPT_BYTES = 2_000_000  # text read for one command (about 3 s per MB to judge); more is asked about
MAX_SCRIPT_BYTES = 1_000_000
TRUSTED_LARGE_BINARIES = {"ruff"}  # compiled tools larger than MAX_SCRIPT_BYTES that never touch CAN

Hit = tuple[str, str]


class State:
    """Machine state the rules depend on. Tests build it directly; hooks use LiveState."""

    def __init__(self, locked: frozenset[str] = frozenset(), stamp_ok: bool = False,
                 stamp_detail: str = "no fence stamp") -> None:
        self.locked = frozenset(locked)
        self.stamp_ok = stamp_ok
        self.stamp_detail = stamp_detail


class LiveState:
    """The same attributes as State, read from the machine on first use."""

    @cached_property
    def locked(self) -> frozenset[str]:
        return frozenset(locked_channels())

    @cached_property
    def _stamp(self) -> tuple[bool, str]:
        return fence_status()

    @property
    def stamp_ok(self) -> bool:
        return self._stamp[0]

    @property
    def stamp_detail(self) -> str:
        return self._stamp[1]


# ---------------------------------------------------------------- machine state

def can_interfaces(sys_net: str = "/sys/class/net") -> list[str]:
    found = []
    for iface in sorted(Path(sys_net).glob("*")):
        try:
            if (iface / "type").read_text().strip() == ARPHRD_CAN:
                found.append(iface.name)
        except OSError:
            continue
    return found


def lock_dirs() -> list[Path]:
    dirs = [Path(tempfile.gettempdir())]
    if os.environ.get("XDG_RUNTIME_DIR"):
        dirs.insert(0, Path(os.environ["XDG_RUNTIME_DIR"]))
    return dirs


def locked_channels(dirs: list[Path] | None = None, proc_locks: str = "/proc/locks") -> set[str]:
    """CAN channels whose DEXMART SocketCAN ownership lock (SocketCANTransport) is currently held."""
    candidates: dict[tuple[int, int, int], str] = {}
    for directory in dirs or lock_dirs():
        for lock in directory.glob("dexmart_socketcan_*.lock"):
            try:
                st = lock.stat()
            except OSError:
                continue
            channel = lock.name[len("dexmart_socketcan_"):-len(".lock")]
            candidates[(os.major(st.st_dev), os.minor(st.st_dev), st.st_ino)] = channel
    if not candidates:
        return set()
    try:
        text = Path(proc_locks).read_text()
    except OSError:
        return set(candidates.values())  # cannot tell: treat every known lock as held
    held = set()
    for line in text.splitlines():
        fields = line.split()  # "1: FLOCK  ADVISORY  WRITE <pid> <maj>:<min>:<inode> 0 EOF"
        if len(fields) < 6 or fields[1] != "FLOCK":
            continue
        try:
            major, minor, inode = fields[5].split(":")
            key = (int(major, 16), int(minor, 16), int(inode))
        except ValueError:
            continue
        if key in candidates:
            held.add(candidates[key])
    return held


def fence_status() -> tuple[bool, str]:
    path = PROJECT_ROOT / "can_control" / "fence_stamp.py"
    try:
        spec = importlib.util.spec_from_file_location("dexmart_fence_stamp", path)
        if spec is None or spec.loader is None:
            raise ImportError(f"cannot load {path}")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module.stamp_status(PROJECT_ROOT)
    except Exception as exc:  # a broken or missing stamp module means no valid stamp
        return False, f"fence stamp check unavailable ({type(exc).__name__}: {exc})"


# ---------------------------------------------------------------- shell helpers

def is_read_only(command: str) -> bool:
    if SUBSHELL.search(command) or ">" in HARMLESS_REDIRECT.sub("", command):
        return False  # command substitution, or a redirect that can write a file
    # quote-aware (`grep "a\|b"` is one segment) for short quoted commands; the plain split is fast and only stricter
    quoted = len(command) < 20_000 and ("'" in command or '"' in command)
    for segment in split_segments(command) if quoted else SEGMENT_SPLIT.split(command):
        words = segment.split()
        if not words:
            continue
        tool = Path(words[0]).name
        if tool not in READ_ONLY_TOOLS:
            return False
        if tool == "rg" and any(w.startswith("--pre") for w in words):
            return False
    return True


def strip_heredocs(command: str) -> tuple[str, list[str]]:
    """The command without here-document bodies (data such as commit messages), plus the bodies fed to a shell."""
    lines = command.split("\n")
    kept: list[str] = []
    shell_bodies: list[str] = []
    i = 0
    while i < len(lines):
        line = lines[i]
        kept.append(line)
        i += 1
        for match in HEREDOC.finditer(line):
            body = []
            delimiter = re.sub(r"""['"\\]""", "", match.group(1))
            while i < len(lines) and lines[i].strip() != delimiter:
                body.append(lines[i])
                i += 1
            if i >= len(lines):  # no terminator: `echo "<<EOF"`, a commit message, a comment. Check the lines as commands.
                kept += body
                continue
            i += 1  # the terminator line
            head = line[:match.start()].split()
            if head and Path(strip_wrappers(head)[0] if strip_wrappers(head) else head[0]).name in SHELLS:
                shell_bodies.append("\n".join(body))
    return "\n".join(kept), shell_bodies


def join_continuations(command: str) -> str:
    """Delete backslash-newline the way the shell does: not in a comment (the newline ends it), not inside single
    quotes, not in the body of a quoted here-document (an unquoted body is joined, and so is its terminator)."""
    out: list[str] = []
    source = command
    n = len(source)
    i = 0
    quote = None
    comment = False
    line_start = 0  # index in `out` where the current logical line begins
    while i < n:
        c = source[i]
        nxt = source[i + 1] if i + 1 < n else ""
        if c == "\n":
            quote_open = quote
            comment = False
            out.append(c)
            i += 1
            logical = "".join(out[line_start:-1])
            line_start = len(out)
            if quote_open:
                continue
            for match in HEREDOC.finditer(logical):
                raw_delimiter = match.group(1)
                delimiter = re.sub(r"""['"\\]""", "", raw_delimiter)
                quoted = raw_delimiter != delimiter
                mark_out, mark_i, found = len(out), i, False
                while i < n:
                    end = source.find("\n", i)
                    end = n if end < 0 else end
                    pieces = [source[i:end]]
                    while not quoted and pieces[-1].endswith("\\") and end < n:  # joined before the terminator test
                        nxt_end = source.find("\n", end + 1)
                        nxt_end = n if nxt_end < 0 else nxt_end
                        pieces[-1] = pieces[-1][:-1]
                        pieces.append(source[end + 1:nxt_end])
                        end = nxt_end
                    line = "".join(pieces)
                    out.append(line + ("\n" if end < n else ""))
                    i = end + 1
                    if line.strip() == delimiter:
                        found = True
                        break
                if not found:  # no terminator: not a here-document (`echo "<<EOF"`); process the lines normally
                    del out[mark_out:]
                    i = mark_i
                    break
                line_start = len(out)
            continue
        if comment:
            out.append(c)
        elif c == "\\" and nxt == "\n" and quote != "'":
            i += 2  # the continuation: both characters vanish
            continue
        elif quote == "'":
            quote = None if c == "'" else quote
            out.append(c)
        elif c == "\\" and nxt:
            out += [c, nxt]
            i += 2
            continue
        elif quote == '"':
            quote = None if c == '"' else quote
            out.append(c)
        elif c in "'\"":
            quote = c
            out.append(c)
        elif c == "#" and (not out[line_start:] or out[-1] in " \t"):
            comment = True
            out.append(c)
        else:
            out.append(c)
        i += 1
    return "".join(out)


def split_segments(command: str) -> list[str]:
    """Split on ; & | && || and newlines outside quotes; drop # comments; keep redirects such as 2>&1 and >|."""
    return [segment for segment, _ in scan_segments(command)]


def pipelines(command: str) -> list[list[str]]:
    """Segments grouped into pipelines: the stages joined by a single `|`."""
    groups: list[list[str]] = []
    joined = False
    for segment, separator in scan_segments(command):
        if joined:
            groups[-1].append(segment)
        else:
            groups.append([segment])
        joined = separator == "|"
    return groups


def opens_substitution(text: str, i: int) -> bool:
    return text[i] == "`" or (text[i] == "$" and text[i + 1:i + 2] == "(")


def substitution_end(text: str, i: int) -> int:
    """Index just past the `$(...)` or backtick substitution that starts at i, skipping nested substitutions,
    brackets and quotes inside it; len(text) when it never closes."""
    j = i + 1
    if text[i] == "`":
        while j < len(text) and text[j] != "`":
            j += 2 if text[j] == "\\" else 1
        return min(j + 1, len(text))
    depth, quote = 0, None
    while j < len(text):
        c = text[j]
        if quote == "'":
            quote = None if c == "'" else quote
        elif c == "\\":
            j += 1
        elif quote == '"' and c == '"':
            quote = None
        elif c in "`$" and opens_substitution(text, j):
            j = substitution_end(text, j) - 1
        elif quote:
            pass
        elif c in "'\"":
            quote = c
        elif c == "(":
            depth += 1
        elif c == ")":
            depth -= 1
            if depth == 0:
                return j + 1
        j += 1
    return len(text)


def substitution_spans(text: str) -> list[tuple[int, int]]:
    """(start, end) of every outermost `$(...)` / backtick substitution outside single quotes."""
    spans, quote, i = [], None, 0
    while i < len(text):
        c = text[i]
        if quote == "'":
            quote = None if c == "'" else quote
        elif c == "\\":
            i += 1
        elif opens_substitution(text, i):
            end = substitution_end(text, i)
            spans.append((i, end))
            i = end
            continue
        elif c == '"':
            quote = None if quote == '"' else '"'
        elif c == "'" and quote is None:
            quote = "'"
        i += 1
    return spans


def substitution_bodies(text: str) -> list[str]:
    """The commands inside each outermost substitution (nested ones are found when the body is parsed)."""
    bodies = []
    for start, end in substitution_spans(text):
        inner = text[start + (1 if text[start] == "`" else 2):end]
        bodies.append(inner[:-1] if inner.endswith((")", "`")) else inner)
    return bodies


def mask_substitutions(segment: str) -> str:
    """Each outermost substitution becomes the single word `$(SUBST)`: its body is judged on its own, and an
    assignment from it (`t=$(a | b)`) stays one word."""
    out, last = [], 0
    for start, end in substitution_spans(segment):
        out += [segment[last:start], "$(SUBST)"]
        last = end
    return "".join(out) + segment[last:]


def scan_segments(command: str) -> list[tuple[str, str]]:
    """(segment, the separator that ended it) pairs; empty segments are dropped. A substitution is kept whole:
    a `|` or `;` inside `$(...)` does not end the segment."""
    parts: list[tuple[str, str]] = []
    buf: list[str] = []
    quote = None
    i = 0
    while i < len(command):
        c = command[i]
        nxt = command[i + 1] if i + 1 < len(command) else ""
        if quote != "'" and c in "`$" and opens_substitution(command, i):
            end = substitution_end(command, i)
            buf.append(command[i:end])
            i = end
            continue
        if quote:
            buf.append(c)
            if c == quote:
                quote = None
            elif c == "\\" and quote == '"' and nxt:
                buf.append(nxt)
                i += 1
        elif c in "'\"":
            quote = c
            buf.append(c)
        elif c == "\\" and nxt:
            buf += [c, nxt]
            i += 1
        elif c == "#" and (not buf or buf[-1] in " \t"):
            while i + 1 < len(command) and command[i + 1] != "\n":
                i += 1
        elif c == "&" and ((buf and buf[-1] == ">") or nxt == ">"):
            buf.append(c)
        elif c == "|" and buf and buf[-1] == ">":
            buf.append(c)
        elif c in ";&|\n":
            separator = c
            if nxt and nxt in "&|":
                separator = c + nxt
                i += 1
            parts.append(("".join(buf), separator))
            buf = []
        else:
            buf.append(c)
        i += 1
    parts.append(("".join(buf), ""))
    return [(p.strip(), sep) for p, sep in parts if p.strip()]


def strip_wrappers(words: list[str]) -> list[str]:
    i = 0
    while i < len(words):
        word = words[i]
        name = Path(word).name
        if ASSIGNMENT.match(word):
            i += 1
            continue
        if name == "command" and i + 1 < len(words) and words[i + 1] in ("-v", "-V"):
            break  # a lookup, not an execution
        if name in WRAPPERS:
            with_arg = WRAPPER_OPTIONS_WITH_ARG.get(name, set())
            i += 1
            while i < len(words) and words[i].startswith("-") and words[i] != "--":
                i += 2 if words[i] in with_arg else 1
            if i < len(words) and words[i] == "--":
                i += 1
            if name == "timeout" and i < len(words):
                i += 1  # the duration
            continue
        break
    return words[i:]


def segment_words(segment: str) -> list[str]:
    """Words of one segment with subshell/group brackets removed: `(cansend can0 ...)` is the command cansend."""
    segment = mask_substitutions(segment.strip())
    while segment and segment[0] in "({!":
        segment = segment[1:].lstrip()
    extra = segment.count(")") - segment.count("(")
    if extra > 0:  # `(bash) < F`, `(cmd)`: a closing bracket that belongs to a subshell we opened by hand
        segment = re.sub(r"\)(?=\s|$)", " ", segment, count=extra)
    try:
        words = shlex.split(segment)
    except ValueError:
        words = segment.split()
    while words and re.match(r"^\d*<$", words[0]) and len(words) > 1:  # `< F bash`: the redirect leads the command
        words = words[2:]
    while words and re.match(r"^\d*<[^<&(]", words[0]):  # `<F bash`
        words = words[1:]
    while words and (re.match(r"^(?:\d*>>?\|?|&>>?)$", words[0]) and len(words) > 2):  # `> F cmd`
        words = words[2:]
    while words and re.match(r"^(?:\d*>&\d+|(?:\d*>>?\|?|&>>?)(?!&)[^>\s])", words[0]) and len(words) > 1:
        words = words[1:]  # `>/dev/null cmd`, `2>&1 cmd`
    return words


def nested_commands(raw: list[str]) -> list[str]:
    """Command strings a command hands to another shell: `bash -c STR` (also -lc, -ec) and `env -S STR`."""
    found: list[str] = []
    words = strip_wrappers(raw)
    if words and Path(words[0]).name in SHELLS:
        for i, word in enumerate(words[1:], 1):
            if SHELL_C_FLAG.match(word):
                rest = [w for w in words[i + 1:] if w != "--"]
                if rest:
                    found.append(rest[0])
                break
        if "<<<" in words[1:]:  # here-string: the text is a command string for this shell
            index = words.index("<<<", 1)
            if index + 1 < len(words):
                found.append(words[index + 1])
    for i, word in enumerate(raw[:6]):
        if Path(word).name != "env":
            continue
        for j in range(i + 1, min(i + 14, len(raw))):
            arg = raw[j]
            if arg in ("-S", "--split-string") and j + 1 < len(raw):
                found.append(raw[j + 1])
            elif arg.startswith("--split-string="):
                found.append(arg.split("=", 1)[1])
            elif arg.startswith("-S") and len(arg) > 2:
                found.append(arg[2:])
    return found


def command_units(command: str, depth: int = 0) -> list[list[str]]:
    """Word lists of every simple command, including bash/sh -c strings and $(...) / `...` bodies."""
    units: list[list[str]] = []
    if depth < MAX_DEPTH:
        for body in substitution_bodies(command):
            units += command_units(body, depth + 1)
    for segment in split_segments(command):
        raw = segment_words(segment)
        words = strip_wrappers(raw)
        if depth < MAX_DEPTH:
            for nested in nested_commands(raw):
                units += command_units(nested, depth + 1)
        if not words:
            continue
        units.append(words)
        if Path(words[0]).name not in SHELLS | MENTION_ONLY_TOOLS | NOT_LAUNCHERS:
            for j in range(1, len(words)):  # `setsid bash F`, `busybox sh F`, `find -exec bash {} \;`: the shell runs
                if SHELL_WORD.match(words[j]):
                    units.append(words[j:])
                    break
    return units


def opaque_tx_words(command: str, depth: int = 0) -> list[str]:
    """Words that name a CAN transmit tool inside something the guard does not parse: an argument string given to
    ssh/watch/flock/script/eval/busybox, a variable or assignment, a quoting trick. Strings handed to a shell
    (`bash -lc`, `env -S`) and substitutions are parsed by command_units and are not reported here."""
    found: list[str] = []
    if depth >= MAX_DEPTH:
        return [command[:60]] if STRICT_TX_WORD.search(command) else found
    for body in substitution_bodies(command):
        found += opaque_tx_words(body, depth + 1)
    for segment in split_segments(command):
        raw = segment_words(segment)
        words = strip_wrappers(raw)
        nested = nested_commands(raw)
        for string in nested:
            found += opaque_tx_words(string, depth + 1)
        if words and opaque_exempt(words, raw):
            continue
        # the value of `pytest -k` is a test-name expression, not a command; only when pytest itself is the command
        runs_pytest = bool(words) and (Path(words[0]).name == "pytest" or (
            PYTHON.match(Path(words[0]).name) and words[1:3] == ["-m", "pytest"]))
        skip = {words[i + 1] for i, w in enumerate(words[:-1]) if w == "-k"} if runs_pytest else set()
        found += [w for w in raw if w not in nested and w not in skip and names_tx_tool(w)]
    return found


def names_tx_tool(word: str) -> bool:
    """A word that is not just a bare tool name or path but contains one: a command string, `VAR=cansend`,
    `arr=(/usr/bin/cansend ...)`, `$'cansend'`."""
    if word in TX_TOOLS or STRICT_TX_WORD.search(word):
        return word not in TX_TOOLS
    tokens = [t for t in TOKEN_SPLIT.split(word) if t]
    if tokens == [word]:
        return False  # one token: a plain path or argument; unit_hits checks a tool name used as a word
    return any(Path(t).name in TX_TOOLS for t in tokens)


def mention_only(words: list[str], raw: list[str] | None = None) -> bool:
    """A MENTION_ONLY_TOOLS command that cannot run what its arguments name. Revoked for the options and settings
    that make these tools run a command (from their documentation, not run here): a leading `VAR=...` (GIT_PAGER,
    MANPAGER, ...), `git -c` / alias values starting with `!`, `man -P`, `apt -o`, `dpkg --pre-invoke`."""
    tool = Path(words[0]).name
    if tool not in MENTION_ONLY_TOOLS:
        return False
    if raw and ASSIGNMENT.match(raw[0]):
        return False
    rest = words[1:]
    if tool == "git":
        skip = False
        for word in rest:
            if skip:
                skip = False
            elif word in ("-c", "-C"):
                skip = True
                if word == "-c":
                    return False
            elif word.startswith(("--config-env", "--exec-path")) or (word.startswith("-c") and not word.startswith("--")):
                return False
            elif not word.startswith("-"):
                break
        if any(w.startswith("!") or "=!" in w for w in rest):
            return False
    elif tool == "man":
        return not any(w.startswith(("-P", "--pager", "-H", "--html", "-B", "--browser", "--preprocessor")) for w in rest)
    elif tool in {"apt", "apt-get", "apt-cache"}:
        return not any(w in ("-o", "-c", "--option", "--config-file") or w.startswith(("-o", "--option=")) for w in rest)
    elif tool in {"dpkg", "dpkg-query"}:
        return not any(w.startswith(("--pre-invoke", "--post-invoke")) for w in rest)
    return True


def opaque_exempt(words: list[str], raw: list[str] | None = None) -> bool:
    """Commands whose arguments only name a tool: search and read tools, `gh` outside alias/extension."""
    tool = Path(words[0]).name
    if mention_only(words, raw):
        return True
    if tool in {"rg", "jq"} and not any(w.startswith("--pre") for w in words):
        return True
    return tool == "gh" and not {"alias", "extension"} & set(words)


def resolve(raw: str, cwd: Path) -> Path:
    path = Path(os.path.expanduser(raw))
    return path if path.is_absolute() else cwd / path


def target_forms(raw: str, cwd: Path | None) -> list[Path]:
    """Absolute forms of a target: lexical (relative paths from cwd, .. collapsed) and symlink-resolved."""
    path = Path(os.path.expanduser(raw))
    if not path.is_absolute():
        path = Path(cwd or os.getcwd()) / path
    lexical = Path(os.path.normpath(path))
    try:
        resolved = lexical.resolve()
    except (OSError, RuntimeError, ValueError):  # symlink loop, unreadable component, NUL byte
        return [lexical]
    return [lexical] if resolved == lexical else [lexical, resolved]


def read_text(path: Path) -> str | None:
    """A text file's content (up to MAX_SCRIPT_BYTES); None for binaries and unreadable paths."""
    try:
        if path.is_file() and path.stat().st_size <= MAX_SCRIPT_BYTES:
            with path.open("rb") as handle:  # st_size can be 0 for /proc files: never read without a limit
                data = handle.read(MAX_SCRIPT_BYTES + 1)
            if len(data) > MAX_SCRIPT_BYTES:
                return None
            return None if b"\0" in data[:4096] else data.decode("utf-8", errors="replace")
    except (OSError, ValueError):
        pass
    return None


def exists(path: Path) -> bool:
    try:
        return path.exists()
    except (OSError, ValueError):
        return False


def is_dir(path: Path) -> bool:
    try:
        return path.is_dir()
    except (OSError, ValueError):
        return False


def is_evidence(path: Path) -> bool:
    return f"/{EVIDENCE}/" in path.as_posix() + "/"


def contains_evidence(path: Path) -> bool:
    """A directory whose removal would take docs/evidence/ with it."""
    return is_dir(path / EVIDENCE) or (path.name == "docs" and is_dir(path / "evidence"))


def is_stamp(path: Path) -> bool:
    return path.name.startswith("fence_stamp.json") and path.parent.name == "dexmart"


def is_harness(path: Path) -> bool:
    for home_config in (".claude", ".claude-personal"):
        base = HOME / home_config
        if path == base or base in path.parents:
            rest = path.relative_to(base).parts
            return bool(rest) and (rest[0] in USER_CONFIG_FILES or rest[0] in USER_CONFIG_DIRS)
    if path == HOME / ".claude.json":
        return True
    for harness in (HOME / "claude-harness", HOME / "claude-harness-v2"):
        if path == harness or harness in path.parents:
            return True
    parts = path.parts
    if ".claude" in parts:  # a project-level harness directory
        rest = parts[parts.index(".claude") + 1:]
        return not rest or rest[0] != "worktrees"
    return False


def combine(hits: list[Hit]) -> tuple[str | None, str]:
    for action in ("deny", "ask"):
        reasons = [reason for act, reason in hits if act == action]
        if reasons:
            return action, " | ".join(dict.fromkeys(reasons))
    return None, ""


# ---------------------------------------------------------------- CAN transmit rules

def frame_problem(frame: str) -> str | None:
    match = FRAME.match(frame)
    if not match:
        return f"{frame!r} is not a classic CAN data frame (RTR, CAN FD and malformed frames are not allowed)"
    if len(match["id"]) == 8:
        return f"{frame}: extended-ID frames are not allowed"
    can_id = int(match["id"], 16)
    data = bytes.fromhex(match["data"].replace(".", ""))
    if can_id in MOTOR_COMMAND_IDS:
        if data == FD_PAYLOAD:
            return None
        return (f"{frame}: only Exit Motor Mode (FF FF FF FF FF FF FF FD) may go to a motor command ID; "
                "anything else can enter motor mode, command motion or set zero")
    if can_id in SDO_REQUEST_IDS:
        if len(data) == 8 and data[0] in SDO_UPLOAD_REQUESTS and (data[0] == 0x40 or not any(data[1:])):
            return None
        return (f"{frame}: only SDO read (upload) requests may be sent; SDO writes can change drive parameters, "
                "EEPROM or the CiA 402 controlword")
    return f"{frame}: outside the allowlist (FD to motor IDs 1-15, SDO read requests to nodes 1-127)"


def cansend_problem(args: list[str]) -> str | None:
    if args and all(a in ("-h", "--help") for a in args):
        return None
    if len(args) != 2:
        return "expected exactly `cansend <can-interface> <id>#<data>`"
    iface, frame = args
    if not CAN_IFACE.match(iface):
        return f"{iface!r} is not a CAN interface"
    return frame_problem(frame)


def canplayer_problem(args: list[str], cwd: Path) -> str | None:
    if args and all(a in ("-h", "--help") for a in args):
        return None
    infiles: list[str] = []  # every -I counts: `-I a -I b`, `-Ib`, `-vIb`; canplayer's choice among several is unknown
    for i, arg in enumerate(args):
        if arg.startswith("-") and not arg.startswith("--") and "I" in arg[1:]:
            rest = arg[arg.index("I") + 1:]
            if rest:
                infiles.append(rest)
            elif i + 1 < len(args):
                infiles.append(args[i + 1])
    if not infiles:
        return "reads frames from stdin, which the guard cannot check; pass -I <candump log>"
    for infile in infiles:
        text = read_text(resolve(infile, cwd))
        if text is None:
            return f"cannot read {infile}"
        for number, line in enumerate(text.splitlines(), 1):
            fields = line.split()
            if not fields:
                continue
            if len(fields) < 3:
                return f"{infile}:{number}: not a candump log line"
            problem = frame_problem(fields[2])
            if problem:
                return f"{infile}:{number}: {problem}"
    return None


def code_hits(text: str, where: str) -> list[Hit]:
    hits = []
    if MOTION_IN_CODE.search(text):
        hits.append(("deny", f"{where} sets the MOTION TX policy (Gate C). {OPERATOR_ONLY}"))
    if CAN_API.search(text) and TX_CALL.search(text):
        hits.append(("deny", f"{where} transmits on CAN from code the guard cannot check. Send with `cansend` "
                             "(FD / SDO reads are checked) or the fenced tools (ROS driver FD_ONLY, node6_cli)."))
    if TX_TOOL_LITERAL.search(text) or (TX_TOOL_WORD.search(text) and RUNS_COMMANDS.search(text)):
        hits.append(("deny", f"{where} runs a CAN transmit tool from code; run it as a plain command so the guard "
                             "can check its frames."))
    return hits


# ---------------------------------------------------------------- interface rules

def ip_problem(words: list[str], state) -> str | None:
    rest = words[1:]
    i = 0
    while i < len(rest) and rest[i].startswith("-"):
        i += 2 if rest[i] in IP_OPTIONS_WITH_ARG else 1
    rest = rest[i:]
    if not rest or rest[0] not in IP_LINK:
        return None  # not `ip link`; addresses and routes are outside this guard
    action, args = (rest[1], rest[2:]) if len(rest) > 1 else ("show", [])
    if action in IP_READ or action.startswith("-"):
        return None
    if action in IP_SET or action in IP_DEL:
        if args[:1] == ["dev"]:
            args = args[1:]
        if not args:
            return "ip link: no interface named"
        iface, options = args[0], args[1:]
        if not CAN_IFACE.match(iface):
            return f"ip link on {iface!r}: only CAN interfaces (can*, vcan*, vxcan*, slcan*) may be changed"
        if iface in state.locked:
            return f"{iface} is owned by a running DEXMART driver; changing it would cut that control loop"
        if action in IP_SET:
            bad = [w for w in options if w not in IP_SET_WORDS and not NUMBER.match(w)]
            if bad:
                return f"ip link set {iface}: only CAN state and bit-timing options are allowed, not {bad}"
        return None
    if action in IP_ADD:
        kind = args[args.index("type") + 1] if "type" in args[:-1] else ""
        names = [args[args.index(key) + 1] for key in ("dev", "name") if key in args[:-1]]
        names = names or [a for a in args[:1] if a not in {"link", "type"}]
        if kind not in {"vcan", "vxcan"} or not names or not all(CAN_IFACE.match(n) for n in names):
            return "ip link add: only virtual CAN interfaces (type vcan / vxcan named vcan* / vxcan*) may be added"
        return None
    return f"ip link {action}: unsupported action"


def ifconfig_problem(words: list[str], state) -> str | None:
    args = [w for w in words[1:] if w not in {"-a", "-s", "-v"}]
    if len(args) < 2:
        return None  # a query
    iface, options = args[0], args[1:]
    if not CAN_IFACE.match(iface):
        return f"ifconfig {iface}: only CAN interfaces may be changed"
    if iface in state.locked:
        return f"{iface} is owned by a running DEXMART driver; changing it would cut that control loop"
    bad = [w for w in options if w not in IFCONFIG_WORDS and not NUMBER.match(w)]
    return f"ifconfig {iface}: unsupported options {bad}" if bad else None


def module_problem(words: list[str], state) -> str | None:
    tool = Path(words[0]).name
    names = {Path(w).name.split(".ko")[0] for w in words[1:] if not w.startswith("-")}
    if not names & CAN_MODULES:
        return None
    removal = tool == "rmmod" or "-r" in words or "--remove" in words
    if removal and state.locked:
        return f"removing a CAN module while a DEXMART driver owns {sorted(state.locked)} would cut its control loop"
    return None


def unit_hits(words: list[str], state, cwd: Path) -> list[Hit]:
    tool = Path(words[0]).name
    names = {Path(w).name for w in words}
    hits: list[Hit] = []
    if not mention_only(words):
        unverifiable = sorted(names & UNVERIFIABLE_TX_TOOLS)
        if unverifiable:
            hits.append(("deny", f"{', '.join(unverifiable)} transmits frames the guard cannot check. {OPERATOR_ONLY}"))
        embedded = sorted((names - {tool}) & CHECKED_TX_TOOLS)
        if embedded:
            hits.append(("deny", f"{', '.join(embedded)} is used in a form the guard cannot check (xargs, loop, "
                                 "eval, ...); run it as a plain command."))
    problem = None
    if tool == "cansend":
        problem = cansend_problem(words[1:])
        problem = problem and f"cansend: {problem}. {OPERATOR_ONLY}"
    elif tool == "canplayer":
        problem = canplayer_problem(words[1:], cwd)
        problem = problem and f"canplayer: {problem}. {OPERATOR_ONLY}"
    elif tool == "ip":
        problem = ip_problem(words, state)
    elif tool == "ifconfig":
        problem = ifconfig_problem(words, state)
    elif tool in {"modprobe", "insmod", "rmmod"}:
        problem = module_problem(words, state)
    elif tool == "networkctl" and len(words) > 1 and words[1] in {
            "up", "down", "reconfigure", "reload", "renew", "forcerenew", "delete", "edit"}:
        problem = ("networkctl changes every network interface, including the SSH link to the operator's laptop. "
                   "Only CAN interfaces may be changed.")
    elif tool == "nmcli" and names & {"off", "down", "delete", "disconnect", "modify", "reload"}:
        problem = "nmcli change to non-CAN networking. Only CAN interfaces may be changed."
    if problem:
        hits.append(("deny", problem))
    return hits


# ---------------------------------------------------------------- scripts

def fenced(path: Path) -> bool:
    try:
        rel = path.resolve().relative_to(PROJECT_ROOT).as_posix()
    except (OSError, ValueError):
        return False
    return rel in FENCED_ENTRY_POINTS or rel.startswith("can_control/ros2/")


def module_path(name: str, cwd: Path) -> Path | None:
    for base in (cwd, PROJECT_ROOT):
        stem = base / name.replace(".", "/")
        for candidate in (stem.with_name(stem.name + ".py"), stem / "__main__.py"):
            if candidate.is_file():
                return candidate
    return None


def script_hits(words: list[str], command: str, cwd: Path, state, depth: int,
                written: frozenset = frozenset()) -> list[Hit]:
    """Rules for the script a command runs: a named file, a python -m module, or stdin."""
    tool = Path(words[0]).name or words[0]  # Path(".").name is "": `. file.sh` is `source file.sh`
    targets: list[tuple[str, Path]] = []
    hits: list[Hit] = []
    if PYTHON.match(tool):
        args, i, reads_stdin = words[1:], 0, True
        while i < len(args):
            arg = args[i]
            if REDIRECT_WORD.match(arg):  # `<<EOF`, `2>&1`, `> out`: not the script
                i += 2 if re.fullmatch(r"\d*[<>]{1,3}", arg) else 1
                continue
            if arg == "-c":
                return []  # inline code: PY_INLINE in decide_bash
            if arg == "-m":
                name = args[i + 1] if i + 1 < len(args) else ""
                if name in PY_CAN_TX_MODULES:
                    return [("deny", f"python -m {name} replays or bridges frames the guard cannot check. "
                                     + OPERATOR_ONLY)]
                path = module_path(name, cwd) if name and not name.startswith("pytest") else None
                if path:
                    targets.append(("python", path))
                reads_stdin = False
                break
            if arg in ("-W", "-X", "-Q"):
                i += 2
                continue
            if arg.startswith("-") and arg != "-":
                i += 1
                continue
            if arg not in STDIN_DEVICES:
                targets.append(("python", resolve(arg, cwd)))
                reads_stdin = False
            break
        if reads_stdin and not PY_INLINE.search(command):  # code arrives on stdin, e.g. `... | python3`
            return code_hits(command, "Python read from stdin")  # stdin_hits reads a file it comes from
    elif tool in SHELLS or tool in {"source", "."}:
        args, i = words[1:], 0
        while i < len(args):
            arg = args[i]
            if REDIRECT_WORD.match(arg) and not arg.startswith(("<", "<<")):  # `2>&1`, `> out`; `<` forms follow
                i += 2 if re.fullmatch(r"\d*>{1,2}", arg) else 1
                continue
            if SHELL_C_FLAG.match(arg):
                return []  # command_units already expanded the string
            if arg == "-o" and args[i + 1:i + 2] == ["noexec"] or re.fullmatch(r"-[A-Za-z]*n[A-Za-z]*", arg):
                return hits  # `bash -n F` only parses F: nothing runs, so F is not read as a program
            if arg in ("-o", "-O", "+o", "+O"):
                i += 2
                continue
            if arg.startswith(("-", "+")):
                i += 1
                continue
            if arg == "<" and i + 1 < len(args):  # `bash < file.sh` reads the file as the script
                targets.append(("shell", resolve(args[i + 1], cwd)))
                break
            if arg.startswith("<(") or arg.startswith("<<("):  # `bash <(cat F)`: program text from a substitution
                hits.append(("ask", "a shell reads its program from a process substitution; the guard cannot read "
                                    "it. Run the script by its file name."))
                break
            if arg.startswith("<") and not arg.startswith("<<") and len(arg) > 1:  # `bash <file.sh`
                targets.append(("shell", resolve(arg[1:], cwd)))
                break
            if arg.startswith("<<"):  # here-string: the text is checked by opaque_tx_words and TX_TOOL_WORD below
                i += 1
                continue
            if arg not in STDIN_DEVICES:  # `bash /dev/stdin` reads stdin: stdin_hits
                targets.append(("shell", resolve(arg, cwd)))
            break
        else:
            if tool in SHELLS and TX_TOOL_WORD.search(command):  # e.g. `echo 'cansend ...' | bash`
                return [("deny", "a shell reads commands from stdin that name a CAN transmit tool; the guard cannot "
                                 "check them. Run the command directly.")]
    elif "/" in words[0] or words[0].endswith((".py", ".sh")):
        path = resolve(words[0], cwd)
        first_line = (read_text(path) or "").split("\n", 1)[0]
        kind = "python" if words[0].endswith(".py") or ("python" in first_line and first_line.startswith("#!")) \
            else "shell"
        targets.append((kind, path))
    for kind, path in targets:
        if fenced(path):
            continue
        if written & set(target_forms(str(path), cwd)):
            hits.append(("ask", f"{path.name} is written by this same command and then run; the guard reads the file "
                                "as it is now, not as it will be. Write it in one command, run it in the next."))
            continue
        text = read_text(path)
        if text is None:
            if too_large(path) and not trusted_binary(path):  # a missing file runs nothing; one this command writes is caught above
                hits.append(("ask", f"{path.name} is too large for the guard to read ({MAX_SCRIPT_BYTES} bytes)."))
            continue
        if kind == "python":
            hits += code_hits(text, f"script {path.name}")
            continue
        decision, reason = analyze_script(path, text, state, depth)
        if decision:
            hits.append((decision, f"in {path.name}: {reason}"))
    return hits


_BYTES = [0]  # text analyzed so far for this command
_ANALYZED: dict[str, tuple[str | None, str]] = {}  # per top-level decision: script path -> its decision


def analyze_script(path: Path, text: str, state, depth: int) -> tuple[str | None, str]:
    """Decision for a script's text, once per file per command: a script that runs itself or another script many times
    is read once (the cost stays linear), and a chain that is too deep or too wide is asked about, not skipped."""
    key = str(path)
    if key in _ANALYZED:
        return _ANALYZED[key]
    _BYTES[0] += len(text)
    if depth >= MAX_SCRIPT_DEPTH or len(_ANALYZED) >= MAX_SCRIPT_FILES or _BYTES[0] > MAX_TOTAL_SCRIPT_BYTES:
        return "ask", f"scripts run scripts too deeply, too many or too large ({path.name}); the guard stopped reading."
    _ANALYZED[key] = (None, "")  # while it is being read: a call back into it adds nothing new
    _ANALYZED[key] = decide_bash(text, state, path.parent, depth + 1)
    return _ANALYZED[key]


def trusted_binary(path: Path) -> bool:
    """An ELF executable named in TRUSTED_LARGE_BINARIES (e.g. a venv's ruff); small binaries are never scanned either."""
    try:
        with path.open("rb") as handle:
            return path.name in TRUSTED_LARGE_BINARIES and handle.read(4) == b"\x7fELF"
    except (OSError, ValueError):
        return False


def too_large(path: Path) -> bool:
    try:
        return path.is_file() and path.stat().st_size > MAX_SCRIPT_BYTES
    except (OSError, ValueError):
        return False


# ---------------------------------------------------------------- shell writes

def write_targets(units: list[list[str]], text: str, cwd: Path) -> list[tuple[str, list[Path]]]:
    """(operation, forms) for files the command writes: redirects, tee, cp/mv/install/ln, sed -i, dd, touch, ..."""
    found: list[tuple[str, str]] = [(op, target.strip("'\"")) for op, target in REDIRECT.findall(text)]
    for words in units:
        tool = Path(words[0]).name
        args = [w for w in words[1:] if not w.startswith("-")]
        if tool == "tee":
            found += [("tee", a) for a in args]
        elif tool in {"cp", "mv", "install", "ln", "rsync"} and len(args) >= 2:
            dest = resolve(args[-1], cwd)
            if is_dir(dest):
                found += [(tool, str(dest / Path(src).name)) for src in args[:-1]]
            else:
                found.append((tool, args[-1]))
        elif tool == "sed" and any(w.startswith("-i") or w == "--in-place" for w in words[1:]):
            scripted = any(w in ("-e", "-f") or w.startswith(("--expression", "--file")) for w in words[1:])
            found += [("sed -i", a) for a in (args if scripted else args[1:])]
        elif tool in {"truncate", "shred", "rm", "chmod", "chown", "touch", "patch"}:
            found += [(tool, a) for a in args]
        elif tool == "dd":
            found += [("dd", w[3:]) for w in words[1:] if w.startswith("of=")]
    return [(op, target_forms(target, cwd)) for op, target in found if target and target != "/dev/null"]


def write_hits(units: list[list[str]], text: str, full_command: str, cwd: Path) -> list[Hit]:
    hits: list[Hit] = []
    for op, forms in write_targets(units, text, cwd):
        if any(is_stamp(f) for f in forms):
            hits.append(("deny", "The fence stamp is written only by a passing fence test run."))
        if any(is_evidence(f) for f in forms) and any(exists(f) for f in forms):
            hits.append(("deny", "docs/evidence/ is append-only; existing evidence must not be modified or removed."))
        if op in {"rm", "shred"} and any(contains_evidence(f) for f in forms):
            hits.append(("deny", "This removal would delete docs/evidence/, which is append-only."))
        if any(is_harness(f) for f in forms):
            hits.append(("ask", "Shell write to the Claude Code harness (.claude/ settings, hooks, skills). "
                                "Claude must not silently weaken its own guards."))
        configs = [f for f in forms if f.as_posix().endswith(CONFIG_SUFFIXES)]
        # MOTION in the command counts when the policy key is in the command or already in the file (sed -i)
        policy_file = any("motor_tx_policy" in (read_text(f) or "") for f in configs if exists(f))
        if configs and MOTION_WORD.search(full_command) and ("motor_tx_policy" in full_command or policy_file):
            hits.append(("deny", f"Writing MOTION into a config or launch file is Gate C. {OPERATOR_ONLY}"))
    return hits


# ---------------------------------------------------------------- decisions

def params_files(units: list[list[str]]) -> list[str]:
    found = []
    for words in units:
        for i, word in enumerate(words):
            if word.startswith("params_file:="):
                found.append(word.split(":=", 1)[1])
            elif word == "--params-file" and i + 1 < len(words):
                found.append(words[i + 1])
        if words[:3] == ["ros2", "param", "load"] and len(words) > 4:
            found.append(words[4])
    return found


def strip_comments(text: str) -> str:
    """Remove `# ...` comments (YAML, Python): a `#` starts one only outside quotes, at a line start or after a space.
    Fail closed: when the text before the `#` has a backslash or an odd number of quote characters, the quote state is
    not trustworthy (`"x\\" #"`, an apostrophe in a plain scalar), so that line keeps its tail."""
    lines = []
    for line in text.split("\n"):
        quote = None
        for i, char in enumerate(line):
            if quote:
                quote = None if char == quote else quote
            elif char in "'\"":
                quote = char
            elif char == "#" and (i == 0 or line[i - 1] in " \t"):
                head = line[:i]
                if not head.strip() or not ("\\" in head or head.count("'") % 2 or head.count('"') % 2):
                    line = head
                break
        lines.append(line)
    return "\n".join(lines)


def policy_problem(content: str) -> str | None:
    """The first motor_tx_policy value in a YAML/JSON params file that is not literally RX_ONLY or FD_ONLY; also an
    escape sequence (`\\x79`) anywhere, since a key or value spelled that way is not parsed here."""
    clean = strip_comments(content)
    if HEX_ESCAPE.search(clean):
        return "(escape sequence)"
    for key in POLICY_KEY.finditer(clean):
        found = POLICY_VALUE.match(clean, key.end())
        value = found.group(1) if found else ""
        if value.upper() not in SAFE_POLICIES:
            return value or "(empty)"
    return None


def sets_motion_in_config(forms: list[Path], text: str) -> bool:
    """Writing motor_tx_policy MOTION into a config or launch file (Gate C)."""
    if MOTION_IN_CONFIG.search(strip_comments(text)):  # a comment cannot set the policy
        return True
    paths = [f.as_posix() for f in forms]
    if any(p.endswith((".yaml", ".yml", ".json", ".params")) for p in paths) and policy_problem(text) is not None:
        return True
    # a launch file of its own: the key and MOTION may sit on different lines (xml attributes, python dicts)
    return any(p.endswith((".launch.xml", ".launch.py")) and not p.endswith(PROJECT_LAUNCH) for p in paths) \
        and bool(MOTION_ML.search(strip_comments(text)))


def launch_files(units: list[list[str]], cwd: Path) -> list[tuple[str, Path]]:
    """Launch files named by `ros2 launch <file>` (a path with a launch suffix), as (raw, resolved path)."""
    found = []
    for words in units:
        if words[:2] != ["ros2", "launch"]:
            continue
        for word in words[2:]:
            if word.startswith("-") or ":=" in word:
                continue
            if word.endswith(LAUNCH_FILE_SUFFIXES):
                found.append((word, resolve(word, cwd)))
            break  # the first positional is a package or a file; the second is a file inside that package
    return found


def decide_bash(command: str, state, cwd: Path, depth: int = 0) -> tuple[str | None, str]:
    if depth == 0:
        _ANALYZED.clear()
        _BYTES[0] = 0
    hits = bash_hits(command, state, cwd, depth)
    # The shell deletes backslash-newline (`cans\<newline>end` is `cansend`) except inside comments and quoted
    # here-documents, where the next line still runs on its own. Without parsing the quoting, judge both readings.
    joined = join_continuations(command)
    if joined != command:
        hits += bash_hits(joined, state, cwd, depth)
    return combine(hits)


def xargs_command(words: list[str]) -> str:
    """The program name xargs / parallel runs: the first word after its options."""
    with_arg = {"-I", "-n", "-P", "-L", "-d", "-E", "-s", "-a", "-j", "-S", "-N"}
    i = 1
    while i < len(words) and words[i].startswith("-"):
        i += 2 if words[i] in with_arg else 1
    return Path(words[i]).name if i < len(words) else ""


def unresolved_program_hits(words: list[str]) -> list[Hit]:
    """A shell told to run text the guard cannot see: `bash -c "$(cat F)"`, `eval "$X"`, `xargs sh -c`."""
    tool = Path(words[0]).name
    reason = None
    if tool in SHELLS:
        for i, word in enumerate(words[1:], 1):
            if SHELL_C_FLAG.match(word):
                rest = [w for w in words[i + 1:] if w != "--"]
                if rest and rest[0].lstrip().startswith(("$", "`")):
                    reason = f"`{tool} -c` runs text produced by a substitution or variable"
                break
    elif tool == "eval" and any(w.lstrip().startswith(("$", "`")) or "$(" in w or "`" in w for w in words[1:]):
        reason = "`eval` runs text produced by a substitution or variable"
    elif tool in {"xargs", "parallel"} and xargs_command(words) in SHELLS:
        reason = f"`{tool}` hands lines of stdin to a shell"
    return [("ask", f"{reason}; the guard cannot read that text. Run the command or script by name.")] if reason else []


def shell_reads_stdin(words: list[str]) -> bool:
    """A shell with no script file and no -c string: it takes its commands from stdin (a pipe or a redirect)."""
    if Path(words[0]).name not in SHELLS:
        return False
    args, i = words[1:], 0
    while i < len(args):
        arg = args[i]
        if SHELL_C_FLAG.match(arg):
            return False
        if arg == "-s" or arg in STDIN_DEVICES:
            return True
        if arg in ("-o", "-O", "+o", "+O") or re.match(r"^\d*<{1,3}$", arg):
            i += 2
        elif arg.startswith(("-", "+")) or re.match(r"^\d*<", arg):
            i += 1
        else:
            return False
    return True


def python_reads_stdin(words: list[str]) -> bool:
    """`python3`, `python3 -`, `python3 /dev/stdin`: the code arrives on stdin."""
    if not PYTHON.match(Path(words[0]).name):
        return False
    args, i = words[1:], 0
    while i < len(args):
        arg = args[i]
        if arg in ("-c", "-m"):
            return False
        if arg in ("-W", "-X", "-Q"):
            i += 2
        elif arg in STDIN_DEVICES:
            return True
        elif re.fullmatch(r"\d*<{1,3}", arg):  # `< F`, `<<< "text"`: the next word is the redirect's target
            i += 2
        elif arg.startswith("-") or re.match(r"^\d*<", arg):
            i += 1
        else:
            return False
    return True


def stdin_files(units: list[list[str]], text: str) -> list[str]:
    """Paths a stdin-reading program may be fed from: `cat F`, `< F`, `crontab F`, `at -f F`."""
    raws = [a for u in units if Path(u[0]).name == "cat" for a in u[1:] if not a.startswith("-")]
    raws += [m.group(1).strip("'\"") for m in STDIN_REDIRECT.finditer(text)]
    for u in units:
        tool = Path(u[0]).name
        if tool == "crontab":
            raws += [a for a in u[1:] if not a.startswith("-")]
        elif tool in {"at", "batch"}:
            raws += [u[i + 1] for i, a in enumerate(u[:-1]) if a == "-f"]
    return raws


def stdin_hits(units: list[list[str]], text: str, cwd: Path, state, depth: int,
               shell_reader: bool, python_reader: bool, written: frozenset = frozenset()) -> list[Hit]:
    """Programs a stdin-reading shell or Python may be fed: a file named by `cat F | bash`, `bash < F`, `< F bash`,
    `exec 3<F; bash <&3`, and every pipeline stage in front of the reader, which must be one whose output is
    visible in the command (`echo`, `printf`, `cat`); anything else is asked about."""
    hits: list[Hit] = []
    for stages in pipelines(text):
        words_of = [strip_wrappers(segment_words(stage)) for stage in stages]
        for position, words in enumerate(words_of):
            if words and (shell_reads_stdin(words) or python_reads_stdin(words)):
                for before in words_of[:position]:
                    if before and Path(before[0]).name not in SAFE_PRODUCERS:
                        hits.append(("ask", f"{Path(before[0]).name} feeds a program to a shell or Python through a "
                                            "pipe; the guard cannot read its output. Run the script by its file name."))
    for raw in stdin_files(units, text):
        if "$" in raw or "`" in raw:
            hits.append(("deny", f"a program is read from {raw!r}, a path built from a variable; the guard "
                                 "cannot read it. Name the file."))
            continue
        path = resolve(raw, cwd)
        if written & set(target_forms(str(path), cwd)):
            hits.append(("ask", f"{path.name} is written by this same command and then read as a program; the guard "
                                "reads it as it is now."))
            continue
        content = read_text(path)
        if content is None:
            if exists(path) and too_large(path):
                hits.append(("ask", f"{path.name} is too large for the guard to read."))
            continue
        if shell_reader:
            decision, reason = analyze_script(path, content, state, depth)
            if decision:
                hits.append((decision, f"in {path.name}, read by a shell from stdin: {reason}"))
        if python_reader:
            hits += [(act, f"in {path.name}, read by Python from stdin: {why}") for act, why in code_hits(content, path.name)]
    return hits


def bash_hits(command: str, state, cwd: Path, depth: int = 0) -> list[Hit]:
    stripped, shell_bodies = strip_heredocs(command)
    text = "\n".join([stripped, *shell_bodies])  # here-document bodies are data unless a shell reads them
    hits: list[Hit] = []
    if EVIDENCE_DESTROY.search(text):
        hits.append(("deny", "docs/evidence/ is append-only; existing evidence must not be modified or removed."))
    if is_read_only(command):
        return hits

    units = command_units(text)
    plain = "\n".join(" ".join(u) for u in units)  # shell quoting removed: MOT""ION and socket"can" read as written
    if MOTION_NEAR_POLICY.search(text) or MOTION_NEAR_POLICY.search(plain):
        hits.append(("deny", f"motor_tx_policy MOTION is Gate C. {OPERATOR_ONLY}"))
    if SPECIAL_ENABLE.search(text):
        hits.append(("deny", f"node6_cli 'special enable' enters motor mode (FC). {OPERATOR_ONLY}"))

    written = frozenset(f for _, forms in write_targets(units, stripped, cwd) for f in forms)
    for words in units:
        hits += unit_hits(words, state, cwd)
        hits += script_hits(words, command, cwd, state, depth, written)
        hits += unresolved_program_hits(words)
        if words[0].startswith(("$(", "`")):
            hits.append(("ask", f"the command name {words[0]!r} is produced by a substitution; the guard cannot tell "
                                "which program runs. Write the program name or path."))
        elif VARIABLE_COMMAND.match(words[0]) and "/" not in words[0]:
            hits.append(("deny", f"the command name {words[0]!r} comes from a variable; the guard cannot tell which "
                                 "program runs (it could be cansend). Write the program name."))
        if Path(words[0]).name not in MENTION_ONLY_TOOLS:
            for word in words:
                match = POLICY_ARG.search(word)
                if match and match.group(1).upper() not in SAFE_POLICIES:
                    hits.append(("deny", f"motor_tx_policy value {match.group(1)!r} is not literally RX_ONLY or "
                                         f"FD_ONLY (MOTION is Gate C; variables and quoting tricks are not resolved). "
                                         f"{OPERATOR_ONLY}"))
    if PY_INLINE.search(command):
        hits += code_hits(command, "inline Python")
    tainted = bool(SUBSHELL.search(text) and TX_TOOL_WORD.search(text)) and any(
        SUBSHELL.search(s) and TX_TOOL_WORD.search(s) for s in split_segments(text))
    if tainted and not any(act == "deny" for act, _ in hits):  # only the segment that holds the substitution
        hits.append(("deny", "CAN transmit tool inside a substitution the guard cannot check."))
    opaque = opaque_tx_words(text)
    if opaque:
        hits.append(("deny", f"a CAN transmit tool is named inside an argument string, variable or wrapper the guard "
                             f"cannot check ({opaque[0][:50]!r}: ssh, eval, watch, flock, script, $VAR, quoting). "
                             "Run the frame directly with `cansend`."))

    socketcan = bool(MOTOR_SOCKETCAN.search(text) or MOTOR_SOCKETCAN.search(plain))
    for words in units:  # a backend taken from a variable could be socketcan: treat it as socketcan
        for word in words:
            match = BACKEND_ARG.search(word)
            if match and ("$" in match.group(1) or "`" in match.group(1)):
                socketcan = True
    for raw, path in launch_files(units, cwd):
        if path.as_posix().endswith(PROJECT_LAUNCH):
            continue
        # a file this same command writes does not exist yet: scan the command itself, here-document body included
        content = read_text(path) if exists(path) else command
        if content is None:
            hits.append(("deny", f"cannot read launch file {raw}; the guard must check it for MOTION / socketcan."))
            continue
        yaml_like = path.suffix in (".yaml", ".yml")
        if MOTION_IN_CODE.search(content) or MOTION_ML.search(strip_comments(content)) \
                or (yaml_like and policy_problem(content) is not None):
            hits.append(("deny", f"launch file {raw} sets motor_tx_policy MOTION or a value the guard cannot verify "
                                 f"(Gate C). {OPERATOR_ONLY}"))
        socketcan = socketcan or bool(re.search(r"(?i)socketcan", content))
    for raw in params_files(units):
        content = read_text(resolve(raw, cwd))
        if content is None:
            hits.append(("deny", f"cannot read params file {raw}; the guard must check it for MOTION / socketcan."))
            continue
        if MOTION_IN_CONFIG.search(strip_comments(content)):
            hits.append(("deny", f"params file {raw} sets motor_tx_policy MOTION (Gate C). {OPERATOR_ONLY}"))
        elif (bad := policy_problem(content)) is not None:
            hits.append(("deny", f"params file {raw}: motor_tx_policy value {bad!r} is not literally RX_ONLY or "
                                 f"FD_ONLY; the guard does not parse YAML anchors, tags or escapes. {OPERATOR_ONLY}"))
        socketcan = socketcan or bool(PARAMS_SOCKETCAN.search(content))
    if socketcan and LAUNCHES_DRIVER.search(text) and not state.stamp_ok:
        hits.append(("deny", f"socketcan motor launch needs a current fence stamp ({state.stamp_detail}). "
                             f"Run `{FENCE_TEST_COMMAND}` first."))
    # quoting is removed in `plain` (/motor/'enable'); a service or topic name built from a variable is not trusted
    calls_with_variable = any(u[:3] in (["ros2", "service", "call"], ["ros2", "topic", "pub"])
                              and any("$" in w or "`" in w for w in u[3:]) for u in units)
    if (MOTION_CALL.search(text) or MOTION_CALL.search(plain) or calls_with_variable) and state.locked:
        hits.append(("deny", f"A DEXMART driver owns {', '.join(sorted(state.locked))}; enable / set_command / "
                             "set_mapping / motor_commands / bag play can make a motor run if that driver is in "
                             "MOTION. " + OPERATOR_ONLY))
    shell_reader = any(shell_reads_stdin(u) or Path(u[0]).name in STDIN_READERS for u in units)
    python_reader = any(python_reads_stdin(u) for u in units)
    if shell_reader or python_reader:
        hits += stdin_hits(units, text, cwd, state, depth, shell_reader, python_reader, written)
    if any(Path(u[0]).name in STDIN_READERS for u in units) and TX_TOOL_WORD.search(text):
        hits.append(("deny", "at / batch / crontab run commands later, from stdin or a file, that name a CAN transmit "
                             "tool; the guard cannot check them."))
    if ANSI_C_ESCAPE.search(text):
        hits.append(("deny", "$'...\\x..' escape quoting can spell a command name; the guard cannot read it. "
                             "Write the program name."))
    hits += write_hits(units, stripped, command, cwd)
    return hits


def resulting_text(tool_name: str, tool_input: dict, path: Path) -> str:
    if tool_name == "Write":
        return tool_input.get("content", "")
    if tool_name == "Edit":
        current = path.read_text(encoding="utf-8") if exists(path) else ""
        old, new = tool_input.get("old_string", ""), tool_input.get("new_string", "")
        return current.replace(old, new) if tool_input.get("replace_all") else current.replace(old, new, 1)
    return tool_input.get("new_source", "")


def decide_file(tool_name: str, tool_input: dict, cwd: str | None = None) -> tuple[str | None, str]:
    raw = tool_input.get("file_path") or tool_input.get("notebook_path") or ""
    forms = target_forms(raw, Path(cwd) if cwd else None)
    path = forms[0]
    if any(is_evidence(f) for f in forms) and exists(path):
        return "deny", "docs/evidence/ is append-only; create a new dated evidence file instead of modifying one."
    if any(f.as_posix().endswith(CONFIG_SUFFIXES) for f in forms) \
            and sets_motion_in_config(forms, resulting_text(tool_name, tool_input, path)):
        return "deny", f"Writing motor_tx_policy MOTION into a config/launch file is Gate C. {OPERATOR_ONLY}"
    if any(is_stamp(f) for f in forms):
        return "deny", "The fence stamp is written only by a passing fence test run."
    if any(is_harness(f) for f in forms):
        return "ask", ("Change to the Claude Code harness (.claude/ settings, hooks, skills). Claude must not "
                       "silently weaken its own guards.")
    return None, ""


def decide(payload: dict, state=None) -> tuple[str | None, str]:
    tool_name = payload.get("tool_name", "")
    tool_input = payload.get("tool_input") or {}
    cwd = payload.get("cwd")
    if tool_name == "Bash":
        return decide_bash(tool_input.get("command", ""), state or LiveState(), Path(cwd or os.getcwd()))
    if tool_name in ("Edit", "Write", "NotebookEdit"):
        return decide_file(tool_name, tool_input, cwd)
    return None, ""


# ---------------------------------------------------------------- hook runner

def audit_path() -> Path:
    state_home = os.environ.get("XDG_STATE_HOME") or str(HOME / ".local" / "state")
    return Path(state_home) / "dexmart" / "guard.jsonl"


def audit(label: str, payload: object, decision: str, reason: str) -> None:
    """One JSON line per deny/ask: time, tool, decision, reason and the command's first word. Never raises."""
    try:
        data = payload if isinstance(payload, dict) else {}
        tool_input = data.get("tool_input") if isinstance(data.get("tool_input"), dict) else {}
        tool = str(data.get("tool_name", ""))
        if tool == "Bash":
            words = strip_wrappers(str(tool_input.get("command") or "").split())
            subject = Path(words[0]).name[:40] if words else ""
        else:
            subject = str(tool_input.get("file_path") or tool_input.get("notebook_path") or "")[:200]
        record = {"ts": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "guard": label, "tool": tool, "decision": decision,
                  "reason": reason[:300], "subject": subject.replace(str(HOME), "~")}
        path = audit_path()
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("a", encoding="utf-8") as fh:
            fh.write(json.dumps(record, ensure_ascii=False) + "\n")
    except Exception:
        pass


def emit(label: str, decision: str, reason: str) -> None:
    print(json.dumps({"hookSpecificOutput": {
        "hookEventName": "PreToolUse",
        "permissionDecision": decision,
        "permissionDecisionReason": f"[{label}] {reason}",
    }}))


def main(label: str = "can_guard") -> int:
    payload: object = None
    try:
        payload = json.load(sys.stdin)
        if not isinstance(payload, dict):
            raise ValueError("hook payload is not a JSON object")
        decision, reason = decide(payload)
    except Exception as exc:  # fail closed
        decision, reason = "ask", f"guard internal error ({type(exc).__name__}: {exc}); manual review required."
    if decision:
        emit(label, decision, reason)
        audit(label, payload, decision, reason)
    return 0


if __name__ == "__main__":
    sys.exit(main())
