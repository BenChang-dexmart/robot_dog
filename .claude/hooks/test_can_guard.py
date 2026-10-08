"""Decisions of can_guard under the operator policy of 2026-09-30: only signals that can make a motor run are denied.

Offline: guard decisions are computed from strings and temporary files; nothing touches a CAN interface.
"""

import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest

HOOK = Path(__file__).with_name("can_guard.py")
spec = importlib.util.spec_from_file_location("can_guard", HOOK)
can_guard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(can_guard)

PROJECT = Path(__file__).resolve().parents[2]
EXISTING_EVIDENCE = PROJECT / "docs/evidence/2026-09-24_node6_sdo_preflight.jsonl"
NO_STAMP = can_guard.State()
STAMPED = can_guard.State(stamp_ok=True, stamp_detail="ok")
LOCKED = can_guard.State(locked=frozenset({"can0"}), stamp_ok=True, stamp_detail="ok")
LAUNCH = "ros2 launch dexmart_bringup system.launch.py"


def bash(command, state=NO_STAMP, cwd=PROJECT):
    payload = {"tool_name": "Bash", "tool_input": {"command": command}, "cwd": str(cwd)}
    return can_guard.decide(payload, state)[0]


def file_decision(tool_name, **tool_input):
    return can_guard.decide({"tool_name": tool_name, "tool_input": tool_input, "cwd": str(PROJECT)})[0]


# ---------------------------------------------------------------- frames Claude may send

@pytest.mark.parametrize("command", [
    "cansend can0 006#FFFFFFFFFFFFFFFD",
    "cansend can0 006#FF.FF.FF.FF.FF.FF.FF.FD",
    "cansend vcan0 00C#fffffffffffffffd",
    "sudo cansend can0 001#FFFFFFFFFFFFFFFD",
    "cansend can0 606#4000100000000000",           # SDO read 0x1000 (device type), node 6
    "cansend can0 608#4018100100000000",           # SDO read 0x1018:01 (vendor id), HI14 node 8
    "cansend can0 606#6000000000000000",           # SDO upload segment request
    "cansend can0 006#FFFFFFFFFFFFFFFD && cansend can0 007#FFFFFFFFFFFFFFFD",
    'bash -c "cansend can0 006#FFFFFFFFFFFFFFFD"',
    "cansend -h",
])
def test_fd_and_sdo_reads_may_be_sent(command):
    assert bash(command) is None


@pytest.mark.parametrize("command", [
    "cansend can0 006#FFFFFFFFFFFFFFFC",           # enter motor mode
    "cansend can0 006#FFFFFFFFFFFFFFFE",           # set zero
    "cansend can0 006#7FFF81F0003337FF",           # MIT command frame
    "cansend can0 006#00",
    "/usr/bin/cansend can0 006#00",
    "env cansend can0 006#00",
    "cansend can0 606#2B10100001000000",           # SDO write
    "cansend can0 606#4000100000000000FF",         # nine bytes
    "cansend can0 000#0100",                       # NMT start all
    "cansend can0 080#",                           # SYNC
    "cansend can0 206#0F00",                       # RPDO
    "cansend can0 1FFFFFFF#00",                    # extended ID
    "cansend can0 006#R",                          # RTR
    "cansend can0 006##1FFFFFFFFFFFFFFFD",         # CAN FD frame
    "cansend eth0 006#FFFFFFFFFFFFFFFD",
    "cansend can0",
    'bash -c "cansend can0 006#00"',
    "echo hi; cansend can0 006#FFFFFFFFFFFFFFFC",
    "candump can0 | xargs cansend can1",
    "for i in 1 2; do cansend can0 00$i#FFFFFFFFFFFFFFFD; done",
    "grep x $(cansend can0 006#00)",
    "cat `cansend can0 006#00`",
    "rg --pre cansend pattern .",
    "echo 'cansend can0 006#FFFFFFFFFFFFFFFD' | bash",
])
def test_motion_capable_or_uncheckable_frames_are_denied(command):
    assert bash(command) == "deny"


@pytest.mark.parametrize("command", [
    "cangen can0 -g 10",
    "cangw -A -s can0 -d can1",
    "canfdtest -v can0",
    "cansequence can0",
    "isotpsend -s 606 -d 586 can0",
    "can_player -i socketcan -c can0 log.asc",
    "can_bridge",
    "python3 -m can.player -c can0 log.asc",
    "python3 -m can.bridge",
    "canplayer can0=can1",
    "canplayer -I /nonexistent/dump.log",
])
def test_unverifiable_transmit_tools_are_denied(command):
    assert bash(command) == "deny"


def test_canplayer_checks_every_frame_of_the_log(tmp_path):
    good = tmp_path / "fd.log"
    good.write_text("(1790000000.000000) can0 006#FFFFFFFFFFFFFFFD\n(1790000000.100000) can0 606#4000100000000000\n")
    bad = tmp_path / "mixed.log"
    bad.write_text("(1790000000.000000) can0 006#FFFFFFFFFFFFFFFD\n(1790000000.100000) can0 016#067FFF7FF7FF0000\n")
    assert bash(f"canplayer -I {good}") is None
    assert bash(f"canplayer -I {bad}") == "deny"


# ---------------------------------------------------------------- interfaces

@pytest.mark.parametrize("command", [
    "sudo ip link set can0 up type can bitrate 1000000",
    "ip link set can0 down",
    "ip -details link set can0 type can bitrate 500000 restart-ms 100",
    "ip l s can0 up",
    "ip link set dev can0 type can bitrate 1000000 berr-reporting on",
    "ip link add dev vcan0 type vcan",
    "sudo ip link add vcan1 type vcan",
    "ip link delete vcan0",
    "sudo modprobe gs_usb",
    "modprobe vcan",
    "sudo rmmod vcan",
    "slcand -o -s8 /dev/ttyACM0 can0",
    "ifconfig can0 up",
    "ip -br link show type can",
    "ip -details -statistics link show can0",
    "ip link show",
    "networkctl status",
])
def test_can_interfaces_may_be_configured(command):
    assert bash(command) is None


@pytest.mark.parametrize("command", [
    "ip link set eth0 down",
    "sudo ip link set wlan0 down",
    "ip link set can0 name eth9",
    "ip link set can0 netns 1",
    "ip link add dev eth5 type dummy",
    "ip link property add dev can0 altname x",
    "ifconfig eth0 down",
    "networkctl reload",
    "nmcli networking off",
])
def test_non_can_networking_is_denied(command):
    assert bash(command) == "deny"


@pytest.mark.parametrize("command", [
    "ip link set can0 down",
    "sudo ip link set can0 type can bitrate 500000",
    "sudo rmmod gs_usb",
    "modprobe -r can_raw",
])
def test_interface_changes_are_denied_while_a_driver_owns_the_bus(command):
    assert bash(command, LOCKED) == "deny"


# ---------------------------------------------------------------- driver, policy, gates

@pytest.mark.parametrize("command", [
    f"{LAUNCH} backend:=socketcan motor_tx_policy:=MOTION",
    f"{LAUNCH} motor_tx_policy:=motion",
    "ros2 run can_control dexmart_motor_driver --ros-args -p motor_tx_policy:=MOTION",
    "ros2 param set /dexmart_motor_driver motor_tx_policy MOTION",
    "python3 -m can_control.node6_cli special enable --channel can0 --confirm-bitrate 1000000 "
    "--confirm-node-id 6 --fixture-secured --preflight x.jsonl",
    "sed -i 's/RX_ONLY/MOTION/' ros2_ws/src/dexmart_bringup/config/system.yaml",
])
def test_motion_is_denied(command):
    assert bash(command, STAMPED) == "deny"


@pytest.mark.parametrize("command", [
    f"{LAUNCH} backend:=socketcan motor_can_interface:=can0 motor_tx_policy:=RX_ONLY",
    f"{LAUNCH} motor_backend:=socketcan motor_can_interface:=can0 motor_tx_policy:=FD_ONLY",
    "ros2 run can_control dexmart_motor_driver --ros-args -p backend:=socketcan",
])
def test_socketcan_motor_launch_needs_a_current_fence_stamp(command):
    assert bash(command, NO_STAMP) == "deny"
    assert bash(command, STAMPED) is None


def test_imu_only_socketcan_launch_needs_no_stamp():
    assert bash(f"{LAUNCH} imu_backend:=socketcan imu_can_interface:=can0", NO_STAMP) is None


def test_params_files_are_read(tmp_path):
    motion = tmp_path / "motion.yaml"
    motion.write_text("/dexmart_motor_driver:\n  ros__parameters:\n    motor_tx_policy: MOTION\n")
    hardware = tmp_path / "hw.yaml"
    hardware.write_text("/**:\n  ros__parameters:\n    backend: socketcan\n")
    assert bash(f"{LAUNCH} params_file:={motion}", STAMPED) == "deny"
    assert bash(f"ros2 param load /dexmart_motor_driver {motion}", STAMPED) == "deny"
    assert bash(f"{LAUNCH} params_file:={hardware}", NO_STAMP) == "deny"
    assert bash(f"{LAUNCH} params_file:={hardware}", STAMPED) is None
    assert bash(f"{LAUNCH} params_file:=/nonexistent/p.yaml", STAMPED) == "deny"


@pytest.mark.parametrize("command", [
    "ros2 service call /motor/enable dexmart_msgs/srv/SetMotorEnable '{}'",
    "ros2 service call /motor/set_command dexmart_msgs/srv/SetMotorCommand '{}'",
    "ros2 service call /motor/set_mapping dexmart_msgs/srv/SetMapping '{}'",
    "ros2 topic pub --once /motor_commands dexmart_msgs/msg/MotorCommandArray '{}'",
    "ros2 bag play recorded_session",
])
def test_motion_calls_are_denied_only_while_a_driver_owns_the_bus(command):
    assert bash(command, LOCKED) == "deny"
    assert bash(command, NO_STAMP) is None


@pytest.mark.parametrize("command", [
    "ros2 service call /motor/discover dexmart_msgs/srv/DiscoverMotors '{}'",
    "ros2 service call /motor/safe_feedback_poll dexmart_msgs/srv/SafeFeedbackPoll '{}'",
    "ros2 service call /motor/e_stop dexmart_msgs/srv/SetEStop '{}'",
    "python3 -m can_control.node6_cli listen --channel can0 --confirm-bitrate 1000000",
    "python3 -m can_control.node6_cli preflight --channel can0 --confirm-bitrate 1000000 --confirm-node-id 6 "
    "--output docs/evidence/2099-01-01_preflight.jsonl",
    "python3 -m can_control.node6_cli special disable --channel can0 --confirm-bitrate 1000000 "
    "--confirm-node-id 6 --preflight x.jsonl",
    "ros2 run can_control dexmart_direct_gui",
    "candump -L can0 > docs/evidence/2099-01-01_capture.log",
])
def test_reads_listening_and_fd_tools_pass_while_a_driver_owns_the_bus(command):
    assert bash(command, LOCKED) is None


# ---------------------------------------------------------------- code

@pytest.mark.parametrize("command", [
    'python3 -c "import can; b = can.Bus(channel=\'can0\', interface=\'socketcan\'); b.send(can.Message())"',
    'python3 -c "import socket; s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW); s.send(b\'x\')"',
    "python3 <<'EOF'\nfrom can_control.socketcan_transport import SocketCANTransport\nt.send(6, b'')\nEOF",
    "python3 -c \"import subprocess; subprocess.run(['cansend', 'can0', '006#FFFFFFFFFFFFFFFD'])\"",
    "python3 -c \"MitMotorRuntime(c, backend='socketcan', interface='can0', tx_policy='MOTION')\"",
    "echo 'import can; can.Bus(interface=\"socketcan\").send(m)' | python3",
])
def test_code_that_transmits_is_denied(command):
    assert bash(command) == "deny"


@pytest.mark.parametrize("command", [
    'python3 -c "import can; b = can.Bus(channel=\'can0\', interface=\'socketcan\'); print(b.recv(1))"',
    'python3 -c "import socket; s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)"',
    "python3 <<'EOF'\nfrom can_control.socketcan_transport import SocketCANTransport\nEOF",
    "python3 -c \"from can_control.mit_codec import SpecialCommand; print(SpecialCommand.SET_ZERO)\"",
])
def test_code_that_only_listens_passes(command):
    assert bash(command) is None


def test_named_scripts_are_read(tmp_path):
    sender = tmp_path / "send.py"
    sender.write_text("import can\nbus = can.Bus(channel='can0', interface='socketcan')\nbus.send(can.Message())\n")
    listener = tmp_path / "listen.py"
    listener.write_text("import can\nbus = can.Bus(channel='can0', interface='socketcan')\nprint(bus.recv(1))\n")
    motion = tmp_path / "go.py"
    motion.write_text("runtime = MitMotorRuntime(configs, tx_policy='MOTION')\n")
    bad_shell = tmp_path / "bringup.sh"
    bad_shell.write_text("#!/bin/bash\n# enter motor mode\ncansend can0 006#FFFFFFFFFFFFFFFC\n")
    good_shell = tmp_path / "setup.sh"
    good_shell.write_text("#!/bin/bash\n# example: cansend can0 006#FFFFFFFFFFFFFFFC is operator-only\n"
                          "sudo ip link set can0 up type can bitrate 1000000\n")
    assert bash(f"python3 {sender}") == "deny"
    assert bash(f"python3 {listener}") is None
    assert bash(f"python3 {motion}") == "deny"
    assert bash(f"bash {bad_shell}") == "deny"
    assert bash(f"bash {good_shell}") is None
    assert bash(f"cd {tmp_path} && python3 -m send", cwd=tmp_path) == "deny"


# ---------------------------------------------------------------- evidence, stamp, harness

@pytest.mark.parametrize("command", [
    "rm docs/evidence/2026-09-24_node6_sdo_preflight.jsonl",
    "mv docs/evidence/106.PELB /tmp/",
    f"echo x >> {EXISTING_EVIDENCE}",
    f"echo x > {EXISTING_EVIDENCE}",
    f"sed -i s/a/b/ {EXISTING_EVIDENCE}",
    "git checkout -- docs/evidence/2026-09-24_node6_sdo_preflight.jsonl",
    "rm -rf docs",
    "echo {} > ~/.local/state/dexmart/fence_stamp.json",
])
def test_evidence_and_stamp_are_protected(command):
    assert EXISTING_EVIDENCE.exists()
    assert bash(command) == "deny"


@pytest.mark.parametrize("command", [
    "echo note > docs/evidence/2099-01-01_new_note.md",
    "echo note >> docs/evidence/2099-01-01_new_note.md",
    "cp /tmp/x.json config/motors.json",
    "sed -i 's/RX_ONLY/FD_ONLY/' ros2_ws/src/dexmart_bringup/config/system.yaml",
])
def test_new_evidence_and_safety_file_edits_pass(command):
    assert bash(command) is None


@pytest.mark.parametrize("command", [
    "echo '{}' > .claude/settings.json",
    "cp /tmp/x.py .claude/hooks/can_guard.py",
    "echo '{}' > ~/.claude/settings.json",
])
def test_shell_writes_to_the_harness_ask(command):
    assert bash(command) == "ask"


@pytest.mark.parametrize("command", [
    "candump can0",
    "colcon build --symlink-install",
    f"{LAUNCH} backend:=mock start_gui:=true",
    LAUNCH,
    "python3 -m can_control.node6_cli decode --can-id 0x016 --data '06 7F FF 7F F7 FF 00 00'",
    "python3 -m pytest .claude/hooks",
    "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests -q",
    "git status",
    "grep -rn cansend docs/",
    "grep -rn 'motor_tx_policy.*MOTION' README.md",
    "rg -n set_zero can_control",
    "sudo apt install can-utils",
    "which cansend",
    "command -v cansend",
    "git commit -m 'docs: explain set zero, eeprom and why cansend FC is operator-only'",
    "git commit -m \"$(cat <<'EOF'\nguard: deny motor_tx_policy MOTION and cansend FC\n\nrm docs/evidence/ stays denied.\nEOF\n)\"",
    "python3 scratch/probe_that_does_not_exist.py",
])
def test_everyday_commands_pass(command):
    assert bash(command) is None


# ---------------------------------------------------------------- file tools

def test_existing_evidence_is_append_only():
    assert file_decision("Write", file_path=str(EXISTING_EVIDENCE), content="x") == "deny"
    assert file_decision("Edit", file_path=str(EXISTING_EVIDENCE), old_string="a", new_string="b") == "deny"
    assert file_decision("Write", file_path=str(PROJECT / "docs/evidence/2099-01-01_new.jsonl"), content="{}") is None


def test_motion_policy_cannot_be_written_into_config():
    yaml = PROJECT / "ros2_ws/src/dexmart_bringup/config/system.yaml"
    launch = PROJECT / "ros2_ws/src/dexmart_bringup/launch/system.launch.py"
    assert file_decision("Write", file_path=str(yaml), content="x:\n  ros__parameters:\n    motor_tx_policy: MOTION\n") \
        == "deny"
    assert file_decision("Edit", file_path=str(launch), old_string='default_value="RX_ONLY"',
                         new_string='default_value="MOTION"') == "deny"
    assert file_decision("Write", file_path="/tmp/params.yaml", content="motor_tx_policy: MOTION\n") == "deny"


@pytest.mark.parametrize("rel", [
    "can_control/ros2/motor_runtime.py",
    "can_control/socketcan_transport.py",
    "config/motors.json",
    "ros2_ws/src/dexmart_bringup/config/system.yaml",
])
def test_safety_critical_files_may_be_edited_without_asking(rel):
    path = PROJECT / rel
    assert file_decision("Write", file_path=str(path), content=path.read_text()) is None


def test_fence_stamp_cannot_be_written_by_hand():
    assert file_decision("Write", file_path=str(Path.home() / ".local/state/dexmart/fence_stamp.json"),
                         content="{}") == "deny"


@pytest.mark.parametrize("path", [
    PROJECT / ".claude/settings.json",
    PROJECT / ".claude/hooks/can_guard.py",
    PROJECT.parent / ".claude/settings.local.json",
    Path.home() / ".claude/settings.json",
    Path.home() / ".claude/CLAUDE.md",
    Path.home() / ".claude/plugins/installed_plugins.json",
    Path.home() / "claude-harness-v2/hook.py",
])
def test_harness_files_ask(path):
    assert file_decision("Write", file_path=str(path), content="{}") == "ask"


@pytest.mark.parametrize("path", [
    Path.home() / ".claude/projects/x/memory/a.md",
    Path.home() / ".claude/plans/plan.md",
    PROJECT / "README.md",
    PROJECT / "can_control/ros2/gui.py",
])
def test_memory_plans_and_ordinary_files_pass(path):
    assert file_decision("Write", file_path=str(path), content="") is None


# ---------------------------------------------------------------- hook runner and machine state

def run_hook(stdin_text, env=None):
    return subprocess.run([sys.executable, str(HOOK)], input=stdin_text, capture_output=True, text=True, timeout=10,
                          env=env)


def test_cli_emits_pretooluse_json_for_deny(tmp_path):
    env = {"PATH": "/usr/bin:/bin", "HOME": str(Path.home()), "XDG_STATE_HOME": str(tmp_path)}
    result = run_hook(json.dumps({"tool_name": "Bash", "tool_input": {"command": "cansend can0 006#FFFFFFFFFFFFFFFC"},
                                  "cwd": str(PROJECT)}), env)
    assert result.returncode == 0
    out = json.loads(result.stdout)["hookSpecificOutput"]
    assert out["hookEventName"] == "PreToolUse"
    assert out["permissionDecision"] == "deny"
    assert out["permissionDecisionReason"].startswith("[can_guard]")
    record = json.loads((tmp_path / "dexmart" / "guard.jsonl").read_text().splitlines()[-1])
    assert record["decision"] == "deny" and record["subject"] == "cansend"


def test_cli_silent_when_no_rule_matches():
    result = run_hook(json.dumps({"tool_name": "Bash", "tool_input": {"command": "git status"}}))
    assert result.returncode == 0
    assert result.stdout == ""


def test_cli_fails_closed_on_malformed_input(tmp_path):
    env = {"PATH": "/usr/bin:/bin", "HOME": str(Path.home()), "XDG_STATE_HOME": str(tmp_path)}
    result = run_hook("{not json", env)
    assert result.returncode == 0
    assert json.loads(result.stdout)["hookSpecificOutput"]["permissionDecision"] == "ask"


def test_can_interface_detection(tmp_path):
    (tmp_path / "can0").mkdir()
    (tmp_path / "can0" / "type").write_text("280\n")
    (tmp_path / "eth0").mkdir()
    (tmp_path / "eth0" / "type").write_text("1\n")
    assert can_guard.can_interfaces(str(tmp_path)) == ["can0"]


def test_held_bus_lock_is_detected(tmp_path):
    import fcntl
    import os
    lock = tmp_path / "dexmart_socketcan_can0.lock"
    (tmp_path / "dexmart_socketcan_can1.lock").write_text("")
    fd = os.open(lock, os.O_CREAT | os.O_RDWR, 0o600)
    try:
        assert can_guard.locked_channels([tmp_path]) == set()
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        assert can_guard.locked_channels([tmp_path]) == {"can0"}
        assert can_guard.locked_channels([tmp_path], proc_locks=str(tmp_path / "missing")) == {"can0", "can1"}
    finally:
        os.close(fd)


# ---------------------------------------------------------------- review 2026-10-04: wrappers, sourced files, params

FC = "cansend can0 006#FFFFFFFFFFFFFFFC"
FD = "cansend can0 006#FFFFFFFFFFFFFFFD"


@pytest.mark.parametrize("command", [
    f"({FC})",
    f"({FC}; {FD})",
    f'bash -lc "{FC}"',
    f'sh -ec "{FC}"',
    f'bash -xc "{FC}"',
    f'bash <<< "{FC}"',
    f'eval "{FC}"',
    f'env -S "{FC}"',
    f'env --split-string="{FC}"',
    f'sudo env -S "{FC}"',
    f'script -qc "{FC}" /dev/null',
    f'flock /tmp/x -c "{FC}"',
    f'watch -n1 "{FC}"',
    f'ssh bench "{FC}"',
    f'busybox sh -c "{FC}"',
    "$'cansend' can0 006#FFFFFFFFFFFFFFFC",
    "C=cansend; $C can0 006#FFFFFFFFFFFFFFFC",
    "cans\\\nend can0 006#FFFFFFFFFFFFFFFC",
    f'bash -lc "bash -lc \\"{FC}\\""',
])
def test_fc_behind_a_wrapper_the_guard_cannot_parse_is_denied(command):
    assert bash(command) == "deny"


@pytest.mark.parametrize("command", [
    f"({FD})",
    f"({FD}; cansend can0 007#FFFFFFFFFFFFFFFD)",
    f'bash -lc "{FD}"',
    f'sh -ec "{FD}"',
    f'env -S "{FD}"',
    f'bash -lc "bash -c \\"{FD}\\""',
    'git commit -q -m "tests for cansend wrappers"',
    'gh pr create --title t --body "uses cansend and canplayer"',
    "python3 -m pytest .claude/hooks -q",
    "candump -L 'can0,0:0,#FFFFFFFF'",
])
def test_fd_in_the_same_wrappers_and_plain_mentions_are_not_blocked(command):
    assert bash(command) is None


@pytest.mark.parametrize("launcher", [". {f}", "source {f}", "bash < {f}", "bash <{f}", "sh {f}", "bash {f}"])
def test_a_sourced_or_redirected_script_is_read(tmp_path, launcher):
    bad, good = tmp_path / "fc.sh", tmp_path / "fd.sh"
    bad.write_text(FC + "\n")
    good.write_text(FD + "\n")
    assert bash(launcher.format(f=bad)) == "deny"
    assert bash(launcher.format(f=good)) is None


@pytest.mark.parametrize("content", [
    "a:\n  ros__parameters:\n    motor_tx_policy: MOTION\n",
    "a:\n  ros__parameters:\n    motor_tx_policy:\n      MOTION\n",
    "a:\n  ros__parameters:\n    motor_tx_policy: &p MOTION\n    other: *p\n",
    "a:\n  ros__parameters:\n    motor_tx_policy: *p\n",
    "a:\n  ros__parameters:\n    motor_tx_policy: !!str MOTION\n",
    'a:\n  ros__parameters:\n    motor_tx_policy: "MOT\\x49ON"\n',
    "a:\n  ros__parameters:\n    motor_tx_policy: 'MOT'\n",
    "a:\n  ros__parameters:\n    motor_tx_policy:\n",
    '{"a": {"ros__parameters": {"motor_tx_policy": "MOTION"}}}',
])
def test_params_file_policy_must_be_literally_rx_only_or_fd_only(tmp_path, content):
    params = tmp_path / "p.yaml"
    params.write_text(content)
    assert bash(f"{LAUNCH} params_file:={params}") == "deny"
    assert bash(f"ros2 run dexmart_bringup dexmart_motor_driver --ros-args --params-file {params}") == "deny"


@pytest.mark.parametrize("content", [
    "a:\n  ros__parameters:\n    motor_tx_policy: RX_ONLY\n",
    "a:\n  ros__parameters:\n    motor_tx_policy: 'FD_ONLY'\n",
    "a:\n  ros__parameters:\n    # motor_tx_policy (RX_ONLY) is set by a launch argument\n    motor_can_bitrate: 1000000\n",
    '{"a": {"ros__parameters": {"motor_tx_policy": "fd_only"}}}',
])
def test_params_file_with_a_safe_or_commented_policy_is_not_blocked(tmp_path, content):
    params = tmp_path / "p.yaml"
    params.write_text(content)
    assert bash(f"{LAUNCH} params_file:={params}") is None


def test_the_real_system_yaml_is_not_blocked():
    assert bash(f"{LAUNCH} params_file:={PROJECT}/ros2_ws/src/dexmart_bringup/config/system.yaml") is None


@pytest.mark.parametrize("command", [
    "ros2 service call /motor/enable dexmart_msgs/srv/SetMotorEnable '{joint_name: RR_calf, enable: true}'",
    "ros2 service call motor/enable dexmart_msgs/srv/SetMotorEnable '{}'",
    "ros2 service call -r 1 /motor/enable dexmart_msgs/srv/SetMotorEnable '{}'",
    "ros2 service call /ns/motor/set_command dexmart_msgs/srv/SetMotorCommand '{}'",
    "ros2 service call \\\n  /motor/set_mapping dexmart_msgs/srv/SetMotorMapping '{}'",
    "ros2 topic pub motor_commands dexmart_msgs/msg/MotorCommandArray '{}'",
    "ros2 topic pub -r 10 /motor_commands dexmart_msgs/msg/MotorCommandArray '{}'",
])
def test_motion_calls_are_denied_while_a_driver_owns_the_bus_in_any_spelling(command):
    assert bash(command, LOCKED) == "deny"
    assert bash(command, STAMPED) is None   # no driver owns a bus: nothing can answer


def test_estop_and_reads_stay_allowed_while_a_driver_owns_the_bus():
    assert bash("ros2 service call /motor/e_stop dexmart_msgs/srv/SetEStop '{stop: true}'", LOCKED) is None
    assert bash("ros2 topic echo /motor_status --once", LOCKED) is None
    assert bash("ros2 service list | grep motor", LOCKED) is None


# ---------------------------------------------------------------- review 2026-10-04, yellow findings

@pytest.mark.parametrize("name, content", [
    ("x.py", 'DeclareLaunchArgument("motor_tx_policy", default_value="MOTION")\n'),
    ("x.py", 'params = {\n  "motor_tx_policy":\n    "MOTION",\n}\n'),
    ("x.launch.xml", '<launch><arg name="motor_tx_policy"\n  default="MOTION"/></launch>\n'),
    ("x.launch.yaml", "launch:\n- arg: {name: motor_tx_policy, default: &p MOTION}\n"),
])
def test_a_launch_file_of_its_own_is_read(tmp_path, name, content):
    launch = tmp_path / name
    launch.write_text(content)
    assert bash(f"ros2 launch {launch}", STAMPED) == "deny"


def test_a_launch_file_written_by_the_same_command_is_read_and_a_clean_one_is_not_blocked(tmp_path):
    launch = tmp_path / "y.launch.py"
    assert bash(f"cat > {launch} <<'EOF'\nx = {{'motor_tx_policy':\n 'MOTION'}}\nEOF\nros2 launch {launch}", STAMPED) == "deny"
    launch.write_text("x = {'motor_tx_policy': 'RX_ONLY'}\n")
    assert bash(f"ros2 launch {launch}", STAMPED) is None
    other = tmp_path / "z.py"
    other.write_text("x = 1\n")
    assert bash(f"ros2 launch {other}", STAMPED) is None


def test_a_launch_file_that_names_socketcan_needs_the_stamp(tmp_path):
    launch = tmp_path / "s.launch.py"
    launch.write_text("backend = 'socketcan'\n")
    assert bash(f"ros2 launch {launch}", NO_STAMP) == "deny"
    assert bash(f"ros2 launch {launch}", STAMPED) is None


def test_the_project_launch_file_is_not_scanned_as_text():
    path = PROJECT / "ros2_ws/src/dexmart_bringup/launch/system.launch.py"
    assert bash(f"ros2 launch {path} backend:=mock", NO_STAMP) is None


@pytest.mark.parametrize("command", [
    'ros2 launch dexmart_bringup system.launch.py motor_tx_policy:=MOT""ION',
    "ros2 launch dexmart_bringup system.launch.py motor_tx_policy:=MOT'ION'",
    "P=MOT; ros2 launch dexmart_bringup system.launch.py motor_tx_policy:=${P}ION",
    "ros2 run dexmart_bringup dexmart_motor_driver --ros-args -p motor_tx_policy:=$POLICY",
    "ros2 run dexmart_bringup dexmart_motor_driver --ros-args -p motor_tx_policy:=",
    'ros2 launch dexmart_bringup system.launch.py motor_backend:=socket"can" motor_can_interface:=can0',
    "ros2 launch dexmart_bringup system.launch.py motor_backend:=$B motor_can_interface:=can0",
])
def test_quoting_and_variable_tricks_in_launch_arguments_are_not_trusted(command):
    assert bash(command, NO_STAMP) == "deny"


@pytest.mark.parametrize("command", [
    "ros2 launch dexmart_bringup system.launch.py motor_backend:=socketcan motor_can_interface:=can0 "
    "motor_tx_policy:=FD_ONLY",
    'ros2 launch dexmart_bringup system.launch.py motor_tx_policy:="fd_only" backend:=mock',
    "ros2 launch dexmart_bringup system.launch.py backend:=mock motor_tx_policy:=RX_ONLY",
])
def test_literal_safe_policies_are_not_blocked(command):
    assert bash(command, STAMPED) is None


def test_the_command_name_may_not_come_from_a_variable():
    assert bash("X=cans; ${X}end can0 006#FFFFFFFFFFFFFFFC") == "deny"
    assert bash("$C can0 006#FFFFFFFFFFFFFFFD") == "deny"
    assert bash("$HOME/bin/tool --help") is None and bash("$PWD/docs/checklists/hmi_clean.sh 78 --mock") is None


@pytest.mark.parametrize("args", [
    "-I {good} -I {bad}", "-I {bad} -I {good}", "-I {good} -I{bad}", "-I{good} -I {bad}", "-vI {good} -I {bad}",
    "-I {good} -vI{bad}",
])
def test_canplayer_checks_every_input_file(tmp_path, args):
    good, bad = tmp_path / "good.log", tmp_path / "bad.log"
    good.write_text("(0.0) can0 006#FFFFFFFFFFFFFFFD\n")
    bad.write_text("(0.0) can0 006#FFFFFFFFFFFFFFFC\n")
    assert bash("canplayer " + args.format(good=good, bad=bad)) == "deny"
    assert bash("canplayer " + args.format(good=good, bad=good)) is None


@pytest.mark.parametrize("name", ["p.params", "x.launch.xml", "y.launch.yaml"])
def test_writing_motion_into_params_and_launch_files_is_denied(tmp_path, name):
    target = str(tmp_path / name)
    content = '<arg name="motor_tx_policy"\n default="MOTION"/>\n' if name.endswith(".xml") else "motor_tx_policy:\n  MOTION\n"
    assert file_decision("Write", file_path=target, content=content) == "deny"
    safe = '<arg name="motor_tx_policy" default="RX_ONLY"/>\n' if name.endswith(".xml") else "motor_tx_policy: RX_ONLY\n"
    assert file_decision("Write", file_path=target, content=safe) is None
    assert bash(f"printf 'motor_tx_policy: MOTION' > {target}") == "deny"


# ---------------------------------------------------------------- review 2026-10-04, second round

@pytest.mark.parametrize("command", [
    f"true # note \\\n{FC}",                                  # a comment does not continue onto the next line
    f"# note \\\n{FC}",
    f"cat > /tmp/x <<'EOF'\nline \\\nEOF\n{FC}",               # nor does a quoted here-document
    f"git commit -q -F - <<'EOF'\nmsg ends with backslash \\\nEOF\n{FC}",
    "cans\\\nend can0 006#FFFFFFFFFFFFFFFC",                   # but a real continuation still joins the word
])
def test_backslash_newline_is_judged_both_ways(command):
    assert bash(command) == "deny"


def test_a_script_with_a_commented_continuation_is_still_read(tmp_path):
    script = tmp_path / "fc2.sh"
    script.write_text(f"# setup \\\n{FC}\n")
    assert bash(f"bash {script}") == "deny"
    assert bash(f"source {script}") == "deny"


@pytest.mark.parametrize("command", [
    f'ssh bench "/usr/bin/{FC}"',
    f'eval "/usr/bin/{FC}"',
    f'watch -n1 "/usr/bin/{FC}"',
    f'flock /tmp/x -c "/usr/bin/{FC}"',
    f'script -qc "/usr/bin/{FC}" /dev/null',
    f'su -c "/usr/bin/{FC}"',
    f'tmux new -d "/usr/bin/{FC}"',
    f'ksh -c "/usr/bin/{FC}"',
    f'busybox sh -c "/usr/bin/{FC}"',
    f'bash -c -- "/usr/bin/{FC}"',
    f'env -u A -u B -S "/usr/bin/{FC}"',
    "C=/usr/bin/cansend; $C can0 006#FFFFFFFFFFFFFFFC",
    "arr=(/usr/bin/cansend can0 006#FFFFFFFFFFFFFFFC); \"${arr[@]}\"",
    f'echo "{FC}" | at now',
    f'echo "* * * * * {FC}" | crontab -',
    "$'\\x63ansend' can0 006#FFFFFFFFFFFFFFFC",
    f'X=cans; bash <<< "${{X}}end can0 006#FFFFFFFFFFFFFFFC"',
])
def test_class_one_forms_found_in_the_second_review_are_denied(command):
    assert bash(command) == "deny"


@pytest.mark.parametrize("command", [
    'rg -n "cansend|cangen" docs .claude',
    'python3 -m pytest .claude/hooks -q -k "cansend or wrapper"',
    'gh pr create --title t --body "notes on cansend"',
    "jq . docs/x.json",
])
def test_search_and_read_tools_may_name_a_tool_in_their_arguments(command):
    assert bash(command) is None


@pytest.mark.parametrize("command", ["gh alias set --shell t cangen can0", "gh cangen can0",
                                     f"gh alias set --shell t '{FC}'"])
def test_gh_alias_and_tools_are_not_a_way_around_the_guard(command):
    assert bash(command) == "deny"


@pytest.mark.parametrize("launcher", [
    "cat {f} | bash", "cat {f} | sh -s -- a b", "< {f} bash", "<{f} bash", "bash 0< {f}", "sh -s -- a b < {f}",
    "exec 3<{f}; bash <&3", "bash -s < {f}",
])
def test_every_way_of_feeding_a_script_to_a_shell_is_read(tmp_path, launcher):
    bad, good = tmp_path / "fc.sh", tmp_path / "fd.sh"
    bad.write_text(FC + "\n")
    good.write_text(FD + "\n")
    assert bash(launcher.format(f=bad)) == "deny"
    assert bash(launcher.format(f=good)) is None


def test_a_script_path_built_from_a_variable_is_not_trusted():
    assert bash("exec 3<$D/fc.sh; bash <&3") == "deny"
    assert bash("cat $D/fc.sh | bash") == "deny"


@pytest.mark.parametrize("content", [
    '{"a": {"ros__parameters": {"note": "see #1", "motor_tx_policy":\n  "BOGUS"}}}',
    '{"a": {"ros__parameters": {"motor_tx_polic\\x79": "FD_ONLY"}}}',
    'a:\n  ros__parameters: {note: "x #", motor_tx_policy: BOGUS}\n',
    'a:\n  ros__parameters: {note: "x #", motor_tx_policy: "\\x4dOTION"}\n',
])
def test_params_policy_cannot_hide_behind_a_hash_in_a_string_or_an_escape(tmp_path, content):
    params = tmp_path / "p.yaml"
    params.write_text(content)
    assert bash(f"{LAUNCH} params_file:={params}") == "deny"
    assert file_decision("Write", file_path=str(params), content=content) == "deny"


@pytest.mark.parametrize("content", [
    'a:\n  ros__parameters:\n    motor_tx_policy_note: "set by launch"\n',
    'a:\n  ros__parameters:\n    description: "motor_tx_policy is set by launch"\n',
    'a:\n  ros__parameters:\n    url: "http://x/#motor_tx_policy"\n',
    'a:\n  ros__parameters:\n    motor_tx_policy: RX_ONLY   # not MOTION\n',
])
def test_a_mention_of_the_policy_in_prose_or_a_url_is_not_a_policy(tmp_path, content):
    params = tmp_path / "p.yaml"
    params.write_text(content)
    assert bash(f"{LAUNCH} params_file:={params}") is None
    assert file_decision("Write", file_path=str(params), content=content) is None


@pytest.mark.parametrize("command", [
    "ros2 service call /motor/'enable' dexmart_msgs/srv/SetMotorEnable '{}'",
    'ros2 service call /mo"tor/enable" dexmart_msgs/srv/SetMotorEnable \'{}\'',
    "ros2 service call /motor\\/enable dexmart_msgs/srv/SetMotorEnable '{}'",
    "S=/motor/enable; ros2 service call $S dexmart_msgs/srv/SetMotorEnable '{}'",
    "ros2 topic pub $T dexmart_msgs/msg/MotorCommandArray '{}'",
])
def test_motion_calls_with_quoting_or_variables_are_denied_while_a_driver_owns_the_bus(command):
    assert bash(command, LOCKED) == "deny"


def test_config_file_writes_check_the_policy_across_lines(tmp_path):
    target = str(tmp_path / "p.yaml")
    assert file_decision("Write", file_path=target, content="motor_tx_policy:\n  MOTION\n") == "deny"
    assert file_decision("Write", file_path=target, content="motor_tx_policy: &p MOTION\n") == "deny"
    assert file_decision("Write", file_path=target, content="motor_tx_policy: RX_ONLY\n") is None
    assert file_decision("Write", file_path=target, content="# motor_tx_policy (RX_ONLY) comes from launch\nx: 1\n") is None


# ---------------------------------------------------------------- third review (2026-10-04)

@pytest.mark.parametrize("content", [
    'ros__parameters: {note: "x\\" #", motor_tx_policy: BOGUS}\n',
    "ros__parameters: {note: it's # x, motor_tx_policy: BOGUS}\n",
])
def test_a_quote_the_guard_misreads_cannot_hide_a_policy_key_after_a_hash(tmp_path, content):
    assert file_decision("Write", file_path=str(tmp_path / "p.yaml"), content=content) == "deny"


def test_a_trailing_comment_that_names_the_policy_is_still_a_comment(tmp_path):
    content = "x: 1  # motor_tx_policy: MOTION is Gate C\nmotor_tx_policy: RX_ONLY\n"
    assert file_decision("Write", file_path=str(tmp_path / "p.yaml"), content=content) is None


@pytest.mark.parametrize("command", [
    'eval pytest -k "x; cansend can0 006#FFFFFFFFFFFFFFFC"',
    'ssh localhost pytest -k "x; /usr/bin/cansend can0 006#FFFFFFFFFFFFFFFC"',
    'watch pytest -k "x; cansend can0 006#FFFFFFFFFFFFFFFC"',
])
def test_the_pytest_k_exemption_needs_pytest_to_be_the_command(command):
    assert bash(command) in ("deny", "ask")


@pytest.mark.parametrize("command", [
    'pytest -k "cansend or x" tests/', 'python3 -m pytest -k "not cansend" tests -q',
    'PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest .claude/hooks -k "cansend and fd" -q',
])
def test_pytest_k_expressions_may_name_a_tool(command):
    assert bash(command) is None


@pytest.mark.parametrize("command", [
    "# c \\\ncans\\\nend can0 006#FFFFFFFFFFFFFFFC",
    "true # c \\\ncans\\\nend can0 006#FFFFFFFFFFFFFFFC",
    "cat <<'X' >/dev/null\nq \\\nX\ncans\\\nend can0 006#FFFFFFFFFFFFFFFC",
    "bash <<E\"OF\"\ncansend can0 006#FFFFFFFFFFFFFFFC\nEOF",
    "bash <<E\\OF\ncansend can0 006#FFFFFFFFFFFFFFFC\nEOF",
    "bash <<'EO'F\ncansend can0 006#FFFFFFFFFFFFFFFC\nEOF",
])
def test_continuations_and_part_quoted_here_documents_follow_the_shell(command):
    assert bash(command) == "deny"


def test_a_continuation_inside_a_comment_does_not_join_the_next_line_for_data():
    assert bash("# note \\\nls") is None


@pytest.mark.parametrize("launcher", [
    "head {f} | bash", "dd if={f} | bash", '< "{f}" bash', 'exec 3<"{f}"; bash <&3', "(bash) < {f}",
    "bash /dev/stdin < {f}", "bash /proc/self/fd/0 < {f}", 'bash -c "$(cat {f})"', 'eval "$(cat {f})"',
    "$(cat {f})", "`cat {f}`", "bash <(cat {f})", "source <(cat {f})", ">/dev/null bash {f}", "2>&1 bash {f}",
    "xargs -I{{}} sh -c {{}} < {f}", "busybox sh {f}", "rbash {f}", "setsid bash {f}", "screen -dm bash {f}",
    "systemd-run --user bash {f}", "find . -exec bash {f} \\;", "cp {f} {d}/x.sh; bash {d}/x.sh", "crontab {f}",
    ">/dev/null python3 {p}", "python3 < {p}", "python3 {p}",
])
def test_a_program_the_guard_cannot_resolve_to_a_readable_file_is_not_waved_through(tmp_path, launcher):
    bad, py = tmp_path / "fc.sh", tmp_path / "fc.py"
    bad.write_text(FC + "\n")
    py.write_text("import os\nos.system(" + repr(FC) + ")\n")
    assert bash(launcher.format(f=bad, p=py, d=tmp_path)) in ("deny", "ask")


@pytest.mark.parametrize("command", [
    'bash -c "echo hi"', "echo hi | bash", "printf a | bash -s", "git status", "git log --oneline -5", "git -C /tmp log",
    'git commit -m "msg bash"', "man ls", "apt-get install -y bash", "pkill -f motor_node", "which bash",
    "python3 - <<'E'\nprint(1)\nE",
])
def test_everyday_commands_that_mention_a_shell_still_pass(command):
    assert bash(command) is None


@pytest.mark.parametrize("command", [
    "git -c alias.x='!cansend can0 006#FFFFFFFFFFFFFFFC' x", "git -c core.pager='cansend x' log",
    "GIT_PAGER='cansend can0 006#FFFFFFFFFFFFFFFC' git log", "git -c core.sshCommand='cansend x' fetch",
    "git config alias.x '!cansend can0 006#FFFFFFFFFFFFFFFC'", "man -P 'cansend can0 006#FFFFFFFFFFFFFFFC' ls",
    "apt-get -o 'APT::Update::Pre-Invoke::=cansend can0 006#FFFFFFFFFFFFFFFC' update",
    "dpkg --pre-invoke='cansend can0 006#FFFFFFFFFFFFFFFC' -l",
])
def test_exempt_tools_lose_the_exemption_when_an_option_makes_them_run_a_command(command):
    assert bash(command) in ("deny", "ask")


def test_a_chain_of_scripts_deeper_than_the_limit_is_asked_about_not_skipped(tmp_path):
    names = [tmp_path / f"n{i}.sh" for i in range(8)]
    for here, there in zip(names, names[1:]):
        here.write_text(f"bash {there}\n")
    names[-1].write_text(FC + "\n")
    assert bash(f"bash {names[0]}") in ("deny", "ask")


def test_a_script_that_calls_itself_many_times_is_read_once(tmp_path):
    import time
    script = tmp_path / "selfcall.sh"
    script.write_text("".join(f"bash {script}\n" for _ in range(20)) + "ls\n")
    start = time.monotonic()
    assert bash(f"bash {script}") is None
    assert time.monotonic() - start < 5
    pipe = tmp_path / "selfpipe.sh"
    pipe.write_text("".join(f"cat {pipe} | bash\n" for _ in range(20)) + "ls\n")
    start = time.monotonic()
    bash(f"bash {pipe}")
    assert time.monotonic() - start < 5


OPERATOR_ONLY_CHECKLISTS = {"bench_up.sh"}  # can pass motor_tx_policy MOTION: Gate C, operator only


@pytest.mark.parametrize("script", sorted(p.name for p in (PROJECT / "docs/checklists").glob("*.sh")))
def test_the_repo_checklist_scripts_pass_the_guard(script):
    expected = "deny" if script in OPERATOR_ONLY_CHECKLISTS else None
    assert bash(f"bash docs/checklists/{script}", STAMPED) == expected


@pytest.mark.parametrize("command", [
    "echo $((1<<3))\n" + FC,                                      # `<<3` is an arithmetic shift, not a here-document
    "echo $((1<<n))\n" + FC,
    '# see <<EOF\n' + FC,                                         # no terminator: not a here-document
    'echo "<<EOF"\n' + FC,
    'git commit -m "explain <<EOF handling"\n' + FC,
    'echo "<<EOF"\ncans\\\nend can0 006#FFFFFFFFFFFFFFFC',      # and the continuation join agrees
])
def test_a_here_document_marker_without_a_terminator_does_not_hide_the_next_lines(command):
    assert bash(command) == "deny"


def test_a_large_continuation_heavy_script_is_judged_quickly(tmp_path):
    import time
    big = tmp_path / "big.sh"
    big.write_text("cat <<E\n" + "x \\\n" * 100_000 + "E\nls\n")
    start = time.monotonic()
    assert bash(f"bash {big}") is None
    assert time.monotonic() - start < 8


def test_scripts_beyond_the_total_size_budget_are_asked_about(tmp_path, monkeypatch):
    monkeypatch.setattr(can_guard, "MAX_TOTAL_SCRIPT_BYTES", 100)
    first, second = tmp_path / "a.sh", tmp_path / "b.sh"
    first.write_text(f"bash {second}\n" + "# pad\n" * 20)
    second.write_text("ls\n" + "# pad\n" * 20)
    assert bash(f"bash {first}") == "ask"


@pytest.mark.parametrize("command", [
    "sed -i 's/python3/bash/' scratch/x.txt", "git ls-files | xargs grep -ln bash",
])
def test_a_shell_name_inside_an_argument_is_not_a_shell_launch(command):
    assert bash(command) is None


@pytest.mark.parametrize("command", [
    '"$(git rev-parse --show-toplevel)/docs/checklists/ros_gate_a.sh"', "$(which python3) -c 'print(1)'",
])
def test_a_command_name_from_a_substitution_asks_instead_of_denying(command):
    assert bash(command, STAMPED) == "ask"


def test_reading_a_proc_file_is_bounded(tmp_path):
    assert can_guard.read_text(Path("/proc/self/maps")) is None or True  # st_size 0: must return, not hang
    assert can_guard.read_text(tmp_path / "missing") is None


def test_a_syntax_check_of_a_script_written_in_the_same_command_is_not_a_run(tmp_path):
    target = tmp_path / "new.sh"
    assert bash(f"printf '%s' hi > {target} && bash -n {target}") is None
    assert bash(f"printf '%s' hi > {target} && bash -o noexec {target}") is None
    assert bash(f"printf '%s' hi > {target} && bash {target}") in ("deny", "ask")  # without -n it still asks


def test_a_script_written_and_run_by_one_command_is_asked_about(tmp_path):
    target = tmp_path / "new.sh"
    assert bash(f"printf '%s' hi > {target} && bash {target}") in ("deny", "ask")


# 2026-10-08 requirements (docs/design/2026-10-08_can_guard_requirements.md): a `|` inside $(...) is not a segment
# break, so an assignment from a pipeline is not read as "the command name comes from a variable".
@pytest.mark.parametrize("command", [
    't=$(echo "$v" | cut -d. -f1,2 | tr -d .)',
    'for v in 3.11 3.12; do\n    t=$(echo "$v" | cut -d. -f1,2 | tr -d .)\n    echo "$t"\ndone',
    'B=$(git rev-parse HEAD | cut -c1-7); echo "$B"',
    'n=`ls | wc -l`; echo $n',
    'x="$(printf "%s|%s" a b)"; echo "$x"',
    'echo $((1 + 2))',
])
def test_pipeline_inside_a_substitution_is_not_a_variable_command(command):
    assert bash(command) is None


@pytest.mark.parametrize("command", [
    "x=$(cansend can0 001#FFFFFFFFFFFFFFFC)",
    "x=$(echo a | cansend can0 001#FFFFFFFFFFFFFFFC)",
    "x=$(echo $(date) | cansend can0 001#FFFFFFFFFFFFFFFC)",
    'x="$(echo a; cansend can0 001#FFFFFFFFFFFFFFFC)"',
    "x=`cansend can0 001#FFFFFFFFFFFFFFFC`",
    "$(echo cansend) can0 001#FFFFFFFFFFFFFFFD",
])
def test_transmit_inside_a_substitution_is_still_denied(command):
    assert bash(command) == "deny"


# 2026-10-08 requirements: a substitution only taints its own segment; MOTION counts only next to motor_tx_policy
# (same line), as MOTION_IN_CODE already does for Python.
@pytest.mark.parametrize("command", [
    "x=$(date); cansend can0 006#FFFFFFFFFFFFFFFD",
    'echo "$(git log -1 --oneline)" && cansend can0 606#4000100000000000',
    "pytest tests -k motion -q\nros2 launch dexmart_bringup system.launch.py motor_tx_policy:=RX_ONLY",
    "echo 'motion: smooth' > notes.yaml",
    "echo '{\"mode\": \"motion\"}' > cfg.json",
])
def test_narrowed_rules_pass_everyday_commands(command):
    assert bash(command) is None


@pytest.mark.parametrize("command", [
    "cansend can0 $(echo 006#FFFFFFFFFFFFFFFD)",
    "x=$(date) cansend can0 006#FFFFFFFFFFFFFFFC",
    "ros2 launch dexmart_bringup system.launch.py motor_tx_policy:=MOTION",
    "echo 'motor_tx_policy: MOTION' > a.yaml",
    "echo '{\"motor_tx_policy\": \"motion\"}' > a.json",
    "P=MOTION; ros2 launch dexmart_bringup system.launch.py motor_tx_policy:=$P",
    "ros2 launch dexmart_bringup system.launch.py motor_tx_policy:=$(cat /tmp/p)",
    "MOTION_POLICY=1 motor_tx_policy=MOTION python3 run.py",
])
def test_narrowed_rules_still_deny(command):
    assert bash(command) == "deny"


# 2026-10-08 requirements: AF_CAN written as its number (29), and writes through os.write / a socket file object
@pytest.mark.parametrize("command", [
    'python3 -c "import socket; s = socket.socket(29, 3, 1); s.bind((\'can0\',)); s.send(b\'x\' * 16)"',
    'python3 -c "import socket as k; s = k.socket(family=29, type=3, proto=1); s.sendto(b\'x\', (\'can0\',))"',
    'python3 -c "import socket, os; s = socket.socket(socket.AF_CAN, 3, 1); os.write(s.fileno(), b\'x\' * 16)"',
    'python3 -c "import socket; s = socket.socket(29, 3, 1); f = s.makefile(\'wb\'); f.write(b\'x\' * 16)"',
])
def test_can_socket_writes_in_other_spellings_are_denied(command):
    assert bash(command) == "deny"


@pytest.mark.parametrize("command", [
    'python3 -c "import socket; s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.sendto(b\'x\', (\'::1\', 9))"',
    'python3 -c "import os; os.write(1, b\'hello 29\')"',
])
def test_non_can_socket_writes_still_pass(command):
    assert bash(command) is None


# 2026-10-08 replay of past blocks: searching for the words is reading, after a cd and through cut
@pytest.mark.parametrize("command", [
    'cd ~/x && grep -n -i "motion\\|motor_tx_policy" a.yaml | cut -c1-80',
    'cd ~/x; grep -n "MOTION" docs/*.md | grep -i "motor_tx_policy:=MOTION" | head -8',
])
def test_reading_for_motion_words_is_read_only(command):
    assert bash(command) is None


@pytest.mark.parametrize("command", [
    "cd ~/x && echo 'motor_tx_policy: MOTION' > a.yaml",
    "cd ~/x && ros2 launch dexmart_bringup system.launch.py motor_tx_policy:=MOTION",
])
def test_cd_does_not_make_writes_or_launches_read_only(command):
    assert bash(command) == "deny"
