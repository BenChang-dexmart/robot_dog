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


def bash(command, can_live=False):
    return can_guard.decide({"tool_name": "Bash", "tool_input": {"command": command}}, can_live)[0]


@pytest.mark.parametrize("command", [
    "cansend can0 006#FFFFFFFFFFFFFFFC",
    "/usr/bin/cansend can0 006#00",
    "env cansend can0 006#00",
    'bash -c "cansend can0 006#00"',
    "echo hi; cansend can0 006#00",
    "candump can0 | xargs cansend can1",
    "cangen can0 -g 10",
    "canplayer -I dump.log",
    "ip link set can0 up type can bitrate 1000000",
    "sudo ip link set can0 down",
    "ip -details link set can0 type can bitrate 500000",
    "ip l s can0 up",
    "ip link add dev vcan0 type vcan",
    "ip link delete vcan0",
    "sudo modprobe gs_usb",
    "modprobe vcan",
    "slcand -o -s8 /dev/ttyACM0 can0",
    "ifconfig can0 up",
    "ros2 launch dexmart_bringup system.launch.py backend:=socketcan motor_tx_policy:=MOTION",
    "ros2 launch dexmart_bringup system.launch.py motor_tx_policy:=motion",
    "ros2 run can_control dexmart_motor_driver --ros-args -p motor_tx_policy:=MOTION",
    "ros2 param set /dexmart_motor_driver motor_tx_policy MOTION",
    "printf 'motor_tx_policy: MOTION\\n' > /tmp/p.yaml && ros2 launch dexmart_bringup system.launch.py params_file:=/tmp/p.yaml",
    "python3 -m can_control.node6_cli special enable --channel can0 --confirm-bitrate 1000000 "
    "--confirm-node-id 6 --fixture-secured --preflight x.jsonl",
    "rm docs/evidence/2026-09-24_node6_sdo_preflight.jsonl",
    "mv docs/evidence/106.PELB /tmp/",
])
def test_deny(command):
    assert bash(command) == "deny"


@pytest.mark.parametrize("command", [
    "ros2 launch dexmart_bringup system.launch.py backend:=socketcan motor_can_interface:=can0 "
    "imu_can_interface:=can1 motor_tx_policy:=RX_ONLY",
    "ros2 launch dexmart_bringup system.launch.py backend:=socketcan motor_tx_policy:=FD_ONLY",
    "ros2 param set /dexmart_motor_driver backend socketcan",
    "ros2 launch dexmart_bringup system.launch.py params_file:=/tmp/custom.yaml",
    "ros2 param load /dexmart_motor_driver p.yaml",
    "python3 -m can_control.node6_cli listen --channel can0 --confirm-bitrate 1000000",
    "python3 -m can_control.node6_cli preflight --channel can0 --confirm-bitrate 1000000 "
    "--confirm-node-id 6 --output docs/evidence/new.jsonl",
    "python3 -m can_control.node6_cli special disable --channel can0 --confirm-bitrate 1000000 "
    "--confirm-node-id 6 --preflight x.jsonl",
    "ros2 run can_control dexmart_direct_gui",
    "ros2 service call /motor/enable dexmart_msgs/srv/SetMotorEnable '{}'",
    "ros2 service call /motor/discover dexmart_msgs/srv/DiscoverMotors '{}'",
    "sudo apt install can-utils",
    'python3 -c "import socket; s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)"',
    'python3 -c "import can; can.Bus(channel=\'can0\', interface=\'socketcan\')"',
    "python3 <<'EOF'\nfrom can_control.socketcan_transport import SocketCANTransport\nEOF",
    "python3 -c \"from can_control.mit_codec import SpecialCommand; print(SpecialCommand.SET_ZERO)\"",
    "sed -i 's/RX_ONLY/FD_ONLY/' ros2_ws/src/dexmart_bringup/config/system.yaml",
    "echo '{}' > .claude/settings.json",
    "cp /tmp/x.json config/motors.json",
    "echo note >> docs/evidence/new_note.md",
])
def test_ask(command):
    assert bash(command) == "ask"


@pytest.mark.parametrize("command", [
    "candump can0",
    "candump -L can0,016:7FF",
    "colcon build --symlink-install",
    "ip -br link show type can",
    "ip -details -statistics link show can0",
    "ip link show",
    "ros2 launch dexmart_bringup system.launch.py backend:=mock start_gui:=true",
    "ros2 launch dexmart_bringup system.launch.py",
    "python3 -m can_control.node6_cli decode --can-id 0x016 --data '06 7F FF 7F F7 FF 00 00'",
    "python3 -m pytest .claude/hooks",
    "pytest -q",
    "git status",
    "grep -rn cansend docs/",
    "grep -rn 'motor_tx_policy.*MOTION' README.md",
    "cat docs/archive/SINGLE_MOTOR_MIT_BRINGUP.md | grep -i eeprom",
    "rg -n set_zero can_control",
    "cat .claude/settings.json",
])
def test_pass(command):
    assert bash(command) is None


def test_read_only_fast_path_does_not_cover_subshells():
    assert bash("grep x $(cansend can0 006#00)") == "deny"
    assert bash("cat `cansend can0 006#00`") == "deny"
    assert bash("rg --pre cansend pattern .") == "deny"


def test_script_execution_only_escalates_when_can_is_live():
    assert bash("python3 scratch/probe.py") is None
    assert bash("python3 scratch/probe.py", can_live=True) == "ask"
    assert bash("bash tools/run.sh", can_live=True) == "ask"
    assert bash("python3 -m pytest -q", can_live=True) is None
    assert bash("colcon build --symlink-install", can_live=True) is None


def file_decision(tool_name, **tool_input):
    return can_guard.decide({"tool_name": tool_name, "tool_input": tool_input}, can_live=False)[0]


def test_existing_evidence_is_append_only():
    existing = PROJECT / "docs/evidence/2026-09-24_node6_sdo_preflight.jsonl"
    assert existing.exists()
    assert file_decision("Write", file_path=str(existing), content="x") == "deny"
    assert file_decision("Edit", file_path=str(existing), old_string="a", new_string="b") == "deny"
    assert file_decision("Write", file_path=str(PROJECT / "docs/evidence/2099-01-01_new.jsonl"),
                         content="{}") is None


def test_motion_policy_cannot_be_written_into_config():
    yaml = PROJECT / "ros2_ws/src/dexmart_bringup/config/system.yaml"
    launch = PROJECT / "ros2_ws/src/dexmart_bringup/launch/system.launch.py"
    assert file_decision("Edit", file_path=str(yaml), old_string="motor_tx_policy: RX_ONLY",
                         new_string="motor_tx_policy: MOTION") == "deny"
    assert file_decision("Edit", file_path=str(launch), old_string='default_value="RX_ONLY"',
                         new_string='default_value="MOTION"') == "deny"
    assert file_decision("Write", file_path="/tmp/params.yaml",
                         content="/x:\n  ros__parameters:\n    motor_tx_policy: MOTION\n") == "deny"


def test_current_safe_defaults_do_not_trip_motion_rule():
    for rel in ("ros2_ws/src/dexmart_bringup/config/system.yaml",
                "ros2_ws/src/dexmart_bringup/launch/system.launch.py"):
        path = PROJECT / rel
        assert file_decision("Write", file_path=str(path), content=path.read_text()) == "ask"


@pytest.mark.parametrize("rel", [
    "can_control/ros2/motor_runtime.py",
    "can_control/socketcan_transport.py",
    "can_control/node6_cli.py",
    "config/motors.json",
    "ros2_ws/src/can_control/can_control/ros2/motor_runtime.py",
])
def test_safety_critical_files_ask(rel):
    assert file_decision("Edit", file_path=str(PROJECT / rel), old_string="zzz", new_string="yyy") == "ask"


def test_harness_files_ask():
    hook_path = Path(__file__).resolve().parents[1] / "settings.json"
    assert file_decision("Write", file_path=str(hook_path), content="{}") == "ask"
    assert file_decision("Edit", file_path=str(HOOK), old_string="a", new_string="b") == "ask"


def test_ordinary_files_pass():
    assert file_decision("Edit", file_path=str(PROJECT / "README.md"), old_string="a", new_string="b") is None
    assert file_decision("Write", file_path=str(PROJECT / "can_control/ros2/gui.py"), content="") is None
    assert file_decision("NotebookEdit", notebook_path="/tmp/n.ipynb", new_source="print(1)") is None


def run_hook(stdin_text):
    return subprocess.run([sys.executable, str(HOOK)], input=stdin_text, capture_output=True,
                          text=True, timeout=10)


def test_cli_emits_pretooluse_json_for_deny():
    result = run_hook(json.dumps({"tool_name": "Bash", "tool_input": {"command": "cansend can0 1#00"}}))
    assert result.returncode == 0
    out = json.loads(result.stdout)["hookSpecificOutput"]
    assert out["hookEventName"] == "PreToolUse"
    assert out["permissionDecision"] == "deny"
    assert out["permissionDecisionReason"].startswith("[can_guard]")


def test_cli_silent_when_no_rule_matches():
    result = run_hook(json.dumps({"tool_name": "Bash", "tool_input": {"command": "git status"}}))
    assert result.returncode == 0
    assert result.stdout == ""


def test_cli_fails_closed_on_malformed_input():
    result = run_hook("{not json")
    assert result.returncode == 0
    assert json.loads(result.stdout)["hookSpecificOutput"]["permissionDecision"] == "ask"


def test_can_interface_detection(tmp_path):
    (tmp_path / "can0").mkdir()
    (tmp_path / "can0" / "type").write_text("280\n")
    (tmp_path / "eth0").mkdir()
    (tmp_path / "eth0" / "type").write_text("1\n")
    assert can_guard.can_interfaces(str(tmp_path)) == ["can0"]
