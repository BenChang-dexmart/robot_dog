"""Offline: deploy/ipc/start_robot.sh argument building and the start_imu gate in system.launch.py.

A fake `ros2` on PATH only prints its arguments; nothing is launched and no CAN interface is touched.
"""

from __future__ import annotations

import re
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "deploy" / "ipc" / "start_robot.sh"
LAUNCH = ROOT / "ros2_ws" / "src" / "dexmart_bringup" / "launch" / "system.launch.py"

FAKE_ROS2 = '#!/bin/bash\nfor a in "$@"; do echo "$a"; done\n'
# offline stand-in for `ip -br -4 addr`: FAKE_IP_EARLY for the first FAKE_IP_EARLY_CALLS calls, FAKE_IP_LATE after that
FAKE_IP = """#!/bin/bash
echo call >> "$FAKE_IP_LOG"
if [ "$(wc -l < "$FAKE_IP_LOG")" -le "$FAKE_IP_EARLY_CALLS" ]; then printf '%s\\n' "$FAKE_IP_EARLY"; else printf '%s\\n' "$FAKE_IP_LATE"; fi
"""
ADDR = "lo UNKNOWN 127.0.0.1/8\neth0 UP 192.168.1.10/24"
NO_ADDR = "lo UNKNOWN 127.0.0.1/8\ndocker0 DOWN 172.17.0.1/16"
LAUNCH_TAIL = [
    "launch", "dexmart_bringup", "system.launch.py", "motor_backend:=socketcan",
    "motor_can_interface:=can_motor", "start_imu:=false", "motor_tx_policy:=RX_ONLY", "motor_protocol:=cia402",
    "start_gui:=false",
]


def _ip_calls(tmp_path: Path) -> int:
    log = tmp_path / "ip_calls"
    return len(log.read_text().splitlines()) if log.exists() else 0


def run_script(tmp_path: Path, **env_extra: str) -> subprocess.CompletedProcess:
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir(exist_ok=True)
    fake = fake_bin / "ros2"
    fake.write_text(FAKE_ROS2)
    fake.chmod(0o755)
    fake_ip = fake_bin / "ip"
    fake_ip.write_text(FAKE_IP)
    fake_ip.chmod(0o755)
    ros_setup = tmp_path / "ros_setup.bash"
    ros_setup.write_text("")
    root = tmp_path / "root"
    (root / "ros2_ws" / "install").mkdir(parents=True, exist_ok=True)
    (root / "ros2_ws" / "install" / "setup.bash").write_text("")
    # explicit env: no inherited ROS_* or IMU/motor interface variables
    env = {
        "PATH": f"{fake_bin}:/usr/bin:/bin",
        "HOME": str(tmp_path),
        "DEXMART_ROOT": str(root),
        "ROS_SETUP": str(ros_setup),
        "MOTOR_TX_POLICY": "RX_ONLY",
        # default: an address is present at once, so the network wait returns immediately
        "FAKE_IP_LOG": str(tmp_path / "ip_calls"),
        "FAKE_IP_EARLY": ADDR,
        "FAKE_IP_LATE": ADDR,
        "FAKE_IP_EARLY_CALLS": "0",
        **env_extra,
    }
    return subprocess.run(["/bin/bash", str(SCRIPT)], env=env, capture_output=True, text=True, timeout=30)


def test_imu_blank_starts_without_imu(tmp_path: Path) -> None:
    res = run_script(tmp_path, MOTOR_CAN_INTERFACE="can_motor")
    assert res.returncode == 0, res.stderr
    args = res.stdout.split()
    assert "start_imu:=false" in args
    assert "motor_backend:=socketcan" in args
    assert "motor_can_interface:=can_motor" in args
    assert "motor_tx_policy:=RX_ONLY" in args
    assert not any(a.startswith("imu_backend") for a in args)
    assert "IMU_CAN_INTERFACE blank, IMU driver not started" in res.stdout


def test_imu_set_passes_imu_args(tmp_path: Path) -> None:
    res = run_script(tmp_path, MOTOR_CAN_INTERFACE="can_motor", IMU_CAN_INTERFACE="can_imu")
    assert res.returncode == 0, res.stderr
    args = res.stdout.split()
    assert "imu_backend:=socketcan" in args
    assert "imu_can_interface:=can_imu" in args
    assert "start_imu:=false" not in args


def test_bad_policy_exits_2(tmp_path: Path) -> None:
    res = run_script(tmp_path, MOTOR_CAN_INTERFACE="can_motor", MOTOR_TX_POLICY="BOGUS")
    assert res.returncode == 2


@pytest.mark.parametrize("proto_env", [{}, {"MOTOR_PROTOCOL": ""}])
def test_motor_protocol_unset_or_empty_defaults_to_cia402(tmp_path: Path, proto_env: dict) -> None:
    res = run_script(tmp_path, MOTOR_CAN_INTERFACE="can_motor", **proto_env)
    assert res.returncode == 0, res.stderr
    assert "motor_protocol:=cia402" in res.stdout.split()


def test_motor_protocol_mit_is_passed(tmp_path: Path) -> None:
    res = run_script(tmp_path, MOTOR_CAN_INTERFACE="can_motor", MOTOR_PROTOCOL="mit")
    assert res.returncode == 0, res.stderr
    args = res.stdout.split()
    assert "motor_protocol:=mit" in args
    assert "motor_protocol:=cia402" not in args


@pytest.mark.parametrize("bad", ["BOGUS", "MIT"])  # matching is case-sensitive, as for MOTOR_TX_POLICY
def test_bad_motor_protocol_exits_2(tmp_path: Path, bad: str) -> None:
    res = run_script(tmp_path, MOTOR_CAN_INTERFACE="can_motor", MOTOR_PROTOCOL=bad)
    assert res.returncode == 2
    assert "bad MOTOR_PROTOCOL" in res.stdout


def test_launch_file_gates_imu_node_on_start_imu() -> None:
    text = LAUNCH.read_text()
    assert '"start_imu"' in text
    # the IMU Node(...) block is the one with executable="dexmart_imu_driver"
    block = re.search(r'Node\(package="can_control", executable="dexmart_imu_driver".*?\]\),', text, re.S)
    assert block is not None
    assert 'condition=IfCondition(LaunchConfiguration("start_imu"))' in block.group(0)


def _node_block(text: str, executable: str) -> str:
    block = re.search(rf'Node\(package="can_control", executable="{executable}".*?\]\),', text, re.S)
    assert block is not None, executable
    return block.group(0)


def test_launch_imu_exit_respawns_and_motor_exit_still_shuts_down() -> None:
    text = LAUNCH.read_text()
    imu = _node_block(text, "dexmart_imu_driver")
    assert "on_exit=Shutdown" not in imu
    assert "respawn=True" in imu and "respawn_delay=3.0" in imu
    # the motor driver exit still ends the whole launch
    assert "on_exit=Shutdown" in _node_block(text, "dexmart_motor_driver")


UNIT = ROOT / "deploy" / "ipc" / "dexmart-robot.service"
CAN_UNIT = ROOT / "deploy" / "ipc" / "dexmart-can.service"


def _unit_keys(path: Path, key: str) -> list[str]:
    return [line for line in path.read_text().splitlines() if line.startswith(key + "=")]


def test_robot_unit_does_not_require_the_can_setup_but_wants_it() -> None:
    # the drivers wait for their CAN interface themselves, so a failed or late can setup must not block the start
    assert not any("dexmart-can" in line for line in _unit_keys(UNIT, "Requires"))
    assert not any("dexmart-can" in line for line in _unit_keys(UNIT, "After"))
    assert any("dexmart-can.service" in line for line in _unit_keys(UNIT, "Wants"))


def test_can_unit_retries_a_failed_setup() -> None:
    lines = CAN_UNIT.read_text().splitlines()
    assert "Restart=on-failure" in lines
    assert "RestartSec=10" in lines


def test_address_already_present_launches_at_once(tmp_path: Path) -> None:
    res = run_script(tmp_path, MOTOR_CAN_INTERFACE="can_motor")
    assert res.returncode == 0, res.stderr
    assert "dexmart-robot: network address on eth0 after 0 s" in res.stdout
    assert _ip_calls(tmp_path) == 1
    assert res.stdout.split()[-len(LAUNCH_TAIL):] == LAUNCH_TAIL


def test_address_appearing_after_polls_launches_when_it_appears(tmp_path: Path) -> None:
    res = run_script(
        tmp_path, MOTOR_CAN_INTERFACE="can_motor", DEXMART_NET_WAIT_S="10",
        FAKE_IP_EARLY=NO_ADDR, FAKE_IP_EARLY_CALLS="2",
    )
    assert res.returncode == 0, res.stderr
    assert "dexmart-robot: network address on eth0 after 2 s" in res.stdout
    assert _ip_calls(tmp_path) == 3
    assert res.stdout.split()[-len(LAUNCH_TAIL):] == LAUNCH_TAIL


def test_no_address_within_timeout_starts_anyway(tmp_path: Path) -> None:
    res = run_script(
        tmp_path, MOTOR_CAN_INTERFACE="can_motor", DEXMART_NET_WAIT_S="2",
        FAKE_IP_EARLY=NO_ADDR, FAKE_IP_LATE=NO_ADDR,
    )
    assert res.returncode == 0, res.stderr
    assert "dexmart-robot: no network address after 2 s, starting anyway" in res.stdout
    assert "sudo systemctl restart dexmart-robot" in res.stdout
    assert "network address on" not in res.stdout
    assert res.stdout.split()[-len(LAUNCH_TAIL):] == LAUNCH_TAIL


def test_non_integer_wait_falls_back_and_still_launches(tmp_path: Path) -> None:
    # a bad value must not make the loop spin forever; the address is present on the first poll, so no long wait
    res = run_script(tmp_path, MOTOR_CAN_INTERFACE="can_motor", DEXMART_NET_WAIT_S="abc")
    assert res.returncode == 0, res.stderr
    assert "dexmart-robot: network address on eth0 after 0 s" in res.stdout
    assert res.stdout.split()[-len(LAUNCH_TAIL):] == LAUNCH_TAIL


def test_localhost_discovery_never_calls_ip(tmp_path: Path) -> None:
    res = run_script(
        tmp_path, MOTOR_CAN_INTERFACE="can_motor", DEXMART_DISCOVERY_RANGE="LOCALHOST",
        DEXMART_NET_WAIT_S="2", FAKE_IP_EARLY=NO_ADDR, FAKE_IP_LATE=NO_ADDR,
    )
    assert res.returncode == 0, res.stderr
    assert _ip_calls(tmp_path) == 0
    assert "network address" not in res.stdout
    assert "starting anyway" not in res.stdout


VCAN_BUSES = "RR=vcan01,RL=vcan02,FR=vcan11,FL=vcan12"


def test_motor_can_interfaces_passes_plural_argument(tmp_path: Path) -> None:
    res = run_script(tmp_path, MOTOR_CAN_INTERFACES=VCAN_BUSES, IMU_CAN_INTERFACE="can_imu")
    assert res.returncode == 0, res.stderr
    args = res.stdout.split()
    assert "motor_backend:=socketcan" in args
    assert f"motor_can_interfaces:={VCAN_BUSES}" in args
    assert not any(a.startswith("motor_can_interface:=") for a in args)
    assert "imu_can_interface:=can_imu" in args


def test_motor_can_interfaces_and_singular_both_set_exit_2(tmp_path: Path) -> None:
    res = run_script(tmp_path, MOTOR_CAN_INTERFACES=VCAN_BUSES, MOTOR_CAN_INTERFACE="can_motor")
    assert res.returncode == 2
    assert "not both" in res.stdout


# docker0 and the L4T bridge l4tbr0 can get an address before the Wi-Fi adapter does
DOCKER_UP = "lo UNKNOWN 127.0.0.1/8\ndocker0 UP 172.17.0.1/16"
WIFI_UP = DOCKER_UP + "\nwlan0 UP 192.168.1.20/24"


def test_bridge_address_does_not_end_the_wait(tmp_path: Path) -> None:
    res = run_script(
        tmp_path, MOTOR_CAN_INTERFACE="can_motor", DEXMART_NET_WAIT_S="10",
        FAKE_IP_EARLY=DOCKER_UP, FAKE_IP_EARLY_CALLS="2", FAKE_IP_LATE=WIFI_UP,
    )
    assert res.returncode == 0, res.stderr
    assert "dexmart-robot: network address on wlan0 after 2 s" in res.stdout
    assert _ip_calls(tmp_path) == 3
    assert res.stdout.split()[-len(LAUNCH_TAIL):] == LAUNCH_TAIL


def test_bridge_address_alone_times_out(tmp_path: Path) -> None:
    res = run_script(
        tmp_path, MOTOR_CAN_INTERFACE="can_motor", DEXMART_NET_WAIT_S="2",
        FAKE_IP_EARLY=DOCKER_UP, FAKE_IP_LATE=DOCKER_UP,
    )
    assert res.returncode == 0, res.stderr
    assert "dexmart-robot: no network address after 2 s, starting anyway" in res.stdout
    assert "network address on" not in res.stdout
    assert _ip_calls(tmp_path) == 3


def test_default_wait_is_120_s(tmp_path: Path) -> None:
    # sleep is a no-op here, so the 121 polls of the default 120 s wait run at once
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    (fake_bin / "sleep").write_text("#!/bin/bash\nexit 0\n")
    (fake_bin / "sleep").chmod(0o755)
    res = run_script(tmp_path, MOTOR_CAN_INTERFACE="can_motor", FAKE_IP_LATE=DOCKER_UP)
    assert res.returncode == 0, res.stderr
    assert "dexmart-robot: no network address after 120 s, starting anyway" in res.stdout
    assert _ip_calls(tmp_path) == 121


def test_net_if_ignores_other_interfaces(tmp_path: Path) -> None:
    res = run_script(
        tmp_path, MOTOR_CAN_INTERFACE="can_motor", DEXMART_NET_IF="wlan0", DEXMART_NET_WAIT_S="2",
        FAKE_IP_EARLY=ADDR, FAKE_IP_LATE=ADDR,
    )
    assert res.returncode == 0, res.stderr
    assert "dexmart-robot: no network address after 2 s, starting anyway" in res.stdout
    assert "network address on" not in res.stdout


def test_net_if_waits_for_the_named_interface(tmp_path: Path) -> None:
    res = run_script(
        tmp_path, MOTOR_CAN_INTERFACE="can_motor", DEXMART_NET_IF="wlan0", DEXMART_NET_WAIT_S="10",
        FAKE_IP_EARLY=ADDR, FAKE_IP_EARLY_CALLS="2", FAKE_IP_LATE=WIFI_UP,
    )
    assert res.returncode == 0, res.stderr
    assert "dexmart-robot: network address on wlan0 after 2 s" in res.stdout
    assert _ip_calls(tmp_path) == 3
    assert res.stdout.split()[-len(LAUNCH_TAIL):] == LAUNCH_TAIL


@pytest.mark.parametrize("line", [
    "docker0 UP 172.17.0.1/16",
    "br-1a2b3c4d5e6f UP 172.18.0.1/16",
    "veth9f8e7d6@if5 UP 10.88.0.1/16",
    "virbr0 UP 192.168.122.1/24",
    "l4tbr0 UP 192.168.55.1/24",
    "vcan01 UP 10.1.1.1/24",
    "can_motor UP 10.2.2.1/24",
    "tun0 UP 10.8.0.2/24",
    "wg0 UP 10.9.0.2/24",
    "eth1 DOWN 192.168.2.5/24",  # no carrier: ip state DOWN
])
def test_virtual_bridge_can_and_no_carrier_never_count(tmp_path: Path, line: str) -> None:
    res = run_script(
        tmp_path, MOTOR_CAN_INTERFACE="can_motor", DEXMART_NET_WAIT_S="0",
        FAKE_IP_LATE=f"lo UNKNOWN 127.0.0.1/8\n{line}",
    )
    assert res.returncode == 0, res.stderr
    assert "dexmart-robot: no network address after 0 s, starting anyway" in res.stdout
    assert "network address on" not in res.stdout
