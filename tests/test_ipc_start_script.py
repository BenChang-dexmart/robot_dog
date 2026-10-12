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


def run_script(tmp_path: Path, **env_extra: str) -> subprocess.CompletedProcess:
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir(exist_ok=True)
    fake = fake_bin / "ros2"
    fake.write_text(FAKE_ROS2)
    fake.chmod(0o755)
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
