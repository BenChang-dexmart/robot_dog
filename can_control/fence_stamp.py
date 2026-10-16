"""Fence stamp: a record that the offline TX-policy fence tests passed for the current TX-path code.

``tests/conftest.py`` writes the stamp after a fully passing pytest session that ran every test in
``tests/test_tx_policy_fence.py``. The PreToolUse guard (``.claude/hooks/can_guard.py``) allows a socketcan motor
launch only while the stamp matches the current content of ``FENCE_FILES``, so a change to the TX path cannot
reach a real CAN bus untested. Offline only: this module never opens a CAN interface.

The launched driver must run these same files, which holds for the documented ``colcon build --symlink-install``.
"""

from __future__ import annotations

import hashlib
import json
import os
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
FENCE_TEST = "tests/test_tx_policy_fence.py"
FENCE_FILES = (
    "can_control/fence_stamp.py",
    "can_control/interface_status.py",   # its can_state / listen_only decide the TX interlock
    "can_control/mit_codec.py",
    "can_control/motor_manager.py",   # Enable gate and command validation live here, not only in the runtime
    "can_control/motor_model.py",
    "can_control/panel_safety.py",
    "can_control/socketcan_transport.py",
    "can_control/ros2/motor_node.py",
    "can_control/ros2/motor_runtime.py",
    "can_control/ros2/cia402_runtime.py",   # motor_protocol=cia402: its SDO frames are TX too
    "can_control/ros2/multibus_runtime.py",
    "ros2_ws/src/dexmart_bringup/config/system.yaml",
    "ros2_ws/src/dexmart_bringup/launch/system.launch.py",
    FENCE_TEST,
)


def stamp_path() -> Path:
    state_home = os.environ.get("XDG_STATE_HOME") or str(Path.home() / ".local" / "state")
    return Path(state_home) / "dexmart" / "fence_stamp.json"


def fence_digest(root: Path = PROJECT_ROOT) -> str:
    """SHA-256 over the fence files. A missing file raises OSError: an incomplete tree gets no stamp."""
    digest = hashlib.sha256()
    for rel in FENCE_FILES:
        digest.update(rel.encode() + b"\0")
        digest.update((Path(root) / rel).read_bytes())
        digest.update(b"\0")
    return digest.hexdigest()


def write_stamp(root: Path = PROJECT_ROOT) -> Path:
    path = stamp_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    record = {"digest": fence_digest(root), "root": str(root), "passed_at": time.strftime("%Y-%m-%dT%H:%M:%S%z")}
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(record) + "\n", encoding="utf-8")
    os.replace(tmp, path)
    return path


def stamp_status(root: Path = PROJECT_ROOT) -> tuple[bool, str]:
    """(valid, detail) for the stamp against the current fence files. Never raises."""
    try:
        record = json.loads(stamp_path().read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return False, "no fence stamp: the TX fence tests have not passed on this machine"
    try:
        current = fence_digest(root)
    except OSError as exc:
        return False, f"cannot hash the TX fence files ({exc})"
    passed_at = record.get("passed_at", "?") if isinstance(record, dict) else "?"
    if not isinstance(record, dict) or record.get("digest") != current:
        return False, f"fence stamp is stale: TX-path files changed after the fence tests passed ({passed_at})"
    return True, f"fence tests passed {passed_at} for the current TX-path code"
