"""Test-session hook: write the TX fence stamp (can_control/fence_stamp.py).

The stamp is written only when every test (every parameter too) in tests/test_tx_policy_fence.py ran and
passed (none deselected, skipped or left out by a node id, no --collect-only) and the whole session passed. The PreToolUse
guard reads it before it allows a socketcan motor launch.
"""

from __future__ import annotations

import importlib.util
import subprocess
import sys
from pathlib import Path

import pytest

from can_control import fence_stamp

_MOTORS_FIXTURE = Path(__file__).with_name("fixtures") / "motors_20261001.json"


@pytest.fixture(autouse=True)
def _hmi_fixed_motors_json(request, monkeypatch):
    """HMI tests read a fixed motors.json snapshot (2026-10-01, da0ee64), not the live bench config that the
    operator edits during a bench day; otherwise every slot filled on the bench breaks a GUI test."""
    # Without PySide6 (the IPC) the patch target cannot import; the pure-logic HMI tests must still run there.
    if request.node.module.__name__.startswith("test_hmi") and importlib.util.find_spec("PySide6") is not None:
        monkeypatch.setattr("can_control.hmi.mock_source.MOTORS_JSON", _MOTORS_FIXTURE)
        monkeypatch.setattr("can_control.hmi.sim_source.MOTORS_JSON", _MOTORS_FIXTURE)


_FENCE_TEST = (fence_stamp.PROJECT_ROOT / fence_stamp.FENCE_TEST).resolve()
_FENCE_DESELECTED = pytest.StashKey[bool]()
_PASSED: set = set()


def _is_fence_test(item) -> bool:
    path = getattr(item, "path", None) or Path(str(item.fspath))
    return Path(path).resolve() == _FENCE_TEST


def pytest_deselected(items):
    for item in items:
        if _is_fence_test(item):
            item.config.stash[_FENCE_DESELECTED] = True


def pytest_runtest_logreport(report):
    if report.when == "call" and report.passed and report.nodeid.split("::")[0] == fence_stamp.FENCE_TEST:
        _PASSED.add(report.nodeid)


def _fence_node_ids() -> set:
    """Every test id in the fence file, from a separate collection, so that a run that picked some parameters of a
    parametrized test (or some tests by node id) is told apart from a full run."""
    out = subprocess.run([sys.executable, "-m", "pytest", "--collect-only", "-q", "-p", "no:cacheprovider", str(_FENCE_TEST)],
                         cwd=fence_stamp.PROJECT_ROOT, capture_output=True, text=True, timeout=120)
    return {line for line in out.stdout.splitlines() if "::" in line} if out.returncode == 0 else set()


def pytest_sessionfinish(session, exitstatus):
    if exitstatus != 0 or session.testsfailed or session.config.stash.get(_FENCE_DESELECTED, False):
        return
    if session.config.option.collectonly:
        return
    ran = {item.nodeid for item in session.items if _is_fence_test(item)}
    # every fence test in the file ran and passed (a node id, a parameter pick or -k that leaves some out is not a full run)
    if not ran or ran != _PASSED or ran != _fence_node_ids():
        return
    try:
        fence_stamp.write_stamp()
    except OSError as exc:
        print(f"\nwarning: could not write the TX fence stamp: {exc}")
