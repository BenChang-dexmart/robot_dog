"""Test-session hook: write the TX fence stamp (can_control/fence_stamp.py).

The stamp is written only when every test function in tests/test_tx_policy_fence.py ran and passed (none
deselected, skipped or left out by a node id, no --collect-only) and the whole session passed. The PreToolUse
guard reads it before it allows a socketcan motor launch.
"""

from __future__ import annotations

import ast
from pathlib import Path

import pytest

from can_control import fence_stamp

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


def _fence_test_names() -> set:
    tree = ast.parse(_FENCE_TEST.read_text())
    return {n.name for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name.startswith("test_")}


def pytest_sessionfinish(session, exitstatus):
    if exitstatus != 0 or session.testsfailed or session.config.stash.get(_FENCE_DESELECTED, False):
        return
    if session.config.option.collectonly:
        return
    ran = {item.nodeid for item in session.items if _is_fence_test(item)}
    # every collected fence test passed, and together they cover every test function in the file (a node id or
    # -k that leaves some out is not a full run)
    if not ran or ran != _PASSED or {n.split("::")[-1].split("[")[0] for n in ran} != _fence_test_names():
        return
    try:
        fence_stamp.write_stamp()
    except OSError as exc:
        print(f"\nwarning: could not write the TX fence stamp: {exc}")
