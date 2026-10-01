"""Test-session hook: write the TX fence stamp (can_control/fence_stamp.py).

The stamp is written only when every test in tests/test_tx_policy_fence.py ran (none deselected) and the whole
session passed. The PreToolUse guard reads it before it allows a socketcan motor launch.
"""

from __future__ import annotations

from pathlib import Path

import pytest

from can_control import fence_stamp

_FENCE_TEST = (fence_stamp.PROJECT_ROOT / fence_stamp.FENCE_TEST).resolve()
_FENCE_DESELECTED = pytest.StashKey[bool]()


def _is_fence_test(item) -> bool:
    path = getattr(item, "path", None) or Path(str(item.fspath))
    return Path(path).resolve() == _FENCE_TEST


def pytest_deselected(items):
    for item in items:
        if _is_fence_test(item):
            item.config.stash[_FENCE_DESELECTED] = True


def pytest_sessionfinish(session, exitstatus):
    if exitstatus != 0 or session.testsfailed or session.config.stash.get(_FENCE_DESELECTED, False):
        return
    if not any(_is_fence_test(item) for item in session.items):
        return
    try:
        fence_stamp.write_stamp()
    except OSError as exc:
        print(f"\nwarning: could not write the TX fence stamp: {exc}")
