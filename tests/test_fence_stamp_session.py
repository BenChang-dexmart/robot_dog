"""A partial run of the fence tests must not write the TX fence stamp (tests/conftest.py)."""

import os
import subprocess
import sys

from can_control import fence_stamp

FENCE = fence_stamp.FENCE_TEST


def _run(tmp_path, *args):
    env = {**os.environ, "XDG_STATE_HOME": str(tmp_path), "PYTEST_DISABLE_PLUGIN_AUTOLOAD": "1"}
    out = subprocess.run([sys.executable, "-m", "pytest", *args, "-q", "-p", "no:cacheprovider"], cwd=fence_stamp.PROJECT_ROOT,
                         env=env, capture_output=True, text=True, timeout=120)
    return out, any(tmp_path.rglob("fence_stamp.json"))


def test_collect_only_writes_no_stamp(tmp_path):
    out, stamped = _run(tmp_path, FENCE, "--collect-only")
    assert out.returncode == 0 and not stamped


def test_single_node_id_writes_no_stamp(tmp_path):
    first = _run(tmp_path, FENCE, "--collect-only")[0].stdout.splitlines()[0]
    out, stamped = _run(tmp_path, first)
    assert out.returncode == 0 and not stamped


def test_one_parameter_of_each_test_writes_no_stamp(tmp_path):
    ids = [line for line in _run(tmp_path, FENCE, "--collect-only")[0].stdout.splitlines() if "::" in line]
    first_per_function = list({i.split("[")[0]: i for i in reversed(ids)}.values())
    assert len(first_per_function) < len(ids), "the fence file has no parametrized test any more: adjust this test"
    out, stamped = _run(tmp_path, *first_per_function)
    assert out.returncode == 0 and not stamped


def test_full_file_writes_stamp(tmp_path):
    out, stamped = _run(tmp_path, FENCE)
    assert out.returncode == 0 and stamped
