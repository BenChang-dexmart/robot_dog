"""Path handling of can_guard: relative paths resolve against the payload cwd, symlinks are followed, and a
redirect makes an echo/cat command non-read-only. Offline: only guard decisions are computed, nothing is written."""

import importlib.util
from pathlib import Path

import pytest

HOOK = Path(__file__).with_name("can_guard.py")
spec = importlib.util.spec_from_file_location("can_guard", HOOK)
can_guard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(can_guard)


@pytest.fixture
def project(tmp_path):
    root = tmp_path / "proj"
    (root / "docs" / "evidence").mkdir(parents=True)
    (root / "docs" / "evidence" / "old.jsonl").write_text("{}\n")
    (root / "config").mkdir()
    (root / ".claude").mkdir()
    return root


def file_decision(tool_name, tool_input, cwd):
    return can_guard.decide({"tool_name": tool_name, "tool_input": tool_input, "cwd": str(cwd)})[0]


def bash(command, cwd):
    return can_guard.decide({"tool_name": "Bash", "tool_input": {"command": command}, "cwd": str(cwd)},
                            can_guard.State())[0]


def test_relative_evidence_path_is_denied(project):
    assert file_decision("Write", {"file_path": "docs/evidence/old.jsonl", "content": "x"}, project) == "deny"
    assert file_decision("Edit", {"file_path": "evidence/old.jsonl", "old_string": "{", "new_string": "["},
                         project / "docs") == "deny"
    assert file_decision("Edit", {"file_path": "../docs/evidence/old.jsonl", "old_string": "{", "new_string": "["},
                         project / "config") == "deny"


def test_new_dated_evidence_file_is_still_allowed(project):
    assert file_decision("Write", {"file_path": "docs/evidence/2026-10-01_new.jsonl", "content": "x"}, project) is None
    assert bash("echo x > docs/evidence/2026-10-01_new.log", project) is None


def test_symlink_into_evidence_is_denied(project, tmp_path):
    (tmp_path / "alias").symlink_to(project / "docs" / "evidence")
    assert file_decision("Write", {"file_path": str(tmp_path / "alias" / "old.jsonl"), "content": "x"}, tmp_path) == "deny"
    assert bash(f"echo x >> {tmp_path / 'alias' / 'old.jsonl'}", tmp_path) == "deny"


def test_relative_shell_write_to_existing_evidence_is_denied(project):
    assert bash("echo x >> docs/evidence/old.jsonl", project) == "deny"
    assert bash("cp /etc/hostname evidence/old.jsonl", project / "docs") == "deny"
    assert bash("rm -r docs/evidence", project) == "deny"


def test_relative_harness_path_asks(project):
    assert file_decision("Write", {"file_path": ".claude/settings.json", "content": "{}"}, project) == "ask"
    (project / "link").symlink_to(project / ".claude")
    assert file_decision("Write", {"file_path": "link/hooks/x.py", "content": "x"}, project) == "ask"


def test_relative_safety_critical_file_passes(project):
    assert file_decision("Write", {"file_path": "config/motors.json", "content": "[]"}, project) is None


def test_motion_in_a_relative_config_path_is_denied(project):
    decision = file_decision("Write", {"file_path": "config/params.yaml", "content": "motor_tx_policy: MOTION\n"}, project)
    assert decision == "deny"


def test_ordinary_relative_file_is_untouched(project):
    assert file_decision("Write", {"file_path": "docs/HANDOFF.md", "content": "x"}, project) is None


@pytest.mark.parametrize("command", [
    "echo 'motor_tx_policy: MOTION' > params.yaml",
    "cat <<EOF > params.yaml\nmotor_tx_policy: MOTION\nEOF",
    "printf 'motor_tx_policy:=MOTION' >> launch_args.txt",
])
def test_redirect_hides_nothing_from_the_deny_rules(command, tmp_path):
    assert bash(command, tmp_path) == "deny"


@pytest.mark.parametrize("command", [
    "grep -rn motor_tx_policy docs/",
    "cat docs/HANDOFF.md | head -5",
    "ls 2>/dev/null",
])
def test_plain_reads_stay_read_only(command, tmp_path):
    assert bash(command, tmp_path) is None


def test_large_trusted_binary_runs_without_asking(tmp_path):
    (tmp_path / ".venv" / "bin").mkdir(parents=True)
    (tmp_path / ".venv" / "bin" / "ruff").write_bytes(b"\x7fELF" + b"\0" * (can_guard.MAX_SCRIPT_BYTES + 1))
    assert bash(".venv/bin/ruff format src tests", tmp_path) is None


@pytest.mark.parametrize("name, head", [("ruff", b"#!/bin/sh\n"), ("tool", b"\x7fELF")])
def test_other_large_programs_still_ask(tmp_path, name, head):
    (tmp_path / name).write_bytes(head + b"x" * (can_guard.MAX_SCRIPT_BYTES + 1))
    assert bash(f"./{name}", tmp_path) == "ask"
