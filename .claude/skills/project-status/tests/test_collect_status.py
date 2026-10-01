import datetime as dt
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from collect_status import blocker_candidates, collect  # noqa: E402

TODAY = dt.date(2026, 10, 1)


def _project(tmp_path: Path) -> Path:
    (tmp_path / "docs/evidence").mkdir(parents=True)
    (tmp_path / "docs/progress").mkdir()
    (tmp_path / "docs/HANDOFF.md").write_text(
        "**最後更新：2026-09-30 晚**\n"
        "- `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK`: open\n"
        "- set ROS_DOMAIN_ID and PYTEST_DISABLE_PLUGIN_AUTOLOAD\n"
        "- 阻塞JOINT_LIMIT_SOURCE_UNRESOLVED仍在\n",
        encoding="utf-8",
    )
    (tmp_path / "docs/progress/2026-09-24_report.md").write_text(
        "SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK\n", encoding="utf-8"
    )
    (tmp_path / "docs/evidence/2026-10-01_gate_b.md").write_text("x", encoding="utf-8")
    (tmp_path / "docs/evidence/README.md").write_text("x", encoding="utf-8")
    return tmp_path


def test_blocker_candidates_keep_status_tokens_with_every_location(tmp_path):
    found = blocker_candidates(_project(tmp_path))
    assert found == {
        "SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK": [
            "docs/HANDOFF.md:2",
            "docs/progress/2026-09-24_report.md:1",
        ],
        # token glued to Chinese text is still found (ASCII word boundaries)
        "JOINT_LIMIT_SOURCE_UNRESOLVED": ["docs/HANDOFF.md:4"],
    }


def test_collect_flags_evidence_newer_than_handoff(tmp_path):
    facts = collect(_project(tmp_path), TODAY)
    assert facts["handoff_last_updated"] == "2026-09-30"
    assert facts["newest_evidence"] == "2026-10-01"
    assert facts["newest_progress_report"] == "2026-09-24"
    assert facts["evidence_newer_than_handoff"] is True
    # tmp dir is not a git repo: git facts are UNKNOWN, never a fake count
    assert facts["last_commit"] == "UNKNOWN"
    assert facts["uncommitted_modified_files"] == "UNKNOWN"


def test_missing_sources_give_unknown_not_a_crash_or_false(tmp_path):
    (tmp_path / "docs").mkdir()
    (tmp_path / "docs/HANDOFF.md").write_text("no date line here\n", encoding="utf-8")
    facts = collect(tmp_path, TODAY)
    assert facts["handoff_last_updated"] == "UNKNOWN"
    assert facts["newest_evidence"] == "UNKNOWN"
    assert facts["newest_progress_report"] == "UNKNOWN"
    assert facts["evidence_newer_than_handoff"] == "UNKNOWN"
    (tmp_path / "docs/HANDOFF.md").unlink()
    assert collect(tmp_path, TODAY)["handoff_last_updated"] == "UNKNOWN"
