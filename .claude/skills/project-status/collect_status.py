#!/usr/bin/env python3
"""Collect the facts a project-status report is built on.

Read-only: reads docs and runs `git log` / `git status`. Prints facts only
(dates, counts, blocker candidates with file:line); it makes no judgement.
A fact it cannot establish is printed as "UNKNOWN", never as a default.
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import re
import subprocess
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[3]
UNKNOWN = "UNKNOWN"

# Blocker candidates are ALL_CAPS tokens of 3+ parts that carry a status word,
# e.g. SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK, JOINT_LIMIT_SOURCE_UNRESOLVED.
# Config names such as ROS_DOMAIN_ID have no status word and are skipped.
# ASCII mode: in Unicode mode \b does not split a token from adjacent Chinese.
BLOCKER_RE = re.compile(r"\b[A-Z][A-Z0-9]*(?:_[A-Z0-9]+){2,}\b", re.ASCII)
STATUS_WORDS = ("UNRESOLVED", "BLOCKED", "UNKNOWN", "UNVERIFIED", "MISSING", "NEEDS")
BLOCKER_SOURCES = (
    "docs/HANDOFF.md",
    "docs/PROJECT_PLAN.md",
    "docs/PROJECT_MEMORY.md",
    "docs/CONTEXT_INDEX.md",
    "docs/progress",
)

DATE_PREFIX_RE = re.compile(r"^(\d{4}-\d{2}-\d{2})")
HANDOFF_DATE_RE = re.compile(r"最後更新[：:]\s*(\d{4}-\d{2}-\d{2})")


def blocker_candidates(root: Path) -> dict[str, list[str]]:
    """Return {token: ['path:line', ...]} across the status documents."""
    found: dict[str, list[str]] = {}
    for rel in BLOCKER_SOURCES:
        path = root / rel
        files = sorted(path.glob("*.md")) if path.is_dir() else [path]
        for f in files:
            if not f.is_file():
                continue
            for n, line in enumerate(f.read_text(encoding="utf-8").splitlines(), 1):
                for tok in BLOCKER_RE.findall(line):
                    if any(w in tok for w in STATUS_WORDS):
                        found.setdefault(tok, []).append(f"{f.relative_to(root)}:{n}")
    return found


def newest_dated(directory: Path) -> str:
    """Newest YYYY-MM-DD prefix among the directory's entries."""
    if not directory.is_dir():
        return UNKNOWN
    dates = [m.group(1) for p in directory.iterdir() if (m := DATE_PREFIX_RE.match(p.name))]
    return max(dates) if dates else UNKNOWN


def handoff_date(root: Path) -> str:
    path = root / "docs/HANDOFF.md"
    if not path.is_file():
        return UNKNOWN
    m = HANDOFF_DATE_RE.search(path.read_text(encoding="utf-8"))
    return m.group(1) if m else UNKNOWN


def git(root: Path, *args: str) -> str | None:
    """git output, or None when git fails (not a repo, git missing)."""
    try:
        return subprocess.run(["git", *args], cwd=root, capture_output=True, text=True, check=True).stdout
    except (OSError, subprocess.CalledProcessError):
        return None


def collect(root: Path, today: dt.date) -> dict:
    # `-- .` keeps both to this project: the git root (Dexmart/) holds other work lines.
    log = git(root, "log", "-1", "--format=%cs %s", "--", ".")
    status = git(root, "status", "--porcelain", "-uall", "--", ".")
    lines = status.splitlines() if status is not None else []
    h, e = handoff_date(root), newest_dated(root / "docs/evidence")
    return {
        "today": today.isoformat(),
        "handoff_last_updated": h,
        "newest_evidence": e,
        "newest_progress_report": newest_dated(root / "docs/progress"),
        # Day resolution only: same-day evidence after the handoff is not detected.
        "evidence_newer_than_handoff": UNKNOWN if UNKNOWN in (h, e) else e > h,
        "last_commit": log.strip() if log else UNKNOWN,
        "uncommitted_modified_files": sum(not s.startswith("??") for s in lines) if status is not None else UNKNOWN,
        "uncommitted_untracked_files": sum(s.startswith("??") for s in lines) if status is not None else UNKNOWN,
        "blocker_candidates": blocker_candidates(root),
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root", type=Path, default=PROJECT)
    args = ap.parse_args()
    print(json.dumps(collect(args.root, dt.date.today()), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
