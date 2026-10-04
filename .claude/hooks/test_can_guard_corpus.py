"""The guard must not weaken on the fixed corpus (guard_corpus.jsonl): a decision that was deny/ask may not become None.

Offline: strings are fed to can_guard.decide; nothing is executed. See guard_corpus.py for how to refresh the snapshot.
"""

import importlib.util
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location("guard_corpus", Path(__file__).with_name("guard_corpus.py"))
corpus = importlib.util.module_from_spec(spec)
spec.loader.exec_module(corpus)

# (command, state): the snapshot says deny/ask, the current guard says None, and that is intended. Keep this short and
# dated; every entry is a decision the operator accepted.
CORPUS_EXCEPTIONS: dict[tuple[str, str], str] = {}


@pytest.fixture(scope="module")
def guard():
    return corpus.load_guard()


@pytest.fixture(scope="module")
def snapshot():
    entries = corpus.read_snapshot()
    if not entries:
        # The guard denies Claude running guard_corpus.py (its sample list names MOTION), so the operator builds the
        # snapshot; until then the corpus checks cannot run and must not block the fence stamp of a full run.
        pytest.skip("guard_corpus.jsonl is missing: the operator runs `python3 .claude/hooks/guard_corpus.py --rebuild`")
    return entries


def test_every_test_string_is_in_the_snapshot(snapshot):
    missing = sorted(set(corpus.collect()) - {e["command"] for e in snapshot})
    assert not missing, (f"{len(missing)} new string(s) not in the snapshot, e.g. {missing[0][:80]!r}: run "
                         "`python3 .claude/hooks/guard_corpus.py --rebuild` and review `git diff` of the jsonl")


def test_no_deny_or_ask_became_none(guard, snapshot):
    weakened = []
    for entry in snapshot:
        now = corpus.judge(guard, entry["command"])
        for state in corpus.STATES:
            if entry.get(state) in ("deny", "ask") and now[state] is None and (entry["command"], state) not in CORPUS_EXCEPTIONS:
                weakened.append((state, entry[state], entry["command"][:100]))
    assert not weakened, "guard weakened on the corpus (was deny/ask, now None):\n" + "\n".join(map(str, weakened))


def test_decisions_match_the_snapshot_exactly(guard, snapshot):
    # Any change (including None -> deny, or deny -> ask) must go through --rebuild so it shows up in git diff.
    changes = corpus.diff(snapshot, corpus.build(guard))
    assert not changes, (f"{len(changes)} decision(s) differ from the snapshot, e.g. {changes[0]}: if intended run "
                         "`python3 .claude/hooks/guard_corpus.py --rebuild` and commit the jsonl with the guard")
