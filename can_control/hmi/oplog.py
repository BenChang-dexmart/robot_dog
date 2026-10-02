"""Operation log: one JSON Lines file per local day in ~/dexmart_hmi_logs/ (operator 2026-10-01). Not evidence.

A failed write never raises into the GUI; ``error`` keeps the text so the window can show it.
"""

from __future__ import annotations

import json
import time
from datetime import datetime
from pathlib import Path

DEFAULT_DIR = Path.home() / "dexmart_hmi_logs"


class OpLog:
    def __init__(self, folder: Path = DEFAULT_DIR, source: str = "MOCK", now=time.time) -> None:
        self.folder, self.source, self.now = Path(folder), source, now
        self.error: str | None = None
        self.count = 0

    @property
    def path(self) -> Path:
        return self.folder / f"{datetime.fromtimestamp(self.now()).strftime('%Y-%m-%d')}.jsonl"

    def write(self, event: dict) -> bool:
        record = {"ts": datetime.fromtimestamp(self.now()).isoformat(timespec="milliseconds"), "source": self.source}
        record.update({k: v for k, v in event.items() if k != "t"})
        try:
            self.folder.mkdir(mode=0o700, parents=True, exist_ok=True)
            with self.path.open("a", encoding="utf-8") as fh:
                fh.write(json.dumps(record, ensure_ascii=False, default=str) + "\n")
        except OSError as exc:
            self.error = f"{type(exc).__name__}: {exc}"
            return False
        self.error = None
        self.count += 1
        return True
