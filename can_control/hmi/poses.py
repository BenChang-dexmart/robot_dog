"""Named pose files under config/poses/ (design note §18.6). No Qt, no ROS; loading never sends anything.

A pose is URDF joint angles in rad keyed by URDF joint name, plus where they came from: the URDF file (path and
sha256), the data source and the calibration the GUI had when it was saved. All of it is PROVISIONAL.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
POSES_DIR = REPO / "config" / "poses"
FORMAT = "dexmart-pose/1"
NOTE = ("PROVISIONAL：URDF 關節角（rad），URDF 是 CAD 模型、不是硬體真值；"
        "標定是存檔當下的來源值，未經 Gate 驗證。")


class PoseError(ValueError):
    pass


def sha256(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _rel(path: Path) -> str:
    path = Path(path).resolve()
    return str(path.relative_to(REPO)) if path.is_relative_to(REPO) else str(path)


def check_name(name: str) -> str:
    name = name.strip()
    if not name:
        raise PoseError("名稱不可空白")
    if any(c in name for c in "/\\\0") or name.startswith("."):
        raise PoseError("名稱不可含 / 或 \\，也不可用 . 開頭")
    return name


def save_pose(name: str, angles: dict[str, float], urdf_path: Path, *, source: str,
              calibration: dict[str, dict] | None = None, directory: Path = POSES_DIR,
              now: datetime | None = None) -> Path:
    """Write a new pose file; an existing name is refused (never overwritten)."""
    name = check_name(name)
    if not all(math.isfinite(v) for v in angles.values()):
        raise PoseError("角度含非有限數值")
    path = Path(directory) / f"{name}.json"
    record = {"format": FORMAT, "name": name,
              "created": (now or datetime.now().astimezone()).isoformat(timespec="seconds"),
              "urdf": {"path": _rel(urdf_path), "sha256": sha256(urdf_path)},
              "source": source, "calibration": calibration or {},
              "joints_rad": {j: round(float(v), 6) for j, v in sorted(angles.items())}, "note": NOTE}
    Path(directory).mkdir(parents=True, exist_ok=True)
    try:
        with path.open("x", encoding="utf-8") as fh:      # "x": fails if the file exists
            fh.write(json.dumps(record, ensure_ascii=False, indent=2) + "\n")
    except FileExistsError:
        raise PoseError(f"已有同名姿勢「{name}」，換個名字（不覆寫）") from None
    return path


@dataclass
class Pose:
    name: str
    path: Path
    created: str
    urdf_path: str
    urdf_sha256: str
    angles: dict[str, float]                       # only joints known to the current URDF, clamped to its range
    urdf_matches: bool
    unknown: list[str] = field(default_factory=list)   # joint names in the file the URDF does not have
    missing: list[str] = field(default_factory=list)   # URDF joints the file does not have (preview kept)
    clamped: list[str] = field(default_factory=list)   # values outside the URDF range


def load_pose(path: Path, urdf_path: Path, ranges: dict[str, tuple[float | None, float | None]]) -> Pose:
    """Read and check a pose file against the current URDF. ``ranges``: URDF joint -> (lower, upper)."""
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        if data.get("format") != FORMAT:
            raise PoseError(f"格式不是 {FORMAT}：{data.get('format')!r}")
        raw = data["joints_rad"]
        name, created, urdf = str(data["name"]), str(data["created"]), data["urdf"]
        file_sha = str(urdf["sha256"])
        values = {str(j): float(v) for j, v in raw.items()}
    except PoseError:
        raise
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as exc:
        raise PoseError(f"讀不到姿勢檔：{type(exc).__name__}: {exc}") from None
    bad = [j for j, v in values.items() if not math.isfinite(v)]
    if bad:
        raise PoseError(f"非有限數值：{'、'.join(bad)}")
    angles, clamped = {}, []
    for j, v in values.items():
        if j not in ranges:
            continue
        lo, hi = ranges[j]
        c = min(hi, max(lo, v)) if lo is not None and hi is not None else v
        if c != v:
            clamped.append(j)
        angles[j] = c
    return Pose(name=name, path=Path(path), created=created, urdf_path=str(urdf.get("path", "")), urdf_sha256=file_sha,
                angles=angles, urdf_matches=file_sha == sha256(urdf_path),
                unknown=sorted(set(values) - set(ranges)), missing=sorted(set(ranges) - set(values)), clamped=clamped)


def list_poses(directory: Path = POSES_DIR) -> list[Path]:
    d = Path(directory)
    return sorted(d.glob("*.json")) if d.is_dir() else []
