"""Offline asset builder: decimated copies of the CRA-373 URDF meshes for the HMI 3D view.

Reads the original URDF and STL files READ-ONLY (outside the repo), writes:
  can_control/hmi/assets/cra373/cra373.urdf       byte-identical copy (checked by SHA-256)
  can_control/hmi/assets/cra373/meshes/*.stl      decimated binary STL, same file names
  can_control/hmi/assets/cra373/PROVENANCE.md     source, hashes, method, counts, fidelity checks

The built assets ship with the package; this tool is only needed to rebuild them. The source model (cra373.urdf and
meshes/) is not shipped; pass its folder with --src (default: CRA373_isaacsim next to the repository).

Usage (from the project root, system Python with VTK):
  /usr/bin/python3 -m can_control.hmi.build_assets [--src DIR] [--budget base_link=24000,hip=5000,...]
"""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import shutil
import time
from pathlib import Path

import vtkmodules.all as vtk

from .urdf_model import ASSET_DIR, UrdfModel

# Default source folder (not shipped): CRA373_isaacsim next to the repository; override with --src.
DEFAULT_SRC = Path(__file__).resolve().parents[3] / "CRA373_isaacsim"
# Target triangles per mesh kind. Feet (752) are left as they are.
DEFAULT_BUDGET = {"base_link": 20000, "hip": 4000, "thigh": 4500, "calf": 2000, "foot": 0}


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def edge_counts(poly) -> tuple[int, int]:
    """(boundary edges, non-manifold edges): open seams and edges shared by more than two triangles."""
    counts = []
    for boundary in (True, False):
        fe = vtk.vtkFeatureEdges()
        fe.SetInputData(poly)
        fe.SetBoundaryEdges(boundary)
        fe.SetNonManifoldEdges(not boundary)
        fe.FeatureEdgesOff()
        fe.ManifoldEdgesOff()
        fe.Update()
        counts.append(fe.GetOutput().GetNumberOfCells())
    return counts[0], counts[1]


def decimate(poly, target: int):
    n = poly.GetNumberOfPolys()
    if target <= 0 or n <= target:
        return poly
    d = vtk.vtkQuadricDecimation()
    d.SetInputData(poly)
    d.SetTargetReduction(1.0 - target / n)
    d.VolumePreservationOn()
    d.Update()
    return d.GetOutput()


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--src", type=Path, default=DEFAULT_SRC, help="folder with cra373.urdf and meshes/")
    ap.add_argument("--budget", default="", help="override, e.g. base_link=24000,thigh=5000")
    args = ap.parse_args(argv)
    budget = dict(DEFAULT_BUDGET)
    for item in filter(None, args.budget.split(",")):
        key, value = item.split("=")
        budget[key.strip()] = int(value)

    src_urdf = args.src / "cra373.urdf"
    (ASSET_DIR / "meshes").mkdir(parents=True, exist_ok=True)
    shutil.copyfile(src_urdf, ASSET_DIR / "cra373.urdf")
    if sha256(src_urdf) != sha256(ASSET_DIR / "cra373.urdf"):
        raise SystemExit("URDF copy is not byte-identical")
    model = UrdfModel(src_urdf)

    rows, t_all = [], time.perf_counter()
    for link in model.link_order:
        src = model.mesh_path(link)
        if src is None:
            continue
        kind = "base_link" if link == "base_link" else link.split("_", 1)[1]
        t0 = time.perf_counter()
        reader = vtk.vtkSTLReader()  # merges coincident points by default
        reader.SetFileName(str(src))
        reader.Update()
        orig = reader.GetOutput()
        out = decimate(orig, budget[kind])
        dst = ASSET_DIR / model.meshes[link]
        writer = vtk.vtkSTLWriter()
        writer.SetFileName(str(dst))
        writer.SetFileTypeToBinary()
        writer.SetInputData(out)
        writer.Write()
        seconds = time.perf_counter() - t0
        bound_diff = max(abs(a - b) for a, b in zip(orig.GetBounds(), out.GetBounds())) * 1000.0
        rows.append((model.meshes[link], sha256(src), src.stat().st_size, orig.GetNumberOfPolys(),
                     out.GetNumberOfPolys(), dst.stat().st_size, bound_diff, edge_counts(orig),
                     edge_counts(out), seconds))
        print(f"{link:10s} {orig.GetNumberOfPolys():7d} -> {out.GetNumberOfPolys():6d} tris  {seconds * 1000:6.0f} ms")
    total_s = time.perf_counter() - t_all

    tri0 = sum(r[3] for r in rows)
    tri1 = sum(r[4] for r in rows)
    size1 = sum(r[5] for r in rows)
    lines = [
        "# CRA-373 減面網格來源紀錄（自動產生，勿手改）",
        "",
        f"- 產生：{dt.datetime.now().isoformat(timespec='seconds')}，`python -m can_control.hmi.build_assets`，"
        f"VTK {vtk.vtkVersion.GetVTKVersion()}",
        f"- 來源（唯讀，repo 外）：`{args.src}`",
        f"- `cra373.urdf`：逐 byte 複製，SHA-256 `{sha256(src_urdf)}`（複製後重算相同）",
        "- 方法：`vtkSTLReader`（合併重合點）→ `vtkQuadricDecimation`（`VolumePreservationOn`，"
        "`TargetReduction = 1 - 目標/原始`）→ `vtkSTLWriter` 二進位。腳掌不減面。",
        f"- 目標三角形數：{budget}",
        f"- 合計：{tri0} → {tri1} 個三角形；減面後網格 {size1 / 1e6:.2f} MB；總耗時 {total_s:.1f} 秒",
        "- 保真檢查：外框最大差（mm）；開放邊／非流形邊數（`vtkFeatureEdges`）原始 → 減面後。"
        "原始網格本身已有開放邊與非流形邊（CAD 匯出），不是減面造成的。",
        "- 這些是 CAD／模擬網格的顯示用副本，不是硬體量測。",
        "",
        "| 檔案 | 原始 SHA-256 | 原始 bytes | 原始三角形 | 減面後三角形 | 減面後 bytes | 外框差 mm | 開放邊 | 非流形邊 | 秒 |",
        "|---|---|---:|---:|---:|---:|---:|---|---|---:|",
    ]
    for name, digest, size0, n0, n1, size, bd, e0, e1, sec in rows:
        lines.append(f"| `{name}` | `{digest}` | {size0} | {n0} | {n1} | {size} | {bd:.2f} | "
                     f"{e0[0]}→{e1[0]} | {e0[1]}→{e1[1]} | {sec:.2f} |")
    (ASSET_DIR / "PROVENANCE.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"total {tri0} -> {tri1} triangles, {size1 / 1e6:.2f} MB, {total_s:.1f} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
