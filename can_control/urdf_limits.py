"""Offline: propose joint limits for one leg from the URDF kinematics and the CAD meshes.

Nothing here touches CAN, ROS or ``config/motors.json``. The result is a PROPOSAL (``PROVISIONAL``, not hardware
verified) in joint coordinates q (the URDF angle); the raw motor limits follow only after the bench gives
``zero_offset`` (see ``can_control/leg_candidate.py``). The bench reference is a STANDING pose (``STAND_DEG``).

Method (numpy only):
1. Sample every link mesh into a surface point cloud (triangles are subdivided until their edges are short,
   then reduced to one point per voxel).
2. Sweep the three leg joints over their URDF limits on a regular grid. A pose collides when two non-adjacent
   links come closer than ``clearance``. A pair of leg links that is already closer than that at q = 0 uses half
   its q = 0 distance; the base-thigh pair touches at q = 0 and is left UNCHECKED (see ``collision_grid``).
3. Take the box that contains the stand pose, has the largest angular volume and whose 5 degree grid nodes are all free in
   this proxy (poses between nodes are not checked: 5 degrees on a 0.2 m link is about 17 mm), then pull every
   end in by ``margin`` (default 5 degrees, an operator-adjustable suggestion).

Not modelled: the ground (the bench leg hangs; the ground height depends on the stand), the other legs, the
harness and cables, motor torque, and the real hard stops. Point clouds approximate the surface to about the
voxel size and the base distance field is quantised to a 5 mm cell (up to about 9 mm), so ``clearance`` is a
deliberately generous 8 mm. Neighbouring links (base-hip, hip-thigh, thigh-calf, so also the knee folding onto the
thigh) are not checked. Compare with the bench travel on Monday.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np

from can_control.hmi.urdf_model import URDF_PATH, UrdfModel

SPACING_M = 0.008
VOXEL_M = 0.005
CLEARANCE_M = 0.008
STEP_DEG = 5.0
MARGIN_DEG = 5.0
JOINT_KINDS = ("hip", "thigh", "calf")
# Standing pose in URDF joint angles (deg), the same for RR and RL. PROVISIONAL, kinematic only (no centre of mass, no
# torque, no ground model). The URDF zero pose already stands: the lowest points of the foot mesh sit under the thigh joint
# (|dy| < 12 mm) and about 0.29 m below it, with the knee bent about 90 degrees (the CAD assembly pose; whether the real
# dog stands like that is UNKNOWN until the bench). NOTE: the ``*_foot`` frame is not on the sole (it is 0.154 m behind
# the knee), so the foot position is taken from the foot MESH, never from that frame. Another stand pose can be set here
# (it must be free in the proxy with its +-5 / +-10 degree neighbours, see ``stand_report``).
STAND_DEG = {"hip": 0.0, "thigh": 0.0, "calf": 0.0}
BASE_CROP_M = 0.45          # base points farther than this from the hip joint cannot touch the leg
FIELD_CAP_M = 0.03          # the base distance field is exact up to here and saturates beyond
# Link pairs that are not neighbours in the kinematic chain (neighbours always touch at the joint).
# The first three do not depend on the hip angle (hip, thigh, calf and foot turn together), so they are
# computed on a (thigh, calf) table; the base pairs use the base distance field.
LEG_PAIRS = (("hip", "calf"), ("hip", "foot"), ("thigh", "foot"))
BASE_PAIRS = (("base", "thigh"), ("base", "calf"), ("base", "foot"))
PAIRS = LEG_PAIRS + BASE_PAIRS


def load_triangles(path: Path) -> np.ndarray:
    """Binary STL -> (n, 3, 3) float64 vertices."""

    raw = Path(path).read_bytes()
    if raw[:5] == b"solid" and b"facet" in raw[:300]:
        raise ValueError(f"{path}: ASCII STL is not supported")
    count = int(np.frombuffer(raw[80:84], dtype="<u4")[0])
    data = np.frombuffer(raw[84:84 + 50 * count], dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    return data["v"].astype(float)


def sample_surface(tri: np.ndarray, spacing: float = SPACING_M, voxel: float = VOXEL_M) -> np.ndarray:
    """Subdivide triangles until every edge is <= spacing, then keep one vertex per voxel."""

    for _ in range(10):
        edges = np.stack([np.linalg.norm(tri[:, i] - tri[:, (i + 1) % 3], axis=1) for i in range(3)], axis=1)
        long_ = edges.max(axis=1) > spacing
        if not long_.any():
            break
        keep, big = tri[~long_], tri[long_]
        a, b, c = big[:, 0], big[:, 1], big[:, 2]
        ab, bc, ca = (a + b) / 2, (b + c) / 2, (c + a) / 2
        tri = np.concatenate([keep, np.stack([a, ab, ca], 1), np.stack([ab, b, bc], 1),
                              np.stack([ca, bc, c], 1), np.stack([ab, bc, ca], 1)])
    pts = tri.reshape(-1, 3)
    cell = np.floor(pts / voxel).astype(np.int64)
    cell -= cell.min(axis=0)
    span = cell.max(axis=0) + 1
    _, index = np.unique((cell[:, 0] * span[1] + cell[:, 1]) * span[2] + cell[:, 2], return_index=True)   # 1-D keys: fast
    return pts[np.sort(index)]


def min_distance(a: np.ndarray, b: np.ndarray, give_up_above: float) -> float:
    """Smallest point-to-point distance; returns early with a larger value when the boxes are far apart."""

    gap = np.maximum(0.0, np.maximum(a.min(0) - b.max(0), b.min(0) - a.max(0)))
    if float(np.linalg.norm(gap)) > give_up_above:
        return float(np.linalg.norm(gap))
    best = np.inf
    b2 = (b * b).sum(1)
    for i in range(0, len(a), 512):
        blk = a[i:i + 512]
        d2 = (blk * blk).sum(1)[:, None] + b2[None, :] - 2.0 * blk @ b.T
        best = min(best, float(d2.min()))
    return math.sqrt(max(best, 0.0))


class BaseField:
    """Distance (m) from a point to the nearest base surface sample, on a voxel grid: exact to about a cell
    diagonal (the value of the cell the point falls in), saturated beyond ``cap``."""

    def __init__(self, points: np.ndarray, voxel: float = VOXEL_M, cap: float = FIELD_CAP_M) -> None:
        self.h, self.cap = voxel, cap
        reach = int(math.ceil(cap / voxel))
        self.origin = points.min(0) - (reach + 1) * voxel
        cells = np.floor((points - self.origin) / voxel).astype(np.int64)
        shape = tuple(int(c) + reach + 2 for c in cells.max(0))
        occupied = np.zeros(shape, dtype=bool)
        occupied[tuple(cells.T)] = True
        dist = np.full(shape, cap + voxel, dtype=np.float32)
        offsets = [(x, y, z) for x in range(-reach, reach + 1) for y in range(-reach, reach + 1)
                   for z in range(-reach, reach + 1) if 0 < x * x + y * y + z * z <= reach * reach]
        dist[occupied] = 0.0
        for x, y, z in sorted(offsets, key=lambda o: o[0] ** 2 + o[1] ** 2 + o[2] ** 2):
            d = math.sqrt(x * x + y * y + z * z) * voxel
            shifted = np.roll(occupied, (x, y, z), axis=(0, 1, 2))   # the padding keeps the wrap-around empty
            np.minimum(dist, np.where(shifted, np.float32(d), np.float32(cap + voxel)), out=dist)
        self.dist = dist

    def query(self, pts: np.ndarray) -> np.ndarray:
        idx = np.floor((pts - self.origin) / self.h).astype(np.int64)
        inside = np.all((idx >= 0) & (idx < np.array(self.dist.shape)), axis=1)
        out = np.full(len(pts), self.cap + self.h, dtype=np.float32)
        i = idx[inside]
        out[inside] = self.dist[i[:, 0], i[:, 1], i[:, 2]]
        return out


@dataclass
class LegModel:
    leg: str
    urdf: UrdfModel
    clouds: dict[str, np.ndarray]          # hip / thigh / calf / foot points in their link frames
    field: BaseField
    joints: dict[str, str]                 # kind -> URDF joint name
    lower: dict[str, float]
    upper: dict[str, float]

    def link(self, kind: str) -> str:
        return f"{self.leg}_{kind}"

    def world(self, q: dict[str, float]) -> dict[str, np.ndarray]:
        """World (base-frame) points of every leg cloud for the joint angles ``q`` (kind -> angle)."""

        fk = self.urdf.fk({self.joints[k]: v for k, v in q.items()})
        return {kind: pts @ fk[self.link(kind)][:3, :3].T + fk[self.link(kind)][:3, 3]
                for kind, pts in self.clouds.items()}


def _crop_triangles(tri: np.ndarray, centre: np.ndarray, radius: float) -> np.ndarray:
    """Keep triangles whose bounding box meets the cube around ``centre`` (large flat faces stay whole)."""

    lo, hi = tri.min(axis=1), tri.max(axis=1)
    return tri[np.all((hi >= centre - radius) & (lo <= centre + radius), axis=1)]


def build_leg(leg: str, urdf: UrdfModel | None = None) -> LegModel:
    urdf = urdf or UrdfModel()
    joints = {k: f"{leg}_{k}_joint" for k in JOINT_KINDS}
    hip_origin = urdf.joint_world(joints["hip"])[0]
    clouds = {}
    for kind in ("hip", "thigh", "calf", "foot"):
        path = urdf.mesh_path(f"{leg}_{kind}")
        assert path is not None, kind
        clouds[kind] = sample_surface(load_triangles(path))
    base_path = urdf.mesh_path("base_link")
    assert base_path is not None
    base = sample_surface(_crop_triangles(load_triangles(base_path), hip_origin, BASE_CROP_M))
    base = base[np.linalg.norm(base - hip_origin, axis=1) <= BASE_CROP_M]
    lower = {k: float(urdf.joints[joints[k]].lower) for k in JOINT_KINDS}   # type: ignore[arg-type]
    upper = {k: float(urdf.joints[joints[k]].upper) for k in JOINT_KINDS}   # type: ignore[arg-type]
    return LegModel(leg, urdf, clouds, BaseField(base), joints, lower, upper)


def leg_pair_distances(world: dict[str, np.ndarray], give_up_above: float) -> dict[tuple[str, str], float]:
    return {(a, b): min_distance(world[a], world[b], give_up_above) for a, b in LEG_PAIRS}


def base_pair_metrics(model: LegModel, world: dict[str, np.ndarray], clearance: float) -> dict[tuple[str, str], tuple[float, np.ndarray]]:
    """(smallest distance, boolean mask of the moving link's points closer than ``clearance``) per base pair."""

    out = {}
    for pair in BASE_PAIRS:
        d = model.field.query(world[pair[1]])
        out[pair] = (float(d.min()), d < clearance)
    return out


def axis_values(lower: float, upper: float, step: float, extra: float | None = None) -> np.ndarray:
    """Grid that contains 0 exactly, both URDF limits and ``extra`` (the stand angle); a node closer than a hundredth
    of a step to one of those replaces the regular grid value."""

    if not lower <= 0.0 <= upper:
        raise ValueError("the URDF zero pose must lie inside the joint limits")
    vals = sorted(set(np.round(np.concatenate([np.arange(0.0, lower - 1e-9, -step), np.arange(0.0, upper + 1e-9, step)]), 9)))
    for end in (lower, upper) + (() if extra is None else (extra,)):
        vals = [v for v in vals if abs(v - end) > 0.01 * step] + [end]
    return np.array(sorted(vals))


def collision_grid(model: LegModel, clearance: float = CLEARANCE_M, step_deg: float = STEP_DEG):
    """Boolean array [hip, thigh, calf] (True = collides), the axis values and per-pair statistics.

    A pair that is farther apart than ``clearance`` at q = 0 collides when it comes closer than ``clearance``.
    A pair that already touches at q = 0 (thigh and base: the thigh sits against the hip housing) is NOT checked:
    a point-cloud distance cannot tell structural contact from penetration, and the tried contact-patch rules either
    flagged every pose or none. It is reported under ``unchecked_pairs``, so the hip and thigh limits carry no
    thigh-versus-body check.
    """

    step = math.radians(step_deg)
    axes = [axis_values(model.lower[k], model.upper[k], step, math.radians(STAND_DEG[k])) for k in JOINT_KINDS]
    zero_world = model.world({k: 0.0 for k in JOINT_KINDS})
    nominal = {**leg_pair_distances(zero_world, np.inf),
               **{p: m[0] for p, m in base_pair_metrics(model, zero_world, clearance).items()}}
    leg_thr = {p: min(clearance, 0.5 * nominal[p]) for p in LEG_PAIRS}
    hits = {p: 0 for p in PAIRS}
    # Leg-internal pairs: (thigh, calf) table, valid for every hip angle.
    table = np.zeros((len(axes[1]), len(axes[2])), dtype=bool)
    table_pair: dict[tuple[int, int], tuple[str, str]] = {}
    for j, t in enumerate(axes[1]):
        for k, c in enumerate(axes[2]):
            d = leg_pair_distances(model.world({"hip": 0.0, "thigh": t, "calf": c}), clearance)
            for pair in LEG_PAIRS:
                if d[pair] < leg_thr[pair]:
                    table[j, k] = True
                    table_pair[(j, k)] = pair
    grid = np.zeros([len(a) for a in axes], dtype=bool)
    for i, h in enumerate(axes[0]):
        for j, t in enumerate(axes[1]):
            for k, c in enumerate(axes[2]):
                if table[j, k]:
                    grid[i, j, k] = True
                    hits[table_pair[(j, k)]] += 1
                    continue
                metrics = base_pair_metrics(model, model.world({"hip": h, "thigh": t, "calf": c}), clearance)
                for pair, (dmin, close) in metrics.items():
                    if nominal[pair] < clearance:
                        continue                  # touches at q = 0 (structural contact): UNCHECKED, see unchecked_pairs
                    bad = dmin < clearance
                    if bad:
                        grid[i, j, k] = True
                        hits[pair] += 1
                        break
    stats = {
        "nominal_distance_m": {"-".join(p): round(v, 4) for p, v in nominal.items()},
        "unchecked_pairs": ["-".join(p) for p in BASE_PAIRS if nominal[p] < clearance],
        "poses_flagged_first_by_pair": {"-".join(p): n for p, n in hits.items()},
    }
    return grid, axes, stats


def best_box(grid: np.ndarray, axes: list[np.ndarray], zero: tuple[int, int, int]) -> tuple[list[int], list[int]]:
    """Collision-free index box around the anchor node ``zero`` (the stand pose) with the largest angular volume
    (exhaustive over hip and thigh ranges)."""

    if grid[zero]:
        raise ValueError("the anchor pose collides in the proxy; the clearance or meshes need a look")
    ang = [np.degrees(a) for a in axes]
    best, best_box_ = -1.0, None
    for lo0 in range(zero[0] + 1):
        for hi0 in range(zero[0], grid.shape[0]):
            for lo1 in range(zero[1] + 1):
                for hi1 in range(zero[1], grid.shape[1]):
                    line = grid[lo0:hi0 + 1, lo1:hi1 + 1, :].any(axis=(0, 1))
                    if line[zero[2]]:
                        continue
                    lo2 = zero[2]
                    while lo2 > 0 and not line[lo2 - 1]:
                        lo2 -= 1
                    hi2 = zero[2]
                    while hi2 < len(line) - 1 and not line[hi2 + 1]:
                        hi2 += 1
                    volume = ((ang[0][hi0] - ang[0][lo0]) + 1.0) * ((ang[1][hi1] - ang[1][lo1]) + 1.0) * \
                        ((ang[2][hi2] - ang[2][lo2]) + 1.0)
                    if volume > best:
                        best, best_box_ = volume, ([lo0, lo1, lo2], [hi0, hi1, hi2])
    assert best_box_ is not None
    return best_box_


def single_axis_range(grid: np.ndarray, axes: list[np.ndarray], zero: tuple[int, int, int], ax: int) -> tuple[float, float]:
    """Free range of one joint with the other two at the anchor pose (contiguous around the anchor)."""

    idx = list(zero)
    idx[ax] = slice(None)
    line = grid[tuple(idx)]
    z = zero[ax]
    lo = z
    while lo > 0 and not line[lo - 1]:
        lo -= 1
    hi = z
    while hi < len(line) - 1 and not line[hi + 1]:
        hi += 1
    return float(axes[ax][lo]), float(axes[ax][hi])


def inset(lo: float, hi: float, margin: float, anchor: float = 0.0) -> tuple[float, float]:
    """Pull each end in by ``margin`` but never past ``anchor`` (the stand pose stays inside)."""

    return min(anchor, lo + margin) if lo < anchor else lo, max(anchor, hi - margin) if hi > anchor else hi


def stand_report(model: LegModel, clearance: float = CLEARANCE_M) -> dict:
    """Geometry of the stand pose and whether it and its +-5 / +-10 degree neighbours are free in the proxy."""

    q = {k: math.radians(v) for k, v in STAND_DEG.items()}
    for k in JOINT_KINDS:
        if not model.lower[k] <= q[k] <= model.upper[k]:
            raise ValueError(f"{model.leg}_{k}: stand angle outside the URDF limit")
    fk = model.urdf.fk({model.joints[k]: v for k, v in q.items()})
    thigh, knee = (fk[model.link(n)][:3, 3] for n in ("thigh", "calf"))
    sole = model.world(q)["foot"]
    sole = sole[sole[:, 2] < sole[:, 2].min() + 0.01].mean(axis=0)      # lowest points of the foot mesh (Z is up)
    zero_world = model.world({k: 0.0 for k in JOINT_KINDS})
    nominal = {**leg_pair_distances(zero_world, np.inf),
               **{p: m[0] for p, m in base_pair_metrics(model, zero_world, clearance).items()}}
    thr = {p: min(clearance, 0.5 * nominal[p]) for p in LEG_PAIRS}

    def free(pose: dict[str, float]) -> bool:
        w = model.world(pose)
        if any(d < thr[p] for p, d in leg_pair_distances(w, clearance).items()):
            return False
        return all(not (nominal[p] >= clearance and m[0] < clearance) for p, m in base_pair_metrics(model, w, clearance).items())

    d5, d10 = math.radians(5), math.radians(10)
    neighbours = [{"hip": q["hip"] + h, "thigh": q["thigh"] + t, "calf": q["calf"] + c}
                  for h in (-d10, 0, d10) for t in (-d5, 0, d5) for c in (-d5, 0, d5)]
    base_d = {"-".join(p): round(m[0], 4) for p, m in base_pair_metrics(model, model.world(q), clearance).items()}
    return {
        "q_deg": dict(STAND_DEG), "q_rad": {k: round(v, 4) for k, v in q.items()},
        "foot_below_thigh_joint_m": round(float(thigh[2] - sole[2]), 3),
        "foot_behind_thigh_joint_m": round(float(sole[1] - thigh[1]), 3),   # +Y of the base is the rear; 0 = foot under the joint
        "knee_behind_thigh_joint_m": round(float(knee[1] - thigh[1]), 3),   # the knee points to the rear in this URDF
        "margin_to_urdf_limit_deg": {k: round(min(math.degrees(q[k] - model.lower[k]), math.degrees(model.upper[k] - q[k])), 1)
                                     for k in JOINT_KINDS},
        "node_free": free(q), "neighbourhood_free": all(free(n) for n in neighbours),
        "base_distance_m_capped_at_0.03": base_d,
        "note": "kinematic only; base-thigh is UNCHECKED; no centre of mass, torque or ground model",
    }


def propose_leg(leg: str, *, clearance: float = CLEARANCE_M, step_deg: float = STEP_DEG,
                margin_deg: float = MARGIN_DEG, urdf: UrdfModel | None = None) -> dict:
    model = build_leg(leg, urdf)
    grid, axes, stats = collision_grid(model, clearance, step_deg)
    stand = stand_report(model, clearance)
    if not (stand["node_free"] and stand["neighbourhood_free"]):
        raise ValueError(f"{leg}: the stand pose is not free in the collision proxy")
    zero = tuple(int(np.argmin(np.abs(a - math.radians(STAND_DEG[k])))) for a, k in zip(axes, JOINT_KINDS))
    for a, k, i in zip(axes, JOINT_KINDS, zero):
        assert abs(a[i] - math.radians(STAND_DEG[k])) < 1e-6, f"{k}: stand angle is not a grid node"
    lo, hi = best_box(grid, axes, zero)  # type: ignore[arg-type]
    margin = math.radians(margin_deg)
    joints = {}
    for ax, kind in enumerate(JOINT_KINDS):
        sa_lo, sa_hi = single_axis_range(grid, axes, zero, ax)  # type: ignore[arg-type]
        box_lo, box_hi = float(axes[ax][lo[ax]]), float(axes[ax][hi[ax]])
        stand_q = math.radians(STAND_DEG[kind])
        p_lo, p_hi = inset(box_lo, box_hi, margin, stand_q)
        if not p_lo < stand_q < p_hi:
            raise ValueError(f"{leg}_{kind}: the proposed limit [{p_lo:.4f}, {p_hi:.4f}] must contain the stand angle {stand_q:.4f} "
                             "strictly (the stand pose sits on the edge of the free box)")
        joints[f"{leg}_{kind}"] = {
            "stand_q_rad": round(stand_q, 4),
            "urdf_limit_rad": [model.lower[kind], model.upper[kind]],
            "single_axis_free_rad": [round(sa_lo, 4), round(sa_hi, 4)],
            "collision_free_box_rad": [round(box_lo, 4), round(box_hi, 4)],
            "proposed_q_limit_rad": [round(p_lo, 4), round(p_hi, 4)],
            "proposed_q_limit_deg": [round(math.degrees(p_lo), 1), round(math.degrees(p_hi), 1)],
        }
    return {
        "leg": leg,
        "grid_poses": int(grid.size),
        "colliding_poses": int(grid.sum()),
        "pair_stats": stats,
        "stand": stand,
        "joints": joints,
    }


def build_document(legs: tuple[str, ...] = ("RR", "RL"), **kwargs) -> dict:
    urdf = UrdfModel()
    return {
        "generated_by": "can_control.urdf_limits (offline; no CAN, no ROS)",
        "generated_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        "category": "DERIVED from URDF kinematics + CAD meshes; PROVISIONAL; NOT hardware verified",
        "not_written_to": "config/motors.json (enabled_in_config is the real enable gate)",
        "frame": "q = URDF joint angle in rad; the bench reference is the STAND pose (stand_q_rad); raw motor limits need "
                 "zero_offset and direction from the bench (can_control/leg_candidate.py)",
        "urdf": {"path": Path(URDF_PATH).resolve().relative_to(Path(__file__).resolve().parents[1]).as_posix(), "sha256": hashlib.sha256(Path(URDF_PATH).read_bytes()).hexdigest()},
        "method": {
            "surface_spacing_m": SPACING_M, "voxel_m": VOXEL_M, "clearance_m": kwargs.get("clearance", CLEARANCE_M),
            "grid_step_deg": kwargs.get("step_deg", STEP_DEG), "margin_deg": kwargs.get("margin_deg", MARGIN_DEG),
            "pairs": ["-".join(p) for p in PAIRS],
            "not_modelled": ["ground / stand height", "other legs", "harness and cables", "torque and gravity",
                             "real mechanical hard stops (measure on the bench)",
                             "neighbouring links: base-hip, hip-thigh, thigh-calf (knee folding onto the thigh)",
                             "poses between the grid nodes"],
            "unchecked_pairs_note": "a pair that touches at q = 0 (base-thigh) is not checked: hip and thigh limits carry "
                                    "no thigh-versus-body check",
            "box_meaning": "every grid node inside the box is free in the proxy (not every pose)",
        },
        "legs": {leg: propose_leg(leg, urdf=urdf, **kwargs) for leg in legs},
    }


def main(argv: list[str] | None = None) -> int:
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=root / "config/motors.urdf_limits_proposal.json")
    parser.add_argument("--legs", nargs="+", default=["RR", "RL"])
    parser.add_argument("--step-deg", type=float, default=STEP_DEG)
    parser.add_argument("--margin-deg", type=float, default=MARGIN_DEG)
    parser.add_argument("--clearance-m", type=float, default=CLEARANCE_M)
    args = parser.parse_args(argv)
    if args.out.resolve() == (root / "config/motors.json").resolve() or args.out.name == "motors.json":
        raise SystemExit("refusing to write config/motors.json; this tool only writes a proposal file")
    if args.out.exists():
        raise SystemExit(f"{args.out} already exists; move or delete it first (a reviewed proposal is never overwritten)")
    doc = build_document(tuple(args.legs), step_deg=args.step_deg, margin_deg=args.margin_deg,
                         clearance=args.clearance_m)
    args.out.write_text(json.dumps(doc, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
