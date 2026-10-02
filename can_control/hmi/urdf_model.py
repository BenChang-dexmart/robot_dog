"""URDF parsing, forward kinematics and drag/limit math for the HMI 3D view.

numpy + stdlib only (no VTK, no Qt) so it can be unit-tested offline.
The URDF is a CAD/sim model, not hardware truth: its zero pose, axis signs and limits
are CAD values (docs/design/ui_inputs.md section 3).
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

ASSET_DIR = Path(__file__).resolve().parent / "assets" / "cra373"
URDF_PATH = ASSET_DIR / "cra373.urdf"


@dataclass(frozen=True)
class Joint:
    name: str
    type: str
    parent: str
    child: str
    origin: np.ndarray  # 4x4, parent link frame -> joint frame at q = 0
    axis: np.ndarray  # unit vector in the joint frame
    lower: float | None
    upper: float | None


def _vec(text: str | None, default: str) -> np.ndarray:
    return np.array([float(x) for x in (text or default).split()], dtype=float)


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF fixed-axis roll/pitch/yaw: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    """4x4 rotation about a unit axis (Rodrigues)."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0 - c
    m = np.eye(4)
    m[:3, :3] = [
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ]
    return m


class UrdfModel:
    """Kinematic tree of one URDF file (visual meshes + joints)."""

    def __init__(self, path: Path | str = URDF_PATH) -> None:
        self.path = Path(path)
        root = ET.parse(self.path).getroot()
        self.name = root.get("name", "")
        self.meshes: dict[str, str | None] = {}
        for link in root.findall("link"):
            name = link.get("name")
            visuals = link.findall("visual")
            if len(visuals) > 1:
                raise ValueError(f"{name}: more than one <visual> is not supported")
            mesh = link.find("visual/geometry/mesh")
            # The meshes are drawn in the link frame as they are; anything else would mis-render silently.
            origin = link.find("visual/origin")
            if origin is not None and (np.any(_vec(origin.get("xyz"), "0 0 0")) or
                                       np.any(_vec(origin.get("rpy"), "0 0 0"))):
                raise ValueError(f"{name}: a non-zero <visual><origin> is not supported")
            if mesh is not None and np.any(_vec(mesh.get("scale"), "1 1 1") != 1.0):
                raise ValueError(f"{name}: a mesh scale other than 1 is not supported")
            self.meshes[name] = None if mesh is None else mesh.get("filename")
        self.joints: dict[str, Joint] = {}
        for j in root.findall("joint"):
            origin = j.find("origin")
            m = np.eye(4)
            if origin is not None:
                m[:3, :3] = rpy_matrix(*_vec(origin.get("rpy"), "0 0 0"))
                m[:3, 3] = _vec(origin.get("xyz"), "0 0 0")
            axis = _vec(j.find("axis").get("xyz") if j.find("axis") is not None else None, "1 0 0")
            limit = j.find("limit")
            lo = hi = None
            if limit is not None and limit.get("lower") is not None:
                lo, hi = float(limit.get("lower")), float(limit.get("upper"))
            self.joints[j.get("name")] = Joint(
                j.get("name"), j.get("type"), j.find("parent").get("link"), j.find("child").get("link"),
                m, axis / np.linalg.norm(axis), lo, hi)
        self.parent_joint = {j.child: j for j in self.joints.values()}
        roots = [link for link in self.meshes if link not in self.parent_joint]
        if len(roots) != 1:
            raise ValueError(f"URDF must have exactly one root link, found {roots}")
        self.root = roots[0]
        # Parents before children, so fk() can walk the list once.
        order, frontier = [], [self.root]
        while frontier:
            link = frontier.pop(0)
            order.append(link)
            frontier += [j.child for j in self.joints.values() if j.parent == link]
        self.link_order = order

    @property
    def revolute(self) -> list[str]:
        return [n for n, j in self.joints.items() if j.type == "revolute"]

    def mesh_path(self, link: str) -> Path | None:
        name = self.meshes.get(link)
        return None if name is None else self.path.parent / name

    def joint_of_link(self, link: str) -> str | None:
        """Nearest movable joint at or above ``link`` (a foot selects its calf joint, the base selects none)."""
        while link in self.parent_joint:
            j = self.parent_joint[link]
            if j.type != "fixed":
                return j.name
            link = j.parent
        return None

    def fk(self, q: dict[str, float] | None = None, base: np.ndarray | None = None) -> dict[str, np.ndarray]:
        """World 4x4 transform of every link frame. Missing joints are at 0."""
        q = q or {}
        out = {self.root: np.eye(4) if base is None else np.asarray(base, dtype=float)}
        for link in self.link_order[1:]:
            j = self.parent_joint[link]
            m = out[j.parent] @ j.origin
            if j.type in ("revolute", "continuous"):
                m = m @ axis_angle(j.axis, float(q.get(j.name, 0.0)))
            out[link] = m
        return out

    def joint_world(self, name: str, q: dict[str, float] | None = None, base: np.ndarray | None = None):
        """(origin, axis) of a joint in world coordinates."""
        j = self.joints[name]
        m = self.fk(q, base)[j.parent] @ j.origin
        return m[:3, 3].copy(), m[:3, :3] @ j.axis


def clamp(value: float, lower: float | None, upper: float | None) -> float:
    if not math.isfinite(value):
        raise ValueError("angle must be finite")
    if lower is not None:
        value = max(lower, value)
    if upper is not None:
        value = min(upper, value)
    return value


def drag_step(mouse_delta: tuple[float, float], tangent_px_per_rad: tuple[float, float],
              min_px_per_rad: float = 60.0) -> float:
    """Angle change for one mouse move while dragging a joint.

    ``tangent_px_per_rad`` is the screen motion of the grabbed point per radian of joint rotation.
    Moving the mouse along it turns the joint forward. When the axis is seen nearly edge-on the
    tangent gets short; the floor keeps a small mouse move from becoming a large jump.
    """
    tx, ty = tangent_px_per_rad
    norm = math.hypot(tx, ty)
    if norm < 1e-9:
        return 0.0
    along = (mouse_delta[0] * tx + mouse_delta[1] * ty) / norm  # pixels along the tangent
    return along / max(norm, min_px_per_rad)


def raw_delta_range(urdf_lower: float, urdf_upper: float, raw_lower: float | None, raw_upper: float | None,
                    q_anchor: float, p_anchor: float) -> tuple[float, float] | None:
    """SENDABLE range in model angles while commands are raw position + drag delta (direction implicitly +1).

    p_target = p_anchor + (q - q_anchor); the driver's raw limits are shifted by the anchor and intersected
    with the URDF limits. None = nothing is sendable (raw limits unknown, or no overlap). The preview drag
    range is always the URDF range; this one is only shown as the blue band.
    """
    if raw_lower is None or raw_upper is None:
        return None
    lo = max(urdf_lower, q_anchor + raw_lower - p_anchor)
    hi = min(urdf_upper, q_anchor + raw_upper - p_anchor)
    return (lo, hi) if lo <= hi else None


def raw_target(q: float, q_anchor: float, p_anchor: float) -> float:
    return p_anchor + (q - q_anchor)


def display_angle(p: float, q_anchor: float, p_anchor: float) -> float:
    return q_anchor + (p - p_anchor)
