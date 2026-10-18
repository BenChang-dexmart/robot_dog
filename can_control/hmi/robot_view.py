"""3D robot view (approach b): VTK offscreen render -> pixel readback -> QImage painted by a QWidget.

Why not QVTKRenderWindowInteractor: it is a native child window with its own GL context; on this
Wayland desktop it needs xcb, and QWidget.grab()/offscreen Qt cannot capture it (empty screenshots).
Here Qt never sees GL: the widget paints an image, handles the mouse itself and picks with
vtkCellPicker on the offscreen renderer. Rendering is on demand only (pose or camera change),
coalesced by a 16 ms timer. GL backend: EGL by default (no X needed), DEXMART_HMI_GL=glx for GLX;
it is chosen once per process because switching EGL -> GLX in one process crashed (X BadAccess).
"""

from __future__ import annotations

import math
import os
import time

GL_BACKEND = os.environ.get("DEXMART_HMI_GL", "egl")
if GL_BACKEND == "egl":  # must be set before the first vtkRenderWindow exists
    os.environ.setdefault("VTK_DEFAULT_OPENGL_WINDOW", "vtkEGLRenderWindow")

import numpy as np  # noqa: E402
import vtkmodules.vtkInteractionStyle  # noqa: E402,F401  (registers default styles)
import vtkmodules.vtkRenderingOpenGL2  # noqa: E402,F401  (registers the OpenGL factories)
from PySide6.QtCore import QEvent, QPointF, QRectF, Qt, QTimer, Signal  # noqa: E402
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPainterPath, QPen  # noqa: E402
from PySide6.QtWidgets import QToolTip, QWidget  # noqa: E402
from vtkmodules.util.numpy_support import numpy_to_vtk, vtk_to_numpy  # noqa: E402
from vtkmodules.vtkCommonCore import vtkUnsignedCharArray  # noqa: E402
from vtkmodules.vtkCommonDataModel import vtkImageData  # noqa: E402
from vtkmodules.vtkCommonMath import vtkMatrix4x4  # noqa: E402
from vtkmodules.vtkFiltersCore import vtkPolyDataNormals  # noqa: E402
from vtkmodules.vtkFiltersSources import vtkPlaneSource  # noqa: E402
from vtkmodules.vtkIOGeometry import vtkSTLReader  # noqa: E402
from vtkmodules.vtkRenderingCore import (  # noqa: E402
    vtkActor, vtkCamera, vtkCellPicker, vtkLightKit, vtkPolyDataMapper, vtkRenderer, vtkRenderWindow, vtkTexture)

from . import theme  # noqa: E402
from .theme import T  # noqa: E402
from .urdf_model import URDF_PATH, UrdfModel, clamp, drag_step  # noqa: E402

QUICK_VIEWS = {  # direction from the robot centre to the camera, view-up. Front is -Y, right is -X.
    "oblique": ((-0.62, -1.0, 0.55), (0, 0, 1)),
    "side": ((-1.0, 0.0, 0.0), (0, 0, 1)),
    "front": ((0.0, -1.0, 0.0), (0, 0, 1)),
    "top": ((0.0, 0.0, 1.0), (0, -1, 0)),
    "rear": ((0.0, 1.0, 0.0), (0, 0, 1)),   # not on the toolbar; used by the joint sweep
    "left": ((1.0, 0.0, 0.0), (0, 0, 1)),
}
QUICK_VIEW_LABELS = {"oblique": "斜前方", "side": "正側面", "front": "正前方", "top": "上方俯視"}


def _rgb(hex_colour: str) -> tuple[float, float, float]:
    c = QColor(hex_colour)
    return c.redF(), c.greenF(), c.blueF()


def _vtk_matrix(m: np.ndarray) -> vtkMatrix4x4:
    out = vtkMatrix4x4()
    for i in range(4):
        for j in range(4):
            out.SetElement(i, j, float(m[i, j]))
    return out


def make_render_window() -> vtkRenderWindow:
    rw = vtkRenderWindow()
    rw.SetOffScreenRendering(1)
    if not rw.SupportsOpenGL():
        raise RuntimeError(f"{rw.GetClassName()} has no usable OpenGL; try DEXMART_HMI_GL=glx (needs DISPLAY)")
    return rw


class RobotAssets:
    """Meshes loaded once (with smooth normals) and shared by every view."""

    def __init__(self, model: UrdfModel | None = None) -> None:
        t0 = time.perf_counter()
        hint = "reinstall the package (meshes ship in can_control/hmi/assets/cra373)"
        if model is None and not URDF_PATH.exists():
            raise FileNotFoundError(f"HMI model missing: {URDF_PATH}; {hint}")
        self.model = model or UrdfModel()
        missing = [str(p) for link in self.model.link_order
                   if (p := self.model.mesh_path(link)) is not None and not p.exists()]
        if missing:
            raise FileNotFoundError(f"HMI meshes missing: {missing}; {hint}")
        self.poly = {}
        for link in self.model.link_order:
            path = self.model.mesh_path(link)
            if path is None:
                continue
            reader = vtkSTLReader()
            reader.SetFileName(str(path))
            normals = vtkPolyDataNormals()
            normals.SetInputConnection(reader.GetOutputPort())
            normals.SetFeatureAngle(40.0)
            normals.SplittingOn()
            normals.ConsistencyOff()  # CAD STL facets are already oriented; the meshes are not manifold
            normals.Update()
            self.poly[link] = normals.GetOutput()
        self.triangles = sum(p.GetNumberOfPolys() for p in self.poly.values())
        frames = self.model.fk()
        corners = np.array([[x, y, z, 1.0] for x in (0, 1) for y in (0, 1) for z in (0, 1)])
        pts = []
        for link, poly in self.poly.items():
            b = poly.GetBounds()
            box = np.array([[b[0] + c[0] * (b[1] - b[0]), b[2] + c[1] * (b[3] - b[2]),
                             b[4] + c[2] * (b[5] - b[4]), 1.0] for c in corners])
            pts.append((frames[link] @ box.T).T[:, :3])
        pts = np.vstack(pts)
        self.lo, self.hi = pts.min(0), pts.max(0)
        self.centre = (self.lo + self.hi) / 2
        self.radius = float(np.linalg.norm(self.hi - self.lo) / 2)
        self.ground_z = float(self.lo[2])
        self.load_s = time.perf_counter() - t0

    def kind(self, link: str) -> str:
        if link == self.model.root:
            return "body"
        return "foot" if link.endswith("_foot") else "link"


def _shadow_texture(size: int = 128) -> vtkTexture:
    yy, xx = np.mgrid[-1:1:size * 1j, -1:1:size * 1j]
    alpha = np.clip(1.0 - np.sqrt(xx ** 2 + yy ** 2), 0, 1) ** 1.6 * 70
    rgba = np.zeros((size, size, 4), dtype=np.uint8)
    rgba[..., :3] = (60, 72, 88)
    rgba[..., 3] = alpha.astype(np.uint8)
    img = vtkImageData()
    img.SetDimensions(size, size, 1)
    arr = numpy_to_vtk(rgba.reshape(-1, 4), deep=True)
    arr.SetNumberOfComponents(4)
    img.GetPointData().SetScalars(arr)
    tex = vtkTexture()
    tex.SetInputData(img)
    tex.InterpolateOn()
    return tex


class RobotView(QWidget):
    """One 3D window. ``draggable`` views turn joints; all views select joints on click and orbit on drag."""

    jointClicked = Signal(object)          # joint name or None
    jointDragged = Signal(str, float)      # joint, new angle (already clamped)
    dragFinished = Signal(str)
    cameraChanged = Signal()

    CLICK_SLOP_PX = 4.0

    def __init__(self, assets: RobotAssets, *, draggable: bool, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.assets = assets
        self.model = assets.model
        self.draggable = draggable
        self.setMinimumSize(200, 200)
        self.setMouseTracking(False)
        self.setFocusPolicy(Qt.FocusPolicy.ClickFocus)
        self.setCursor(Qt.CursorShape.OpenHandCursor if draggable else Qt.CursorShape.ArrowCursor)
        # Every pixel is painted here, so Qt need not repaint the parents (card shadows) on each frame.
        self.setAttribute(Qt.WidgetAttribute.WA_OpaquePaintEvent)
        self.outside_colour = T["surface"]  # behind the rounded corners

        self.rw = make_render_window()
        self.rw.SetMultiSamples(4)
        self.renderer = vtkRenderer()
        self.rw.AddRenderer(self.renderer)
        self.renderer.GradientBackgroundOn()
        self.renderer.SetBackground(*_rgb(T["scene_bottom"]))
        self.renderer.SetBackground2(*_rgb(T["scene_top"]))
        self.renderer.RemoveAllLights()
        kit = vtkLightKit()
        kit.SetKeyLightIntensity(0.85)
        kit.AddLightsToRenderer(self.renderer)

        self.actors: dict[str, vtkActor] = {}
        self._link_of_actor = {}
        for link, poly in assets.poly.items():
            mapper = vtkPolyDataMapper()
            mapper.SetInputData(poly)
            actor = vtkActor()
            actor.SetMapper(mapper)
            prop = actor.GetProperty()
            prop.SetInterpolationToPhong()
            prop.SetAmbient(0.18)
            prop.SetDiffuse(0.82)
            prop.SetSpecular(0.22)
            prop.SetSpecularPower(28)
            self.renderer.AddActor(actor)
            self.actors[link] = actor
            self._link_of_actor[actor] = link
        self._add_ground()
        self.picker = vtkCellPicker()
        self.picker.SetTolerance(0.0005)
        self.picker.PickFromListOn()
        for actor in self.actors.values():
            self.picker.AddPickList(actor)

        self.q: dict[str, float] = {}
        self.base = np.eye(4)
        self.frames = self.model.fk()
        self.limits = {n: (self.model.joints[n].lower, self.model.joints[n].upper) for n in self.model.revolute}
        self.selected: str | None = None
        self.at_limit: set[str] = set()
        self.held: set[str] = set()             # joints with output (20 Hz hold): coloured, under the limit colour
        self.stale: dict[str, float] = {}       # joint -> seconds without data
        self.unknown: set[str] = set()          # joints with no slot / no mapping
        self.title = ""
        self.subtitle = ""
        self.badges: list[tuple] = []            # (text, kind[, tooltip]) kind in neutral/caution/warning/danger
        self.corner_text = ""
        self.corner_kind = "neutral"
        self.notes: list[tuple] = []             # (text, kind[, tooltip]) bottom-left chips above the corner chip
        self.corner_tip = ""
        self.offline_text = ""                   # set: the whole view has no data
        self.rejected: dict[str, str] = {}       # joint -> last driver rejection text
        self.show_joint_label = True
        self.frame_kind: str | None = None       # "warning" draws an orange frame (live mode)
        self.loading = False
        self.corner_radius = 0.0
        self.triad: np.ndarray | None = None     # 3x3 world directions of IMU x/y/z (columns); None hides it
        self.triad_caption = "IMU 軸 暫定"       # drawn under the triad centre; "" omits it
        self._tips: list[tuple[QRectF, str]] = []  # painted chips with a hover text (rebuilt on every paint)
        self._preset: str | None = None          # refit on resize until the user moves the camera
        self._apply_pose()
        self._apply_colours()

        self._image: QImage | None = None
        self._buffer = None
        self.timings: list[dict] = []
        self._paint_ms: list[float] = []
        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.setInterval(16)
        self._timer.timeout.connect(self._flush)
        self._press = None        # (QPointF, button)
        self._mode = None         # None | "orbit" | "pan" | "drag"
        self._drag = None         # (joint, hit link, grab point in the hit link frame)
        self._last = None
        self._latest = None
        self.set_quick_view("oblique")

    # ---- scene -------------------------------------------------------------------------------
    def _add_ground(self) -> None:
        a = self.assets
        cx, cy = float(a.centre[0]), float(a.centre[1])
        half = max(a.hi[0] - a.lo[0], a.hi[1] - a.lo[1]) * 0.95
        grid = vtkPlaneSource()
        grid.SetOrigin(cx - half, cy - half, a.ground_z)
        grid.SetPoint1(cx + half, cy - half, a.ground_z)
        grid.SetPoint2(cx - half, cy + half, a.ground_z)
        grid.SetResolution(14, 14)
        m = vtkPolyDataMapper()
        m.SetInputConnection(grid.GetOutputPort())
        self.grid_actor = vtkActor()
        self.grid_actor.SetMapper(m)
        gp = self.grid_actor.GetProperty()
        gp.SetRepresentationToWireframe()
        gp.SetColor(*_rgb(T["scene_grid"]))
        gp.SetOpacity(0.55)
        gp.SetLighting(False)
        self.grid_actor.PickableOff()
        self.renderer.AddActor(self.grid_actor)
        sx, sy = (a.hi[0] - a.lo[0]) * 0.8, (a.hi[1] - a.lo[1]) * 0.72
        shadow = vtkPlaneSource()
        shadow.SetOrigin(cx - sx, cy - sy, a.ground_z + 0.001)
        shadow.SetPoint1(cx + sx, cy - sy, a.ground_z + 0.001)
        shadow.SetPoint2(cx - sx, cy + sy, a.ground_z + 0.001)
        sm = vtkPolyDataMapper()
        sm.SetInputConnection(shadow.GetOutputPort())
        self.shadow_actor = vtkActor()
        self.shadow_actor.SetMapper(sm)
        self.shadow_actor.SetTexture(_shadow_texture())
        self.shadow_actor.GetProperty().SetLighting(False)
        self.shadow_actor.PickableOff()
        self.renderer.AddActor(self.shadow_actor)

    def set_background(self, top: str, bottom: str) -> None:
        self.renderer.SetBackground(*_rgb(bottom))
        self.renderer.SetBackground2(*_rgb(top))
        self.request_render()

    def set_pose(self, q: dict[str, float], base: np.ndarray | None = None) -> None:
        self.q = dict(q)
        self.base = np.eye(4) if base is None else base
        self._apply_pose()
        self.request_render()

    def _apply_pose(self) -> None:
        self.frames = self.model.fk(self.q, self.base)
        for link, actor in self.actors.items():
            actor.SetUserMatrix(_vtk_matrix(self.frames[link]))

    def set_state(self, *, selected=None, at_limit=(), stale=None, unknown=(), held=()) -> None:
        self.selected = selected
        self.at_limit = set(at_limit)
        self.held = set(held)
        self.stale = dict(stale or {})
        self.unknown = set(unknown)
        self._apply_colours()
        self.request_render()

    def _links_of_joint(self, joint: str) -> list[str]:
        """The child link and its fixed descendants (a calf brings its foot)."""
        out = [self.model.joints[joint].child]
        for j in self.model.joints.values():
            if j.type == "fixed" and j.parent in out:
                out.append(j.child)
        return out

    def _apply_colours(self) -> None:
        colour = {link: T["model_" + self.assets.kind(link)] for link in self.actors}
        opacity = {link: 1.0 for link in self.actors}
        ghost = self.unknown | set(self.stale)  # no data: faded ghost, never shown as valid or selected
        if self.offline_text:
            ghost = set(self.model.revolute)
            colour[self.model.root], opacity[self.model.root] = T["model_stale"], 0.28
        for joint in ghost:
            for link in self._links_of_joint(joint):
                colour[link], opacity[link] = T["model_stale"], 0.28
        for joint in self.held - ghost:
            for link in self._links_of_joint(joint):
                colour[link] = T["model_held"]
        for joint in self.at_limit:
            for link in self._links_of_joint(joint):
                colour[link] = T["model_limit"]
        # the draggable view fades no-data joints but still shows what the operator selected and drags
        if self.selected and (self.draggable or self.selected not in ghost):
            for link in self._links_of_joint(self.selected):
                if colour[link] != T["model_limit"]:
                    colour[link] = T["model_selected"]
        for link, actor in self.actors.items():
            actor.GetProperty().SetColor(*_rgb(colour[link]))
            actor.GetProperty().SetOpacity(opacity[link])

    # ---- camera ------------------------------------------------------------------------------
    @property
    def camera(self) -> vtkCamera:
        return self.renderer.GetActiveCamera()

    def share_camera(self, camera: vtkCamera | None) -> None:
        """Link: use another view's camera object. Unlink (None): continue with a private copy."""
        if camera is None:
            own = vtkCamera()
            own.DeepCopy(self.camera)
            self.renderer.SetActiveCamera(own)
        else:
            self.renderer.SetActiveCamera(camera)
        self.request_render()

    def set_quick_view(self, name: str) -> None:
        """Place the camera on a preset direction and fit the robot's zero-pose box with a margin."""
        direction, up = QUICK_VIEWS[name]
        d = np.asarray(direction, dtype=float)
        d /= np.linalg.norm(d)
        up_v = np.asarray(up, dtype=float)
        up_v = up_v - d * (up_v @ d)
        up_v /= np.linalg.norm(up_v)
        right = np.cross(-d, up_v)
        cam = self.camera
        cam.SetViewAngle(24.0)
        w, h = max(self.width(), 1), max(self.height(), 1)
        tan_v = math.tan(math.radians(cam.GetViewAngle() / 2))
        tan_h = tan_v * w / h
        a, c = self.assets, self.assets.centre
        dist = 0.0
        for corner in ((x, y, z) for x in (a.lo[0], a.hi[0]) for y in (a.lo[1], a.hi[1]) for z in (a.lo[2], a.hi[2])):
            rel = np.asarray(corner) - c
            depth = rel @ d  # toward the camera
            dist = max(dist, depth + abs(rel @ right) / (tan_h * 0.86), depth + abs(rel @ up_v) / (tan_v * 0.74))
        cam.SetFocalPoint(*c)
        cam.SetPosition(*(c + d * dist))
        cam.SetViewUp(*up_v)
        self.renderer.ResetCameraClippingRange()
        self._preset = name
        self.cameraChanged.emit()
        self.request_render()

    # ---- rendering ---------------------------------------------------------------------------
    def request_render(self) -> None:
        if not self._timer.isActive():
            self._timer.start()

    def _flush(self) -> None:
        if self._mode in ("orbit", "pan", "drag") and self._latest is not None:
            self._apply_motion()
        self.render_now()

    def _phys_size(self) -> tuple[int, int, float]:
        dpr = self.devicePixelRatioF()
        return max(1, round(self.width() * dpr)), max(1, round(self.height() * dpr)), dpr

    def render_now(self) -> dict:
        w, h, dpr = self._phys_size()
        if tuple(self.rw.GetSize()) != (w, h):
            self.rw.SetSize(w, h)
        t0 = time.perf_counter()
        self.renderer.ResetCameraClippingRange()
        self.rw.Render()
        self.rw.WaitForCompletion()
        t1 = time.perf_counter()
        arr = vtkUnsignedCharArray()
        self.rw.GetPixelData(0, 0, w - 1, h - 1, 0, arr, 0)
        self._buffer = np.ascontiguousarray(vtk_to_numpy(arr).reshape(h, w, 3)[::-1])
        image = QImage(self._buffer.data, w, h, 3 * w, QImage.Format.Format_RGB888)
        image.setDevicePixelRatio(dpr)
        self._image = image
        t2 = time.perf_counter()
        timing = {"render_ms": (t1 - t0) * 1e3, "readback_ms": (t2 - t1) * 1e3, "w": w, "h": h}
        self.timings.append(timing)
        del self.timings[:-600]
        self._timer.stop()  # requests made while preparing this frame are already in it
        self.update()
        return timing

    def resizeEvent(self, event) -> None:  # noqa: N802
        if self._preset:
            self.set_quick_view(self._preset)
        self.request_render()
        super().resizeEvent(event)

    # ---- projection helpers -------------------------------------------------------------------
    def project(self, p) -> QPointF:
        """World point -> widget position (same size and y flip as pick())."""
        h, dpr = self.rw.GetSize()[1], self.devicePixelRatioF()
        self.renderer.SetWorldPoint(float(p[0]), float(p[1]), float(p[2]), 1.0)
        self.renderer.WorldToDisplay()
        x, y, _ = self.renderer.GetDisplayPoint()
        return QPointF(x / dpr, (h - 1 - y) / dpr)

    def link_rect(self, links: list[str]) -> QRectF:
        pts = []
        for link in links:
            b = self.assets.poly[link].GetBounds()
            for x in (b[0], b[1]):
                for y in (b[2], b[3]):
                    for z in (b[4], b[5]):
                        pts.append(self.project((self.frames[link] @ np.array([x, y, z, 1.0]))[:3]))
        xs, ys = [p.x() for p in pts], [p.y() for p in pts]
        return QRectF(min(xs), min(ys), max(xs) - min(xs), max(ys) - min(ys))

    def pick(self, pos: QPointF):
        """(link, world point) under a widget position, or (None, None)."""
        w, h, dpr = self._phys_size()
        if tuple(self.rw.GetSize()) != (w, h):  # not rendered at this size yet
            return None, None
        x, y = pos.x() * dpr, h - 1 - pos.y() * dpr
        if not self.picker.Pick(x, y, 0, self.renderer):
            return None, None
        return self._link_of_actor.get(self.picker.GetActor()), np.array(self.picker.GetPickPosition())

    # ---- mouse --------------------------------------------------------------------------------
    def mousePressEvent(self, event) -> None:  # noqa: N802
        self._press = (event.position(), event.button())
        self._last = self._latest = event.position()
        self._mode = None
        self._drag = None
        if event.button() == Qt.MouseButton.LeftButton and self.draggable:
            link, point = self.pick(event.position())
            joint = self.model.joint_of_link(link) if link else None
            if joint:   # faded (no motor / no slot / no data) joints stay draggable: preview, the driver decides
                local = np.linalg.inv(self.frames[link]) @ np.append(point, 1.0)
                self._drag = (joint, link, local)

    def mouseMoveEvent(self, event) -> None:  # noqa: N802
        if self._press is None:
            return
        self._latest = event.position()
        if self._mode is None:
            moved = (event.position() - self._press[0]).manhattanLength()
            if moved < self.CLICK_SLOP_PX:
                return
            button = self._press[1]
            if button == Qt.MouseButton.LeftButton:
                self._mode = "drag" if self._drag else "orbit"
                if self._drag:
                    self.jointClicked.emit(self._drag[0])
                    self.setCursor(Qt.CursorShape.ClosedHandCursor)
            else:
                self._mode = "pan"
        self.request_render()

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802
        if self._press is None:
            return
        try:
            if self._mode is None and self._press[1] == Qt.MouseButton.LeftButton:
                link, _ = self.pick(event.position())
                self.jointClicked.emit(self.model.joint_of_link(link) if link else None)
            elif self._mode in ("orbit", "pan", "drag"):
                self._latest = event.position()
                self._apply_motion()
                if self._mode == "drag":
                    self.dragFinished.emit(self._drag[0])
                self.render_now()
        finally:
            self._press = self._mode = self._drag = None
            self.setCursor(Qt.CursorShape.OpenHandCursor if self.draggable else Qt.CursorShape.ArrowCursor)

    def wheelEvent(self, event) -> None:  # noqa: N802
        steps = event.angleDelta().y() / 120.0
        self._preset = None
        self.camera.Dolly(1.12 ** steps)
        self.cameraChanged.emit()
        self.request_render()

    def _apply_motion(self) -> None:
        delta = self._latest - self._last
        self._last = self._latest
        dx, dy = delta.x(), delta.y()
        if dx == 0 and dy == 0:
            return
        cam = self.camera
        if self._mode in ("orbit", "pan"):
            self._preset = None
        if self._mode == "orbit":
            cam.Azimuth(-dx * 0.35)
            cam.Elevation(dy * 0.35)
            cam.OrthogonalizeViewUp()
            self.cameraChanged.emit()
        elif self._mode == "pan":
            fp, pos = np.array(cam.GetFocalPoint()), np.array(cam.GetPosition())
            dist = np.linalg.norm(pos - fp)
            up = np.array(cam.GetViewUp())
            right = np.cross(fp - pos, up)
            right /= np.linalg.norm(right)
            scale = 2 * dist * math.tan(math.radians(cam.GetViewAngle() / 2)) / max(self.height(), 1)
            shift = (-dx * right + dy * up) * scale
            cam.SetFocalPoint(*(fp + shift))
            cam.SetPosition(*(pos + shift))
            self.cameraChanged.emit()
        elif self._mode == "drag":
            joint, link, local = self._drag
            self.jointDragged.emit(joint, self.drag_angle(joint, link, local, (dx, dy)))

    def drag_angle(self, joint: str, link: str, local: np.ndarray, mouse_delta: tuple[float, float]) -> float:
        """New angle of ``joint`` after a mouse move, clamped to self.limits[joint]."""
        grab = (self.frames[link] @ local)[:3]
        origin, axis = self.model.joint_world(joint, self.q, self.base)
        tangent = np.cross(axis, grab - origin)  # world motion of the grab point per radian
        eps = 0.01
        a, b = self.project(grab), self.project(grab + eps * tangent)
        step = drag_step(mouse_delta, ((b.x() - a.x()) / eps, (b.y() - a.y()) / eps))
        lo, hi = self.limits.get(joint, (None, None))
        return clamp(self.q.get(joint, 0.0) + step, lo, hi)

    # ---- painting -----------------------------------------------------------------------------
    def paintEvent(self, event) -> None:  # noqa: N802
        t0 = time.perf_counter()
        p = QPainter(self)
        try:
            p.setRenderHint(QPainter.RenderHint.Antialiasing)
            r = QRectF(self.rect())
            if self.corner_radius:
                p.fillRect(r, QColor(self.outside_colour))
                clip = QPainterPath()
                clip.addRoundedRect(r, self.corner_radius, self.corner_radius)
                p.setClipPath(clip)
            if self._image is None or self.loading:
                p.fillRect(r, QColor(T["surface_sunken"]))
                p.setPen(QColor(T["text_secondary"]))
                p.setFont(theme.app_font(theme.FS["body"]))
                p.drawText(r, Qt.AlignmentFlag.AlignCenter, "載入 3D 模型中…")
            else:
                p.drawImage(QPointF(0, 0), self._image)
                self._paint_overlays(p, r)
            if self.frame_kind:
                p.setPen(QPen(QColor(T[self.frame_kind]), 3))
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.drawRect(r.adjusted(1.5, 1.5, -1.5, -1.5))
        finally:
            p.end()
        self._paint_ms.append((time.perf_counter() - t0) * 1e3)
        del self._paint_ms[:-600]

    def _chip(self, p: QPainter, x: float, y: float, text: str, kind: str, icon: str | None = None,
              tip: str = "") -> float:
        w = theme.paint_chip(p, x, y, text, kind, icon, self.devicePixelRatioF())
        if tip:
            self._tips.append((QRectF(x, y, w, theme.CHIP_H), tip))
        return w

    def event(self, ev) -> bool:  # noqa: D401
        """Painted chips are not widgets: show their hover text from the rectangles of the last paint."""
        if ev.type() == QEvent.Type.ToolTip:
            tip = next((t for rect, t in self._tips if rect.contains(QPointF(ev.pos()))), "")
            if tip:
                QToolTip.showText(ev.globalPos(), tip, self)
            else:
                QToolTip.hideText()
            return True
        return super().event(ev)

    def tip_at(self, pos: QPointF) -> str:
        return next((t for rect, t in self._tips if rect.contains(pos)), "")

    def _paint_overlays(self, p: QPainter, r: QRectF) -> None:
        self._tips = []
        x, y = 12.0, 12.0
        if self.title:
            p.setFont(theme.app_font(theme.FS["body"], QFont.Weight.DemiBold))
            p.setPen(QColor(T["text"]))
            tw = p.fontMetrics().horizontalAdvance(self.title)
            p.drawText(QRectF(x, y, tw + 4, 24), Qt.AlignmentFlag.AlignVCenter, self.title)
            x += tw + 8
            if self.subtitle:
                p.setFont(theme.app_font(theme.FS["caption"]))
                p.setPen(QColor(T["text_tertiary"]))
                sw = p.fontMetrics().horizontalAdvance(self.subtitle)
                p.drawText(QRectF(x, y, sw + 4, 24), Qt.AlignmentFlag.AlignVCenter, self.subtitle)
            y += 30
        bx = 12.0
        for text, kind, *tip in self.badges:
            icon = {"caution": "warn", "warning": "warn", "danger": "stop", "stale": "info"}.get(kind)
            w = self._chip(p, bx, y, text, kind, icon, tip[0] if tip else "")
            bx += w + 6
            if bx > r.width() - 120:
                bx, y = 12.0, y + 30
        p.setBrush(Qt.BrushStyle.NoBrush)
        if self.offline_text:  # whole view: no data at all
            p.setPen(QPen(QColor(T["stale"]), 2, Qt.PenStyle.DashLine))
            p.drawRoundedRect(r.adjusted(6, 6, -6, -6), 10, 10)
            w = theme.chip_width(self.offline_text, "plug")
            self._chip(p, (r.width() - w) / 2, r.height() / 2 - 13, self.offline_text, "stale", "plug")
        # stale joints: faded ghost (see _apply_colours), the timer is listed in the notes; no box around them
        # (dashed frames around every offline joint were visual noise)
        if self.triad is not None:
            paint_triad(self, p)
        if self.selected and (self.draggable or (self.selected not in self.unknown and not self.offline_text)):
            origin, _ = self.model.joint_world(self.selected, self.q, self.base)
            c = self.project(origin)
            p.setPen(QPen(QColor(T["surface"]), 2))
            p.setBrush(QColor(T["model_limit"] if self.selected in self.at_limit else T["accent"]))
            p.drawEllipse(c, 5, 5)
            angle = f"{math.degrees(self.q.get(self.selected, 0.0)):+.1f}°".replace("-", "−")
            text = f"{self.selected.replace('_joint', '')}  {angle}"
            kind, icon = "accent", None
            if self.selected in self.at_limit:
                kind, icon, text = "warning", "warn", text + "  已到極限"
            if self.selected in self.rejected:
                kind, icon, text = "danger", "cross", text + "  被拒"
            if self.show_joint_label:
                self._chip(p, min(c.x() + 12, r.width() - theme.chip_width(text, icon) - 8), max(c.y() - 34, 8),
                           text, kind, icon)
        y = r.height() - 38
        corner_left = r.width()
        if self.corner_text:  # IMU numbers live in the bottom-right corner
            corner_left = r.width() - theme.chip_width(self.corner_text, "imu") - 12
            self._chip(p, corner_left, y, self.corner_text, self.corner_kind, "imu", self.corner_tip)
        if self.notes and 12 + theme.chip_width(self.notes[0][0], "info") + 8 > corner_left:
            y -= 32  # narrow view: start the notes above the corner chip
        for text, kind, *tip in self.notes:
            self._chip(p, 12, y, text, kind, "info", tip[0] if tip else "")
            y -= 32


TRIAD_LEN_M = 0.16


def paint_triad(view: RobotView, p: QPainter) -> None:
    """IMU axis triad at the body centre, projected (a VTK actor would hide inside the body mesh)."""
    b = view.assets.poly[view.model.root].GetBounds()
    centre = view.frames[view.model.root] @ np.array([(b[0] + b[1]) / 2, (b[2] + b[3]) / 2, (b[4] + b[5]) / 2, 1.0])
    o = centre[:3]
    po = view.project(o)
    halo = QColor(T["surface"])
    p.setFont(theme.app_font(theme.FS["caption"], QFont.Weight.Bold))
    for i, (name, token) in reversed(list(enumerate((("x", "axis_x"), ("y", "axis_y"), ("z", "axis_z"))))):
        tip = view.project(o + TRIAD_LEN_M * view.triad[:, i])
        d = tip - po
        n = math.hypot(d.x(), d.y())
        if n < 1e-6:
            continue
        u = QPointF(d.x() / n, d.y() / n)
        w = QPointF(-u.y(), u.x())
        head = QPainterPath(tip)
        head.lineTo(tip - u * 9 + w * 4.5)
        head.lineTo(tip - u * 9 - w * 4.5)
        head.closeSubpath()
        p.setPen(QPen(halo, 5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        p.drawLine(po, tip - u * 6)
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawPath(head)
        colour = QColor(T[token])
        p.setPen(QPen(colour, 2.4, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        p.drawLine(po, tip - u * 6)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(colour)
        p.drawPath(head)
        c = tip + u * 10
        r = QRectF(c.x() - 8, c.y() - 9, 16, 18)
        p.setPen(halo)
        for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            p.drawText(r.translated(dx, dy), Qt.AlignmentFlag.AlignCenter, name)
        p.setPen(colour)
        p.drawText(r, Qt.AlignmentFlag.AlignCenter, name)
    p.setPen(QPen(halo, 1))
    p.setBrush(QColor(T["text"]))
    p.drawEllipse(po, 3, 3)
    text = view.triad_caption
    if not text:
        return
    p.setFont(theme.app_font(theme.FS["caption"]))
    fm = p.fontMetrics()
    r = QRectF(po.x() - fm.horizontalAdvance(text) / 2 - 2, po.y() + 8, fm.horizontalAdvance(text) + 4, 18)
    p.setPen(halo)
    for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
        p.drawText(r.translated(dx, dy), Qt.AlignmentFlag.AlignCenter, text)
    p.setPen(QColor(T["text_secondary"]))
    p.drawText(r, Qt.AlignmentFlag.AlignCenter, text)



def paint_shadow(painter: QPainter, rect: QRectF, radius: float = 12.0, layers: int = 6) -> None:
    """Soft card shadow painted by the PARENT (no QGraphicsEffect on anything that contains a 3D view)."""
    painter.setPen(Qt.PenStyle.NoPen)
    for i in range(layers, 0, -1):
        c = QColor(16, 24, 40, int(9 * (layers - i + 1) / layers))
        path = QPainterPath()
        path.addRoundedRect(rect.adjusted(-i * 0.6, -i * 0.3, i * 0.6, i * 1.0), radius + i * 0.5, radius + i * 0.5)
        painter.fillPath(path, c)
