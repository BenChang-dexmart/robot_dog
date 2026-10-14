"""Offscreen screenshots of the phase-2 HMI driven by the simulated driver (MOCK only; nothing is sent anywhere).

  QT_QPA_PLATFORM=offscreen /usr/bin/python3 -m can_control.hmi.screens OUT_DIR [--log-dir DIR]

Each scene is reached through the same window methods an operator triggers (live entry is entered directly,
skipping the 1 s dialog). The dark check freezes the window, grabs it under the light and the forced-dark
palette and compares pixels: an empty difference means no desktop colour leaks in.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

from PySide6.QtGui import QImage
from PySide6.QtWidgets import QApplication

from . import theme
from .app import LiveEntryDialog, MainWindow, SavePoseDialog, make_app
from .oplog import OpLog
from .sim_source import SimSource


class CommissionedSim(SimSource):
    """Screenshot rig ONLY (MOCK): three more slots pretend to be commissioned so the pose-mode list and the
    synchronized move show several members. Slot 6's limits are copied and the calibration is invented; nothing
    is written to config/motors.json and no test or real run uses this class."""

    EXTRA = {"RR_hip": (1, -0.40), "RR_thigh": (-1, -0.29), "FR_hip": (1, -0.07)}

    def _load_slots(self) -> list[dict]:
        slots = super()._load_slots()
        six = next(s for s in slots if s["slot_index"] == 6)
        for slot in slots:
            if slot["joint_name"] in self.EXTRA:
                direction, zero_offset = self.EXTRA[slot["joint_name"]]
                slot.update({k: six[k] for k in ("min_position", "max_position", "max_velocity", "max_torque",
                                                 "max_kp", "max_kd")}, enabled_in_config=True, mapping_confirmed=True,
                            direction=direction, zero_offset=zero_offset)
        return slots


class RosLabelledSim(SimSource):
    """Screenshot rig ONLY: the simulated driver under the label "ROS", to show the hard pose-mode gate."""

    label = "ROS"


class FramedSim(SimSource):
    """Screenshot rig ONLY (MOCK): RR_calf reports frame_active, as a driver that already applies a calibration would
    (the plain SimSource never sets it). Shows the calibration page's refusal; nothing is sent or written."""

    def snapshot(self, now):
        status = super().snapshot(now)
        status.motors["RR_calf_joint"].frame_active = True
        return status


def pump(app: QApplication, seconds: float) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        app.processEvents()
        time.sleep(0.004)


def pump_fresh(app: QApplication, win: MainWindow) -> None:
    """Wait (max 3 s) until the window holds a /motor_status younger than 0.1 s: a grab blocks Qt for a while."""
    end = time.monotonic() + 3.0
    while time.monotonic() < end:
        pump(app, 0.02)
        s = win.controller.status
        if s is not None and s.age(win.controller.clock()) < 0.1:
            return


def ensure_held(app: QApplication, win: MainWindow, joint: str = "FR_calf_joint") -> None:
    """A grab can block Qt past the 0.5 s /motor_status limit, and the controller then releases (by design):
    get back to live + holding ``joint`` the way an operator would before the next scene."""
    pump_fresh(app, win)
    c = win.controller
    if joint in c.held:
        return
    if not c.status.motors[joint].fresh or c.anchors.actual(joint, c.status) is None:
        # the release sent Disable and the idle sim drive went silent (note §4 step 6): poll, then re-align,
        # exactly the operator's recovery (MOCK only; nothing leaves this process)
        win.source.send_poll(True, lambda *_: None)
        pump_fresh(app, win)
        pump(app, 0.1)
        win.select(joint)
        win.sync_target()
        pump_fresh(app, win)
    if not c.live:
        c.enter_live("sync")
    pump_fresh(app, win)
    c.confirm_enable(joint)
    pump(app, 0.3)
    assert joint in c.held, f"screens: could not get {joint} holding again (see the op log)"   # never a silent wrong shot


def ensure_pose_held(app: QApplication, win: MainWindow) -> None:
    """Pose mode with every member holding, reached the operator's way (MOCK only; nothing leaves this process).
    A grab can block Qt past 0.5 s and the pose controller then releases by design; this gets back."""
    pz = win.pose
    pump_fresh(app, win)
    if pz.active and pz.members and set(pz.held) == set(pz.members):
        return
    win.source.send_poll(True, lambda *_: None)   # a released sim drive goes silent (note §4 step 6)
    pump_fresh(app, win)
    pump(app, 0.1)
    if not pz.active:
        win.mode_clicked("pose")
    pump_fresh(app, win)
    assert pz.confirm_enable() is None, "screens: pose confirm refused (see the op log)"
    pump(app, 0.3)
    assert pz.members and set(pz.held) == set(pz.members), "screens: pose members not holding"


def settle(app: QApplication, win: MainWindow, refresh: bool = True) -> None:
    if refresh:
        win.refresh()
    for _ in range(3):
        app.processEvents()
    if win.target_view is not None:
        win.target_view.render_now()
    app.processEvents()


def frozen_dark_diff(app: QApplication, win, src: SimSource | None) -> str:
    """Grab light, switch to the forced dark palette, grab again; return the differing bounding box or 'None'."""
    if src is not None:
        src.timer.stop()
        src.tick_timer.stop()
    win.timer.stop()
    settle(app, win)
    win.refresh = lambda: None   # freeze: age texts would otherwise change between the two grabs
    light = win.grab().toImage().convertToFormat(QImage.Format.Format_RGB32)
    app.setPalette(theme.forced_dark_palette())
    settle(app, win)
    dark = win.grab().toImage().convertToFormat(QImage.Format.Format_RGB32)
    app.setPalette(theme.light_palette())
    del win.refresh
    settle(app, win)
    if light.size() != dark.size():
        return "size differs"
    xs, ys = [], []
    w, h = light.width(), light.height()
    a = light.constBits().tobytes()
    b = dark.constBits().tobytes()
    if a == b:
        return "None"
    stride = light.bytesPerLine()
    for y in range(h):
        if a[y * stride:(y + 1) * stride] != b[y * stride:(y + 1) * stride]:
            ys.append(y)
            row_a, row_b = a[y * stride:(y + 1) * stride], b[y * stride:(y + 1) * stride]
            xs += [x for x in range(w) if row_a[4 * x:4 * x + 4] != row_b[4 * x:4 * x + 4]][:1]
    return f"rows {ys[0]}..{ys[-1]} ({len(ys)} rows), first x {min(xs)}"


def new_window(app, size, log_dir, factory=None, source_cls=SimSource, poses_dir=None, calib_proposal=None):
    src = source_cls()
    src.command_timeout_s = 30.0   # grabs block the Qt thread > 0.35 s; the sim would time the hold out like the driver
    kw = {} if factory is None else {"view_factory": factory}
    if poses_dir is not None:
        kw["poses_dir"] = poses_dir
    if calib_proposal is not None:
        kw["calib_proposal"] = calib_proposal
    win = MainWindow(src, oplog=OpLog(log_dir, source=src.label), **kw)
    win.controller.gui_stale_s = 30.0   # same reason: a grab is not a frozen GUI
    win.pose.gui_stale_s = 30.0
    win.resize(*size)
    win.show()
    pump(app, 0.6)
    return win, src


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("out", type=Path)
    ap.add_argument("--log-dir", type=Path, required=True)
    ap.add_argument("--only", default="")
    ap.add_argument("--calib-proposal", type=Path, help="URDF limits proposal for the calib scene (default: none, "
                    "shows the missing-file state); generate one with urdf_limits --out <somewhere outside config/>")
    args = ap.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    app = make_app()
    report = []

    def save(win, name):
        settle(app, win)
        path = args.out / f"p2_{name}.png"
        win.grab().save(str(path))
        report.append(f"{name}: {path}")

    only = set(filter(None, args.only.split(",")))

    def want(name):
        return not only or name in only

    if want("preview"):
        for size in ((1280, 720), (1366, 768), (1920, 1080)):
            win, src = new_window(app, size, args.log_dir)
            win.curve_btn.setChecked(size != (1366, 768))
            pump(app, 1.2)
            save(win, f"pose_preview_{size[0]}x{size[1]}")
            if size == (1280, 720):   # collapsed 詳細, merged top chip, (i) marks
                report.append(f"dark diff pose_preview_1280: {frozen_dark_diff(app, win, src)}")
            win.close()

    if want("small"):   # 1280x720 is where clipping shows first (design note §16)
        win, src = new_window(app, (1280, 720), args.log_dir)
        pump_fresh(app, win)
        win.controller.enter_live("sync")
        win.reset_target()
        pump(app, 0.3)
        save(win, "pose_live_confirm_1280x720")
        ensure_held(app, win)
        win.set_target("FR_calf_joint", math.radians(25))
        win.send_target()
        pump(app, 0.6)
        save(win, "pose_held_1280x720")
        win.release("釋放（Esc）")
        pump(app, 0.3)
        win.software_estop()
        pump(app, 0.3)
        save(win, "pose_estop_1280x720")
        src.paused = True
        pump(app, 1.2)
        save(win, "pose_offline_1280x720")
        win.close()

    if want("live"):
        win, src = new_window(app, (1366, 768), args.log_dir)
        pump_fresh(app, win)
        win.controller.enter_live("sync")
        win.reset_target()
        pump(app, 0.3)
        save(win, "pose_live_confirm")
        ensure_held(app, win)
        win.set_target("FR_calf_joint", math.radians(25))
        win.send_target()
        win.curve_btn.setChecked(True)
        pump(app, 1.0)
        save(win, "pose_held_ramping")
        ensure_held(app, win)
        pump(app, 1.5)
        pump_fresh(app, win)
        win._dragged("FR_hip_joint", math.radians(8))
        win._drag_done("FR_hip_joint")
        win.select("FR_calf_joint")
        pump(app, 0.3)
        save(win, "pose_one_joint_refusal")
        report.append(f"dark diff pose_held: {frozen_dark_diff(app, win, src)}")
        win.release("釋放（Esc）")
        win.timer.start()
        src.timer.start()
        src.tick_timer.start()
        pump(app, 1.6)
        save(win, "pose_after_release")
        win.software_estop()
        pump(app, 0.3)
        save(win, "pose_estop")
        src.paused = True
        pump(app, 1.2)
        save(win, "pose_offline")
        win.close()

    if want("pages"):
        win, src = new_window(app, (1366, 768), args.log_dir)
        win.set_page("diag")
        win.poll(True)
        pump(app, 1.5)
        save(win, "diag")
        report.append(f"dark diff diag: {frozen_dark_diff(app, win, src)}")
        src.timer.start(), src.tick_timer.start(), win.timer.start()
        win.set_page("table")
        pump(app, 0.5)
        save(win, "table")
        report.append(f"dark diff table: {frozen_dark_diff(app, win, src)}")
        src.timer.start(), src.tick_timer.start(), win.timer.start()
        win.set_page("advanced")
        pump(app, 0.3)
        win.controller.page = "advanced"
        pump_fresh(app, win)
        win.controller.enter_live("sync")
        pump(app, 0.3)
        pump_fresh(app, win)
        win.controller.confirm_enable("FR_calf_joint")
        pump(app, 0.3)
        win.adv_page.spins["position"].setValue(-0.2)
        win.adv_page.spins["kp"].setValue(4.0)
        win._adv_send()
        pump(app, 0.8)
        save(win, "advanced_held")
        report.append(f"dark diff advanced: {frozen_dark_diff(app, win, src)}")
        src.timer.start(), src.tick_timer.start(), win.timer.start()
        win.set_page("log")
        pump(app, 0.3)
        save(win, "log")
        report.append(f"dark diff log: {frozen_dark_diff(app, win, src)}")
        win.close()
        for size in ((1280, 720),):
            win, src = new_window(app, size, args.log_dir)
            win.set_page("advanced")
            pump(app, 0.4)
            save(win, f"advanced_{size[0]}x{size[1]}")
            win.set_page("diag")
            pump(app, 0.6)
            save(win, f"diag_{size[0]}x{size[1]}")
            win.close()

    if want("imu"):
        win, src = new_window(app, (1366, 768), args.log_dir)
        win.set_page("imu")
        pump(app, 3.0)
        save(win, "imu")
        report.append(f"dark diff imu: {frozen_dark_diff(app, win, src)}")
        src.timer.start(), src.tick_timer.start(), win.timer.start()
        src.imu_data_on = False   # MOCK: /imu/data stops, /imu/euler keeps going
        pump(app, 2.0)
        save(win, "imu_data_missing")
        win.close()
        win, src = new_window(app, (1280, 720), args.log_dir)
        win.set_page("imu")
        pump(app, 2.0)
        save(win, "imu_1280x720")
        win.close()

    if want("reset"):
        win, src = new_window(app, (1366, 768), args.log_dir)
        pump_fresh(app, win)
        av = win.target_view
        av.camera.Azimuth(70)
        av.camera.Elevation(-35)
        av.camera.Dolly(1.6)
        av._preset = None
        av.cameraChanged.emit()
        for j, d in (("FR_calf_joint", 40), ("FL_thigh_joint", -30), ("RR_hip_joint", 20), ("RL_calf_joint", -50)):
            win.set_target(j, math.radians(d))
        win.select("RL_calf_joint")
        pump(app, 0.4)
        save(win, "reset_before")
        win.reset_btn.click()
        pump(app, 0.4)
        save(win, "reset_after")
        pump_fresh(app, win)   # the grabs above blocked Qt past the 0.5 s status timeout
        win.controller.enter_live("sync")
        pump_fresh(app, win)
        win.controller.confirm_enable("FR_calf_joint")
        win.select("FR_calf_joint")
        pump(app, 0.4)
        save(win, "reset_disabled_held")
        win.release("釋放（Esc）")
        win.close()
        win, src = new_window(app, (1280, 720), args.log_dir)   # narrowest: the toolbar must still fit
        pump_fresh(app, win)
        win.controller.enter_live("sync")
        pump_fresh(app, win)
        win.controller.confirm_enable("FR_calf_joint")
        pump(app, 0.4)
        save(win, "reset_disabled_held_1280x720")
        win.release("釋放（Esc）")
        win.close()

    if want("pose"):
        poses = args.out / "poses"           # never config/poses: screenshots write only to the output folder
        for f in poses.glob("*.json") if poses.is_dir() else ():
            f.unlink()
        # 1280: entered, nothing powered yet (only FR_calf qualifies with the default MOCK sim)
        win, src = new_window(app, (1280, 720), args.log_dir, poses_dir=poses)
        pump_fresh(app, win)
        win.mode_clicked("pose")
        pump(app, 0.4)
        save(win, "pose_mode_entered_1280x720")
        ensure_pose_held(app, win)
        win.set_target("FR_calf_joint", math.radians(30))
        win.send_pose()
        pump(app, 0.5)
        save(win, "pose_mode_moving_1280x720")
        win.close()
        # several MOCK members: save a pose, load it, send, Esc mid-move
        win, src = new_window(app, (1366, 768), args.log_dir, source_cls=CommissionedSim, poses_dir=poses)
        pump_fresh(app, win)
        for j, d in (("RR_hip_joint", 12), ("RR_thigh_joint", -35), ("FR_hip_joint", -8), ("FR_calf_joint", 40),
                     ("FL_thigh_joint", -30), ("FL_calf_joint", 50)):
            win.set_target(j, math.radians(d))
        assert win._save_pose("趴下") is None
        win.reset_view_and_target()
        win._fill_presets()
        win.load_pose_file(poses / "趴下.json")
        win.mode_clicked("pose")
        pump(app, 0.3)
        save(win, "pose_mode_loaded_multi")
        ensure_pose_held(app, win)
        win.load_pose_file(poses / "趴下.json")
        win.send_pose()
        pump(app, 1.0)
        save(win, "pose_mode_moving_multi")
        report.append(f"dark diff pose_moving_multi: {frozen_dark_diff(app, win, src)}")
        src.timer.start(), src.tick_timer.start(), win.timer.start()
        ensure_pose_held(app, win)
        win.load_pose_file(poses / "趴下.json")
        win.send_pose()
        pump(app, 0.8)
        win.on_esc("Esc")
        pump(app, 0.4)
        save(win, "pose_mode_stopped_multi")
        menu = win.presets.menu()
        win._fill_presets()
        menu.popup(win.presets.mapToGlobal(win.presets.rect().bottomLeft()))
        pump(app, 0.2)
        menu.grab().save(str(args.out / "p2_pose_menu.png"))
        light = menu.grab().toImage()
        app.setPalette(theme.forced_dark_palette())
        pump(app, 0.1)
        dark = menu.grab().toImage()
        app.setPalette(theme.light_palette())
        report.append(f"dark diff pose_menu: {'None' if light == dark else 'DIFFERS'}")
        menu.hide()
        win.software_estop()
        pump(app, 0.3)
        save(win, "pose_mode_after_f12")
        win.close()
        # 1920: held at the loaded pose
        win, src = new_window(app, (1920, 1080), args.log_dir, source_cls=CommissionedSim, poses_dir=poses)
        ensure_pose_held(app, win)
        win.load_pose_file(poses / "趴下.json")
        win.send_pose()
        pump(app, 1.0)
        save(win, "pose_mode_moving_1920x1080")
        win.close()
        # a file made with another URDF: flagged, send blocked
        bad = json.loads((poses / "趴下.json").read_text(encoding="utf-8"))
        bad["name"], bad["urdf"]["sha256"] = "舊模型", "0" * 64
        (poses / "舊模型.json").write_text(json.dumps(bad, ensure_ascii=False), encoding="utf-8")
        win, src = new_window(app, (1280, 720), args.log_dir, source_cls=CommissionedSim, poses_dir=poses)
        ensure_pose_held(app, win)
        win.load_pose_file(poses / "舊模型.json")
        pump(app, 0.3)
        save(win, "pose_mode_urdf_mismatch_1280x720")
        win.close()
        # the hard gate: a ROS-labelled source never opens pose mode
        win, src = new_window(app, (1280, 720), args.log_dir, source_cls=RosLabelledSim, poses_dir=poses)
        src.observer = None                  # the sim does not call the ROS-thread observer: feed through the signal
        pump(app, 0.4)
        save(win, "pose_ros_gate_1280x720")
        win.close()
        # save dialog
        win, src = new_window(app, (1366, 768), args.log_dir, poses_dir=poses)
        dlg = SavePoseDialog(lambda name: "已有同名姿勢「趴下」，換個名字（不覆寫）", "config/poses", win)
        dlg.name.setText("趴下")
        dlg._save()
        dlg.adjustSize()
        dlg.show()
        pump(app, 0.2)
        dlg.grab().save(str(args.out / "p2_pose_save_dialog.png"))
        light = dlg.grab().toImage()
        app.setPalette(theme.forced_dark_palette())
        pump(app, 0.1)
        dark = dlg.grab().toImage()
        app.setPalette(theme.light_palette())
        report.append(f"dark diff pose_save_dialog: {'None' if light == dark else 'DIFFERS'}")
        dlg.close()
        win.close()

    if want("calib"):   # design note §19; MOCK: the sweep below moves the simulated positions by hand
        def shot(win, name, dark=False):
            settle(app, win)
            if dark:
                app.setPalette(theme.forced_dark_palette())
                settle(app, win)
            win.grab().save(str(args.out / f"cal_{name}.png"))
            if dark:
                app.setPalette(theme.light_palette())
                settle(app, win)
            report.append(f"calib {name}: {args.out / f'cal_{name}.png'}")

        def no_3d():
            raise RuntimeError("3D is not used on the calibration page")

        missing = args.out / "no_such_proposal.json"
        win, src = new_window(app, (1280, 720), args.log_dir, factory=no_3d, calib_proposal=missing)
        win.set_page("calib")
        pump(app, 0.4)
        shot(win, "empty_1280x720")
        win.close()
        win, src = new_window(app, (1280, 720), args.log_dir, factory=no_3d, calib_proposal=args.calib_proposal or missing)
        win.set_page("calib")
        pump_fresh(app, win)
        win.calib_capture()
        src.state["RR_hip"]["p"] += 0.3            # "toward the URDF positive side" (MOCK)
        pump(app, 0.1)                              # a status carrying the moved position must arrive first
        pump_fresh(app, win)
        win.calib_direction("RR_hip")
        src.state["RR_hip"]["p"] -= 0.3
        win.calib_set_recording(True)
        zero = {j: src.state[j]["p"] for j in ("RR_hip", "RR_thigh", "RR_calf")}
        for i in range(60):                         # a hand sweep: hip and thigh wide, calf barely moved
            w = math.sin(i / 59 * 2 * math.pi)
            for j, amp in (("RR_hip", 1.3), ("RR_thigh", 0.6), ("RR_calf", 0.05)):
                src.state[j]["p"] = zero[j] + amp * w
            pump(app, 0.025)
        pump_fresh(app, win)
        win.calib_save()
        pump(app, 0.2)
        shot(win, "data_1280x720")
        shot(win, "data_1280x720_dark", dark=True)
        report.append(f"dark diff calib data: {frozen_dark_diff(app, win, src)}")
        src.timer.start(), src.tick_timer.start(), win.timer.start()
        src.state["RR_hip"]["enabled"] = True        # MOCK only: the simulated driver reports requested_enable
        pump_fresh(app, win)
        shot(win, "hazard_1280x720")
        src.state["RR_hip"]["enabled"] = False
        src.paused = True
        pump(app, 1.2)
        shot(win, "stale_1280x720")
        src.paused = False
        win.calib_set_leg("RL")
        pump_fresh(app, win)
        win.resize(1366, 768)
        pump(app, 0.2)
        shot(win, "rl_1366x768")
        win.close()
        win, src = new_window(app, (1280, 720), args.log_dir, factory=no_3d, source_cls=FramedSim, calib_proposal=args.calib_proposal or missing)
        win.set_page("calib")
        pump_fresh(app, win)
        win.calib_capture()
        pump(app, 0.2)
        shot(win, "frame_active_1280x720")
        shot(win, "frame_active_1280x720_dark", dark=True)
        win.close()

    if want("degraded"):
        def broken():
            raise RuntimeError("vtkEGLRenderWindow has no usable OpenGL; try DEXMART_HMI_GL=glx (needs DISPLAY)")
        win, src = new_window(app, (1366, 768), args.log_dir, factory=broken)
        pump(app, 0.5)
        save(win, "degraded")
        report.append(f"dark diff degraded: {frozen_dark_diff(app, win, src)}")
        win.close()

    if want("dialog"):
        win, src = new_window(app, (1366, 768), args.log_dir)
        dlg = LiveEntryDialog("FR_calf_joint", "+0.0°", "+0.0°", "", win)
        dlg.hold.progress = 0.55
        dlg.adjustSize()
        dlg.show()
        pump(app, 0.2)
        dlg.grab().save(str(args.out / "p2_live_dialog.png"))
        light = dlg.grab().toImage()
        app.setPalette(theme.forced_dark_palette())
        pump(app, 0.1)
        dark = dlg.grab().toImage()
        app.setPalette(theme.light_palette())
        report.append(f"dark diff dialog: {'None' if light == dark else 'DIFFERS'}")
        dlg.close()
        win.close()
    print("\n".join(report))
    return 0


if __name__ == "__main__":
    sys.exit(main())
