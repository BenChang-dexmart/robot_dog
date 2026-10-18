"""Offline tests of the HMI commit path (can_control/hmi/live.py). No Qt, no ROS, no CAN."""

import math

import pytest

from can_control.hmi.live import FOLLOW_MAX_RAD_S, POSITION, RAW_MIT, TICK_S, TRANSPORT_FAILED, LiveController
from can_control.hmi.model import DISABLED_MODE, DriverStatus, MotorView


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


J, H = "FR_calf_joint", "FR_hip_joint"


def motor(slot, name, p=-0.4, fresh=True, max_velocity=1.0, member=False, requested=False, mode=DISABLED_MODE,
          lo=-1.02, hi=0.29, zero=0.0):
    """``member``: commissioned and calibrated (model.why_not_member is None), so it may hold next to other joints.
    ``lo``/``hi``: driver limits; ``zero``: zero_offset of a calibrated member (URDF 0 rad in raw p)."""
    return MotorView(slot_index=slot, joint_name=name, motor_id=slot, enabled_in_config=slot == 6 or member,
                     state="ONLINE", online=fresh, feedback_valid=fresh, feedback_stale=False, feedback_age=0.02,
                     requested_enable=requested, fault=False, error_code=0, error_text="", position=p if fresh else None,
                     min_position=lo, max_position=hi, max_velocity=max_velocity, max_kp=20.0, max_kd=2.0,
                     max_torque=3.0, mapping_confirmed=member, calibrated=member, direction=1 if member else None,
                     zero_offset=zero if member else None, mode=mode)


class Rig:
    """Controller + fake driver. ``auto`` replies synchronously; otherwise replies wait in ``waiting``."""

    def __init__(self, auto=True, enable_ok=True, command_ok=True, members=False, staged=True):
        self.clock = Clock()
        self.staged = staged              # the driver has staged a command for a held joint (status mode != DISABLED)
        self.members = members            # both joints commissioned: they may hold together
        self.enables, self.commands, self.estops, self.events, self.waiting = [], [], [], [], []
        self.auto, self.enable_ok, self.command_ok = auto, enable_ok, command_ok
        self.up = True
        self.release_msg = None   # reply text for Disable / E-stop when set (the driver's "FD 未送出" case)
        self.reject_when = None   # fields -> True: that /motor/set_command is refused (position limit / step)
        self.lost_disable = False  # a Disable is accepted by the transport but never reaches the driver (no reply)
        self.requested_override = None   # driver's requested_enable for every joint; None = True while held
        self.released_by_driver: set[str] = set()   # joints the driver reports requested_enable False (it dropped them)
        self.c = LiveController(self._enable, self._command, self._estop, self.events.append, clock=self.clock)
        self.feed()

    def _reply(self, cb, ok, msg):
        if self.auto:
            cb(ok, msg)
        else:
            self.waiting.append((cb, ok, msg))

    def _enable(self, joint, on, cb):
        if not self.up:
            return False
        if not on and self.lost_disable:
            return True
        self.enables.append((joint, on))
        msg = "Enable requested" if self.enable_ok else "motor slot is disabled in config"
        self._reply(cb, self.enable_ok or not on, self.release_msg if (not on and self.release_msg) else msg)
        return True

    def _command(self, fields, cb):
        if not self.up:
            return False
        self.commands.append(fields)
        refused = not self.command_ok or (self.reject_when is not None and self.reject_when(fields))
        self._reply(cb, not refused, "position safety limit exceeded" if refused else "Command validated")
        return True

    def _estop(self, stop, cb):
        self.estops.append(stop)
        cb(True, self.release_msg or "Mock software E-stop latched")
        return True

    def feed(self, p=-0.4, fresh=True, estop=False, hip_p=0.1, hip_fresh=True, **kw):
        status = DriverStatus(received=self.clock.t, stamp=0.0, backend="MOCK", interface="", tx_policy="RX_ONLY",
                              tx_authorized=False, operstate="MOCK", bus_state="MOCK", bitrate=None, estop=estop,
                              scheduler=True, rx_rate=0.0, tx_rate=0.0, rx_total=0, tx_total=0)
        def requested(j):
            if j in self.released_by_driver:
                return False
            return j in self.c.held if self.requested_override is None else self.requested_override

        def mode(j):
            return POSITION if self.staged and j in self.c.held else DISABLED_MODE

        status.motors = {J: motor(6, "FR_calf", p, fresh, member=self.members, requested=requested(J), mode=mode(J), **kw),
                         H: motor(4, "FR_hip", hip_p, hip_fresh, member=self.members, requested=requested(H), mode=mode(H))}
        self.c.observe(status)

    def step(self, n=1):
        for _ in range(n):
            self.clock.t += TICK_S
            calf, hip = self.c.joint(J), self.c.joint(H)
            self.feed(p=calf.p_cmd if calf else -0.4, hip_p=hip.p_cmd if hip else 0.1)
            self.c.tick()

    def live_and_hold(self, joint="FR_calf_joint"):
        assert self.c.enter_live("sync") is None
        assert self.c.confirm_enable(joint) is None
        return self


def test_preview_never_sends():
    r = Rig()
    for q in (0.1, -0.2, 0.3):
        assert r.c.commit("FR_calf_joint", q, final=True) == "預覽模式：不送命令"
    r.step(5)
    assert r.enables == [] and r.commands == []


@pytest.mark.parametrize("setup, expected", [
    (lambda r: None, "第一次出力前要按住 1 秒確認 FR_calf"),
    (lambda r: r.feed(estop=True), "軟體急停已鎖住"),
    (lambda r: setattr(r.clock, "t", r.clock.t + 0.6), "沒有新鮮的 /motor_status"),
])
def test_live_refusals_carry_reason(setup, expected):
    r = Rig()
    assert r.c.enter_live("sync") is None
    setup(r)
    reason = r.c.commit("FR_calf_joint", 0.1, final=True)
    assert reason.startswith(expected)
    assert r.commands == [] and r.enables == []
    assert r.events[-1]["event"] == "refused" and r.events[-1]["origin"] == "GUI"


def test_enter_live_refused_when_estop_or_stale_or_stiffness_tbd():
    r = Rig()
    r.feed(estop=True)
    assert "急停" in r.c.enter_live("sync")
    r = Rig()
    r.c.stiffness = "mid"
    assert "TBD" in r.c.enter_live("sync")
    r = Rig()
    r.clock.t += 1.0
    assert "/motor_status" in r.c.enter_live("sync")
    assert not r.c.live


def test_enable_starts_hold_at_current_position_no_jump():
    r = Rig().live_and_hold()
    assert r.enables == [("FR_calf", True)]
    assert r.c.held == (J,)
    first = r.commands[0]
    assert first["position"] == pytest.approx(-0.4) and first["velocity"] == 0.0
    assert (first["kp"], first["kd"], first["torque_ff"], first["mode"]) == (2.9, 1.0, 0.0, POSITION)


def test_ramp_is_bounded_and_clamped_to_driver_limits():
    r = Rig().live_and_hold()
    assert r.c.commit("FR_calf_joint", 3.0, final=True) is None   # far beyond the raw max 0.29
    h = r.c.joint(J)
    assert h.at_range_edge and h.goal == pytest.approx(0.29 - 1e-6) and h.goal < 0.29
    prev = -0.4
    for _ in range(80):
        r.step(1)
        p = r.c.joint(J).p_cmd
        assert p - prev <= FOLLOW_MAX_RAD_S * TICK_S + 1e-9
        prev = p
    assert r.c.joint(J).p_cmd == pytest.approx(0.29 - 1e-6)
    assert r.commands[-1]["velocity"] == 0.0 and not r.c.joint(J).ramping


def test_ramp_uses_driver_max_velocity_when_lower():
    r = Rig()
    r.feed(max_velocity=0.1)
    r.live_and_hold()
    r.c.commit("FR_calf_joint", 0.2)
    r.c.tick()
    assert r.c.joint(J).p_cmd - (-0.4) == pytest.approx(0.1 * TICK_S)
    assert r.commands[-1]["velocity"] == pytest.approx(0.1)


def test_a_joint_that_is_not_commissioned_cannot_hold_next_to_another():
    r = Rig().live_and_hold()                          # FR_hip: config disabled, no calibration
    reason = r.c.confirm_enable(H)
    assert reason.startswith("FR_hip 不能和其他關節同時出力") and "config 未啟用" in reason
    assert ("FR_hip", True) not in r.enables and r.c.held == (J,)
    r = Rig()
    r.live_and_hold(H)                                 # alone it may still hold (single-joint mode as before)
    assert r.c.confirm_enable(J).startswith("FR_calf 不能和其他關節同時出力")   # the holder must qualify too


def test_two_commissioned_joints_hold_together_and_move_independently():
    r = Rig(members=True).live_and_hold()
    assert r.c.confirm_enable(H) is None
    assert r.c.held == (J, H) and r.enables == [("FR_calf", True), ("FR_hip", True)]
    assert r.commands[-1]["joint_name"] == "FR_hip" and r.commands[-1]["position"] == pytest.approx(0.1)
    assert r.c.commit(J, 0.3, final=True) is None      # move FR_calf only (anchor q 0 = p -0.4)
    r.step(20)                                         # 1 s
    assert r.c.joint(H).goal == pytest.approx(0.1) and r.c.joint(H).p_cmd == pytest.approx(0.1)
    assert r.c.joint(J).p_cmd > -0.4
    names = {c["joint_name"] for c in r.commands[-4:]}
    assert names == {"FR_calf", "FR_hip"}              # both re-sent at 20 Hz
    assert r.c.resend_hz() == pytest.approx(20, abs=2)  # per joint


def test_feedback_loss_of_one_joint_holds_every_joint_in_place_with_a_notice_and_no_disable():
    # operator 2026-10-14 decision 5: nothing is released; the lost joint keeps its last command, the others stop too
    r = Rig(members=True).live_and_hold()
    r.c.confirm_enable(H)
    r.step(3)
    before = {J: r.c.joint(J).p_cmd, H: r.c.joint(H).p_cmd}
    for _ in range(20):                                  # 1 s: the calf's feedback is gone, the hip's is fine
        r.clock.t += TICK_S
        r.feed(fresh=False, hip_p=r.c.joint(H).p_cmd)
        r.c.tick()
    assert r.c.held == (J, H) and r.c.feedback_lost == (J,)
    assert {j: r.c.joint(j).p_cmd for j in (J, H)} == before
    assert not any(on is False for _, on in r.enables)
    assert "feedback_lost" in [e["event"] for e in r.events]


def test_rejected_command_of_one_joint_does_not_release_while_the_driver_holds_it():
    # changed 2026-10-13: a refused target with requested_enable True keeps the joint; no Disable, the other joint too
    r = Rig(members=True).live_and_hold()
    r.c.confirm_enable(H)
    base = r._command

    def reject_hip(fields, cb):
        if fields["joint_name"] == "FR_hip":
            r.commands.append(fields)
            cb(False, "position safety limit exceeded")
            return True
        return base(fields, cb)

    r.c.hold._send = reject_hip
    r.step(1)
    assert r.c.held == (J, H) and r.c.rejected[H] == "position safety limit exceeded"
    assert r.c.joint(H).paused                          # the reverted target is refused again: 2 refusals in 1 s
    assert ("FR_calf", False) not in r.enables and ("FR_hip", False) not in r.enables


def test_release_one_joint_keeps_the_others_holding():
    r = Rig(members=True).live_and_hold()
    r.c.confirm_enable(H)
    r.c.release_joint(H)
    assert r.c.held == (J,) and r.enables[-1] == ("FR_hip", False) and r.c.live
    n = len(r.commands)
    r.step(2)
    assert {c["joint_name"] for c in r.commands[n:]} == {"FR_calf"}
    assert r.c.release_joint(H) is not None            # not holding: refused, nothing sent
    assert r.enables[-1] == ("FR_hip", False) and r.enables.count(("FR_hip", False)) == 1


def test_drop_torque_releases_every_held_joint():
    # operator 2026-10-14 decision 7: the 「放掉力矩」 button is the old release path (Disable per joint)
    r = Rig(members=True).live_and_hold()
    r.c.confirm_enable(H)
    r.c.release_all()
    assert r.c.held == () and not r.c.live and not r.c.hold.holding()
    assert ("FR_calf", False) in r.enables and ("FR_hip", False) in r.enables


def test_advanced_page_stays_one_joint_at_a_time():
    r = Rig(members=True)
    r.c.page = "advanced"
    r.live_and_hold()
    assert r.c.confirm_enable(H).startswith("進階頁一次只能一個關節出力")
    assert ("FR_hip", True) not in r.enables


def test_one_enable_request_at_a_time():
    r = Rig(auto=False, members=True)
    r.c.enter_live("sync")
    assert r.c.confirm_enable(J) is None
    assert r.c.confirm_enable(H).startswith("等待 driver 回覆 FR_calf")


def test_drop_torque_disables_every_enabled_joint():
    r = Rig().live_and_hold()
    r.step(2)
    n = len(r.commands)
    r.c.release_all()
    assert r.enables[-1] == ("FR_calf", False)
    assert not r.c.live and r.c.held == () and not r.c.hold.holding()
    r.step(3)
    assert len(r.commands) == n


def test_estop_stops_holds_and_calls_service():
    r = Rig().live_and_hold()
    r.c.estop()
    assert r.estops == [True] and not r.c.hold.holding() and not r.c.live
    assert r.enables[-1] == ("FR_calf", False)            # a Disable per joint after the E-stop (design 3.8)


def test_rejected_hold_disables_that_joint_but_live_stays():
    r = Rig(command_ok=False)
    r.live_and_hold()
    assert r.c.held == () and r.c.live
    assert r.c.rejected["FR_calf_joint"] == "position safety limit exceeded"
    assert r.enables[-1] == ("FR_calf", False)
    assert any(e["origin"] == "driver" and e["message"] == "position safety limit exceeded" for e in r.events)


def test_lost_service_releases_and_reports_gui_origin():
    r = Rig().live_and_hold()
    r.up = False
    r.step(1)
    assert r.c.held == ()
    assert any(e["origin"] == "GUI" and "service" in e["message"] for e in r.events)


def test_stale_status_keeps_the_hold_and_sends_no_disable():
    # operator 2026-10-13: a stale /motor_status only stops the targets; the driver holds, the GUI sends no Disable
    r = Rig().live_and_hold()
    n_enables = len(r.enables)
    r.clock.t += 0.6
    r.c.tick()
    r.c.tick()
    assert r.c.live and r.c.held == (J,) and r.c.hold.holding()
    assert r.c.link_lost
    assert len(r.enables) == n_enables                  # no Disable (no FD) during the link loss
    assert [e["event"] for e in r.events].count("link_lost") == 1
    assert not any(e["event"] == "release" for e in r.events)


def test_fresh_status_after_link_loss_returns_to_zero_without_a_new_target():
    # operator 2026-10-14 decision 4: the restored link starts the return to URDF 0 by itself (no target sent)
    r = Rig(members=True).live_and_hold()
    r.clock.t += 0.6
    r.c.tick()
    assert r.c.link_lost and r.c.joint(J).goal == pytest.approx(-0.4)     # frozen where it is meanwhile
    r.feed()                                            # status fresh again
    r.step(200)
    assert not r.c.link_lost and r.c.held == (J,) and r.c.joint(J).zeroing
    assert r.c.joint(J).p_cmd == pytest.approx(0.0, abs=1e-6)
    assert ("FR_calf", False) not in r.enables
    names = [e["event"] for e in r.events]
    assert names.count("link_lost") == 1 and names.count("link_restored") == 1


def test_esc_during_link_loss_sends_no_disable_and_returns_to_zero_after_the_link_is_back():
    r = Rig(members=True).live_and_hold()
    r.clock.t += 0.6
    r.c.tick()
    r.c.return_to_zero("回零點（Esc）")                    # no targets while the status is stale
    assert ("FR_calf", False) not in r.enables and not r.c.live and r.c.held == (J,)
    r.feed()
    r.step(200)
    assert r.c.joint(J).p_cmd == pytest.approx(0.0, abs=1e-6) and ("FR_calf", False) not in r.enables


def test_lost_motor_feedback_with_fresh_status_holds_in_place_and_sends_no_disable():
    r = Rig().live_and_hold()
    r.feed(fresh=False)                                 # status fresh, the joint's own feedback lost
    r.c.tick()
    assert r.c.held == (J,) and not r.c.link_lost and r.c.feedback_lost == (J,)
    assert ("FR_calf", False) not in r.enables


def test_ramp_does_not_run_ahead_while_replies_are_stalled():
    r = Rig().live_and_hold()
    assert r.c.commit(J, 0.6, final=True) is None       # raw goal 0.2 = 0.6 rad (34 deg) ahead of the -0.4 start
    r.step(3)
    before = r.c.joint(J).p_cmd
    last_accepted = r.commands[-1]["position"]
    assert last_accepted == pytest.approx(before)
    r.auto = False                                       # the driver's replies stop for 1.0 s of fake time
    n = len(r.commands)
    r.step(1)                                            # first stalled request: the one step it may still take
    frozen = r.c.joint(J).p_cmd
    r.step(20)
    assert r.c.joint(J).p_cmd == pytest.approx(frozen)   # not advanced while awaiting
    assert r.c.held == (J,)
    r.auto = True
    for cb, ok, msg in r.waiting:                        # the stalled replies arrive now
        cb(ok, msg)
    r.waiting.clear()
    r.step(1)
    calf = [c["position"] for c in r.commands[n:] if c["joint_name"] == "FR_calf"]
    assert calf
    prev = last_accepted
    for p in calf:
        assert abs(p - prev) <= math.radians(10.0) + 1e-9
        prev = p
    r.step(200)
    assert r.c.held == (J,) and ("FR_calf", False) not in r.enables
    assert r.c.joint(J).p_cmd == pytest.approx(0.2)


def test_feedback_gap_drops_anchor_but_holds_in_place():
    # a gap drops the anchor for good (no automatic re-anchor); the hold stays where it is, no release (decision 5)
    r = Rig().live_and_hold()
    r.feed(fresh=False)
    r.c.tick()
    assert r.c.held == (J,) and r.c.live
    assert "FR_calf_joint" not in r.c.anchors.map
    r.feed()
    assert "FR_calf_joint" not in r.c.anchors.map     # no automatic re-anchor after a gap
    assert r.c.held == (J,) and ("FR_calf", False) not in r.enables


def test_rejected_enable_shows_driver_text():
    r = Rig(enable_ok=False)
    r.live_and_hold("FR_hip_joint")
    assert r.c.held == ()
    assert r.c.rejected["FR_hip_joint"] == "motor slot is disabled in config"


def test_late_enable_reply_after_release_is_undone():
    r = Rig(auto=False)
    r.c.enter_live("sync")
    r.c.confirm_enable("FR_calf_joint")
    r.c.release_all()
    cb, ok, msg = r.waiting.pop(0)
    cb(ok, msg)
    assert r.c.held == ()
    assert r.enables[-1] == ("FR_calf", False)


def test_raw_mit_uses_same_gates_and_mode():
    r = Rig()
    r.c.page = "advanced"
    assert r.c.commit_raw("FR_calf_joint", -0.3, 0.0, 2.9, 1.0, 0.0) == "預覽模式：不送命令"
    r.live_and_hold()
    assert r.c.commit_raw("FR_calf_joint", -0.3, 0.0, 5.0, 1.5, 0.2) is None
    r.step(1)
    f = r.commands[-1]
    assert f["mode"] == RAW_MIT and (f["kp"], f["kd"], f["torque_ff"]) == (5.0, 1.5, 0.2)
    assert r.c.commit_raw("FR_calf_joint", math.nan, 0, 0, 0, 0) is not None


def test_raw_extra_does_not_survive_a_release():
    r = Rig()
    r.c.page = "advanced"
    r.live_and_hold()
    assert r.c.commit_raw("FR_calf_joint", -0.3, 0.5, 5.0, 1.5, 0.2) is None
    r.c.release_all()
    r.live_and_hold()
    first = r.commands[-1]
    assert first["mode"] == RAW_MIT and first["position"] == pytest.approx(-0.4)
    assert (first["velocity"], first["kp"], first["kd"], first["torque_ff"]) == (0.0, 2.9, 1.0, 0.0)


def test_driver_refused_enable_sends_no_disable_but_transport_failure_does():
    r = Rig(enable_ok=False)
    r.live_and_hold("FR_hip_joint")
    assert r.enables == [("FR_hip", True)]           # a Disable would clear another client's target / send FD
    r = Rig(auto=False)
    r.live_and_hold("FR_hip_joint")
    cb, _, _ = r.waiting.pop(0)
    cb(False, TRANSPORT_FAILED + "InvalidHandle: context invalid")
    assert r.enables[-1] == ("FR_hip", False)


def test_old_enable_reply_does_not_disturb_a_newer_hold():
    r = Rig(auto=False)
    r.c.enter_live("sync")
    r.c.confirm_enable("FR_calf_joint")
    r.step(41)                                          # first request times out
    r.c.enter_live("sync")
    r.c.confirm_enable("FR_calf_joint")
    old, new = r.waiting.pop(0), r.waiting.pop(-1)
    new[0](True, "Enable requested")
    n = len(r.enables)
    old[0](True, "Enable requested")                    # the late reply of the timed-out request
    assert r.c.held == (J,) and len(r.enables) == n


def test_raising_send_counts_as_not_issued_and_loop_continues():
    r = Rig().live_and_hold()
    r.c.enabled.add("FR_hip_joint")

    def boom(joint, on, cb):
        if joint == "FR_calf":
            raise RuntimeError("context invalid")
        r.enables.append((joint, on))
        return True

    r.c._send_enable = boom
    r.c.release_all()                                   # must not raise
    assert ("FR_hip", False) in r.enables
    assert any(e.get("joint") == "FR_calf" and e["origin"] == "GUI" and not e["success"] for e in r.events)


def test_enable_reply_timeout_disables():
    r = Rig(auto=False)
    r.c.enter_live("sync")
    r.c.confirm_enable("FR_calf_joint")
    r.step(41)                                          # > 2 s
    assert r.c.pending is None and r.enables[-1] == ("FR_calf", False)
    cb, ok, msg = r.waiting.pop(0)                      # late success is undone too
    cb(ok, msg)
    assert r.c.held == () and r.enables[-1] == ("FR_calf", False)


def test_refused_target_keeps_the_joint_at_its_last_accepted_position():
    r = Rig(members=True).live_and_hold()
    r.c.confirm_enable(H)
    assert r.c.commit(J, 0.6, final=True) is None       # raw goal 0.2: the ramp is under way
    r.step(3)                                           # accepted positions
    p_ok = r.c.joint(J).p_ok
    assert p_ok == pytest.approx(r.c.joint(J).p_cmd)
    hip_goal = r.c.joint(H).goal
    r.reject_when = lambda f: f["joint_name"] == "FR_calf" and f["position"] > p_ok + 1e-9
    n = len(r.commands)
    r.step(1)                                           # the next ramp step is refused once
    h = r.c.joint(J)
    assert h is not None and r.c.held == (J, H)
    assert ("FR_calf", False) not in r.enables and ("FR_hip", False) not in r.enables
    assert h.goal == pytest.approx(p_ok) and h.p_cmd == pytest.approx(p_ok)
    calf_cmds = [c for c in r.commands if c["joint_name"] == "FR_calf"]
    assert calf_cmds[-1]["position"] == pytest.approx(p_ok)   # the re-sent request carries the accepted position
    assert r.c.rejected[J] == "position safety limit exceeded"
    assert [e["event"] for e in r.events].count("target_rejected") == 1
    assert r.c.joint(H).goal == pytest.approx(hip_goal) and not r.c.joint(H).paused   # other joint untouched
    assert any(c["joint_name"] == "FR_hip" for c in r.commands[n:])   # the other joint keeps being re-sent


def test_two_refusals_within_one_second_pause_the_resend_and_the_next_target_resumes_from_p_ok():
    r = Rig().live_and_hold()
    r.step(3)
    p_ok = r.c.joint(J).p_ok
    r.reject_when = lambda f: f["joint_name"] == "FR_calf"   # the reverted position is refused too
    r.step(1)                                           # refused, reverted to p_ok, the re-sent p_ok refused too
    h = r.c.joint(J)
    assert r.c.held == (J,) and h.paused
    assert ("FR_calf", False) not in r.enables
    events = [e["event"] for e in r.events]
    assert events.count("hold_paused") == 1
    assert events.count("target_rejected") == 2
    n = len(r.commands)
    r.step(10)                                          # paused: no re-send for this joint
    assert len(r.commands) == n
    assert r.c.held == (J,) and ("FR_calf", False) not in r.enables
    r.reject_when = None                                # the operator sends a new target
    assert r.c.commit(J, 0.6, final=True) is None
    h = r.c.joint(J)
    assert not h.paused and h.p_cmd == pytest.approx(p_ok)
    assert r.commands[-1]["joint_name"] == "FR_calf" and r.commands[-1]["position"] == pytest.approx(p_ok)
    r.step(5)
    assert r.c.joint(J).p_cmd > p_ok and r.c.held == (J,)


def test_refused_target_while_driver_released_the_joint_still_releases():
    r = Rig().live_and_hold()
    r.requested_override = False                        # the driver reports requested_enable False
    r.reject_when = lambda f: True
    r.step(1)
    assert r.c.held == () and ("FR_calf", False) in r.enables


def test_refused_target_while_status_is_stale_keeps_holding_and_pauses_that_joint():
    # reviewer 2026-10-14 item 3 (decision 1): a refusal during the link loss stops only that joint's re-send; no Disable
    r = Rig().live_and_hold()

    def refuse_and_let_status_age(fields):
        r.clock.t += 0.6                                # status is stale when the refusal arrives
        return True

    r.reject_when = refuse_and_let_status_age
    r.step(1)
    assert r.c.held == ("FR_calf_joint",) and r.c.joint("FR_calf_joint").paused
    assert ("FR_calf", False) not in r.enables


def test_held_joint_the_driver_released_for_more_than_one_second_is_released_on_the_gui_side():
    r = Rig().live_and_hold()
    r.requested_override = False
    r.step(10)                                          # 0.5 s: within the grace, still held
    assert r.c.held == (J,)
    r.step(25)                                          # > 1.0 s without requested_enable
    assert r.c.held == () and ("FR_calf", False) in r.enables
    assert any(e["event"] == "disable" and "driver 已放掉" in e["message"] for e in r.events)


def test_requested_enable_false_within_one_second_after_enable_is_not_released():
    r = Rig().live_and_hold()
    r.requested_override = False
    r.step(15)                                          # 0.75 s after the hold was created
    assert r.c.held == (J,) and ("FR_calf", False) not in r.enables


def test_disable_not_issued_is_resent_until_the_driver_confirms():
    r = Rig().live_and_hold()
    r.requested_override = True                         # the driver still enables the joint
    r.up = False
    r.c.release_all()                                   # Esc: service not ready, nothing goes out
    assert ("FR_calf", False) not in r.enables
    r.up = True
    r.step(9)                                           # 0.45 s: not yet
    assert ("FR_calf", False) not in r.enables
    r.step(2)                                           # >= 0.5 s: re-sent
    assert ("FR_calf", False) in r.enables
    r.step(25)                                          # still requested_enable True after > 1.0 s
    names = [e["event"] for e in r.events]
    assert names.count("release_unconfirmed") == 1 and "release_confirmed" not in names
    r.requested_override = False                        # the driver confirms the release
    r.step(1)
    names = [e["event"] for e in r.events]
    assert names.count("release_confirmed") == 1 and names.count("release_unconfirmed") == 1
    n = r.enables.count(("FR_calf", False))
    r.step(20)
    assert r.enables.count(("FR_calf", False)) == n     # confirmed: no more Disable


def test_esc_during_link_loss_with_a_lost_disable_is_resent_and_a_second_esc_still_disables():
    r = Rig().live_and_hold()
    r.requested_override = True
    r.clock.t += 0.6
    r.c.tick()                                          # link lost
    assert r.c.link_lost
    r.lost_disable = True
    r.c.release_all()                                   # Esc: this Disable never reaches the driver
    assert ("FR_calf", False) not in r.enables
    r.lost_disable = False
    r.step(12)                                          # link back, the driver still enables the joint
    assert ("FR_calf", False) in r.enables              # re-sent by the pending release
    assert r.c.held == ()
    n = r.enables.count(("FR_calf", False))
    r.c.release_all()                                   # second Esc: _holds is empty
    assert r.enables.count(("FR_calf", False)) == n + 1


def test_release_all_disables_a_joint_the_driver_enables_without_a_gui_hold():
    r = Rig()
    r.requested_override = True
    r.feed()
    r.c.release_all()
    assert ("FR_calf", False) in r.enables


def test_driver_only_enabled_lists_such_joints_but_not_held_or_just_enabled_ones():
    r = Rig(members=True).live_and_hold()               # J held
    r.c.confirm_enable(H)                               # H held ...
    r.c.release_joint(H)                                # ... and released at once (within the 1 s grace)
    r.requested_override = True
    r.feed()
    assert r.c.driver_only_enabled == ()
    r.step(25)                                          # 1.25 s later: H is still enabled by the driver, not by the GUI
    assert r.c.driver_only_enabled == (H,)


def test_re_enable_of_a_pending_release_sends_no_further_disable():
    r = Rig().live_and_hold()
    r.requested_override = True
    r.up = False
    r.c.release_all()                                   # Disable not issued: pending
    r.up = True
    assert r.c.enter_live("sync") is None
    assert r.c.confirm_enable(J) is None                # the operator enables the joint again
    n = r.enables.count(("FR_calf", False))
    r.step(20)
    assert r.enables.count(("FR_calf", False)) == n
    assert r.c.held == (J,)


def test_late_reply_of_an_old_hold_does_not_change_p_ok_of_the_new_hold():
    r = Rig().live_and_hold()
    assert r.c.commit(J, 0.6, final=True) is None
    r.auto = False
    r.step(3)                                           # requests of the old hold stay unanswered
    old = list(r.waiting)
    r.waiting.clear()
    r.auto = True
    r.c.release_all()                                   # Esc
    r.feed(p=-0.2)
    assert r.c.enter_live("sync") is None
    assert r.c.confirm_enable(J) is None                # new hold starts at -0.2
    assert r.c.joint(J).p_ok == pytest.approx(-0.2)
    for cb, ok, msg in old:                             # late success replies of the old hold (positions ~ -0.36)
        cb(ok, msg)
    assert r.c.joint(J).p_ok == pytest.approx(-0.2)


def test_frozen_gui_holds_in_place_and_returns_to_zero_when_the_gui_recovers():
    # operator 2026-10-14 decision 3: GUI hung = hold in place, no Disable; recovery = return to URDF 0
    r = Rig(members=True).live_and_hold()
    r.c.gui_heartbeat = r.clock.t
    for _ in range(25):                                 # 1.25 s without a Qt refresh
        r.clock.t += TICK_S
        r.feed(p=r.c.joint(J).p_cmd)
        r.c.tick()
    assert r.c.held == (J,) and not r.c.joint(J).zeroing and r.c.joint(J).p_cmd == pytest.approx(-0.4)
    assert not any(on is False for _, on in r.enables)
    for _ in range(200):                                # the GUI refreshes again
        r.clock.t += TICK_S
        r.c.gui_heartbeat = r.clock.t
        r.feed(p=r.c.joint(J).p_cmd)
        r.c.tick()
    assert r.c.joint(J).zeroing and r.c.joint(J).p_cmd == pytest.approx(0.0, abs=1e-6)
    assert not any(on is False for _, on in r.enables)


def test_send_exception_text_reaches_the_operator():
    r = Rig().live_and_hold()

    def boom(joint, on, cb):
        raise RuntimeError("context invalid")

    r.c._send_enable = boom
    r.c.release_all()
    assert any("RuntimeError: context invalid" in e["message"] for e in r.events if e["origin"] == "GUI")


def test_resend_rate_counts_issued_commands():
    r = Rig().live_and_hold()
    r.step(20)                                          # 1 s at 20 Hz, replies are synchronous
    assert r.c.resend_hz() == pytest.approx(20, abs=1)


def test_velocity_mode_target_position_is_none_but_staged():
    from types import SimpleNamespace

    from can_control.hmi.model import motor_from_msg
    m = SimpleNamespace(feedback_valid=True, safety_limits_configured=False, mode=2, slot_index=6, joint_name="FR_calf",
                        assigned=True, motor_id=6, enabled_in_config=True, state="ONLINE", online=True,
                        feedback_stale=False, feedback_age_sec=0.01, requested_enable=True, fault_latched=False,
                        error_code=0, error_text="", position_rad=0.1, position_delta_rad=0.0, velocity_rad_s=0.0,
                        torque_nm=0.0, mos_temp_raw=30, motor_temp_raw=30, target_position=0.0, target_velocity=0.5,
                        target_kp=0.0, target_kd=1.0, target_torque_ff=0.0,
                        mapping_confirmed=False, frame_active=False, direction=0, zero_offset=0.0)
    v = motor_from_msg(m)
    assert v.target_position is None and v.mode == 2 and v.target_velocity == 0.5


def test_a_disable_or_estop_reply_that_says_fd_was_not_sent_is_shown_as_refused():
    for msg in ("Disable; FD 未送出: CAN bus is not transmit-ready",                  # MIT wording
                "Disable; Disable not sent: CAN bus is not transmit-ready"):         # cia402 wording (motor_node)
        for action in ("esc", "estop"):
            r = Rig().live_and_hold()
            r.release_msg = msg
            r.events.clear()
            r.c.release_all() if action == "esc" else r.c.estop()
            replies = [e for e in r.events if e["event"] == "reply" and e["origin"] == "driver"]
            assert replies and all(e["success"] is False and msg in e["message"] for e in replies)
    r = Rig().live_and_hold()
    r.events.clear()
    r.c.release_all()
    assert all(e["success"] for e in r.events if e["event"] == "reply")      # a normal reply stays accepted


def test_frame_active_joint_anchors_to_absolute_q():
    # The driver already reports joint q (direction/zero_offset applied): the GUI angle must be that q, not a delta
    # from the pose at entry, and a commanded q goes to the driver unchanged.
    r = Rig()
    status = DriverStatus(received=r.clock.t, stamp=0.0, backend="MOCK", interface="", tx_policy="RX_ONLY",
                          tx_authorized=False, operstate="MOCK", bus_state="MOCK", bitrate=None, estop=False,
                          scheduler=True, rx_rate=0.0, tx_rate=0.0, rx_total=0, tx_total=0)
    view = motor(6, "FR_calf", 0.3)
    view.frame_active = True
    status.motors = {"FR_calf_joint": view}
    r.c.anchors.reset()
    r.c.anchors.observe(status, True)
    assert r.c.anchors.actual("FR_calf_joint", status) == pytest.approx(0.3)
    assert r.c.anchors.raw("FR_calf_joint", -0.2) == pytest.approx(-0.2)


def test_release_all_after_a_failure_also_cancels_a_pending_enable():
    # review 2026-10-05: A holds, B's Enable is in flight, A fails -> B's late success must not start a hold
    r = Rig(auto=False, members=True)
    r.c.enter_live("sync")
    r.c.confirm_enable(J)
    cb, ok, msg = r.waiting.pop()
    cb(ok, msg)
    r.step(1)
    r.waiting.clear()
    assert r.c.confirm_enable(H) is None
    hcb = r.waiting.pop()
    r.c.release_all()                                    # 放掉力矩 while H's Enable is in flight
    hcb[0](True, "Enable requested")
    assert r.c.held == () and not r.c.hold.holding()
    assert ("FR_hip", False) in r.enables and ("FR_calf", False) in r.enables


def test_enable_transport_failure_cancels_only_that_joint_and_zeroes_the_holding_one():
    r = Rig(auto=False, members=True)
    r.c.enter_live("sync")
    r.c.confirm_enable(J)
    cb, ok, msg = r.waiting.pop()
    cb(ok, msg)
    r.waiting.clear()
    r.c.confirm_enable(H)
    hcb = r.waiting.pop()
    hcb[0](False, TRANSPORT_FAILED + "timeout")
    # decision 3: the hip's transport failure cancels only the hip; the calf holds and returns to zero
    assert r.c.held == (J,) and r.c.joint(J).zeroing and ("FR_hip", False) in r.enables
    assert ("FR_calf", False) not in r.enables
    r = Rig(members=True).live_and_hold()
    r.up = False                                        # the Enable request for B cannot even be issued
    assert r.c.confirm_enable(H).startswith("service 不可用")
    assert r.c.held == (J,) and r.c.joint(J).zeroing    # decision 3: the holding joint returns to zero
    assert ("FR_calf", False) not in r.enables and ("FR_hip", False) not in r.enables


def test_release_not_confirmed_is_reported_only_after_a_second_without_confirmation():
    # audit 2026-10-14 A: a Disable that cannot reach the driver must stay visible (banner), not look like a release
    r = Rig().live_and_hold()
    r.up = False                                        # the Disable cannot be issued
    r.c.release_all()
    assert r.c.release_unconfirmed == ()                # first second: normal confirmation delay
    r.clock.t += 1.2
    r.c.tick()                                          # status stale: no confirmation can arrive
    assert r.c.release_unconfirmed == (J,)
    r.up = True
    r.feed()                                            # fresh status: requested_enable False confirms the release
    r.c.tick()
    assert r.c.release_unconfirmed == ()


def test_a_restarted_gui_cannot_power_a_second_joint_the_driver_still_enables():
    # audit 2026-10-14 H: an uncalibrated joint the driver reports requested_enable counts as "other" joint
    r = Rig(members=True)
    assert r.c.enter_live("sync") is None
    r.feed()
    r.c.status.motors[H] = motor(4, "FR_hip", 0.1, member=False, requested=True)
    why = r.c.why_not(J)
    assert why is not None and "FR_hip" in why
    assert r.c.confirm_enable(J) == why
    assert r.enables == []


def test_estop_also_disables_a_joint_the_driver_enables_without_a_gui_hold():
    # audit 2026-10-14 I: estop uses the same resend set as release_all
    r = Rig()
    r.requested_override = True
    r.feed()
    r.c.estop()
    assert ("FR_calf", False) in r.enables


def test_link_loss_freezes_the_goal_and_the_restored_link_returns_to_zero_not_to_the_old_target():
    # audit 2026-10-14 J (kept) + operator 2026-10-14 decision 4: the old target is dropped; the link restore goes to 0
    r = Rig(members=True).live_and_hold()
    assert r.c.commit(J, 0.3, final=True) is None       # q 0.3 = p -0.1 (anchor q 0 <-> p -0.4)
    r.step(2)
    before = r.c.joint(J).p_cmd
    assert before > -0.4 and r.c.joint(J).goal == pytest.approx(-0.1)
    r.clock.t += 0.6
    r.c.tick()
    assert r.c.link_lost and r.c.joint(J).goal == pytest.approx(before)
    r.feed()                                            # status fresh again
    r.step(200)
    assert r.c.joint(J).zeroing and r.c.joint(J).goal == pytest.approx(0.0, abs=1e-6)
    assert r.c.joint(J).p_cmd == pytest.approx(0.0, abs=1e-6)


def test_refused_first_command_is_released_when_the_driver_never_staged_it():
    # audit 2026-10-14 G: the driver has no staged position (mode DISABLED): nothing to hold, so release
    r = Rig(staged=False, members=True)
    r.requested_override = True                         # driver reports requested_enable True
    r.feed()
    r.c.hold._send = lambda fields, cb: (r.commands.append(fields), cb(False, "position safety limit exceeded"), True)[2]
    assert r.c.enter_live("sync") is None
    assert r.c.confirm_enable(J) is None
    assert r.c.held == () and ("FR_calf", False) in r.enables
    assert not any(e["event"] == "hold_paused" for e in r.events)


# ---- return to URDF 0 (2026-10-14) -----------------------------------------------------------------------------
ZERO_RATE = math.radians(10.0)


def test_esc_ramps_the_held_joint_to_urdf_zero_at_most_10_deg_s_and_keeps_holding():
    # decision 1: every holding joint ramps to q = 0 at <= 10 deg/s and then holds there
    r = Rig(members=True).live_and_hold()                # calf at -0.4 rad, zero_offset 0.0
    r.c.return_to_zero("回零點（Esc）")
    assert not r.c.live and r.c.held == (J,) and r.c.joint(J).zeroing
    n = len(r.commands)
    r.step(200)                                          # 10 s: the ramp (about 2.3 s) is long finished
    cmds = r.commands[n:]
    assert cmds and all(abs(c["velocity"]) <= ZERO_RATE + 1e-9 for c in cmds)
    assert r.c.joint(J).p_cmd == pytest.approx(0.0, abs=1e-6) and r.c.held == (J,)
    assert ("FR_calf", False) not in r.enables           # Esc sends no Disable to a holding joint
    assert r.c.zero_left() == ()


def test_zero_outside_the_limits_stops_at_the_nearest_limit_with_a_notice():
    # decision 2: q = 0 is outside the driver's range now -> the nearest point inside, and the notice
    r = Rig(members=True).live_and_hold()
    r.feed(lo=0.1, hi=0.5)
    r.c.return_to_zero("回零點（Esc）")
    r.feed(lo=0.1, hi=0.5)
    r.c.tick()
    assert r.c.joint(J).goal == pytest.approx(0.1 + 1e-6)
    notes = [e for e in r.events if e["event"] == "zero_clamped"]
    assert len(notes) == 1 and "沒到 0，停在限位" in notes[0]["message"]


def test_a_new_target_interrupts_the_return_to_zero():
    # decision 6: a new operator target during the return replaces the zero goal
    r = Rig(members=True).live_and_hold()
    r.c.return_to_zero("回零點（Esc）")
    r.step(3)
    assert r.c.joint(J).zeroing and r.c.joint(J).p_cmd > -0.4 + 1e-9
    assert r.c.enter_live("sync") is None
    assert r.c.commit(J, -0.2, final=True) is None       # anchor (q 0 <-> p -0.4): q -0.2 is raw -0.6
    assert not r.c.joint(J).zeroing and r.c.joint(J).goal == pytest.approx(-0.6)
    r.step(200)
    assert r.c.joint(J).p_cmd == pytest.approx(-0.6, abs=1e-6)


def test_zero_left_lists_the_joints_until_each_is_within_one_degree_of_zero():
    # decision 8 (close countdown): what the window waits for
    r = Rig(members=True).live_and_hold()
    r.c.return_to_zero()
    assert r.c.zero_left() == (J,)
    r.step(200)
    assert r.c.zero_left() == ()


def test_zero_one_joint_returns_it_alone_and_the_other_keeps_holding():
    # decision 3: 「放這顆」 returns only that joint to zero
    r = Rig(members=True).live_and_hold()
    r.c.confirm_enable(H)
    assert r.c.zero_joint(H) is None
    assert r.c.held == (J, H) and r.c.joint(H).zeroing and not r.c.joint(J).zeroing
    assert not any(on is False for _, on in r.enables)
    r.step(200)
    assert r.c.joint(H).p_cmd == pytest.approx(0.0, abs=1e-6)
    assert r.c.joint(J).p_cmd == pytest.approx(-0.4) and r.c.held == (J, H)


def test_an_uncalibrated_joint_holds_in_place_on_return_to_zero_and_says_why():
    # no direction / zero_offset = no URDF 0 known: hold in place with a notice, never a guessed target
    r = Rig().live_and_hold()
    r.c.return_to_zero()
    r.step(20)
    assert r.c.held == (J,) and r.c.joint(J).p_cmd == pytest.approx(-0.4)
    assert any(e["event"] == "zero_unknown" for e in r.events) and ("FR_calf", False) not in r.enables


def test_refused_enable_with_a_fresh_link_zeroes_the_holding_joint_and_cancels_only_the_pending_one():
    # decision 3: a refused Enable cancels only the joint not yet holding; the holding one returns to zero
    r = Rig(auto=False, members=True)
    r.c.enter_live("sync")
    r.c.confirm_enable(J)
    cb, ok, msg = r.waiting.pop(0)
    cb(ok, msg)                                          # calf holds
    r.waiting.clear()
    assert r.c.confirm_enable(H) is None                 # hip's Enable pending
    cb, _, _ = r.waiting.pop(0)
    cb(False, "motor slot is disabled in config")        # the driver refuses the hip
    assert r.c.held == (J,) and r.c.joint(J).zeroing and r.c.pending is None
    assert ("FR_hip", False) not in r.enables            # a driver refusal leaves the motor disabled: no Disable


def test_driver_released_joint_is_dropped_alone_and_the_others_keep_holding():
    # the driver disables a motor on stale feedback by itself: only that joint leaves the hold (not a cascade)
    r = Rig(members=True).live_and_hold()
    r.c.confirm_enable(H)
    r.released_by_driver.add(J)
    r.step(40)                                           # > 1 s without requested_enable on the calf
    assert r.c.held == (H,) and ("FR_calf", False) in r.enables and ("FR_hip", False) not in r.enables
    assert any(e["event"] == "disable" and "driver 已放掉" in e["message"] for e in r.events)


def test_return_to_zero_resumes_a_paused_hold():
    # a hold refused twice is paused (no re-send until a target); Esc must still bring that joint back to URDF 0
    r = Rig(members=True).live_and_hold()
    r.c.hold.stop("FR_calf")                              # what CommandHold does after the refusals: the slot is dropped
    r.c.joint(J).paused = True
    r.c.return_to_zero("回零點（Esc）")
    assert r.c.joint(J).paused is False and r.c.hold.is_holding("FR_calf")
    r.step(200)
    assert r.c.joint(J).p_cmd == pytest.approx(0.0, abs=1e-6) and r.c.held == (J,)


def test_raw_mit_return_to_zero_keeps_the_operator_torque_ff_on_the_first_command():
    # reviewer 2026-10-14 item 2 (live): a joint held in RAW_MIT with torque_ff 3 Nm must not see its feed-forward stepped
    # to 0 when the return to zero starts (the joint would drop about 0.6 rad); only position and velocity follow the ramp
    r = Rig(members=True)
    r.c.page = "advanced"
    r.live_and_hold()
    assert r.c.commit_raw(J, -0.3, 0.0, 5.0, 1.5, 3.0) is None
    r.step(40)                                           # the ramp to -0.3 (15 deg/s) is long finished
    assert r.c.joint(J).p_cmd == pytest.approx(-0.3)
    n = len(r.commands)
    r.c.return_to_zero("回零點（Esc）")
    r.step(1)
    first = r.commands[n]                                # the first command of the return
    assert (first["mode"], first["kp"], first["kd"], first["torque_ff"]) == (RAW_MIT, 5.0, 1.5, 3.0)
    assert abs(first["position"] - (-0.3)) <= math.radians(10.0) * TICK_S + 1e-9   # one tick of the ramp, no jump
    r.step(200)
    assert r.commands[-1]["torque_ff"] == 3.0 and r.c.joint(J).p_cmd == pytest.approx(0.0, abs=1e-6)
