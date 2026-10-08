"""Offline tests of the HMI commit path (can_control/hmi/live.py). No Qt, no ROS, no CAN."""

import math

import pytest

from can_control.hmi.live import FOLLOW_MAX_RAD_S, POSITION, RAW_MIT, TICK_S, TRANSPORT_FAILED, LiveController
from can_control.hmi.model import DriverStatus, MotorView


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


J, H = "FR_calf_joint", "FR_hip_joint"


def motor(slot, name, p=-0.4, fresh=True, max_velocity=1.0, member=False):
    """``member``: commissioned and calibrated (model.why_not_member is None), so it may hold next to other joints."""
    return MotorView(slot_index=slot, joint_name=name, motor_id=slot, enabled_in_config=slot == 6 or member,
                     state="ONLINE", online=fresh, feedback_valid=fresh, feedback_stale=False, feedback_age=0.02,
                     requested_enable=False, fault=False, error_code=0, error_text="", position=p if fresh else None,
                     min_position=-1.02, max_position=0.29, max_velocity=max_velocity, max_kp=20.0, max_kd=2.0,
                     max_torque=3.0, mapping_confirmed=member, calibrated=member, direction=1 if member else None,
                     zero_offset=0.0 if member else None)


class Rig:
    """Controller + fake driver. ``auto`` replies synchronously; otherwise replies wait in ``waiting``."""

    def __init__(self, auto=True, enable_ok=True, command_ok=True, members=False):
        self.clock = Clock()
        self.members = members            # both joints commissioned: they may hold together
        self.enables, self.commands, self.estops, self.events, self.waiting = [], [], [], [], []
        self.auto, self.enable_ok, self.command_ok = auto, enable_ok, command_ok
        self.up = True
        self.release_msg = None   # reply text for Disable / E-stop when set (the driver's "FD 未送出" case)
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
        self.enables.append((joint, on))
        msg = "Enable requested" if self.enable_ok else "motor slot is disabled in config"
        self._reply(cb, self.enable_ok or not on, self.release_msg if (not on and self.release_msg) else msg)
        return True

    def _command(self, fields, cb):
        if not self.up:
            return False
        self.commands.append(fields)
        self._reply(cb, self.command_ok, "Command validated" if self.command_ok else "position safety limit exceeded")
        return True

    def _estop(self, stop, cb):
        self.estops.append(stop)
        cb(True, self.release_msg or "Mock software E-stop latched")
        return True

    def feed(self, p=-0.4, fresh=True, estop=False, hip_p=0.1, hip_fresh=True, **kw):
        status = DriverStatus(received=self.clock.t, stamp=0.0, backend="MOCK", interface="", tx_policy="RX_ONLY",
                              tx_authorized=False, operstate="MOCK", bus_state="MOCK", bitrate=None, estop=estop,
                              scheduler=True, rx_rate=0.0, tx_rate=0.0, rx_total=0, tx_total=0)
        status.motors = {J: motor(6, "FR_calf", p, fresh, member=self.members, **kw),
                         H: motor(4, "FR_hip", hip_p, hip_fresh, member=self.members)}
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


def test_feedback_loss_of_one_joint_releases_every_held_joint():
    r = Rig(members=True).live_and_hold()
    r.c.confirm_enable(H)
    r.feed(hip_fresh=False)
    r.c.tick()
    assert r.c.held == () and r.c.live
    assert ("FR_calf", False) in r.enables and ("FR_hip", False) in r.enables


def test_rejected_command_of_one_joint_releases_every_held_joint():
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
    assert r.c.held == () and r.c.rejected[H] == "position safety limit exceeded"
    assert ("FR_calf", False) in r.enables and ("FR_hip", False) in r.enables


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


def test_esc_releases_every_held_joint():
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


def test_esc_releases_and_disables_every_enabled_joint():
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


def test_stale_status_releases_everything():
    r = Rig().live_and_hold()
    r.clock.t += 0.6
    r.c.tick()
    assert not r.c.live and r.c.held == ()
    assert r.enables[-1] == ("FR_calf", False)


def test_feedback_gap_drops_anchor_and_releases_joint():
    r = Rig().live_and_hold()
    r.feed(fresh=False)
    r.c.tick()
    assert r.c.held == () and r.c.live
    assert "FR_calf_joint" not in r.c.anchors.map
    r.feed()
    assert "FR_calf_joint" not in r.c.anchors.map     # no automatic re-anchor after a gap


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


def test_frozen_gui_releases_the_hold():
    r = Rig().live_and_hold()
    r.c.gui_heartbeat = r.clock.t
    r.step(10)                                          # 0.5 s: still holding
    assert r.c.held == (J,)
    r.step(11)                                          # > 1 s without a Qt refresh
    assert r.c.held == () and not r.c.live and r.enables[-1] == ("FR_calf", False)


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
    for action in ("esc", "estop"):
        r = Rig().live_and_hold()
        r.release_msg = "Disable; FD 未送出: CAN bus is not transmit-ready"
        r.events.clear()
        r.c.release_all() if action == "esc" else r.c.estop()
        replies = [e for e in r.events if e["event"] == "reply" and e["origin"] == "driver"]
        assert replies and all(e["success"] is False and "FD 未送出" in e["message"] for e in replies)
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
    r.feed(fresh=False)
    r.c.tick()
    r.feed()
    hcb[0](True, "Enable requested")
    assert r.c.held == () and not r.c.hold.holding()
    assert ("FR_hip", False) in r.enables and ("FR_calf", False) in r.enables


def test_enable_transport_failure_releases_every_held_joint():
    r = Rig(auto=False, members=True)
    r.c.enter_live("sync")
    r.c.confirm_enable(J)
    cb, ok, msg = r.waiting.pop()
    cb(ok, msg)
    r.waiting.clear()
    r.c.confirm_enable(H)
    hcb = r.waiting.pop()
    hcb[0](False, TRANSPORT_FAILED + "timeout")
    assert r.c.held == () and ("FR_calf", False) in r.enables and ("FR_hip", False) in r.enables
    r = Rig(members=True).live_and_hold()
    r.up = False                                        # the Enable request for B cannot even be issued
    assert r.c.confirm_enable(H).startswith("service 不可用")
    assert r.c.held == ()
