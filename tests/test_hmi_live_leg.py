"""Offline: 「整腿出力」 (one 1 s hold enables the whole leg) and the limit pre-check before any Enable (2026-10-06).

Bench run 2026-10-06 (docs/evidence/2026-10-06_ros_rr_multi_live_motion_110013_logs/): enabling one joint at a time
left the others limp, and an Enable at a position outside the configured limits was accepted, then the first
command was refused "position safety limit exceeded" and the joint dropped again. No Qt, no ROS, no CAN.
Joint names and limits are test fixtures.
"""

from can_control.hmi.live import TICK_S, LiveController
from can_control.hmi.model import DriverStatus, MotorView

HIP, THIGH, CALF = "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint"


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def motor(slot, name, p, member=True, requested=False):
    return MotorView(slot_index=slot, joint_name=name, motor_id=slot, enabled_in_config=member, state="ONLINE",
                     online=True, feedback_valid=True, feedback_stale=False, feedback_age=0.02,
                     requested_enable=requested, fault=False, error_code=0, error_text="", position=p,
                     min_position=-0.5, max_position=0.5, max_velocity=1.0, max_kp=20.0, max_kd=2.0, max_torque=3.0,
                     mapping_confirmed=member, calibrated=member, direction=1 if member else None,
                     zero_offset=0.0 if member else None)


class Rig:
    def __init__(self, auto=True, refuse=()):
        self.clock = Clock()
        self.enables, self.events, self.waiting = [], [], []
        self.auto, self.refuse = auto, set(refuse)
        self.defer, self.deferred = False, []        # defer: /motor/set_command replies wait in self.deferred
        self.p = {HIP: 0.0, THIGH: 0.1, CALF: -0.1}
        self.member = {HIP: True, THIGH: True, CALF: True}
        self.c = LiveController(self._enable, self._command, lambda stop, cb: cb(True, "ok") or True,
                                self.events.append, clock=self.clock)
        self.feed()

    def _enable(self, joint, on, cb):
        self.enables.append((joint, on))
        ok = not (on and joint in self.refuse)
        msg = "Enable requested" if ok else "motor is offline; fresh feedback is required"
        if self.auto:
            cb(ok, msg)
        else:
            self.waiting.append((cb, ok, msg))
        return True

    def _command(self, fields, cb):
        if self.defer:
            self.deferred.append((fields, cb))
            return True
        cb(True, "Command validated")
        return True

    def feed(self):
        status = DriverStatus(received=self.clock.t, stamp=0.0, backend="ROS", interface="can1", tx_policy="MOTION",
                              tx_authorized=True, operstate="up", bus_state="ERROR-ACTIVE", bitrate=1000000,
                              estop=False, scheduler=True, rx_rate=0.0, tx_rate=0.0, rx_total=0, tx_total=0)
        # the driver enables what the GUI holds (requested_enable mirrors the holds)
        status.motors = {j: motor(i + 1, j.removesuffix("_joint"), self.p[j], self.member[j], j in self.c.held)
                         for i, j in enumerate((HIP, THIGH, CALF))}
        self.c.observe(status)

    def ons(self):
        return [j for j, on in self.enables if on]

    def offs(self):
        return [j for j, on in self.enables if not on]


def live(r):
    assert r.c.enter_live("sync") is None
    return r


def test_one_hold_enables_the_whole_leg_hip_first():
    r = live(Rig())
    assert r.c.confirm_enable_leg(CALF) is None
    assert r.ons() == ["RR_hip", "RR_thigh", "RR_calf"]   # the joint that flops is held first
    assert r.c.held == (HIP, THIGH, CALF)


def test_leg_is_refused_before_any_enable_when_one_joint_is_outside_its_limits():
    r = Rig()
    r.p[CALF] = 0.6                                        # 5.7 deg past max_position: more than the 3 deg allowance
    r.feed()
    live(r)
    why = r.c.confirm_enable_leg(HIP)
    assert why is not None and "RR_calf" in why and "限位外" in why
    assert r.enables == []                                 # nothing sent: the leg does not half-enable


def test_single_enable_is_refused_before_the_enable_when_outside_the_limits():
    r = Rig()
    r.p[HIP] = -0.9
    r.feed()
    live(r)
    why = r.c.confirm_enable(HIP)
    assert why is not None and "限位外" in why
    assert r.enables == []


def test_range_reason_names_how_far_outside():
    r = Rig()
    r.p[HIP] = 0.5 + 0.0698                                # about 4 degrees: past the 3 deg allowance
    r.feed()
    assert "4.0°" in r.c.range_reason(HIP)
    r.p[HIP] = 0.2
    r.feed()
    assert r.c.range_reason(HIP) is None


def test_a_refused_enable_in_the_middle_ends_the_chain_and_zeroes_the_hip_without_a_disable():
    # operator 2026-10-14 decision 3: the hip already powered returns to URDF 0 and keeps holding; nothing is released
    r = live(Rig(refuse={"RR_thigh"}))
    r.c.confirm_enable_leg(HIP)
    assert r.ons() == ["RR_hip", "RR_thigh"]               # calf is never asked
    assert r.c.held == (HIP,) and r.c.joint(HIP).zeroing
    assert "RR_hip" not in r.offs()


def test_the_leg_skips_a_joint_that_already_holds():
    r = live(Rig())
    assert r.c.confirm_enable(THIGH) is None
    r.enables.clear()
    assert r.c.confirm_enable_leg(THIGH) is None
    assert r.ons() == ["RR_hip", "RR_calf"]
    assert set(r.c.held) == {HIP, THIGH, CALF}


def test_esc_during_the_chain_stops_the_remaining_enables():
    r = live(Rig(auto=False))
    r.c.confirm_enable_leg(HIP)
    assert r.ons() == ["RR_hip"]
    r.c.release_all()
    cb, ok, msg = r.waiting.pop(0)
    cb(ok, msg)                                            # the hip reply arrives after Esc
    assert r.ons() == ["RR_hip"]                           # thigh and calf are not requested
    assert r.c.held == ()


def test_the_leg_only_takes_commissioned_joints():
    r = Rig()
    r.member[THIGH] = False
    r.feed()
    live(r)
    assert r.c.confirm_enable_leg(CALF) is None
    assert r.ons() == ["RR_hip", "RR_calf"]


def test_the_chain_keeps_holding_after_ticks():
    r = live(Rig())
    r.c.confirm_enable_leg(HIP)
    for _ in range(5):
        r.clock.t += TICK_S
        r.feed()
        r.c.tick()
    assert r.c.held == (HIP, THIGH, CALF)


def test_a_transport_failure_of_the_first_joint_ends_the_chain():
    """Review 2026-10-06 🔴: a later unrelated Enable success must not resume the abandoned leg chain."""
    from can_control.hmi.live import TRANSPORT_FAILED
    r = live(Rig(auto=False))
    r.c.confirm_enable_leg(HIP)
    cb, _, _ = r.waiting.pop(0)
    cb(False, TRANSPORT_FAILED + "timeout")              # hip: no driver answer
    r.waiting.clear()
    r.auto = True
    assert r.c.confirm_enable(CALF) is None               # the operator enables one joint on purpose
    assert r.ons() == ["RR_hip", "RR_calf"]               # thigh is never asked
    assert r.c.held == (CALF,)


def test_a_joint_resting_on_its_stop_just_outside_the_limit_may_enable_and_starts_at_the_limit():
    """Operator 2026-10-06: the hanging calf rests on its hard stop (the calf's swept ends are its stops), past the inset
    limit. Up to 3 deg outside, Enable is allowed and the first command is the nearest limit (a move of < 3 deg at the
    soft gain); further outside it is refused as before."""
    r = Rig()
    r.p[CALF] = 0.5 + 0.0349                               # 2 deg past max_position
    r.feed()
    live(r)
    assert r.c.range_reason(CALF) is None
    assert r.c.confirm_enable_leg(HIP) is None
    assert r.c.held == (HIP, THIGH, CALF)
    h = r.c.joint(CALF)
    assert abs(h.p_cmd - 0.5) < 1e-5 and abs(h.goal - 0.5) < 1e-5   # starts at the limit, not at the stop
    assert any("限位外" in e.get("message", "") for e in r.events if e.get("joint") == "RR_calf")


def test_below_the_lower_limit_starts_at_the_lower_limit():
    r = Rig()
    r.p[HIP] = -0.5 - 0.0175                               # 1 deg below min_position
    r.feed()
    live(r)
    assert r.c.confirm_enable(HIP) is None
    assert abs(r.c.joint(HIP).p_cmd + 0.5) < 1e-5


def test_a_joint_moved_far_outside_during_the_enable_reply_is_released_not_pulled_back():
    """Review 2026-10-06 🔴: the 3 deg allowance is checked again when the Enable reply arrives."""
    r = live(Rig(auto=False))
    assert r.c.confirm_enable(HIP) is None
    r.p[HIP] = 0.8                                         # pushed by hand while the reply was on its way
    r.feed()
    cb, ok, msg = r.waiting.pop(0)
    cb(ok, msg)
    assert r.c.held == ()
    assert "RR_hip" in r.offs()


def test_nan_position_is_refused():
    r = Rig()
    r.p[HIP] = float("nan")
    r.feed()
    assert r.c.range_reason(HIP) is not None


def test_link_loss_during_the_chain_cancels_only_the_pending_enable_and_keeps_the_powered_joints():
    # audit 2026-10-14 D: the Enable reply timeout happens while the status is stale: no release of the powered hip
    r = live(Rig(auto=False))
    r.c.confirm_enable_leg(HIP)
    cb, ok, msg = r.waiting.pop(0)
    cb(ok, msg)                                          # hip held; thigh Enable requested, no reply
    assert r.c.held == (HIP,) and r.ons() == ["RR_hip", "RR_thigh"]
    r.clock.t += 2.5                                     # > 2 s, and no feed: /motor_status is stale
    r.c.tick()
    assert r.c.pending is None and r.c.link_lost
    assert r.c.held == (HIP,) and r.c.live
    assert ("RR_thigh", False) in r.enables and ("RR_hip", False) not in r.enables
    r.feed()                                             # link back: the chain must not resume
    r.c.tick()
    assert r.ons() == ["RR_hip", "RR_thigh"] and r.c.held == (HIP,)


def test_enable_reply_timeout_with_fresh_status_during_the_chain_cancels_only_the_pending_thigh():
    # decision 3: the timed-out thigh is cancelled; the hip it already powered returns to URDF 0 and keeps holding
    r = live(Rig(auto=False))
    r.c.confirm_enable_leg(HIP)
    cb, ok, msg = r.waiting.pop(0)
    cb(ok, msg)
    for _ in range(41):                                  # > 2 s with fresh status
        r.clock.t += TICK_S
        r.feed()
        r.c.tick()
    assert r.c.held == (HIP,) and r.c.joint(HIP).zeroing
    assert ("RR_thigh", False) in r.enables and ("RR_hip", False) not in r.enables


def test_a_refused_enable_in_the_chain_zeroes_every_holding_joint_and_disables_none_of_them():
    # audit 2026-10-14 E (kept: the chain ends at THIGH) + operator 2026-10-14 decision 3: CALF and the powered HIP both
    # return to URDF 0 and keep holding; a refusal releases nothing
    r = live(Rig(refuse={"RR_thigh"}))                    # the Rig matches slot names
    assert r.c.confirm_enable(CALF) is None
    r.enables.clear()
    assert r.c.confirm_enable_leg(HIP) is None
    assert r.ons() == ["RR_hip", "RR_thigh"]
    assert set(r.c.held) == {CALF, HIP}
    assert r.c.joint(CALF).zeroing and r.c.joint(HIP).zeroing
    assert "RR_hip" not in r.offs() and "RR_calf" not in r.offs()


def test_release_one_joint_during_the_chain_ends_it_and_cancels_the_pending_enable():
    # audit 2026-10-14 F: 「放這顆」 on the hip while the thigh Enable is pending
    r = live(Rig(auto=False))
    r.c.confirm_enable_leg(HIP)
    cb, ok, msg = r.waiting.pop(0)
    cb(ok, msg)                                          # thigh Enable pending
    assert r.c.release_joint(HIP) is None
    assert r.c.pending is None and ("RR_thigh", False) in r.enables
    tcb, tok, tmsg = r.waiting.pop(0)                    # the thigh Enable reply arrives late
    tcb(tok, tmsg)
    assert r.c.held == () and "RR_calf" not in r.ons()


def test_link_loss_then_the_pending_thigh_succeeds_cancels_only_the_thigh():
    # Review 2026-10-14 A: a reply during the link loss must not release the hip that is already powered
    r = live(Rig(auto=False))
    r.c.confirm_enable_leg(HIP)
    cb, ok, msg = r.waiting.pop(0)
    cb(ok, msg)                                          # hip held; thigh Enable requested, no reply yet
    r.clock.t += 1.0                                     # /motor_status stale (> 0.5 s), no feed
    assert not r.c.status_fresh() and r.c.held == (HIP,)
    tcb, tok, tmsg = r.waiting.pop(0)
    tcb(tok, tmsg)                                       # thigh success arrives during the link loss
    assert r.c.held == (HIP,) and r.c.pending is None
    assert ("RR_thigh", False) in r.enables and ("RR_hip", False) not in r.enables
    r.feed()                                             # link back: the calf is never requested, the hip keeps holding
    r.c.tick()
    assert r.ons() == ["RR_hip", "RR_thigh"] and r.c.held == (HIP,)


def test_link_loss_then_the_pending_thigh_is_refused_sends_no_disable_for_it():
    # reviewer 2026-10-14 item 2: a driver refusal ends the chain; the refused motor stays disabled, so no Disable
    r = live(Rig(auto=False, refuse={"RR_thigh"}))
    r.c.confirm_enable_leg(HIP)
    cb, ok, msg = r.waiting.pop(0)
    cb(ok, msg)                                          # hip held
    r.clock.t += 1.0                                     # /motor_status stale
    tcb, tok, tmsg = r.waiting.pop(0)                    # the driver refuses the thigh
    assert tok is False
    tcb(tok, tmsg)
    assert r.c.held == (HIP,) and r.c.pending is None
    assert ("RR_thigh", False) not in r.enables and ("RR_hip", False) not in r.enables
    assert "RR_calf" not in r.ons()


def test_link_loss_cancels_the_pending_thigh_at_the_transition_and_a_late_success_is_revoked():
    # reviewer 2026-10-14 item 1: cancelled at the link-loss transition, not when its reply comes; no calf after reconnect
    r = live(Rig(auto=False))
    r.c.confirm_enable_leg(HIP)
    cb, ok, msg = r.waiting.pop(0)
    cb(ok, msg)                                          # hip held; thigh Enable requested
    r.clock.t += 1.0                                     # /motor_status stale
    r.c.tick()                                           # the transition cancels the unanswered thigh Enable
    assert r.c.pending is None and r.c.held == (HIP,)
    assert ("RR_thigh", False) in r.enables
    r.feed()                                             # link back
    r.c.tick()
    tcb, tok, tmsg = r.waiting.pop(0)                    # the thigh's Enable reply arrives after the reconnect
    tcb(tok, tmsg)
    assert r.ons() == ["RR_hip", "RR_thigh"]             # the calf is never requested
    assert r.c.held == (HIP,)
    assert r.enables.count(("RR_thigh", False)) == 2     # the late success is revoked by a second Disable


def test_link_loss_hold_failure_stops_only_that_joint_and_it_returns_to_zero_when_the_link_is_back():
    # reviewer 2026-10-14 item 3: a /motor/set_command failure while the status is stale releases nothing; decision 4
    # (operator 2026-10-14): when the link is back the joints return to URDF 0 by themselves, the refused one included
    r = live(Rig())
    assert r.c.confirm_enable_leg(HIP) is None and r.c.held == (HIP, THIGH, CALF)
    r.defer = True
    r.clock.t += TICK_S
    r.feed()
    r.c.tick()                                           # the 20 Hz hold sends the held commands; replies are deferred
    calf_cb = next(cb for f, cb in r.deferred if f["joint_name"] == "RR_calf")
    r.clock.t += 1.0                                     # /motor_status stale
    r.c.tick()
    calf_cb(False, "position safety limit exceeded")     # the calf's command is refused during the link loss
    assert r.c.held == (HIP, THIGH, CALF)                # nothing released
    assert r.enables == [("RR_hip", True), ("RR_thigh", True), ("RR_calf", True)]   # no Disable at all
    assert r.c.joint(CALF).paused and not r.c.joint(HIP).paused
    n = len(r.deferred)
    r.feed()                                             # link back: the return to URDF 0 starts by itself
    r.clock.t += TICK_S
    r.c.tick()
    assert any(f["joint_name"] == "RR_calf" for f, _ in r.deferred[n:])
    assert r.c.joint(CALF).zeroing and not r.c.joint(CALF).paused
