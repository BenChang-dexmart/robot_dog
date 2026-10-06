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


def motor(slot, name, p, member=True):
    return MotorView(slot_index=slot, joint_name=name, motor_id=slot, enabled_in_config=member, state="ONLINE",
                     online=True, feedback_valid=True, feedback_stale=False, feedback_age=0.02,
                     requested_enable=False, fault=False, error_code=0, error_text="", position=p,
                     min_position=-0.5, max_position=0.5, max_velocity=1.0, max_kp=20.0, max_kd=2.0, max_torque=3.0,
                     mapping_confirmed=member, calibrated=member, direction=1 if member else None,
                     zero_offset=0.0 if member else None)


class Rig:
    def __init__(self, auto=True, refuse=()):
        self.clock = Clock()
        self.enables, self.events, self.waiting = [], [], []
        self.auto, self.refuse = auto, set(refuse)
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
        cb(True, "Command validated")
        return True

    def feed(self):
        status = DriverStatus(received=self.clock.t, stamp=0.0, backend="ROS", interface="can1", tx_policy="MOTION",
                              tx_authorized=True, operstate="up", bus_state="ERROR-ACTIVE", bitrate=1000000,
                              estop=False, scheduler=True, rx_rate=0.0, tx_rate=0.0, rx_total=0, tx_total=0)
        status.motors = {j: motor(i + 1, j.removesuffix("_joint"), self.p[j], self.member[j])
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
    r.p[CALF] = 0.53                                       # 1.7 deg past max_position, like the bench calf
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
    r.p[HIP] = 0.5 + 0.0349                                # about 2 degrees
    r.feed()
    assert "2.0°" in r.c.range_reason(HIP)
    r.p[HIP] = 0.2
    r.feed()
    assert r.c.range_reason(HIP) is None


def test_a_refused_enable_in_the_middle_releases_the_whole_leg():
    r = live(Rig(refuse={"RR_thigh"}))
    r.c.confirm_enable_leg(HIP)
    assert r.ons() == ["RR_hip", "RR_thigh"]               # calf is never asked
    assert r.c.held == ()
    assert "RR_hip" in r.offs()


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
