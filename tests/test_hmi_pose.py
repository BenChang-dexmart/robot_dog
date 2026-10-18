"""Offline tests of HMI pose mode (can_control/hmi/pose.py, poses.py). No Qt, no ROS, no CAN. MOCK values only."""

import json
import math

import pytest

from can_control.hmi.live import FOLLOW_MAX_RAD_S, POSITION, TICK_S, TRANSPORT_FAILED, LiveController
from can_control.hmi.model import DriverStatus, MotorView
from can_control.hmi.pose import GATE_REASON, MOTION_POLICY, NO_TX_REASON, PoseController, to_p, to_q, why_not_member
from can_control.hmi.poses import PoseError, list_poses, load_pose, save_pose

# MOCK slots: two members with different speeds and directions, three preview-only joints
SLOTS = {
    "FR_calf_joint": dict(slot=6, mid=6, enabled=True, limits=(-1.02, 0.29, 1.0), cal=(1, -0.40), p=-0.40),
    "RR_hip_joint": dict(slot=1, mid=1, enabled=True, limits=(-0.5, 0.6, 0.1), cal=(-1, 0.10), p=0.10),
    "FR_hip_joint": dict(slot=4, mid=4, enabled=False, limits=(-1.0, 1.0, 1.0), cal=(1, 0.0), p=0.0),
    "RL_hip_joint": dict(slot=7, mid=7, enabled=True, limits=(-1.0, 1.0, 1.0), cal=None, p=0.0),
    "FR_thigh_joint": dict(slot=5, mid=None, enabled=False, limits=None, cal=None, p=None),
}
MEMBERS = ["FR_calf_joint", "RR_hip_joint"]
MAX_STEP = math.radians(10.0)   # driver max_position_step_rad


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def motor(name, d, p, fresh=True):
    mv = MotorView(slot_index=d["slot"], joint_name=name.removesuffix("_joint"), motor_id=d["mid"],
                   enabled_in_config=d["enabled"], state="MOCK", online=fresh and p is not None,
                   feedback_valid=fresh and p is not None, feedback_stale=False, feedback_age=0.02,
                   requested_enable=False, fault=False, error_code=0, error_text="",
                   position=p if fresh else None, max_kp=20.0, max_kd=2.0, max_torque=3.0,
                   mapping_confirmed=d.get("mapped", d["enabled"]))
    if d["limits"]:
        mv.min_position, mv.max_position, mv.max_velocity = d["limits"]
    if d["cal"]:
        mv.direction, mv.zero_offset = d["cal"]
        mv.calibrated = True
        mv.frame_active = bool(d.get("frame"))   # driver already reports joint q: nothing converts again
    return mv


class Rig:
    def __init__(self, label="MOCK", auto=True, enable_ok=True, reject=None, allow_ros=False):
        self.clock = Clock()
        self.tx_ok = label == "ROS"                 # a MOCK status says tx_authorized False (SimSource)
        self.policy = MOTION_POLICY if label == "ROS" else "RX_ONLY"
        self.enables, self.commands, self.estops, self.events, self.waiting = [], [], [], [], []
        self.auto, self.enable_ok, self.reject = auto, enable_ok, reject
        self.service_up, self.track_requested, self.requested = True, False, set()   # requested: slot names
        self.measured = {j: d["p"] for j, d in SLOTS.items()}
        self.lost: set[str] = set()
        self.accepted: dict[str, float] = {}   # the driver's last accepted target per joint (step check)
        self.refused: list[dict] = []          # commands the driver refused for a step over max_position_step_rad
        self.link_up = True                    # False: commands and replies are lost (a link stall)
        self.single = LiveController(self._enable, self._command, self._estop, self.events.append, clock=self.clock)
        self.c = PoseController(self._enable, self._command, self._estop, self.events.append, source_label=label,
                                single=self.single, allow_ros=allow_ros, clock=self.clock)
        self.feed()

    def _reply(self, cb, ok, msg):
        (cb(ok, msg) if self.auto else self.waiting.append((cb, ok, msg)))

    def _enable(self, joint, on, cb):
        self.enables.append((joint, on))
        if not self.service_up:
            return False
        ok = self.enable_ok or not on
        if ok:
            (self.requested.add if on else self.requested.discard)(joint)
        self._reply(cb, ok, "Enable requested" if ok else "motor slot is disabled in config")
        return True

    def _command(self, fields, cb):
        self.commands.append(fields)
        if not self.link_up:                        # link stall: the driver never gets it, no reply comes back
            return True
        joint, pos = fields["joint_name"], fields["position"]
        last = self.accepted.get(joint)
        step_bad = last is not None and abs(pos - last) > MAX_STEP   # the driver checks at receipt, reply or not
        if step_bad:
            self.refused.append(fields)
        bad = joint == self.reject or step_bad
        if not bad:
            self.accepted[joint] = pos
        msg = ("position step exceeds max_position_step_rad" if step_bad else
               "position safety limit exceeded" if bad else "Command validated")
        self._reply(cb, not bad, msg)
        return True

    def _estop(self, stop, cb):
        self.estops.append(stop)
        cb(True, "Mock software E-stop latched")
        return True

    def feed(self, estop=False):
        s = DriverStatus(received=self.clock.t, stamp=0.0, backend="MOCK", interface="", tx_policy=self.policy,
                         tx_authorized=self.tx_ok, operstate="MOCK", bus_state="MOCK", bitrate=None, estop=estop,
                         scheduler=True, rx_rate=0.0, tx_rate=0.0, rx_total=0, tx_total=0)
        s.motors = {j: motor(j, d, self.measured[j], j not in self.lost) for j, d in SLOTS.items()}
        if self.track_requested:   # the driver's requested_enable follows the Enable/Disable that got through
            for j, mv in s.motors.items():
                mv.requested_enable = j.removesuffix("_joint") in self.requested
        self.c.observe(s)
        self.single.observe(s)

    def step(self, n=1, follow=True):
        for _ in range(n):
            self.clock.t += TICK_S
            if follow:   # the simulated motors sit exactly on the last command
                self.measured.update(self.c.p_cmd)
            self.feed()
            self.c.tick()

    def hold_all(self):
        assert self.c.enter() is None
        assert self.c.confirm_enable() is None
        assert set(self.c.held) == set(MEMBERS)
        return self

    def sent(self, joint):
        return [f for f in self.commands if f["joint_name"] == joint.removesuffix("_joint")]


def targets(fr_calf_deg=20.0, rr_hip_deg=-10.0):
    t = {j: 0.0 for j in SLOTS}
    t["FR_calf_joint"], t["RR_hip_joint"] = math.radians(fr_calf_deg), math.radians(rr_hip_deg)
    return t


# ---- membership -------------------------------------------------------------------------------------------
def test_membership_reasons_in_fixed_order():
    r = Rig()
    reasons = {j: why_not_member(r.c.mv(j)) for j in SLOTS}
    assert reasons == {"FR_calf_joint": None, "RR_hip_joint": None, "FR_hip_joint": "config 未啟用",
                       "RL_hip_joint": "未標定", "FR_thigh_joint": "無馬達"}
    assert why_not_member(None) == "無 slot"
    assert r.c.candidates() == sorted(MEMBERS)


def test_ros_status_without_calibration_has_no_member():
    """A slot without an active driver frame (no direction/zero_offset) is preview only."""
    d = dict(SLOTS["FR_calf_joint"], cal=None)
    assert why_not_member(motor("FR_calf_joint", d, -0.4)) == "未標定"


# ---- nothing is sent without the explicit triggers --------------------------------------------------------
def test_preview_and_load_never_send(tmp_path):
    r = Rig()
    assert r.c.enter() is None
    urdf = tmp_path / "m.urdf"
    urdf.write_text("<robot/>")
    path = save_pose("站立", targets(), urdf, source="MOCK", directory=tmp_path)
    load_pose(path, urdf, {j: (-1.0, 1.0) for j in SLOTS})
    r.step(40)
    assert r.enables == [] and r.commands == [] and r.estops == []


def test_non_members_are_never_sent():
    r = Rig().hold_all()
    assert sorted(j for j, on in r.enables if on) == ["FR_calf", "RR_hip"]
    assert r.c.send_pose(targets()) is None
    r.step(200)
    assert {f["joint_name"] for f in r.commands} == {"FR_calf", "RR_hip"}


# ---- the synchronized ramp --------------------------------------------------------------------------------
def test_first_command_is_the_current_position():
    r = Rig()
    r.measured["FR_calf_joint"] = -0.123
    r.feed()
    r.hold_all()
    assert r.sent("FR_calf_joint")[0]["position"] == -0.123 and r.sent("FR_calf_joint")[0]["velocity"] == 0.0
    assert r.sent("RR_hip_joint")[0]["position"] == 0.10
    f = r.sent("FR_calf_joint")[0]
    assert (f["mode"], f["kp"], f["kd"], f["torque_ff"]) == (POSITION, 2.9, 1.0, 0.0)


def test_first_command_outside_the_limits_starts_at_the_nearest_limit():
    """The hanging calf rests on its stop, past the inset limit: the first target is the limit (driver accepts it)."""

    r = Rig()
    lo = SLOTS["FR_calf_joint"]["limits"][0]
    r.measured["FR_calf_joint"] = lo - 0.02
    r.feed()
    r.hold_all()
    first = r.sent("FR_calf_joint")[0]["position"]
    assert lo < first < lo + 1e-5


def test_confirm_refused_when_a_member_is_far_outside_the_limits():
    """More than OUTSIDE_OK_RAD outside: clamping would be a jump (review 2026-10-08), so nothing is enabled."""

    r = Rig()
    r.measured["FR_calf_joint"] = SLOTS["FR_calf_joint"]["limits"][0] - 0.2
    r.feed()
    assert r.c.enter() is None
    assert "限位外" in (r.c.confirm_enable() or "")
    assert r.commands == [] and not any(on for _, on in r.enables)


@pytest.mark.parametrize("degs", [(20.0, -10.0), (35.0, -3.0)])   # either joint can be the slowest one
def test_synchronized_ramp_equal_arrival_and_speed_caps(degs):
    r = Rig().hold_all()
    goals = {j: to_p(r.c.mv(j), q) for j, q in targets(*degs).items() if j in MEMBERS}
    assert r.c.send_pose(targets(*degs)) is None
    vmax = {"FR_calf_joint": FOLLOW_MAX_RAD_S, "RR_hip_joint": 0.1}          # min(15 deg/s, max_velocity)
    expect = max(abs(goals[j] - SLOTS[j]["p"]) / vmax[j] for j in MEMBERS)
    assert r.c.duration == pytest.approx(expect)
    last = {j: SLOTS[j]["p"] for j in MEMBERS}
    arrived = {}
    for n in range(1, 400):
        r.step()
        for j in MEMBERS:
            p = r.c.p_cmd[j]
            assert abs(p - last[j]) <= vmax[j] * TICK_S + 1e-12               # per-joint speed cap per tick
            assert abs(r.c.velocity[j]) <= vmax[j]                           # exact: the driver checks >
            last[j] = p
            if j not in arrived and p == goals[j]:
                arrived[j] = n
        if len(arrived) == len(MEMBERS):
            break
    assert arrived["FR_calf_joint"] == arrived["RR_hip_joint"]                # all arrive on the same tick
    assert arrived["FR_calf_joint"] == math.ceil(expect / TICK_S)
    r.step(5)
    assert all(r.sent(j)[-1]["position"] == goals[j] and r.sent(j)[-1]["velocity"] == 0.0 for j in MEMBERS)


def test_stalled_tick_never_jumps():
    """Progress is counted per tick: a long gap between ticks (Qt busy) does not make a bigger step."""
    r = Rig().hold_all()
    r.c.send_pose(targets())
    r.step()
    before = dict(r.c.p_cmd)
    r.clock.t += 0.3                      # stalled, but status stays fresh (fed below)
    r.step()
    assert abs(r.c.p_cmd["RR_hip_joint"] - before["RR_hip_joint"]) <= 0.1 * TICK_S + 1e-12


def test_goal_is_clamped_to_the_driver_raw_limits():
    r = Rig().hold_all()
    assert r.c.send_pose(targets(fr_calf_deg=80.0)) is None                    # -0.40 + 1.396 > 0.29
    assert r.c.goal["FR_calf_joint"] == pytest.approx(0.29 - 1e-6) and r.c.at_edge == {"FR_calf_joint"}


def test_send_needs_every_member_holding():
    r = Rig(auto=False)
    r.c.enter()
    r.c.confirm_enable()
    assert r.c.send_pose(targets()) == "等待 driver 回覆 Enable"
    assert r.commands == []


# ---- Esc / F12 / stops ------------------------------------------------------------------------------------
def test_esc_returns_every_member_to_urdf_zero_at_most_10_deg_s_and_keeps_holding():
    # operator 2026-10-14 decision 1 (pose): Esc ramps the members to q = 0, synchronized, each <= 10 deg/s (and its
    # max_velocity), then holds there; no Disable
    r = Rig().hold_all()
    assert r.c.send_pose(targets()) is None
    r.step(10, follow=False)              # the measured position lags far behind the command
    assert r.c.stop() is True
    assert r.c.active and r.c.zeroing and set(r.c.held) == set(MEMBERS)
    zero = {j: to_p(r.c.mv(j), 0.0) for j in MEMBERS}
    assert all(r.c.goal[j] == pytest.approx(zero[j]) for j in MEMBERS)
    n = len(r.commands)
    r.step(200)                           # the simulated motors follow the command; 10 s
    cap = {"FR_calf": min(math.radians(10.0), 1.0), "RR_hip": min(math.radians(10.0), 0.1)}
    assert all(abs(f["velocity"]) <= cap[f["joint_name"]] + 1e-9 for f in r.commands[n:])
    for j in MEMBERS:
        assert r.sent(j)[-1]["position"] == pytest.approx(zero[j]) and r.sent(j)[-1]["velocity"] == 0.0
    assert not any(on is False for _, on in r.enables) and r.c.active and r.c.stopped


def test_f12_estop_then_disable_every_joint():
    r = Rig().hold_all()
    r.c.estop()
    assert r.estops == [True]
    assert sorted(j for j, on in r.enables if on is False) == ["FR_calf", "RR_hip"]
    n = len(r.commands)
    r.step(10)
    assert len(r.commands) == n and not r.c.active


def test_stale_status_while_holding_sends_nothing_and_the_restored_link_returns_to_zero():
    """Link loss (operator 2026-10-13, as live mode): no Disable, no targets. The ramp freezes at the last command during
    the loss; when the link is back the members return to URDF 0 by themselves (operator 2026-10-14, decision 4)."""
    r = Rig().hold_all()
    assert r.c.send_pose(targets()) is None
    r.step(3)
    assert r.c.s < 1.0                                   # the ramp is under way
    n_enable, n_cmd = len(r.enables), len(r.commands)
    r.clock.t += 0.6
    r.c.tick()
    frozen = dict(r.c.p_cmd)
    r.c.tick()
    assert r.c.active and r.c.link_lost
    assert len(r.enables) == n_enable and len(r.commands) == n_cmd and r.c.s == 1.0 and r.c.p_cmd == frozen
    assert [e["event"] for e in r.events].count("link_lost") == 1
    r.feed()
    r.step(5)
    assert r.c.active and not r.c.link_lost and r.c.zeroing and len(r.commands) > n_cmd
    zero = {j: to_p(r.c.mv(j), 0.0) for j in MEMBERS}
    for f in r.commands[n_cmd:]:                         # every command moves towards zero, never away from it
        j = next(k for k in frozen if k.removesuffix("_joint") == f["joint_name"])
        assert abs(f["position"] - zero[j]) <= abs(frozen[j] - zero[j]) + 1e-9
    assert not any(on is False for _, on in r.enables)


def test_stalled_replies_do_not_let_the_ramp_run_ahead():
    """Commands and replies stop, the status goes stale, both come back: the ramp waits for the reply (as live mode),
    so the first command after the stall is not a step over max_position_step_rad from the last accepted one (the
    driver would refuse it and release every joint)."""
    r = Rig().hold_all()
    assert r.c.send_pose(targets(fr_calf_deg=40, rr_hip_deg=-30)) is None
    r.step(2)
    r.link_up = False                               # the link stalls; the status stays fresh for 2 s
    r.step(40)
    assert r.c.active and not r.c.link_lost
    r.clock.t += 0.6
    r.c.tick()                                      # now the status is stale as well
    assert r.c.link_lost
    r.feed()
    r.link_up = True
    r.step(5)
    assert r.refused == []
    assert r.c.active and not r.c.link_lost and r.c.rejected == {} and r.c.last_release == ""
    assert sorted(r.c.held) == sorted(MEMBERS)
    assert not any(on is False for _, on in r.enables)


def test_release_is_resent_until_the_driver_confirms_requested_enable_false():
    r = Rig().hold_all()
    r.track_requested = True
    r.feed()
    r.service_up = False                      # the Disable service is not there: nothing gets out
    r.c.release_all("結束")
    before = len(r.enables)
    for _ in range(3):
        r.clock.t += 0.5
        r.feed()
        r.c.tick()
    assert [e for e in r.enables[before:] if e == ("FR_calf", False)] == [("FR_calf", False)] * 3
    assert [e for e in r.enables[before:] if e == ("RR_hip", False)] == [("RR_hip", False)] * 3
    r.service_up = True                       # the next re-send gets through; the status confirms it
    for _ in range(2):
        r.clock.t += 0.5
        r.feed()
        r.c.tick()
    settled = len(r.enables)
    r.clock.t += 0.5
    r.feed()
    r.c.tick()
    assert len(r.enables) == settled and not r.c._release_pending


def test_feedback_loss_on_one_member_holds_every_member_in_place_and_sends_no_disable():
    # operator 2026-10-14 decision 5 (pose): nothing is released; the members stop where they are
    r = Rig().hold_all()
    assert r.c.send_pose(targets()) is None
    r.step(3)
    before = dict(r.c.p_cmd)
    r.lost.add("RR_hip_joint")
    r.step(10)
    assert r.c.p_cmd == before and set(r.c.held) == set(MEMBERS)
    assert not any(on is False for _, on in r.enables)
    assert "feedback_lost" in [e["event"] for e in r.events]


def test_rejection_releases_all_with_disable_and_keeps_the_text():
    r = Rig(reject="RR_hip")
    r.c.enter()
    r.c.confirm_enable()
    assert not r.c.active                                                    # first hold command was refused
    assert sorted(j for j, on in r.enables if on is False) == ["FR_calf", "RR_hip"]
    assert r.c.rejected["RR_hip_joint"] == "position safety limit exceeded"
    assert any(e["event"] == "reply" and e.get("origin") == "driver" and
               e.get("message") == "position safety limit exceeded" for e in r.events)


def test_no_enable_is_sent_after_an_earlier_reply_released_everything():
    r = Rig(reject="FR_calf")             # FR_calf sorts first: its first hold command is refused synchronously
    r.c.enter()
    r.c.confirm_enable()
    assert ("FR_calf", True) in r.enables and ("RR_hip", True) not in r.enables
    assert not r.c.active and ("FR_calf", False) in r.enables


def test_enable_refusal_zeroes_the_others_and_disables_neither_the_refused_one():
    r = Rig(auto=False)
    r.c.enter()
    r.c.confirm_enable()
    (cb1, _, _), (cb2, _, _) = r.waiting
    r.waiting.clear()
    cb1(True, "Enable requested")                                            # FR_calf holds
    cb2(False, "motor slot is disabled in config")                           # RR_hip refused by the driver
    # operator 2026-10-14 decision 3 (pose): the refused member is cancelled (a driver refusal: no Disable); the member
    # already holding returns to URDF 0
    assert r.c.active and r.c.held == ("FR_calf_joint",) and r.c.zeroing
    assert not any(on is False for _, on in r.enables)


def test_enable_transport_failure_disables_that_joint_too():
    r = Rig(auto=False)
    r.c.enter()
    r.c.confirm_enable()
    for cb, _, _ in r.waiting:
        cb(False, TRANSPORT_FAILED + "timeout")
    assert {("FR_calf", False), ("RR_hip", False)} <= set(r.enables)


def test_enable_timeout_cancels_the_round_and_a_late_success_is_undone():
    r = Rig(auto=False)
    r.c.enter()
    r.c.confirm_enable()
    for _ in range(45):                    # > 2 s without a reply
        r.clock.t += TICK_S
        r.feed()
        r.c.tick()
    assert {("FR_calf", False), ("RR_hip", False)} <= set(r.enables) and r.c.held == ()
    n = r.enables.count(("FR_calf", False))
    r.waiting[0][0](True, "Enable requested")                                # late success: Disable again
    assert r.enables.count(("FR_calf", False)) == n + 1 and r.c.held == ()


# ---- mutual exclusion, hardware gate -----------------------------------------------------------------------
def test_mutual_exclusion_with_single_mode():
    r = Rig()
    assert r.single.enter_live("sync") is None
    assert r.c.enter() == "單顆即時模式中：先按住 1 秒「放掉力矩」（Esc 只回零點）"
    r.single.release_all()
    assert r.c.enter() is None
    assert r.single.enter_live("sync") == "姿勢模式中：先結束姿勢模式"
    assert r.single.confirm_enable("FR_calf_joint") is not None and r.enables == []
    r.c.release_all("結束")
    assert r.single.enter_live("sync") is None


@pytest.mark.parametrize("label", ["ROS", "NONE"])
def test_pose_mode_unavailable_with_a_non_mock_source(label):
    r = Rig(label=label)
    assert r.c.enter() == GATE_REASON and not r.c.active
    r.c.active = True                     # even if the GUI were bypassed, every send path checks the source
    assert r.c.confirm_enable() == GATE_REASON
    assert r.c.send_pose(targets()) == GATE_REASON
    r.step(10)
    assert r.enables == [] and r.commands == []


# ---- pose files --------------------------------------------------------------------------------------------
@pytest.fixture
def urdf(tmp_path):
    p = tmp_path / "robot.urdf"
    p.write_text("<robot name='x'/>")
    return p


RANGES = {"FR_calf_joint": (-1.0, 1.0), "RR_hip_joint": (-0.5, 0.5), "FL_hip_joint": (-1.0, 1.0)}


def test_pose_json_round_trip(tmp_path, urdf):
    angles = {"FR_calf_joint": 0.25, "RR_hip_joint": -0.1, "FL_hip_joint": 0.0}
    cal = {"FR_calf_joint": {"direction": 1, "zero_offset": -0.4}}
    path = save_pose(" 站立 ", angles, urdf, source="MOCK", calibration=cal, directory=tmp_path / "poses")
    assert path.name == "站立.json" and list_poses(tmp_path / "poses") == [path]
    data = json.loads(path.read_text(encoding="utf-8"))
    assert data["name"] == "站立" and data["source"] == "MOCK" and data["calibration"] == cal
    assert data["urdf"]["sha256"] and "PROVISIONAL" in data["note"] and data["created"]
    pose = load_pose(path, urdf, RANGES)
    assert pose.angles == angles and pose.urdf_matches and not (pose.unknown or pose.missing or pose.clamped)


def test_pose_with_a_different_urdf_is_flagged(tmp_path, urdf):
    path = save_pose("趴下", {"FR_calf_joint": 0.1}, urdf, source="MOCK", directory=tmp_path)
    urdf.write_text("<robot name='y'/>")
    pose = load_pose(path, urdf, RANGES)
    assert pose.urdf_matches is False and pose.angles == {"FR_calf_joint": 0.1}


def test_pose_file_checks(tmp_path, urdf):
    save_pose("a", {"FR_calf_joint": 0.1}, urdf, source="MOCK", directory=tmp_path)
    with pytest.raises(PoseError, match="同名"):
        save_pose("a", {"FR_calf_joint": 0.2}, urdf, source="MOCK", directory=tmp_path)   # never overwritten
    assert json.loads((tmp_path / "a.json").read_text())["joints_rad"]["FR_calf_joint"] == 0.1
    for bad in ("", "  ", "../x", "a/b", ".hidden"):
        with pytest.raises(PoseError):
            save_pose(bad, {}, urdf, source="MOCK", directory=tmp_path)
    with pytest.raises(PoseError):
        save_pose("nan", {"FR_calf_joint": math.nan}, urdf, source="MOCK", directory=tmp_path)
    p = save_pose("odd", {"FR_calf_joint": 3.0, "Joint 11": 0.2}, urdf, source="MOCK", directory=tmp_path)
    pose = load_pose(p, urdf, RANGES)
    assert pose.angles == {"FR_calf_joint": 1.0} and pose.clamped == ["FR_calf_joint"]
    assert pose.unknown == ["Joint 11"] and pose.missing == ["FL_hip_joint", "RR_hip_joint"]
    raw = json.loads(p.read_text())
    raw["joints_rad"]["FR_calf_joint"] = "inf"
    p.write_text(json.dumps(raw))
    with pytest.raises(PoseError, match="非有限"):
        load_pose(p, urdf, RANGES)
    (tmp_path / "broken.json").write_text("{")
    with pytest.raises(PoseError, match="讀不到"):
        load_pose(tmp_path / "broken.json", urdf, RANGES)


# ---- reviewer round 1 (2026-10-03) ------------------------------------------------------------------------
def test_unconfirmed_mapping_is_preview_only():
    d = dict(SLOTS["FR_calf_joint"], mapped=False)
    assert why_not_member(motor("FR_calf_joint", d, -0.4)) == "對應未確認"


def test_send_refused_when_a_member_lost_its_calibration():
    r = Rig().hold_all()
    SLOTS_SAVED = SLOTS["RR_hip_joint"]
    try:
        SLOTS["RR_hip_joint"] = dict(SLOTS_SAVED, cal=None)    # calibration gone after the confirm
        r.feed()
        before = len(r.commands)
        reason = r.c.send_pose(targets())
        assert reason is not None and "不再符合參與條件" in reason and "未標定" in reason
        assert len(r.commands) == before and r.c.s == 1.0       # nothing new staged
    finally:
        SLOTS["RR_hip_joint"] = SLOTS_SAVED


def test_tick_releases_all_when_a_held_member_stops_qualifying():
    r = Rig().hold_all()
    assert r.c.send_pose(targets()) is None
    r.step(2)
    SLOTS_SAVED = SLOTS["FR_calf_joint"]
    try:
        SLOTS["FR_calf_joint"] = dict(SLOTS_SAVED, limits=None)   # limits removed mid-move
        r.step(1)
        assert not r.c.active and not r.c.held
        assert ("FR_calf", False) in r.enables and ("RR_hip", False) in r.enables
        assert "不再符合參與條件" in r.c.last_release
    finally:
        SLOTS["FR_calf_joint"] = SLOTS_SAVED


def test_ros_stays_gated_without_the_operator_flag():
    r = Rig(label="ROS")
    assert r.c.enter() == GATE_REASON and r.c.caution() is None
    r = Rig(label="NONE", allow_ros=True)                      # the flag opens ROS only, never an unknown source
    assert r.c.enter() == GATE_REASON


def test_ros_with_flag_needs_driver_tx_authorization():
    r = Rig(label="ROS", allow_ros=True)
    assert r.c.caution() is not None and r.c.enter() is None
    r.tx_ok = False
    r.feed()
    assert r.c.confirm_enable() == NO_TX_REASON and r.enables == []
    r.tx_ok = True
    r.feed()
    assert r.c.confirm_enable() is None and set(r.c.held) == set(MEMBERS)
    assert r.c.send_pose(targets()) is None
    r.tx_ok = False                                            # authorization lost mid-move: everything is released
    r.step(1)
    assert not r.c.active and not r.c.held and r.c.last_release == NO_TX_REASON
    assert all((j.removesuffix("_joint"), False) in r.enables for j in MEMBERS)   # every member got its Disable


def test_ros_fd_only_policy_is_not_enough_to_drive_a_joint():
    r = Rig(label="ROS", allow_ros=True)
    assert r.c.enter() is None
    r.policy = "FD_ONLY"                                       # tx_authorized stays true under the FD-only policy
    r.feed()
    assert r.c.confirm_enable() == NO_TX_REASON and r.enables == []


def test_ros_tx_lost_while_enable_is_pending_releases_everything():
    r = Rig(label="ROS", allow_ros=True, auto=False)
    assert r.c.enter() is None and r.c.confirm_enable() is None and r.c.pending
    r.tx_ok = False
    r.feed()
    for cb, ok, msg in list(r.waiting):                        # the driver's Enable replies arrive late
        cb(ok, msg)
    assert not r.c.active and not r.c.held and r.c.last_release == NO_TX_REASON


def test_motor_status_from_ros_membership_follows_the_frame_fields():
    """The ROS path: only an active, mapping-confirmed driver frame qualifies; no double conversion."""
    msg_mod = pytest.importorskip("dexmart_msgs.msg")          # sourced workspace only; no node is started
    from can_control.hmi.model import status_from_msg

    def view(**kw):
        m = msg_mod.MotorStatus(slot_index=6, joint_name="FR_calf", motor_id=6, assigned=True, enabled_in_config=True,
                                online=True, feedback_valid=True, position_rad=-0.4, safety_limits_configured=True,
                                min_position=-1.02, max_position=0.29, max_velocity=1.0, max_kp=20.0, max_kd=2.0,
                                max_torque=3.0, **kw)
        arr = msg_mod.MotorStatusArray(backend="socketcan", tx_policy="RX_ONLY", motors=[m])
        return status_from_msg(arr, received=0.0).motors["FR_calf_joint"]

    mv = view()
    assert why_not_member(mv) == "對應未確認"
    assert not mv.calibrated and mv.direction is None and mv.zero_offset is None
    mv = view(mapping_confirmed=True)                           # frame inactive: raw coordinates, not calibrated
    assert why_not_member(mv) == "未標定" and not mv.frame_active
    mv = view(mapping_confirmed=True, frame_active=True, direction=-1, zero_offset=0.5)
    assert why_not_member(mv) is None and mv.frame_active and (mv.direction, mv.zero_offset) == (-1, 0.5)
    assert to_p(mv, 0.2) == 0.2 and to_q(mv, 0.2) == 0.2       # driver already applied direction/zero_offset


def test_active_driver_frame_is_never_converted_again(monkeypatch):
    for j, zero in (("FR_calf_joint", 0.5), ("RR_hip_joint", 0.1)):
        monkeypatch.setitem(SLOTS, j, dict(SLOTS[j], frame=True, cal=(-1, zero)))   # p below is already joint q
    r = Rig().hold_all()
    t = targets(fr_calf_deg=10.0, rr_hip_deg=-10.0)
    assert r.c.send_pose(t) is None
    r.step(int(r.c.duration / TICK_S) + 3)
    for j in MEMBERS:
        assert r.sent(j)[-1]["position"] == pytest.approx(t[j], abs=1e-5)
        assert r.c.actual_q(j) == r.c.mv(j).position


def test_motor_from_msg_frame_fields_without_ros():
    from types import SimpleNamespace

    from can_control.hmi.model import motor_from_msg
    base = dict(feedback_valid=False, safety_limits_configured=False, mode=0, slot_index=6, joint_name="FR_calf",
                assigned=True, motor_id=6, enabled_in_config=True, state="ONLINE", online=True, feedback_stale=False,
                feedback_age_sec=0.0, requested_enable=False, fault_latched=False)
    inactive = motor_from_msg(SimpleNamespace(**base, mapping_confirmed=True, frame_active=False, direction=0,
                                              zero_offset=0.0))
    assert inactive.mapping_confirmed and not inactive.calibrated and inactive.direction is None
    active = motor_from_msg(SimpleNamespace(**base, mapping_confirmed=True, frame_active=True, direction=-1,
                                            zero_offset=0.5))
    assert active.calibrated and active.frame_active and (active.direction, active.zero_offset) == (-1, 0.5)


def test_mock_frame_still_converts_once():
    mv = motor("FR_calf_joint", SLOTS["FR_calf_joint"], 0.0)
    assert not mv.frame_active
    assert to_p(mv, 0.2) == mv.zero_offset + mv.direction * 0.2
    assert to_q(mv, to_p(mv, 0.2)) == pytest.approx(0.2)


# ---- review 2026-10-14 C: link loss cancels only the pending member ---------------------------------------
@pytest.mark.parametrize("ok", [True, False])
def test_link_loss_reply_of_a_pending_member_cancels_only_that_member(ok):
    r = Rig(auto=False)
    r.c.enter()
    assert r.c.confirm_enable() is None                  # FR_calf first, then RR_hip
    (cb1, _, _), (cb2, _, _) = r.waiting
    r.waiting.clear()
    cb1(True, "Enable requested")                        # FR_calf holds
    r.clock.t += 1.0                                     # /motor_status stale, no feed
    cb2(ok, "Enable requested" if ok else "motor slot is disabled in config")   # RR_hip's reply arrives
    assert r.c.held == ("FR_calf_joint",)
    assert ("FR_calf", False) not in r.enables
    assert (("RR_hip", False) in r.enables) == ok        # a driver refusal leaves RR_hip disabled: no Disable (live.py)


def test_link_loss_enable_timeout_cancels_only_the_pending_member():
    r = Rig(auto=False)
    r.c.enter()
    assert r.c.confirm_enable() is None
    (cb1, _, _), _ = r.waiting
    r.waiting.clear()
    cb1(True, "Enable requested")                        # FR_calf holds; RR_hip's reply never comes
    r.clock.t += 2.5                                     # > ENABLE_REPLY_TIMEOUT_S, no feed: stale
    r.c.tick()
    assert r.c.held == ("FR_calf_joint",)
    assert ("RR_hip", False) in r.enables and ("FR_calf", False) not in r.enables


def test_link_loss_cancel_shrinks_members_so_a_new_pose_is_accepted_after_reconnect():
    # coordinator 2026-10-14 (decision 4, pose mode): after the cancel the held member takes a new pose on reconnect
    r = Rig(auto=False)
    r.c.enter()
    assert r.c.confirm_enable() is None
    (cb1, _, _), (cb2, _, _) = r.waiting
    r.waiting.clear()
    r.auto = True                                         # FR_calf's hold commands get their replies at once (ramp moves)
    cb1(True, "Enable requested")                         # FR_calf holds
    r.clock.t += 1.0                                      # link lost, no feed
    cb2(False, "motor slot is disabled in config")         # RR_hip refused while stale: cancelled
    assert r.c.members == ("FR_calf_joint",) and r.c.held == ("FR_calf_joint",)
    assert ("RR_hip", False) not in r.enables and ("FR_calf", False) not in r.enables   # refused: no Disable
    r.c.tick()
    assert r.c.link_lost and r.c.active
    r.feed()                                              # link back
    r.c.tick()
    assert not r.c.link_lost and r.c.why_not_send() is None
    n = len(r.commands)
    assert r.c.send_pose(targets()) is None               # RR_hip is no member any more: only FR_calf moves
    assert set(r.c.goal) == {"FR_calf_joint"}
    r.step(int(r.c.duration / TICK_S) + 3)
    assert r.commands[n:] and all(f["joint_name"] == "FR_calf" for f in r.commands[n:])
    assert r.sent("FR_calf_joint")[-1]["position"] == pytest.approx(r.c.goal["FR_calf_joint"])


def test_link_loss_cancels_the_whole_round_not_only_the_replying_member():
    r = Rig(auto=False)
    r.c.enter()
    assert r.c.confirm_enable() is None
    (cb1, _, _), (cb2, _, _) = r.waiting
    r.waiting.clear()
    r.clock.t += 1.0                                      # link lost before any reply
    cb1(False, "motor slot is disabled in config")        # FR_calf refused while stale
    assert ("RR_hip", False) in r.enables                 # RR_hip has not replied: its Enable is cancelled too
    assert ("FR_calf", False) not in r.enables            # the driver refused FR_calf: no Disable for it
    assert r.c.members == () and r.c.pending == set() and r.c.held == ()
    cb2(True, "Enable requested")                         # the late success of the round is undone
    assert r.enables.count(("RR_hip", False)) == 2 and r.c.held == ()


def test_link_loss_cancels_the_pending_round_at_the_transition_and_a_late_success_is_revoked():
    # reviewer 2026-10-14 item 1 (pose): cancelled at the link-loss transition; the late success is revoked, never held
    r = Rig(auto=False)
    r.c.enter()
    assert r.c.confirm_enable() is None
    (cb1, _, _), (cb2, _, _) = r.waiting
    r.waiting.clear()
    cb1(True, "Enable requested")                         # FR_calf holds
    r.clock.t += 1.0                                      # link lost, no feed
    r.c.tick()                                            # the transition cancels the unanswered RR_hip Enable
    assert r.c.pending == set() and r.c.held == ("FR_calf_joint",)
    assert ("RR_hip", False) in r.enables
    r.feed()                                              # link back
    r.c.tick()
    cb2(True, "Enable requested")                         # RR_hip's late success: revoked, never held
    assert r.c.held == ("FR_calf_joint",)
    assert r.enables.count(("RR_hip", True)) == 1 and r.enables.count(("RR_hip", False)) == 2


def test_link_loss_hold_failure_stops_only_that_joint_and_the_next_pose_restarts_it():
    # reviewer 2026-10-14 item 3 (pose): a /motor/set_command failure during the link loss releases nothing
    r = Rig(auto=False)
    r.c.enter()
    assert r.c.confirm_enable() is None
    (cb1, _, _), (cb2, _, _) = r.waiting
    r.waiting.clear()
    cb1(True, "Enable requested")
    cb2(True, "Enable requested")                         # both hold; their first commands wait for replies
    assert set(r.c.held) == set(MEMBERS)
    fr_cmd_cb = r.waiting[0][0]                           # FR_calf's command was sent first
    r.clock.t += 1.0                                      # /motor_status stale
    r.c.tick()
    fr_cmd_cb(False, "position safety limit exceeded")    # the FR_calf command is refused during the link loss
    assert set(r.c.held) == set(MEMBERS) and not any(on is False for _, on in r.enables)
    assert not r.c.hold.is_holding("FR_calf") and r.c.hold.is_holding("RR_hip")
    r.feed()                                              # link back
    r.c.tick()
    assert not r.c.link_lost and r.c.why_not_send() is None
    for cb, ok, msg in list(r.waiting):                   # the outstanding command replies arrive now
        cb(ok, msg)
    r.waiting.clear()
    r.auto = True
    assert r.c.send_pose(targets()) is None
    assert r.c.hold.is_holding("FR_calf")                 # the new target restarted the stopped hold
    r.step(int(r.c.duration / TICK_S) + 3)
    assert r.sent("FR_calf_joint")[-1]["position"] == pytest.approx(r.c.goal["FR_calf_joint"])


def test_a_hold_failure_seen_stale_freezes_the_ramp_even_if_the_next_tick_is_fresh():
    # reviewer 2026-10-14 round 2: the reply callback sees stale status, the next tick already fresh; the ramp must not
    # run on for the stopped joint, or the next send_pose would start from a p_cmd the driver never reached (a jump)
    r = Rig()
    r.c.enter()
    assert r.c.confirm_enable() is None
    assert r.c.send_pose(targets(fr_calf_deg=60.0)) is None
    r.step(5)
    assert 0.0 < r.c.s < 1.0
    frozen = dict(r.c.p_cmd)
    r.clock.t += 1.0                                       # status stale for the callback only
    r.c._hold_stopped("FR_calf", "position safety limit exceeded")
    r.feed()                                               # fresh again before the next tick
    r.step(10)
    assert r.c.s == 1.0 and r.c.p_cmd == pytest.approx(frozen)
    assert all(on is not False for _, on in r.enables)     # nothing released


# ---- return to URDF 0 (2026-10-14, pose mode) -------------------------------------------------------------------
def test_zero_outside_the_limits_stops_at_the_nearest_limit_with_a_notice(monkeypatch):
    # decision 2 (pose): URDF 0 (raw -0.40) lies 1.1 deg below the range: nearest limit + notice
    monkeypatch.setitem(SLOTS["FR_calf_joint"], "limits", (-0.38, 0.29, 1.0))
    r = Rig().hold_all()
    r.step(3)
    assert r.c.stop() is True
    assert r.c.goal["FR_calf_joint"] == pytest.approx(-0.38 + 1e-6)
    notes = [e for e in r.events if e["event"] == "zero_clamped"]
    assert len(notes) == 1 and "沒到 0，停在限位" in notes[0]["message"]


def test_a_new_pose_interrupts_the_return_to_zero():
    # decision 6 (pose)
    r = Rig().hold_all()
    assert r.c.send_pose(targets()) is None
    r.step(3)
    r.c.stop()
    r.step(3)
    assert r.c.zeroing
    assert r.c.send_pose(targets()) is None
    assert not r.c.zeroing
    assert r.c.goal["FR_calf_joint"] == pytest.approx(to_p(r.c.mv("FR_calf_joint"), math.radians(20.0)))


def test_zero_left_lists_the_members_until_each_is_within_one_degree_of_zero():
    # decision 8 (pose): what the window close waits for (the rig starts the members AT their zero: move them first)
    r = Rig().hold_all()
    assert r.c.send_pose(targets()) is None
    r.step(30)                # RR_hip is only 10 deg from its zero: let it move well away
    r.c.stop()
    assert set(r.c.zero_left()) == set(MEMBERS)
    r.step(300)
    assert r.c.zero_left() == ()


def test_gui_stale_holds_in_place_and_returns_to_zero_when_the_gui_recovers():
    # decision 3 (pose): GUI hung = hold in place, no Disable; recovery = return to URDF 0
    r = Rig().hold_all()
    r.c.gui_heartbeat = r.clock.t
    for _ in range(25):                    # 1.25 s without a Qt refresh
        r.clock.t += TICK_S
        r.feed()
        r.c.tick()
    assert set(r.c.held) == set(MEMBERS) and not r.c.zeroing
    assert not any(on is False for _, on in r.enables)
    for _ in range(300):                   # the GUI refreshes again
        r.clock.t += TICK_S
        r.c.gui_heartbeat = r.clock.t
        r.measured.update(r.c.p_cmd)
        r.feed()
        r.c.tick()
    assert r.c.zeroing and r.c.zero_left() == ()
    assert not any(on is False for _, on in r.enables)


# ---- reviewer 2026-10-14 round 1: window close while an Enable is still pending -----------------------------------
def test_close_while_an_enable_is_pending_cancels_it_with_a_disable():
    # reviewer 2026-10-14 item 1 (pose): MainWindow.closeEvent calls zero_all. With no member holding yet, an Enable still
    # unanswered must be cancelled with a Disable there and a late success revoked; otherwise the window closes while the
    # driver keeps a member enabled that nobody releases
    r = Rig(auto=False)
    r.c.enter()
    assert r.c.confirm_enable() is None
    fr_cb, rr_cb = [cb for cb, _, _ in r.waiting]        # the two Enable replies: FR_calf, then RR_hip (sorted)
    r.waiting.clear()
    assert r.c.pending == set(MEMBERS) and r.c.held == ()
    r.c.zero_all("關閉視窗：回零點")
    assert r.c.pending == set() and r.c.held == () and r.c.zero_left() == ()
    assert ("FR_calf", False) in r.enables and ("RR_hip", False) in r.enables
    n = r.enables.count(("RR_hip", False))
    rr_cb(True, "Enable requested")                      # the driver accepted RR_hip after all: undone again
    assert r.enables.count(("RR_hip", False)) == n + 1 and r.c.held == ()
