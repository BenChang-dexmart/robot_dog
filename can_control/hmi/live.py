"""The ONE commit path of the HMI: every /motor/enable(true) and /motor/set_command goes through here.

No Qt, no ROS: the caller injects the send functions, the event sink and the clock, so the safety rules are
unit-tested (tests/test_hmi_live.py). The 20 Hz re-send is can_control.ros2.command_hold.CommandHold (reused).

Rules:
- preview edits never call anything here except through ``commit``/``commit_raw``/``confirm_enable``, which
  are only wired to explicit triggers;
- a send needs: live mode, a /motor_status younger than STATUS_STALE_S, E-stop not latched, other holding joints
  commissioned (``why_not_member``), and (first time) the operator's 1 s hold confirmation for that joint or its
  whole leg (「整腿出力」), which IS the Enable request;
- slot config, Kp/Kd caps and command limits are NOT checked here: the driver decides and its text is shown
  verbatim. The one exception is an early refusal before Enable when the measured position is already outside the
  limits /motor_status reports by more than OUTSIDE_OK_RAD (the driver would refuse the first command and the
  joint would drop again); within it the first command is the nearest limit instead of the measured position;
- only 「放掉力矩」 (``release_all``), 「放掉力矩」 of one joint (``release_joint``) and F12 (``estop``) send Disable to a
  holding joint (a bench run in MIT mode once saw no FD for 19 s after a hold release, cause UNKNOWN). Esc, 「這顆回零點」 (``zero_joint``),
  leaving live mode, page change, a refused/timed-out Enable and a frozen GUI RETURN every holding joint to URDF 0
  (``return_to_zero``, ``_zero_held``) at most RETURN_ZERO_RAD_S per joint, then hold there; a new target interrupts it;
- a stale /motor_status (link loss) sends NO Disable and no targets: the driver holds the last position
  (``link_lost``) and freezes each goal at the last commanded position; when the link is back the
  return to zero starts by itself (a driver restarted meanwhile reports requested_enable False or refuses the target:
  those joints are released with a Disable, see below);
- a held joint whose own feedback is missing (``feedback_lost``): the GUI sends no Disable and freezes every hold in
  place, while the driver releases the lost joint itself (its feedback timeout); the next refused /motor/set_command
  of that joint then normally releases every held joint (``_hold_stopped``, requested_enable False);
  a joint the driver itself drops (requested_enable False for 1 s) leaves its hold alone, the others keep holding;
- a refused /motor/set_command does NOT release torque while the fresh /motor_status says requested_enable: the
  GUI falls back to the last accepted position and re-sends it; a second refusal within 1 s pauses the re-send
  (the driver holds by itself) until the next operator target. While the status is stale (link loss) a refused or
  unavailable /motor/set_command only pauses that joint. requested_enable False or a
  service failure while the status is fresh still release every held joint (``target_rejected``/``hold_paused``);
- a held joint whose requested_enable stays False for more than 1 s is released on the GUI side (driver released it);
- every Disable stays pending until a fresh /motor_status shows requested_enable False: it is re-sent every 0.5 s
  (also during link loss, also when the service was not ready), and a new Enable of that joint cancels it. The
  driver has no command timeout that would drop a lost Disable any more (command_timeout_action=hold);
- 「放掉力矩」 (release_all) also Disables every joint the last /motor_status shows as requested_enable, held by this GUI
  or not; Esc does not (driver-only joints are left to 「放掉力矩」);
- a joint's ramp does not advance while its last /motor/set_command has no reply (``CommandHold.awaiting_reply``),
  so a Wi-Fi reply stall cannot run the staged target ahead of what the driver accepted.
Thread safety: one RLock; the ROS source calls tick() from its executor thread, replies may arrive anywhere.
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass

from ..ros2.command_hold import CommandHold
from .model import DISABLED_MODE, DriverStatus, MotorView, slot_joint, why_not_member

POSITION, RAW_MIT = 1, 3                 # dexmart_msgs/MotorCommand mode values
NOT_SENT_MARKERS = ("FD 未送出", "Disable not sent")   # Disable/E-stop reply text when nothing went out: MIT, cia402 (motor_node._release_message)
STIFFNESS = {"soft": (2.9, 1.0), "mid": None, "hard": None}   # only soft is defined; mid/hard TBD
FOLLOW_MAX_RAD_S = math.radians(15.0)    # 15 deg/s, "待確認"
STATUS_STALE_S = 0.5                     # GUI clock; "待確認"
TICK_S = 0.05                            # 20 Hz
GUI_STALE_S = 1.0                        # Qt refresh silent this long while holding = GUI frozen: holds freeze (no Disable), back to zero on recovery
ENABLE_REPLY_TIMEOUT_S = 2.0             # no /motor/enable reply this long: give up and Disable
TRANSPORT_FAILED = "傳輸失敗："           # reply-text prefix when the call itself failed (no driver answer)
REJECT_REPEAT_S = 1.0                    # a second refusal of the same joint this soon after the first: pause the re-send
DRIVER_RELEASE_S = 1.0                   # requested_enable False this long (and the hold older than this): driver released it
RELEASE_RESEND_S = 0.5                   # a Disable not yet confirmed by requested_enable False is re-sent this often
RELEASE_UNCONFIRMED_S = 1.0              # pending this long without confirmation: one release_unconfirmed event
OUTSIDE_OK_RAD = math.radians(3.0)       # Enable allowed this far outside the limits; first command = nearest limit
                                         # (a hanging calf rests on its hard stop, past the inset limit)
RETURN_ZERO_RAD_S = math.radians(10.0)   # a return to URDF 0 never runs faster than 10 deg/s per joint
ZERO_ARRIVED_RAD = math.radians(1.0)     # the window close waits until every joint is this close to its zero target
LIMIT_EDGE = 1e-6                        # inside the driver's raw limits, as _set_goal and pose.EDGE

SendFn = Callable[..., bool]             # (..., on_result(success, message)) -> issued
Emit = Callable[[dict], None]


def _not_sent(message: str) -> bool:
    return any(m in message for m in NOT_SENT_MARKERS)


def zero_goal(mv: MotorView | None) -> tuple[float, bool] | None:
    """Raw p of URDF 0 rad inside the driver's limits, as (p, clamped). None = no known zero (not calibrated) or no
    limits: the joint then holds in place. Same frame as pose.to_p(mv, 0.0): the identity while the driver frame is
    active, else zero_offset + direction * 0 (the slot's own calibration)."""
    if mv is None or mv.min_position is None or mv.max_position is None:
        return None
    if mv.frame_active:
        p = 0.0
    elif mv.direction in (-1, 1) and mv.zero_offset is not None and math.isfinite(mv.zero_offset):
        p = mv.zero_offset
    else:
        return None
    c = min(mv.max_position - LIMIT_EDGE, max(mv.min_position + LIMIT_EDGE, p))
    return c, c != p


class Anchors:
    """Raw position + drag delta frame. ``observe`` is the only place that changes it."""

    def __init__(self) -> None:
        self.map: dict[str, tuple[float, float]] = {}   # joint -> (q_anchor, p_anchor)
        self._once: set[str] = set()                     # automatic anchor: once per page entry

    def reset(self) -> None:
        self.map.clear()
        self._once.clear()

    def observe(self, status: DriverStatus | None, fresh_status: bool) -> None:
        motors = status.motors if status is not None else {}
        for joint in list(self.map):                     # a gap breaks the delta chain
            mv = motors.get(joint)
            if not (fresh_status and mv is not None and mv.fresh):
                del self.map[joint]
        if not fresh_status:
            return
        for joint, mv in motors.items():
            if mv.fresh and joint not in self.map and joint not in self._once:
                self.map[joint] = (mv.position if mv.frame_active else 0.0, mv.position)   # frame_active: position is already joint q
                self._once.add(joint)

    def realign(self, joint: str, q: float, p: float) -> None:
        self.map[joint] = (q, p)
        self._once.add(joint)

    def actual(self, joint: str, status: DriverStatus | None) -> float | None:
        a = self.map.get(joint)
        mv = status.motors.get(joint) if status is not None else None
        if a is None or mv is None or mv.position is None:
            return None
        return a[0] + (mv.position - a[1])

    def raw(self, joint: str, q: float) -> float | None:
        a = self.map.get(joint)
        return None if a is None else a[1] + (q - a[0])


@dataclass
class JointHold:
    """One joint the 20 Hz hold re-sends. Created on a successful Enable, dropped on any release."""
    goal: float                           # raw p the hold ramps toward
    p_cmd: float                          # last commanded raw p (starts at the measured position: no jump)
    mode: int = POSITION
    raw_extra: tuple[float, float, float, float] = (0.0, *STIFFNESS["soft"], 0.0)   # RAW_MIT: v, kp, kd, torque_ff
    ramping: bool = False                 # 限速中
    at_range_edge: bool = False           # goal clamped by the driver's raw limits
    last_fields: dict | None = None       # what is being re-sent (echo)
    p_ok: float = 0.0                     # position of the last /motor/set_command the driver accepted (start: created)
    created: float = 0.0                  # clock when the hold was created (Enable accepted)
    paused: bool = False                  # refused twice within REJECT_REPEAT_S: no re-send until the next target
    last_refused: float | None = None     # clock of the last refused target
    off_since: float | None = None        # clock since when requested_enable has been False (None = True / unknown)
    zeroing: bool = False                 # returning to URDF 0; a new target clears it


class LiveController:
    def __init__(self, send_enable: SendFn, send_command: SendFn, send_estop: SendFn, emit: Emit, *,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._send_enable, self._send_estop, self._emit_raw, self.clock = send_enable, send_estop, emit, clock
        self._lock = threading.RLock()
        self.sent_times: deque[float] = deque(maxlen=200)   # /motor/set_command issue times (resend rate)
        def counted(fields: dict, cb) -> bool:
            owner = self._hold_of_slot(fields.get("joint_name"))   # the JointHold this request belongs to

            def answered(ok: bool, message: str) -> None:
                if ok:
                    self._accepted(owner, fields["position"])     # the position of the request the driver accepted
                cb(ok, message)

            issued = send_command(fields, answered)
            if issued:
                self.sent_times.append(clock())
            return issued

        self.hold = CommandHold(counted, on_stopped=self._hold_stopped, clock=clock)
        self.status: DriverStatus | None = None
        self.anchors = Anchors()
        self.live = False
        self.page = "pose"            # "advanced" sends RAW_MIT, everything else POSITION
        self.stiffness = "soft"
        self._holds: dict[str, JointHold] = {}   # URDF joint name -> its 20 Hz hold, in Enable order
        self.pending: str | None = None          # one Enable request at a time
        self._pending_t = 0.0
        self.gui_heartbeat: float | None = None   # set by the Qt refresh; None = no Qt (tests, headless)
        self.gui_stale_s = GUI_STALE_S
        self.enabled: set[str] = set()
        self.rejected: dict[str, str] = {}
        self._gen = 0                         # bumps on release/E-stop: late Enable replies are undone
        self.link_lost = False                # /motor_status stale while holding/live: targets stop, no Disable
        self._gui_frozen = False              # GUI heartbeat stale while holding: hold in place, return to zero on recovery
        self._feedback_lost: tuple[str, ...] = ()   # held joints whose own feedback is missing: every hold freezes
        self._release_pending: dict[str, list[float]] = {}   # joint -> [first Disable time, last Disable sent]
        self._release_flagged: set[str] = set()              # pending joints already reported as unconfirmed
        self._enabled_at: dict[str, float] = {}              # joint -> clock of its last accepted Enable
        self._tls = threading.local()         # last_send_error is per thread: Qt and the ROS executor both send
        self.exclusive: Callable[[], str | None] = lambda: None   # pose mode (pose.py) blocks live mode: reason
        self._leg: tuple[int, list[str], list[str]] | None = None   # 「整腿出力」 chain: (_gen, still to Enable, its joints)

    @property
    def held(self) -> tuple[str, ...]:
        """Joints holding now, in Enable order (empty tuple = none)."""
        with self._lock:
            return tuple(self._holds)

    @property
    def release_pending(self) -> tuple[str, ...]:
        """Joints whose Disable a fresh /motor_status has not yet confirmed (requested_enable False), any age."""
        with self._lock:
            return tuple(self._release_pending)

    @property
    def release_unconfirmed(self) -> tuple[str, ...]:
        """Pending Disables older than RELEASE_UNCONFIRMED_S: the driver may still power these joints."""
        with self._lock:
            now = self.clock()
            return tuple(j for j, (since, _) in self._release_pending.items() if now - since > RELEASE_UNCONFIRMED_S)

    def joint(self, joint: str | None) -> JointHold | None:
        """The hold of ``joint`` (None when it is not holding). Read-only for callers."""
        with self._lock:
            return self._holds.get(joint) if joint is not None else None

    @property
    def feedback_lost(self) -> tuple[str, ...]:
        """Holding joints whose own feedback is missing (all of them hold in place meanwhile)."""
        with self._lock:
            return self._feedback_lost

    def zero_left(self) -> tuple[str, ...]:
        """Holding joints still on their way to URDF 0 (the window close waits for these): not within ZERO_ARRIVED_RAD of
        their zero target, or without fresh feedback. A joint with no known zero is not waited for (it holds in place)."""
        with self._lock:
            out = []
            for joint, h in self._holds.items():
                mv = self.status.motors.get(joint) if self.status is not None else None
                z = zero_goal(mv) if h.zeroing else None
                if z is not None and (not mv.fresh or abs(mv.position - z[0]) > ZERO_ARRIVED_RAD):
                    out.append(joint)
            return tuple(out)

    def _fresh(self, joint: str) -> bool:
        mv = self.status.motors.get(joint) if self.status is not None else None
        return mv is not None and mv.fresh

    # ---- inputs ----------------------------------------------------------------------------------
    def status_fresh(self, now: float | None = None) -> bool:
        s = self.status
        return s is not None and s.age(self.clock() if now is None else now) <= STATUS_STALE_S

    def observe(self, status: DriverStatus) -> None:
        with self._lock:
            self.status = status
            self.anchors.observe(status, self.status_fresh())

    def new_page_entry(self) -> None:
        with self._lock:
            self.anchors.reset()
            self.anchors.observe(self.status, self.status_fresh())

    def realign(self, joint: str, q: float, p: float) -> bool:
        """Operator's explicit re-anchor (「目標＝實際」 after a gap). Refused while that joint is holding."""
        with self._lock:
            if joint in self._holds:
                return False
            self.anchors.realign(joint, q, p)
            return True

    # ---- gates -----------------------------------------------------------------------------------
    def why_not_live(self) -> str | None:
        if (other := self.exclusive()) is not None:
            return other
        if not self.status_fresh():
            return "沒有新鮮的 /motor_status"
        if self.status.estop:
            return "軟體急停已鎖住"
        if STIFFNESS.get(self.stiffness) is None:
            return "這個硬度的 Kp／Kd 數值未定（TBD）"
        return None

    def why_not(self, joint: str) -> str | None:
        """Reason a send for ``joint`` is refused right now (None = allowed), checked in a fixed order."""
        with self._lock:   # the Qt refresh calls this while the ROS executor changes _holds
            return self._why_not(joint)

    def _why_not(self, joint: str) -> str | None:
        if not self.live:
            return "預覽模式：不送命令"
        if (other := self.exclusive()) is not None:
            return other
        if not self.status_fresh():
            age = "無" if self.status is None else f"{self.status.age(self.clock()):.1f} 秒"
            return f"沒有新鮮的 /motor_status（{age}）：不送命令"
        if self.status.estop:
            return "軟體急停已鎖住"
        # a joint the driver still reports enabled (e.g. after a GUI restart) counts as another joint too
        others = [j for j in self._holds if j != joint] + [
            j for j, mv in self.status.motors.items() if j != joint and j not in self._holds and mv.requested_enable]
        if others:
            if self.page == "advanced" or any(j in self._holds and self._holds[j].mode == RAW_MIT for j in others):
                return f"進階頁一次只能一個關節出力：先按住 1 秒「放掉力矩」釋放 {slot_joint(others[0])}（Esc 只回零點）"
            # several joints together only when every one of them is commissioned and calibrated (pose-mode rule)
            for j in (joint, *others):
                if (why := why_not_member(self.status.motors.get(j))) is not None:
                    return (f"{slot_joint(j)} 不能和其他關節同時出力（{why}）：先按住 1 秒「放掉力矩」釋放"
                            f" {'、'.join(slot_joint(o) for o in others)}")
        if self.pending is not None:
            return f"等待 driver 回覆 {slot_joint(self.pending)} 的 Enable"
        return None

    # ---- live mode -------------------------------------------------------------------------------
    def enter_live(self, gap_mode: str) -> str | None:
        with self._lock:
            reason = self.why_not_live()
            if reason:
                return reason
            self.live = True
            self._event("enter_live", origin="GUI", success=True, message=f"進入即時（差距處理：{gap_mode}）")
            return None

    def range_reason(self, joint: str) -> str | None:
        """Why an Enable would fail at once: the measured position is more than OUTSIDE_OK_RAD outside the reported
        limits (None = inside, close enough, or unknown; unknown limits are left to the driver). Same frame on both
        sides: joint q when frame_active."""
        with self._lock:
            mv = self.status.motors.get(joint) if self.status is not None else None
            if mv is None or mv.position is None or mv.min_position is None or mv.max_position is None:
                return None
            lo, hi, p = mv.min_position, mv.max_position, mv.position
            if lo - OUTSIDE_OK_RAD <= p <= hi + OUTSIDE_OK_RAD:   # NaN fails this test: refused
                return None
            off = lo - p if p < lo else p - hi
            return (f"{slot_joint(joint)} 目前 {math.degrees(p):.1f}° 在限位外（{math.degrees(lo):.1f}°～"
                    f"{math.degrees(hi):.1f}°，差 {math.degrees(off):.1f}°，超過 {math.degrees(OUTSIDE_OK_RAD):.0f}°）"
                    "：用手扳回範圍內，或到校準頁重掃")

    def leg_joints(self, joint: str) -> tuple[str, ...]:
        """The commissioned joints of ``joint``'s leg, hip first (the joint that flops is held first)."""
        with self._lock:
            leg = slot_joint(joint).split("_")[0]
            motors = self.status.motors if self.status is not None else {}
            return tuple(j for part in ("hip", "thigh", "calf")
                         if (j := f"{leg}_{part}_joint") in motors and why_not_member(motors[j]) is None)

    def confirm_enable(self, joint: str) -> str | None:
        """The operator held the per-joint confirm for 1 s: request Enable for this joint (explicit trigger)."""
        with self._lock:
            reason = self.why_not(joint)
            if reason is None and joint in self._holds:
                reason = f"{slot_joint(joint)} 已在出力"
            reason = reason or self.range_reason(joint)
            if reason:
                self._refuse(joint, "/motor/enable", reason)
                return reason
            self._event("confirm", joint=joint, origin="GUI", success=True, message="按住 1 秒確認出力")
            gen = self._arm(joint)                # same lock as the checks
        return self._send_enable_request(joint, gen)   # the send itself outside the lock, as before

    def why_not_leg(self, joint: str) -> str | None:
        """Reason 「整腿出力」 is refused now (None = allowed): every joint still to Enable is checked."""
        with self._lock:
            joints = self.leg_joints(joint)
            todo = [j for j in joints if j not in self._holds]
            if self.page == "advanced":
                return "進階頁一次只能一個關節出力"
            if not joints:
                return f"{slot_joint(joint)} 這條腿沒有已標定、可出力的關節"
            if not todo:
                return "整條腿已在出力"
            for j in todo:
                mv = self.status.motors.get(j) if self.status is not None else None
                reason = (self.why_not(j)
                          or (None if mv is not None and mv.fresh else f"{slot_joint(j)} 沒有新鮮回授")
                          or self.range_reason(j))
                if reason:
                    return reason
            return None

    def confirm_enable_leg(self, joint: str) -> str | None:
        """The operator held 「整腿出力」 for 1 s: Enable every commissioned joint of the leg, one after the other.
        Every joint is checked BEFORE the first Enable, so a leg is never half enabled by a known refusal. Any later
        failure ends the chain: the failed joint is not held (it gets a Disable only after an Enable timeout, a transport
        failure or a reply that no longer qualifies; a driver refusal leaves it disabled, a joint not yet requested gets
        nothing), and the joints already holding return to URDF 0 and keep holding (no Disable). While the link is lost
        they keep holding in place."""
        with self._lock:
            reason = self.why_not_leg(joint)
            if reason:
                self._refuse(joint, "/motor/enable", reason)
                return reason
            todo = [j for j in self.leg_joints(joint) if j not in self._holds]
            self._event("confirm", joint=joint, origin="GUI", success=True,
                        message="按住 1 秒確認整腿出力：" + "、".join(slot_joint(j) for j in todo))
            self._leg = (self._gen, todo[1:], list(todo))
            gen = self._arm(todo[0])
        return self._send_enable_request(todo[0], gen)

    def _leg_next(self, gen: int) -> None:
        """After a successful Enable of a leg chain: request the next joint, or end the chain."""
        if self._leg is None or self._leg[0] != gen or gen != self._gen:
            return
        rest = self._leg[1]
        if not rest:
            self._leg = None
            return
        joint = rest.pop(0)
        reason = self.why_not(joint) or self.range_reason(joint)
        if reason:
            self._refuse(joint, "/motor/enable", reason)
            if self.status_fresh():
                self._leg_failed(gen, joint, reason)
            else:   # link lost: the chain ends, the powered joints keep holding; this joint was never armed: no Disable
                self._cancel_pending_on_link_loss()   # nothing is pending here; kept so no unanswered Enable survives
                self._leg = None
                self._gen += 1
            return
        self._send_enable_request(joint, self._arm(joint))

    def _leg_failed(self, gen: int, joint: str, why: str) -> bool:
        """A failure inside a running leg chain ends the chain: its pending Enable is cancelled and the holding joints
        return to URDF 0 (nothing is released). True when a chain was running."""
        if self._leg is None or self._leg[0] != gen or gen != self._gen:
            return False
        self._cancel_pending(f"整腿出力中斷（{slot_joint(joint)}：{why}）")
        self._zero_held(f"整腿出力中斷（{slot_joint(joint)}：{why}）：保持的關節回零點")
        return True

    def _enable_refused(self, gen: int, joint: str, why: str) -> None:
        """An Enable failed while the link is fresh (refusal, timeout or a reply the GUI cannot accept): a running chain
        ends, otherwise the holding joints return to URDF 0. The joint itself is the caller's to Disable."""
        if self._leg_failed(gen, joint, why):
            return
        if gen == self._gen and self._holds:
            self._zero_held(f"{slot_joint(joint)}：{why}：保持的關節回零點")

    def _arm(self, joint: str) -> int:
        """Mark the one pending Enable (call under the lock, together with the checks). Returns its _gen."""
        self.pending = joint
        self._pending_t = self.clock()
        self._release_pending.pop(joint, None)            # a new Enable: the old Disable must not fight it
        self._release_flagged.discard(joint)
        return self._gen

    def _send_enable_request(self, joint: str, gen: int) -> str | None:
        def done(ok: bool, message: str) -> None:
            self._enable_result(joint, gen, ok, message)

        if not self._try_send(self._send_enable, slot_joint(joint), True, done):
            why = "service 不可用" + self.last_send_error
            with self._lock:
                self.pending = None
                self._gen += 1
                self._leg = None
                if self._holds:   # the holding joints return to URDF 0 (no Disable: nothing was sent)
                    self._zero_held(f"{slot_joint(joint)} 的 Enable 送不出去：保持的關節回零點")
            self._refuse(joint, "/motor/enable", why)
            return why
        return None

    def _cancel_pending_on_link_loss(self) -> None:
        """Link lost with an Enable still unanswered (call under the lock): cancel it at the transition, not when its reply
        comes. The chain ends and _gen moves on, so a late reply is revoked (Disable) or ignored. Held joints keep holding."""
        if self.pending is None:
            return
        joint, self.pending = self.pending, None
        self._gen += 1
        self._leg = None
        self._disable(joint, "/motor_status 超時：取消還沒回覆的 Enable，已出力的關節保持")

    def _cancel_on_link_loss(self, joint: str, gen: int, ok: bool, message: str) -> None:
        """An Enable reply while /motor_status is stale (call under the lock): only this joint is cancelled. The joints
        already powered keep holding, and the leg chain ends without _leg_failed. A driver refusal
        ends the chain but sends no Disable for that joint (the motor stays disabled; see _enable_result)."""
        if not ok:
            self.rejected[joint] = message
        if gen != self._gen and joint in self._holds:   # an old reply; a newer Enable holds this joint
            return
        if gen == self._gen:                             # the reply of the request the chain is waiting for
            self._leg = None
            self._gen += 1
        if ok or message.startswith(TRANSPORT_FAILED):   # a driver refusal leaves the motor disabled: no Disable
            self._disable(joint, "Enable 回覆時 /motor_status 超時：只取消這顆，其餘保持")

    def _enable_result(self, joint: str, gen: int, ok: bool, message: str) -> None:
        with self._lock:
            if self.pending == joint and gen == self._gen:   # a late reply must not clear a newer request
                self.pending = None
            self._event("reply", joint=joint, service="/motor/enable", success=ok, message=message, origin="driver")
            if not self.status_fresh():   # link lost: the joints already held keep holding
                self._cancel_on_link_loss(joint, gen, ok, message)
                return
            if not ok:
                self.rejected[joint] = message
                transport = message.startswith(TRANSPORT_FAILED)
                self._enable_refused(gen, joint, message)   # the holding joints return to URDF 0
                if gen == self._gen:
                    self._leg = None   # a refusal or transport failure without a running leg: nothing to chain
                # Only when the call itself failed: the request may have reached the driver. A driver refusal
                # leaves the motor disabled, and a Disable then would clear another client's target (and send FD).
                if transport and not (gen != self._gen and joint in self._holds):
                    self._disable(joint, "Enable 傳輸失敗：保險起見送 Disable")
                return
            self.enabled.add(joint)
            mv = self.status.motors.get(joint) if self.status is not None else None
            stale = gen != self._gen or not self.live or self.why_not(joint) is not None
            if stale and gen != self._gen and joint in self._holds:
                return                                    # an old reply; a newer Enable already holds this joint
            if not stale and mv is not None and mv.fresh and (far := self.range_reason(joint)):
                why = f"Enable 回覆時已離限位太遠（{far}）"   # moved during the reply: never a large pull back
                self._enable_refused(gen, joint, why)
                self._disable(joint, why)
                return
            if stale or mv is None or not mv.fresh:
                why = "Enable 回覆時已釋放或條件不成立" if stale else "Enable 後沒有新鮮回授"
                self._enable_refused(gen, joint, why)
                self._disable(joint, why)
                return
            self.rejected.pop(joint, None)
            # first command = where the motor is: no jump; no velocity/torque_ff left from an earlier hold. A joint
            # resting just outside its limits (e.g. the hanging calf) starts at the nearest limit instead: a move < OUTSIDE_OK_RAD
            p0 = mv.position
            if mv.min_position is not None and mv.max_position is not None:
                p0 = min(mv.max_position - 1e-6, max(mv.min_position + 1e-6, p0))
                if abs(p0 - mv.position) > 1e-6:
                    self._event("target", joint=joint, origin="GUI", success=True,
                                message=f"起點在限位外 {math.degrees(abs(p0 - mv.position)):.1f}°：第一個命令改為限位",
                                p_target=round(p0, 5))
            h = JointHold(goal=p0, p_cmd=p0, mode=RAW_MIT if self.page == "advanced" else POSITION, p_ok=p0,
                          created=self.clock())
            self._enabled_at[joint] = h.created
            self._holds[joint] = h
            # inside the lock: a release_all racing this reply cannot leave an orphan 20 Hz hold
            self.hold.start(slot_joint(joint), self._fields(joint, 0.0))
            self._leg_next(gen)

    def commit(self, joint: str, q: float, *, final: bool = False) -> str | None:
        """Explicit trigger in the pose page: move the goal of the held joint to model angle ``q``."""
        if not math.isfinite(q):
            return "目標不是有限數值"
        with self._lock:
            reason = self.why_not(joint) or self._needs_enable(joint)
            if reason is None:
                p = self.anchors.raw(joint, q)
                if p is None:
                    reason = f"{slot_joint(joint)} 需重新對齊（沒有錨點）"
                else:
                    self._set_goal(joint, p)
                    if final:
                        self._event("target", joint=joint, origin="GUI", success=True,
                                    message="送出目標", q_target_deg=round(math.degrees(q), 3),
                                    p_target=round(self._holds[joint].goal, 5), anchor=self.anchors.map.get(joint))
                    return None
            if final:
                self._refuse(joint, "/motor/set_command", reason)
            return reason

    def commit_raw(self, joint: str, p: float, velocity: float, kp: float, kd: float, torque_ff: float) -> str | None:
        """Explicit trigger in the advanced page: raw MIT five values; position still follows the ramp."""
        values = (p, velocity, kp, kd, torque_ff)
        if not all(math.isfinite(v) for v in values):
            return "五個數值都要是有限數字"
        with self._lock:
            reason = self.why_not(joint) or self._needs_enable(joint)
            if reason:
                self._refuse(joint, "/motor/set_command", reason)
                return reason
            self._holds[joint].raw_extra = (velocity, kp, kd, torque_ff)
            self._set_goal(joint, p)
            self._event("target", joint=joint, origin="GUI", success=True, message="送出 Raw MIT",
                        fields=dict(zip(("position", "velocity", "kp", "kd", "torque_ff"), values)))
            return None

    def _needs_enable(self, joint: str) -> str | None:
        return None if joint in self._holds else f"第一次出力前要按住 1 秒確認 {slot_joint(joint)}"

    def _set_goal(self, joint: str, p: float) -> None:
        h = self._holds[joint]
        h.zeroing = False                             # a new operator target interrupts the return to zero
        mv = self.status.motors.get(joint) if self.status is not None else None
        h.at_range_edge = False
        if mv is not None and mv.min_position is not None and mv.max_position is not None:
            # 1e-6 rad inside: the driver's joint->raw round trip must not land 1 ulp past the limit
            clamped = min(mv.max_position - 1e-6, max(mv.min_position + 1e-6, p))
            h.at_range_edge = clamped != p
            p = clamped
        h.goal = p
        if h.paused:                                  # a new operator target ends the pause: resume from p_ok
            h.paused = False
            h.p_cmd = h.p_ok
            self.hold.start(slot_joint(joint), self._fields(joint, 0.0))

    def resend_hz(self, window_s: float = 1.0) -> float:
        """Actual /motor/set_command issue rate per holding joint: min(20 Hz, 1/RTT), CommandHold waits for each reply."""
        now = self.clock()
        n = sum(1 for t in list(self.sent_times) if now - t <= window_s) / window_s
        return n / max(1, len(self._holds))

    # ---- 20 Hz -----------------------------------------------------------------------------------
    def tick(self) -> None:
        with self._lock:
            now = self.clock()
            busy = bool(self._holds) or self.pending is not None
            gui_stale = busy and self.gui_heartbeat is not None and now - self.gui_heartbeat > self.gui_stale_s
            if gui_stale and not self._gui_frozen:      # GUI hung: hold in place, no Disable
                self._gui_frozen = True
                self._event("gui_stale", origin="GUI", success=False,
                            message=f"GUI 超過 {self.gui_stale_s:.0f} 秒沒有回應：出力中的關節保持原位，沒有送放掉")
            elif not gui_stale and self._gui_frozen:    # the GUI is back: return to URDF 0
                self._gui_frozen = False
                self._zero_held("GUI 恢復：回零點")
            self._tick_releases(now)
            if self.pending is not None and now - self._pending_t > ENABLE_REPLY_TIMEOUT_S:
                joint, self.pending = self.pending, None
                self._gen += 1                            # a late success reply is undone (Disable)
                reason = f"{slot_joint(joint)} 的 Enable 超過 {ENABLE_REPLY_TIMEOUT_S:.0f} 秒沒有回覆"
                if self._holds and self.status_fresh():   # the holding joints return to zero, this one is cancelled
                    self._zero_held(reason)
                else:                                     # link lost: the powered joints keep holding; the chain ends
                    self._leg = None
                self._disable(joint, reason)
            if not self.status_fresh():
                self._cancel_pending_on_link_loss()   # an unanswered Enable is cancelled now (no-op when none is pending)
                if (self.live or self._holds) and not self.link_lost:
                    self.link_lost = True
                    for hold in self._holds.values():     # the joint stays where it is
                        hold.goal, hold.ramping = hold.p_cmd, False
                    self._event("link_lost", origin="GUI", success=True,
                                message="/motor_status 超過 0.5 秒沒有更新：不送放掉，driver 保持原位")
                return                                # no targets, no Disable: the driver holds (2026-10-13)
            if self.link_lost:
                self.link_lost = False
                self._event("link_restored", origin="GUI", success=True, message="/motor_status 恢復：回零點")
                self._zero_held("/motor_status 恢復：回零點")   # the return starts by itself
            for joint in list(self._holds):          # the driver dropped this joint itself: only it leaves the hold
                mv, h = self.status.motors.get(joint), self._holds[joint]
                if mv is None or mv.requested_enable:   # a missing row is a feedback loss (below), not a driver release
                    h.off_since = None
                elif h.off_since is None:
                    h.off_since = now
                elif now - h.off_since > DRIVER_RELEASE_S and now - h.created > DRIVER_RELEASE_S:
                    self._release_joint(joint, f"driver 已放掉：{slot_joint(joint)}，其餘關節保持")
            lost = tuple(j for j in self._holds if not self._fresh(j))
            if lost != self._feedback_lost:
                self._feedback_lost = lost
                if lost:   # feedback loss: the GUI sends no Disable; the driver releases the lost joint itself
                    self._event("feedback_lost", joint=lost[0], origin="GUI", success=False,
                                message=f"出力中的關節回授中斷：{'、'.join(slot_joint(j) for j in lost)}。"
                                        "GUI 沒有送放掉，其他關節保持原位；回授中斷的關節會被 driver 放掉力矩（承重的腿會掉）。"
                                        "driver 拒絕這顆的下一個命令後，GUI 通常會對所有出力中的關節送放掉")
            frozen = bool(lost) or self._gui_frozen
            for joint, h in self._holds.items():
                if h.paused:                             # refused twice: the driver holds; no re-send until a target
                    continue
                slot = slot_joint(joint)
                mv = self.status.motors.get(joint)
                if frozen or mv is None or not mv.fresh:   # hold in place: the last command again, no movement
                    h.goal, h.ramping = h.p_cmd, False
                    self.hold.update(slot, self._fields(joint, 0.0))
                    continue
                if h.zeroing:                            # URDF 0 in raw p inside the limits; no known zero = stay where it is
                    z = zero_goal(mv)
                    h.goal = z[0] if z is not None else h.p_cmd
                vmax = RETURN_ZERO_RAD_S if h.zeroing else FOLLOW_MAX_RAD_S
                vmax = vmax if mv.max_velocity is None else min(vmax, mv.max_velocity)
                step = vmax * TICK_S
                err = h.goal - h.p_cmd
                h.ramping = abs(err) > step
                if self.hold.awaiting_reply(slot):   # previous request unanswered: keep the target, send it again
                    self.hold.update(slot, self._fields(joint, 0.0))
                    continue
                h.p_cmd = h.goal if not h.ramping else h.p_cmd + math.copysign(step, err)
                self.hold.update(slot, self._fields(joint, math.copysign(vmax, err) if h.ramping else 0.0))
        self.hold.tick()

    def _tick_releases(self, now: float) -> None:
        """Re-send each unconfirmed Disable at most every RELEASE_RESEND_S until a fresh /motor_status shows
        requested_enable False. Runs in every mode and during link loss (call under the lock)."""
        fresh = self.status_fresh()
        for joint in list(self._release_pending):
            since, last = self._release_pending[joint]
            mv = self.status.motors.get(joint) if fresh else None
            if mv is not None and not mv.requested_enable:
                del self._release_pending[joint]
                self._release_flagged.discard(joint)
                self._event("release_confirmed", joint=joint, origin="driver", success=True,
                            message=f"driver 已接受放掉（/diagnostics 的 armed_ids 不再列出這顆的 ID 時："
                                    f"MIT 模式＝FD 已送出，CiA402 模式＝驅動器已確認關閉）：{slot_joint(joint)}")
                continue
            if now - since > RELEASE_UNCONFIRMED_S and joint not in self._release_flagged:
                self._release_flagged.add(joint)
                self._event("release_unconfirmed", joint=joint, origin="GUI", success=False,
                            message=f"放掉尚未被 driver 確認，持續重送：{slot_joint(joint)}")
            if now - last >= RELEASE_RESEND_S:
                self._release_pending[joint] = [since, now]
                self._send_disable(joint)

    def _send_disable(self, joint: str) -> None:
        """A re-send of a pending Disable: logs only a driver refusal (no event per re-send)."""
        def done(ok: bool, message: str) -> None:
            with self._lock:
                if not ok or _not_sent(message):
                    self._event("reply", joint=joint, service="/motor/enable(false)", success=False,
                                message=message, origin="driver")

        self._try_send(self._send_enable, slot_joint(joint), False, done)

    @property
    def driver_only_enabled(self) -> tuple[str, ...]:
        """Joints a FRESH /motor_status shows requested_enable True that this GUI does not hold, has not just enabled
        (1 s grace) and does not have an Enable pending for: the driver is still enabling them."""
        with self._lock:
            if not self.status_fresh():
                return ()
            now = self.clock()
            return tuple(j for j, mv in self.status.motors.items()
                         if mv.requested_enable and j not in self._holds and j != self.pending
                         and now - self._enabled_at.get(j, -math.inf) > DRIVER_RELEASE_S)

    def _fields(self, joint: str, ramp_velocity: float) -> dict:
        h = self._holds[joint]
        if h.mode == RAW_MIT:   # kp/kd/torque_ff stay the operator's, also during a return to zero (a stepped torque_ff
            _, kp, kd, tff = h.raw_extra   # drops a loaded joint); only position and velocity follow the zero ramp
            velocity = ramp_velocity if h.zeroing else h.raw_extra[0]
        else:
            (kp, kd), velocity, tff = STIFFNESS[self.stiffness], ramp_velocity, 0.0
        h.last_fields = {"joint_name": slot_joint(joint), "mode": h.mode, "position": h.p_cmd,
                         "velocity": velocity, "kp": kp, "kd": kd, "torque_ff": tff}
        return dict(h.last_fields)

    # ---- stopping --------------------------------------------------------------------------------
    def _hold_stopped(self, slot_name: str, reason: str) -> None:
        with self._lock:
            joint = next((j for j in self._holds if slot_joint(j) == slot_name), None)
            if joint is None:
                return
            self.rejected[joint] = reason
            gui_side = reason == "service unavailable" or reason.startswith("send failed")  # CommandHold's own texts
            self._event("reply", joint=joint, service="/motor/set_command", success=False, message=reason,
                        origin="GUI" if gui_side else "driver")
            mv = self.status.motors.get(joint) if self.status is not None else None
            if (not gui_side and self.status_fresh() and mv is not None and mv.requested_enable
                    and mv.mode != DISABLED_MODE):
                self._target_refused(joint, reason)           # the driver still enables it and has a staged command
                return
            if not self.status_fresh():   # link lost: only this joint stops; the others keep holding
                if (h := self._holds.get(joint)) is not None:
                    h.paused = True       # CommandHold already dropped this slot; no re-send until the next target
                return
            self._release_held("保持停止，出力中的關節全部改為只預覽" if len(self._holds) > 1 else
                               "保持停止，該關節改為只預覽")

    def _hold_of_slot(self, slot: str | None) -> JointHold | None:
        with self._lock:
            return next((h for j, h in self._holds.items() if slot_joint(j) == slot), None)

    def _accepted(self, owner: JointHold | None, position: float) -> None:
        """A /motor/set_command reply said success: remember the position of the hold that sent it. A late reply of
        an old hold (released, enabled again since) is ignored: its owner is no longer in _holds."""
        with self._lock:
            if owner is not None and any(h is owner for h in self._holds.values()):
                owner.p_ok = float(position)

    def _target_refused(self, joint: str, reason: str) -> None:
        """The driver refused a target of a joint it still enables (call under the lock): fall back to the last
        accepted position and re-send that; a second refusal within REJECT_REPEAT_S pauses the re-send."""
        h = self._holds[joint]
        now = self.clock()
        repeated = h.last_refused is not None and now - h.last_refused <= REJECT_REPEAT_S
        h.last_refused = now
        h.goal = h.p_cmd = h.p_ok
        h.ramping = False
        self._event("target_rejected", joint=joint, origin="GUI", success=False,
                    message=f"目標被拒，保持在上一個被接受的位置：{reason}")
        if repeated:
            h.paused = True
            self._event("hold_paused", joint=joint, origin="GUI", success=False,
                        message="連續被拒：停止重送，driver 保持原位。重新送出目標，或按 Esc 回零點（會重新送出）")
            return
        self.hold.start(slot_joint(joint), self._fields(joint, 0.0))

    def _release_joint(self, joint: str, reason: str) -> None:
        self.hold.stop(slot_joint(joint))
        self._holds.pop(joint, None)
        self._disable(joint, reason)

    def _release_held(self, reason: str) -> None:
        """Every held joint: stop its hold and Disable it; a pending Enable is cancelled too (its late success must
        not start a hold next to the released joints). Live mode stays (as for one joint before)."""
        self._gen += 1
        self._leg = None
        for joint in list(self._holds):
            self._release_joint(joint, reason)
        if self.pending is not None:
            joint, self.pending = self.pending, None
            self._disable(joint, reason)

    def return_to_zero(self, reason: str = "回零點（Esc）") -> None:
        """Esc, leaving live mode, page change: every holding joint returns to URDF 0 and keeps
        holding; an Enable still unanswered (not holding yet) is cancelled with a Disable as before. Preview afterwards."""
        with self._lock:
            self.live = False
            self._cancel_pending(reason)
            self._zero_held(reason)

    def zero_joint(self, joint: str, reason: str = "這顆回零點") -> str | None:
        """「這顆回零點」 (the former 「放這顆」): only ``joint`` returns to URDF 0; the others keep
        holding. During a 「整腿出力」 chain it also ends the chain and cancels the pending Enable. None = done."""
        with self._lock:
            if joint not in self._holds:
                return f"{slot_joint(joint)} 沒有在出力"
            if self._leg is not None:
                self._cancel_pending(reason)
            self._zero_held(reason, (joint,))
            return None

    def _cancel_pending(self, reason: str) -> None:
        """Cancel the one Enable still unanswered (call under the lock): a late reply is undone, its joint is Disabled."""
        self._gen += 1
        self._leg = None
        if self.pending is not None:
            joint, self.pending = self.pending, None
            self._disable(joint, reason)

    def _zero_held(self, reason: str, joints: tuple[str, ...] | None = None) -> None:
        """The holding joints (all, or ``joints``) return to URDF 0 and keep holding: no Disable. A joint
        whose zero is unknown holds in place; one whose zero lies outside the limits stops at the nearest limit.
        Call under the lock."""
        targets = [j for j in (self._holds if joints is None else joints) if j in self._holds]
        if not targets:
            return
        for joint in targets:
            h = self._holds[joint]
            h.zeroing = True
            if h.paused:      # refused twice earlier: an operator return is a new target, it resumes from the last accepted p
                h.paused, h.p_cmd = False, h.p_ok
                self.hold.start(slot_joint(joint), self._fields(joint, 0.0))
            mv = self.status.motors.get(joint) if self.status is not None else None
            z = zero_goal(mv)
            if z is None:
                self._event("zero_unknown", joint=joint, origin="GUI", success=False,
                            message=f"沒有標定（direction／零點／限位未知），無法回 URDF 0：{slot_joint(joint)} 保持原位")
            elif z[1]:
                self._event("zero_clamped", joint=joint, origin="GUI", success=False,
                            message=f"沒到 0，停在限位：{slot_joint(joint)}（限位 {math.degrees(mv.min_position):.1f}°～"
                                    f"{math.degrees(mv.max_position):.1f}°）")
        self._event("zero", origin="GUI", success=True, message=reason)

    def release_joint(self, joint: str, reason: str = "放這顆") -> str | None:
        """Operator's 「放這顆」: Disable only ``joint``; the other joints keep holding. None = done.
        During a 「整腿出力」 chain it also ends the chain and cancels the pending Enable (the rest is not enabled)."""
        with self._lock:
            if joint not in self._holds:
                return f"{slot_joint(joint)} 沒有在出力"
            self._event("release", joint=joint, origin="GUI", success=True, message=reason)
            self._release_joint(joint, reason)
            if self._leg is not None:
                self._leg = None
                self._gen += 1
                if self.pending is not None:
                    pending, self.pending = self.pending, None
                    self._disable(pending, reason)
            return None

    def _disable(self, joint: str, reason: str) -> None:
        self.enabled.discard(joint)
        self._event("disable", joint=joint, service="/motor/enable", origin="GUI", success=True, message=reason)
        now = self.clock()
        self._release_pending[joint] = [self._release_pending.get(joint, [now])[0], now]   # until the status confirms

        def done(ok: bool, message: str) -> None:
            with self._lock:   # the driver answers success even when FD could not go out: show that as a refusal
                self._event("reply", joint=joint, service="/motor/enable(false)",
                            success=ok and not _not_sent(message), message=message, origin="driver")

        if not self._try_send(self._send_enable, slot_joint(joint), False, done):
            self._event("reply", joint=joint, service="/motor/enable(false)", success=False,
                        message="service 不可用：Disable 沒有送出，請用實體急停或終端機確認" + self.last_send_error,
                        origin="GUI")

    def _driver_on(self) -> set[str]:
        """Joints the last /motor_status shows as requested_enable (held by this GUI or not)."""
        return {j for j, mv in self.status.motors.items() if mv.requested_enable} if self.status else set()

    def release_all(self, reason: str = "釋放（Esc）") -> None:
        """「放掉力矩」: stop every hold, Disable every joint, back to preview. Also every joint the
        last /motor_status shows as requested_enable (even if this GUI does not hold it). Esc does NOT come here: it
        returns the holds to URDF 0 (return_to_zero)."""
        with self._lock:
            self._gen += 1
            self._leg = None
            was_live = self.live
            self.live = False
            joints = set(self.enabled) | set(self._holds) | self._driver_on() | (
                {self.pending} if self.pending else set())
            self.hold.stop()
            self._holds.clear()
            self.pending = None
            self.rejected.clear()          # 放掉力矩 starts over; the texts stay in the reply bar and the log
            if joints or was_live:
                self._event("release", origin="GUI", success=True, message=reason)
            for joint in sorted(joints):
                self._disable(joint, reason)

    def estop(self) -> None:
        with self._lock:
            self._gen += 1
            self._leg = None
            self.hold.stop()
            self.live = False
            joints = set(self.enabled) | set(self._holds) | self._driver_on() | (
                {self.pending} if self.pending else set())
            self._holds.clear()
            self.pending = None
            self.enabled.clear()
            self._event("estop", origin="GUI", success=True, message="軟體急停（F12）")

        def done(ok: bool, message: str) -> None:
            self._event("reply", service="/motor/e_stop", success=ok and not _not_sent(message), message=message,
                        origin="driver")

        if not self._try_send(self._send_estop, True, done):
            self._event("reply", service="/motor/e_stop", success=False,
                        message="service 不可用：軟體急停沒有送出，請按實體急停" + self.last_send_error, origin="GUI")
        with self._lock:   # after the E-stop a Disable per joint as well, as a precaution (same as PoseController.estop)
            for joint in sorted(joints):
                self._disable(joint, "軟體急停後保險起見送 Disable")

    def reset_estop(self) -> None:
        def done(ok: bool, message: str) -> None:
            self._event("reply", service="/motor/e_stop(reset)", success=ok, message=message, origin="driver")

        self._event("estop_reset", origin="GUI", success=True, message="重設軟體急停（按住 1 秒）")
        if not self._try_send(self._send_estop, False, done):
            self._event("reply", service="/motor/e_stop(reset)", success=False,
                        message="service 不可用" + self.last_send_error, origin="GUI")

    def _try_send(self, fn: SendFn, *args) -> bool:
        """A send that raises counts as "not issued", so a loop over joints still Disables the rest.
        The exception text is kept in ``last_send_error`` for the reply bar (shown verbatim)."""
        try:
            self._tls.error = ""
            return bool(fn(*args))
        except Exception as exc:  # noqa: BLE001
            self._tls.error = f"（{type(exc).__name__}: {exc}）"
            return False

    @property
    def last_send_error(self) -> str:
        return getattr(self._tls, "error", "")

    # ---- events ----------------------------------------------------------------------------------
    def _refuse(self, joint: str, service: str, reason: str) -> None:
        self._event("refused", joint=joint, service=service, success=False, message=reason, origin="GUI")

    def _event(self, event: str, **fields) -> None:
        if "joint" in fields and fields["joint"] is not None:
            fields["joint"] = slot_joint(fields["joint"])
        self._emit_raw({"event": event, "t": self.clock(), **fields})
