"""Pose mode: every commissioned and calibrated joint moves to a saved pose together.

No Qt, no ROS: send functions, event sink and clock are injected, like live.LiveController (the single-joint
commit path, which stays unchanged). The 20 Hz re-send is a second CommandHold on the same send callbacks.

Rules:
- MOCK source only (POSE_SOURCES) until the MIT-mode "no FD for 19 s after the last MIT" bench finding is solved;
  the ROS source opens only with the operator's explicit allow_ros (GUI flag --allow-pose-ros, default off) and
  then also needs the driver to report the motion policy with tx_authorized on every send and tick (the GUI never sets a TX policy);
  checked on every entry and send path, not only by the GUI button;
- members: driver slot enabled_in_config, mapping confirmed, safety limits configured, direction/zero_offset
  known (re-checked on every send and every tick); everything
  else is preview only. From ROS, motor_from_msg reads MotorStatus.frame_active/direction/zero_offset/
  mapping_confirmed; a driver slot without an active frame does not qualify (fail closed);
- one 1 s hold-to-confirm Enables the members; each joint's first command is its current position, or the nearest limit when it rests up to OUTSIDE_OK_RAD outside the limits;
- a send is a synchronized ramp: one progress fraction for all joints, duration set by the slowest one,
  per-joint speed <= min(15 deg/s, max_velocity), goals clamped to the driver's raw limits, soft Kp/Kd;
- Esc ramps every member back to URDF 0 in one synchronized ramp (``zero_all``, at most
  RETURN_ZERO_RAD_S and each member's max_velocity), then holds there; a new pose interrupts it. F12 = software E-stop
  plus a Disable per joint; 「放掉力矩」 = ``release_all`` (a Disable per joint). A frozen GUI and a stale status freeze the
  ramp and send no Disable; a stale status is a link loss,
  as in live mode (``link_lost``): no targets, no Disable, and when the link is back every member
  returns to zero by itself. A frozen GUI's ramp resumes towards zero when the GUI is back. A feedback loss of one member
  also freezes the ramp and the GUI sends no Disable at first, but the driver releases that member and its next refused
  /motor/set_command releases every member (_hold_stopped -> release_all). A refused or
  timed-out Enable round cancels only the members still pending (a driver refusal: no Disable for it); the members
  already holding return to zero. Still released with a Disable (kept from before): a rejected /motor/set_command
  (live mode keeps holding while requested_enable is True), a member that stops qualifying, a missing TX policy.
  While the link is lost, an Enable reply or timeout ends that Enable round: every member still pending is cancelled,
  the held members keep holding and become the whole membership, so a new pose can be sent to them. Every
  Disable is re-sent every 0.5 s until a fresh /motor_status shows
  requested_enable False (the hold driver does not drop a lost Disable).
Coordinates: q is the URDF joint angle; p = zero_offset + direction * q is the coordinate /motor_status reports
and /motor/set_command accepts, valid only while the driver frame is inactive (MOCK). With MotorStatus.frame_active
(MotorView.frame_active) the driver already reports/accepts joint q: to_p/to_q are the identity, never convert twice.
"""

from __future__ import annotations

import math
import threading
import time
from collections.abc import Callable

from ..ros2.command_hold import CommandHold
from .live import (ENABLE_REPLY_TIMEOUT_S, FOLLOW_MAX_RAD_S, GUI_STALE_S, OUTSIDE_OK_RAD, POSITION, RELEASE_RESEND_S,
                   RETURN_ZERO_RAD_S, STATUS_STALE_S, STIFFNESS, TICK_S, TRANSPORT_FAILED, ZERO_ARRIVED_RAD, SendFn)
from .model import DriverStatus, MotorView, slot_joint, why_not_member   # noqa: F401  (why_not_member re-exported)

POSE_SOURCES = ("MOCK",)    # always open; the real driver ("ROS") needs the operator's explicit --allow-pose-ros
ROS_SOURCE = "ROS"
MOTION_POLICY = "MOTION"   # the driver reports its policy verbatim; the GUI only reads it, never sets it
GATE_REASON = ("姿勢模式預設只開放模擬（MOCK）：未在實機驗證；2026-10-01 MIT 模式曾有一次在最後一個命令之後 driver 沒有自己送出停止命令（FD）："
               "19 秒內都沒有，直到關閉 driver 才送出，原因未查明（UNKNOWN）；現行預設 command_timeout_action=hold 在命令停止後本來就會保持出力。"
               "連 driver 要在啟動 GUI 時加 --allow-pose-ros 明確開啟")
ROS_CAUTION = ("實機・未驗證：F12／放掉力矩可能不會放力（2026-10-01 MIT 模式曾有一次在最後一個命令之後 19 秒內都沒有自己送出 FD，"
               "直到關閉 driver 才送出，原因未查明；放掉力矩與急停走同一個送 FD 的程式；CiA402 也未驗證）。"
               "現行預設 command_timeout_action=hold 在命令停止後本來就會保持出力。以實體急停為準")
NO_TX_REASON = "driver 的 TX policy 不是出力模式（MOTION）或沒有 TX 授權：不送命令"
EDGE = 1e-6                 # inside the raw limits, as LiveController._set_goal


def to_p(mv: MotorView, q: float) -> float:
    return q if mv.frame_active else mv.zero_offset + mv.direction * q


def _outside_reason(joint: str, mv: MotorView) -> str | None:
    """As LiveController.range_reason: more than OUTSIDE_OK_RAD outside the limits = the first command would jump."""
    if mv.position is None or mv.min_position is None or mv.max_position is None:
        return None
    if mv.min_position - OUTSIDE_OK_RAD <= mv.position <= mv.max_position + OUTSIDE_OK_RAD:   # NaN fails: refused
        return None
    return (f"{slot_joint(joint)} 目前在限位外超過 {math.degrees(OUTSIDE_OK_RAD):.0f}°："
            "用手扳回範圍內，或到校準頁重掃")


def to_q(mv: MotorView, p: float) -> float:
    return p if mv.frame_active else mv.direction * (p - mv.zero_offset)


class PoseController:
    def __init__(self, send_enable: SendFn, send_command: SendFn, send_estop: SendFn, emit: Callable[[dict], None],
                 *, source_label: str, single=None, allow_ros: bool = False,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self.allow_ros = allow_ros
        self._send_enable, self._send_estop, self._emit_raw, self.clock = send_enable, send_estop, emit, clock
        self.source_label = source_label
        self.single = single                         # live.LiveController: the two modes exclude each other
        if single is not None:
            single.exclusive = lambda: "姿勢模式中：先結束姿勢模式" if self.active else None
        self._lock = threading.RLock()
        self.hold = CommandHold(send_command, on_stopped=self._hold_stopped, clock=clock)
        self.status: DriverStatus | None = None
        self.active = False
        self.members: tuple[str, ...] = ()           # set at the confirm; a link-loss cancel shrinks it to the held ones
        self.pending: set[str] = set()
        self.enabled: set[str] = set()
        self.p_cmd: dict[str, float] = {}            # joints being held -> last sent position
        self.start: dict[str, float] = {}
        self.goal: dict[str, float] = {}
        self.velocity: dict[str, float] = {}
        self.vmax: dict[str, float] = {}             # per-joint speed cap of the current plan
        self.at_edge: set[str] = set()               # goal clamped to the driver's raw limits
        self.s = 1.0                                 # ramp progress, shared by every joint
        self.duration = 0.0
        self.stopped = False                         # Esc since the last send
        self.rejected: dict[str, str] = {}           # kept after the automatic release; cleared on the next entry
        self.last_release = ""
        self.link_lost = False                       # /motor_status stale while in pose mode: targets stop, no Disable
        self.zeroing = False                         # returning to URDF 0; a new pose clears it
        self._resume_zero = False                    # the ramp was frozen (feedback / GUI) while returning: resume it
        self._gui_frozen = False                     # GUI heartbeat stale while holding: frozen, back to zero on recovery
        self._feedback_lost: tuple[str, ...] = ()    # members whose own feedback is missing: all frozen meanwhile
        self._release_pending: dict[str, float] = {}   # joint -> clock of its last Disable, until the status confirms
        self.gui_heartbeat: float | None = None
        self.gui_stale_s = GUI_STALE_S
        self._pending_t = 0.0
        self._gen = 0
        self._tls = threading.local()

    # ---- inputs / state --------------------------------------------------------------------------
    def observe(self, status: DriverStatus) -> None:
        with self._lock:
            self.status = status

    def status_fresh(self) -> bool:
        s = self.status
        return s is not None and s.age(self.clock()) <= STATUS_STALE_S

    def mv(self, joint: str) -> MotorView | None:
        return self.status.motors.get(joint) if self.status is not None else None

    @property
    def held(self) -> tuple[str, ...]:
        with self._lock:   # also read from the Qt thread while replies change p_cmd on the ROS thread
            return tuple(sorted(self.p_cmd))

    @property
    def moving(self) -> bool:
        return bool(self.p_cmd) and self.s < 1.0

    def candidates(self) -> list[str]:
        s = self.status
        return sorted(j for j, mv in (s.motors.items() if s else ()) if why_not_member(mv) is None)

    def actual_q(self, joint: str) -> float | None:
        """Calibrated URDF angle of a member-qualified joint with fresh feedback, else None."""
        mv = self.mv(joint)
        if not self.status_fresh() or why_not_member(mv) is not None or not mv.fresh:
            return None
        return to_q(mv, mv.position)

    # ---- gates -----------------------------------------------------------------------------------
    def why_unavailable(self) -> str | None:
        if self.source_label in POSE_SOURCES or (self.allow_ros and self.source_label == ROS_SOURCE):
            return None
        return GATE_REASON

    def caution(self) -> str | None:
        """A standing warning while the real driver is allowed (the gate is open, the blocker is not solved)."""
        return ROS_CAUTION if self.allow_ros and self.source_label == ROS_SOURCE else None

    def _why_no_tx(self) -> str | None:
        s = self.status
        if self.source_label != ROS_SOURCE:
            return None
        # tx_authorized is also true under the FD-only policy: only the motion policy may drive a joint
        return None if s is not None and s.tx_authorized and s.tx_policy == MOTION_POLICY else NO_TX_REASON

    def why_not_enter(self) -> str | None:
        if (gate := self.why_unavailable()) is not None:
            return gate
        sg = self.single
        if sg is not None and (sg.live or sg.held or sg.pending or sg.enabled):
            return "單顆即時模式中：先按住 1 秒「放掉力矩」（Esc 只回零點）"
        if not self.status_fresh():
            return "沒有新鮮的 /motor_status"
        if self.status.estop:
            return "軟體急停已鎖住"
        return None

    def _why_not_common(self) -> str | None:
        if (gate := self.why_unavailable()) is not None:
            return gate
        if not self.active:
            return "不在姿勢模式"
        if not self.status_fresh():
            return "沒有新鮮的 /motor_status：不送命令"
        if self.status.estop:
            return "軟體急停已鎖住"
        return self._why_no_tx()

    def why_not_confirm(self) -> str | None:
        if (r := self._why_not_common()) is not None:
            return r
        if self.pending:
            return "等待 driver 回覆 Enable"
        if self.p_cmd:
            return "已在出力"
        joints = self.candidates()
        if not joints:
            return "沒有可出力的關節（需要 config 啟用、安全限位、標定）"
        stale = [slot_joint(j) for j in joints if not self.mv(j).fresh]
        if stale:
            return f"{'、'.join(stale)} 沒有新鮮回授：先到診斷頁開安全輪詢"
        for joint in joints:
            if (why := _outside_reason(joint, self.mv(joint))) is not None:
                return why
        return None

    def why_not_send(self) -> str | None:
        if (r := self._why_not_common()) is not None:
            return r
        if self.pending:
            return "等待 driver 回覆 Enable"
        if not self.members or set(self.p_cmd) != set(self.members):
            return "先按住 1 秒讓參與的關節出力"
        return None

    # ---- mode ------------------------------------------------------------------------------------
    def enter(self) -> str | None:
        with self._lock:
            reason = self.why_not_enter()
            if reason:
                self._event("refused", service="姿勢模式", success=False, message=reason, origin="GUI")
                return reason
            self.active = True
            self.members = ()
            self.rejected.clear()
            self.last_release = ""
            self._event("pose_enter", origin="GUI", success=True, message="進入姿勢模式（還沒有出力）")
            return None

    def confirm_enable(self) -> str | None:
        """The operator held the confirm for 1 s: Enable every member (explicit trigger)."""
        with self._lock:
            reason = self.why_not_confirm()
            if reason:
                self._event("refused", service="/motor/enable", success=False, message=reason, origin="GUI")
                return reason
            self.members = tuple(self.candidates())
            self.pending = set(self.members)
            for joint in self.members:
                self._release_pending.pop(joint, None)   # a new Enable cancels that joint's pending Disable
            self._pending_t = self.clock()
            self.stopped = False
            gen = self._gen
            self._event("confirm", origin="GUI", success=True, joints=[slot_joint(j) for j in self.members],
                        message=f"按住 1 秒確認出力：{'、'.join(slot_joint(j) for j in self.members)}")
            joints = self.members
        for joint in joints:
            with self._lock:
                if gen != self._gen:              # an earlier reply released everything: no Enable after that
                    return None
            def done(ok: bool, message: str, joint=joint) -> None:
                self._enable_result(joint, gen, ok, message)

            if not self._try_send(self._send_enable, slot_joint(joint), True, done):
                with self._lock:
                    if gen != self._gen:
                        return None
                    self.pending.discard(joint)
                    self._event("reply", joint=joint, service="/motor/enable", success=False, origin="GUI",
                                message="service 不可用" + self.last_send_error)
                    why = f"{slot_joint(joint)} 的 Enable 沒有送出"
                    self._cancel_round(set(), why)           # a failed Enable cancels the other pending ones
                    self.zero_all(f"{why}：保持的關節回零點")
                return "service 不可用"
        return None

    def _cancel_round(self, joints: set[str], reason: str) -> None:
        """Cancel the Enable round (call under the lock): every member still pending is cancelled with a Disable, the held
        members keep holding, and members shrink to the held ones, so a new pose can be sent to them (they
        wait for a new target). Used for a link loss, a refused or timed-out Enable, and zero_all (window close, Esc,
        GUI recovery). _gen moves on: a late reply of this round is undone or ignored."""
        self._gen += 1
        for joint in sorted(joints | self.pending):
            self._disable(joint, reason)
        self.pending.clear()
        self.members = tuple(j for j in self.members if j in self.p_cmd)

    def _enable_result(self, joint: str, gen: int, ok: bool, message: str) -> None:
        with self._lock:
            self._event("reply", joint=joint, service="/motor/enable", success=ok, message=message, origin="driver")
            transport = (not ok) and message.startswith(TRANSPORT_FAILED)
            if gen != self._gen:                  # released meanwhile: undo a late success
                if ok or transport:
                    self._disable(joint, "Enable 回覆時已放力")
                return
            self.pending.discard(joint)
            if not self.status_fresh():   # link lost: the round ends, the held members keep holding
                reason = "Enable 回覆時 /motor_status 超時：取消這一輪，已出力的關節保持"
                if not ok:
                    self.rejected[joint] = message
                if ok or transport:           # a driver refusal leaves the motor disabled: no Disable for it (live.py)
                    self.enabled.add(joint)
                    self._cancel_round({joint}, reason)
                else:
                    self._cancel_round(set(), reason)
                return
            if not ok:   # refused: this round is cancelled, the members already holding return to URDF 0
                self.rejected[joint] = message
                if transport:                     # only then may the request have reached the driver (single rule)
                    self.enabled.add(joint)
                why = f"{slot_joint(joint)} 的 Enable 失敗"
                self._cancel_round({joint} if transport else set(), why)
                self.zero_all(f"{why}：保持的關節回零點")
                return
            self.enabled.add(joint)
            mv = self.mv(joint)
            if (why := self._why_no_tx()) is not None:
                self.release_all(why)
                return
            why = None
            if not self.status_fresh() or mv is None or not mv.fresh:
                why = f"{slot_joint(joint)} Enable 後沒有新鮮回授"
            elif (outside := _outside_reason(joint, mv)) is not None:   # checked again: the joint may have moved
                why = outside
            if why is not None:   # this joint is cancelled (it is enabled: Disable), the others return to zero
                self._cancel_round({joint}, why)
                self.zero_all(f"{why}：保持的關節回零點")
                return
            p = mv.position                       # first command = where the motor is: no jump
            if mv.min_position is not None and mv.max_position is not None:
                # resting just outside its limits (the hanging calf on its stop, <= OUTSIDE_OK_RAD): start at the
                # nearest limit, as LiveController does; the driver refuses a target outside
                p = min(mv.max_position - EDGE, max(mv.min_position + EDGE, p))
            self.p_cmd[joint] = self.start[joint] = self.goal[joint] = p
            self.velocity[joint] = 0.0
            self.rejected.pop(joint, None)
            self.hold.start(slot_joint(joint), self._fields(joint))   # inside the lock: no orphan hold

    def send_pose(self, targets: dict[str, float]) -> str | None:
        """Explicit trigger: synchronized move of every member to its URDF angle in ``targets``. A new pose interrupts a
        return to zero."""
        with self._lock:
            reason = self.why_not_send() or self._plan(self.members, targets, FOLLOW_MAX_RAD_S)
            if reason:
                self._event("refused", service="/motor/set_command", success=False, message=reason, origin="GUI")
                return reason
            self.zeroing = self._resume_zero = False
            self._event("pose_send", origin="GUI", success=True, message=f"送出姿勢（同步，約 {self.duration:.1f} 秒）",
                        q_target_deg={slot_joint(j): round(math.degrees(targets[j]), 3) for j in self.goal},
                        p_target={slot_joint(j): round(p, 5) for j, p in self.goal.items()},
                        duration_s=round(self.duration, 3), clamped=[slot_joint(j) for j in sorted(self.at_edge)])
            for joint in self.members:   # a hold stopped during a link loss is restarted by this new target
                if not self.hold.is_holding(slot_joint(joint)):
                    self.hold.start(slot_joint(joint), self._fields(joint))
            return None

    def _plan(self, joints, targets: dict[str, float], cap: float) -> str | None:
        """Plan the synchronized ramp of ``joints`` to the URDF angles in ``targets``, each at most ``cap`` and its
        max_velocity (call under the lock). Returns why it cannot be planned, else None: the plan is in start/goal/vmax/
        at_edge/duration/s."""
        plan: dict[str, float] = {}
        caps: dict[str, float] = {}
        edge: set[str] = set()
        duration = 0.0
        for joint in joints:
            q, mv = targets.get(joint), self.mv(joint)
            if (why := why_not_member(mv)) is not None:   # calibration/limits/config may change after confirm
                return f"{slot_joint(joint)} 不再符合參與條件：{why}"
            if q is None or not math.isfinite(q):
                return f"{slot_joint(joint)} 沒有有限的目標角"
            vmax = min(cap, mv.max_velocity)
            if not vmax > 0:
                return f"{slot_joint(joint)} 的 max_velocity 不是正數"
            p = to_p(mv, q)
            goal = min(mv.max_position - EDGE, max(mv.min_position + EDGE, p))
            if goal != p:
                edge.add(joint)
            plan[joint] = goal
            caps[joint] = vmax
            duration = max(duration, abs(goal - self.p_cmd[joint]) / vmax)
        self.start = dict(self.p_cmd)
        self.goal, self.vmax, self.at_edge, self.duration = plan, caps, edge, duration
        self.s = 0.0 if duration > 0 else 1.0
        self.stopped = False
        return None

    def zero_all(self, reason: str = "回零點（Esc）") -> None:
        """Every held member returns to URDF 0 in one synchronized ramp: each at most
        RETURN_ZERO_RAD_S and its max_velocity; a goal outside the driver's limits stops at the nearest limit with a
        notice. The members keep holding (no Disable). An Enable round still unanswered is cancelled first, with a Disable
        for its members, also when no member holds yet (the window close relies on it). Without a fresh status only the
        flag is set: the ramp is frozen and the link restore starts it."""
        with self._lock:
            if self.pending:
                self._cancel_round(set(), reason)
            if not self.p_cmd:
                return
            self.zeroing = True
            self._resume_zero = False
            if not self.status_fresh():
                self._freeze()
                return
            if (why := self._why_no_tx()) is not None:
                self.release_all(why)
                return
            joints = tuple(sorted(self.p_cmd))
            if (why := self._plan(joints, {j: 0.0 for j in joints}, RETURN_ZERO_RAD_S)) is not None:
                self.release_all(f"{why}：全部放力")   # a member that stops qualifying is released as before
                return
            self._event("zero", origin="GUI", success=True, message=reason,
                        q_target_deg={slot_joint(j): 0.0 for j in joints}, duration_s=round(self.duration, 3))
            for joint in sorted(self.at_edge):
                mv = self.mv(joint)
                self._event("zero_clamped", joint=joint, origin="GUI", success=False,
                            message=f"沒到 0，停在限位：{slot_joint(joint)}（限位 {math.degrees(mv.min_position):.1f}°～"
                                    f"{math.degrees(mv.max_position):.1f}°）")

    @property
    def feedback_lost(self) -> tuple[str, ...]:
        """Members whose own feedback is missing (all of them are frozen meanwhile)."""
        with self._lock:
            return self._feedback_lost

    def zero_left(self) -> tuple[str, ...]:
        """Members still on their way to URDF 0 (the window close waits for these; see LiveController.zero_left)."""
        with self._lock:
            if not self.zeroing:
                return ()
            out = []
            for joint in self.held:
                mv = self.mv(joint)
                if mv is None or not mv.fresh or abs(mv.position - self.goal[joint]) > ZERO_ARRIVED_RAD:
                    out.append(joint)
            return tuple(out)

    def stop(self) -> bool:
        """Esc: every member returns to URDF 0 and keeps holding (was: freeze at the last command)."""
        with self._lock:
            if not self.active:
                return False
            self.zero_all("回零點（Esc）")
            self.stopped = bool(self.p_cmd)
            if not self.p_cmd:
                self._event("stop", origin="GUI", success=True, message="停住（Esc）：沒有出力中的關節")
            return True

    # ---- 20 Hz -----------------------------------------------------------------------------------
    def tick(self) -> None:
        with self._lock:
            now = self.clock()
            self._tick_releases(now)
            if not self.active:
                return
            busy = bool(self.p_cmd or self.pending)
            gui_stale = busy and self.gui_heartbeat is not None and now - self.gui_heartbeat > self.gui_stale_s
            if gui_stale and not self._gui_frozen:          # GUI hung: frozen in place, no Disable
                self._gui_frozen = True
                self._event("gui_stale", origin="GUI", success=False,
                            message=f"GUI 超過 {self.gui_stale_s:.0f} 秒沒有回應：出力中的關節保持原位，沒有送放掉")
            elif not gui_stale and self._gui_frozen:        # the GUI is back: return to URDF 0
                self._gui_frozen = False
                self.zero_all("GUI 恢復：回零點")
            if self.pending and now - self._pending_t > ENABLE_REPLY_TIMEOUT_S:
                reason = f"Enable 超過 {ENABLE_REPLY_TIMEOUT_S:.0f} 秒沒有回覆：取消這一輪"
                self._cancel_round(set(), reason)           # the pending members are cancelled; a late success is undone
                self.zero_all(reason)                       # the members already holding return to URDF 0
            if not self.status_fresh():
                if self.pending:              # an Enable still unanswered is cancelled at the transition (late reply revoked)
                    self._cancel_round(set(), "/motor_status 超時：取消還沒回覆的 Enable，已出力的關節保持")
                if not self.link_lost:
                    self.link_lost = True
                    self._freeze()                        # as stop(): nothing moves while the link is lost
                    self._event("link_lost", origin="GUI", success=True,
                                message="/motor_status 超過 0.5 秒沒有更新：不送放掉，driver 保持原位")
                return                                 # no targets, no Disable: the driver holds (2026-10-13)
            if self.link_lost:
                self.link_lost = False
                self._event("link_restored", origin="GUI", success=True, message="/motor_status 恢復：回零點")
                self.zero_all("/motor_status 恢復：回零點")   # the return starts by itself
            if busy and (why := self._why_no_tx()) is not None:
                self.release_all(why)
                return
            for joint in self.held:
                mv = self.mv(joint)
                if mv is not None and (why := why_not_member(mv)) is not None:   # e.g. calibration or limits gone mid-move
                    self.release_all(f"{slot_joint(joint)} 不再符合參與條件（{why}）：全部放力")   # released with a Disable, as before
                    return
            lost = tuple(j for j in self.held if not (self.mv(j) is not None and self.mv(j).fresh))
            if lost != self._feedback_lost:
                self._feedback_lost = lost
                if lost:   # feedback loss: the GUI sends no Disable; the driver releases the lost member itself, and the
                    # next refused /motor/set_command of that member releases every member (_hold_stopped → release_all)
                    self._event("feedback_lost", joint=lost[0], origin="GUI", success=False,
                                message=f"出力中的關節回授中斷：{'、'.join(slot_joint(j) for j in lost)}。"
                                        "GUI 沒有送放掉，其他關節保持原位；回授中斷的關節會被 driver 放掉力矩（承重的腿會掉）。"
                                        "driver 拒絕這顆的下一個命令後，GUI 對所有參與的關節送放掉")
            frozen = bool(lost) or self._gui_frozen
            if frozen:                                      # the ramp stops; the members keep their last command
                self._resume_zero = self._resume_zero or self.zeroing
                self._freeze()
            elif self._resume_zero:                         # feedback back: resume the return to URDF 0
                self.zero_all("回授恢復：回零點")
            # no ramp while a joint's last /motor/set_command has no reply (as LiveController): the driver never gets a jump
            if not frozen and self.s < 1.0 and not any(self.hold.awaiting_reply(slot_joint(j)) for j in self.held):
                self.s = min(1.0, self.s + TICK_S / self.duration)   # per tick: a stalled tick never jumps
            for joint in self.held:
                a, b = self.start[joint], self.goal[joint]
                moving = self.s < 1.0
                self.p_cmd[joint] = a + self.s * (b - a) if moving else b
                v = (b - a) / self.duration if moving else 0.0   # (b-a)/T can round 1 ulp past the cap
                self.velocity[joint] = math.copysign(min(abs(v), self.vmax.get(joint, abs(v))), v)
                self.hold.update(slot_joint(joint), self._fields(joint))
        self.hold.tick()

    def _tick_releases(self, now: float) -> None:
        """Re-send each Disable not yet confirmed by a fresh /motor_status (requested_enable False) every RELEASE_RESEND_S.
        Runs in every mode, also during link loss (call under the lock)."""
        fresh = self.status_fresh()
        for joint in list(self._release_pending):
            mv = self.mv(joint) if fresh else None
            if mv is not None and not mv.requested_enable:
                del self._release_pending[joint]
            elif now - self._release_pending[joint] >= RELEASE_RESEND_S:
                self._release_pending[joint] = now
                self._resend_disable(joint)

    def _freeze(self) -> None:
        """Every goal = the last sent command, no velocity, ramp done (call under the lock)."""
        for joint, p in self.p_cmd.items():
            self.start[joint] = self.goal[joint] = p
            self.velocity[joint] = 0.0
        self.s = 1.0

    def _fields(self, joint: str) -> dict:
        kp, kd = STIFFNESS["soft"]
        return {"joint_name": slot_joint(joint), "mode": POSITION, "position": self.p_cmd[joint],
                "velocity": self.velocity[joint], "kp": kp, "kd": kd, "torque_ff": 0.0}

    # ---- stopping --------------------------------------------------------------------------------
    def _hold_stopped(self, slot_name: str, reason: str) -> None:
        with self._lock:
            joint = next((j for j in self.p_cmd if slot_joint(j) == slot_name), None)
            if joint is None:
                return
            self.rejected[joint] = reason
            gui_side = reason == "service unavailable" or reason.startswith("send failed")   # CommandHold's own
            self._event("reply", joint=joint, service="/motor/set_command", success=False, message=reason,
                        origin="GUI" if gui_side else "driver")
            if not self.status_fresh():   # link lost: only this joint stops; the others keep holding
                self._freeze()            # the ramp must not run on past this joint while tick may already see fresh status
                return                    # CommandHold already dropped this slot; the next send_pose restarts it
            self.release_all(f"{slot_name} 的保持停止：全部放力")

    def _clear(self) -> set[str]:
        self._gen += 1
        joints = set(self.enabled) | set(self.p_cmd) | set(self.pending)
        self.hold.stop()
        self.active = False
        self.members = ()
        self.pending.clear()
        self.enabled.clear()
        self.link_lost = False
        self.zeroing = self._resume_zero = self._gui_frozen = False
        self._feedback_lost = ()
        self.p_cmd.clear()
        self.start.clear()
        self.goal.clear()
        self.velocity.clear()
        self.vmax.clear()
        self.at_edge.clear()
        self.s, self.duration, self.stopped = 1.0, 0.0, False
        return joints

    def release_all(self, reason: str) -> None:
        """Every hold stops and every joint gets a Disable; back to preview."""
        with self._lock:
            was = self.active
            joints = self._clear()
            if joints or was:
                self.last_release = reason
                self._event("release", origin="GUI", success=True, message=reason)
            for joint in sorted(joints):
                self._disable(joint, reason)

    def estop(self) -> None:
        """F12: software E-stop first, then a Disable per joint (the driver may not send FD, see GATE_REASON)."""
        with self._lock:
            joints = self._clear()
            self.last_release = "軟體急停（F12）"
            self._event("estop", origin="GUI", success=True, message="軟體急停（F12）：姿勢模式全部放力")

        def done(ok: bool, message: str) -> None:
            self._event("reply", service="/motor/e_stop", success=ok, message=message, origin="driver")

        if not self._try_send(self._send_estop, True, done):
            self._event("reply", service="/motor/e_stop", success=False,
                        message="service 不可用：軟體急停沒有送出，請按實體急停" + self.last_send_error, origin="GUI")
        with self._lock:
            for joint in sorted(joints):
                self._disable(joint, "軟體急停後保險起見送 Disable")

    def _disable(self, joint: str, reason: str) -> None:
        self._event("disable", joint=joint, service="/motor/enable", origin="GUI", success=True, message=reason)
        self._release_pending[joint] = self.clock()

        def done(ok: bool, message: str) -> None:
            self._event("reply", joint=joint, service="/motor/enable(false)", success=ok, message=message,
                        origin="driver")

        if not self._try_send(self._send_enable, slot_joint(joint), False, done):
            self._event("reply", joint=joint, service="/motor/enable(false)", success=False, origin="GUI",
                        message="service 不可用：Disable 沒有送出，請用實體急停或終端機確認" + self.last_send_error)

    def _resend_disable(self, joint: str) -> None:
        """A re-send of a pending Disable: logs only a driver refusal (no event per re-send, as LiveController)."""
        def done(ok: bool, message: str) -> None:
            if not ok:
                self._event("reply", joint=joint, service="/motor/enable(false)", success=False, message=message,
                            origin="driver")

        self._try_send(self._send_enable, slot_joint(joint), False, done)

    def _try_send(self, fn: SendFn, *args) -> bool:
        try:
            self._tls.error = ""
            return bool(fn(*args))
        except Exception as exc:  # noqa: BLE001 - a raising send counts as "not issued"; the text is shown
            self._tls.error = f"（{type(exc).__name__}: {exc}）"
            return False

    @property
    def last_send_error(self) -> str:
        return getattr(self._tls, "error", "")

    def _event(self, event: str, **fields) -> None:
        if fields.get("joint") is not None:
            fields["joint"] = slot_joint(fields["joint"])
        self._emit_raw({"event": event, "t": self.clock(), "mode": "pose", **fields})
