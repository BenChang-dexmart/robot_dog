"""The ONE commit path of the HMI: every /motor/enable(true) and /motor/set_command goes through here.

No Qt, no ROS: the caller injects the send functions, the event sink and the clock, so the safety rules are
unit-tested (tests/test_hmi_live.py). The 20 Hz re-send is can_control.ros2.command_hold.CommandHold (reused).

Rules (design note docs/design/2026-10-01_hmi_phase2_note.md §3):
- preview edits never call anything here except through ``commit``/``commit_raw``/``confirm_enable``, which
  are only wired to explicit triggers;
- a send needs: live mode, a /motor_status younger than STATUS_STALE_S, E-stop not latched, no other joint
  holding, and (first time) the operator's 1 s hold confirmation for that joint, which IS the Enable request;
- slot config, limits and Kp/Kd caps are NOT checked here: the driver decides and its text is shown verbatim;
- every stop of a hold sends an explicit Disable (Gate C2 saw no FD for 19 s after a hold release).
Thread safety: one RLock; the ROS source calls tick() from its executor thread, replies may arrive anywhere.
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from collections.abc import Callable

from ..ros2.command_hold import CommandHold
from .model import DriverStatus, slot_joint

POSITION, RAW_MIT = 1, 3                 # dexmart_msgs/MotorCommand mode values
FD_NOT_SENT = "FD 未送出"   # text of the driver's Disable/E-stop reply when no FD went out (motor_node._release_message)
STIFFNESS = {"soft": (2.9, 1.0), "mid": None, "hard": None}   # operator 2026-10-01: soft only; mid/hard TBD
FOLLOW_MAX_RAD_S = math.radians(15.0)    # 15 deg/s, "待確認"
STATUS_STALE_S = 0.5                     # GUI clock; "待確認"
TICK_S = 0.05                            # 20 Hz
GUI_STALE_S = 1.0                        # Qt refresh silent this long while holding = GUI frozen: release
ENABLE_REPLY_TIMEOUT_S = 2.0             # no /motor/enable reply this long: give up and Disable
TRANSPORT_FAILED = "傳輸失敗："           # reply-text prefix when the call itself failed (no driver answer)

SendFn = Callable[..., bool]             # (..., on_result(success, message)) -> issued
Emit = Callable[[dict], None]


class Anchors:
    """Raw position + drag delta frame (phase-1 note §7). ``observe`` is the only place that changes it."""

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


class LiveController:
    def __init__(self, send_enable: SendFn, send_command: SendFn, send_estop: SendFn, emit: Emit, *,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self._send_enable, self._send_estop, self._emit_raw, self.clock = send_enable, send_estop, emit, clock
        self._lock = threading.RLock()
        self.sent_times: deque[float] = deque(maxlen=100)   # /motor/set_command issue times (resend rate)
        def counted(fields: dict, cb) -> bool:
            issued = send_command(fields, cb)
            if issued:
                self.sent_times.append(clock())
            return issued

        self.hold = CommandHold(counted, on_stopped=self._hold_stopped, clock=clock)
        self.status: DriverStatus | None = None
        self.anchors = Anchors()
        self.live = False
        self.page = "pose"            # "advanced" sends RAW_MIT, everything else POSITION
        self.stiffness = "soft"
        self.held: str | None = None  # URDF joint name currently re-sent at 20 Hz
        self.pending: str | None = None
        self._pending_t = 0.0
        self.gui_heartbeat: float | None = None   # set by the Qt refresh; None = no Qt (tests, headless)
        self.gui_stale_s = GUI_STALE_S
        self.enabled: set[str] = set()
        self.rejected: dict[str, str] = {}
        self.mode = POSITION
        self.goal: float | None = None        # raw p the hold ramps toward
        self.p_cmd: float | None = None
        self.raw_extra = (0.0, *STIFFNESS["soft"], 0.0)   # RAW_MIT: velocity, kp, kd, torque_ff
        self.ramping = False                  # 限速中
        self.at_range_edge = False            # goal clamped by the driver's raw limits
        self.last_fields: dict | None = None  # what is being re-sent (echo)
        self._gen = 0                         # bumps on release/E-stop: late Enable replies are undone
        self._tls = threading.local()         # last_send_error is per thread: Qt and the ROS executor both send
        self.exclusive: Callable[[], str | None] = lambda: None   # pose mode (pose.py) blocks live mode: reason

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
            if self.held == joint:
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
        if not self.live:
            return "預覽模式：不送命令"
        if (other := self.exclusive()) is not None:
            return other
        if not self.status_fresh():
            age = "無" if self.status is None else f"{self.status.age(self.clock()):.1f} 秒"
            return f"沒有新鮮的 /motor_status（{age}）：不送命令"
        if self.status.estop:
            return "軟體急停已鎖住"
        if self.held is not None and self.held != joint:
            return f"一次只能一個關節出力：先按 Esc 釋放 {slot_joint(self.held)}"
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

    def confirm_enable(self, joint: str) -> str | None:
        """The operator held the per-joint confirm for 1 s: request Enable for this joint (explicit trigger)."""
        with self._lock:
            reason = self.why_not(joint)
            if reason is None and self.held == joint:
                reason = f"{slot_joint(joint)} 已在出力"
            if reason:
                self._refuse(joint, "/motor/enable", reason)
                return reason
            self.pending = joint
            self._pending_t = self.clock()
            gen = self._gen
            self._event("confirm", joint=joint, origin="GUI", success=True, message="按住 1 秒確認出力")

        def done(ok: bool, message: str) -> None:
            self._enable_result(joint, gen, ok, message)

        if not self._try_send(self._send_enable, slot_joint(joint), True, done):
            with self._lock:
                self.pending = None
            why = "service 不可用" + self.last_send_error
            self._refuse(joint, "/motor/enable", why)
            return why
        return None

    def _enable_result(self, joint: str, gen: int, ok: bool, message: str) -> None:
        with self._lock:
            if self.pending == joint and gen == self._gen:   # a late reply must not clear a newer request
                self.pending = None
            self._event("reply", joint=joint, service="/motor/enable", success=ok, message=message, origin="driver")
            if not ok:
                self.rejected[joint] = message
                # Only when the call itself failed: the request may have reached the driver. A driver refusal
                # leaves the motor disabled, and a Disable then would clear another client's target (and send FD).
                if message.startswith(TRANSPORT_FAILED) and not (gen != self._gen and self.held == joint):
                    self._disable(joint, "Enable 傳輸失敗：保險起見送 Disable")
                return
            self.enabled.add(joint)
            mv = self.status.motors.get(joint) if self.status is not None else None
            stale = gen != self._gen or not self.live or self.why_not(joint) is not None
            if stale and gen != self._gen and self.held == joint:
                return                                    # an old reply; a newer Enable already holds this joint
            if stale or mv is None or not mv.fresh:
                why = "Enable 回覆時已釋放或條件不成立" if stale else "Enable 後沒有新鮮回授"
                self._disable(joint, why)
                return
            self.rejected.pop(joint, None)
            self.held = joint
            self.mode = RAW_MIT if self.page == "advanced" else POSITION
            self.raw_extra = (0.0, *STIFFNESS["soft"], 0.0)   # no velocity/torque_ff left from an earlier hold
            self.p_cmd = mv.position                      # first command = where the motor is: no jump
            if self.goal is None:
                self.goal = mv.position
            # inside the lock: a release_all racing this reply cannot leave an orphan 20 Hz hold
            self.hold.start(slot_joint(joint), self._fields(0.0))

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
                    self._set_goal(p)
                    if final:
                        self._event("target", joint=joint, origin="GUI", success=True,
                                    message="送出目標", q_target_deg=round(math.degrees(q), 3),
                                    p_target=round(self.goal, 5), anchor=self.anchors.map.get(joint))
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
            self.raw_extra = (velocity, kp, kd, torque_ff)
            self._set_goal(p)
            self._event("target", joint=joint, origin="GUI", success=True, message="送出 Raw MIT",
                        fields=dict(zip(("position", "velocity", "kp", "kd", "torque_ff"), values)))
            return None

    def _needs_enable(self, joint: str) -> str | None:
        return None if self.held == joint else f"第一次出力前要按住 1 秒確認 {slot_joint(joint)}"

    def _set_goal(self, p: float) -> None:
        mv = self.status.motors.get(self.held) if self.status is not None and self.held else None
        self.at_range_edge = False
        if mv is not None and mv.min_position is not None and mv.max_position is not None:
            # 1e-6 rad inside: the driver's joint->raw round trip must not land 1 ulp past the limit
            clamped = min(mv.max_position - 1e-6, max(mv.min_position + 1e-6, p))
            self.at_range_edge = clamped != p
            p = clamped
        self.goal = p

    def resend_hz(self, window_s: float = 1.0) -> float:
        """Actual /motor/set_command issue rate: min(20 Hz, 1/RTT) because CommandHold waits for each reply."""
        now = self.clock()
        return sum(1 for t in list(self.sent_times) if now - t <= window_s) / window_s

    # ---- 20 Hz -----------------------------------------------------------------------------------
    def tick(self) -> None:
        with self._lock:
            now = self.clock()
            busy = self.held is not None or self.pending is not None
            if busy and self.gui_heartbeat is not None and now - self.gui_heartbeat > self.gui_stale_s:
                self.release_all(f"GUI 超過 {self.gui_stale_s:.0f} 秒沒有回應")
                return
            if self.pending is not None and now - self._pending_t > ENABLE_REPLY_TIMEOUT_S:
                joint, self.pending = self.pending, None
                self._gen += 1                            # a late success reply is undone (Disable)
                self._disable(joint, f"Enable 超過 {ENABLE_REPLY_TIMEOUT_S:.0f} 秒沒有回覆")
            if not self.status_fresh():
                if self.live or self.held:
                    self.release_all("/motor_status 超過 0.5 秒沒有更新")
                return
            joint = self.held
            if joint is not None:
                mv = self.status.motors.get(joint)
                if mv is None or not mv.fresh:
                    self._release_joint(joint, "出力中的關節回授中斷")
                elif self.mode == POSITION and joint not in self.anchors.map:
                    self._release_joint(joint, "錨點作廢，需重新對齊")
                else:
                    vmax = FOLLOW_MAX_RAD_S if mv.max_velocity is None else min(FOLLOW_MAX_RAD_S, mv.max_velocity)
                    step = vmax * TICK_S
                    err = self.goal - self.p_cmd
                    self.ramping = abs(err) > step
                    self.p_cmd = self.goal if not self.ramping else self.p_cmd + math.copysign(step, err)
                    self.hold.update(slot_joint(joint), self._fields(math.copysign(vmax, err) if self.ramping else 0.0))
        self.hold.tick()

    def _fields(self, ramp_velocity: float) -> dict:
        if self.mode == RAW_MIT:
            velocity, kp, kd, tff = self.raw_extra
        else:
            (kp, kd), velocity, tff = STIFFNESS[self.stiffness], ramp_velocity, 0.0
        self.last_fields = {"joint_name": slot_joint(self.held), "mode": self.mode, "position": self.p_cmd,
                            "velocity": velocity, "kp": kp, "kd": kd, "torque_ff": tff}
        return dict(self.last_fields)

    # ---- stopping --------------------------------------------------------------------------------
    def _hold_stopped(self, slot_name: str, reason: str) -> None:
        with self._lock:
            joint = self.held
            if joint is None or slot_joint(joint) != slot_name:
                return
            self.rejected[joint] = reason
            gui_side = reason == "service unavailable" or reason.startswith("send failed")  # CommandHold's own texts
            self._event("reply", joint=joint, service="/motor/set_command", success=False, message=reason,
                        origin="GUI" if gui_side else "driver")
            self._release_joint(joint, "保持停止，該關節改為只預覽")

    def _release_joint(self, joint: str, reason: str) -> None:
        self.hold.stop(slot_joint(joint))
        self.held = None
        self.goal = self.p_cmd = None
        self.ramping = self.at_range_edge = False
        self._disable(joint, reason)

    def _disable(self, joint: str, reason: str) -> None:
        self.enabled.discard(joint)
        self._event("disable", joint=joint, service="/motor/enable", origin="GUI", success=True, message=reason)

        def done(ok: bool, message: str) -> None:
            with self._lock:   # the driver answers success even when FD could not go out: show that as a refusal
                self._event("reply", joint=joint, service="/motor/enable(false)",
                            success=ok and FD_NOT_SENT not in message, message=message, origin="driver")

        if not self._try_send(self._send_enable, slot_joint(joint), False, done):
            self._event("reply", joint=joint, service="/motor/enable(false)", success=False,
                        message="service 不可用：Disable 沒有送出，請用實體急停或終端機確認" + self.last_send_error,
                        origin="GUI")

    def release_all(self, reason: str = "釋放（Esc）") -> None:
        """Esc, page change, window close, stale status: stop every hold, Disable every joint, back to preview."""
        with self._lock:
            self._gen += 1
            was_live = self.live
            self.live = False
            joints = set(self.enabled) | ({self.held} if self.held else set()) | (
                {self.pending} if self.pending else set())
            self.hold.stop()
            self.held = self.pending = None
            self.goal = self.p_cmd = None
            self.ramping = self.at_range_edge = False
            self.rejected.clear()          # Esc starts over; the texts stay in the reply bar and the log
            if joints or was_live:
                self._event("release", origin="GUI", success=True, message=reason)
            for joint in sorted(joints):
                self._disable(joint, reason)

    def estop(self) -> None:
        with self._lock:
            self._gen += 1
            self.hold.stop()
            self.live = False
            self.held = self.pending = None
            self.enabled.clear()
            self.goal = self.p_cmd = None
            self._event("estop", origin="GUI", success=True, message="軟體急停（F12）")

        def done(ok: bool, message: str) -> None:
            self._event("reply", service="/motor/e_stop", success=ok and FD_NOT_SENT not in message, message=message,
                        origin="driver")

        if not self._try_send(self._send_estop, True, done):
            self._event("reply", service="/motor/e_stop", success=False,
                        message="service 不可用：軟體急停沒有送出，請按實體急停" + self.last_send_error, origin="GUI")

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
