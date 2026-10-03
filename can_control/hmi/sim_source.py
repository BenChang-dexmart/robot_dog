"""Data sources for the HMI window: the common interface and a simulated driver (MOCK).

SimSource never touches ROS or CAN. Slot facts are read READ-ONLY from config/motors.json; feedback and
dynamics are invented and labelled MOCK. Reply texts are copied verbatim from the driver code paths
(mock_source.REPLY_SAMPLES, motor_node._set_enable/_set_estop/_set_safe_poll, panel_safety) so the GUI shows
the same words it will see from the real driver; the order of checks follows MitMotorRuntime.
"""

from __future__ import annotations

import json
import math
import time
from collections import deque
from pathlib import Path

from PySide6.QtCore import QObject, QTimer, Signal

from .model import DriverStatus, ImuDataView, ImuView, MotorView, urdf_joint

MOTORS_JSON = Path(__file__).resolve().parents[2] / "config" / "motors.json"
COMMAND_TIMEOUT_S = 0.35   # driver default command_timeout_sec
# MOCK calibration (direction, zero_offset) for pose mode (design note §18.2). Invented, NOT hardware values:
# /motor_status reports no calibration, so the ROS source has none and pose mode stays closed there.
MOCK_CALIBRATION = {"FR_calf": (1, -0.40)}


G = 9.80665


def mock_rpy(t: float) -> tuple[float, float, float]:
    """MOCK attitude, deg: small roll/pitch sway, yaw drifting 6 deg/s and wrapping at +-180."""
    return 1.2 + 0.3 * math.sin(t), -0.6 + 0.2 * math.cos(t / 2), (t * 6.0 + 180.0) % 360.0 - 180.0


def mock_imu_data(t: float) -> ImuDataView:
    """MOCK /imu/data consistent with mock_rpy: rates are its derivative (small-angle), accel is gravity only."""
    roll, pitch, _ = (math.radians(v) for v in mock_rpy(t))
    gyro = (0.3 * math.cos(t), -0.1 * math.sin(t / 2), 6.0)
    accel = (-G * math.sin(pitch), G * math.sin(roll) * math.cos(pitch), G * math.cos(roll) * math.cos(pitch))
    return ImuDataView(t, gyro, accel)


class BaseSource(QObject):
    """What the window needs from a driver connection. Callbacks may run on any thread."""

    status = Signal(object)        # DriverStatus
    imu = Signal(object)           # ImuView (/imu/euler)
    imu_data = Signal(object)      # ImuDataView (/imu/data)
    diagnostics = Signal(object)   # list[dict]
    label = "NONE"

    def __init__(self) -> None:
        super().__init__()
        self.error: str | None = None
        self.rtt: dict[str, deque] = {}
        self._ticker = None
        self.observer = None   # optional fn(DriverStatus) called on the source's own thread before the signal

    def set_ticker(self, fn) -> None:
        self._ticker = fn

    def _rtt(self, service: str, seconds: float) -> None:
        self.rtt.setdefault(service, deque(maxlen=200)).append(seconds)

    # every send returns False when the request could not be issued (service unavailable)
    def send_enable(self, joint: str, on: bool, cb) -> bool:
        return False

    def send_command(self, fields: dict, cb) -> bool:
        return False

    def send_estop(self, stop: bool, cb) -> bool:
        return False

    def send_poll(self, on: bool, cb) -> bool:
        return False

    def shutdown(self) -> None:
        pass


class NullSource(BaseSource):
    """ROS could not start: the window still opens, every send reports 'service 不可用'."""

    label = "ROS"

    def __init__(self, error: str) -> None:
        super().__init__()
        self.error = error


class SimSource(BaseSource):
    label = "MOCK"

    def __init__(self, *, autostart: bool = True, clock=time.monotonic) -> None:
        super().__init__()
        self.clock = clock
        self.slots = json.loads(MOTORS_JSON.read_text(encoding="utf-8"))
        self.state = {}
        for i, s in enumerate(self.slots):
            present = s.get("motor_id") is not None
            p = -0.402 if s["joint_name"] == "FR_calf" else round(-0.40 + 0.11 * i, 3)
            self.state[s["joint_name"]] = {"p": p if present else None, "v": 0.0, "tau": 0.0, "online": present,
                                           "enabled": False, "cmd": None, "cmd_t": 0.0, "silent_since": None}
        self.calibration = dict(MOCK_CALIBRATION)
        self.estop = False
        self.poll = False
        self.paused = False            # True: stop publishing /motor_status (offline state)
        self.imu_on = True             # /imu/euler
        self.imu_data_on = True        # /imu/data
        self.reply_delay_s = 0.012
        self.command_timeout_s = COMMAND_TIMEOUT_S   # the screenshot script raises it: a grab blocks Qt > 0.35 s
        self._t = clock()
        if autostart:
            self.timer = QTimer(self)
            self.timer.setInterval(20)
            self.timer.timeout.connect(self.step)
            self.timer.start()
            self.tick_timer = QTimer(self)
            self.tick_timer.setInterval(50)
            self.tick_timer.timeout.connect(lambda: self._ticker and self._ticker())
            self.tick_timer.start()

    # ---- simulated driver ------------------------------------------------------------------------
    def _slot(self, joint: str):
        found = [s for s in self.slots if s["joint_name"] == joint]
        return found[0] if len(found) == 1 else None

    def step(self) -> None:
        now = self.clock()
        dt, self._t = min(0.1, now - self._t), now
        for s in self.slots:
            st = self.state[s["joint_name"]]
            if st["p"] is None:
                continue
            if st["enabled"] and st["cmd"] and now - st["cmd_t"] > self.command_timeout_s:
                st["enabled"], st["cmd"] = False, None          # driver: stale command -> disable
            if st["enabled"] and st["cmd"]:
                c = st["cmd"]
                tau = c["kp"] * (c["position"] - st["p"]) + c["kd"] * (c["velocity"] - st["v"]) + c["torque_ff"]
                v = (c["position"] - st["p"]) * min(1.0, dt / 0.25) / max(dt, 1e-6)
                st["p"] += v * dt
                st["v"], st["tau"] = v, tau
            else:
                st["v"] = st["tau"] = 0.0
        if not self.paused:
            self.status.emit(self.snapshot(now))
            if self.imu_on:
                self.imu.emit(ImuView(now, mock_rpy(now)))
            if self.imu_data_on:
                self.imu_data.emit(mock_imu_data(now))
        if int(now) != int(now - dt):
            self.diagnostics.emit([{"name": "dexmart/motor_can", "level": 0,
                                    "message": "MOCK backend; no physical CAN access",
                                    "values": {"backend": "MOCK", "tx_policy": "RX_ONLY", "control_rate_hz": "50",
                                               "estop_latched": str(self.estop).lower(), "fd_pending_ids": "none",
                                               "scheduler_faults": "0", "rejected_commands": "0"}}])

    def snapshot(self, now: float) -> DriverStatus:
        status = DriverStatus(received=now, stamp=time.time(), backend="MOCK", interface="", tx_policy="RX_ONLY",
                              tx_authorized=False, operstate="MOCK", bus_state="MOCK", bitrate=1000000,
                              estop=self.estop, scheduler=True, rx_rate=0.0, tx_rate=0.0, rx_total=0, tx_total=0,
                              counters={k: 0 for k in ("interface_rx_packets", "interface_tx_packets",
                                                       "bus_error_count", "rx_errors", "tx_errors", "rx_dropped",
                                                       "tx_dropped")})
        for s in self.slots:
            st = self.state[s["joint_name"]]
            present = s.get("motor_id") is not None
            silent = st["silent_since"]
            fb = st["p"] is not None and (st["online"] or silent is not None)
            fresh = st["p"] is not None and st["online"]
            limits = all(s.get(k) is not None for k in ("min_position", "max_position", "max_velocity",
                                                        "max_torque", "max_kp", "max_kd"))
            cmd = st["cmd"]
            mv = MotorView(
                slot_index=s["slot_index"], joint_name=s["joint_name"], motor_id=s.get("motor_id"),
                enabled_in_config=bool(s.get("enabled_in_config")),
                state=("MOCK / UNASSIGNED" if not present else "ONLINE" if fresh and s.get("mapping_confirmed")
                       else "ONLINE / MAPPING UNCONFIRMED" if fresh else "OFFLINE"),
                online=fresh, feedback_valid=fb, feedback_stale=fb and not fresh,
                feedback_age=((now * 50.0) % 1.0) / 50.0 + 0.001 if fresh else ( (now - silent) if silent is not None else None),
                requested_enable=st["enabled"], fault=False, error_code=0 if fb else None,
                error_text="No Error" if fb else "", mode=cmd["mode"] if cmd else 0,
                position=st["p"] if fb else None, velocity=st["v"] if fb else None, torque=st["tau"] if fb else None,
                mos_temp_raw=38 if fb else None, motor_temp_raw=35 if fb else None)
            if limits:
                for k in ("min_position", "max_position", "max_velocity", "max_torque", "max_kp", "max_kd"):
                    setattr(mv, k, float(s[k]))
            if cmd:
                mv.target_position, mv.target_velocity = cmd["position"], cmd["velocity"]
                mv.target_kp, mv.target_kd, mv.target_torque_ff = cmd["kp"], cmd["kd"], cmd["torque_ff"]
            mv.mapping_confirmed = bool(s.get("mapping_confirmed"))
            if (cal := self.calibration.get(s["joint_name"])) is not None:
                mv.direction, mv.zero_offset = cal
                mv.calibrated = True
            status.motors[urdf_joint(s["joint_name"])] = mv
        return status

    def set_silent(self, joint: str, silent: bool = True) -> None:
        """MOCK: a drive stops answering (e.g. after FD with no safe poll)."""
        st = self.state[joint]
        st["online"] = not silent
        st["silent_since"] = self.clock() if silent else None

    def _reply(self, service: str, cb, ok: bool, message: str) -> bool:
        t0 = self.clock()

        def deliver() -> None:
            self._rtt(service, self.clock() - t0)
            cb(ok, message)

        if self.reply_delay_s > 0:
            QTimer.singleShot(int(self.reply_delay_s * 1000), deliver)
        else:
            deliver()
        return True

    def send_enable(self, joint: str, on: bool, cb) -> bool:
        s = self._slot(joint)
        if s is None:
            return self._reply("/motor/enable", cb, False, f"unknown or ambiguous joint_name {joint!r}")
        if s.get("motor_id") is None:
            return self._reply("/motor/enable", cb, False, f"{joint} is UNASSIGNED / NOT PRESENT")
        st = self.state[joint]
        if not on:
            st["enabled"], st["cmd"] = False, None
            if self.poll is False:
                self.set_silent(joint)        # FD released it and nothing polls: the idle drive goes quiet
            return self._reply("/motor/enable", cb, True, "Mock requested state cleared; no physical CAN frame was sent.")
        if not st["online"]:
            return self._reply("/motor/enable", cb, False, "motor is offline; fresh feedback is required")
        if self.estop:
            return self._reply("/motor/enable", cb, False, "software E-stop is latched")
        if not s.get("enabled_in_config"):
            return self._reply("/motor/enable", cb, False, "motor slot is disabled in config")
        st["enabled"] = True
        self.poll = False                     # driver stops the FD-only poll inside the lock (A1)
        return self._reply("/motor/enable", cb, True, "Enable requested; actual servo state is not reported by MIT feedback.")

    def send_command(self, fields: dict, cb) -> bool:
        joint = fields["joint_name"]
        s = self._slot(joint)
        if s is None:
            return self._reply("/motor/set_command", cb, False, f"unknown or ambiguous joint_name {joint!r}")
        if s.get("motor_id") is None:
            return self._reply("/motor/set_command", cb, False, f"{joint} is UNASSIGNED / NOT PRESENT")
        st = self.state[joint]
        checks = [
            (self.estop, "software E-stop is latched"),
            (not s.get("enabled_in_config"), "motor slot is disabled in config"),
            (not st["online"], "motor is offline"),
            (not st["enabled"], "Enable is not requested"),
        ]
        for name, value in (("max_velocity", abs(fields["velocity"])), ("max_torque", abs(fields["torque_ff"])),
                            ("max_kp", fields["kp"]), ("max_kd", fields["kd"])):
            limit = s.get(name)
            checks.append((limit is None, f"{name} has not been configured"))
            checks.append((limit is not None and value > limit, f"{name} safety limit exceeded"))
        lo, hi = s.get("min_position"), s.get("max_position")
        checks.append((lo is None or hi is None, "position safety range has not been configured"))
        checks.append((lo is not None and hi is not None and not lo <= fields["position"] <= hi,
                       "position safety limit exceeded"))
        for failed, message in checks:
            if failed:
                return self._reply("/motor/set_command", cb, False, message)
        st["cmd"], st["cmd_t"] = dict(fields), self.clock()
        return self._reply("/motor/set_command", cb, True, "Command validated and staged for the cyclic scheduler.")

    def send_estop(self, stop: bool, cb) -> bool:
        if stop:
            self.estop = True
            for st in self.state.values():
                st["enabled"], st["cmd"] = False, None
            return self._reply("/motor/e_stop", cb, True,
                               "Mock software E-stop latched and targets cleared; no physical CAN frame was sent.")
        self.estop = False
        return self._reply("/motor/e_stop", cb, True, "Software E-stop reset; motors remain disabled.")

    def send_poll(self, on: bool, cb) -> bool:
        self.poll = on
        if on:
            for joint, st in self.state.items():
                if st["p"] is not None:
                    self.set_silent(joint, False)
            return self._reply("/motor/safe_feedback_poll", cb, True,
                               "Safe disabled polling active at 5 Hz per known motor; FD only.")
        return self._reply("/motor/safe_feedback_poll", cb, True, "Safe disabled polling stopped.")
