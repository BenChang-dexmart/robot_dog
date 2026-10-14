"""Primary ROS 2 operator GUI; this process never opens a CAN socket."""

from __future__ import annotations

import math
import signal
import sys
import threading
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from dexmart_msgs.msg import MotorCommand, MotorStatusArray
from dexmart_msgs.srv import (
    DiscoverMotors,
    SetEStop,
    SetMotorCommand,
    SetMotorEnable,
    SetMotorMapping,
    SetSafePoll,
)
from geometry_msgs.msg import Vector3Stamped
from PySide6.QtCore import QObject, QTimer, Qt, Signal
from PySide6.QtGui import QColor, QFont
from PySide6.QtWidgets import (
    QApplication,
    QComboBox,
    QDoubleSpinBox,
    QFormLayout,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, JointState

from .command_hold import CommandHold

# A held command is re-sent well inside the driver's command_timeout_sec (0.35 s). The driver's default
# command_timeout_action "hold" keeps a joint under torque after a stale command, so this GUI releases a joint
# itself with /motor/enable false (bridge.release_joint) when it stops commanding it because of a GUI-side failure
# (service unavailable). A driver rejection only stops the re-sending (see _hold_stopped).
HOLD_RESEND_PERIOD_S = 0.05
# A one-shot Apply (no hold) is released after the old driver timeout, as the driver did before "hold" became the default.
ONE_SHOT_RELEASE_S = 0.35


ZH = {
    "ROS 2 Quadruped Commissioning": "ROS 2 四足機器狗調試介面",
    "ROS 2 MODE — drivers own CAN": "ROS 2 模式 — CAN 由 Driver 管理",
    "ROS Graph": "ROS 節點狀態",
    "Motor CAN": "馬達 CAN",
    "IMU CAN": "IMU CAN",
    "E-stop": "軟體急停",
    "Motor Overview": "馬達總覽",
    "Selected Motor": "馬達控制",
    "Mapping / Commissioning": "ID 對應 / 調試",
    "HI14 IMU": "HI14 IMU",
    "Diagnostics": "系統診斷",
    "Slot": "槽位",
    "Joint": "關節",
    "Motor ID": "馬達 ID",
    "State": "狀態",
    "Requested": "啟用要求",
    "Actual Servo": "伺服器實際狀態",
    "UNKNOWN": "未知",
    "UNKNOWN · MIT feedback does not report enable": "未知 · MIT 回饋未提供啟用狀態",
    "Position (rad)": "位置 (rad)",
    "Velocity (rad/s)": "速度 (rad/s)",
    "Torque (Nm)": "扭矩 (Nm)",
    "MOS NTC Raw": "MOS NTC 原始值",
    "Motor NTC Raw": "馬達 NTC 原始值",
    "Error": "錯誤",
    "Age (ms)": "回饋時間差 (ms)",
    "Mode": "模式",
    "Position Target (rad)": "位置目標 (rad)",
    "Velocity Target (rad/s)": "速度目標 (rad/s)",
    "Kp": "Kp",
    "Kd": "Kd",
    "Torque FF (Nm)": "扭矩前饋 (Nm)",
    "Enable": "啟用",
    "Disable": "停用",
    "Apply Command": "套用命令",
    "Use Current Position": "使用目前位置",
    "Hold Command (20 Hz)": "保持命令（20 Hz 重送）",
    "Software E-STOP": "軟體急停",
    "Reset E-STOP": "重置急停",
    "Discover Motors (FD only)": "探測馬達（僅 FD）",
    "Start Safe Poll (FD only)": "開始安全輪詢（僅 FD）",
    "Stop Safe Poll": "停止安全輪詢",
    "Physical joint mapping is not inferred. Move one joint by hand with motors disabled, compare live position Δ, then assign the detected ID. Saving changes only the local JSON mapping.": "不會自動推定關節對應。馬達停用時手動移動單一關節，比對位置變化 Δ，再指派偵測到的 ID。儲存只修改本機 JSON 對應。",
    "Joint Slot": "關節槽位",
    "Joint Name": "關節名稱",
    "Detected ID": "已偵測 ID",
    "Assign / Save Mapping": "指派並儲存對應",
    "Detected Motors": "已偵測馬達",
    "ΔP (rad)": "位置變化 ΔP (rad)",
    "Feedback age": "回饋時間差",
    "Acceleration": "加速度",
    "Angular velocity": "角速度",
    "Euler XYZ (deg)": "Euler XYZ (度)",
    "Quaternion WXYZ": "四元數 WXYZ",
    "Quaternion norm": "四元數範數",
    "ROS /imu/data age": "ROS /imu/data 時間差",
    "Frame ID": "Frame ID",
    "No direct CAN socket is opened by this GUI. Commands go through ROS services to the safety-gated driver.": "此 GUI 不會直接開啟 CAN socket。命令經 ROS service 進入含安全互鎖的 Driver。",
    "No physical E-stop substitute": "不能取代實體急停",
    "Software E-stop sends best-effort disable requests through the motor driver. It is not a physical emergency stop.": "軟體急停會透過馬達 Driver 儘力要求停用，不能取代實體急停。",
    "OFFLINE": "離線",
    "ONLINE": "在線",
    "UNASSIGNED / NOT PRESENT": "未指派 / 尚未安裝",
    "NORMAL": "正常",
    "Enable blocked": "啟用遭阻擋",
    "E-stop latched or no fresh driver status: press Reset E-STOP": "急停已鎖住或沒有新的 driver 狀態：請按「重置急停」",
    "TX policy is not MOTION or TX is not authorized": "傳輸政策不是 MOTION，或 TX 未授權",
    "no motor ID is assigned to this slot": "此槽尚未指派馬達 ID",
    "this slot is not enabled in config": "此槽在設定檔中未啟用",
    "no fresh feedback: start Safe Poll in the Mapping tab": "沒有新的回授：請在「ID 對應 / 調試」分頁開始安全輪詢",
    "motor fault latched": "馬達故障已鎖住",
    "Unassign motor": "取消馬達指派",
    "This removes the motor ID from the slot and rewrites config/motors.json. Continue?": "這會移除此槽的馬達 ID，並改寫 config/motors.json。要繼續嗎？",
    "Enable is a separate operator action. Position mode starts from the current feedback position.": "Enable 是獨立的操作員動作。Position 模式從目前回授位置開始。",
    "Command blocked": "命令遭阻擋",
    "Service unavailable": "ROS service 尚未就緒",
    "ROS 2 MODE — MOCK / OFFLINE": "ROS 2 模式 — 模擬 / 離線",
    "ROS 2 MODE — REAL CAN · RX ONLY / MOTION LOCKED": "ROS 2 模式 — 真實 CAN · 僅接收 / 動作鎖定",
    "ROS 2 MODE — REAL CAN · FD ONLY / MOTION LOCKED": "ROS 2 模式 — 真實 CAN · 僅 FD / 動作鎖定",
    "ROS 2 MODE — REAL CAN · MOTION TX POLICY ENABLED": "ROS 2 模式 — 真實 CAN · 動作傳輸政策已開啟",
}


# Visual theme only: one cool-gray family, one accent, semantic ok/warn/danger.
# Widgets pick a semantic colour through the dynamic "tone" property.
UI_FONTS = ["Ubuntu Sans", "Noto Sans CJK TC", "Noto Sans", "DejaVu Sans"]
MONO_FONTS = ["Ubuntu Sans Mono", "Noto Sans Mono CJK TC", "DejaVu Sans Mono"]
TONE_COLORS = {
    "ok": "#1e7a4d",
    "warn": "#9a6208",
    "danger": "#b4232b",
    "muted": "#7a8894",
}
THEME = """
QMainWindow, QWidget#central { background: #f2f4f6; }
QWidget { color: #1b2631; font-size: 13px; }
QLabel#title { font-size: 21px; font-weight: 600; color: #1b2631; letter-spacing: -0.3px; }
QLabel#subtitle { color: #5f6f7d; }
QLabel#modeBadge {
    font-weight: 600; padding: 5px 10px; border-radius: 4px;
    background: #e6ebef; color: #34454f; border: 1px solid #d3dbe1;
}
QLabel#modeBadge[tone="warn"] { background: #fbf1dd; color: #7a4d05; border-color: #ecd3a0; }
QLabel#modeBadge[tone="danger"] { background: #fbe7e8; color: #8f1a21; border-color: #efb9bc; }
QLabel#notice {
    background: #fbf5e6; color: #5c4a1f; border-left: 3px solid #c99a3b;
    padding: 7px 10px; border-radius: 2px;
}
QFrame#tile { background: #ffffff; border: 1px solid #dfe4e9; border-radius: 6px; }
QLabel#tileCaption { color: #5f6f7d; font-size: 11px; font-weight: 500; letter-spacing: 0.4px; }
QLabel#tileValue { font-weight: 600; }
QLabel[tone="ok"] { color: #1e7a4d; }
QLabel[tone="warn"] { color: #9a6208; }
QLabel[tone="danger"] { color: #b4232b; font-weight: 700; }
QLabel[tone="muted"] { color: #7a8894; }
QLabel#hint { color: #5f6f7d; }
QTabWidget::pane { border: 1px solid #dfe4e9; border-radius: 6px; background: #ffffff; top: -1px; }
QTabBar::tab {
    background: transparent; color: #5f6f7d; padding: 7px 14px; margin-right: 2px;
    border: 1px solid transparent; border-bottom: none;
    border-top-left-radius: 5px; border-top-right-radius: 5px;
}
QTabBar::tab:hover { color: #1b2631; background: #e8ecf0; }
QTabBar::tab:selected { color: #1b2631; background: #ffffff; border-color: #dfe4e9; font-weight: 600; }
QGroupBox {
    font-weight: 600; border: 1px solid #e3e8ec; border-radius: 6px;
    margin-top: 14px; padding: 12px 10px 10px 10px; background: #fbfcfd;
}
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; color: #34454f; }
QTableWidget {
    background: #ffffff; alternate-background-color: #f7f9fa; border: 1px solid #e3e8ec;
    border-radius: 4px; gridline-color: #edf0f3;
    selection-background-color: #dcebf2; selection-color: #1b2631;
}
QHeaderView::section {
    background: #f2f4f6; color: #5f6f7d; font-weight: 600; font-size: 12px;
    padding: 6px 8px; border: none; border-bottom: 1px solid #dfe4e9; border-right: 1px solid #edf0f3;
}
QPushButton {
    background: #ffffff; border: 1px solid #c9d2d9; border-radius: 5px; padding: 7px 14px;
    font-weight: 500;
}
QPushButton:hover { background: #eef2f5; border-color: #aeb9c2; }
QPushButton:pressed { background: #e2e8ed; padding-top: 8px; padding-bottom: 6px; }
QPushButton:focus { border: 2px solid #2f6f8f; padding: 6px 13px; }
QPushButton:disabled { background: #f2f4f6; color: #a3aeb7; border-color: #e1e6ea; }
QPushButton[kind="primary"] { background: #2f6f8f; color: #ffffff; border-color: #2f6f8f; }
QPushButton[kind="primary"]:hover { background: #285f7b; }
QPushButton[kind="primary"]:pressed { background: #214f67; }
QPushButton[kind="primary"]:disabled { background: #dfe6eb; color: #9aa8b2; border-color: #dfe6eb; }
QPushButton#estop {
    background: #b4232b; color: #ffffff; border: 1px solid #9a1d24; font-weight: 700;
    font-size: 14px; padding: 11px 22px; letter-spacing: 0.3px;
}
QPushButton#estop:hover { background: #9e1e25; }
QPushButton#estop:pressed { background: #86181e; padding-top: 12px; padding-bottom: 10px; }
QPushButton#estop:focus { border: 2px solid #1b2631; padding: 10px 21px; }
QComboBox, QDoubleSpinBox { min-height: 24px; background: #ffffff; color: #1b2631; }
QComboBox:disabled, QDoubleSpinBox:disabled { background: #e9edf0; color: #9aa8b2; }
QComboBox QAbstractItemView {
    background: #ffffff; color: #1b2631; selection-background-color: #cfe3ec; selection-color: #1b2631;
}
QLineEdit {
    background: #ffffff; border: 1px solid #c9d2d9; border-radius: 4px; padding: 4px 6px;
    min-height: 18px; selection-background-color: #cfe3ec; selection-color: #1b2631;
}
QLineEdit:hover { border-color: #aeb9c2; }
QLineEdit:focus { border: 1px solid #2f6f8f; }
QFrame#footer { background: #ffffff; border-top: 1px solid #dfe4e9; }
"""


def _set_tone(widget: QWidget, tone: str | None) -> None:
    """Apply a semantic QSS tone ("ok", "warn", "danger", "muted" or None)."""
    if widget.property("tone") == tone:
        return
    widget.setProperty("tone", tone)
    widget.style().unpolish(widget)
    widget.style().polish(widget)


def _mono_font(point_delta: int = 0) -> QFont:
    font = QFont()
    font.setFamilies(MONO_FONTS)
    font.setStyleHint(QFont.StyleHint.Monospace)
    if point_delta:
        font.setPointSize(max(6, font.pointSize() + point_delta))
    return font


class GuiSignals(QObject):
    motor_status = Signal(object)
    joint_state = Signal(object)
    imu = Signal(object)
    euler = Signal(object)
    diagnostics = Signal(object)
    service_result = Signal(str, bool, str)


class RosGuiBridge(Node):
    """ROS-only UI bridge. It contains no SocketCAN transport or CAN TX code."""

    def __init__(self, signals: GuiSignals) -> None:
        super().__init__("dexmart_ros_gui")
        self.signals = signals
        self.create_subscription(MotorStatusArray, "/motor_status", self._motor_cb, 10)
        self.create_subscription(JointState, "/joint_states", self._joint_cb, 10)
        self.create_subscription(Imu, "/imu/data", self._imu_cb, 10)
        self.create_subscription(Vector3Stamped, "/imu/euler", self._euler_cb, 10)
        self.create_subscription(DiagnosticArray, "/diagnostics", self._diagnostics_cb, 10)
        self.enable_client = self.create_client(SetMotorEnable, "/motor/enable")
        self.command_client = self.create_client(SetMotorCommand, "/motor/set_command")
        self.estop_client = self.create_client(SetEStop, "/motor/e_stop")
        self.discovery_client = self.create_client(DiscoverMotors, "/motor/discover")
        self.poll_client = self.create_client(SetSafePoll, "/motor/safe_feedback_poll")
        self.mapping_client = self.create_client(SetMotorMapping, "/motor/set_mapping")
        # Runs on the ROS executor thread, independent of the Qt event loop.
        self._hold = CommandHold(self._send_hold, on_stopped=self._hold_stopped)
        self.create_timer(HOLD_RESEND_PERIOD_S, self._hold.tick)

    def _motor_cb(self, message: MotorStatusArray) -> None:
        data = {
            "backend": message.backend,
            "interface": message.bus_interface,
            "tx_policy": message.tx_policy,
            "tx_authorized": message.tx_authorized,
            "operstate": message.interface_operstate,
            "bus_state": message.bus_state,
            "bitrate": message.bitrate,
            "interface_rx_packets": message.interface_rx_packets,
            "interface_tx_packets": message.interface_tx_packets,
            "bus_error_count": message.bus_error_count,
            "estop": message.estop_latched,
            "scheduler": message.scheduler_running,
            "configured_count": message.configured_count,
            "online_count": message.online_count,
            "fault_count": message.fault_count,
            "rx_rate": message.rx_rate_hz,
            "tx_rate": message.tx_rate_hz,
            "rx_total": message.rx_total,
            "tx_total": message.tx_total,
            "rx_errors": message.rx_errors,
            "tx_errors": message.tx_errors,
            "rx_dropped": message.rx_dropped,
            "tx_dropped": message.tx_dropped,
            "motors": [{
                "slot": item.slot_index,
                "joint": item.joint_name,
                "id": item.motor_id,
                "assigned": item.assigned,
                "config_enabled": item.enabled_in_config,
                "limits_configured": item.safety_limits_configured,
                "min_position": item.min_position,
                "max_position": item.max_position,
                "max_velocity": item.max_velocity,
                "max_torque": item.max_torque,
                "max_kp": item.max_kp,
                "max_kd": item.max_kd,
                "state": item.state,
                "online": item.online,
                "feedback_valid": item.feedback_valid,
                "feedback_stale": item.feedback_stale,
                "age": item.feedback_age_sec,
                "position": item.position_rad,
                "delta": item.position_delta_rad,
                "velocity": item.velocity_rad_s,
                "torque": item.torque_nm,
                "mos": item.mos_temp_raw,
                "motor_temp": item.motor_temp_raw,
                "error_code": item.error_code,
                "error": item.error_text,
                "fault": item.fault_latched,
                "requested": item.requested_enable,
                "actual_known": item.actual_enable_known,
                "actual_enabled": item.actual_enabled,
                "mode": item.mode,
                "target_position": item.target_position,
                "target_velocity": item.target_velocity,
                "target_kp": item.target_kp,
                "target_kd": item.target_kd,
                "target_torque_ff": item.target_torque_ff,
            } for item in message.motors],
        }
        self.signals.motor_status.emit(data)

    def _joint_cb(self, message: JointState) -> None:
        self.signals.joint_state.emit({
            "stamp": message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
            "name": list(message.name),
            "position": list(message.position),
            "velocity": list(message.velocity),
            "effort": list(message.effort),
        })

    def _imu_cb(self, message: Imu) -> None:
        self.signals.imu.emit({
            "stamp": message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
            "frame_id": message.header.frame_id,
            "q_xyzw": (message.orientation.x, message.orientation.y,
                       message.orientation.z, message.orientation.w),
            "gyro_rad_s": (message.angular_velocity.x, message.angular_velocity.y,
                           message.angular_velocity.z),
            "accel_m_s2": (message.linear_acceleration.x, message.linear_acceleration.y,
                           message.linear_acceleration.z),
        })

    def _euler_cb(self, message: Vector3Stamped) -> None:
        self.signals.euler.emit((message.vector.x, message.vector.y, message.vector.z))

    def _diagnostics_cb(self, message: DiagnosticArray) -> None:
        self.signals.diagnostics.emit([{
            "name": item.name,
            "level": item.level,
            "message": item.message,
            "values": {kv.key: kv.value for kv in item.values},
        } for item in message.status])

    def enable_motor(self, joint: str, enabled: bool) -> None:
        if not self.enable_client.service_is_ready():
            self.signals.service_result.emit("enable", False, ZH["Service unavailable"])
            return
        if not enabled:
            self._hold.stop(joint)
        request = SetMotorEnable.Request()
        request.joint_name = joint
        request.enable = enabled
        self._watch("enable", self.enable_client.call_async(request))

    @staticmethod
    def _command_request(fields: dict) -> SetMotorCommand.Request:
        request = SetMotorCommand.Request()
        request.command = MotorCommand()
        for key, value in fields.items():
            setattr(request.command, key, value)
        return request

    def set_command(self, fields: dict) -> bool:
        if not self.command_client.service_is_ready():
            self.signals.service_result.emit("command", False, ZH["Service unavailable"])
            return False
        self._watch("command", self.command_client.call_async(self._command_request(fields)))
        return True

    def start_hold(self, fields: dict) -> None:
        """Re-send this command at 20 Hz until stop_hold, a rejection or a lost service."""

        self._hold.start(fields["joint_name"], fields)

    def update_hold(self, fields: dict) -> bool:
        return self._hold.update(fields["joint_name"], fields)

    def stop_hold(self, joint: str | None = None) -> None:
        self._hold.stop(joint)

    def is_holding(self, joint: str) -> bool:
        return self._hold.is_holding(joint)

    def _send_hold(self, fields: dict, on_result) -> bool:
        if not self.command_client.service_is_ready():
            return False
        future = self.command_client.call_async(self._command_request(fields))

        def finish(done_future) -> None:
            try:
                response = done_future.result()
                on_result(bool(response.success), str(response.message))
            except Exception as exc:
                on_result(False, f"send failed: {exc}")   # a transport failure, not a driver refusal (see _hold_stopped)

        future.add_done_callback(finish)
        return True

    def _hold_stopped(self, joint: str, reason: str) -> None:
        gui_side = reason == "service unavailable" or reason.startswith("send failed")  # CommandHold's own texts
        if not gui_side:
            # The driver refused the command: stop re-sending only. No Disable, so a loaded joint is not dropped.
            self.signals.service_result.emit(
                "hold", False,
                f"{joint}: GUI stopped re-sending — {reason}; the driver keeps holding the last position until Disable (command_timeout_action=hold)",
            )
            return
        self.signals.service_result.emit("hold", False, f"{joint}: hold released — {reason}")
        self.release_joint(joint)

    def holding(self) -> tuple[str, ...]:
        return self._hold.holding()

    def release_joint(self, joint: str) -> None:
        """Explicit Disable for a joint this GUI stopped commanding. Never blocks; a missing service is reported."""

        if not self.enable_client.service_is_ready():
            self.signals.service_result.emit("enable", False, ZH["Service unavailable"])
            return
        request = SetMotorEnable.Request()
        request.joint_name = joint
        request.enable = False
        self._watch("enable", self.enable_client.call_async(request))

    def set_estop(self, stop: bool) -> None:
        if stop:
            self._hold.stop()
        if not self.estop_client.service_is_ready():
            self.signals.service_result.emit("estop", False, ZH["Service unavailable"])
            return
        request = SetEStop.Request()
        request.stop = stop
        self._watch("estop", self.estop_client.call_async(request))

    def discover(self) -> None:
        if not self.discovery_client.service_is_ready():
            self.signals.service_result.emit("discovery", False, ZH["Service unavailable"])
            return
        self._watch("discovery", self.discovery_client.call_async(DiscoverMotors.Request()))

    def safe_poll(self, enabled: bool) -> None:
        if not self.poll_client.service_is_ready():
            self.signals.service_result.emit("poll", False, ZH["Service unavailable"])
            return
        request = SetSafePoll.Request()
        request.enable = enabled
        self._watch("poll", self.poll_client.call_async(request))

    def set_mapping(self, slot: int, motor_id: int, joint_name: str) -> None:
        if not self.mapping_client.service_is_ready():
            self.signals.service_result.emit("mapping", False, ZH["Service unavailable"])
            return
        request = SetMotorMapping.Request()
        request.slot_index = slot
        request.motor_id = motor_id
        request.joint_name = joint_name
        self._watch("mapping", self.mapping_client.call_async(request))

    def _watch(self, name: str, future) -> None:
        def finish(done_future):
            try:
                response = done_future.result()
                self.signals.service_result.emit(name, bool(response.success), str(response.message))
            except Exception as exc:
                self.signals.service_result.emit(name, False, str(exc))
        future.add_done_callback(finish)


class RosCommissioningWindow(QMainWindow):
    """Operator-facing 12-slot ROS 2 view with no direct hardware path."""

    def __init__(self, bridge: RosGuiBridge, signals: GuiSignals) -> None:
        super().__init__()
        self.bridge = bridge
        self.signals = signals
        self.language = "en"
        self._backend_banner = "ROS 2 MODE — drivers own CAN"
        self.motor_data: dict[int, dict] = {}
        self.detected_data: dict[int, dict] = {}
        self._latest_motor_status: dict | None = None
        self.joint_data: dict[str, tuple[float, float, float]] = {}
        # One-shot Apply: releases its joint ONE_SHOT_RELEASE_S later unless a hold or a newer Apply takes over.
        self._one_shot_timer = QTimer(self)
        self._one_shot_timer.setSingleShot(True)
        self._one_shot_timer.timeout.connect(self._one_shot_expired)
        self._one_shot_joint: str | None = None
        self.diagnostic_data: dict[str, dict] = {}
        self.imu_data: dict | None = None
        self.euler_data = None
        self.imu_rx_time: float | None = None
        self.motor_rx_time: float | None = None
        self._estop_state = True
        self._backend_name = "MOCK"
        self._tx_policy = "MOCK"
        self._tx_authorized = False
        self.selected_slot = 1
        self._auto_selected = False
        self._building = True
        self._make_ui()
        self.signals.motor_status.connect(self._on_motor_status)
        self.signals.joint_state.connect(self._on_joint_state)
        self.signals.imu.connect(self._on_imu)
        self.signals.euler.connect(self._on_euler)
        self.signals.diagnostics.connect(self._on_diagnostics)
        self.signals.service_result.connect(self._on_service_result)
        self._building = False
        self._ui_refresh_timer = QTimer(self)
        self._ui_refresh_timer.setSingleShot(True)
        self._ui_refresh_timer.setInterval(100)
        self._ui_refresh_timer.timeout.connect(self._refresh_live_views)
        self._refresh_all()
        self._age_timer = self.startTimer(250)

    # Position, velocity, torque, MOS NTC and age columns of the overview table.
    _NUMERIC_COLUMNS = frozenset({6, 7, 8, 9, 11})
    _DEFAULT_NOTICE = "Enable is a separate operator action. Position mode starts from the current feedback position."

    def _t(self, text: str) -> str:
        return ZH.get(text, text) if self.language == "zh" else text

    def _make_ui(self) -> None:
        self.setWindowTitle("ROS 2 Quadruped Commissioning")
        self.resize(1420, 920)
        ui_font = QFont()
        ui_font.setFamilies(UI_FONTS)
        self.setFont(ui_font)
        self.setStyleSheet(THEME)
        central = QWidget()
        central.setObjectName("central")
        outer = QVBoxLayout(central)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)
        body = QWidget()
        root = QVBoxLayout(body)
        root.setContentsMargins(18, 14, 18, 12)
        root.setSpacing(10)
        outer.addWidget(body, 1)

        title_row = QHBoxLayout()
        title_row.setSpacing(10)
        title = QLabel("ROS 2 Quadruped Commissioning")
        title.setObjectName("title")
        title_row.addWidget(title)
        title_row.addStretch(1)
        self.badge = QLabel("ROS 2 MODE — drivers own CAN")
        self.badge.setObjectName("modeBadge")
        title_row.addWidget(self.badge)
        language_label = QLabel("Language / 語言")
        language_label.setObjectName("subtitle")
        title_row.addSpacing(8)
        title_row.addWidget(language_label)
        self.language_combo = QComboBox()
        self.language_combo.addItem("English", "en")
        self.language_combo.addItem("繁體中文", "zh")
        self.language_combo.currentIndexChanged.connect(self._language_changed)
        title_row.addWidget(self.language_combo)
        root.addLayout(title_row)
        self.notice = QLabel(self._t("No direct CAN socket is opened by this GUI. Commands go through ROS services to the safety-gated driver."))
        self.notice.setObjectName("notice")
        self.notice.setWordWrap(True)
        root.addWidget(self.notice)

        status_row = QHBoxLayout()
        status_row.setSpacing(8)
        self.system_values: dict[str, QLabel] = {}
        self.system_captions: dict[str, QLabel] = {}
        for key, stretch in (("ROS Graph", 2), ("Motor CAN", 5), ("IMU CAN", 4), ("E-stop", 2)):
            tile = QFrame()
            tile.setObjectName("tile")
            tile_layout = QVBoxLayout(tile)
            tile_layout.setContentsMargins(12, 8, 12, 9)
            tile_layout.setSpacing(3)
            name = QLabel(self._t(key))
            name.setObjectName("tileCaption")
            value = QLabel("WAITING")
            value.setObjectName("tileValue")
            value.setWordWrap(True)
            value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            _set_tone(value, "muted")
            self.system_values[key] = value
            self.system_captions[key] = name
            tile_layout.addWidget(name)
            tile_layout.addWidget(value)
            tile_layout.addStretch(1)
            status_row.addWidget(tile, stretch)
        root.addLayout(status_row)

        self.tabs = QTabWidget()
        self.tabs.setDocumentMode(False)
        root.addWidget(self.tabs, 1)
        self._build_overview_tab()
        self._build_motor_tab()
        self._build_mapping_tab()
        self._build_imu_tab()
        self._build_diagnostics_tab()

        footer = QFrame()
        footer.setObjectName("footer")
        bottom = QHBoxLayout(footer)
        bottom.setContentsMargins(18, 10, 18, 12)
        bottom.setSpacing(10)
        self.estop_button = QPushButton(self._t("Software E-STOP"))
        self.estop_button.setObjectName("estop")
        self.estop_button.setMinimumWidth(190)
        self.estop_button.clicked.connect(self._request_estop)
        self.reset_estop_button = QPushButton(self._t("Reset E-STOP"))
        self.reset_estop_button.clicked.connect(lambda: self.bridge.set_estop(False))
        self.event_label = QLabel("ROS 2 GUI idle")
        self.event_label.setWordWrap(True)
        self.event_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        _set_tone(self.event_label, "muted")
        bottom.addWidget(self.estop_button)
        bottom.addWidget(self.reset_estop_button)
        bottom.addSpacing(8)
        bottom.addWidget(self.event_label, 1)
        outer.addWidget(footer)
        self.setCentralWidget(central)

    def _build_overview_tab(self) -> None:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(14, 12, 14, 14)
        layout.setSpacing(8)
        self.overview_help = QLabel("12 configured slots; unassigned/missing units are not shown as faults.")
        self.overview_help.setObjectName("hint")
        layout.addWidget(self.overview_help)
        self.motor_table = QTableWidget(12, 12)
        self._set_motor_table_headers()
        self._style_table(self.motor_table)
        header = self.motor_table.horizontalHeader()
        header.setStretchLastSection(False)
        header.setSectionResizeMode(10, header.ResizeMode.Stretch)
        for column in (5, 9, 11):
            header.setSectionResizeMode(column, header.ResizeMode.ResizeToContents)
        self.motor_table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.motor_table.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
        self.motor_table.currentCellChanged.connect(self._selected_row_changed)
        layout.addWidget(self.motor_table)
        self.tabs.addTab(page, self._t("Motor Overview"))

    def _build_motor_tab(self) -> None:
        page = QWidget()
        page_layout = QHBoxLayout(page)
        page_layout.setContentsMargins(14, 6, 14, 14)
        page_layout.setSpacing(14)
        layout = QVBoxLayout()
        layout.setSpacing(10)
        self.motor_detail_group = QGroupBox(self._t("Selected Motor"))
        form = QFormLayout(self.motor_detail_group)
        form.setHorizontalSpacing(18)
        form.setVerticalSpacing(7)
        self.selected_values: dict[str, QLabel] = {}
        for key, label in (("joint", "Joint"), ("motor_id", "Motor ID"), ("state", "State"),
                           ("actual_servo", "Actual Servo"),
                           ("age", "Feedback age"), ("position", "Position (rad)"),
                           ("position_deg", "Position (deg)"), ("velocity", "Velocity (rad/s)"),
                           ("torque", "Torque (Nm)"), ("mos", "MOS NTC Raw"),
                           ("motor_temp", "Motor NTC Raw"), ("error", "Error"),
                           ("limits", "Configured safety limits")):
            value = QLabel("--")
            value.setFont(_mono_font())
            value.setWordWrap(True)
            value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            self.selected_values[key] = value
            form.addRow(self._t(label), value)
        layout.addWidget(self.motor_detail_group)
        layout.addStretch(1)
        page_layout.addLayout(layout, 3)

        command_column = QVBoxLayout()
        command_column.setSpacing(10)
        command_group = QGroupBox(self._t("ROS Motor Command"))
        command_form = QFormLayout(command_group)
        command_form.setHorizontalSpacing(18)
        command_form.setVerticalSpacing(8)
        self.mode_combo = QComboBox()
        for label, value in (("Disabled", MotorCommand.DISABLED),
                             ("Position", MotorCommand.POSITION),
                             ("Velocity", MotorCommand.VELOCITY),
                             ("Raw MIT", MotorCommand.RAW_MIT)):
            self.mode_combo.addItem(label, value)
        self.mode_combo.currentIndexChanged.connect(self._mode_changed)
        command_form.addRow(self._t("Mode"), self.mode_combo)
        self.command_inputs: dict[str, QDoubleSpinBox] = {}
        for key, label, bounds, step in (
            ("position", "Position Target (rad)", (-12.5, 12.5), 0.05),
            ("velocity", "Velocity Target (rad/s)", (-65.0, 65.0), 0.05),
            ("kp", "Kp", (0.0, 500.0), 0.1),
            ("kd", "Kd", (0.0, 5.0), 0.05),
            ("torque_ff", "Torque FF (Nm)", (-18.0, 18.0), 0.05),
        ):
            spin = QDoubleSpinBox()
            spin.setRange(*bounds)
            spin.setDecimals(3)
            spin.setSingleStep(step)
            spin.setKeyboardTracking(False)
            spin.setFont(_mono_font())
            spin.setAlignment(Qt.AlignmentFlag.AlignRight)
            self.command_inputs[key] = spin
            command_form.addRow(self._t(label), spin)
        command_column.addWidget(command_group)
        controls = QGridLayout()
        controls.setHorizontalSpacing(8)
        controls.setVerticalSpacing(8)
        self.enable_button = QPushButton(self._t("Enable"))
        self.disable_button = QPushButton(self._t("Disable"))
        self.apply_button = QPushButton(self._t("Apply Command"))
        self.current_position_button = QPushButton(self._t("Use Current Position"))
        self.hold_button = QPushButton(self._t("Hold Command (20 Hz)"))
        self.hold_button.setCheckable(True)
        self.enable_button.setProperty("kind", "primary")
        self.apply_button.setProperty("kind", "primary")
        self.enable_button.clicked.connect(lambda: self._set_enabled(True))
        self.disable_button.clicked.connect(lambda: self._set_enabled(False))
        self.apply_button.clicked.connect(self._apply_command)
        self.current_position_button.clicked.connect(self._use_current_position)
        self.hold_button.toggled.connect(self._toggle_hold)
        for i, button in enumerate((self.enable_button, self.disable_button,
                                    self.apply_button, self.current_position_button)):
            controls.addWidget(button, i // 2, i % 2)
        controls.addWidget(self.hold_button, 2, 0, 1, 2)
        command_column.addLayout(controls)
        self.motion_notice = QLabel(self._DEFAULT_NOTICE)
        self.motion_notice.setObjectName("hint")
        self.motion_notice.setWordWrap(True)
        command_column.addWidget(self.motion_notice)
        command_column.addStretch(1)
        page_layout.addLayout(command_column, 2)
        self.tabs.addTab(page, self._t("Selected Motor"))

    def _build_mapping_tab(self) -> None:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(14, 12, 14, 14)
        layout.setSpacing(10)
        self.mapping_help = QLabel(self._t("Physical joint mapping is not inferred. Move one joint by hand with motors disabled, compare live position Δ, then assign the detected ID. Saving changes only the local JSON mapping."))
        self.mapping_help.setObjectName("hint")
        self.mapping_help.setWordWrap(True)
        layout.addWidget(self.mapping_help)
        actions = QHBoxLayout()
        self.discover_button = QPushButton(self._t("Discover Motors (FD only)"))
        self.poll_button = QPushButton(self._t("Start Safe Poll (FD only)"))
        self.stop_poll_button = QPushButton(self._t("Stop Safe Poll"))
        self.discover_button.clicked.connect(self._discover)
        self.poll_button.clicked.connect(lambda: self.bridge.safe_poll(True))
        self.stop_poll_button.clicked.connect(lambda: self.bridge.safe_poll(False))
        for button in (self.discover_button, self.poll_button, self.stop_poll_button):
            actions.addWidget(button)
        actions.addStretch(1)
        layout.addLayout(actions)
        self.detected_table = QTableWidget(0, 6)
        self.detected_table.setHorizontalHeaderLabels([self._t(x) for x in (
            "Motor ID", "State", "Position (rad)", "Velocity (rad/s)", "ΔP (rad)", "Error"
        )])
        self._style_table(self.detected_table)
        layout.addWidget(self.detected_table, 1)
        map_group = QGroupBox(self._t("Manual Joint Mapping"))
        map_group.setMaximumWidth(620)
        map_form = QFormLayout(map_group)
        map_form.setHorizontalSpacing(18)
        map_form.setVerticalSpacing(8)
        self.mapping_slot = QComboBox()
        for slot in range(1, 13):
            self.mapping_slot.addItem(f"Joint {slot:02d} · Slot {slot:02d}", slot)
        self.mapping_name = QLineEdit("Joint 01")
        self.mapping_id = QComboBox()
        self.mapping_id.addItem("Unassign / 未指派", 0)
        self.assign_mapping_button = QPushButton(self._t("Assign / Save Mapping"))
        self.assign_mapping_button.setProperty("kind", "primary")
        self.assign_mapping_button.clicked.connect(self._assign_mapping)
        map_form.addRow(self._t("Joint Slot"), self.mapping_slot)
        map_form.addRow(self._t("Joint Name"), self.mapping_name)
        map_form.addRow(self._t("Detected ID"), self.mapping_id)
        map_form.addRow(self.assign_mapping_button)
        layout.addWidget(map_group)
        self.tabs.addTab(page, self._t("Mapping / Commissioning"))

    def _build_imu_tab(self) -> None:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(14, 12, 14, 14)
        layout.setSpacing(10)
        self.imu_status = QLabel("Waiting for /imu/data")
        self.imu_status.setObjectName("tileValue")
        _set_tone(self.imu_status, "muted")
        layout.addWidget(self.imu_status)
        self.imu_values: dict[str, QLabel] = {}
        imu_group = QGroupBox("HI14 CANopen TPDO telemetry")
        imu_group.setMaximumWidth(860)
        form = QFormLayout(imu_group)
        form.setHorizontalSpacing(18)
        form.setVerticalSpacing(7)
        for key, label in (("node", "Node ID"), ("tpdo", "TPDO IDs / rates"),
                           ("frame", "Frame ID"), ("accel_mg", "Acceleration (mg)"),
                           ("accel_si", "Acceleration (m/s²)"),
                           ("gyro_dps", "Angular velocity (deg/s)"),
                           ("gyro_si", "Angular velocity (rad/s)"),
                           ("euler", "Euler XYZ (deg)"), ("quaternion", "Quaternion WXYZ"),
                           ("norm", "Quaternion norm"), ("age", "ROS /imu/data age")):
            value = QLabel("--")
            value.setFont(_mono_font())
            value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            self.imu_values[key] = value
            form.addRow(self._t(label), value)
        layout.addWidget(imu_group)
        imu_hint = QLabel("Axis remapping, mounting transform and calibration are intentionally not applied.")
        imu_hint.setObjectName("hint")
        layout.addWidget(imu_hint)
        layout.addStretch(1)
        self.tabs.addTab(page, self._t("HI14 IMU"))

    def _build_diagnostics_tab(self) -> None:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(14, 12, 14, 14)
        self.diag_table = QTableWidget(0, 3)
        self.diag_table.setHorizontalHeaderLabels(("Component", "Level", "Message / Values"))
        self._style_table(self.diag_table)
        self.diag_table.setWordWrap(True)
        layout.addWidget(self.diag_table)
        self.tabs.addTab(page, self._t("Diagnostics"))

    @staticmethod
    def _style_table(table: QTableWidget) -> None:
        table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        table.setAlternatingRowColors(True)
        table.setShowGrid(False)
        table.setFont(_mono_font())
        table.verticalHeader().setVisible(False)
        table.verticalHeader().setDefaultSectionSize(30)
        header = table.horizontalHeader()
        header.setStretchLastSection(True)
        header.setDefaultAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        header.setHighlightSections(False)

    def _language_changed(self, _index: int) -> None:
        self.language = self.language_combo.currentData() or "en"
        self.setWindowTitle(self._t("ROS 2 Quadruped Commissioning"))
        self.badge.setText(self._t(self._backend_banner))
        self.notice.setText(self._t("No direct CAN socket is opened by this GUI. Commands go through ROS services to the safety-gated driver."))
        for key, caption in self.system_captions.items():
            caption.setText(self._t(key))
        titles =("Motor Overview", "Selected Motor", "Mapping / Commissioning", "HI14 IMU", "Diagnostics")
        for index, title in enumerate(titles):
            self.tabs.setTabText(index, self._t(title))
        self.estop_button.setText(self._t("Software E-STOP"))
        self.hold_button.setText(self._t("Hold Command (20 Hz)"))
        self.reset_estop_button.setText(self._t("Reset E-STOP"))
        self.discover_button.setText(self._t("Discover Motors (FD only)"))
        self.poll_button.setText(self._t("Start Safe Poll (FD only)"))
        self.stop_poll_button.setText(self._t("Stop Safe Poll"))
        self.assign_mapping_button.setText(self._t("Assign / Save Mapping"))
        self._set_motor_table_headers()
        self._refresh_all()
        self._refresh_imu()
        self._refresh_diagnostics()

    def _set_motor_table_headers(self) -> None:
        if hasattr(self, "motor_table"):
            self.motor_table.setHorizontalHeaderLabels([self._t(x) for x in (
                "Slot", "Joint", "Motor ID", "State", "Requested", "Actual Servo", "Position (rad)",
                "Velocity (rad/s)", "Torque (Nm)", "MOS NTC Raw", "Error", "Age (ms)"
            )])

    def _schedule_ui_refresh(self) -> None:
        # Coalesce 50–100 Hz ROS samples into a 10 Hz widget refresh. The ROS
        # callbacks retain the newest data without rebuilding all tables for
        # every CAN feedback publication.
        if not self._ui_refresh_timer.isActive():
            self._ui_refresh_timer.start()

    def _refresh_live_views(self) -> None:
        self._refresh_system_status()
        self._refresh_all()
        self._refresh_imu()

    def _refresh_system_status(self) -> None:
        data = self._latest_motor_status
        if data is None:
            return
        bitrate = data["bitrate"] or "unknown"
        self.system_values["Motor CAN"].setText(
            f"{data['interface'] or 'MOCK'} · {data['operstate']} / {data['bus_state']} · {data['tx_policy']} · "
            f"{bitrate} bit/s · RX {data['rx_rate']:.1f}/s ({data['interface_rx_packets']}) "
            f"TX {data['tx_rate']:.1f}/s ({data['interface_tx_packets']}) · "
            f"err {data['rx_errors']}/{data['tx_errors']} drop {data['rx_dropped']}/{data['tx_dropped']} "
            f"bus err {data['bus_error_count']}"
        )
        if data["backend"] == "MOCK":
            self._backend_banner = "ROS 2 MODE — MOCK / OFFLINE"
            badge_tone = None
        elif data["tx_policy"] == "RX_ONLY":
            self._backend_banner = "ROS 2 MODE — REAL CAN · RX ONLY / MOTION LOCKED"
            badge_tone = "warn"
        elif data["tx_policy"] == "FD_ONLY":
            self._backend_banner = "ROS 2 MODE — REAL CAN · FD ONLY / MOTION LOCKED"
            badge_tone = "warn"
        else:
            self._backend_banner = "ROS 2 MODE — REAL CAN · MOTION TX POLICY ENABLED"
            badge_tone = "danger"
        self.badge.setText(self._t(self._backend_banner))
        _set_tone(self.badge, badge_tone)
        _set_tone(self.system_values["Motor CAN"], None)
        self.system_values["E-stop"].setText("LATCHED" if data["estop"] else "CLEAR")
        _set_tone(self.system_values["E-stop"], "danger" if data["estop"] else "ok")

    def _on_motor_status(self, data: dict) -> None:
        self.motor_rx_time = time.monotonic()
        self._latest_motor_status = data
        self._estop_state = bool(data["estop"])
        self._backend_name = str(data["backend"])
        self._tx_policy = str(data["tx_policy"])
        self._tx_authorized = bool(data["tx_authorized"])
        self.motor_data = {m["slot"]: m for m in data["motors"] if 1 <= m["slot"] <= 12}
        self.detected_data = {m["id"]: m for m in data["motors"] if m["slot"] == 0}
        if not self._auto_selected:
            # Start on the first slot enabled in config instead of an unconfigured slot 1 (once only).
            first = next((s for s, m in sorted(self.motor_data.items()) if m["config_enabled"]), None)
            if first is not None:
                self._auto_selected = True
                self.motor_table.setCurrentCell(first - 1, 0)
        self._schedule_ui_refresh()

    def _on_joint_state(self, data: dict) -> None:
        self.joint_data = {
            name: (data["position"][i] if i < len(data["position"]) else 0.0,
                   data["velocity"][i] if i < len(data["velocity"]) else 0.0,
                   data["effort"][i] if i < len(data["effort"]) else 0.0)
            for i, name in enumerate(data["name"])
        }
        self._schedule_ui_refresh()

    def _on_imu(self, data: dict) -> None:
        first_sample = self.imu_data is None
        self.imu_data = data
        self.imu_rx_time = time.monotonic()
        if first_sample:
            self.system_values["IMU CAN"].setText(f"{data['frame_id']} · /imu/data received")
            _set_tone(self.system_values["IMU CAN"], None)
        self._schedule_ui_refresh()

    def _on_euler(self, values) -> None:
        self.euler_data = values
        self._schedule_ui_refresh()

    def _on_diagnostics(self, rows: list) -> None:
        for row in rows:
            self.diagnostic_data[row["name"]] = row
        self.system_values["ROS Graph"].setText("CONNECTED · motor + IMU diagnostics")
        _set_tone(self.system_values["ROS Graph"], "ok")
        self._refresh_diagnostics()
        imu = self.diagnostic_data.get("dexmart/hi14_canopen")
        motor = self.diagnostic_data.get("dexmart/motor_can")
        if imu:
            vals = imu["values"]
            tpdo_rate = ", ".join(f"{vals.get(f'tpdo{i}_rate_hz','--')} Hz" for i in range(1, 5))
            self.imu_values["node"].setText(vals.get("node_id", "8"))
            self.imu_values["tpdo"].setText(f"0x188 / 0x288 / 0x388 / 0x488 · {tpdo_rate}")
            self.system_values["IMU CAN"].setText(
                f"{vals.get('interface','MOCK')} · {vals.get('can_state','MOCK')} · "
                f"{vals.get('bitrate','500000')} bit/s · TPDO {tpdo_rate}"
            )
            _set_tone(self.system_values["IMU CAN"], None)
            if self.imu_data:
                self.imu_values["norm"].setText(f"{self._quat_norm(self.imu_data['q_xyzw']):.6f}")
        if motor:
            vals = motor["values"]
            self.system_values["Motor CAN"].setText(
                f"{vals.get('interface','')} · {vals.get('interface_operstate','?')} / {vals.get('can_state','?')} · "
                f"{vals.get('bitrate','?')} bit/s · RX {vals.get('rx_rate_hz','?')}/s "
                f"TX {vals.get('tx_rate_hz','?')}/s · err {vals.get('interface_rx_errors','?')}/"
                f"{vals.get('interface_tx_errors','?')} drop {vals.get('interface_rx_dropped','?')}/"
                f"{vals.get('interface_tx_dropped','?')}"
            )
            _set_tone(self.system_values["Motor CAN"], None)
        self._schedule_ui_refresh()

    def _refresh_all(self) -> None:
        if self._building:
            return
        for slot in range(1, 13):
            motor = self.motor_data.get(slot)
            if motor is None:
                values = (f"{slot:02d}", f"Joint {slot:02d}", "--", self._t("OFFLINE"),
                          "DISABLED", self._t("UNKNOWN"), "--", "--", "--", "--", "--", "--")
            else:
                joint = motor["joint"]
                fb = self.joint_data.get(joint)
                pos = motor["position"] if motor["feedback_valid"] else (fb[0] if fb else None)
                vel = motor["velocity"] if motor["feedback_valid"] else (fb[1] if fb else None)
                torque = motor["torque"] if motor["feedback_valid"] else (fb[2] if fb else None)
                id_text = f"0x{motor['id']:02X}" if motor["assigned"] else "--"
                requested = "ENABLED" if motor["requested"] else "DISABLED"
                actual = (
                    ("ENABLED" if motor["actual_enabled"] else "DISABLED")
                    if motor["actual_known"] else self._t("UNKNOWN")
                )
                values = (
                    f"{slot:02d}", joint, id_text, motor["state"], requested, actual,
                    self._fmt(pos), self._fmt(vel), self._fmt(torque),
                    str(motor["mos"]) if motor["feedback_valid"] else "--",
                    f"0x{motor['error_code']:X} {motor['error']}",
                    f"{motor['age'] * 1000:.0f}" if motor["feedback_valid"] else "--",
                )
            if motor is None or not motor["assigned"]:
                state_tone = "muted"
            elif motor["fault"]:
                state_tone = "danger"
            elif motor["online"]:
                state_tone = "ok"
            else:
                state_tone = "muted"
            for column, value in enumerate(values):
                item = QTableWidgetItem(value)
                if column == 0:
                    item.setData(Qt.ItemDataRole.UserRole, slot)
                if column in self._NUMERIC_COLUMNS:
                    item.setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
                if column == 3:
                    item.setForeground(QColor(TONE_COLORS[state_tone]))
                    font = item.font()
                    font.setBold(state_tone in ("ok", "danger"))
                    item.setFont(font)
                elif value in ("--", "DISABLED") or value == self._t("UNKNOWN"):
                    item.setForeground(QColor(TONE_COLORS["muted"]))
                self.motor_table.setItem(slot - 1, column, item)
        self._refresh_detail()
        self._refresh_mapping()
        self._refresh_mapping_controls()
        if self.motor_rx_time is not None or self.diagnostic_data:
            self.system_values["ROS Graph"].setText("CONNECTED")
            _set_tone(self.system_values["ROS Graph"], "ok")

    def _refresh_detail(self) -> None:
        motor = self.motor_data.get(self.selected_slot)
        if not motor:
            for key in self.selected_values:
                self.selected_values[key].setText("--")
            self.enable_button.setEnabled(False)
            self.disable_button.setEnabled(False)
            self.apply_button.setEnabled(False)
            self.hold_button.setEnabled(False)
            self.motion_notice.setText(self._t(self._DEFAULT_NOTICE))
            return
        feedback = self.joint_data.get(motor["joint"])
        pos = motor["position"] if motor["feedback_valid"] else (feedback[0] if feedback else None)
        vel = motor["velocity"] if motor["feedback_valid"] else (feedback[1] if feedback else None)
        torque = motor["torque"] if motor["feedback_valid"] else (feedback[2] if feedback else None)
        self.selected_values["joint"].setText(motor["joint"])
        self.selected_values["motor_id"].setText(f"0x{motor['id']:02X}" if motor["assigned"] else "UNASSIGNED / NOT PRESENT")
        self.selected_values["state"].setText(motor["state"])
        self.selected_values["actual_servo"].setText(
            ("ENABLED" if motor["actual_enabled"] else "DISABLED")
            if motor["actual_known"] else self._t("UNKNOWN · MIT feedback does not report enable")
        )
        self.selected_values["age"].setText(f"{motor['age'] * 1000:.1f} ms" if motor["feedback_valid"] else "--")
        self.selected_values["position"].setText(self._fmt(pos))
        self.selected_values["position_deg"].setText("--" if pos is None else f"{math.degrees(pos):.3f}°")
        self.selected_values["velocity"].setText(self._fmt(vel))
        self.selected_values["torque"].setText(self._fmt(torque))
        self.selected_values["mos"].setText(str(motor["mos"]) if motor["feedback_valid"] else "--")
        self.selected_values["motor_temp"].setText(str(motor["motor_temp"]) if motor["feedback_valid"] else "--")
        self.selected_values["error"].setText(f"0x{motor['error_code']:X} · {motor['error']}")
        if motor["limits_configured"]:
            limit_text = (
                f"P [{motor['min_position']:.3f}, {motor['max_position']:.3f}] rad · "
                f"|V|≤{motor['max_velocity']:.3f} · |T|≤{motor['max_torque']:.3f} · "
                f"Kp≤{motor['max_kp']:.3f} · Kd≤{motor['max_kd']:.3f}"
            )
        else:
            limit_text = "UNCONFIGURED — motion commands are rejected"
        self.selected_values["limits"].setText(limit_text)
        _set_tone(self.selected_values["limits"], None if motor["limits_configured"] else "warn")
        _set_tone(self.selected_values["state"],
                  "danger" if motor["fault"] else ("ok" if motor["online"] else "muted"))
        tx_motion_allowed = (
            self._backend_name == "MOCK"
            or (self._backend_name == "SOCKETCAN"
                and self._tx_policy == "MOTION"
                and self._tx_authorized)
        )
        can_enable = (
            tx_motion_allowed and motor["assigned"] and motor["config_enabled"]
            and motor["online"] and not motor["fault"]
        )
        self.enable_button.setEnabled(can_enable and not motor["requested"] and not self._estop_latched())
        self.motion_notice.setText(self._enable_hint(motor, tx_motion_allowed))
        self.disable_button.setEnabled(motor["assigned"] and motor["requested"])
        can_apply = (
            tx_motion_allowed and motor["requested"] and motor["online"] and motor["limits_configured"]
            and not motor["fault"] and not self._estop_latched()
        )
        self.apply_button.setEnabled(can_apply)
        # A running hold can always be released, even if Apply is no longer allowed.
        holding = self.bridge.is_holding(motor["joint"])
        self.hold_button.setEnabled(can_apply or holding)
        if self.hold_button.isChecked() != holding:
            self.hold_button.blockSignals(True)
            self.hold_button.setChecked(holding)
            self.hold_button.blockSignals(False)
        self.current_position_button.setEnabled(pos is not None)

    def _enable_hint(self, motor: dict, tx_motion_allowed: bool) -> str:
        """Say why Enable is greyed out; the default notice once nothing blocks it."""

        reasons = []
        if self._estop_latched():
            reasons.append("E-stop latched or no fresh driver status: press Reset E-STOP")
        if not tx_motion_allowed:
            reasons.append("TX policy is not MOTION or TX is not authorized")
        if not motor["assigned"]:
            reasons.append("no motor ID is assigned to this slot")
        elif not motor["config_enabled"]:
            reasons.append("this slot is not enabled in config")
        if not motor["online"]:
            reasons.append("no fresh feedback: start Safe Poll in the Mapping tab")
        if motor["fault"]:
            reasons.append("motor fault latched")
        if motor["requested"] or not reasons:
            return self._t(self._DEFAULT_NOTICE)
        return self._t("Enable blocked") + ": " + "; ".join(self._t(r) for r in reasons)

    def _refresh_mapping(self) -> None:
        current_id = self.mapping_id.currentData()
        self.detected_table.setRowCount(len(self.detected_data))
        self.mapping_id.blockSignals(True)
        self.mapping_id.clear()
        self.mapping_id.addItem("Unassign / 未指派", 0)
        selectable = dict(self.detected_data)
        selectable.update({
            motor["id"]: motor for motor in self.motor_data.values()
            if motor["assigned"] and motor["online"]
        })
        for motor_id in sorted(selectable):
            motor = selectable[motor_id]
            self.mapping_id.addItem(f"ID {motor_id:02X} · {motor['state']}", motor_id)
        for row, motor_id in enumerate(sorted(self.detected_data)):
            motor = self.detected_data[motor_id]
            for column, value in enumerate((
                f"0x{motor_id:02X}", motor["state"], self._fmt(motor["position"]),
                self._fmt(motor["velocity"]), f"{motor['delta']:+.4f}",
                f"0x{motor['error_code']:X} {motor['error']}",
            )):
                item = QTableWidgetItem(value)
                if column in (2, 3, 4):
                    item.setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
                self.detected_table.setItem(row, column, item)
        idx = self.mapping_id.findData(current_id)
        self.mapping_id.setCurrentIndex(max(0, idx))
        self.mapping_id.blockSignals(False)
        self.assign_mapping_button.setEnabled(bool(self.mapping_id.count()))

    def _refresh_mapping_controls(self) -> None:
        fd_tx_allowed = (
            self._backend_name == "SOCKETCAN"
            and self._tx_policy in {"FD_ONLY", "MOTION"}
            and self._tx_authorized
        )
        self.discover_button.setEnabled(fd_tx_allowed)
        self.poll_button.setEnabled(fd_tx_allowed)
        self.stop_poll_button.setEnabled(fd_tx_allowed)

    def _refresh_imu(self) -> None:
        if not self.imu_data:
            return
        data = self.imu_data
        ax, ay, az = data["accel_m_s2"]
        gx, gy, gz = data["gyro_rad_s"]
        qx, qy, qz, qw = data["q_xyzw"]
        age = 0.0 if self.imu_rx_time is None else (time.monotonic() - self.imu_rx_time) * 1000
        if age <= 500:
            self.imu_status.setText("ONLINE · /imu/data")
            _set_tone(self.imu_status, "ok")
        self.imu_values["frame"].setText(data["frame_id"])
        self.imu_values["accel_si"].setText(self._tuple((ax, ay, az)))
        self.imu_values["accel_mg"].setText(self._tuple(tuple(v * 1000.0 / 9.80665 for v in (ax, ay, az))) + " mg")
        self.imu_values["gyro_si"].setText(self._tuple((gx, gy, gz)))
        self.imu_values["gyro_dps"].setText(self._tuple(tuple(math.degrees(v) for v in (gx, gy, gz))) + " °/s")
        self.imu_values["euler"].setText("--" if self.euler_data is None else self._tuple(self.euler_data) + "°")
        self.imu_values["quaternion"].setText(self._tuple((qw, qx, qy, qz)))
        self.imu_values["norm"].setText(f"{self._quat_norm(data['q_xyzw']):.6f}")
        self.imu_values["age"].setText(f"{age:.1f} ms")

    def _refresh_diagnostics(self) -> None:
        self.diag_table.setRowCount(len(self.diagnostic_data))
        for row, key in enumerate(sorted(self.diagnostic_data)):
            item = self.diagnostic_data[key]
            values = ", ".join(f"{k}={v}" for k, v in sorted(item["values"].items()))
            for column, text in enumerate((key, str(item["level"]), item["message"] + " · " + values)):
                self.diag_table.setItem(row, column, QTableWidgetItem(text))

    def _selected_row_changed(self, row: int, _column: int, _previous: int, _previous_column: int) -> None:
        if 0 <= row < 12:
            self._auto_selected = True  # a manual pick wins over the one-time default
            self.selected_slot = row + 1
            motor = self.motor_data.get(self.selected_slot)
            if motor:
                self.mapping_slot.setCurrentIndex(self.selected_slot - 1)
                self.mapping_name.setText(motor["joint"])
                mapped = self.mapping_id.findData(motor["id"] if motor["assigned"] else 0)
                self.mapping_id.setCurrentIndex(max(0, mapped))
            self._refresh_detail()

    def _mode_changed(self, _index: int) -> None:
        if self.mode_combo.currentData() in (MotorCommand.POSITION, MotorCommand.RAW_MIT):
            self._use_current_position()

    def _use_current_position(self) -> None:
        motor = self.motor_data.get(self.selected_slot)
        if not motor:
            return
        fb = self.joint_data.get(motor["joint"])
        position = motor["position"] if motor["feedback_valid"] else (fb[0] if fb else None)
        if position is not None:
            self.command_inputs["position"].setValue(position)

    def _set_enabled(self, enabled: bool) -> None:
        motor = self.motor_data.get(self.selected_slot)
        if motor:
            self.bridge.enable_motor(motor["joint"], enabled)

    def _apply_command(self) -> None:
        fields = self._command_fields()
        if fields is None:
            return
        # While a hold is active, Apply replaces the held target; otherwise it is one-shot.
        if self.bridge.update_hold(fields):
            return
        joint = fields["joint_name"]
        if self._one_shot_joint is not None and self._one_shot_joint != joint:
            self._end_one_shot(release=True)
        if self.bridge.set_command(fields):
            self._one_shot_joint = joint
            self._one_shot_timer.start(int(ONE_SHOT_RELEASE_S * 1000))

    def _one_shot_expired(self) -> None:
        joint, self._one_shot_joint = self._one_shot_joint, None
        if joint is not None:
            self.bridge.release_joint(joint)

    def _end_one_shot(self, *, release: bool) -> None:
        """Cancel the pending one-shot release; release its joint now only when asked."""

        self._one_shot_timer.stop()
        joint, self._one_shot_joint = self._one_shot_joint, None
        if joint is not None and release:
            self.bridge.release_joint(joint)

    def _toggle_hold(self, checked: bool) -> None:
        motor = self.motor_data.get(self.selected_slot)
        if not motor:
            return
        if not checked:
            self.bridge.stop_hold(motor["joint"])
            self.bridge.release_joint(motor["joint"])
            return
        fields = self._command_fields()
        if fields is None or fields["mode"] == MotorCommand.DISABLED:
            self.hold_button.blockSignals(True)
            self.hold_button.setChecked(False)
            self.hold_button.blockSignals(False)
            return
        self._end_one_shot(release=self._one_shot_joint not in (None, fields["joint_name"]))
        self.bridge.start_hold(fields)

    def _command_fields(self) -> dict | None:
        motor = self.motor_data.get(self.selected_slot)
        if not motor:
            return None
        mode = self.mode_combo.currentData()
        feedback = self.joint_data.get(motor["joint"])
        position = self.command_inputs["position"].value()
        if mode == MotorCommand.VELOCITY and motor["feedback_valid"]:
            position = motor["position"]
        elif mode == MotorCommand.VELOCITY and feedback:
            position = feedback[0]
        fields = {
            "joint_name": motor["joint"],
            "mode": mode,
            "position": position,
            "velocity": self.command_inputs["velocity"].value(),
            "kp": self.command_inputs["kp"].value(),
            "kd": self.command_inputs["kd"].value(),
            "torque_ff": self.command_inputs["torque_ff"].value(),
        }
        return fields

    def _discover(self) -> None:
        answer = QMessageBox.question(
            self,
            self._t("Discover Motors (FD only)"),
            "Discovery sends only Exit Motor Mode / Servo OFF payloads to IDs 0x01–0x0F. No Enable, Set Zero, or MIT motion frames are sent.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
            QMessageBox.StandardButton.Cancel,
        )
        if answer == QMessageBox.StandardButton.Yes:
            self.bridge.discover()

    def _assign_mapping(self) -> None:
        slot = int(self.mapping_slot.currentData())
        motor_id = int(self.mapping_id.currentData() or 0)
        joint = self.mapping_name.text().strip()
        if not joint:
            return
        current = self.motor_data.get(slot)
        if motor_id == 0 and current and current["assigned"]:
            # 2026-10-01: an accidental Save with the default "Unassign" wiped slot 6 in config/motors.json.
            answer = QMessageBox.warning(
                self,
                self._t("Unassign motor"),
                self._t("This removes the motor ID from the slot and rewrites config/motors.json. Continue?"),
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
                QMessageBox.StandardButton.Cancel,
            )
            if answer != QMessageBox.StandardButton.Yes:
                return
        self.bridge.set_mapping(slot, motor_id, joint)

    def _request_estop(self) -> None:
        answer = QMessageBox.warning(
            self,
            self._t("Software E-STOP"),
            self._t("Software E-stop sends best-effort disable requests through the motor driver. It is not a physical emergency stop."),
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
            QMessageBox.StandardButton.Cancel,
        )
        if answer == QMessageBox.StandardButton.Yes:
            self.bridge.set_estop(True)

    def _on_service_result(self, name: str, success: bool, message: str) -> None:
        self.event_label.setText(f"{name}: {message}")
        _set_tone(self.event_label, "ok" if success else "danger")

    def _estop_latched(self) -> bool:
        # The GUI fails closed until fresh status says the driver's latch is clear.
        return (
            self._estop_state
            or self.motor_rx_time is None
            or time.monotonic() - self.motor_rx_time > 1.0
        )

    def timerEvent(self, event) -> None:  # noqa: N802
        now = time.monotonic()
        if self.imu_rx_time is not None:
            age = (now - self.imu_rx_time) * 1000
            if age > 500:
                self.imu_status.setText(f"STALE · last /imu/data {age:.0f} ms ago")
                _set_tone(self.imu_status, "danger")
        if self.motor_rx_time is not None and now - self.motor_rx_time > 1.0:
            self.system_values["ROS Graph"].setText("STALE / DISCONNECTED")
            _set_tone(self.system_values["ROS Graph"], "danger")
        self._refresh_imu()

    def closeEvent(self, event) -> None:  # noqa: N802
        self._end_one_shot(release=True)
        held = self.bridge.holding()
        self.bridge.stop_hold()
        for joint in held:   # non-blocking; a missing service is only reported
            self.bridge.release_joint(joint)
        event.accept()

    @staticmethod
    def _fmt(value) -> str:
        return "--" if value is None else f"{value:.3f}"

    @staticmethod
    def _tuple(values) -> str:
        return "(" + ", ".join(f"{value:+.5f}" for value in values) + ")"

    @staticmethod
    def _quat_norm(xyzw) -> float:
        return math.sqrt(sum(value * value for value in xyzw))


def main(args=None) -> None:
    # Qt owns SIGINT handling in this process. A ROS context signal handler
    # would shut the executor down from the signal path and race Qt teardown.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    app = QApplication([sys.argv[0]])
    app.setApplicationName("Dexmart ROS 2 Quadruped Commissioning")
    signals = GuiSignals()
    node = RosGuiBridge(signals)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin_ros() -> None:
        try:
            executor.spin()
        except ExternalShutdownException:
            # Expected when the GUI is closing and the ROS context shuts down.
            return

    ros_thread = threading.Thread(target=spin_ros, name="ros-gui-executor", daemon=True)
    ros_thread.start()
    window = RosCommissioningWindow(node, signals)
    window.show()

    signal.signal(signal.SIGINT, lambda _signum, _frame: app.quit())
    try:
        app.exec()
    finally:
        # Ignore a repeated launch SIGINT while Qt, the executor and ROS node
        # are being torn down. The GUI itself never owns a CAN transport.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            executor.shutdown(timeout_sec=2.0)
            ros_thread.join(timeout=2.0)
            executor.remove_node(node)
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
            signal.signal(signal.SIGINT, signal.SIG_IGN)


if __name__ == "__main__":
    main()
