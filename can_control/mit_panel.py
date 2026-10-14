"""Quadruped Motor Direct Debug GUI with MOCK and FD-only M2 SocketCAN modes."""

from __future__ import annotations

import argparse
from collections import deque
from pathlib import Path
import sys
import time
from typing import Callable

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QColor, QCloseEvent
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
    QScrollArea,
    QSizePolicy,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QHeaderView,
    QVBoxLayout,
    QWidget,
)

from .m2_can_backend import BackendType, BusHealth, SocketCANWorker, SUPPORTED_MOTOR_IDS
from .imu_canopen import (
    CanopenImuDecodeError,
    CanopenImuTpdo,
    acceleration_mg_to_m_s2,
    angular_rate_dps_to_rad_s,
    decode_imu_canopen_tpdo,
)
from .motor_manager import MockFeedbackGenerator, MotorManager, MotorManagerError
from .motor_model import (
    ControlMode,
    MotorCommand,
    MotorConfig,
    MotorModelError,
    load_motor_configs,
    save_motor_configs,
)


DEFAULT_CONFIG = Path(__file__).resolve().parent.parent / "config" / "motors.json"
CONTROL_RATE_HZ = 50


ZH_TEXT = {
    "Quadruped Motor Direct Debug": "四足機器人馬達直接除錯",
    "Language": "語言",
    "Backend Connection": "後端連線",
    "Backend": "後端",
    "Interface": "介面",
    "Connect": "連線",
    "Disconnect": "中斷連線",
    "Discover Motors": "探測馬達",
    "Start Safe Feedback Poll": "開始安全回饋輪詢",
    "Stop Safe Poll": "停止安全輪詢",
    "CAN / System Status (read-only interface diagnostics)": "CAN / 系統狀態（僅讀診斷）",
    "CAN State": "CAN 狀態",
    "Bitrate": "傳輸速率",
    "RX Packets": "RX 封包數",
    "TX Packets": "TX 封包數",
    "RX Errors": "RX 錯誤",
    "TX Errors": "TX 錯誤",
    "RX Dropped": "RX 丟棄數",
    "TX Dropped": "TX 丟棄數",
    "Bus Errors": "Bus 錯誤",
    "Safe Poll Rate": "安全輪詢頻率",
    "RX Frames/s": "RX 幀/秒",
    "TX Frames/s": "TX 幀/秒",
    "Motor Overview": "馬達總覽",
    "Selected": "已選取",
    "Motor Detail": "馬達詳細資訊",
    "Mapping / Commissioning": "ID 對應 / 調試",
    "IMU / CANopen": "IMU / CANopen",
    "CAN / Diagnostics": "CAN / 診斷",
    "HI14 CANopen Telemetry": "HI14 CANopen 即時資料",
    "Read-only monitor. No NMT or SDO frames are sent.": "唯讀監看，不會傳送 NMT 或 SDO frame。",
    "IMU Status": "IMU 狀態",
    "Node ID": "節點 ID",
    "Node ID: 08 (observed)": "Node ID：08（已觀察）",
    "Backend Interface": "後端介面",
    "TPDO Reception": "TPDO 接收狀態",
    "TPDO": "TPDO",
    "CAN ID": "CAN ID",
    "Frames": "封包數",
    "Rate": "頻率",
    "Age": "資料時間差",
    "Decoded Values": "解碼資料",
    "Last TPDO data retained": "保留最後收到的 TPDO 資料",
    "REAL CAN RX": "實機 CAN 接收",
    "Waiting for TPDO frames": "等待 TPDO frame",
    "MOCK sample · no CAN transmission": "模擬資料 · 未傳送 CAN",
    "DISCONNECTED": "未連線",
    "STALE": "資料過期",
    "TPDO1 Acceleration (mg / m/s²)": "TPDO1 加速度（mg / m/s²）",
    "TPDO2 Angular rate (°/s / rad/s)": "TPDO2 角速度（°/s / rad/s）",
    "TPDO3 Euler angles (°)": "TPDO3 Euler 角（°）",
    "TPDO4 Quaternion (W, X, Y, Z)": "TPDO4 四元數（W、X、Y、Z）",
    "12 Motor Overview": "12 個馬達槽總覽",
    "Select a card to view its details. No motor action is triggered by selection.": "點選卡片查看馬達資訊；選取不會觸發馬達動作。",
    "Move one physical joint by hand with Servo OFF. Observe live feedback, then assign the detected ID manually.": "請在 Servo OFF 時用手移動單一關節，觀察即時回饋，再手動指派偵測到的 ID。",
    "Detected: 0 motors": "已偵測：0 顆馬達",
    "Discovery has not been run.": "尚未執行馬達探測。",
    "Manual Joint Mapping": "手動關節對應",
    "Feedback ID": "回饋 ID",
    "Status": "狀態",
    "Error": "錯誤",
    "Position (rad)": "位置 (rad)",
    "Velocity (rad/s)": "速度 (rad/s)",
    "ΔP (rad)": "位置變化 ΔP (rad)",
    "Joint Slot": "關節槽位",
    "Joint Name": "關節名稱",
    "Detected Motor ID": "已偵測馬達 ID",
    "Select detected motor ID": "選擇已偵測的馬達 ID",
    "Assign ID to Joint Slot": "將 ID 指派至關節槽位",
    "Selected Motor Detail": "已選馬達詳細資訊",
    "Joint-to-motor mapping: unconfirmed": "關節與馬達對應：未確認",
    "Joint-to-motor mapping: confirmed": "關節與馬達對應：已確認",
    "Feedback": "回饋",
    "Motor ID": "馬達 ID",
    "Command / Feedback ID": "命令 / 回饋 ID",
    "Online": "在線狀態",
    "Feedback age": "回饋時間差",
    "Position (deg)": "位置 (度)",
    "Torque (Nm)": "扭矩 (Nm)",
    "MOS NTC Raw": "MOS NTC 原始值",
    "Motor NTC Raw": "馬達 NTC 原始值",
    "Error code / text": "錯誤碼 / 說明",
    "Slot Configuration": "槽位設定",
    "Unassigned": "未指派",
    "Configurable Motor ID": "可設定馬達 ID",
    "Assign ID to this mock slot": "將 ID 指派至模擬槽位",
    "Save local JSON config": "儲存本機 JSON 設定",
    "Mock Command": "模擬命令",
    "Mode": "模式",
    "Disabled": "停用",
    "Position": "位置控制",
    "Velocity": "速度控制",
    "Raw MIT": "Raw MIT",
    "MOCK": "模擬",
    "REAL CAN": "實機 CAN",
    "Target Position (rad)": "目標位置 (rad)",
    "Target Velocity (rad/s)": "目標速度 (rad/s)",
    "Kp": "Kp",
    "Kd": "Kd",
    "Torque FF (Nm)": "扭矩前饋 (Nm)",
    "Enable (Mock)": "啟用（模擬）",
    "Disable (Mock)": "停用（模擬）",
    "Apply (Mock State)": "套用（模擬狀態）",
    "Use Current Position": "使用目前位置",
    "Inject 0xA Over Current (Mock)": "注入 0xA 過電流（模擬）",
    "EMERGENCY STOP · MOCK ONLY": "緊急停止 · 僅模擬",
    "Reset E-Stop (Mock)": "重置急停（模擬）",
    "Reset E-stop": "重置急停",
    "MOCK E-STOP: CLEAR": "模擬急停：未觸發",
    "No detected motors yet.": "尚未偵測到馬達。",
    "ID: --": "ID：--",
    "OFFLINE": "離線",
    "ONLINE": "在線",
    "ONLINE · MOCK": "在線 · 模擬",
    "Requested: ENABLED": "要求狀態：啟用",
    "Requested: DISABLED": "要求狀態：停用",
    "P:": "位置：",
    "V:": "速度：",
    "T:": "扭矩：",
    "MOS NTC Raw:": "MOS NTC 原始值：",
    "Motor NTC Raw:": "馬達 NTC 原始值：",
    "Error:": "錯誤：",
    "Normal": "正常",
    "Startup failure / UVW open": "啟動失敗 / UVW 開路",
    "EEP abnormal": "EEP 異常",
    "Overspeed": "超速",
    "Encoder abnormal": "編碼器異常",
    "Parameter error": "參數錯誤",
    "Position beyond PMax": "位置超出 PMax",
    "Other protection": "其他保護",
    "Overvoltage": "過電壓",
    "Undervoltage": "欠電壓",
    "Over Current": "過電流",
    "MOS over-temperature": "MOS 過溫",
    "Motor over-temperature": "馬達過溫",
    "Communication timeout": "通訊逾時",
    "Overload": "過載",
    "Reserved": "保留",
    "BACKEND: MOCK / OFFLINE": "後端：模擬 / 離線",
    "REAL CAN · MOTION LOCKED": "實機 CAN · 動作已鎖定",
    "MOCK / OFFLINE MODE — controls update simulated state only.": "模擬 / 離線模式 — 控制僅更新模擬狀態。",
    "MOCK / OFFLINE MODE — Enable and Apply change simulated state only; no physical CAN frames are sent.": "模擬 / 離線模式 — 啟用與套用僅更新模擬狀態，不會傳送實體 CAN frame。",
    "REAL CAN — MOTION LOCKED. Connect is RX/status only. M2 can transmit FD only after an explicit Discover, Safe Poll, Disable, or E-stop action. Software FD Disable is not a physical E-stop.": "實機 CAN — 動作已鎖定。連線只讀取 RX / 狀態。M2 僅會在明確操作探測、安全輪詢、停用或急停後傳送 FD。軟體 FD 停用不等同實體急停。",
    "MOCK / OFFLINE": "模擬 / 離線",
    "MOCK feed 50 Hz": "模擬回饋 50 Hz",
    "MOCK 0": "模擬 0",
    "MOCK 0 · no CAN TX": "模擬 0 · 未傳送 CAN",
    "FD-only poll · idle": "僅 FD 安全輪詢 · 閒置",
    "MOCK feedback only; no hardware discovery has run.": "僅顯示模擬回饋；未執行硬體探測。",
    "Mock backend; no CAN interface query is performed.": "模擬後端；不會查詢 CAN 介面。",
    "Not connected; the interface is not queried until Connect.": "尚未連線；按下連線前不會查詢介面。",
    "Interface state read successfully; no M2 TX lock diagnostic.": "介面狀態讀取成功；目前沒有 M2 TX 鎖定診斷。",
    "E-STOP / DISABLE ALL · FD ONLY": "急停 / 全部停用 · 僅 FD",
    "Enable · LOCKED": "啟用 · 已鎖定",
    "Disable (FD only)": "停用（僅 FD）",
    "Apply · LOCKED": "套用 · 已鎖定",
    "Movement Controls · LOCKED in M2 REAL CAN": "動作控制 · M2 實機 CAN 已鎖定",
    "Direct ID edit · LOCKED in REAL CAN": "直接編輯 ID · 實機 CAN 已鎖定",
    "MOCK E-STOP": "模擬急停",
    "REAL CAN E-STOP": "實機 CAN 急停",
    " · SPEC UNRESOLVED": " · 規格待釐清",
    "ID:": "ID：",
    ": CLEAR": "：未觸發",
    ": LATCHED": "：已鎖定",
    "MOCK 50": "模擬 50",
    "MOCK / OFFLINE — no physical CAN frames are sent by this GUI.": "模擬 / 離線 — 此 GUI 不會傳送實體 CAN frame。",
}

RUNTIME_ZH = {
    "SocketCAN connected; no CAN frame was transmitted.": "SocketCAN 已連線；未傳送任何 CAN frame。",
    "Starting FD-only discovery": "開始僅 FD 探測",
    "Discovery not started: CAN TX interlock is not satisfied.": "未開始探測：CAN TX 互鎖條件未滿足。",
    "Discovery / polling cancelled by E-stop.": "探測 / 輪詢已因急停取消。",
    "FD-only discovery running…": "僅 FD 馬達探測進行中…",
    "Mock backend connected; simulated feedback only.": "模擬後端已連線；僅顯示模擬回饋。",
    "CAN interface name is required.": "請輸入 CAN 介面名稱。",
    "Mock backend disconnected.": "模擬後端已中斷。",
    "SocketCAN disconnected; no frame sent on disconnect.": "SocketCAN 已中斷；中斷時未傳送 frame。",
    "Connect REAL CAN before starting discovery.": "請先連線至實機 CAN，再開始探測。",
    "Connect REAL CAN before starting safe feedback polling.": "請先連線至實機 CAN，再開始安全回饋輪詢。",
    "Discover motors or assign a supported ID before polling.": "請先探測馬達或指派支援的 ID，再開始輪詢。",
    "Manual joint mapping is available only from REAL CAN feedback.": "手動關節對應僅能使用實機 CAN 回饋。",
    "Select a detected motor and a Joint Slot first.": "請先選擇已偵測的馬達與關節槽位。",
    "Position target initialized from current mock feedback.": "位置目標已設為目前的模擬回饋位置。",
    "Direct ID editing is locked in REAL CAN; use detected-ID manual mapping.": "實機 CAN 模式已鎖定直接編輯 ID；請使用已偵測 ID 手動對應。",
    "Motor ID updated in mock configuration only.": "馬達 ID 僅更新於模擬設定。",
    "MOCK mode does not write config/motors.json.": "模擬模式不會寫入 config/motors.json。",
    "Enable is locked in M2 REAL CAN. No enable or movement frame can be sent.": "M2 實機 CAN 已鎖定啟用功能，不會傳送啟用或動作 frame。",
    "Requested Enable updated in mock state; no CAN frame sent.": "模擬狀態已更新為要求啟用；未傳送 CAN frame。",
    "No configured supported motor ID is available for FD-only Disable.": "沒有已設定且支援的馬達 ID 可供 FD 停用。",
    "Requested Enable cleared in mock state; no CAN frame sent.": "模擬狀態已清除啟用要求；未傳送 CAN frame。",
    "Apply is locked in M2 REAL CAN. No MIT control payload can be sent.": "M2 實機 CAN 已鎖定套用功能，不會傳送 MIT 控制 payload。",
    "Movement command editing is locked in M2 REAL CAN.": "M2 實機 CAN 已鎖定動作命令編輯。",
    "Mock target state updated; no MIT frame sent.": "模擬目標狀態已更新；未傳送 MIT frame。",
    "Mock Over Current injection is available for the Node 6 demo only.": "模擬過電流注入僅適用於 Node 6 示範。",
    "Injected mock MIT fault 0xA · Over Current. Control is locked.": "已注入模擬 MIT 故障 0xA · 過電流；控制已鎖定。",
    "REAL CAN E-stop latched; disconnected, so no CAN frame was sent.": "實機 CAN 急停已鎖定；目前未連線，因此沒有傳送 CAN frame。",
    "MOCK E-STOP latched; targets cleared; no FD or CAN frame sent.": "模擬急停已鎖定；目標已清除，未傳送 FD 或 CAN frame。",
    "Mock E-STOP latch reset. Motors remain disabled.": "模擬急停鎖定已重置；馬達仍維持停用。",
}

ERROR_NAME_ZH = {
    "Normal": "正常",
    "Startup failure / UVW open": "啟動失敗 / UVW 開路",
    "EEP abnormal": "EEP 異常",
    "Overspeed": "超速",
    "Encoder abnormal": "編碼器異常",
    "Parameter error": "參數錯誤",
    "Position beyond PMax": "位置超出 PMax",
    "Other protection": "其他保護",
    "Overvoltage": "過電壓",
    "Undervoltage": "欠電壓",
    "Over Current": "過電流",
    "MOS over-temperature": "MOS 過溫",
    "Motor over-temperature": "馬達過溫",
    "Communication timeout": "通訊逾時",
    "Overload": "過載",
    "Reserved": "保留",
}


class MotorCard(QFrame):
    """Selectable status card.  Single/double click never activates a motor."""

    selected = Signal(int)

    def __init__(
        self,
        slot_index: int,
        *,
        translate: Callable[[str], str],
        display_joint_name: Callable[[str], str],
    ) -> None:
        super().__init__()
        self.slot_index = slot_index
        self.tr = translate
        self.display_joint_name = display_joint_name
        self.setObjectName(f"motorCard_{slot_index}")
        self.setProperty("motorCard", True)
        self.setFrameShape(QFrame.Shape.StyledPanel)
        self.setMinimumSize(220, 128)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.setCursor(Qt.CursorShape.PointingHandCursor)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(9, 7, 9, 7)
        layout.setSpacing(4)
        header = QHBoxLayout()
        header.setSpacing(6)
        self.name_label = QLabel("Joint")
        self.name_label.setObjectName("motorCardName")
        self.id_label = QLabel(self.tr("ID: --"))
        self.id_label.setObjectName("motorCardId")
        header.addWidget(self.name_label)
        header.addStretch(1)
        header.addWidget(self.id_label)
        layout.addLayout(header)

        self.online_label = QLabel(self.tr("OFFLINE"))
        self.online_label.setObjectName("motorCardOnline")
        self.requested_label = QLabel(self.tr("Requested: DISABLED"))
        self.requested_label.setObjectName("motorCardRequested")
        state_row = QHBoxLayout()
        state_row.setSpacing(8)
        state_row.addWidget(self.online_label)
        state_row.addStretch(1)
        state_row.addWidget(self.requested_label)
        layout.addLayout(state_row)
        self.position_label = QLabel(f"{self.tr('P:')} -- rad")
        self.velocity_label = QLabel(f"{self.tr('V:')} -- rad/s")
        self.torque_label = QLabel(f"{self.tr('T:')} -- Nm")
        self.mos_label = QLabel(f"{self.tr('MOS NTC Raw:')} --")
        self.motor_temp_label = QLabel(f"{self.tr('Motor NTC Raw:')} --")
        self.error_label = QLabel(f"{self.tr('Error:')} 0x0 {self.tr('Normal')}")
        self.error_label.setObjectName("motorCardError")
        for label in (
            self.position_label,
            self.velocity_label,
            self.torque_label,
            self.mos_label,
            self.motor_temp_label,
            self.error_label,
        ):
            label.setObjectName("motorCardMetric" if label is not self.error_label else "motorCardError")
            label.setMinimumWidth(0)
            label.setToolTip(label.text())

        # A compact two-column readout keeps the overview legible at a glance.
        metrics = QGridLayout()
        metrics.setContentsMargins(0, 0, 0, 0)
        metrics.setHorizontalSpacing(10)
        metrics.setVerticalSpacing(2)
        metrics.addWidget(self.position_label, 0, 0)
        metrics.addWidget(self.velocity_label, 0, 1)
        metrics.addWidget(self.torque_label, 1, 0)
        metrics.addWidget(self.mos_label, 1, 1)
        metrics.addWidget(self.motor_temp_label, 2, 0)
        metrics.addWidget(self.error_label, 2, 1)
        layout.addLayout(metrics)

    def set_selected(self, selected: bool) -> None:
        self.setProperty("selected", selected)
        self.style().unpolish(self)
        self.style().polish(self)

    def update_record(self, config: MotorConfig, state: object, *, mock: bool = True) -> None:
        self.name_label.setText(self.display_joint_name(config.joint_name))
        if config.motor_id is None:
            motor_text = self.tr("ID: --")
        elif config.runtime_supported:
            motor_text = f"{self.tr('ID:')} {config.motor_id:02X}"
        else:
            motor_text = f"{self.tr('ID:')} {config.motor_id:02X}{self.tr(' · SPEC UNRESOLVED')}"
        self.id_label.setText(motor_text)
        online = bool(state.online)
        self.online_label.setText(
            self.tr("ONLINE") if online else self.tr("OFFLINE")
        )
        self.online_label.setProperty("online", online)
        self.requested_label.setText(
            self.tr("Requested: ENABLED" if state.requested_enable else "Requested: DISABLED")
        )
        self.position_label.setText(
            f"{self.tr('P:')} -- rad" if state.position_rad is None
            else f"{self.tr('P:')} {state.position_rad:.3f} rad"
        )
        self.velocity_label.setText(
            f"{self.tr('V:')} -- rad/s" if state.velocity_rad_s is None
            else f"{self.tr('V:')} {state.velocity_rad_s:.3f} rad/s"
        )
        self.torque_label.setText(
            f"{self.tr('T:')} -- Nm" if state.torque_nm is None
            else f"{self.tr('T:')} {state.torque_nm:.3f} Nm"
        )
        self.mos_label.setText(
            f"{self.tr('MOS NTC Raw:')} --" if state.mos_temp_raw is None
            else f"{self.tr('MOS NTC Raw:')} {state.mos_temp_raw}"
        )
        self.motor_temp_label.setText(
            f"{self.tr('Motor NTC Raw:')} --" if state.motor_temp_raw is None
            else f"{self.tr('Motor NTC Raw:')} {state.motor_temp_raw}"
        )
        is_chinese = self.tr("Normal") == "正常"
        error_name = ERROR_NAME_ZH.get(state.error_name, state.error_name) if is_chinese else state.error_name
        error_text = f"0x{state.error_code:X} {error_name}"
        if state.fault_latched:
            error_text += " · 已鎖存" if is_chinese else " · LATCHED"
        self.error_label.setText(f"{self.tr('Error:')} {error_text}")
        self.error_label.setProperty("fault", state.fault_latched)
        for label in (
            self.position_label,
            self.velocity_label,
            self.torque_label,
            self.mos_label,
            self.motor_temp_label,
            self.error_label,
        ):
            label.setToolTip(label.text())
        self.style().unpolish(self)
        self.style().polish(self)

    def mousePressEvent(self, event) -> None:  # noqa: N802 - Qt API name
        if event.button() == Qt.MouseButton.LeftButton:
            self.selected.emit(self.slot_index)
        super().mousePressEvent(event)

    def mouseDoubleClickEvent(self, event) -> None:  # noqa: N802 - Qt API name
        # Selection may already have happened on the preceding mouse press.
        # A double click intentionally has no command/action behavior.
        event.accept()


class MITControlPanel(QMainWindow):
    """Twelve-slot GUI; REAL CAN has an FD-only M2 transmission surface."""

    def __init__(
        self,
        *,
        config_path: str | Path = DEFAULT_CONFIG,
        manager: MotorManager | None = None,
        start_mock_feed: bool = True,
        worker_factory: Callable[[str], SocketCANWorker] | None = None,
    ) -> None:
        super().__init__()
        self.language = "en"
        self.config_path = Path(config_path)
        try:
            self.manager = manager or MotorManager(load_motor_configs(self.config_path))
        except (MotorModelError, MotorManagerError) as exc:
            raise ValueError(f"invalid GUI motor configuration: {exc}") from exc
        self.mock_feedback = MockFeedbackGenerator(self.manager)
        self.selected_slot = 1
        self.backend_type = BackendType.MOCK
        self._worker_factory = worker_factory or SocketCANWorker
        self.real_worker: SocketCANWorker | None = None
        self.real_connected = False
        self.real_health: BusHealth | None = None
        self._connect_pending = False
        self._discovery_active = False
        self.safe_poll_active = False
        self._mapping_combo_ids: tuple[int, ...] = ()
        self._mock_connected = False
        self._last_event_message = "MOCK / OFFLINE — no physical CAN frames are sent by this GUI."
        self._discovery_message_source = "Discovery has not been run."
        self._mapping_warning_source = ""
        self._bus_diagnostic_source = "Mock backend; no CAN interface query is performed."
        # Node 8 and TPDO1-4 were observed in the user's 500 kbit/s capture.
        self._imu_node_id = 8
        self._imu_tpdo_latest: dict[int, CanopenImuTpdo] = {}
        self._imu_tpdo_last_rx: dict[int, float] = {}
        self._imu_tpdo_counts = {number: 0 for number in range(1, 5)}
        self._imu_tpdo_recent_rx = {number: deque() for number in range(1, 5)}
        self._imu_malformed_frames = 0
        self._imu_mock_samples = {
            number: sample
            for sample in (
                decode_imu_canopen_tpdo(0x188, bytes.fromhex("01001000E603")),
                decode_imu_canopen_tpdo(0x288, bytes.fromhex("0000FDFF0000")),
                decode_imu_canopen_tpdo(0x388, bytes.fromhex("F4FF5D004600")),
                decode_imu_canopen_tpdo(0x488, bytes.fromhex("0C275200F6FF3D00")),
            )
            if sample is not None
            for number in (sample.tpdo_number,)
        }

        self.setWindowTitle("Quadruped Motor Direct Debug")
        self.setObjectName("quadrupedMotorDirectDebug")
        self.resize(1580, 980)
        self.setMinimumSize(1120, 760)
        self._build_ui()
        self._reset_imu_telemetry()
        self._apply_style()
        self._apply_language()
        self.refresh_view()

        self._mock_timer = QTimer(self)
        self._mock_timer.setInterval(1000 // CONTROL_RATE_HZ)
        self._mock_timer.timeout.connect(self._mock_tick)
        if start_mock_feed:
            self._mock_connected = True
            self._mock_timer.start()

        self._age_timer = QTimer(self)
        self._age_timer.setInterval(250)
        self._age_timer.timeout.connect(self._refresh_live_state)
        self._age_timer.start()
        self._update_backend_display()
        self._show_event(self._last_event_message)

    def tr(self, english_text: str) -> str:
        """Translate fixed UI copy while keeping identifiers and CAN states stable."""
        if self.language == "zh":
            return ZH_TEXT.get(english_text, english_text)
        return english_text

    def display_joint_name(self, name: str) -> str:
        if self.language == "zh" and name.startswith("Joint "):
            suffix = name.removeprefix("Joint ")
            if suffix.isdigit():
                return f"關節 {suffix}"
        return name

    @staticmethod
    def canonical_joint_name(name: str) -> str:
        value = name.strip()
        if value.startswith("關節 ") and value.removeprefix("關節 ").isdigit():
            return f"Joint {value.removeprefix('關節 ')}"
        return value

    def _language_changed(self, _index: int) -> None:
        language = self.language_combo.currentData()
        if language not in {"en", "zh"}:
            return
        self.language = language
        self._apply_language()
        self._update_backend_display()
        self.refresh_view()
        self._show_event(self._last_event_message)
        self.discovery_status_label.setText(self._localize_runtime_message(self._discovery_message_source))
        self.mapping_warning_label.setText(self._localize_runtime_message(self._mapping_warning_source))
        self.bus_diagnostic_label.setText(self._localize_runtime_message(self._bus_diagnostic_source))

    def _apply_language(self) -> None:
        """Retranslate static widget captions; live values are regenerated below."""
        self.setWindowTitle(self.tr("Quadruped Motor Direct Debug"))
        for widget in self.findChildren(QLabel):
            if widget.property("dynamicText"):
                continue
            source = widget.property("englishSource")
            if source is None:
                source = widget.text()
                widget.setProperty("englishSource", source)
            widget.setText(self.tr(str(source)))
        for widget in self.findChildren(QPushButton):
            if widget.property("dynamicText"):
                continue
            source = widget.property("englishSource")
            if source is None:
                source = widget.text()
                widget.setProperty("englishSource", source)
            widget.setText(self.tr(str(source)))
        for widget in self.findChildren(QGroupBox):
            if widget.property("dynamicTitle"):
                continue
            source = widget.property("englishTitle")
            if source is None:
                source = widget.title()
                widget.setProperty("englishTitle", source)
            widget.setTitle(self.tr(str(source)))

        for index, key in enumerate(("overview", "detail", "mapping", "imu", "diagnostics")):
            self.main_tabs.setTabText(index, self.tr(self._main_tab_titles[key]))
        self.imu_tpdo_table.setHorizontalHeaderLabels(tuple(
            self.tr(label) for label in (
                "TPDO", "CAN ID", "Frames", "Rate", "Age", "Decoded Values",
            )
        ))
        self.language_label.setText(self.tr("Language"))
        self.backend_combo.setItemText(0, self.tr("MOCK"))
        self.backend_combo.setItemText(1, self.tr("REAL CAN"))
        for index, label in enumerate(("Disabled", "Position", "Velocity", "Raw MIT")):
            self.mode_combo.setItemText(index, self.tr(label))

        mapping_slot = self.mapping_slot_combo.currentData()
        self.mapping_slot_combo.blockSignals(True)
        self.mapping_slot_combo.clear()
        for slot_index in range(1, 13):
            config = self.manager.get_motor(slot_index).config
            shown_name = self.display_joint_name(config.joint_name)
            self.mapping_slot_combo.addItem(
                f"{shown_name} · Slot {slot_index:02d}", slot_index
            )
        index = self.mapping_slot_combo.findData(mapping_slot)
        self.mapping_slot_combo.setCurrentIndex(max(0, index))
        self.mapping_slot_combo.blockSignals(False)

        motor_id = self.motor_id_combo.currentData()
        self.motor_id_combo.blockSignals(True)
        self.motor_id_combo.clear()
        self.motor_id_combo.addItem(self.tr("Unassigned"), None)
        for low, high in ((0x01, 0x0F), (0x21, 0x2F), (0x41, 0x4F), (0x61, 0x6F)):
            for configured_id in range(low, high + 1):
                suffix = " · SPEC UNRESOLVED" if configured_id > 0x0F else ""
                self.motor_id_combo.addItem(f"0x{configured_id:02X}{suffix}", configured_id)
        index = self.motor_id_combo.findData(motor_id)
        self.motor_id_combo.setCurrentIndex(max(0, index))
        self.motor_id_combo.blockSignals(False)

        self.discovery_table.setHorizontalHeaderLabels(tuple(
            self.tr(label) for label in (
                "ID", "Feedback ID", "Status", "Error", "Position (rad)",
                "Velocity (rad/s)", "ΔP (rad)",
            )
        ))

    def _build_ui(self) -> None:
        central = QWidget()
        root = QVBoxLayout(central)
        root.setContentsMargins(14, 12, 14, 12)
        root.setSpacing(10)

        title_row = QHBoxLayout()
        self.title_label = QLabel("Quadruped Motor Direct Debug")
        self.title_label.setObjectName("pageTitle")
        title_row.addWidget(self.title_label)
        title_row.addStretch(1)
        self.backend_badge = QLabel("BACKEND: MOCK / OFFLINE")
        self.backend_badge.setObjectName("mockBadge")
        self.backend_badge.setProperty("dynamicText", True)
        title_row.addWidget(self.backend_badge)
        self.language_label = QLabel("Language")
        title_row.addWidget(self.language_label)
        self.language_combo = QComboBox()
        self.language_combo.setObjectName("languageCombo")
        self.language_combo.addItem("English", "en")
        self.language_combo.addItem("繁體中文", "zh")
        self.language_combo.currentIndexChanged.connect(self._language_changed)
        title_row.addWidget(self.language_combo)
        root.addLayout(title_row)

        warning = QLabel("MOCK / OFFLINE MODE — controls update simulated state only.")
        self.safety_notice = warning
        warning.setObjectName("safetyNotice")
        warning.setProperty("dynamicText", True)
        warning.setWordWrap(True)
        root.addWidget(warning)

        self._main_tab_titles = {
            "overview": "Motor Overview",
            "detail": "Motor Detail",
            "mapping": "Mapping / Commissioning",
            "imu": "IMU / CANopen",
            "diagnostics": "CAN / Diagnostics",
        }
        self.main_tabs = QTabWidget()
        self.main_tabs.setObjectName("mainFunctionTabs")
        root.addWidget(self.main_tabs, 1)

        # Overview page: all twelve cards have a dedicated page, away from
        # command editing, mapping controls, and bus diagnostics.
        overview_page = QWidget()
        overview_layout = QVBoxLayout(overview_page)
        self.overview_selected_label = QLabel("Selected: Joint 01")
        self.overview_selected_label.setObjectName("muted")
        self.overview_selected_label.setProperty("dynamicText", True)
        overview_layout.addWidget(self.overview_selected_label)
        overview_group = QGroupBox("12 Motor Overview")
        overview_grid = QGridLayout(overview_group)
        overview_grid.setContentsMargins(8, 12, 8, 8)
        overview_grid.setSpacing(8)
        overview_grid.setAlignment(Qt.AlignmentFlag.AlignTop)
        self.cards: dict[int, MotorCard] = {}
        for slot_index in range(1, 13):
            card = MotorCard(
                slot_index,
                translate=self.tr,
                display_joint_name=self.display_joint_name,
            )
            for dynamic_label in (
                card.name_label, card.id_label, card.online_label,
                card.requested_label, card.position_label, card.velocity_label,
                card.torque_label, card.mos_label, card.motor_temp_label,
                card.error_label,
            ):
                dynamic_label.setProperty("dynamicText", True)
            card.selected.connect(self.select_slot)
            self.cards[slot_index] = card
            row, column = divmod(slot_index - 1, 4)
            overview_grid.addWidget(card, row, column)
        # Route unused height to a single blank row under the cards so each
        # overview row stays grouped instead of being spread across the page.
        overview_grid.setRowStretch(3, 1)
        overview_scroll = QScrollArea()
        overview_scroll.setWidgetResizable(True)
        overview_scroll.setWidget(overview_group)
        overview_layout.addWidget(overview_scroll, 1)
        self.main_tabs.addTab(overview_page, self.tr(self._main_tab_titles["overview"]))

        # Detail page: selected motor feedback and local/mock-only controls.
        self.detail_group = QGroupBox("Selected Motor Detail")
        detail_layout = QVBoxLayout(self.detail_group)
        self.selected_title = QLabel("Joint 01")
        self.selected_title.setObjectName("selectedTitle")
        self.selected_title.setProperty("dynamicText", True)
        detail_layout.addWidget(self.selected_title)
        self.mapping_label = QLabel("Joint-to-motor mapping: unconfirmed")
        self.mapping_label.setObjectName("muted")
        self.mapping_label.setProperty("dynamicText", True)
        detail_layout.addWidget(self.mapping_label)

        feedback_group = QGroupBox("Feedback")
        feedback_form = QFormLayout(feedback_group)
        self.detail_values: dict[str, QLabel] = {}
        for key, label in (
            ("motor_id", "Motor ID"),
            ("can_ids", "Command / Feedback ID"),
            ("online", "Online"),
            ("feedback_age", "Feedback age"),
            ("position_rad", "Position (rad)"),
            ("position_deg", "Position (deg)"),
            ("velocity", "Velocity (rad/s)"),
            ("torque", "Torque (Nm)"),
            ("mos", "MOS NTC Raw"),
            ("motor_temp", "Motor NTC Raw"),
            ("error", "Error code / text"),
        ):
            value = QLabel("--")
            value.setProperty("dynamicText", True)
            value.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
            self.detail_values[key] = value
            feedback_form.addRow(label, value)
        detail_layout.addWidget(feedback_group)

        config_group = QGroupBox("Slot Configuration")
        config_form = QFormLayout(config_group)
        self.motor_id_combo = QComboBox()
        self.motor_id_combo.setObjectName("motorIdCombo")
        self.motor_id_combo.addItem("Unassigned", None)
        for low, high in ((0x01, 0x0F), (0x21, 0x2F), (0x41, 0x4F), (0x61, 0x6F)):
            for motor_id in range(low, high + 1):
                suffix = " · SPEC UNRESOLVED" if motor_id > 0x0F else ""
                self.motor_id_combo.addItem(f"0x{motor_id:02X}{suffix}", motor_id)
        config_form.addRow("Configurable Motor ID", self.motor_id_combo)
        self.apply_id_button = QPushButton("Assign ID to this mock slot")
        self.apply_id_button.clicked.connect(self._assign_motor_id)
        config_form.addRow(self.apply_id_button)
        self.save_config_button = QPushButton("Save local JSON config")
        self.save_config_button.clicked.connect(self._save_config)
        config_form.addRow(self.save_config_button)
        detail_layout.addWidget(config_group)

        self.command_group = QGroupBox("Mock Command")
        self.command_group.setProperty("dynamicTitle", True)
        command_form = QFormLayout(self.command_group)
        self.mode_combo = QComboBox()
        for mode, label in (
            (ControlMode.DISABLED, "Disabled"),
            (ControlMode.POSITION, "Position"),
            (ControlMode.VELOCITY, "Velocity"),
            (ControlMode.RAW_MIT, "Raw MIT"),
        ):
            self.mode_combo.addItem(label, mode)
        self.mode_combo.currentIndexChanged.connect(self._mode_changed)
        command_form.addRow("Mode", self.mode_combo)

        self.command_inputs: dict[str, QDoubleSpinBox] = {}
        definitions = (
            ("position", "Target Position (rad)", -12.5, 12.5, 3),
            ("velocity", "Target Velocity (rad/s)", -65.0, 65.0, 3),
            ("kp", "Kp", 0.0, 500.0, 3),
            ("kd", "Kd", 0.0, 5.0, 3),
            ("torque_ff", "Torque FF (Nm)", -18.0, 18.0, 3),
        )
        for key, label, minimum, maximum, decimals in definitions:
            spin = QDoubleSpinBox()
            spin.setObjectName(f"command_{key}")
            spin.setRange(minimum, maximum)
            spin.setDecimals(decimals)
            spin.setSingleStep(0.1 if key in {"velocity", "torque_ff"} else 0.01)
            spin.setKeyboardTracking(False)
            self.command_inputs[key] = spin
            command_form.addRow(label, spin)
        detail_layout.addWidget(self.command_group)

        button_row = QGridLayout()
        self.enable_button = QPushButton("Enable (Mock)")
        self.enable_button.setObjectName("enableButton")
        self.enable_button.setProperty("dynamicText", True)
        self.enable_button.clicked.connect(self._request_enable)
        self.disable_button = QPushButton("Disable (Mock)")
        self.disable_button.setProperty("dynamicText", True)
        self.disable_button.clicked.connect(self._request_disable)
        self.apply_button = QPushButton("Apply (Mock State)")
        self.apply_button.setProperty("dynamicText", True)
        self.apply_button.clicked.connect(self._apply_command)
        self.current_position_button = QPushButton("Use Current Position")
        self.current_position_button.clicked.connect(self._use_current_position)
        self.inject_fault_button = QPushButton("Inject 0xA Over Current (Mock)")
        self.inject_fault_button.clicked.connect(self._inject_overcurrent)
        for index, button in enumerate((
            self.enable_button, self.disable_button, self.apply_button,
            self.current_position_button, self.inject_fault_button,
        )):
            button_row.addWidget(button, index // 2, index % 2)
        detail_layout.addLayout(button_row)
        detail_scroll = QScrollArea()
        detail_scroll.setObjectName("selectedDetailScroll")
        detail_scroll.setWidgetResizable(True)
        detail_scroll.setWidget(self.detail_group)
        self.main_tabs.addTab(detail_scroll, self.tr(self._main_tab_titles["detail"]))

        # Mapping page: discovery and explicit human assignment are isolated.
        mapping_page = QWidget()
        mapping_layout = QVBoxLayout(mapping_page)
        mapping_intro = QLabel(
            "Move one physical joint by hand with Servo OFF. Observe live feedback, then assign the detected ID manually."
        )
        mapping_intro.setWordWrap(True)
        mapping_layout.addWidget(mapping_intro)
        self.detected_count_label = QLabel("Detected: 0 motors")
        self.detected_count_label.setObjectName("selectedTitle")
        self.detected_count_label.setProperty("dynamicText", True)
        mapping_layout.addWidget(self.detected_count_label)
        self.discovery_status_label = QLabel("Discovery has not been run.")
        self.discovery_status_label.setProperty("dynamicText", True)
        mapping_layout.addWidget(self.discovery_status_label)
        self.mapping_warning_label = QLabel("")
        self.mapping_warning_label.setObjectName("mappingWarning")
        self.mapping_warning_label.setProperty("dynamicText", True)
        self.mapping_warning_label.setWordWrap(True)
        mapping_layout.addWidget(self.mapping_warning_label)

        self.discovery_table = QTableWidget(0, 7)
        self.discovery_table.setObjectName("discoveryTable")
        self.discovery_table.setHorizontalHeaderLabels((
            "ID", "Feedback ID", "Status", "Error", "Position (rad)", "Velocity (rad/s)", "ΔP (rad)"
        ))
        self.discovery_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.discovery_table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.discovery_table.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
        self.discovery_table.horizontalHeader().setStretchLastSection(True)
        self.discovery_table.itemSelectionChanged.connect(self._mapping_table_selected)
        mapping_layout.addWidget(self.discovery_table, 1)

        mapping_group = QGroupBox("Manual Joint Mapping")
        mapping_form = QFormLayout(mapping_group)
        self.mapping_slot_combo = QComboBox()
        for slot_index in range(1, 13):
            config = self.manager.get_motor(slot_index).config
            self.mapping_slot_combo.addItem(
                f"{self.display_joint_name(config.joint_name)} · Slot {slot_index:02d}",
                slot_index,
            )
        self.mapping_slot_combo.currentIndexChanged.connect(self._mapping_slot_changed)
        mapping_form.addRow("Joint Slot", self.mapping_slot_combo)
        self.mapping_joint_name = QLineEdit("Joint 01")
        mapping_form.addRow("Joint Name", self.mapping_joint_name)
        self.mapping_motor_combo = QComboBox()
        self.mapping_motor_combo.addItem("Select detected motor ID", None)
        mapping_form.addRow("Detected Motor ID", self.mapping_motor_combo)
        self.assign_mapping_button = QPushButton("Assign ID to Joint Slot")
        self.assign_mapping_button.clicked.connect(self._assign_detected_motor)
        mapping_form.addRow(self.assign_mapping_button)
        mapping_layout.addWidget(mapping_group)
        self.main_tabs.addTab(mapping_page, self.tr(self._main_tab_titles["mapping"]))

        imu_page = self._build_imu_page()
        self.main_tabs.addTab(imu_page, self.tr(self._main_tab_titles["imu"]))

        # Keep common connection controls in a compact always-visible toolbar,
        # following A_HMI's quick-toolbar pattern. Connect remains RX/status
        # only in M2.
        diagnostics_page = QWidget()
        diagnostics_layout = QVBoxLayout(diagnostics_page)
        self.backend_combo = QComboBox()
        self.backend_combo.setObjectName("backendCombo")
        self.backend_combo.addItem("MOCK", BackendType.MOCK)
        self.backend_combo.addItem("REAL CAN", BackendType.SOCKETCAN)
        self.backend_combo.currentIndexChanged.connect(self._backend_changed)
        self.interface_input = QLineEdit("")
        self.interface_input.setPlaceholderText("Select the confirmed SocketCAN interface")
        self.interface_input.setObjectName("canInterfaceInput")
        self.interface_input.setMaximumWidth(160)
        self.connect_button = QPushButton("Connect")
        self.connect_button.clicked.connect(self._connect_backend)
        self.disconnect_button = QPushButton("Disconnect")
        self.disconnect_button.clicked.connect(self._disconnect_backend)
        self.discover_button = QPushButton("Discover Motors")
        self.discover_button.clicked.connect(self._confirm_and_discover)
        self.start_poll_button = QPushButton("Start Safe Feedback Poll")
        self.start_poll_button.clicked.connect(self._start_safe_poll)
        self.stop_poll_button = QPushButton("Stop Safe Poll")
        self.stop_poll_button.clicked.connect(self._stop_safe_poll)

        self.connection_bar = QFrame()
        self.connection_bar.setObjectName("connectionBar")
        connection_layout = QHBoxLayout(self.connection_bar)
        connection_layout.setContentsMargins(10, 6, 10, 6)
        connection_layout.setSpacing(8)
        backend_label = QLabel("Backend")
        interface_label = QLabel("Interface")
        connection_layout.addWidget(backend_label)
        connection_layout.addWidget(self.backend_combo)
        connection_layout.addSpacing(10)
        connection_layout.addWidget(interface_label)
        connection_layout.addWidget(self.interface_input)
        connection_layout.addWidget(self.connect_button)
        connection_layout.addWidget(self.disconnect_button)
        connection_layout.addStretch(1)
        # title row and safety notice are first; place the quick toolbar before
        # the main function pages so connection state/actions are easy to find.
        root.insertWidget(2, self.connection_bar)

        backend_group = QGroupBox("Discovery / Safe Polling")
        backend_layout = QHBoxLayout(backend_group)
        backend_layout.addWidget(self.discover_button)
        backend_layout.addWidget(self.start_poll_button)
        backend_layout.addWidget(self.stop_poll_button)
        backend_layout.addStretch(1)
        diagnostics_layout.addWidget(backend_group)

        status_group = QGroupBox("CAN / System Status (read-only interface diagnostics)")
        status_layout = QGridLayout(status_group)
        self.status_labels: dict[str, QLabel] = {}
        self.status_name_labels: dict[str, QLabel] = {}
        status_items = (
            ("backend", "Backend", "MOCK / OFFLINE"),
            ("interface", "Interface", "not selected"),
            ("link_state", "Interface", "OFFLINE"),
            ("bus_state", "CAN State", "MOCK / OFFLINE"),
            ("bitrate", "Bitrate", "--"),
            ("rx_packets", "RX Packets", "--"),
            ("tx_packets", "TX Packets", "--"),
            ("rx_errors", "RX Errors", "--"),
            ("tx_errors", "TX Errors", "--"),
            ("rx_dropped", "RX Dropped", "--"),
            ("tx_dropped", "TX Dropped", "--"),
            ("bus_errors", "Bus Errors", "--"),
            ("control_rate", "Safe Poll Rate", "MOCK feed 50 Hz"),
            ("rx_rate", "RX Frames/s", "MOCK 0"),
            ("tx_rate", "TX Frames/s", "MOCK 0 · no CAN TX"),
        )
        for index, (key, label, initial) in enumerate(status_items):
            row, column = divmod(index, 4)
            item = QWidget()
            item_layout = QVBoxLayout(item)
            item_layout.setContentsMargins(2, 0, 2, 0)
            name_label = QLabel(label)
            name_label.setObjectName("statusName")
            self.status_name_labels[key] = name_label
            value_label = QLabel(initial)
            value_label.setObjectName("statusValue")
            value_label.setProperty("dynamicText", True)
            self.status_labels[key] = value_label
            item_layout.addWidget(name_label)
            item_layout.addWidget(value_label)
            status_layout.addWidget(item, row, column)
        self.bus_diagnostic_label = QLabel("Mock backend; no CAN interface query is performed.")
        self.bus_diagnostic_label.setObjectName("mappingWarning")
        self.bus_diagnostic_label.setProperty("dynamicText", True)
        self.bus_diagnostic_label.setWordWrap(True)
        status_layout.addWidget(self.bus_diagnostic_label, 4, 0, 1, 4)
        diagnostics_layout.addWidget(status_group)
        diagnostics_layout.addStretch(1)
        self.main_tabs.addTab(diagnostics_page, self.tr(self._main_tab_titles["diagnostics"]))

        safety_row = QHBoxLayout()
        self.estop_button = QPushButton("EMERGENCY STOP · MOCK ONLY")
        self.estop_button.setObjectName("estopButton")
        self.estop_button.setProperty("dynamicText", True)
        self.estop_button.clicked.connect(self._mock_estop)
        self.reset_estop_button = QPushButton("Reset E-Stop (Mock)")
        self.reset_estop_button.setProperty("dynamicText", True)
        self.reset_estop_button.clicked.connect(self._reset_estop)
        self.global_state_label = QLabel("MOCK E-STOP: CLEAR")
        self.global_state_label.setObjectName("globalState")
        self.global_state_label.setProperty("dynamicText", True)
        safety_row.addWidget(self.estop_button)
        safety_row.addWidget(self.reset_estop_button)
        safety_row.addStretch(1)
        safety_row.addWidget(self.global_state_label)
        root.addLayout(safety_row)

        self.event_log = QLabel("MOCK / OFFLINE — no physical CAN frames are sent by this GUI.")
        self.event_log.setObjectName("eventLog")
        self.event_log.setProperty("dynamicText", True)
        self.event_log.setWordWrap(True)
        root.addWidget(self.event_log)
        self.setCentralWidget(central)

    def _build_imu_page(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(12, 10, 12, 10)
        layout.setSpacing(10)

        title = QLabel("HI14 CANopen Telemetry")
        title.setObjectName("selectedTitle")
        layout.addWidget(title)
        notice = QLabel("Read-only monitor. No NMT or SDO frames are sent.")
        notice.setWordWrap(True)
        notice.setObjectName("mappingWarning")
        layout.addWidget(notice)

        status_group = QGroupBox("IMU Status")
        status_layout = QFormLayout(status_group)
        self.imu_status_value = QLabel("MOCK sample · no CAN transmission")
        self.imu_status_value.setProperty("dynamicText", True)
        self.imu_node_value = QLabel("Node ID: 08 (observed)")
        self.imu_node_value.setProperty("dynamicText", True)
        self.imu_interface_value = QLabel("MOCK / OFFLINE")
        self.imu_interface_value.setProperty("dynamicText", True)
        self.imu_rx_summary_value = QLabel("4 TPDO types · sample data")
        self.imu_rx_summary_value.setProperty("dynamicText", True)
        status_layout.addRow("Status", self.imu_status_value)
        status_layout.addRow("Node ID", self.imu_node_value)
        status_layout.addRow("Backend Interface", self.imu_interface_value)
        status_layout.addRow("TPDO Reception", self.imu_rx_summary_value)
        layout.addWidget(status_group)

        tpdo_group = QGroupBox("TPDO Reception")
        tpdo_layout = QVBoxLayout(tpdo_group)
        self.imu_tpdo_table = QTableWidget(4, 6)
        self.imu_tpdo_table.setObjectName("imuTpdoTable")
        self.imu_tpdo_table.setHorizontalHeaderLabels((
            "TPDO", "CAN ID", "Frames", "Rate", "Age", "Decoded Values",
        ))
        self.imu_tpdo_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.imu_tpdo_table.setSelectionMode(QTableWidget.SelectionMode.NoSelection)
        self.imu_tpdo_table.verticalHeader().setVisible(False)
        header = self.imu_tpdo_table.horizontalHeader()
        for column in range(5):
            header.setSectionResizeMode(column, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(5, QHeaderView.ResizeMode.Stretch)
        self.imu_tpdo_table.setMinimumHeight(190)
        tpdo_layout.addWidget(self.imu_tpdo_table)
        layout.addWidget(tpdo_group, 1)
        layout.addStretch(1)
        return page

    def _apply_style(self) -> None:
        self.setStyleSheet(
            """
            QMainWindow, QWidget { background: #f2f5f7; color: #26343d; font-size: 13px; }
            QLabel { background: transparent; }
            QGroupBox { background: #ffffff; border: 1px solid #c7d0d7; border-radius: 3px; margin-top: 8px; padding-top: 8px; }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; color: #435966; font-weight: 600; }
            QFrame#connectionBar { background: #ffffff; border: 1px solid #c7d0d7; border-radius: 3px; }
            QFrame[motorCard="true"] { border: 1px solid #c7d0d7; border-radius: 3px; background: #ffffff; }
            QFrame[motorCard="true"][selected="true"] { border: 2px solid #1976a8; }
            QLabel#pageTitle { font-size: 22px; font-weight: 600; color: #244b62; }
            QLabel#selectedTitle { font-size: 18px; font-weight: 600; color: #244b62; }
            QLabel#mockBadge { color: #725513; background: #fff0c2; padding: 5px 9px; border: 1px solid #e4cf8d; border-radius: 3px; font-weight: 700; }
            QLabel#safetyNotice { color: #725513; background: #fff7e2; padding: 6px 8px; border-left: 3px solid #d2a73f; }
            QLabel#statusName, QLabel#muted { color: #607581; }
            QLabel#statusValue { font-weight: 600; color: #26343d; }
            QLabel#mappingWarning { color: #8a5918; font-weight: 700; }
            QLabel#motorCardName { font-weight: 700; color: #26343d; }
            QLabel#motorCardId { color: #536976; font-weight: 600; }
            QLabel#motorCardMetric { color: #344853; font-size: 12px; }
            QLabel#motorCardOnline[online="true"] { color: #167647; font-weight: 700; }
            QLabel#motorCardOnline[online="false"] { color: #687984; font-weight: 600; }
            QLabel#motorCardError[fault="true"] { color: #b4232b; font-weight: 700; }
            QPushButton { background: #e7edf1; color: #26343d; border: 1px solid #bac7cf; border-radius: 3px; padding: 6px 9px; }
            QPushButton:hover:enabled { background: #dce7ed; }
            QPushButton:disabled { color: #89969d; background: #eef1f3; }
            QPushButton#enableButton { border-color: #76a98d; }
            QPushButton#estopButton { color: #ffffff; background: #b4232b; border: 2px solid #921a21; border-radius: 3px; font-weight: 800; padding: 9px 14px; }
            QComboBox, QDoubleSpinBox, QLineEdit, QTableWidget { background: #ffffff; color: #26343d; border: 1px solid #bdc9d1; border-radius: 3px; padding: 4px; }
            QTabWidget::pane { background: #ffffff; border: 1px solid #c7d0d7; }
            QTabBar::tab { background: #e8edf0; color: #435966; border: 1px solid #c7d0d7; border-bottom: none; padding: 7px 12px; margin-right: 2px; }
            QTabBar::tab:selected { background: #ffffff; color: #155d84; font-weight: 700; }
            QLabel#globalState { color: #167647; font-weight: 700; }
            QLabel#globalState[latched="true"] { color: #b4232b; }
            QLabel#eventLog { color: #354a56; background: #e8edf0; padding: 6px 8px; border: 1px solid #c7d0d7; border-radius: 3px; }
            """
        )

    def _localize_runtime_message(self, message: str) -> str:
        if self.language != "zh":
            return message
        if ". " in message:
            return ". ".join(self._localize_runtime_message(part) for part in message.split(". "))
        translated = RUNTIME_ZH.get(message, self.tr(message))
        if translated != message:
            return translated
        if message.startswith("Discovery complete · received feedback from "):
            count = message.removeprefix("Discovery complete · received feedback from ").split(" ", 1)[0]
            return f"探測完成 · 收到 {count} 顆馬達的回饋。"
        if message.startswith("Starting FD-only discovery"):
            return message.replace("Starting FD-only discovery", "開始僅 FD 探測", 1)
        if message.startswith("Detected ") and message.endswith(" motor(s)"):
            count = message.removeprefix("Detected ").removesuffix(" motor(s)")
            return f"已偵測到 {count} 顆馬達"
        if message.startswith("Probed 0x"):
            return message.replace("Probed", "已探測", 1)
        if message.startswith("SAFE DISABLED POLL · FD ONLY · SERVO OFF · "):
            return message.replace(
                "SAFE DISABLED POLL · FD ONLY · SERVO OFF · ",
                "安全停用輪詢 · 僅 FD · SERVO OFF · ",
                1,
            ).replace(" Hz per ID", " Hz / ID")
        if "POSSIBLE DUPLICATE MOTOR ID / CAN BUS COLLISION" in message:
            return message.replace(
                "POSSIBLE DUPLICATE MOTOR ID / CAN BUS COLLISION",
                "可能有重複馬達 ID / CAN Bus 碰撞",
            )
        if message.startswith("CAN error frame received;"):
            return "收到 CAN error frame；請檢查 CAN 計數與接線。"
        if message.startswith("Interface is ") and "; bring it UP" in message:
            state = message.removeprefix("Interface is ").split(";", 1)[0]
            return f"CAN 介面狀態為 {state}；請依系統程序將介面設為 UP。"
        if message.startswith("Observed bitrate is "):
            values = message.removeprefix("Observed bitrate is ").split(";", 1)[0]
            return f"目前 CAN bitrate 為 {values}；請確認匯流排設定。"
        if message.startswith("CAN bitrate is unavailable"):
            return "無法讀取 CAN bitrate；M2 FD 傳送已鎖定。"
        if message.startswith("Hardware listen-only is active"):
            return "硬體 listen-only 已啟用；M2 FD 傳送已鎖定。"
        if message.startswith("Hardware listen-only state is unknown"):
            return "硬體 listen-only 狀態未知；M2 FD 傳送已鎖定。"
        if message.startswith("CAN state is ") and "M2 FD transmission requires" in message:
            state = message.removeprefix("CAN state is ").split(";", 1)[0]
            return f"CAN 狀態為 {state}；M2 FD 傳送要求 ERROR-ACTIVE。"
        if message.startswith("Opening ") and "; Connect does not transmit CAN frames." in message:
            interface = message.removeprefix("Opening ").split(";", 1)[0]
            return f"正在開啟 {interface}；Connect 不會傳送 CAN frame。"
        if message.startswith("Assigned detected motor ID "):
            return message.replace(
                "Assigned detected motor ID ", "已將偵測到的馬達 ID "
            ).replace("; no ID write was sent.", " 指派完成；未寫入馬達 ID。")
        if message.startswith("[ERROR] "):
            return "[錯誤] " + message.removeprefix("[ERROR] ")
        if message.startswith("[WARNING] "):
            return "[警告] " + message.removeprefix("[WARNING] ")
        return message

    def _set_discovery_status(self, message: str) -> None:
        self._discovery_message_source = message
        self.discovery_status_label.setText(self._localize_runtime_message(message))

    def _set_mapping_warning(self, message: str) -> None:
        self._mapping_warning_source = message
        self.mapping_warning_label.setText(self._localize_runtime_message(message))

    def _set_bus_diagnostic(self, message: str) -> None:
        self._bus_diagnostic_source = message
        self.bus_diagnostic_label.setText(self._localize_runtime_message(message))

    def _backend_changed(self, _index: int) -> None:
        if self.real_connected or self._connect_pending:
            return
        data = self.backend_combo.currentData()
        try:
            new_backend = data if isinstance(data, BackendType) else BackendType(data)
        except (TypeError, ValueError):
            return
        if new_backend is self.backend_type:
            return
        self.backend_type = new_backend
        self.manager.mark_all_offline()
        self.manager.discovered_motors.clear()
        self.mock_feedback = MockFeedbackGenerator(self.manager)
        self._reset_imu_telemetry()
        if self.backend_type is BackendType.MOCK:
            self._mock_connected = True
            self._mock_timer.start()
        else:
            self._mock_connected = False
            self._mock_timer.stop()
        self._update_backend_display()
        self.refresh_view()

    def _update_backend_display(self) -> None:
        if self.backend_type is BackendType.MOCK:
            self.backend_badge.setText(self.tr("BACKEND: MOCK / OFFLINE"))
            self.safety_notice.setText(
                self.tr("MOCK / OFFLINE MODE — Enable and Apply change simulated state only; no physical CAN frames are sent.")
            )
            self.status_labels["backend"].setText(self.tr("MOCK / OFFLINE"))
            self.status_labels["interface"].setText(
                f"{self.interface_input.text()} · " + ("未查詢" if self.language == "zh" else "not queried")
            )
            self.status_labels["link_state"].setText(self.tr("MOCK"))
            self.status_labels["bus_state"].setText(self.tr("MOCK / OFFLINE"))
            self.status_labels["bitrate"].setText("--")
            self.status_labels["control_rate"].setText(self.tr("MOCK feed 50 Hz"))
            self._set_bus_diagnostic("Mock backend; no CAN interface query is performed.")
            for key in ("rx_packets", "tx_packets", "rx_errors", "tx_errors", "rx_dropped", "tx_dropped", "bus_errors"):
                self.status_labels[key].setText("--")
            self.status_labels["rx_rate"].setText(self.tr("MOCK 0"))
            self.status_labels["tx_rate"].setText(self.tr("MOCK 0 · no CAN TX"))
            self.estop_button.setText(self.tr("EMERGENCY STOP · MOCK ONLY"))
            self.reset_estop_button.setText(self.tr("Reset E-Stop (Mock)"))
            self._set_discovery_status("MOCK feedback only; no hardware discovery has run.")
        else:
            self.backend_badge.setText(self.tr("REAL CAN · MOTION LOCKED"))
            self.safety_notice.setText(self.tr(
                "REAL CAN — MOTION LOCKED. Connect is RX/status only. M2 can transmit FD only after an explicit Discover, Safe Poll, Disable, or E-stop action. Software FD Disable is not a physical E-stop."
            ))
            self.status_labels["backend"].setText(self.tr("REAL CAN · MOTION LOCKED"))
            self.status_labels["interface"].setText(self.interface_input.text())
            self.status_labels["link_state"].setText("NOT CONNECTED" if self.language == "en" else "未連線")
            self.status_labels["bus_state"].setText("NOT CONNECTED" if self.language == "en" else "未連線")
            self.status_labels["bitrate"].setText("--")
            self.status_labels["control_rate"].setText(self.tr("FD-only poll · idle"))
            self._set_bus_diagnostic("Not connected; the interface is not queried until Connect.")
            for key in ("rx_packets", "tx_packets", "rx_errors", "tx_errors", "rx_dropped", "tx_dropped", "bus_errors"):
                self.status_labels[key].setText("--")
            self.status_labels["rx_rate"].setText("0.0")
            self.status_labels["tx_rate"].setText("0.0")
            self.estop_button.setText(self.tr("E-STOP / DISABLE ALL · FD ONLY"))
            self.reset_estop_button.setText(self.tr("Reset E-stop"))
            if self.real_worker is None:
                self._set_discovery_status("Discovery has not been run.")
        if self.backend_type is BackendType.SOCKETCAN and self.real_health is not None:
            # Language changes must not erase the most recent read-only health
            # snapshot from an already connected interface.
            self._on_real_health(self.real_health)
        else:
            self._update_backend_controls()

    def _update_backend_controls(self) -> None:
        connected = self._mock_connected if self.backend_type is BackendType.MOCK else self.real_connected
        pending = bool(getattr(self, "_connect_pending", False))
        self.backend_combo.setEnabled(not self.real_connected and not pending)
        self.interface_input.setEnabled(self.backend_type is BackendType.SOCKETCAN and not connected and not pending)
        self.connect_button.setEnabled(not connected and not pending)
        self.disconnect_button.setEnabled(connected or pending)
        real_ready = (
            self.backend_type is BackendType.SOCKETCAN
            and self.real_connected
            and self.real_health is not None
            and self.real_health.transmit_ready
            and not self.manager.estop_latched
        )
        self.discover_button.setEnabled(real_ready and not self._discovery_active)
        self.start_poll_button.setEnabled(
            real_ready and not self.safe_poll_active and bool(self._supported_motor_ids())
        )
        # Stopping a poll is always an allowed no-TX request, even if the bus
        # has degraded since polling began.
        self.stop_poll_button.setEnabled(
            self.backend_type is BackendType.SOCKETCAN
            and self.real_connected
            and self.safe_poll_active
        )

    def _connect_backend(self) -> None:
        if self.backend_type is BackendType.MOCK:
            self._mock_connected = True
            self._mock_timer.start()
            self._show_event("Mock backend connected; simulated feedback only.")
            self._update_backend_display()
            self.refresh_view()
            return
        if self.real_worker is not None and self.real_worker.isRunning():
            return
        interface = self.interface_input.text().strip()
        if not interface:
            self._show_event("CAN interface name is required.")
            return
        self.interface_input.setText(interface)
        self._connect_pending = True
        self.real_health = None
        self.real_worker = self._worker_factory(interface)
        self.real_worker.set_feedback_limits(record.config for record in self.manager.records.values())
        self.real_worker.connection_changed.connect(self._on_real_connection_changed)
        self.real_worker.health_updated.connect(self._on_real_health)
        self.real_worker.frame_received.connect(self._on_real_frame_received)
        self.real_worker.feedback_received.connect(self._on_real_feedback)
        self.real_worker.tx_submitted.connect(self._on_real_tx)
        self.real_worker.discovery_progress.connect(self._on_discovery_progress)
        self.real_worker.discovery_finished.connect(self._on_discovery_finished)
        self.real_worker.discovery_aborted.connect(self._on_discovery_aborted)
        self.real_worker.warning.connect(self._on_real_warning)
        self.real_worker.error.connect(self._on_real_error)
        self.real_worker.poll_changed.connect(self._on_poll_changed)
        self._show_event(f"Opening {interface}; Connect does not transmit CAN frames.")
        self._update_backend_controls()
        self.real_worker.start()

    def _disconnect_backend(self) -> None:
        if self.backend_type is BackendType.MOCK:
            self._mock_connected = False
            self._mock_timer.stop()
            self.manager.mark_all_offline()
            self._show_event("Mock backend disconnected.")
        else:
            worker = self.real_worker
            self.real_connected = False
            self.safe_poll_active = False
            self._discovery_active = False
            if worker is not None and worker.isRunning():
                worker.stop_and_wait()
            self.real_worker = None
            self.real_health = None
            self.manager.mark_all_offline()
            self._show_event("SocketCAN disconnected; no frame sent on disconnect.")
        self._connect_pending = False
        self.refresh_view()

    def _on_real_connection_changed(self, connected: bool, message: str) -> None:
        self.real_connected = connected
        self._connect_pending = False
        if not connected:
            self.safe_poll_active = False
            self._discovery_active = False
            self.manager.mark_all_offline()
        self._show_event(message)
        self._update_backend_controls()
        self.refresh_view()

    def _on_real_health(self, health: BusHealth) -> None:
        self.real_health = health
        self.status_labels["interface"].setText(health.interface)
        self.status_labels["link_state"].setText(health.operstate.upper())
        self.status_labels["bus_state"].setText(health.can_state.upper())
        self.status_labels["bitrate"].setText("--" if health.bitrate is None else f"{health.bitrate:,} bps")
        self.status_labels["rx_packets"].setText(self._counter_text(health.rx_packets, health.rx_total))
        self.status_labels["tx_packets"].setText(self._counter_text(health.tx_packets, health.tx_total))
        self.status_labels["rx_errors"].setText(self._counter_text(health.rx_errors))
        self.status_labels["tx_errors"].setText(self._counter_text(health.tx_errors))
        self.status_labels["rx_dropped"].setText(self._counter_text(health.rx_dropped))
        self.status_labels["tx_dropped"].setText(self._counter_text(health.tx_dropped))
        self.status_labels["bus_errors"].setText(
            self._counter_text(health.bus_error_count, health.error_frames if health.error_frames else None)
        )
        self.status_labels["rx_rate"].setText(f"{health.rx_rate:.1f}")
        self.status_labels["tx_rate"].setText(f"{health.tx_rate:.1f}")
        if health.diagnostic:
            self._set_bus_diagnostic(health.diagnostic)
        else:
            self._set_bus_diagnostic("Interface state read successfully; no M2 TX lock diagnostic.")
        self._update_backend_controls()

    @staticmethod
    def _counter_text(value: int | None, fallback: int | None = None) -> str:
        value = fallback if value is None else value
        return "--" if value is None else str(value)

    def _reset_imu_telemetry(self) -> None:
        self._imu_tpdo_latest = (
            dict(self._imu_mock_samples)
            if self.backend_type is BackendType.MOCK
            else {}
        )
        self._imu_tpdo_last_rx.clear()
        self._imu_tpdo_counts = {number: 0 for number in range(1, 5)}
        self._imu_tpdo_recent_rx = {number: deque() for number in range(1, 5)}
        self._imu_malformed_frames = 0
        if hasattr(self, "imu_tpdo_table"):
            self._refresh_imu_view()

    def _on_real_frame_received(self, frame) -> None:
        try:
            sample = decode_imu_canopen_tpdo(
                frame.arbitration_id,
                frame.data,
                is_extended_id=frame.is_extended_id,
                is_remote_frame=frame.is_remote_frame,
                is_error_frame=frame.is_error_frame,
                is_fd=frame.is_fd,
            )
        except CanopenImuDecodeError:
            self._imu_malformed_frames += 1
            return
        if sample is None or sample.node_id != self._imu_node_id:
            return

        received_at = (
            frame.received_monotonic_ns / 1_000_000_000.0
            if frame.received_monotonic_ns
            else time.monotonic()
        )
        tpdo = sample.tpdo_number
        self._imu_tpdo_latest[tpdo] = sample
        self._imu_tpdo_last_rx[tpdo] = received_at
        self._imu_tpdo_counts[tpdo] += 1
        recent = self._imu_tpdo_recent_rx[tpdo]
        recent.append(received_at)
        while recent and received_at - recent[0] > 2.0:
            recent.popleft()

    def _format_imu_sample(self, sample: CanopenImuTpdo) -> str:
        if sample.acceleration_mg is not None:
            si = acceleration_mg_to_m_s2(sample.acceleration_mg)
            axes = zip(("X", "Y", "Z"), sample.acceleration_mg, si)
            return " · ".join(
                f"{axis} {raw:+d} mg / {metres:+.3f} m/s²"
                for axis, raw, metres in axes
            )
        if sample.angular_rate_dps is not None:
            si = angular_rate_dps_to_rad_s(sample.angular_rate_dps)
            axes = zip(("X", "Y", "Z"), sample.angular_rate_dps, si)
            return " · ".join(
                f"{axis} {dps:+.2f} °/s / {rads:+.4f} rad/s"
                for axis, dps, rads in axes
            )
        if sample.euler_deg is not None:
            roll, pitch, yaw = sample.euler_deg
            if self.language == "zh":
                return f"橫滾 {roll:+.2f}° · 俯仰 {pitch:+.2f}° · 偏航 {yaw:+.2f}°"
            return f"Roll {roll:+.2f}° · Pitch {pitch:+.2f}° · Yaw {yaw:+.2f}°"
        if sample.quaternion_wxyz is not None:
            w, x, y, z = sample.quaternion_wxyz
            return f"W {w:+.4f} · X {x:+.4f} · Y {y:+.4f} · Z {z:+.4f}"
        return "--"

    def _refresh_imu_view(self) -> None:
        if not hasattr(self, "imu_tpdo_table"):
            return
        now = time.monotonic()
        mock = self.backend_type is BackendType.MOCK
        if mock:
            status = self.tr("MOCK sample · no CAN transmission")
            self.imu_interface_value.setText(self.tr("MOCK / OFFLINE"))
            available = len(self._imu_tpdo_latest)
            self.imu_rx_summary_value.setText(
                f"{available}/4 · " + ("模擬參考資料" if self.language == "zh" else "mock reference samples")
            )
        elif not self.real_connected:
            status = self.tr("DISCONNECTED")
            self.imu_interface_value.setText(
                f"{self.interface_input.text()} · {self.tr('DISCONNECTED')}"
            )
            self.imu_rx_summary_value.setText(
                self.tr("Waiting for TPDO frames")
                if not any(self._imu_tpdo_counts.values())
                else self.tr("Last TPDO data retained")
            )
        else:
            fresh_count = sum(
                1 for stamp in self._imu_tpdo_last_rx.values()
                if now - stamp <= 0.25
            )
            if fresh_count:
                status = self.tr("ONLINE")
            elif self._imu_tpdo_latest:
                status = self.tr("STALE")
            else:
                status = self.tr("Waiting for TPDO frames")
            self.imu_interface_value.setText(
                f"{self.interface_input.text()} · {self.tr('REAL CAN RX')}"
            )
            recent_total = 0
            for samples in self._imu_tpdo_recent_rx.values():
                while samples and now - samples[0] > 1.0:
                    samples.popleft()
                recent_total += len(samples)
            summary = (
                f"{fresh_count}/4 使用中 · {recent_total} RX/s"
                if self.language == "zh"
                else f"{fresh_count}/4 active · {recent_total} RX/s"
            )
            if self._imu_malformed_frames:
                summary += (
                    f" · 格式錯誤 {self._imu_malformed_frames}"
                    if self.language == "zh"
                    else f" · malformed {self._imu_malformed_frames}"
                )
            self.imu_rx_summary_value.setText(summary)

        self.imu_status_value.setText(status)
        self.imu_node_value.setText(self.tr("Node ID: 08 (observed)"))
        base_ids = {1: 0x180, 2: 0x280, 3: 0x380, 4: 0x480}
        for row, tpdo in enumerate(range(1, 5)):
            sample = self._imu_tpdo_latest.get(tpdo)
            last_rx = self._imu_tpdo_last_rx.get(tpdo)
            if mock:
                frame_count = "MOCK"
                rate = "MOCK"
                age = "--"
            else:
                frame_count = str(self._imu_tpdo_counts[tpdo])
                times = self._imu_tpdo_recent_rx[tpdo]
                rate = "0.0" if len(times) < 2 or times[-1] <= times[0] else f"{(len(times) - 1) / (times[-1] - times[0]):.1f}"
                age = "--" if last_rx is None else f"{max(0.0, now - last_rx) * 1000:.0f} ms"
            values = (
                f"TPDO{tpdo}",
                f"0x{base_ids[tpdo] + self._imu_node_id:03X}",
                frame_count,
                rate,
                age,
                "--" if sample is None else self._format_imu_sample(sample),
            )
            for column, value in enumerate(values):
                self.imu_tpdo_table.setItem(row, column, QTableWidgetItem(value))

    def _on_real_feedback(self, feedback, received_at: float) -> None:
        try:
            accepted = self.manager.receive_feedback(
                feedback,
                received_at=received_at,
                track_unassigned=True,
            )
        except MotorManagerError as exc:
            self._show_event(f"[ERROR] Feedback routing failed: {exc}")
            return
        if accepted:
            self.refresh_view()

    def _on_real_tx(self, motor_id: int, payload: bytes, purpose: str) -> None:
        # The M2 backend's only transmit payload is the fixed FD command.
        self._show_event(f"TX {purpose}: ID 0x{motor_id:03X} · {payload.hex(' ').upper()}")

    def _on_discovery_progress(self, completed: int, total: int, message: str) -> None:
        self._discovery_active = completed < total
        self._set_discovery_status(f"{message} ({completed}/{total})")
        self._update_backend_controls()

    def _on_discovery_finished(self, motor_ids) -> None:
        self._discovery_active = False
        ids = tuple(sorted(set(int(value) for value in motor_ids)))
        self._set_discovery_status(f"Discovery complete · received feedback from {len(ids)} motor(s).")
        self._refresh_mapping_table()
        self._update_backend_controls()

    def _on_discovery_aborted(self, motor_ids, message: str) -> None:
        self._discovery_active = False
        self._set_discovery_status(message)
        self._refresh_mapping_table()
        self._show_event(message)
        self._update_backend_controls()

    def _on_real_warning(self, message: str) -> None:
        self._set_mapping_warning(message)
        self._show_event(f"[WARNING] {message}")

    def _on_real_error(self, message: str) -> None:
        self._set_mapping_warning(message)
        self._show_event(f"[ERROR] {message}")
        self._update_backend_controls()

    def _on_poll_changed(self, active: bool, message: str) -> None:
        self.safe_poll_active = active
        self.status_labels["control_rate"].setText(
            ("FD-only · 5 Hz per ID" if self.language == "en" else "僅 FD · 每個 ID 5 Hz")
            if active else self.tr("FD-only poll · idle")
        )
        self._set_discovery_status(message)
        self._show_event(message)
        self._update_backend_controls()

    def _confirm_and_discover(self) -> None:
        if self.backend_type is not BackendType.SOCKETCAN or not self.real_connected or self.real_worker is None:
            self._show_event("Connect REAL CAN before starting discovery.")
            return
        answer = QMessageBox.question(
            self,
            "確認僅 FD 馬達探測" if self.language == "zh" else "Confirm FD-only Motor Discovery",
            (
                "馬達探測會向 ID 0x01 至 0x0F 傳送 Exit Motor Mode / Servo OFF frame。\n\n"
                "不會傳送 Enable、Set Zero 或任何動作命令。"
                if self.language == "zh"
                else "Motor discovery will transmit Exit Motor Mode / Servo OFF frames\n"
                "to IDs 0x01 through 0x0F.\n\n"
                "No Enable, Set Zero, or motion commands will be sent."
            ),
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No,
        )
        if answer != QMessageBox.StandardButton.Yes:
            return
        self._discovery_active = True
        self._set_discovery_status("FD-only discovery running…")
        self.real_worker.request_discovery()
        self._update_backend_controls()

    def _supported_motor_ids(self) -> tuple[int, ...]:
        ids = {
            motor_id for motor_id in self.manager.discovered_motors
            if motor_id in SUPPORTED_MOTOR_IDS
        }
        ids.update(
            record.config.motor_id
            for record in self.manager.records.values()
            if record.config.motor_id in SUPPORTED_MOTOR_IDS
        )
        return tuple(sorted(ids))

    def _start_safe_poll(self) -> None:
        if self.real_worker is None or not self.real_connected:
            self._show_event("Connect REAL CAN before starting safe feedback polling.")
            return
        motor_ids = self._supported_motor_ids()
        if not motor_ids:
            self._show_event("Discover motors or assign a supported ID before polling.")
            return
        self.real_worker.request_start_poll(motor_ids)

    def _stop_safe_poll(self) -> None:
        if self.real_worker is not None:
            self.real_worker.request_stop_poll()

    def _mapping_slot_changed(self, _index: int) -> None:
        slot_index = self.mapping_slot_combo.currentData()
        if slot_index is None:
            return
        record = self.manager.get_motor(int(slot_index))
        self.mapping_joint_name.setText(self.display_joint_name(record.config.joint_name))
        self.select_slot(int(slot_index))

    def _mapping_table_selected(self) -> None:
        row = self.discovery_table.currentRow()
        if row < 0:
            return
        id_item = self.discovery_table.item(row, 0)
        motor_id = id_item.data(Qt.ItemDataRole.UserRole) if id_item is not None else None
        index = self.mapping_motor_combo.findData(motor_id)
        if index >= 0:
            self.mapping_motor_combo.setCurrentIndex(index)

    def _refresh_mapping_table(self) -> None:
        states = self.manager.discovered_motors
        motor_ids = tuple(sorted(states))
        selected_motor_id = self.mapping_motor_combo.currentData()
        selected_row_id = None
        current_row = self.discovery_table.currentRow()
        if current_row >= 0 and self.discovery_table.item(current_row, 0) is not None:
            selected_row_id = self.discovery_table.item(current_row, 0).data(Qt.ItemDataRole.UserRole)

        # Rebuild labels as well as IDs so ONLINE/OFFLINE changes stay live.
        self.mapping_motor_combo.blockSignals(True)
        self.mapping_motor_combo.clear()
        self.mapping_motor_combo.addItem(self.tr("Select detected motor ID"), None)
        for motor_id in motor_ids:
            state = states[motor_id]
            status = self.tr("ONLINE" if state.online else "OFFLINE")
            self.mapping_motor_combo.addItem(f"ID {motor_id:02X} · {status}", motor_id)
        index = self.mapping_motor_combo.findData(selected_motor_id)
        self.mapping_motor_combo.setCurrentIndex(max(0, index))
        self.mapping_motor_combo.blockSignals(False)
        self._mapping_combo_ids = motor_ids

        self.discovery_table.setRowCount(len(motor_ids))
        online_count = sum(1 for motor_id in motor_ids if states[motor_id].online)
        if self.backend_type is BackendType.MOCK:
            self.detected_count_label.setText(
                f"模擬回饋 ID：{len(motor_ids)} · 在線：{online_count}"
                if self.language == "zh"
                else f"Mock feedback IDs: {len(motor_ids)} · Online: {online_count}"
            )
        else:
            self.detected_count_label.setText(
                f"已偵測：{len(motor_ids)} 顆 · 在線：{online_count}"
                if self.language == "zh"
                else f"Detected: {len(motor_ids)} motors · Online: {online_count}"
            )
        for row, motor_id in enumerate(motor_ids):
            state = states[motor_id]
            error_name = ERROR_NAME_ZH.get(state.error_name, state.error_name) if self.language == "zh" else state.error_name
            values = (
                f"{motor_id:02X}",
                f"0x{0x10 + motor_id:03X}",
                self.tr("ONLINE" if state.online else "OFFLINE"),
                f"0x{state.error_code:X} {error_name}",
                self._number(state.position_rad, ""),
                self._number(state.velocity_rad_s, ""),
                "--" if state.position_delta_rad is None else f"{state.position_delta_rad:+.3f}",
            )
            for column, value in enumerate(values):
                item = QTableWidgetItem(value)
                if column == 0:
                    item.setData(Qt.ItemDataRole.UserRole, motor_id)
                if column == 2 and state.online:
                    item.setForeground(QColor("#8fe0b7"))
                if column == 3 and state.error_code:
                    item.setForeground(QColor("#ff8888"))
                self.discovery_table.setItem(row, column, item)
        if selected_row_id in motor_ids:
            self.discovery_table.setCurrentCell(motor_ids.index(selected_row_id), 0)
        self.assign_mapping_button.setEnabled(
            bool(motor_ids) and self.backend_type is BackendType.SOCKETCAN
        )

    def _assign_detected_motor(self) -> None:
        if self.backend_type is not BackendType.SOCKETCAN:
            self._show_event("Manual joint mapping is available only from REAL CAN feedback.")
            return
        slot_index = self.mapping_slot_combo.currentData()
        motor_id = self.mapping_motor_combo.currentData()
        if slot_index is None or motor_id is None:
            self._show_event("Select a detected motor and a Joint Slot first.")
            return
        joint_name = self.canonical_joint_name(self.mapping_joint_name.text())
        try:
            self.manager.configure_motor_mapping(
                int(slot_index),
                int(motor_id),
                joint_name,
                mapping_confirmed=self.backend_type is BackendType.SOCKETCAN,
            )
        except MotorManagerError as exc:
            QMessageBox.warning(self, "Mapping not assigned", str(exc))
            return
        if self.real_worker is not None:
            # The assigned ID now decodes with this slot's MIT ranges.
            self.real_worker.set_feedback_limits(record.config for record in self.manager.records.values())
        self.select_slot(int(slot_index))
        self._show_event(f"Assigned detected motor ID {motor_id:02X} to {joint_name}; no ID write was sent.")
        self.refresh_view()

    def _mock_tick(self) -> None:
        self.mock_feedback.step()
        self.refresh_view()

    def _refresh_live_state(self) -> None:
        self.manager.mark_stale_motors()
        self.refresh_view()
        self._refresh_imu_view()

    def select_slot(self, slot_index: int) -> None:
        if slot_index not in self.cards:
            return
        self.selected_slot = slot_index
        for index, card in self.cards.items():
            card.set_selected(index == slot_index)
        record = self.manager.get_motor(slot_index)
        mapping_index = self.mapping_slot_combo.findData(slot_index)
        self.mapping_slot_combo.blockSignals(True)
        self.mapping_slot_combo.setCurrentIndex(max(0, mapping_index))
        self.mapping_slot_combo.blockSignals(False)
        self.mapping_joint_name.setText(self.display_joint_name(record.config.joint_name))
        self.selected_title.setText(self.display_joint_name(record.config.joint_name))
        id_index = self.motor_id_combo.findData(record.config.motor_id)
        self.motor_id_combo.setCurrentIndex(max(0, id_index))
        self._load_command_fields(record)
        self.refresh_view()

    def refresh_view(self) -> None:
        for slot_index, card in self.cards.items():
            record = self.manager.get_motor(slot_index)
            card.update_record(
                record.config,
                record.state,
                mock=self.backend_type is BackendType.MOCK,
            )
            card.set_selected(slot_index == self.selected_slot)
        record = self.manager.get_motor(self.selected_slot)
        config = record.config
        state = record.state
        self.selected_title.setText(self.display_joint_name(config.joint_name))
        self.mapping_label.setText(self.tr(
            "Joint-to-motor mapping: confirmed" if config.mapping_confirmed
            else "Joint-to-motor mapping: unconfirmed"
        ))
        self.overview_selected_label.setText(
            f"{self.tr('Selected')}: {self.display_joint_name(config.joint_name)}"
        )
        # Keep the generic slot name localized without overwriting an operator's
        # unsaved custom name in the mapping field.
        if self.canonical_joint_name(self.mapping_joint_name.text()) == config.joint_name:
            self.mapping_joint_name.setText(self.display_joint_name(config.joint_name))
        if config.motor_id is None:
            id_text = "-- (unassigned)" if self.language == "en" else "--（未指派）"
            can_ids_text = "--"
        elif config.runtime_supported:
            id_text = f"0x{config.motor_id:02X}"
            can_ids_text = f"0x{config.motor_id:03X} / 0x{0x10 + config.motor_id:03X}"
        else:
            id_text = f"0x{config.motor_id:02X} · {config.runtime_id_policy}"
            can_ids_text = "SPEC_UNRESOLVED"
        self.detail_values["motor_id"].setText(id_text)
        self.detail_values["can_ids"].setText(can_ids_text)
        online_text = self.tr("ONLINE · MOCK") if self.backend_type is BackendType.MOCK else self.tr("ONLINE")
        self.detail_values["online"].setText(online_text if state.online else self.tr("OFFLINE"))
        if state.last_feedback_time is None:
            age_text = "--"
        else:
            age_text = f"{max(0.0, time.monotonic() - state.last_feedback_time) * 1000:.0f} ms"
        self.detail_values["feedback_age"].setText(age_text)
        self.detail_values["position_rad"].setText(self._number(state.position_rad, " rad"))
        self.detail_values["position_deg"].setText(
            "--" if state.position_rad is None else f"{state.position_rad * 180.0 / 3.141592653589793:.3f} deg"
        )
        self.detail_values["velocity"].setText(self._number(state.velocity_rad_s, " rad/s"))
        self.detail_values["torque"].setText(self._number(state.torque_nm, " Nm"))
        self.detail_values["mos"].setText("--" if state.mos_temp_raw is None else str(state.mos_temp_raw))
        self.detail_values["motor_temp"].setText("--" if state.motor_temp_raw is None else str(state.motor_temp_raw))
        error_name = ERROR_NAME_ZH.get(state.error_name, state.error_name) if self.language == "zh" else state.error_name
        error = f"0x{state.error_code:X} · {error_name}"
        if state.fault_latched:
            error += " · 故障鎖存" if self.language == "zh" else " · FAULT LATCHED"
        self.detail_values["error"].setText(error)
        if self.backend_type is BackendType.MOCK:
            self.status_labels["rx_rate"].setText(self.tr("MOCK 50") if state.online else self.tr("MOCK 0"))
            self.status_labels["tx_rate"].setText(self.tr("MOCK 0 · no CAN TX"))
        self.global_state_label.setText(
            self.tr("MOCK E-STOP" if self.backend_type is BackendType.MOCK else "REAL CAN E-STOP")
            + (self.tr(": LATCHED") if self.manager.estop_latched else self.tr(": CLEAR"))
        )
        self.global_state_label.setProperty("latched", self.manager.estop_latched)
        self.reset_estop_button.setEnabled(self.manager.estop_latched)
        self._update_control_gates(record)
        self._refresh_mapping_table()
        self._update_backend_controls()
        self._refresh_imu_view()

    @staticmethod
    def _number(value: float | None, suffix: str) -> str:
        return "--" if value is None else f"{value:.3f}{suffix}"

    def _load_command_fields(self, record) -> None:
        command = record.command
        index = self.mode_combo.findData(command.mode)
        self.mode_combo.blockSignals(True)
        self.mode_combo.setCurrentIndex(max(0, index))
        self.mode_combo.blockSignals(False)
        values = {
            "position": command.position,
            "velocity": command.velocity,
            "kp": command.kp,
            "kd": command.kd,
            "torque_ff": command.torque_ff,
        }
        if values["position"] is None and record.state.position_rad is not None:
            values["position"] = record.state.position_rad
        for key, spin in self.command_inputs.items():
            spin.blockSignals(True)
            spin.setValue(float(values[key] or 0.0))
            spin.blockSignals(False)

    def _update_control_gates(self, record) -> None:
        config, state = record.config, record.state
        real_mode = self.backend_type is BackendType.SOCKETCAN
        usable = (
            not real_mode
            and state.online
            and config.enabled_in_config
            and config.runtime_supported
            and not state.fault_latched
            and not self.manager.estop_latched
        )
        self.mode_combo.setEnabled(usable)
        self.command_group.setTitle(
            self.tr("Mock Command" if not real_mode else "Movement Controls · LOCKED in M2 REAL CAN")
        )
        self.enable_button.setText(self.tr("Enable (Mock)" if not real_mode else "Enable · LOCKED"))
        self.apply_button.setText(self.tr("Apply (Mock State)" if not real_mode else "Apply · LOCKED"))
        for spin in self.command_inputs.values():
            spin.setEnabled(usable)
        self.enable_button.setEnabled(usable and not state.requested_enable)
        # Disable is always available in this mock interface, including after
        # a fault has already cleared the request and command state.
        if real_mode:
            self.disable_button.setText(self.tr("Disable (FD only)"))
            self.disable_button.setEnabled(
                self.real_connected
                and config.motor_id in SUPPORTED_MOTOR_IDS
                and self.real_health is not None
                and self.real_health.transmit_ready
            )
        else:
            self.disable_button.setText(self.tr("Disable (Mock)"))
            self.disable_button.setEnabled(True)
        self.apply_button.setEnabled(
            usable
            and state.requested_enable
            and record.command.mode is not ControlMode.DISABLED
        )
        self.current_position_button.setEnabled(usable and state.position_rad is not None)
        self.inject_fault_button.setEnabled(
            not real_mode and config.motor_id == 6 and config.runtime_supported
        )
        self.motor_id_combo.setEnabled(
            not real_mode
            and not state.requested_enable
            and record.command.mode is ControlMode.DISABLED
        )
        self.apply_id_button.setEnabled(self.motor_id_combo.isEnabled())
        self.apply_id_button.setText(self.tr(
            "Assign ID to this mock slot" if not real_mode else "Direct ID edit · LOCKED in REAL CAN"
        ))
        self.save_config_button.setEnabled(True)

    def _mode_changed(self, _index: int) -> None:
        if self.backend_type is BackendType.SOCKETCAN:
            self.mode_combo.blockSignals(True)
            self.mode_combo.setCurrentIndex(self.mode_combo.findData(ControlMode.DISABLED))
            self.mode_combo.blockSignals(False)
            return
        mode = self._selected_mode()
        if mode is None:
            return
        try:
            self.manager.select_mode(self.selected_slot, mode)
        except MotorManagerError as exc:
            self._show_event(str(exc))
            self._load_command_fields(self.manager.get_motor(self.selected_slot))
        else:
            record = self.manager.get_motor(self.selected_slot)
            self._load_command_fields(record)
            if mode is ControlMode.POSITION:
                self._show_event("Position target initialized from current mock feedback.")
        self.refresh_view()

    def _assign_motor_id(self) -> None:
        if self.backend_type is BackendType.SOCKETCAN:
            self._show_event("Direct ID editing is locked in REAL CAN; use detected-ID manual mapping.")
            return
        motor_id = self.motor_id_combo.currentData()
        try:
            self.manager.configure_motor_id(self.selected_slot, motor_id)
        except MotorManagerError as exc:
            QMessageBox.warning(self, "Motor ID not assigned", str(exc))
            return
        self._show_event("Motor ID updated in mock configuration only.")
        self.refresh_view()

    def _save_config(self) -> None:
        if self.backend_type is BackendType.MOCK:
            self._show_event("MOCK mode does not write config/motors.json.")
            return
        try:
            save_motor_configs(
                self.config_path,
                [record.config for record in self.manager.records.values()],
            )
        except (MotorModelError, OSError) as exc:
            QMessageBox.warning(self, "Config save failed", str(exc))
            return
        self._show_event(f"Saved local motor config: {self.config_path}")

    def _request_enable(self) -> None:
        if self.backend_type is BackendType.SOCKETCAN:
            self._show_event("Enable is locked in M2 REAL CAN. No enable or movement frame can be sent.")
            return
        try:
            self.manager.request_enable(self.selected_slot)
        except MotorManagerError as exc:
            self._show_event(f"Mock Enable blocked: {exc}")
            return
        self._show_event("Requested Enable updated in mock state; no CAN frame sent.")
        self.refresh_view()

    def _request_disable(self) -> None:
        self.manager.request_disable(self.selected_slot)
        if self.backend_type is BackendType.SOCKETCAN:
            motor_id = self.manager.get_motor(self.selected_slot).config.motor_id
            if motor_id in SUPPORTED_MOTOR_IDS and self.real_worker is not None and self.real_connected:
                self.real_worker.request_disable(motor_id)
                self._show_event(f"Queued FD-only Disable for motor ID {motor_id:02X}.")
            else:
                self._show_event("No configured supported motor ID is available for FD-only Disable.")
        else:
            self._show_event("Requested Enable cleared in mock state; no CAN frame sent.")
        self.refresh_view()

    def _apply_command(self) -> None:
        if self.backend_type is BackendType.SOCKETCAN:
            self._show_event("Apply is locked in M2 REAL CAN. No MIT control payload can be sent.")
            return
        record = self.manager.get_motor(self.selected_slot)
        mode = self._selected_mode()
        if mode is None:
            return
        command = MotorCommand(
            mode=mode,
            position=self.command_inputs["position"].value(),
            velocity=self.command_inputs["velocity"].value(),
            kp=self.command_inputs["kp"].value(),
            kd=self.command_inputs["kd"].value(),
            torque_ff=self.command_inputs["torque_ff"].value(),
        )
        try:
            self.manager.apply_command(self.selected_slot, command)
        except MotorManagerError as exc:
            self._show_event(f"Mock Apply blocked: {exc}")
            return
        self._show_event("Mock target state updated; no MIT frame sent.")
        self.refresh_view()

    def _selected_mode(self) -> ControlMode | None:
        data = self.mode_combo.currentData()
        if isinstance(data, ControlMode):
            return data
        try:
            return ControlMode(data)
        except (TypeError, ValueError):
            return None

    def _use_current_position(self) -> None:
        if self.backend_type is BackendType.SOCKETCAN:
            self._show_event("Movement command editing is locked in M2 REAL CAN.")
            return
        try:
            position = self.manager.use_current_position(self.selected_slot)
        except MotorManagerError as exc:
            self._show_event(f"Use Current Position blocked: {exc}")
            return
        self.command_inputs["position"].setValue(position)
        self._show_event(f"Position target copied from current mock feedback ({position:.3f} rad).")
        self.refresh_view()

    def _inject_overcurrent(self) -> None:
        record = self.manager.get_motor(self.selected_slot)
        if record.config.motor_id != 6:
            self._show_event("Mock Over Current injection is available for the Node 6 demo only.")
            return
        try:
            self.manager.inject_mock_error(6, 0xA)
        except MotorManagerError as exc:
            self._show_event(f"Mock fault injection failed: {exc}")
            return
        self._show_event("Injected mock MIT fault 0xA · Over Current. Control is locked.")
        self.refresh_view()

    def _mock_estop(self) -> None:
        self.manager.emergency_stop()
        if self.backend_type is BackendType.SOCKETCAN:
            motor_ids = self._supported_motor_ids()
            if self.real_worker is not None and self.real_connected:
                self.real_worker.request_estop(motor_ids)
                self.safe_poll_active = False
                self._discovery_active = False
                self.status_labels["control_rate"].setText("FD-only poll · stopped by E-stop")
                self._set_discovery_status("Discovery / polling cancelled by E-stop.")
                self._show_event(
                    f"REAL CAN E-stop latched; queued FD-only Exit Motor Mode for {len(motor_ids)} supported ID(s)."
                )
            else:
                self._show_event("REAL CAN E-stop latched; disconnected, so no CAN frame was sent.")
        else:
            self._show_event("MOCK E-STOP latched; targets cleared; no FD or CAN frame sent.")
        self.refresh_view()

    def _reset_estop(self) -> None:
        self.manager.reset_estop()
        self._show_event("Mock E-STOP latch reset. Motors remain disabled.")
        self.refresh_view()

    def _show_event(self, message: str) -> None:
        self._last_event_message = message
        timestamp = time.strftime("%H:%M:%S")
        display_message = self._localize_runtime_message(message)
        self.event_log.setText(f"[{timestamp}] {display_message}")

    def closeEvent(self, event: QCloseEvent) -> None:  # noqa: N802 - Qt API name
        self._mock_timer.stop()
        self._age_timer.stop()
        worker = self.real_worker
        if worker is not None and worker.isRunning():
            # Closing stops RX/poll work and closes the socket; it does not TX.
            worker.stop_and_wait()
        event.accept()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="12-slot Raw MIT Direct Debug GUI (M2 REAL CAN is FD-only)")
    parser.add_argument("--config", default=str(DEFAULT_CONFIG), help="local motor JSON config")
    args = parser.parse_args(argv)
    app = QApplication([sys.argv[0]])
    app.setApplicationName("Dexmart Quadruped Motor Direct Debug")
    try:
        window = MITControlPanel(config_path=args.config)
    except ValueError as exc:
        parser.error(str(exc))
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
