# CLAUDE.md：德馬特四足機器人（中研院機器狗）

## 專案摘要

本倉庫包含 Dexmart 正在開發的 12 關節四足機器人（「CRA-373」）的 ROS 2 控制軟體。系統架構使用 **Raw MIT 協議經由 SocketCAN** 控制 PJI106/OMS2 馬達，並透過 **CANopen TPDO 遙測** 接收 HI14 IMU 反饋。生產 GUI 僅透過 ROS 2 運作，絕不直接擁有 CAN 套接字。本專案在硬體清單中包含三台 USB RealSense D435f 攝像頭和一台 CANopen LiDAR，但其 ROS 2 整合尚未開始。目前不在範圍內的是雷達（明確已廢除）。

**目前活躍里程碑：** 馬達 + HI14 + GUI；ROS 2 驅動程式硬體驗收待明確門檻核准。

---

## 關鍵安全規則

這些規則對本專案的所有工作都是 **強制性的**。違反其中任何一項都可能危害硬體安全或偽造驗收證據。

### 絕不（NEVER）規則

- **絕不在未經操作者明確核准該特定門檻的情況下傳送 CAN TX 到真實硬體**。馬達驅動程式使用三層 TX 策略圍籬（`RX_ONLY` 預設 / `FD_ONLY` 用於發現 / `MOTION` 用於核准的動作）。三層都需分別授權；不可未經文件化核准擅自更改策略。

- **絕不宣稱或暗示模擬/離線測試結果是硬體驗證或驗收**。需明確區分：
  - `VERIFIED` = 在真實硬體上實證，並記錄於 `docs/evidence/` 或 `docs/progress/`。
  - `OBSERVED` = 在 ROS 2 路徑外的手動基準測試（如透過 `cansend` 的馬達 6 循環 MIT 移動）。
  - 模擬/離線 = ROS 2 節點以 `backend=mock` 執行；測試源碼已在 2026-09-25 清理期間移除。
  - 這是三個獨立的類別。絕不混淆。

- **絕不捏造或偽造硬體數值**（馬達 ID、關節限制、零點偏移、方向、位元率、CAN 介面名稱、EEPROM 參數）。若數值未知，應明確標記為 `UNKNOWN`、`TBD` 或 `UNRESOLVED`。猜測硬體數值是不安全的，且會破壞調試證據。

- **絕不從程式碼或啟動腳本執行 `sudo ip link` 或其他方式設定 Linux CAN 介面**。介面設定超出驅動程式的範圍；該責任屬於目標 Robot Linux 主機的操作者。

- **在個別單一馬達調試驗證前，絕不同時啟用全部 12 台馬達**。調試是一次一台馬達，在全 12 馬達匯流排接線可用後進行。

- **絕不增加超過已在動作測試中個別驗證之外的速度、Kd 或扭矩命令**，或建議繞過馬達 6 `JOINT_LIMIT_SOURCE_UNRESOLVED` 阻擋者的解決方案（詳見下文）。

### 必須（MUST）規則

- **必須將馬達 ID 6 視為今日唯一物理驗證的馬達**。其他 11 台馬達 ID、物理關節對應、方向和零點偏移均未知。不可假設任何其他馬達存在或功能正常。

- **必須將 `docs/PROJECT_PLAN.md` 視為權威來源**，用於架構、硬體門檻和調試狀態。檔案 `docs/archive/task_list.md`（M0–M19 / T001–T090）是詳細但明確非權威的待辦清單參考。若有衝突，PROJECT_PLAN.md 優先。

- **必須承認當前最大阻擋者：** 馬達 6 表現出位置相依的機械停止（在某些關節位置自由移動，在其他位置感覺鎖定/僅發出點擊聲）。原因仍為 `JOINT_LIMIT_SOURCE_UNRESOLVED`（可能是機械停止、驅動軟體限制、IO 對應或 MIT PMax/保護參數）。在此問題得到解決前，不可擴展動作測試或增加控制扭矩。

---

## 硬體清單與狀態

| 元件 | 型號/規格 | 狀態 | 備註 |
|---|---|---|---|
| **馬達** | PJI106 / OMS2，12 個模組 | **僅馬達 ID 6 已驗證** | CAN 擴充接頭待收；其他 11 個 ID 未知。手動基準測試：ID 6 展示了 Raw MIT 速度移動和可見的關節動作。僅驗證命令 ID `0x006` 和反饋 ID `0x016`。位元率 1 Mbps（僅基準測試）。ID > `0x0F` 的反饋為 `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK`。 |
| **IMU** | HI14（HI14R2-CAN-000） | Gate A 已通過（RX-only 獨立） | 節點 ID 8，CANopen TPDO1–4 於 COB-ID `0x188`、`0x288`、`0x388`、`0x488`。每個約 100 Hz。在馬達斷開連接的情況下，於 `can0` @ 500 kbps 觀測到。最終介面分配 TBD。 |
| **馬達 CAN 轉接器（僅基準）** | gs_usb（InnoMaker，VID:PID `1d50:606f`） | 僅開發工具 | 不是生產依賴。 |
| **LiDAR** | CANopen | 未整合 | 型號、位元率、節點 ID、PDO 對應、資料格式均未知。 |
| **攝像頭** | 3× Intel RealSense D435f（USB） | 未整合 | ROS 2 整合尚未開始。 |
| **雷達** | 無 | 明確已廢除 | 先前曾誤加參考；目前不在範圍內。 |

---

## 架構

```
PySide6 ROS GUI（英文 / 繁體中文）
      │ ROS 主題 / 服務
      ▼
馬達驅動節點 ───────── HI14 IMU 節點
      │                    │
馬達管理 / 安全          HI14 CANopen TPDO 解碼器
      │                    │
50 Hz MIT 排程器         SocketCAN RX（僅接收）
      │                    │
MIT 編解碼器              可設定 IMU 介面
      │                    │
單一 SocketCAN 所有者     HI14 節點 8
      │
馬達 CAN（可設定）
      │
PJI106 / OMS2 ×12
```

**關鍵設計原則：**
- 每條物理 CAN 匯流排一個 SocketCAN 套接字，而非每台馬達一個。
- 循環排程器擁有時序；ROS 回調函式僅驗證/暫存所需狀態。
- 每介面建議檔案鎖定防止並行 DEXMART SocketCAN 所有者（如 ROS 馬達驅動程式 + 直接調試 CLI），但不防止無關公用程式。
- GUI 在生產中沒有 CAN 套接字；所有 CAN I/O 透過 ROS 驅動節點流向。

### 套件配置

```
.                                  # 專案根目錄
├── CLAUDE.md                      # 本檔案（英文版）
├── CLAUDE_zh-TW.md                # 本檔案（繁體中文版）
├── README.md                      # 實作摘要與約束
├── can_control/                   # 可重用 Python 後端與 ROS 節點
│   ├── mit_codec.py               # Raw MIT 編碼器/解碼器
│   ├── socketcan_transport.py     # SocketCAN 介面所有者
│   ├── gs_usb_transport.py        # USB-CAN 轉接器（開發/基準）
│   ├── motor_model.py             # 馬達狀態 + 安全驗證
│   ├── motor_manager.py           # 12 個位置管理器，50 Hz 排程器
│   ├── panel_safety.py            # TX 策略圍籬
│   ├── imu_canopen.py             # HI14 CANopen TPDO 解碼器
│   ├── m2_can_backend.py          # 模擬 vs. 真實後端
│   ├── mit_panel.py               # 直接調試 CLI GUI
│   ├── node6_cli.py               # 馬達 6 回歸測試 CLI
│   ├── drive_ranges.py            # 位元率、編碼常數
│   ├── interface_status.py        # CAN 介面診斷
│   ├── sdo_preflight.py           # CANopen SDO 公用程式（未在馬達路徑中使用）
│   └── ros2/                      # ROS 2 節點與 GUI
│       ├── motor_node.py          # 馬達驅動節點
│       ├── motor_runtime.py       # 50 Hz 馬達迴圈
│       ├── imu_node.py            # IMU 驅動節點
│       ├── imu_runtime.py         # IMU 接收迴圈
│       └── gui.py                 # 生產 ROS 感知 GUI
├── config/
│   ├── motors.json                # 12 個泛用關節槽；僅馬達 ID 6 待確認分配
│   └── motors.development.example.json  # 開發範本（非實際硬體設定）
├── docs/
│   ├── README.md                  # Docs 概覽
│   ├── PROJECT_PLAN.md            # **權威** 驗收計畫與門檻
│   ├── HANDOVER_GUIDE_zh-TW.md    # 交付前檢查清單（繁體中文）
│   ├── M2_CAN_BACKEND.md          # CAN 後端設計備註
│   ├── progress/                  # 日期標記的進度日誌
│   ├── evidence/                  # 原始 CAN 擷取、螢幕截圖、JSON 日誌
│   └── archive/                   # 歷史任務清單、檢查清單、啟動筆記
├── Robot dog tech file/           # 廠商規格 PDF
│   ├── DEXMART CANopen 說明-v8.pdf
│   ├── OMX MIT Mode-v7.pdf
│   ├── PJI106-T10R9N-DE-NB-CN-FS-A0.pdf  # 馬達規格書
│   └── hi14_datasheet_cn.pdf & imu_cum_cn.pdf  # IMU 規格書
├── ros2_ws/src/
│   ├── can_control                # **符號連結到專案根目錄**（在工作區中重用）
│   ├── dexmart_msgs/              # 原生 ROS IDL 訊息與服務
│   │   ├── msg/                   # MotorCommand、MotorCommandArray、MotorStatus、MotorStatusArray
│   │   └── srv/                   # SetMotorCommand、SetMotorEnable、SetEStop、Discover、SafePoll、SetMapping
│   └── dexmart_bringup/           # 啟動與可設定參數
│       ├── launch/system.launch.py
│       └── config/system.yaml
├── package.xml                    # Python/ROS 套件元資料（專有）
├── setup.py / setup.cfg           # Python 套件設定
├── requirements.txt               # Python 依賴
└── SHA256SUMS.txt                 # 檔案完整性驗證
```

### 非 ASCII 路徑與 ROS IDL

本專案位於包含中文字符的路徑（`桌面/Dexmart/中研院機器狗`）。已安裝的 ROS 2 Lyrical `.msg/.srv` 轉接器在工作區位於非 ASCII 目錄下時，會破壞 IDL 路徑元組。`dexmart_msgs` 使用 **原生 ROS IDL 輸入**（`.idl` 檔案，而非 `.msg`/`.srv`）以從本路徑正確構建。這是刻意的架構選擇，而非暫時方案。

---

## 構建與執行

**環境：** ROS 2 Lyrical，Python 3.14。

### 構建

```bash
cd ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 執行（模擬）

```bash
cd ros2_ws
source install/setup.bash
ros2 launch dexmart_bringup system.launch.py backend:=mock start_gui:=true
```

### 預設參數（刻意最大化安全）

- `backend=mock` — 總是。真實硬體永不自動選擇。
- `motor_tx_policy=RX_ONLY` — 總是。預設情況下，包括關閉禁用在內的每條傳輸路徑都被阻止。
- `start_gui=false` — 預設無頭。
- `motor_can_interface=""` — 預設空白。介面名稱僅在確認於目標 Robot Linux 主機後提供。
- `imu_can_interface=""` — 預設空白。
- `motor_bitrate=1000000` — 1 Mbps（馬達 6 基準驗證）。
- `imu_bitrate=500000` — 500 kbps（HI14 基準驗證）。
- `hi14_node_id=8` — 預設 CANopen 節點 ID。
- `control_rate_hz=50` — 循環命令頻率。

不可隨意更改這些預設值；它們存在是為防止意外硬體損壞。

---

## ROS 2 介面

### 主題

| 主題 | 型別 | 用途 |
|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | 僅來自已分配、在線馬達的新鮮反饋。模擬馬達 6 使用文字擷取的框架夾具；缺失的關節不在此主題中偽造為零。 |
| `/motor_status` | `dexmart_msgs/msg/MotorStatusArray` | 所有 12 個設定槽、偵測到的 ID、所需狀態、反饋年紀、故障、限制、匯流排健康。實際伺服啟用未知（MIT 反饋無法確認）。 |
| `/motor_commands` | `dexmart_msgs/msg/MotorCommandArray` | 所需狀態輸入；所有項目通過驅動程式端安全驗證。 |
| `/imu/data` | `sensor_msgs/msg/Imu` | HI14 加速度（mg→m/s²）、陀螺儀（deg/s→rad/s）、四元數 XYZW。 |
| `/imu/euler` | `geometry_msgs/msg/Vector3Stamped` | HI14 調試尤拉角 XYZ（度）。 |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 馬達 CAN 和 HI14 速率、新鮮度、計數器、故障、四元數範數。 |

### 服務

| 服務 | 型別 | 用途 |
|---|---|---|
| `/motor/enable` | `SetMotorEnable` | 啟用/禁用特定馬達槽（進入馬達模式）。 |
| `/motor/set_command` | `SetMotorCommand` | 發出命令（DISABLED / POSITION / VELOCITY / RAW_MIT）。 |
| `/motor/e_stop` | `SetEStop` | 觸發軟體緊急停止（清除狀態，阻止動作；若 TX 為 RX_ONLY 則不傳送 FD）。 |
| `/motor/discover` | `DiscoverMotors` | 在 `FD_ONLY` 門檻下發現在線馬達 ID。 |
| `/motor/safe_feedback_poll` | `SetSafePoll` | 在 `FD_ONLY` 門檻下接收反饋（非阻止發現輪詢）。 |
| `/motor/set_mapping` | `SetMotorMapping` | 將發現的 CAN ID 分配給設定槽。 |

**刻意未公開：** `Set Zero`、僅扭矩模式、EEPROM 寫入、介面/位元率設定。

### 時間戳與軸策略

- HI14 TPDO 在擷取格式中不包含感應器源時間戳。`/imu/data` 和 `/imu/euler` 在 RX 時使用主機 ROS 時鐘時間。
- 馬達新鮮度使用主機單調 RX 時間；`/joint_states` 在發佈時使用主機 ROS 時鐘。
- 未應用 IMU 軸重新對應、安裝變換或校準。
- HI14 四元數源順序為 WXYZ；ROS 四元數欄位分配為 X、Y、Z、W。

---

## 馬達 TX 策略（安全圍籬）

馬達驅動程式獨立於 `backend`（模擬 vs. 真實），強制一個明確的 **傳輸策略**：

| 策略 | TX 行為 | 使用情境 | 核准 |
|---|---|---|---|
| `RX_ONLY` | 打開並從 SocketCAN 接收；所有 CAN TX（包括關閉禁用）被阻止。 | 預設。被動介面診斷和反饋觀察。 | 永不需要核准（預設）。 |
| `FD_ONLY` | 許可固定禁用框架 `FF FF FF FF FF FF FF FD` 通過中央傳輸圍籬。無 FC、FE 或 MIT 承載可通過。 | 核准的發現門檻；安全輪詢 ≤10 Hz 每馬達 ID。 | 需要操作者分別核准（門檻 B）。 |
| `MOTION` | 啟用明確操作者要求的 FC 和循環 MIT 控制，須通過所有驅動程式安全檢查。 | 核准的動作門檻。啟用和循環動作。 | 需要操作者分別核准（門檻 C）。必須配對已調試的關節限制。永不為預設。 |

此圍籬獨立於 `backend`。兩個驅動程式都預設為 `mock` 和 `RX_ONLY`。

---

## 硬體門檻與驗收路徑

**參考權威：** [`docs/PROJECT_PLAN.md`](docs/PROJECT_PLAN.md)

ROS 2 硬體驗收路徑分為明確的門檻，每個在進行前需要分別的操作者核准：

### 門檻 A：ROS 驅動 RX-only（已驗證真實硬體反饋）
- 操作者在 Robot Linux 主機上確認馬達和 IMU CAN 介面名稱。
- 啟動：`backend:=socketcan`、`motor_can_interface:=<name>`、`imu_can_interface:=<name>`、`motor_tx_policy:=RX_ONLY`。
- 驗證：GUI 診斷顯示介面計數器遞增，接收並解碼 HI14 TPDO，任何被動馬達反饋可見。
- TX：無（甚至不關閉禁用）。
- **狀態：** 阻止（待 RX-only 硬體環境確認）。

### 門檻 B：FD-only 發現
- 僅在門檻 A 核准和 RX-only 介面確認後。
- 設定 `motor_tx_policy:=FD_ONLY`。
- 調用 Discover 服務；驗證每個 TX 承載等於恰好 `FF FF FF FF FF FF FF FD`。
- 記錄發現的 CAN ID；可選安全輪詢 ≤10 Hz 每 ID。
- **狀態：** 阻止（尚無核准；需先完成門檻 A）。

### 門檻 C：單一馬達 ROS 動作
- 僅在馬達 6 `JOINT_LIMIT_SOURCE_UNRESOLVED` 得到解決，機械間隙/物理停止計畫已驗證，關節對應/方向/限制已確認後。
- 獲得分別的操作者核准。
- 設定 `motor_tx_policy:=MOTION`。
- 啟用一台已調試的馬達；發出明確的動作命令。
- 記錄動作證據（CAN 擷取、位置反饋）。
- **狀態：** 阻止（門檻 A 和 B 先決條件未滿足；馬達 6 關節限制阻擋者未解決）。

### 12 台馬達調試
- CAN 擴充接頭必須先到貨並接線。
- 一次一個馬達 ID/關節發現並調試。
- 驗證唯一 ID、每關節物理身份、對應、方向和限制。
- 僅在個別驗證後才可考慮多馬達行為。
- **狀態：** 阻止（CAN 擴充接頭待收）。

參見 [`docs/PROJECT_PLAN.md`](docs/PROJECT_PLAN.md) 以取得完整的門檻定義、安全驗證規則和拒絕條件。

---

## 馬達設定與安全

### 馬達設定檔案

[`config/motors.json`](config/motors.json) 包含 12 個泛用關節槽：
- **槽 1** 待確認分配 CAN ID 6 以記錄已知裝置。
- `mapping_confirmed=false`、`enabled_in_config=false` — 分配待確認；無機械/安全數值填充。
- **槽 2–12** 保持未分配（ID 未知）。
- 所有機械/安全數值（限制、零點偏移、方向、Kp/Kd/TMax）保持 `null` 直到調試。

`config/motors.development.example.json` 是開發範本；不是真實硬體設定。

### 安全驗證

命令驗證拒絕：
- NaN / Inf 數值。
- 協議超範圍（MIT 編解碼器位寬限制）。
- 缺失的每關節限制。
- 陳舊或離線反饋。
- 馬達故障（故障狀態鎖定且阻止進一步動作）。
- 禁用的設定槽。
- 軟體緊急停止（鎖定）。

位置命令需要配置的關節位置限制。位置 UI 模式從目前反饋開始；提供「使用目前位置」動作。NTC 溫度位元組作為原始數值顯示；不要求攝氏度轉換。

### 馬達 6 回歸向量

馬達 6 的手動基準證據：
- **命令 CAN ID：** `0x006`
- **反饋 CAN ID：** `0x016`
- **驗證命令：** `v=+1 rad/s`、`Kp=0`、`Kd=1`、`tau_ff=0` 編碼為 `7F FF 81 F0 00 33 37 FF`。
- **觀察到：** 循環 50 Hz MIT 速度命令，可見的關節動作，包括某一位置的短 60 RPM 測試。
- **最後記錄的離線測試：** 144 通過（2026-09-24）；測試源碼在 2026-09-25 清理期間移除，因此此簽出不再包含可重新執行的測試。
- **目前阻擋者：** `JOINT_LIMIT_SOURCE_UNRESOLVED` — 位置相依的機械停止（某些位置自由，其他位置鎖定/點擊聲）。原因未知（機械停止 vs. 驅動軟體限制 vs. IO 對應 vs. MIT 安全參數）。

ROS 2 驅動程式/GUI 尚未控制真實馬達；離線/模擬結果不計入硬體驗收。

---

## 文件地圖

- **[`README.md`](README.md)** — 實作摘要、架構圖、ROS 介面、預設參數、目前證據/限制。
- **[`docs/PROJECT_PLAN.md`](docs/PROJECT_PLAN.md)** — 架構、已驗證事實、硬體門檻 A/B/C、調試狀態、安全邊界的 **權威** 來源。
- **[`docs/HANDOVER_GUIDE_zh-TW.md`](docs/HANDOVER_GUIDE_zh-TW.md)** — 交付前檢查清單（繁體中文）。向接收機構正式交付前的 6 項待辦事項。
- **[`docs/README.md`](docs/README.md)** — Docs 概覽和閱讀指南。
- **[`docs/M2_CAN_BACKEND.md`](docs/M2_CAN_BACKEND.md)** — CAN 後端設計與測試備註。
- **[`docs/progress/`](docs/progress/)** — 日期標記的進度日誌（如 `2026-09-24_hardware_ros2_progress.md`）。
- **[`docs/evidence/`](docs/evidence/)** — 原始 CAN 擷取 (.jsonl)、相片、GUI 螢幕截圖、硬體測試日誌。
- **[`docs/archive/`](docs/archive/)** — 歷史任務清單（M0–M19 / T001–T090，非權威待辦清單）、啟動檢查清單、設計備註。
- **[`Robot dog tech file/`](Robot%20dog%20tech%20file/)** — 廠商規格 PDF：
  - DEXMART CANopen 規格（v8）。
  - OMX MIT Mode 規格（v7）。
  - PJI106 馬達規格書。
  - HI14 IMU 規格書（中文）。

---

## 術語紀律

本程式碼庫維持嚴格的證據邊界。撰寫程式碼註解、提交訊息、文件或狀態報告時，精確使用這些術語：

- **`VERIFIED`** = 在真實硬體上確認的行為，並在 `docs/evidence/` 或 `docs/progress/` 中有文件化證據。
- **`OBSERVED`** = 在 ROS 2 驅動程式路徑外的手動基準測試中觀察到的行為（如透過 `cansend` 的馬達 6 速度命令）。
- **`UNVERIFIED` / `UNKNOWN` / `TBD`** = 屬性未確認；不可假設或捏造數值。
- **模擬/離線** = ROS 2 節點以 `backend=mock` 執行；不同於真實硬體。
- **硬體驗收** = 門檻核准 + 真實 CAN + 文件化證據。模擬成功 ≠ 硬體驗收。

數值未知時絕不預設自信語氣。嚴格使用上述類別。

---

## 開發工作流程

### 進行更改前：
1. 在 [`docs/PROJECT_PLAN.md`](docs/PROJECT_PLAN.md) 中檢查目前狀態，理解哪個門檻處於活躍狀態以及什麼被阻止。
2. 若修改安全關鍵程式碼（馬達管理器、TX 策略、反饋驗證、ROS-to-CAN 路徑），審視對應的安全規則。
3. 若添加硬體設定預設值（位元率、介面、馬達 ID 等），對照硬體清單和文件驗證數值；絕不捏造。

### 建立提交時：
1. 在訊息中區分 `VERIFIED` vs `OBSERVED` vs 模擬/離線。
2. 若變更影響硬體行為（即使在模擬環境中），明確陳述。
3. 除非真實門檻已被核准且證據在 `docs/evidence/` 中，否則不宣稱硬體驗收。

### 報告問題或待辦事項時：
1. 使用精確術語：`JOINT_LIMIT_SOURCE_UNRESOLVED`、`SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK` 等，匹配文件中的慣例。
2. 若未知，標記為 `UNKNOWN` 或 `TBD`；不可猜測。
3. 連結相關文件（PROJECT_PLAN.md、進度日誌、證據）以獲得背景。

---

## 常需的檔案與命令

### 檢查硬體狀態
```bash
# 模擬啟動
ros2 launch dexmart_bringup system.launch.py backend:=mock start_gui:=true

# 真實（門檻核准後，使用介面名稱）
ros2 launch dexmart_bringup system.launch.py backend:=socketcan \
  motor_can_interface:=<name> imu_can_interface:=<name> motor_tx_policy:=RX_ONLY \
  start_gui:=true
```

### 檢視馬達設定
```bash
cat config/motors.json | python3 -m json.tool
```

### 檢查馬達回歸向量（馬達 6）
```bash
# 編碼：v=+1 rad/s、Kp=0、Kd=1、tau_ff=0
python3 -c "from can_control.mit_codec import MITCodec; print(MITCodec.encode(0x006, 1, 0, 1, 0).hex().upper())"
# 預期：7FFF81F0003337FF
```

### 檢視最新進度
```bash
ls -t docs/progress/
cat docs/progress/2026-09-24_hardware_ros2_progress.md
```

### 檢查權威門檻與調試計畫
```bash
cat docs/PROJECT_PLAN.md | grep -A 30 "Hardware gates"
```

---

## 聯絡與支援

本專案目前由 Dexmart 開發中。若有疑問，參見 `docs/HANDOVER_GUIDE_zh-TW.md` 以取得交付前檢查清單和待完成的正式交付項目。本地聯絡 `ben.chang@dexmart.local` 是佔位符，須在正式交付前替換為真實支援聯絡。

---

**最後更新：2026-09-28**  
**專案狀態：** ROS 2 模擬實作完成；真實硬體驗收門檻 A/B/C 待操作者核准。  
**目前阻擋者：** 馬達 6 `JOINT_LIMIT_SOURCE_UNRESOLVED`；CAN 擴充接頭待收。
