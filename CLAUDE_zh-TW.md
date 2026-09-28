# CLAUDE.md（繁體中文版）— DEXMART 四足機器狗（中研院機器狗）

> 本檔為 `CLAUDE.md` 的人類閱讀用翻譯；Claude Code 只會載入英文版 `CLAUDE.md`。兩者需保持同步。

12 關節四足機器人的 ROS 2 控制軟體。PJI106/OMS2 關節馬達使用 **Raw MIT over SocketCAN**；HI14 IMU 以 CANopen TPDO 遙測**僅接收**。正式 GUI 是 ROS 2 用戶端，絕不擁有 CAN socket。硬體清單中另有一台 CANopen LiDAR 與三台 USB RealSense D435f 攝影機，尚未整合。雷達不在範圍內。

本機是**硬體基準測試機**：匯流排上可能接著真實馬達。harness（`.claude/`）強制執行以下規則；任何可能碰到 CAN 的操作前請先讀。

## 安全規則（強制）

### 絕不（NEVER）
- **未經操作員對該特定閘門明確核准，絕不對真實硬體發送 CAN frame。** Claude 不執行原始 TX 工具（`cansend`、`cangen`、`canplayer` 等）；由操作員在自己的終端機執行。
- **絕不把 `motor_tx_policy` 設為 `MOTION`**——不論是指令、launch 參數、params 檔或設定檔。`MOTION` 屬於 Gate C，僅限操作員。
- **絕不設定 Linux CAN 介面**（`ip link set`、`modprobe`、`slcand` 等），不論從程式碼、launch 檔或 Claude 指令。
- **絕不進入馬達模式**（`node6_cli special enable`、FC payload `FF…FC`），也不送 set-zero（`FF…FE`）或寫 EEPROM。Set Zero 刻意不開放。
- **絕不把 mock／離線結果當成硬體驗證。** 三類要分開：`docs/evidence/`、`docs/progress/` 中的硬體證據；ROS 2 以外的手動基準觀察；mock／離線執行。
- **絕不捏造硬體數值**：馬達 ID、關節對應、方向、零點、限制、位元率、介面名稱。未知就維持 `UNKNOWN`／`TBD`／null。
- **絕不修改或刪除 `docs/evidence/` 中已存在的檔案。** 證據只能新增；請建立新的日期檔。
- **在每台馬達個別完成調試前，絕不同時致能多台。**

### 必須（MUST）
- 將 **Motor ID 6** 視為唯一實體確認的馬達。其實體關節、方向、零點與安全限制皆未知；其餘 11 個 ID 未知。
- 將 **`JOINT_LIMIT_SOURCE_UNRESOLVED`**（Motor 6 在某些位置可自由轉動，在其他位置卡住／只發出喀聲；原因未知）視為阻擋項：不再做動作測試、不提高速度／Kd／扭矩、不找繞過方法。
- 以 **`docs/PROJECT_PLAN.md`** 為架構與閘門的權威來源。`docs/archive/task_list.md` 是非權威的待辦清單。
- 維持安全的 launch 預設值：`backend=mock`、`motor_tx_policy=RX_ONLY`、CAN 介面空白、`start_gui=false`。

## Harness（`.claude/`）

| 檔案 | 角色 |
|---|---|
| `.claude/settings.json` | 註冊 hooks；備援 `deny` 規則（`cansend`、`ip link set`）；安全指令的 `allow` 規則（`colcon build`、`candump`、`ip -br link`、`pytest`）。 |
| `.claude/hooks/can_guard.py` | Bash/Edit/Write/NotebookEdit 的 PreToolUse 防護。**deny**：原始 CAN TX 工具、介面設定、任何 `motor_tx_policy` + `MOTION`、`node6_cli special enable`、把 `MOTION` 寫進設定、修改／刪除既有證據。**ask**（每次需操作員核准）：`backend socketcan`、`FD_ONLY`、`params_file:=`、`ros2 param set/load`、其他 `node6_cli` 硬體子指令、`dexmart_direct_gui`、`/motor/*` 服務呼叫、`sudo`、碰觸 CAN socket 的行內 Python、修改安全關鍵檔案與 `.claude/` 本身。內部錯誤一律 ask（fail closed）。 |
| `.claude/hooks/session_context.py` | SessionStart：回報目前是否有 CAN 介面存在。 |
| `.claude/hooks/test_can_guard.py` | `python3 -m pytest .claude/hooks -q`——修改 guard 後必跑。 |

已知限制——harness 是防護層，不是安全系統本身：
- 它只看得到指令字串，看不到腳本內容。Claude 自己寫再執行的腳本，只有在 CAN 介面存在時才會升級為 ask。
- `.claude/settings.json` 只有在從本目錄啟動 `claude` 時才會載入；從上層 `Dexmart/` 啟動不會載入。
- 若 hook 本身無法執行（例如沒有 `python3`），Claude Code 會照常執行，只剩備援 `deny` 規則。
- 真正的安全邊界是程式碼層的 TX 圍籬（預設 `RX_ONLY`）加上實體緊急停止。

## 硬體狀態（詳見 `docs/PROJECT_PLAN.md`）

| 項目 | 狀態 |
|---|---|
| 馬達 | 回報 12 個 PJI106/OMS2 模組。CAN 擴充接頭尚未到貨；未做全匯流排探索。僅確認 ID 6：命令 `0x006`、回授 `0x016`，基準台 1 Mbps。ID 大於 `0x0F` 的回授為 `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK`。 |
| HI14 IMU | Node 8，TPDO1–4 `0x188/0x288/0x388/0x488`，各約 100 Hz。獨立 RX-only Gate A 已在馬達拔除時於 `can0` @ 500 kbps 通過；不是最終介面分配。 |
| 基準台 USB-CAN | gs_usb 轉接器，僅供開發（`docs/archive/BRINGUP_CHECKLIST.md`）。 |
| LiDAR | CANopen；型號、位元率、Node ID、PDO 對應未知。未整合。 |
| 攝影機 | 3× RealSense D435f（USB）。未整合。 |
| ROS 2 驅動接真實 CAN | 尚未驗證。Motor 6 的轉動只在 ROS 2 以外的手動基準測試中觀察到。 |

## 架構

```
PySide6 ROS GUI（英文 / 繁中）
      │ ROS topics / services
      ▼
馬達驅動節點 ───────────── HI14 IMU 節點
  安全驗證                     TPDO 解碼、主機 RX 時間戳
  50 Hz MIT 排程器             僅接收的 SocketCAN 擁有者
  MIT codec
  每條匯流排一個 SocketCAN 擁有者
      │                          │
PJI106 / OMS2 ×12             HI14 Node 8
```

ROS callback 只做驗證與暫存期望狀態；時序由排程器掌控。`SocketCANTransport` 會對每個介面加上建議性鎖，防止多個 DEXMART 程式同時擁有同一介面；但擋不住無關的工具。

### 關鍵檔案

| 路徑 | 角色 |
|---|---|
| `can_control/ros2/motor_runtime.py` | 馬達 runtime；**TX 策略圍籬**在 `:670-672`（RX_ONLY 擋掉所有 TX；FD_ONLY 只放行 `FF FF FF FF FF FF FF FD`）；預設策略在 `:81`。 |
| `can_control/ros2/motor_node.py` | 馬達 ROS 邊界；`backend` 參數預設 `mock`。 |
| `can_control/ros2/imu_node.py`、`imu_runtime.py` | HI14 ROS 驅動。 |
| `can_control/ros2/gui.py` | 正式 ROS GUI（`dexmart_ros_gui`）。 |
| `can_control/mit_codec.py` | 純離線 MIT codec（`encode_mit_command`、`pack_special_command`、`decode_feedback`）。 |
| `can_control/imu_canopen.py` | 唯讀 HI14 TPDO1–4 解碼器。 |
| `can_control/socketcan_transport.py` | SocketCAN transport（python-can）。 |
| `can_control/gs_usb_transport.py` | gs_usb 轉接器的 python-can transport。 |
| `can_control/interface_status.py` | 唯讀 SocketCAN 介面檢查。 |
| `can_control/mit_panel.py` | Direct Debug GUI（`dexmart_direct_gui`），MOCK 與 FD-only 模式；繞過 ROS。 |
| `can_control/m2_can_backend.py` | 刻意只能送 FD 的 SocketCAN worker（Direct Debug 用）。 |
| `can_control/motor_manager.py`、`motor_model.py`、`panel_safety.py` | Direct Debug 的 12 槽登錄表、狀態模型、fail-closed 操作員互鎖。 |
| `can_control/node6_cli.py` | Node 6 工具：`decode`（離線）、`listen`（RX）、`preflight`（SDO 讀取——會送出請求）、`special enable/disable`。 |
| `can_control/sdo_preflight.py`、`drive_ranges.py` | Node 6 SDO 盤點 → MIT 量化範圍。 |
| `config/motors.json` | 12 個泛用槽；槽 1 暫定 ID 6，`mapping_confirmed=false`、`enabled_in_config=false`，安全值為 null。 |
| `ros2_ws/src/dexmart_msgs/` | 原生 ROS IDL 訊息／服務。 |
| `ros2_ws/src/dexmart_bringup/` | `launch/system.launch.py`、`config/system.yaml`。 |
| `ros2_ws/src/can_control` | 指向專案根目錄的 symlink。 |

`dexmart_msgs` 刻意使用 `.idl` 原始檔：Lyrical 的 `.msg/.srv` 轉接器在 `桌面/…/中研院機器狗` 這類非 ASCII 路徑下會弄壞路徑。

## 建置與執行

ROS 2 Lyrical、Python 3.14。

```bash
cd ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
cd ..
ros2 launch dexmart_bringup system.launch.py backend:=mock start_gui:=true
```

Launch 參數：`backend`（mock）、`start_gui`（false）、`motor_can_interface`（""）、`motor_tx_policy`（RX_ONLY）、`imu_can_interface`（""）、`joint_config_path`、`params_file`。`config/system.yaml` 另設 `motor_can_bitrate: 1000000`、`imu_can_bitrate: 500000`、`imu_node_id: 8`、`control_rate_hz: 50.0`。沒有任何節點會執行 `ip link` 或變更 CAN 介面。

離線測試已在 2026-09-25 清理時移除（最後紀錄：2026-09-24 通過 144 個）。目前沒有專案測試可重跑。

Motor 6 回歸向量（離線檢查，不碰 CAN）：

```bash
python3 -c "from can_control.mit_codec import encode_mit_command; print(encode_mit_command(0.0, 1.0, 0.0, 1.0, 0.0).hex(' ').upper())"
# 7F FF 81 F0 00 33 37 FF   (p=0, v=+1 rad/s, Kp=0, Kd=1, tau_ff=0)
```

## ROS 介面

| Topic | 型別 |
|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState`——只發布新鮮且已分配的回授；缺少的關節不會捏造。 |
| `/motor_status` | `dexmart_msgs/msg/MotorStatusArray`——12 槽；實際伺服致能狀態未知。 |
| `/motor_commands` | `dexmart_msgs/msg/MotorCommandArray`——每筆都經過驅動端驗證。 |
| `/imu/data` | `sensor_msgs/msg/Imu`——mg→m/s²、deg/s→rad/s、四元數 WXYZ→ROS XYZW。 |
| `/imu/euler` | `geometry_msgs/msg/Vector3Stamped`——除錯用 Euler 角，單位度。 |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` |

服務：`/motor/enable`（`SetMotorEnable`）、`/motor/set_command`（`SetMotorCommand`）、`/motor/e_stop`（`SetEStop`）、`/motor/discover`（`DiscoverMotors`）、`/motor/safe_feedback_poll`（`SetSafePoll`）、`/motor/set_mapping`（`SetMotorMapping`）。命令模式：`DISABLED`、`POSITION`、`VELOCITY`、`RAW_MIT`。軟體 E-stop 不是實體緊急停止；在 `RX_ONLY` 下會鎖定狀態但無法送出 FD。

## TX 策略與硬體閘門

| 策略 | 行為 |
|---|---|
| `RX_ONLY` | 預設。只接收；所有 TX 被擋，包括關機時的 FD。 |
| `FD_ONLY` | 只放行 `FF FF FF FF FF FF FF FD`。用於核准的探索／安全輪詢（每 ID ≤10 Hz）。 |
| `MOTION` | FC + 循環 MIT，仍受所有驅動檢查約束。絕不為預設。僅限操作員。 |

每個閘門都需各自的明確操作員核准（詳見 `docs/PROJECT_PLAN.md`）：
1. **ROS Gate A——僅接收：** `backend:=socketcan`、操作員確認的介面名稱、`motor_tx_policy:=RX_ONLY`。待核准與介面名稱確認。
2. **Gate B——僅 FD 探索：** `motor_tx_policy:=FD_ONLY`、明確呼叫 Discover；每個 TX payload 都必須等於 FD frame。待核准。
3. **Gate C——單馬達 ROS 動作：** 需先釐清 Motor 6 關節限位行為、驗證對應／方向／限制、備妥實體停止方案，並另行核准。目前被這些前提條件阻擋。
4. **12 馬達調試：** 需 CAN 擴充接頭；一次一個 ID／關節。

## 文件地圖

- `README.md`——實作摘要與證據邊界。
- `docs/PROJECT_PLAN.md`——**權威**計畫、安全邊界、閘門。
- `docs/HANDOVER_GUIDE_zh-TW.md`——交付接收機關前的待辦項目（繁中）。
- `docs/progress/`——日期進度報告。`docs/evidence/`——原始擷取與截圖（只能新增）。
- `docs/archive/`——歷史、非權威資料（任務清單、bring-up 檢查表）。
- `Robot dog tech file/`——原廠 PDF：DEXMART CANopen v8、OMX MIT Mode v7、PJI106 規格書、HI14 規格書。

## 撰寫慣例

沿用文件中的證據用語（`UNKNOWN`、`TBD`、`UNVERIFIED`、`OBSERVED`，以及 `JOINT_LIMIT_SOURCE_UNRESOLVED` 這類具名阻擋項）。在 commit、文件與報告中，註明結果來自硬體、手動基準測試，還是 mock／離線。沒有已核准的閘門與 `docs/evidence/` 中的證據，就不宣稱硬體驗收。
