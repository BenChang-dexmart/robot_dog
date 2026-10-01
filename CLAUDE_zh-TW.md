# CLAUDE.md（繁體中文版）— DEXMART 四足機器狗（中研院機器狗）

> 本檔為 `CLAUDE.md` 的人類閱讀用翻譯；Claude Code 只會載入英文版 `CLAUDE.md`。兩者需保持同步。

12 關節四足機器人的 ROS 2 控制軟體。PJI106/OMS2 關節馬達使用 **Raw MIT over SocketCAN**；HI14 IMU 以 CANopen TPDO 遙測**僅接收**。正式 GUI 是 ROS 2 用戶端，絕不擁有 CAN socket。硬體清單中另有一台 CANopen LiDAR 與三台 USB RealSense D435f 攝影機，尚未整合。雷達不在範圍內。

本機是**硬體基準測試機**：匯流排上可能接著真實馬達。harness（`.claude/`）強制執行以下規則；任何可能碰到 CAN 的操作前請先讀。

## 從這裡開始（情境恢復）

請從本目錄（`中研院機器狗/`）啟動 `claude`，不要從上層 `Dexmart/` 啟動——見 Harness 一節的啟動目錄限制。開始任務時依序閱讀，其餘文件需要時才讀：

1. 本檔——安全規則與地圖。
2. `docs/CONTEXT_INDEX.md`——哪個問題該讀哪份文件、哪些是權威／歷史，以及已登記的文件衝突。
3. `docs/HANDOFF.md`——目前目標（可能是「待確認」）、阻塞、下一步、已跑過的檢查。內容易變：先看日期與 `git status`。
4. `docs/PROJECT_MEMORY.md`——過去的決策、偏好或陷阱可能相關時再讀。

依權威順序判斷：架構與閘門 → `docs/PROJECT_PLAN.md`；實作狀態 → 程式碼；硬體驗證 → `docs/progress/` §9 與 `docs/evidence/`，**並核對測試條件**。計畫不代表已實作；過去通過不代表目前重跑過；除了不會讓馬達運轉的長期許可（見安全規則）之外，過去的硬體授權不是下一次操作的授權。

## 安全規則（強制）

操作員 2026-09-30 的政策（`docs/PROJECT_MEMORY.md`）：只有可能讓馬達運轉或出力的訊號限操作員執行；其餘 Claude 不必詢問即可進行，操作員只做最終成果驗收。

### 絕不（NEVER）
- **絕不送出可能讓馬達運轉或出力的 CAN 訊號**，不論來自指令、腳本或設定：`motor_tx_policy` `MOTION`（Gate C；指令、launch 參數、params 檔或設定檔皆同）、進入馬達模式（`node6_cli special enable`、FC payload `FF…FC`）、MIT 命令 frame、set-zero（`FF…FE`；Set Zero 刻意不開放）、EEPROM 或驅動器參數寫入（SDO download）、CiA 402 controlword 或目標值寫入、NMT／SYNC／PDO frame。Claude 只準備這些指令，由操作員在自己的終端機執行。
- **絕不從 guard 無法檢查的程式碼發送**：呼叫 CAN socket `send` 或轉呼叫 CAN 工具的腳本／行內程式、`cangen`、`cangw`、`canfdtest`、`can_player`、`can_bridge`。要送就用 `cansend`／`canplayer`（每個 frame 都會檢查）或有圍欄的工具。
- **絕不變更非 CAN 的網路**（其他介面、`networkctl`、`nmcli`）：操作員的筆電經 SSH 連 ROS 2。
- **絕不把 mock／離線結果當成硬體驗證。** 三類要分開：`docs/evidence/`、`docs/progress/` 中的硬體證據；ROS 2 以外的手動基準觀察；mock／離線執行。
- **絕不捏造硬體數值**：馬達 ID、關節對應、方向、零點、限制、位元率、介面名稱。未知就維持 `UNKNOWN`／`TBD`／null。
- **絕不修改或刪除 `docs/evidence/` 中已存在的檔案。** 證據只能新增；請建立新的日期檔。
- **在每台馬達個別完成調試前，絕不同時致能多台。**

### 不必詢問即可進行（guard 逐次檢查）
- 讀取與監聽：`candump`、`node6_cli listen`／`preflight`（SDO 讀取）、介面狀態與統計。
- 送出 Exit Motor Mode（FD）與 SDO 讀取請求：`cansend`（白名單：送往馬達 ID 1–15 的 FD、送往 Node 1–127 的 SDO upload 請求）、每個 frame 都通過同一白名單的 `canplayer -I <log>`、`node6_cli special disable`。
- 設定 CAN 介面 `can*`、`vcan*`、`vxcan*`、`slcan*`（`ip link set … type can bitrate …`、CAN kernel 模組、`slcand`）；該介面被 DEXMART driver 持有時除外。
- 以 `motor_tx_policy` `RX_ONLY` 或 `FD_ONLY` 在真實 CAN 上執行 ROS driver（ROS Gate A／B），含 `/motor/discover`、`/motor/safe_feedback_poll`、`/motor/e_stop`。socketcan 的馬達 launch 需要有效的 TX fence stamp：TX 路徑有任何修改後先跑 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_tx_policy_fence.py -q`。
- 編輯安全關鍵檔案。下次上硬體前由 fence stamp 重新檢查 TX 路徑，每份 Gate 報告附上次驗證以來這些檔案的 diff。

### 必須（MUST）
- 送 FD（Discover、安全輪詢、E-stop、`special disable`）前，確認沒有馬達正在承重：FD 會卸力，承重的關節會掉下來。
- **只有**當某顆馬達在 `config/motors.json` 的槽同時有 `mapping_confirmed`、非 null 的安全限位與 `enabled_in_config`，**而且**該對應、方向與限位是依 `docs/PROJECT_PLAN.md` 的閘門驗證過的，才視為已調試。檔案裡有值不代表驗證過。哪些槽符合、哪些 ID 在匯流排上有回應、每顆還有哪些 `UNKNOWN`，維護在 `docs/HANDOFF.md` §4 與 `docs/motor_can_params.md`，不在本檔。
- 以 **`docs/PROJECT_PLAN.md`** 為架構與閘門的權威來源。`docs/archive/task_list.md` 是非權威的待辦清單。
- 維持安全的 launch 預設值：`backend=mock`、`motor_tx_policy=RX_ONLY`、CAN 介面空白、`start_gui=false`。

## Harness（`.claude/`）

| 檔案 | 角色 |
|---|---|
| `.claude/settings.json` | 註冊 hooks；對一律不允許的工具保留備援 `deny` 規則（`cangen`、`cangw`、`can_player`、`can_bridge`）；安全指令的 `allow` 規則（`colcon build`、`candump`、`ip -br link`、`pytest`）。 |
| `.claude/hooks/can_guard.py` | Bash/Edit/Write/NotebookEdit 的 PreToolUse 防護，實作上述安全規則。**deny**：任何形式的 `MOTION`、`special enable`、白名單（FD／SDO 讀取）以外的 `cansend`／`canplayer` frame、無法檢查 frame 的 CAN 工具、會發送的程式碼、非 CAN 網路變更；DEXMART driver 持有匯流排時（鎖檔在 `$XDG_RUNTIME_DIR` 或 `/tmp`）的 CAN 介面／模組變更與 `/motor/enable`、`/motor/set_command`、`/motor/set_mapping`、`/motor_commands`、`ros2 bag play`；沒有有效 fence stamp 的 socketcan 馬達 launch；修改既有證據；手寫 fence stamp。**ask**：修改 Claude Code harness 本身（`.claude/` 設定、hooks、skills，`~/.claude` 設定，`~/claude-harness*`）。會讀取指令直接指名的腳本與 `python -m` 模組；相對路徑依 payload 的 `cwd` 解析並跟隨 symlink；here-document 的內容視為資料，除非是交給 shell 執行。絕不回傳 allow。內部錯誤一律 ask（fail closed）。稽核 log：`~/.local/state/dexmart/guard.jsonl`。 |
| `.claude/hooks/session_context.py` | SessionStart：回報 CAN 介面、DEXMART 匯流排持有者與 fence stamp 狀態。 |
| `can_control/fence_stamp.py`、`tests/test_tx_policy_fence.py`、`tests/conftest.py` | TX 圍籬測試。包含全部圍籬測試且全數通過的一次執行，會對 TX 路徑檔案寫入 stamp（`~/.local/state/dexmart/fence_stamp.json`）；socketcan 馬達 launch 需要它。前提是 driver 執行的就是這些原始檔（`colcon build --symlink-install` 之後即是如此）。 |
| `.claude/hooks/test_can_guard.py`、`test_can_guard_paths.py` | `python3 -m pytest .claude/hooks -q`——修改 guard 後必跑。 |

Skills（`claude` 啟動時載入；guard 會在修改它們前先 ask）：
- `can-trace-analysis`（`.claude/skills/`，在本 repo）——離線分析已錄好的擷取（`candump -L` log、`docs/evidence/` JSONL）。絕不擷取或發送。
- `dexmart-can`（`~/.claude/skills/`，只在本機）——由原廠 PDF 整理的創盟驅動器 CAN 協定參考：OMX MIT frame、CANopen SDO/PDO/NMT、驅動參數與物件索引。
- `ros2-engineering-skills`（第三方，https://github.com/dbwls99706/ros2-engineering-skills，Apache-2.0）——通用 ROS 2 工程指引：launch、QoS/DDS、colcon/ament、lifecycle、ros2_control、測試。僅供參考，絕不凌駕安全規則或 CAN guard。2026-09-30 以純知識版（v1.6.1）裝在 `~/.claude/skills/`，刻意不裝上游的 plugin hook；不要再另外啟用 `ros2-engineering` plugin。它的驗證器需要 PyYAML，系統 `python3` 沒有。
- `qt-ui-design`（Qt Company，BSD-3-Clause 或商業授權）與 `hmi-design-full`（timhok，MIT）——GUI 工作與 `ui-designer` agent 用的 UI/UX 與操作員 HMI 設計規則。第三方、僅供參考，以純知識版放在 `.claude/skills/`，固定 commit，審查紀錄在各自的 `SOURCE.md`（2026-10-01 安裝），不自動更新。UI 輸入與現成 URDF 的事實：`docs/design/ui_inputs.md`。

已知限制——harness 是防護層，不是安全系統本身：
- 它看得到指令文字，以及指令直接指名的腳本與 `python -m` 模組；不追 import，也看不到產生的程式碼。
- 本檔與 `.claude/settings.json` 只有在本目錄啟動 `claude` 時才會載入（上層 `Dexmart/` 或子目錄都不會）。全域 harness `~/claude-harness-v2`（2026-09-30 以其 `install.py` 裝進 `~/.claude`；`--uninstall` 可還原）會在任何目錄執行同一個 guard。`.claude/settings.local.json` 從 git 根目錄（`Dexmart/`）載入。
- auto 模式下 hook 回 `ask` 一定跳提示（分類器仍可否決，但不能靜默核准）。分類器也會讀本檔，並拒絕 Claude 自行修改 harness（`[Self-Modification]`），除非操作員明確要求。
- 若 hook 本身無法執行（例如沒有 `python3`），Claude Code 會照常執行，只剩備援 `deny` 規則。
- 真正的安全邊界是程式碼層的 TX 圍籬（預設 `RX_ONLY`；`FD_ONLY` 只放行 FD）、fence stamp 與實體緊急停止。
- 舊帳號（`~/.claude-personal`）仍使用 `~/claude-harness` 與 Bash 沙箱；那個沙箱看不到 `can0`，所以硬體工作在新帳號（`~/.claude`、auto 模式、不開沙箱）進行。兩者都不在本 repo，不要假設其他機器也有。
- `.claude/hooks/test_can_guard*.py` 只測試 guard 的決策邏輯，不是專案測試套件，也不代表 ROS runtime 的任何結果。

## 硬體狀態

不在本檔維護（放在這裡一週內就過期了）。硬體結果與 Verified/Unverified 矩陣：`docs/progress/`（最新日期報告 §9）與 `docs/evidence/`。目前每顆馬達的狀態、未解的阻塞項與仍為 `UNKNOWN` 的項目：`docs/HANDOFF.md` §3–4。經 CAN 讀到的驅動器參數：`docs/motor_can_params.md`。計畫層級的常數（回授 ID 範圍、HI14 COB-ID、位元率）：`docs/PROJECT_PLAN.md`。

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
| `can_control/ros2/motor_runtime.py` | 馬達 runtime；**TX 策略圍籬**在 `MitMotorRuntime._send_locked`（RX_ONLY 擋掉所有 TX；FD_ONLY 只放行 `FF FF FF FF FF FF FF FD`）；預設策略（`RX_ONLY`）在 `MitMotorRuntime.__init__` 設定。已 Enable 但沒有命令的馬達由 `_keepalive_locked` 重送 FC 當 keep-alive（≤ `enable_keepalive_hz`，只在 MOTION；驅動器反應 `UNVERIFIED`，見 `docs/PROJECT_PLAN.md`）。 |
| `can_control/ros2/multibus_runtime.py` | `MultiBusMotorRuntime`：每條 CAN 匯流排一個 `MitMotorRuntime`（依 `MotorConfig.bus`），E-stop／reset／shutdown 廣播到每條 bus，`bus_fault_policy`（預設 `isolate`，或 `all_stop`）。目前只有離線／mock；哪顆馬達在哪條 bus 為 `UNKNOWN`。 |
| `can_control/ros2/command_hold.py` | GUI 端以 20 Hz 重送已暫存的命令（driver 會停用命令超過 `command_timeout_sec`（0.35 秒）沒更新的馬達）。被拒絕或服務中斷就釋放保持，不會自動恢復。 |
| `can_control/joint_frame_derivation.py`、`can_control/stand_sequence.py` | 離線：把推算出的**提案**關節座標系寫入 `config/motors.derived_proposal.json`（不寫 `motors.json`；不明的維持 `UNKNOWN_NEEDS_BENCH`）；協調姿勢變更用的斜坡規劃器。 |
| `can_control/ros2/motor_node.py` | 馬達 ROS 邊界；`backend` 參數預設 `mock`；`motor_can_interface`（單一 bus）或 `motor_can_interfaces`（`front=can0,rear=can1`），不可同時設。 |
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
| `can_control/node6_cli.py` | Node 6 工具：`decode`（離線）、`listen`（RX）、`preflight`（唯讀 SDO 讀取——會送出請求；`--confirm-node-id` 接受 1–15，裝置識別不符預設中止，需明確加 `--allow-unknown-identity`）、`special enable/disable`（僅限 Node 6）。 |
| `can_control/sdo_preflight.py`、`drive_ranges.py` | Node 6 SDO 盤點 → MIT 量化範圍。 |
| `config/motors.json` | 12 個槽，命名 `{腿}_{關節}`。欄位語意（`enabled_in_config` 才是實際的啟用閘；每顆的 `mit_p_max`／`mit_v_max`／`mit_t_max` 量化範圍，null＝未讀 → 拒絕 Enable 與指令；`direction`／`zero_offset` 必須成對，限位維持原始座標；選填 `bus`）規定在 `docs/PROJECT_PLAN.md`「Motor configuration」。目前哪些槽已填：`docs/HANDOFF.md` §4。絕不把推算或猜測的值寫進這裡；提案放 `config/motors.derived_proposal.json`。 |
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

Launch 參數：`backend`（mock）、`motor_backend`／`imu_backend`（預設等於 `backend`；可讓一個節點用 `socketcan`、另一個維持 `mock`，例如只有一個 CAN 轉接器時）、`start_gui`（false）、`motor_can_interface`（""）、`motor_can_interfaces`（""，例如 `front=can0,rear=can1`）、`bus_fault_policy`（isolate）、`motor_tx_policy`（RX_ONLY）、`imu_can_interface`（""）、`joint_config_path`、`params_file`。`ros2_ws/src/dexmart_bringup/config/system.yaml` 另設 `motor_can_bitrate: 1000000`、`imu_can_bitrate: 500000`、`imu_node_id: 8`、`control_rate_hz: 50.0`、`enable_keepalive_hz: 5.0`（0 關閉閒置 FC keep-alive）。參數只在啟動時讀一次，之後唯讀。沒有任何節點會執行 `ip link` 或變更 CAN 介面。

離線測試（`tests/`，假 transport、不碰 CAN；原本的測試在 2026-09-25 清理時移除，2026-09-29 起重建）：

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests -q   # 此變數避免 ROS 的 pytest 外掛因缺少 `yaml` 而失敗
```

涵蓋 TX 圍籬、每顆 MIT 量化範圍、命令保持與 0.35 秒逾時、Enable keep-alive、排程器逐槽隔離、多 bus 路由與 E-stop、關節座標換算、推算工具、斜坡規劃器、MIT codec、Direct Debug 的 FD-only 圍籬、HI14 解碼器。這些是 mock／離線結果，不是硬體驗證；mock backend 不會執行排程器，所以逾時只能用假 transport 測。`tests/test_ros_nodes_mock.py` 在行程內起兩個節點（mock backend），只在 sourced workspace 加 `/usr/bin/python3` 下執行；這台機器的 shell `python3` 是缺 `em` 的 venv，在那裡會整檔 skip（`docs/PROJECT_MEMORY.md` P-18）。從專案根目錄裸跑 `pytest` 由 `setup.cfg` 限制在 `tests/`（`ros2_ws/src/can_control` 是 symlink 迴圈，P-19）。最新的通過數與日期記錄在 `docs/HANDOFF.md` §3，不在本檔。

Motor 6 回歸向量（離線檢查，不碰 CAN）：

```bash
python3 -c "from can_control.mit_codec import encode_mit_command; print(encode_mit_command(0.0, 1.0, 0.0, 1.0, 0.0).hex(' ').upper())"
# 7F FF 81 F0 00 33 37 FF   (p=0, v=+1 rad/s, Kp=0, Kd=1, tau_ff=0)
```

## ROS 介面

型別、單位與語意：`docs/PROJECT_PLAN.md`「ROS packages and topic/service contract」一節。

- Topics：`/joint_states`、`/motor_status`、`/motor_commands`、`/imu/data`、`/imu/euler`、`/diagnostics`。`/joint_states` 只發布新鮮且已分配的回授，缺少的關節不會捏造；每筆 `/motor_commands` 都經過驅動端驗證。
- 服務：`/motor/enable`、`/motor/set_command`、`/motor/e_stop`、`/motor/discover`、`/motor/safe_feedback_poll`、`/motor/set_mapping`。命令模式：`DISABLED`、`POSITION`、`VELOCITY`、`RAW_MIT`。
- 軟體 E-stop 不是實體緊急停止；在 `RX_ONLY` 下會鎖定狀態但無法送出 FD。

## TX 策略與硬體閘門

| 策略 | 行為 |
|---|---|
| `RX_ONLY` | 預設。只接收；所有 TX 被擋，包括關機時的 FD。 |
| `FD_ONLY` | 只放行 `FF FF FF FF FF FF FF FD`。用於探索／安全輪詢（每 ID ≤10 Hz）。 |
| `MOTION` | FC + 循環 MIT，仍受所有驅動檢查約束。絕不為預設。僅限操作員。 |

閘門（詳見 `docs/PROJECT_PLAN.md`）：
1. **ROS Gate A——僅接收：** `backend:=socketcan`、確認過的介面名稱、`motor_tx_policy:=RX_ONLY`。操作員自 2026-09-30 起給予長期許可；需要有效的 fence stamp。
2. **Gate B——僅 FD 探索：** `motor_tx_policy:=FD_ONLY`、明確呼叫 Discover；每個 TX payload 都必須等於 FD frame（用 `candump` 檢查）。操作員自 2026-09-30 起給予長期許可；不得有馬達正在承重。
3. **Gate C——單馬達 ROS 動作：** 僅限操作員；需先驗證對應／方向／限制、備妥實體停止方案，並另行核准。
4. **12 馬達調試：** 需 CAN 擴充接頭；一次一個 ID／關節；所有動作步驟僅限操作員。

## 文件地圖

依問題路由見 `docs/CONTEXT_INDEX.md`；本清單只是檔案清冊。

- `README.md`——實作摘要與證據邊界。
- `docs/PROJECT_PLAN.md`——**權威**計畫、安全邊界、閘門。
- `docs/CONTEXT_INDEX.md`、`docs/HANDOFF.md`、`docs/PROJECT_MEMORY.md`——情境路由、當前狀態、長期記憶。
- `docs/motor_can_params.md`——每顆馬達經 CAN 讀到的驅動器參數（登記表；原始 JSONL 留在 `docs/evidence/`）。
- `docs/HANDOVER_GUIDE_zh-TW.md`——交付接收機關前的待辦項目（繁中）。
- `docs/progress/`——日期進度報告。`docs/evidence/`——原始擷取與截圖（只能新增）。`docs/reviews/`——日期審查報告（離線）。
- `docs/todolist.md`、`docs/checklists/`——操作員待辦與台架準備清單；不是證據。
- `docs/archive/`——歷史、非權威資料（任務清單、bring-up 檢查表）。`docs/superpowers/plans/`——計畫，不等於已實作。
- `Robot dog tech file/`——原廠 PDF：DEXMART CANopen v8、OMX MIT Mode v7、PJI106 規格書、HI14 規格書。

## 撰寫慣例

沿用文件中的證據用語（`UNKNOWN`、`TBD`、`UNVERIFIED`、`OBSERVED`，以及 `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK`、`JOINT_LIMIT_SOURCE_UNRESOLVED` 這類具名阻擋項）。具名阻擋項絕不從文件中刪除；狀態改變時縮小其範圍，並在 `docs/PROJECT_MEMORY.md` 的被取代表格加一列。在 commit、文件與報告中，註明結果來自硬體、手動基準測試，還是 mock／離線。沒有已核准的閘門與 `docs/evidence/` 中的證據，就不宣稱硬體驗收。

## 維護情境（Maintaining context）

以下是約定，不是自動化。本 repo 唯一會自動發生的行為，是 `.claude/` 內 hook 的動作（SessionStart 回報 CAN 介面、匯流排持有者與 fence stamp；PreToolUse 防護指令與編輯），以及 `tests/conftest.py` 在圍籬測試全數通過後寫入 fence stamp。沒有任何 hook 會更新文件；不要宣稱記憶會自動更新。

**一個事實只有一個主要維護位置**——其他文件用連結引用，不複製：

| 資訊類型 | 主要位置 |
|---|---|
| 規則、啟動目錄限制、閱讀順序 | 本檔 |
| 架構、閘門、ROS contract | `docs/PROJECT_PLAN.md` |
| 硬體結果、Verified/Unverified 矩陣、阻塞項 | `docs/progress/`（最新日期報告）與 `docs/evidence/` |
| 該讀哪份文件；文件衝突 | `docs/CONTEXT_INDEX.md` |
| 目前目標、下一步、已跑檢查、未提交狀態 | `docs/HANDOFF.md` |
| 偏好、決策與理由、陷阱、被取代的結論 | `docs/PROJECT_MEMORY.md` |

**何時更新：**
- **開始任務：** 依「從這裡開始」的順序閱讀。若 `docs/HANDOFF.md` 寫目標待確認，請問操作員；不要從最新的計畫檔推定。
- **工作途中：** 做出決策、出現或解除阻塞、驗證狀態改變時，當下更新 `docs/HANDOFF.md`，不要只靠結束前一次摘要。可長期沿用的決策或陷阱寫入 `docs/PROJECT_MEMORY.md`。
- **結束任務或交接：** 在 `docs/HANDOFF.md` 記錄本次變更、實際跑過的檢查與結果（標明硬體／人工 bench／mock-離線）、剩餘工作與下一個具體動作。
- **結論失效：** 不要刪除。在 `docs/PROJECT_MEMORY.md` 的「被取代的結論」表格記錄由什麼取代、原因與日期。摘要不得讓 `UNKNOWN`、`UNVERIFIED` 或具名阻擋項消失。
- **硬體授權：** 操作員 2026-09-30 的長期許可只涵蓋不會讓馬達運轉的操作（見安全規則）。任何可能讓馬達運轉的操作都由操作員逐次授權；絕不把這類授權存成長期通行證。
- **不要保存：** 密鑰、憑證、無關個人資訊、完整對話、暫時輸出、未驗證猜測、一次性失敗。不要修改 `docs/evidence/` 既有檔案；發現差異就登記在 `docs/CONTEXT_INDEX.md`。
- **保持本檔精簡。** 細節放在連結文件；引用程式碼用符號名稱而非行號；同一次變更內同步更新 `CLAUDE_zh-TW.md`。
