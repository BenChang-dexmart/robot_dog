# 操作員 HMI 第二階段設計筆記（ROS 橋接、即時模式、研究用頁面）

**日期：** 2026-10-01　|　**性質：** 設計＋實作說明。所有截圖與測試都是 **mock／離線**（沒有連 driver、沒有送 CAN、沒有跑 ROS 節點）。
**上游：** `docs/design/2026-10-01_hmi_design_note.md`（第一階段，§7 錨點、§8 驗收流程、§11 降級要求）、`docs/design/ui_inputs.md` §1 第八輪、`docs/HANDOFF.md` §5 第 9 項 (a)。本筆記不改它們。
**程式：** `can_control/hmi/`（新增 `app.py`、`live.py`、`model.py`、`ros_bridge.py`、`sim_source.py`、`oplog.py`、`charts.py`、`widgets.py`）。**截圖：** `docs/design/screens/p2_*.png`。

---

## 1. 範圍

做：ROS 橋接（`ros_bridge.py`，ROS 2 客戶端，不開 CAN socket）；即時模式（拖目標窗 → 限速跟隨）；20 Hz 保持（重用 `can_control/ros2/command_hold.CommandHold`，不重寫）；「進階」頁（Raw MIT 五參數）；12 關節總表；姿勢頁內的即時曲線；時序與匯流排診斷頁；命令回顯與追蹤誤差；操作日誌（`~/dexmart_hmi_logs/`，每天一個 JSON Lines）；3D 建不起來時的降級畫面。

不做（列為未做）：探測頁（`/motor/discover`）、對應頁（`/motor/set_mapping`，P-23 陷阱）、語言切換、IK 拖足端、預設姿勢送出、錄製匯出。

舊 GUI（`can_control/ros2/gui.py`）**不 import**（操作員：不沿用）；只參考它的 service 名稱與欄位。

## 2. 頁面

左側導覽：**姿勢**（主頁）｜**總表**｜**診斷**｜**進階**｜**日誌**。頂部狀態列、軟體急停、釋放、底部命令回覆列在每一頁都在。

| 頁 | 任務 | 內容 |
|---|---|---|
| 姿勢 | 拖目標窗讓 slot 6 跟著轉 | 版面 B（第一階段）；右側面板加「出力」區（每顆第一次出力的按住確認、送出目標、命令回顯、追蹤誤差、回授原始值）；底部可收合的曲線條 |
| 總表 | 一眼看 12 顆（＋偵測到但未指派的 ID） | 每列：關節、slot、ID、狀態原文、回授年齡、p、v、τ、MOS／馬達溫度原始值、錯誤碼、Enable 要求、driver 暫存命令 |
| 診斷 | 時序與匯流排 | 匯流排卡、時序卡（/motor_status 間隔、時間戳差、每個 service 往返延遲）、每顆回授年齡與估計頻率、安全輪詢開關、`/diagnostics` 原始鍵值 |
| 進階 | Raw MIT 五參數 | 關節、位置／速度／Kp／Kd／τ_ff（預設＝目前位置／0／2.9／1／0）、進入即時、按住確認 Enable、「送出並保持」、命令回顯 |
| 日誌 | 看今天寫了什麼 | 檔案路徑、寫入狀態、最近事件表 |

**換頁＝釋放並回到預覽**（第三輪：重開或切換頁面就回預覽），所以研究人員要在即時中看曲線，曲線放在姿勢頁底部，不是另一頁。

## 3. 單一提交路徑（`live.LiveController`）

所有會送 `/motor/enable true` 或 `/motor/set_command` 的動作都只經過 `LiveController`；它沒有 Qt／ROS 依賴，時間與送出函式由外部注入，測試在 `tests/test_hmi_live.py`。

**只改預覽、絕不送出：** 拉桿、雙擊輸入、「目標＝實際」、「回到零位」、預設姿勢、3D 預覽拖移。

**明確觸發（會送出）：** 即時模式中在目標窗拖移（拖移中持續更新目標）、面板的「送出目標」、進階頁的「送出並保持」、每顆第一次出力的「按住 1 秒」。

**每個觸發都檢查（不滿足就不送，原因寫在畫面上，來源標「GUI」）：**

| 條件 | 不滿足時顯示 |
|---|---|
| 即時模式 | 預覽模式：不送命令 |
| `/motor_status` 0.5 s 內有更新 | 沒有 /motor_status（N 秒）：不送命令 |
| 急停未鎖 | 軟體急停已鎖住 |
| 一次只有一個關節出力 | 一次只能一個關節出力：先按 Esc 釋放 X |
| 這顆已按住 1 秒確認 | 第一次出力前要按住 1 秒確認 X |
| （送命令時）有新鮮回授與錨點 | X 沒有新鮮回授／需重新對齊 |

**不在 GUI 擋的：** slot 是否 `enabled_in_config`、有沒有馬達、限位、Kp／Kd 上限 —— 由 driver 判斷，GUI 照原文顯示（操作員 2026-10-01：FR_hip、FR_thigh 照常可拖，由 driver 拒絕）。所以「只有 slot 6 會出力」是 driver 設定的結果（`config/motors.json` 只有 slot 6 啟用），加上 GUI 一次只讓一顆出力。

**跟隨（斜坡）：** Enable 成功後第一個命令＝當下原始 p（不跳）；之後每 50 ms `p_cmd` 往 `p_goal` 最多走 `min(15°/s, driver max_velocity) × 0.05 s`。`p_goal = p_anchor + (q − q_anchor)`，有 driver 原始限位時先夾進限位（夾住時顯示「已到可送範圍邊界」）。命令：`mode=POSITION`、`velocity`＝斜坡速度（到了為 0）、Kp／Kd＝硬度、`torque_ff=0`。進階頁用同一個斜坡夾位置（顯示「限速中」），速度、Kp、Kd、τ_ff 照輸入送，由 driver 驗證。

**硬度：** 軟＝Kp 2.9／Kd 1（第八輪）；中、硬 `TBD`，按鈕停用並寫原因。

**停止：**

| 事件 | 動作 |
|---|---|
| Esc（釋放；對話框開著也一樣） | 停止保持；對每顆 GUI 啟用過的關節送 `/motor/enable false`；回到預覽 |
| F12（軟體急停） | 停止全部保持；`/motor/e_stop stop=true`；回到預覽 |
| 換頁、關窗 | 同 Esc |
| `/motor_status` 超過 0.5 s 沒更新 | 同 Esc（disable 可能送不到，照樣顯示結果） |
| 出力中的關節回授中斷或錨點作廢 | 那顆停止保持＋送 Disable；即時模式不關 |
| 保持被拒（driver 回 `success=false`）或 service 不可用 | 那顆停止保持＋送 Disable，標「被拒」，之後只預覽；即時模式不關 |

**為什麼停止時一定送 Disable：** Gate C2 放開保持後 19 秒沒有 FD（HANDOFF §3，根因 `UNKNOWN`），不能只靠 driver 0.35 s 逾時。FD 會放力矩，前提是腿懸空。
2026-10-13: superseded for live mode by `command_timeout_action=hold` (commit 71bc627); see docs/PROJECT_PLAN.md.

## 4. 即時流程（驗收：拖 FR，slot 6 跟著轉）

1. 診斷頁開「安全輪詢（只送 FD，放力矩）」→ FR_calf 有新鮮回授（閒置驅動器不主動回授）。出力中這個開關停用。
2. 姿勢頁：進頁時目標＝實際（錨點 `q=0 ↔ 當下 p`，第一階段 §7）。
3. 工具列「即時」→ 對話框（目標＝實際（預設）／限速走過去、硬度、座標規則、「腳懸空、實體急停在手邊」）→ 按住 1 秒。
4. 拖 FR 小腿 → 面板出現「按住 1 秒：讓 FR_calf 出力」→ 按住 → `/motor/enable`（driver 在鎖內停輪詢、送 FC）→ 成功後開始 20 Hz 保持，第一個命令＝目前位置。
5. 拖移 → 限速跟上；面板顯示送出的五參數、driver 暫存的命令（`target_*`）、追蹤誤差 `p_cmd − p`、是否限速中。
6. Esc → 停止保持＋Disable → driver 送 FD → **閒置驅動器不再回授：數秒後 FR_calf 變「無資料」、錨點作廢、顯示「需重新對齊」**。這是正常結果，不是錯誤；要再出力，先重開安全輪詢，再按「目標＝實際」。

## 5. 狀態（第一階段 §4 之外新增）

| 狀態 | 畫面 |
|---|---|
| 3D 無法使用（VTK 匯入、EGL／GL、網格任一失敗） | 3D 區換成「3D 無法使用」卡：例外類型＋錯誤原文（可選取）＋排查提示；狀態列、急停、釋放、面板、其他頁照常 |
| 等待第一次出力確認 | 面板橙色「按住 1 秒：讓 X 出力」＋說明會送 `/motor/enable` |
| Enable 送出中 | 面板「等待 driver 回覆…」 |
| 出力中 | 目標窗橙框；面板「出力中・20 Hz 保持」＋命令回顯 |
| 一顆出力中又拖另一顆 | 回覆列 GUI 原因「一次只能一個關節出力…」；被拖的那顆只預覽 |
| 釋放後回授消失 | §4 第 6 步 |
| 日誌寫入失敗 | 頂部下方橙色橫幅「操作日誌寫入失敗：原文」；GUI 繼續運作 |
| ROS 無法啟動（`--ros` 但沒有 rclpy／dexmart_msgs） | 主視窗照開，連線晶片「ROS 無法啟動」＋錯誤原文；送出路徑全部回「service 不可用」 |

## 6. 文字來源

- **driver 原文：** service 回覆的 `message`，原樣顯示（可選取），回覆列晶片「driver 原文」。
- **GUI 自己的文字：** §3 表格的原因、「service 不可用」、保持停止原因前綴，晶片「GUI」。保持被拒時 `CommandHold` 傳回的就是 driver 原文，照原文顯示。
- mock 來源（`sim_source.py`）的回覆字串逐字取自 driver 程式（`mock_source.REPLY_SAMPLES` 與 `motor_node` 的 enable／disable／e_stop 文字），標 MOCK。

## 7. 資料邊界（`model.py`）

`MotorStatus` 對未知值填 0.0（`motor_node._motor_status`）。在進入 GUI 前一次轉成 `None`：限位看 `safety_limits_configured`、p／v／τ 看 `feedback_valid`、`motor_id` 看 `assigned`、`target_*` 在 `mode == DISABLED` 時、溫度在沒有回授時。偵測到但未指派的 ID（`slot_index 0`）另列。測試：`tests/test_hmi_oplog.py` 的 0.0→None 幾項（`SimpleNamespace`；有 `dexmart_msgs` 時用真的訊息類別，不起節點；原寫 `tests/test_hmi_model.py`，該檔不存在，2026-10-02 更正）。

## 8. 執行緒

ROS 來源：一個 `SingleThreadedExecutor` 執行緒；20 Hz 斜坡＋`CommandHold.tick` 跑在 ROS timer（3D 拖一步曾量到 p95 約 120 ms，重送不能跟 Qt 綁在一起）。`/motor_status` 在 ROS 執行緒就交給 `LiveController.observe`（新鮮度判斷不受 Qt 卡頓影響）。`LiveController` 用 `RLock`。Esc／F12 用應用程式層事件過濾器（`app.GlobalKeys`），模態對話框、選單、輸入框開著時也有效（`QShortcut` 在模態對話框擋住主視窗時不會觸發）。所有回覆與狀態經 Qt 佇列訊號回 GUI 執行緒。畫面以 20 Hz 合併重畫（`/motor_status` 是 50 Hz）。mock 來源用 `QTimer`。

## 9. 診斷與曲線的標示

- 每顆回授頻率：GUI 由 `feedback_age_sec` 變小的次數**估計**，上限是 `/motor_status` 發布頻率（50 Hz），標「估計」。
- driver 時間戳與 GUI 收到時間的差：包含兩台機器的時鐘差（未知），標「含時鐘差」。
- 往返延遲：每次 service 呼叫從送出到回覆，GUI 量測。
- 曲線：時間窗 10 s；資料中斷就斷線，不內插；位置圖三條：實際（藍實線）、送出命令（灰虛線）、目標（灰點線）—— 以線型區分，不只靠顏色；IMU roll（藍實線）／pitch（綠 `#0A8F6A` 虛線），色盤經 dataviz 驗證（light 全 PASS）。每張一個 y 軸，單位寫在標題。

## 10. 操作日誌

`~/dexmart_hmi_logs/YYYY-MM-DD.jsonl`（本機日期），每行一個 JSON：`ts`（ISO，毫秒）、`event`、`joint`、`service`、`success`、`message`（原文）、`origin`（driver／GUI）、`source`（ROS／MOCK）、以及事件相關欄位（`q_target_deg`、`p_target`、`anchor`、`kp`、`kd`、`fields`）。記：進出即時、確認、enable／disable、送出目標（拖移結束與按鈕時各一筆，不記每次 20 Hz 重送）、回覆、被拒、急停、釋放、保持停止。寫入失敗不中斷 GUI，顯示橫幅。不進 git、不寫 `docs/evidence/`。

## 11. 視覺補充

沿用第一階段 token。新增 QSS：`QTableWidget`／`QHeaderView::section`／`QPlainTextEdit`／`QDoubleSpinBox`（已有）／`QTabBar`，前景背景都自己指定；強制深色調色盤逐像素比對擴到新頁面。

## 12. 待操作員決定（一次問完）

1. **一次一顆出力：** 現在 GUI 只讓一顆出力；FR_calf 出力中拖 FR_hip，會得到 GUI 的拒絕（不是 driver 原文）。可以嗎？
2. **安全輪詢開關放在診斷頁**（只送 FD、會放力矩；出力中停用）。可以嗎？
3. **進階頁的位置也走 15°/s 斜坡**（輸入離目前很遠時不跳）。研究用要「原樣送」嗎？
4. **Esc 之後回到預覽**（要再出力得重新進即時）。可以嗎？
5. **`/motor_status` 0.5 s 沒更新就全部釋放**：這個時間要不要改（SSH 隧道延遲 `UNKNOWN`）？
6. **中／硬** Kp／Kd 數值（現在停用）。
7. 日誌寫入失敗時：現在只顯示橫幅、照常可操作；要不要改成禁止進即時？

## 13. 驗證（全部 mock／離線）

- 測試：`tests/test_hmi_live.py`（提交路徑 18 項：預覽不送、每個拒絕都有原因、Enable 後第一個命令＝目前位置、斜坡上限與限位夾住、一次一顆、Esc／F12／狀態過期／回授中斷／被拒／service 消失、晚到的 Enable 回覆會被撤銷、Raw MIT 同一組閘門）；`tests/test_hmi_oplog.py`（JSON Lines、寫入失敗不拋例外、0.0→None 轉換，含真的 `dexmart_msgs` 類別，只在 sourced workspace 跑）；`tests/test_hmi_app.py`（3D 建不起來時視窗照開、錯誤原文、急停仍送到、換頁釋放、預覽拉桿不動目標、HoldButton 只認左鍵按滿、Esc 在模態對話框／數字框／開著的選單裡都能釋放、F12 在對話框裡能急停、已在即時時不會再開對話框）。
- 截圖：`python3 -m can_control.hmi.screens OUT --log-dir DIR`（offscreen、模擬 driver），存為 `docs/design/screens/p2_*.png`（libimagequant 256 色）。強制深色調色盤逐像素比對：姿勢頁出力中、總表、診斷、進階、日誌、降級畫面、進入即時對話框，差異皆為 `None`。
- 兩輪以上看圖修正：主要的修正有 primary 按鈕停用樣式、GUI 拒絕改標「未送出」（不跟 driver 的「被拒」混用）、曲線圖例換行、表格欄寬、降級畫面隱藏視角按鈕（停用圖示會吃桌面調色盤）、即時橫幅依頁面改字、目標窗副標依是否出力改字、Esc 後清除「被拒」標記。

## 14. 未驗證

- 沒有連真的 driver（ROS 橋接只在有 `dexmart_msgs` 的環境做了訊息轉換測試，沒有起節點、沒有呼叫 service）；`ros_bridge.py` 的 service 呼叫、20 Hz timer 在 executor 執行緒、關窗時 0.5 s 寬限送出 Disable：`UNVERIFIED`。
- 筆電上的效能、字型、DPR、EGL；SSH 隧道延遲對 0.5 s 狀態逾時與 0.35 s 命令逾時的影響：`UNKNOWN`。
- 3D 在原生崩潰（例如 X `BadAccess`）時，行程內的 try/except 接不住，降級畫面只涵蓋會拋 Python 例外的失敗。
- 模擬 driver 的動態與回授頻率是虛構的（標 MOCK）；截圖裡的曲線形狀不代表真機。

## 15. 追加（2026-10-01 晚，操作員回饋）：「重置」按鈕與 IMU

操作員已決定（不再問）：一個按鈕同時重置視角與目標預覽；IMU 九個值、3D 軸標、左側新頁「IMU」。

### 15.1 「重置」

- **位置：** 姿勢頁工具列，視角分段鈕與「連動」之後。文字「重置」＋逆時針箭頭圖示。
- **做什麼（只改預覽，絕不送出，不經 `LiveController` 的任何提交路徑）：** (1) 兩個 3D 視窗的相機回到「斜前方」（`quick_view("oblique")`；「獨立」時兩個都回去，連動開關不變）；(2) 目標預覽：有新鮮回授且有錨點的關節 → 目標＝實際；其餘（無回授、無馬達、需重新對齊）→ URDF 零位 0°。不呼叫 `realign`：重新對齊仍是「目標＝實際」的明確動作。
- **停用：** 有關節出力中或 Enable 等待回覆時。原因寫在按鈕 tooltip，並在工具列按鈕旁顯示一行說明「出力中：先按 Esc 釋放」（停用原因要看得到，不只 tooltip）。預覽與「即時但沒有出力」時可用。
- **日誌：** 預覽動作（拉桿、目標＝實際）都不記，重置也不記。
- **3D 降級畫面：** 按鈕照常顯示；只重置目標。

**為什麼操作員回不去（檢查結果）：** 視角按鈕本身會把相機完全重設（位置、焦點、view-up／roll、視角 24°；平移、縮放、極端仰角、「獨立」、再連動都測過，offscreen）。回不去的原因是兩個周邊問題：
1. **狀態顯示錯：** 旋轉之後工具列仍亮著「斜前方」，看起來相機還在預設視角，按下去也像沒事可做；「獨立」模式下工具列從不更新。修正：相機離開預設時取消分段鈕的選取。
2. **目標姿勢沒有回去的路：** 視角按鈕不動目標；「目標姿勢 → 全部目標＝實際」藏在選單裡，而且沒有錨點的關節（無回授、無馬達）**保持原樣**；目標窗允許拖每一顆關節，所以拖過的無馬達關節無法回到 0°。修正：「重置」把這些關節回到 0°。

### 15.2 IMU 資料

- `/imu/euler`（`geometry_msgs/Vector3Stamped`，°，x／y／z＝roll／pitch／yaw，`imu_node._publish_euler`，TPDO3）。
- `/imu/data`（`sensor_msgs/Imu`，`imu_node._publish_imu`，TPDO4 且有新鮮快照時才發）：`angular_velocity` rad/s → GUI 換算 °/s（`math.degrees`）；`linear_acceleration` m/s² 原樣顯示。`orientation` 不用（姿態用 `/imu/euler`）。
- 兩個 topic 新鮮度各自判斷（0.5 s），頻率＝最近 2 秒收到的筆數／2（GUI 估計），年齡＝現在 − 最後收到時間。過期顯示「—」與「無資料」，不顯示舊值。
- **軸向 PROVISIONAL：** HI14 安裝方向未驗證；假設 REP-103（x 前、y 左、z 上）。畫面上寫明。靜止時加速度 z 預期約 +9.81（未驗證）。
- model：新增 `ImuDataView`、`imu_data_from_msg`（`ImuView` 不變，原本的使用者不受影響）；來源新增 `imu_data` 訊號。

### 15.3 3D 軸標

- 以 2D 疊圖畫在機身中心（投影到畫面）：VTK 物件會被機身網格遮住，疊圖永遠看得到。紅 x 前、綠 y 左、藍 z 上，箭頭末端寫 x／y／z（不只靠顏色），旁註「IMU 軸 暫定」。
- 用跟機身同一個 roll／pitch 旋轉；yaw 不轉模型，只在數字裡。
- 兩個視窗都畫同一個 IMU 姿態；目標窗的機身不傾斜（目標只有關節角）——待操作員確認。
- IMU 過期或沒收到：**兩個視窗都不畫軸標**（不畫一個水平的假姿態），角落維持「IMU 無資料・機身回正」。
- 顏色 token `axis_x #D1453B`、`axis_y #0A8F6A`、`axis_z #1F57B5`（dataviz 驗證器 light 全 PASS，CVD 最差 8.1）。x 的紅刻意和急停紅 `#C0262D` 分開；軸標只在 3D 與 IMU 曲線出現。

### 15.4 「IMU」頁（左側導覽：姿勢｜總表｜診斷｜IMU｜進階｜日誌）

- 上：PROVISIONAL 軸向說明。三張卡：姿態（/imu/euler）、角速度（/imu/data）、線加速度（/imu/data）；每張卡標 topic 名、狀態晶片（正常・頻率・年齡／無資料・年齡）、三個值。
- 下：四張 10 秒曲線（`charts.StripChart`）：roll／pitch、yaw（範圍 ±180°，跨 ±180° 時斷線，不畫垂直跳線；與 roll／pitch 分開免得壓扁）、角速度 x／y／z、線加速度 x／y／z（z≈9.81 會壓扁 x／y，精確值看上方數字）。曲線以畫面 20 Hz 取樣；中斷不內插。
- MOCK：`sim_source` 的角速度＝模擬 roll／pitch／yaw 的變化率；加速度＝g·(−sinθ, sinφcosθ, cosφcosθ)；兩個 topic 可各自關掉（截圖「/imu/data 無資料」）。

### 15.5 實作結果（2026-10-02；**全部 mock／離線**，未碰 CAN、未啟動 driver、未用 ROS 節點）

照 §15.1–15.4 做完；與上文不同或補充的地方：

- **工具列空間：** 1280 寬時預覽狀態的工具列只剩約 8 px。停用原因若用固定寬度的標籤，會把視角鈕擠成「···」、右側面板被裁。做法：原因標籤設 `Ignored` 寬度、同時當工具列的彈性空間（順序：視角｜連動｜重置｜原因｜曲線｜目標姿勢｜預覽／即時）；可見文字縮短為「先按 Esc 釋放」／「等待 Enable 回覆」，完整原因（含關節名）在 tooltip，頂部晶片也有「出力中 X」。**出力中或等待 Enable 時「目標姿勢」選單隱藏**（它唯一可用的項目「全部目標＝實際」和重置一樣是預覽動作；也空出原因要用的寬度；已開著的選單一併關閉）。
- **連動與分段鈕：** 連動時「斜前方」等按鈕也同步標記目標窗的預設狀態；重新連動時若實際窗仍在預設視角，分段鈕重新亮起。
- **IMU 非有限值：** `/imu/euler`、`/imu/data` 任一欄是 NaN／inf 就整筆丟棄（當作沒收到 → 照常過期顯示「—」）。`imu_node` 由 int16 解碼不會產生 NaN，但這個 topic 任何 publisher 都能發。
- **yaw 曲線：** 固定 ±180°（`StripChart(y_range=…)`）；跨度 ≥100 的軸刻度用整數，避免「−180.00」被裁掉正負號。HI14 的 yaw 輸出範圍 `UNKNOWN`（int16×0.01 理論上到 ±327.67）：若實機是 0～360°，大於 180 的一半會被裁在圖外（數字卡片不受影響）——實機確認後再調。
- **mock 的 IMU 頻率：** IMU 頁的「頻率（估計）」在 mock 下只有約 8–16 Hz（模擬 driver 50 Hz）。原因：模擬 driver 與畫面共用 Qt 執行緒，IMU 頁四張曲線每 50 ms 重畫時，模擬的計時器被拖慢（offscreen 量測：IMU 頁約 12 次／秒，姿勢頁約 42 次／秒）。接 ROS 時收到時間在 ROS 執行緒上記錄，不受畫面影響；實際值 `UNVERIFIED`。
- **待操作員確認（不阻擋）：** §15.3「目標窗的機身不傾斜、只畫同一個 IMU 軸標」。

**測試（mock／離線）：** `tests/test_hmi_app.py` 新增 9 項——重置在即時（未出力）下不呼叫任何 send（enable／command／estop／poll 計數不變）、不寫日誌、不動 `goal`；有回授的關節目標＝實際（先讓實際偏離錨點 0.2 rad 再驗）、無馬達／無 slot／回授中斷的關節回 0°；出力中與 Enable 等待中停用（按鈕、原因文字、tooltip、直接呼叫也不改目標）；3D：轉動後分段鈕全不亮、重置後「斜前方」亮起且相機方向回到預設，「獨立」時兩窗都回去、連動設定不變；IMU 過期時九個值都是「—」、晶片「無資料」；NaN／inf 不被採用；yaw 跨 ±180° 插入斷點；IMU 過期時兩窗都不畫軸標。`tests/test_hmi_imu.py`（新檔）3 項：rad/s→°/s、經 `imu_node` 的 `angular_rate_dps_to_rad_s` 再轉回原值、加速度原樣；真的 `sensor_msgs/Imu` 類別（只在 sourced workspace 跑）。五個 mutation（拿掉忙碌檢查、目標一律設 0、拿掉 IMU 頁新鮮度判斷、拿掉 NaN 過濾、過期也畫軸標）都會讓對應測試失敗。

**截圖：** `docs/design/screens/p2_*.png` 全部重拍（24 張；新增 `p2_imu`、`p2_imu_data_missing`、`p2_imu_1280x720`、`p2_reset_before`、`p2_reset_after`、`p2_reset_disabled_held`、`p2_reset_disabled_held_1280x720`；舊的 17 張同名覆蓋，因為導覽列多了「IMU」、工具列多了「重置」）。強制深色比對：姿勢頁出力中、診斷、總表、進階、日誌、IMU、降級、對話框皆 `None`。截圖腳本在每張出力中截圖後先等 `/motor_status` 重新新鮮、必要時重新出力（`screens.ensure_held`）：`grab()` 會讓 Qt 阻塞超過 0.5 s，控制器照設計全部釋放，舊腳本因此曾拍到「預覽」狀態。


## 16. 姿勢頁精簡（2026-10-02，操作員回饋「有點單調跟雜亂」；**全部 mock／離線**）

操作員選擇：雜亂四項全改（說明文字、右側面板、頂列晶片、3D 標籤）；淺色維持、加強層次；先改姿勢頁（頂列每頁共用）。3D 質感、動畫、流程導引條討論過，**操作員決定不做**。送出路徑不變（`live.py` 未改）。

- **頂列：** 一切正常時連線／TX／急停／IMU 合成一顆「系統正常・來源」；任何異常（離線、TX policy 不在 RX_ONLY／FD_ONLY、急停已鎖、IMU 無資料、ROS 無法啟動）各自一顆，立即出現。模式晶片（預覽／即時／出力中 X）、釋放、軟體急停永遠可見。
- **3D 標籤：** 「原始座標，未標定」＋「暫定姿態 PROVISIONAL」合成一顆「原始座標未標定・暫定姿態」；無馬達／無 slot 的說明合成一行「N 個關節無馬達／無 slot」；有馬達關節的「無資料 N 秒」、「需重新對齊」、離線橫幅照舊明確顯示。IMU 軸標旁註縮成「暫定」。
- **右側面板：** 分區淡色塊（實際／目標、出力）；實際與目標數字放大；拉桿說明收進 ⓘ；原始值、命令回顯、回授收進「詳細」（可收合）；「送出目標」與硬度在 1280×720 不用捲動就看得到。
- **說明文字：** 長句收進 ⓘ；畫面上只留要立即處理的（「先按 Esc 釋放」、不能進即時的原因、被拒原因）。

**檢查（mock／離線，2026-10-02 15:3x）：** venv `python3` 295 passed、3 skipped；sourced＋`/usr/bin/python3` 307 passed（新增頂列規則、面板、3D 標籤測試）；offscreen 截圖強制深色比對 9 個場景皆 `None`；1280×720 預覽、出力中、離線截圖已讀回，無裁切、無「···」。

## 17. 拿掉「實際」3D 窗（2026-10-02 傍晚，操作員：「沒什麼用又佔版面」；**mock／離線**）

- 姿勢頁只剩一個 3D 窗（目標窗，可拖曳）；「連動／獨立」按鈕與程式一併刪除。實際角度看右側面板的「實際」與曲線。
- 原本只在實際窗的警示全部搬到目標窗：離線（整台淡化＋「離線：沒有 /motor_status…」）、有馬達關節的「無資料 N 秒」與淡化、「需重新對齊」、「原始座標未標定・暫定姿態」、「N 個關節無馬達／無 slot」、Roll／Pitch 角落晶片、IMU 軸標。
- 機身仍不隨 IMU 傾斜（目標＝關節角）；IMU 姿態只由軸標與角落數字表示。
- 淡化（無馬達／無 slot／無資料／需重新對齊／離線）在這個可拖的窗**只是外觀**：關節仍可拖（預覽；即時由 `LiveController` 與 driver 拒絕），選取色、角度與「被拒」標籤照常顯示（reviewer 第一輪抓到的回歸，已修並加測試）。第一階段筆記中「實際窗」的描述是歷史紀錄。
- 測試：相機／分段鈕、軸標、標籤測試改為單一窗；刪除「獨立」相關斷言（功能已移除）；新增：離線標示與資料過期淡化出現在目標窗。

## 18. 姿勢模式（2026-10-02；**只跑 MOCK**，全部 mock／離線）

**上游：** `docs/design/2026-10-02_pose_mode_decisions.md`（操作員決定，不再問）。**程式：** `can_control/hmi/pose.py`（控制器，無 Qt／ROS）、`can_control/hmi/poses.py`（姿勢檔）、`app.py`（面板、工具列、按鍵）、`sim_source.py`（MOCK 標定）。單顆即時模式（§3）行為不變；`live.py` 只加一個互斥掛鉤。

### 18.1 硬體閘門（寫死）

`pose.POSE_SOURCES = ("MOCK",)`。來源標籤不是 MOCK（ROS、ROS 無法啟動）時：工具列「姿勢」停用，右側面板顯示原因「姿勢模式只開放 MOCK：Gate C2『最後一個 MIT 之後 19 秒沒有 FD』還沒在實機解決」；控制器的每個進入與送出路徑都再檢查一次（不只靠按鈕）。要開放實機，要改這個常數並經審查，不是設定值。

### 18.2 誰參與（參與＝會 Enable、會送命令）

依序檢查，第一個不符合的寫在面板該列（「只預覽・原因」）：沒有 slot → 沒有馬達 → `enabled_in_config` 為否 → 安全限位未設定（`min_position`／`max_position`／`max_velocity`）→ 未標定（`calibrated` 且 `direction` ∈ {−1, +1}、`zero_offset` 有值）。沒有新鮮回授不是參與條件，是「按住確認」的閘門（原因照樣寫出）。參與名單在按住確認時凍結，之後狀態改變不會加入新關節。

- `/motor_status` 沒有標定欄位（`MotorView.calibrated` 永遠 False）→ ROS 下**沒有任何關節參與**（fail closed），等之後 driver／IDL 任務。
- MOCK：`sim_source.MOCK_CALIBRATION` 只給 FR_calf 一組**虛構**標定（`direction +1`、`zero_offset −0.40`，標 MOCK）；`enabled_in_config` 與限位仍由 `config/motors.json` 唯讀取得，所以 MOCK 下也只有 FR_calf 參與，跟現況一致。多顆同步只在無 Qt 的控制器測試（合成 `MotorView`）與一張標 MOCK 的截圖（截圖腳本專用的模擬設定）中出現。

**座標：** 姿勢、預覽、面板的角度都是 URDF 關節角 q（rad）。送出的 p＝`zero_offset + direction·q`，p 是 `/motor_status` 回報、`/motor/set_command` 接受的座標。今天所有 slot 的 `direction` 都是 null，driver 的座標＝原始 p，所以這個公式成立。**待之後 IDL 任務確認：** driver 一旦自己套用 direction／zero_offset（`MotorConfig.frame_active`），它回報與接受的就是關節角，GUI 再換算一次會錯；單顆模式夾原始限位也有同一個前提。

### 18.3 版面

- **模式切換：** 姿勢頁工具列的分段鈕從「預覽｜即時」改成「預覽｜即時｜姿勢」。§15.5 記的「約 8 px」是拿掉「實際」窗與「連動」（§17）之前量的；2026-10-02 重量 1280 寬：工具列 851 px、最小需要 762 px，剩 89 px，「姿勢」鈕約 60 px 放得下。三者互斥，選「預覽」＝結束目前模式（放力）。
- **存／載姿勢：** 放進既有的「目標姿勢」選單（不另占工具列寬度）：全部目標＝實際｜已存姿勢（每個一項，點了只載入預覽）｜存目前目標為姿勢…。單顆預覽與姿勢模式都能用；單顆出力中照舊隱藏。
- **右側面板：** 姿勢模式時整個換成姿勢面板（由上而下）：載入的姿勢名稱（或「未存的預覽」）＋狀態晶片；檔案警示；出力區（會 Enable 哪幾顆、按住 1 秒、送出姿勢、停用原因、夾限位標記；硬度「軟」固定）；12 列關節表（關節、參與／只預覽・原因、實際、目標）。動作放在表格上面：1280×720 不捲動也看得到按鈕與 12 列。
- **固定按鍵標示：** 姿勢模式期間，舞台上方一條深色橫幅「姿勢模式（MOCK）　Esc＝停住　F12＝放力（會倒）」＋「結束姿勢模式（放力）」按鈕；顏色與單顆的橙色「即時」橫幅不同。頂部「釋放　Esc」按鈕在姿勢模式改成「停住　Esc」（做的事＝Esc）。頂部模式晶片：姿勢模式／姿勢・出力 N 顆／姿勢・移動中／姿勢・已停住。

### 18.4 送出流程

1. 工具列「姿勢」→ 進入姿勢模式（不送任何東西）。參與關節的目標預覽＝目前實際（標定後的 q），其他關節的預覽不動。拒絕條件（原因寫出）：非 MOCK、單顆即時中、沒有新鮮 `/motor_status`、急停已鎖。
2. 在 3D 拖關節、用「目標姿勢」選單載入已存姿勢、或「重置」：**都只改預覽**（姿勢模式下拖移不送命令，跟單顆即時不同）。
3. 面板「按住 1 秒：讓 N 顆出力」（按鈕上方列出關節名）→ 對每個參與關節送 `/motor/enable true`。每顆 Enable 成功時**各自**立刻開始 20 Hz 保持，第一個命令＝那顆當下的 p，速度 0（不跳；不等其他顆，因為「已 Enable 但沒有命令」更糟）。
4. 全部出力後「送出姿勢」→ 同步限速：每顆 goal＝把目標 q 換成 p 後夾進 driver 原始限位（內縮 1e-6）；每顆速度上限 vᵢ＝min(15°/s, `max_velocity`ᵢ)；時間 T＝max(|goalᵢ − p_cmdᵢ| ／ vᵢ)；每 50 ms 所有關節前進同一個比例 0.05／T（以 tick 計，不以牆鐘：Qt 卡住時不會一步跳很大），同一個 tick 一起到達；送出的速度＝(goalᵢ − startᵢ)／T，到了為 0。Kp 2.9／Kd 1、τ_ff 0、`mode=POSITION`。移動中再按「送出姿勢」＝從目前 `p_cmd` 重新規劃。
5. 到達後繼續 20 Hz 保持在 goal。

### 18.5 停止

| 事件 | 動作 |
|---|---|
| Esc（停住） | 每顆 goal＝最後送出的 `p_cmd`，速度 0，**繼續** 20 Hz 保持；留在姿勢模式 |
| F12（放力） | 停止全部保持；`/motor/e_stop stop=true`；再對每顆已 Enable／保持中／等待中的關節送 Disable；回到預覽 |
| 換頁、關窗、「結束姿勢模式」、分段鈕「預覽」 | 停止全部保持＋每顆送 Disable，回到預覽 |
| `/motor_status` 超過 0.5 s 沒更新、任一參與關節回授中斷、任一保持被拒或 service 不可用、GUI 超過 1 s 沒重畫 | 同上（全部放力；這是懸空階段的做法，「斷線不倒」之後在 driver 做） |
| Enable 被拒、傳輸失敗或 2 s 沒回覆 | 全部放力＋Disable；被拒的那顆照單顆規則：driver 明確拒絕不送 Disable，只有傳輸失敗才送 |
| 放力之後才到的 Enable 成功回覆 | 立刻送 Disable（世代計數） |

### 18.6 姿勢檔（`config/poses/<名稱>.json`）

```json
{"format": "dexmart-pose/1", "name": "站立", "created": "2026-10-02T16:05:11+08:00",
 "urdf": {"path": "can_control/hmi/assets/cra373/cra373.urdf", "sha256": "…"},
 "source": "MOCK", "calibration": {"FR_calf_joint": {"direction": 1, "zero_offset": -0.4}},
 "joints_rad": {"FL_calf_joint": 0.0, "…": 0.0},
 "note": "PROVISIONAL：URDF 關節角（rad），URDF 是 CAD 模型、不是硬體真值；標定是存檔當下的來源值，未經 Gate 驗證。"}
```

- 存：名稱不可空白、不可含 `/`、`\`、開頭 `.`；同名檔已存在就拒絕（不覆寫）。12 個關節全部記錄（目前的預覽值）。`config/motors.json` 不碰。
- 載：非有限數值或格式不對 → 整個檔拒絕並顯示原因；不認得的關節名忽略並寫出；檔案缺的關節保留目前預覽；超出 URDF 範圍的值夾進範圍並寫出。**URDF sha256 不符：** 照樣載入預覽，但面板顯示「姿勢檔的 URDF 與目前不同」，而且「送出姿勢」停用到操作員自己改過目標（拖移、拉桿）或載入別的姿勢為止。
- 載入只改預覽，絕不送出；成功的載入不寫操作日誌（跟其他預覽動作一樣），載入失敗寫一筆「未送出」（GUI）並顯示原因。存檔寫一筆 `pose_saved`。

### 18.7 實作結果（2026-10-02；**全部 mock／離線**，沒有 CAN、沒有 driver、沒有 ROS 節點）

- **程式：** `can_control/hmi/pose.py`（`PoseController`、`why_not_member`、`POSE_SOURCES`）、`can_control/hmi/poses.py`（存／載／列出）、`app.py`（`PoseStrip`、`PosePanel`、`SavePoseDialog`、三段模式鈕、「目標姿勢」選單、Esc／F12 依模式分流）、`model.py`（`MotorView.direction`／`zero_offset`，ROS 一律 None）、`sim_source.py`（`MOCK_CALIBRATION`）、`screens.py`（姿勢場景；`CommissionedSim` 只給截圖用）。`live.py` 只加 `LiveController.exclusive` 掛鉤（`why_not_live`／`why_not` 先問它），`tests/test_hmi_live.py` 未改、照常通過。
- **單顆模式畫面不變：** MOCK 的 FR_calf 現在有標定，但單顆模式不用標定，所以面板的「原始座標，未標定」晶片改成只要有 slot 就顯示（以前因為 `calibrated` 永遠 False 也是一直顯示），tooltip 改寫成「單顆模式不套用 direction／zero_offset」。
- **工具列實測：** 1280 寬，三段鈕加「姿勢」後，預覽與姿勢模式都放得下、沒有「···」；單顆出力中「目標姿勢」照舊隱藏、原因文字照舊顯示（截圖 `p2_pose_held_1280x720`）。
- **儲存對話框：** 固定寬度的對話框不會依換行算高度（說明文字被裁掉，第一輪截圖），改成依寬度算出說明的最小高度。

**測試（mock／離線）：** `tests/test_hmi_pose.py`（無 Qt，24 項）：參與條件與順序、ROS 狀態沒有標定就不參與；預覽與載入不送；非參與關節永遠不送；第一個命令＝目前位置；同步斜坡（兩組目標，各自讓不同關節最慢）：同一個 tick 到達、每 tick 位移與速度不超過各自上限、時間＝最慢者；卡住的 tick 不會跳；夾限位；全部出力前不能送；Esc 凍結在 `p_cmd`（實際位置刻意落後）且繼續送；F12 先急停再逐顆 Disable；狀態過期、單顆回授中斷、保持被拒、Enable 被拒（被拒那顆不送 Disable）、傳輸失敗、逾時與晚到的成功回覆；與單顆互斥；ROS／NONE 來源一律拒絕（連繞過按鈕也一樣）；姿勢檔來回、URDF 不符標記、同名不覆寫、名稱規則、非有限值、未知／缺少／超範圍關節、壞檔。突變檢查：拿掉來源閘門、Esc 改凍結在實際位置、時間改成最後一顆、F12 不送 Disable、第一個命令改 0、拿掉狀態過期 —— 每個都讓測試失敗。`tests/test_hmi_pose_app.py`（offscreen，17 項）：三種尺寸工具列與面板不裁切、1280×720 按鈕與 12 列不捲動可見、停用原因可見、ROS 標籤來源按鈕停用且原因在畫面上、固定按鍵標示只在姿勢模式、Esc／頂部按鈕＝停住、F12、換頁／關窗／狀態過期放力、拖移／載入／重置不送、存檔來回與同名、URDF 不符擋送出直到操作員改目標、壞檔原因、互斥。
- **截圖：** `python3 -m can_control.hmi.screens OUT --log-dir DIR --only pose`（輸出到 OUT，姿勢檔寫在 `OUT/poses/`，不寫 `config/poses/`）；強制深色比對：姿勢移動中、選單、儲存對話框皆 `None`。兩輪看圖修正：1280 面板原本要捲動（拿掉面板標題、改由深色橫幅標模式、表格列距 0）、ROS 原因原本在面板最底被裁（移進「出力」區）、ROS 標籤截圖原本顯示離線（截圖腳本沒餵狀態）、送出鈕停用時沒有原因、URDF 不符的原因重複兩次、儲存對話框文字被裁。

### 18.8 未驗證／待決定

- 實機：全部 `UNVERIFIED`；閘門寫死，Gate C2 解決前不開放。
- 標定來源（driver 經 IDL 回報，或 GUI 讀檔）與 driver 座標是否已套用標定（§18.2）：待之後 driver／IDL 任務。
- 多顆同步的 MOCK 截圖用的是截圖專用的模擬設定（`screens.CommissionedSim`：複製 slot 6 的限位、虛構標定），不代表任何 slot 的真實值。
- 姿勢檔目前不記 driver 限位；載入時 URDF 範圍外的值夾住並寫出，driver 限位外的值在送出時夾住並標「＊」。

## 19. 校準頁（2026-10-04；**全部 mock／離線**）

**目的：** 週一台架：操作員用手把一條腿擺到站立姿勢（`stand_q_rad`，目前＝URDF 零位 0／0／0）、量每顆的方向、用手掃過全行程，GUI 只讀回授、存成報告，交給 `can_control/leg_candidate.py` 產生候選設定（操作員審過才手動複製；`config/motors.json` 不碰）。邏輯在 `can_control/hmi/calibrate.py`（已有測試，頁面不改它的行為）。

**任務與優先序：** 層級 1＝這頁不送命令、馬達出力時不要用手掃、資料是否新鮮、driver 是否已套用標定；層級 2＝三顆關節的目前 p、站立 p、方向（來源）、實測範圍；層級 3＝模擬提案、有效限位、旗標、存檔路徑與下一步指令。

**版面（左導覽「校準」，診斷與 IMU 之間）：** 上方一列＝腿（RR｜RL，分段鈕）＋狀態晶片（唯讀、記錄中、資料來源）；左卡＝五步說明＋中性提醒晶片（橙色只留給「馬達可能出力」提示列，DESIGN.md §3）；右卡＝動作（擷取站立姿勢、記錄行程開／關、清除行程、儲存）與結果／停用原因；下方卡＝每顆一列的表（含「量方向」）。整頁放在捲動區內（同診斷頁），1280×720 不裁切。

**狀態：**

| 狀態 | 判斷 | 畫面 |
|---|---|---|
| 沒有新鮮回授 | `/motor_status` 超過 0.5 s 沒更新（`fresh_status()`），或該關節 `MotorView.fresh` 為假 | 晶片 `stale`；目前 p 顯示「--」；擷取站立姿勢、量方向停用並寫出原因（不用快取的舊狀態） |
| driver 已套用標定 | 該腿任一關節 `frame_active` | caution 提示列「此關節 driver 已套用標定，位置不是原始 p，無法在這頁校準」；該列目前 p 顯示「--」 |
| 馬達可能出力 | GUI 自己在出力（單顆／姿勢），或 driver 回報該腿任一關節 `requested_enable` 或暫存命令 | 橙色提示「不要用手掃」；記錄行程暫停（不把命令造成的運動當成行程） |
| 提案檔不存在／讀取失敗／沒有這條腿 | 每次進入本頁重讀 | 提案、有效限位欄「--」＋一行說明（錯誤原文） |
| 已存檔 | 寫出 `.json`＋`.txt` | 顯示路徑與下一步指令（可選取，不執行） |

**安全：** 頁面不呼叫 `send_enable`／`send_command`／`send_estop`／`send_poll`，沒有快捷鍵；Esc／F12 照舊。換頁照舊釋放出力。離開本頁不清除校準資料；關窗不刪已存檔案。

**視覺：** 只用現有元件與 token（`card`、`Segmented`、`Chip`、caution 提示列、`theme.number_font`）；新增一個導覽圖示 `calib`（量角器，24 px 描邊，同其他圖示）。缺值顯示「--」（照規格；其他頁用「—」）。

### 19.1 實作結果（2026-10-04；**全部 mock／離線**，沒有 CAN、沒有 driver、沒有 ROS 節點）

- **程式：** `app.py`（`CalibPage`、`MainWindow.calib_*`／`_refresh_calib`、`NavRail.ITEMS` 加「校準」、`MainWindow(calib_proposal=…)` 可注入提案檔路徑、`calib_saved` 在回覆列顯示「已存檔」）、`theme.py`（圖示 `calib`）、`screens.py`（`--only calib`、`--calib-proposal`、截圖專用 `FramedSim`）。`calibrate.py` 由協調者另外改了：session 有 `backend`／`interface`（頁面在每次擷取與記錄時從最新的 `/motor_status` 原文填入；**來源換了就清掉先前的零位、方向與行程**）、重抓零位時抓不到的關節丟掉舊零點、`skipped_frame_active` 跟最新狀態、`category` 跟 backend。存檔 `.txt` 標頭同樣跟 backend（MOCK 或非 SOCKETCAN 寫「不是台架量測」）。
- **行為細節：** 換腿會關掉「記錄行程」（靜止的另一條腿會被記成零寬行程）；GUI 出力中或 driver 回報該腿 `requested_enable`／暫存命令時，記錄暫停並顯示橙色提示；存檔用 `open("x")`，不覆寫；MOCK／非 ROS 來源存的 JSON 會加 `gui_source` 並把 `category` 改成 simulated data，`.txt` 標「模擬資料，不是台架量測」。
- **測試：** `tests/test_hmi_calibrate_page.py`（offscreen，10 項）：導覽位置、擷取／量方向／記錄與表格內容、舊狀態不擷取且畫面寫出、`frame_active` 提示與不擷取、driver 回報 Enable 時暫停記錄、存檔兩個檔案＋日誌＋下一步指令、MOCK 存成 `backend: MOCK`、頁面不呼叫任何 `send_*`、提案檔不存在／壞檔／格式錯誤／缺腿、換腿保留資料並關記錄。
- **截圖（`docs/design/screens/cal_*.png`，MOCK）：** `python3 -m can_control.hmi.screens OUT --log-dir DIR --only calib --calib-proposal <提案檔>`；強制深色比對 `None`。兩輪看圖修正：旗標欄太窄換成三行（縮短表頭與旗標文字）、下一步指令擠高動作卡（移到表格下方全寬）、表格說明改成 (i) 提示、斷線時晶片仍寫「記錄行程中」（改「記錄中・等待新鮮回授」）、換腿後靜止的腿被記成行程（換腿關記錄）。
- **已知：** 1280×720 出現 driver Enable 提示列時，下一步指令要往下捲（整頁在捲動區內）。純 `SimSource` 不會設 `frame_active`，提示列只在截圖專用 `FramedSim` 與測試裡出現。

### 19.2 參考姿勢改成站立姿勢（2026-10-04 晚；mock／離線）

操作員要求週一「把腿用到站立，和模擬站立角度比對再修正」。`calibrate.py`：`zero_p` 改名 `ref_p`，每顆加 `ref_q`（那個姿勢的 URDF 關節角），`zero_offset ＝ ref_p − direction × ref_q`（要有方向）；`capture_zero` 改 `capture_reference(views, ref_q)`；schema 1→2（舊檔拒收）；旗標 `NO_ZERO`→`NO_REFERENCE`、`EFFECTIVE_LIMIT_EXCLUDES_ZERO`→`EFFECTIVE_LIMIT_EXCLUDES_REFERENCE`（有效限位要包住站立角度，不再是 0）。頁面：按鈕「擷取站立姿勢」，站立角度從提案檔 `stand_q_rad` 讀，步驟卡第 1 步動態顯示；提案檔沒有站立角度就拒絕擷取並寫原因。`leg_candidate.py` 用 `zero_offset` 屬性換算原始限位。站立角度目前＝0（見 `docs/design/2026-10-04_urdf_sim_limits.md` §6），所以和先前零位流程的數字相同，但程式支援任何站立角度。截圖 `docs/design/screens/cal_*.png` 已用新版重拍（mock，`--calib-proposal config/motors.urdf_limits_proposal.json`，深色比對 `None`）。 檢查與審查見 HANDOFF。
