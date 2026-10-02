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
