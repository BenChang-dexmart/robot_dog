# 驗收清單（草稿）

**狀態：草稿，2026-10-02 建立，待操作員逐項確認或修改。** 確認前，驗收師（`.claude/agents/acceptance.md`）照這份判定，但每份結論都要註明「清單仍是草稿」。
**來源：** `docs/HANDOFF.md` §1 交付目標、`docs/PROJECT_PLAN.md`（Defaults and safety boundary、Hardware gates）、`docs/design/ui_inputs.md` 初步驗收標準、`docs/progress/2026-09-24_hardware_ros2_progress.md` §9–10。
本清單不發明門檻：來源沒有寫的數值寫 `TBD（操作員定）`。正式驗收文件格式由操作員方另有負責人（HANDOFF §1）；本清單是內部把關用。

## 0. 判定規則

- **判定只有四種：** 通過／不通過／有條件通過（寫明條件）／無法判定（缺證據或標準仍是 TBD）。
- **證據類別分三種，不混用：** 實機（`docs/evidence/` 或 `docs/progress/` 有原始紀錄，含測試條件）／手動觀察（操作員在 ROS 2 之外看到的）／mock・離線。要求「實機」的項目，mock・離線結果一律不算通過。
- **新鮮度：** 證據要晚於它所驗證的最後一次改動。過去的 pass 不等於這次重測；換了程式、設定或接線就要重驗。
- **不採信轉述：** 「我跑過了」「reviewer 說可以」都不算證據。要有指令、環境、輸出或檔案路徑。必要時驗收師自己重跑離線檢查。
- **命名 blocker**（例如 `JOINT_LIMIT_SOURCE_UNRESOLVED`）只能「已解決（附證據）」或「操作員書面接受」，不能在報告裡省略。

## A. 任務收尾把關（每個任務完成時）

| # | 標準 | 要的證據 |
|---|---|---|
| A1 | 使用者原始要求的每一條都有對應結果，或明說沒做與原因 | 原始要求逐條對照 |
| A2 | 測試實際跑過，指令與環境都寫明（venv `python3`／sourced＋`/usr/bin/python3`），數字在最後一次程式改動之後產生 | 測試輸出；改動時間與測試時間的先後 |
| A3 | 宣稱的產出物（截圖、報告、檔案）存在，且時間晚於最後一次相關程式改動；截圖有讀回 | 檔案路徑與時間戳 |
| A4 | 程式改動經過 `reviewer`，結論涵蓋最後版本：審查之後沒有再改，或改後有再審 | 審查結論與時間順序 |
| A5 | `docs/HANDOFF.md` 記錄做了什麼、檢查數字（含環境）、未驗證項目、下一步；命名 blocker 沒被刪 | HANDOFF 對應段落 |
| A6 | 只改了任務允許的路徑 | `git status`／`git diff --stat` 對照限制 |
| A7 | mock・離線結果沒有寫成實機；`UNKNOWN`／`UNVERIFIED` 沒被摘要掉 | 文件用詞 |
| A8 | 動到安全相關檔案（TX path、`live.py`、guard、`config/motors.json`）時，有 fence 測試與審查 | fence 測試輸出、審查 |
| A9 | commit／push 狀態符合指示（未要求就沒 commit、沒 push） | `git log`、`git status` |

## B. 交付驗收（10 月中交接，HANDOFF §1；範圍經操作員 2026-10-02 確認）

**範圍（操作員 2026-10-02）：** 對象是 10 月中的交接（不是舊提案的 M1）。12 顆馬達的軟體支援＋HI14；IPC 跑 ROS 2；操作員在筆電跑 GUI，經 SSH 隧道送控制命令；ROS 2 driver 跑真 CAN 的實機驗收。**這次的馬達實機驗收只驗 6 號**（slot 6 `FR_calf`）；其他在手馬達（ID 1–4、7–10）等擴充接頭到貨後再驗，RL_calf（ID 9）要修好並重量零點才列入。**不在範圍：** LiDAR、深度相機（D435f）、Radar。

| # | 項目 | 標準 | 證據類別 | 證據位置 |
|---|---|---|---|---|
| B1 | 12 槽軟體支援 | 12 個 slot 可設定；未設定的 slot 一律拒絕命令；離線測試通過 | mock・離線即可 | `config/motors.json`、`tests/` |
| B2 | IPC 上的 ROS 2 | 在 IPC（不是這台台架機）build 與 launch 成功 | 實機（IPC） | `TBD`（IPC 型號與環境 `UNKNOWN`） |
| B3 | 匯流排與介面 | 6 號所在的馬達 bus 與 IMU bus：介面名稱、bitrate 都確認。前後兩條 bus 的完整拓樸等其他馬達驗收時再做 | 實機 | `docs/evidence/` 新檔 |
| B4a | 6 號 Gate A | 以 `RX_ONLY` 啟動 driver，零 TX、E-stop 通過，fence stamp 有效 | 實機 | `docs/evidence/*gate_a*` |
| B4b | 6 號 Gate B | `FD_ONLY` 下 Discover 找到 ID 6；candump 顯示所有 TX 都是 FD；`/joint_states` 與台架上手動移動的方向一致 | 實機 | `docs/evidence/*gate_b*` |
| B4c | 6 號 commissioning | 對應（`mapping_confirmed`）、方向、零點、安全限位都經 Gate 驗證，不只是寫進檔案 | 實機 | `docs/evidence/`、`config/motors.json`、HANDOFF §4 |
| B4d | 6 號 Gate C | 由操作員以 `MOTION` 執行；candump 只有 FC／MIT／FD、只對 ID 6、沒有 FE 也沒有錯誤幀；Esc／關窗後有 FD | 實機（操作員執行） | `docs/evidence/*gate_c*` |
| B5 | HI14 經 ROS driver | `imu_backend:=socketcan`、500 kbps，`/imu/euler`、`/imu/data` 有資料；軸向與正負號已驗證（目前 PROVISIONAL）；yaw 範圍確認 | 實機 | `docs/evidence/` 新檔 |
| B6 | GUI 初步驗收 | 在 3D 目標窗拖 FR，6 號（FR_calf）跟著轉；同時錄 candump（含錯誤幀）、操作日誌、截圖（`ui_inputs.md` 初步驗收標準） | 實機（操作員執行） | `docs/evidence/*hmi*` |
| B7 | GUI 在筆電經 SSH | 筆電上的 GUI 經 SSH 隧道連 IPC 的 ROS 2，看得到狀態、能送控制命令。延遲：操作員 2026-10-02 表示還沒研究過，**這次只要量測並記錄**（GUI 診斷頁的 service 往返延遲、`/motor_status` 間隔），門檻之後再定；GUI 的 0.5 s 狀態逾時是否夠用要一起回報 | 實機（筆電＋IPC） | `docs/evidence/` 新檔 |
| B8 | 只送控制命令 | GUI 與 driver 不寫驅動器參數／EEPROM、不送 Set Zero；candump 沒有 SDO download、沒有 FE | 實機 candump＋程式檢查 | candump、`can_control/` |
| B9 | 安全邊界 | 預設值是 `backend=mock`、`motor_tx_policy=RX_ONLY`、介面空白；`FD_ONLY` 只放行 FD；軟體 E-stop 與 Esc 都會送出 Disable／FD（candump 看得到） | 離線測試＋實機 candump | fence 測試、`docs/evidence/` |
| B11 | 命名 blocker | 每個都是「已解決（附證據）」或「操作員書面接受」：`JOINT_LIMIT_SOURCE_UNRESOLVED`、`SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK`、Gate C2 放開後 19 秒沒有 FD（根因 `UNKNOWN`），以及 progress §10、HANDOFF §4 列出的其他 blocker | 依項目 | progress §10、HANDOFF §4 |
| B12 | 交付文件 | `docs/HANDOVER_GUIDE_zh-TW.md` 更新、`SHA256SUMS.txt` 重產、正式驗收文件格式 `TBD（操作員方負責人）` | 文件 | 負責人：非軟體負責人，待指定 |

（原 B10「多馬達同時運作」併入 D4。）

## D. 中研院（黃博團隊）交付項目（操作員 2026-10-02 選定）

工作區找不到中研院正式的驗收文件；以下項目是操作員從舊提案（`tech file/機器狗/中狗/04_專案文件/CRA373_Proposal.md` 的 M1）裡選定、列入 10 月中交接的。舊提案的「12 軸 CAN 通訊驗證」由 §B 涵蓋；感測器整合不納入。

| # | 項目 | 標準 | 證據類別 | 狀態／待定 |
|---|---|---|---|---|
| D1 | URDF 交付黃博團隊 | 交付最新版 URDF（含 meshes）；有交付紀錄（哪一版、何時、交給誰） | 文件＋交付紀錄 | 操作員 2026-10-02：交最新版，由操作員確認是哪一版；目前的做法這樣就行 |
| D2 | 通訊介面定義 | **採用完整的 ROS 2 架構**（操作員 2026-10-02）。一份給黃博團隊的介面文件：ROS topic／service 名稱、訊息型別、單位、頻率、座標系（含 IMU 軸向）、joint 順序；內容要跟程式一致（目前的 contract 在 `docs/PROJECT_PLAN.md`） | 文件＋程式比對 | 介面文件尚未撰寫。**撰寫負責人：非軟體負責人（操作員 2026-10-02：只負責軟體，報告不歸他），待指定**；軟體端負責讓程式與介面一致 |
| D4 | GUI 控制 12 顆馬達擺姿勢 | 現階段目標是**姿勢**；**動作行為是之後的階段**，不在這次範圍（操作員 2026-10-02）。操作員用 GUI 對 12 個關節下姿勢命令，馬達跟著到位。軟體要支援 12 顆；實機這次只驗 6 號（B6），其餘關節用 mock 驗證，等馬達 commissioning 完成後再上實機 | mock・離線（12 顆）＋實機（6 號） | 方向已定（`docs/design/2026-10-02_pose_mode_decisions.md`），細節還沒設計。**未實作：** 目前 GUI 一次只讓一顆出力（設計筆記 §3）；多顆同時出力要改 GUI，而且依安全規則，每顆都要先完成 B4 commissioning 才能一起致能 |

（D5 馬達建模參數：操作員 2026-10-02 表示這次不處理，之後統一調整，移出這次交付。）

## C. 待操作員確認

1. 本清單的項目與標準是否正確、有沒有缺漏。
2. D4 姿勢模式：方向已定（見 `docs/design/2026-10-02_pose_mode_decisions.md`），待解決其中的相依（標定資料來源、Esc 停住保持的安全評估、狀態中斷時的行為）。
3. B7 延遲門檻：量測完再定。
