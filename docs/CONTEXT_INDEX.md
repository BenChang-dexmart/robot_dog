# 情境索引（Context Index）

**用途：** 新對話、上下文壓縮或中斷後，用這份索引決定「這個問題該讀哪份文件、該信到什麼程度」。它只做路由與衝突登記，不重複維護任何硬體事實；事實以各主文件為準。

**最後整理：2026-10-04 深夜**（補 2026-10-01 起的檔案與 git 狀態；前次 2026-09-30；2026-09-28 首版）。**2026-10-03 起 `robot_dog/` 自己是 git 根與 GitHub repo**（§5 #1、#8、#12 寫的「git 根在上層」「未 commit」已過時，列保留）。2026-10-01 起新增、本索引其餘各節未逐一登記的：`docs/checklists/`（台架檢查表與腳本，**週一用 `2026-10-05_monday_rr_rl_bench.md`**）、`docs/design/`（HMI 設計筆記、決定、截圖）、`docs/acceptance/`、`docs/reviews/`、`docs/機器狗馬達數據/`（原廠匯出，與 evidence 內 PELB 重複）、`tests/test_fence_stamp_session.py`；檔案角色見 `docs/REPO_MAP.md`。文件之間有衝突時，本檔只登記差異（見第 5 節），不替任何一方下結論。

## 1. 新對話實際會拿到什麼

| 來源 | 何時載入 | 依據 |
|---|---|---|
| 使用者層 `~/.claude-personal/CLAUDE.md` | 每次 | 2026-09-28 session 啟動內容（觀察） |
| 自動記憶索引 `~/.claude-personal/projects/-home-ben-chang-dexmart-local----Dexmart/memory/MEMORY.md` | 每次；僅為機器本地的輔助索引 | 同上（觀察）；不在 repo 內 |
| 專案 `CLAUDE.md`（英文） | **從 `robot_dog/` 啟動時**。從 `Dexmart/` 啟動時，2026-09-28 那個 session 的啟動內容**沒有**它（觀察）；`Dexmart/CLAUDE.md` 只是指標 | `CLAUDE.md` 與 `Dexmart/CLAUDE.md` |
| 專案 `.claude/settings.json`（hooks、allow/deny） | 依 `CLAUDE.md`：只在從 `robot_dog/` 啟動時載入；本次 session 未從該目錄啟動，**未實測** | `CLAUDE.md`「Harness」一節 |
| `docs/` 底下所有文件 | **不會自動載入**，需要時才讀 | — |

`CLAUDE_zh-TW.md` 只是給人讀的翻譯，不會被載入。

## 2. 文件分層

| 層 | 文件 | 用途 | 權威範圍 |
|---|---|---|---|
| A 有效規範 | `CLAUDE.md`（+ `CLAUDE_zh-TW.md`） | 專案目的、安全規則、閱讀順序、記憶維護規則 | Claude 的行為規則 |
| A 有效規範 | `docs/PROJECT_PLAN.md` | 架構、ROS contract、硬體 gates、commissioning 前置條件 | 架構與 gates 的**權威** |
| A 有效規範 | `docs/HARNESS.md`、`docs/REPO_MAP.md` | 自 `CLAUDE.md` 移出（2026-10-01）：harness／hooks／skills／guard 規則細節；程式碼與文件清冊、測試涵蓋範圍（英文） | 各自負責的細節；安全規則本身仍以 `CLAUDE.md` 為準 |
| A 有效規範 | `DESIGN.md` | 操作員 GUI 的設計系統摘要（色彩角色、字級、元件、狀態詞彙、安全相關互動、新增畫面流程）；做畫面前先讀 | 摘要；數值以 `can_control/hmi/theme.py` 為準，理由以 `docs/design/` 為準 |
| B 實作 | `can_control/`、`ros2_ws/src/`、`config/`、`ros2_ws/src/dexmart_bringup/config/system.yaml` | 實際程式與預設值 | 「實作狀態」以程式碼為準，不以文件敘述為準 |
| C 驗證證據 | `docs/progress/2026-09-24_hardware_ros2_progress.md` | 日期化硬體結果、§9 Verified/Unverified 矩陣、已知問題、阻塞 | 硬體結果的**範圍與條件** |
| C 驗證證據 | `docs/evidence/`（索引：`docs/evidence/README.md`） | 原始 capture、參數匯出、截圖；**只能新增** | 原始紀錄 |
| C 證據整理 | `docs/motor_can_params.md` | 每顆馬達經 CAN（ID 10 為 A_HMI）讀到的驅動器參數登記表 | 只整理，不取代 `docs/evidence/` 的 JSONL |
| C 離線記錄 | `docs/M2_CAN_BACKEND.md` | M2 SocketCAN backend 離線實作記錄 | 僅離線；不代表實機通過 |
| C 離線記錄 | `docs/reviews/` | 日期化的程式碼與文件審查報告 | 離線；不代表硬體 |
| D 交付 | `README.md`、`docs/HANDOVER_GUIDE_zh-TW.md`、`docs/README.md` | 對外摘要、交付前待辦、文件導覽 | 交付準備稿，非驗收文件 |
| E 歷史 | `docs/archive/`（索引：`docs/archive/README.md`） | 已被取代的研究、checklist、backlog | 只供追溯，不是操作程序或當前狀態 |
| E 計畫（未必已實作） | `docs/superpowers/plans/` | 實作計畫草案 | **計畫不代表已實作** |
| F 工作狀態 | `docs/HANDOFF.md` | 目前目標、阻塞、下一步、驗收條件、本次 session 檢查 | 交接狀態（易變，先確認日期） |
| F 提案（離線） | `docs/design/2026-10-04_urdf_sim_limits.md`、`config/motors.urdf_limits_proposal.json`、`docs/checklists/2026-10-05_monday_rr_rl_bench.md` | RR／RL 腿的 URDF 模擬限位提案（取代做法 A「以台架實測為準」，兩者取交集）與週一台架步驟 | `PROVISIONAL`，mock／離線，未寫入 `config/motors.json`；準備文件，不是證據。對應的程式：校準頁 `can_control/hmi/calibrate.py`、候選設定工具 `can_control/leg_candidate.py`（`--enable` 逐關節點名；只寫 `config/motors.<LEG>_candidate.json`）、`can_control/urdf_limits.py` |
| F 工作狀態 | `docs/todolist.md`、`docs/checklists/` | 操作員待辦與台架準備清單 | 準備文件，不是證據 |
| F 長期記憶 | `docs/PROJECT_MEMORY.md` | 穩定偏好、決策與理由、陷阱、被取代的結論 | 決策脈絡；不放硬體數值 |
| 原廠資料 | `Robot dog tech file/` | 原廠 PDF（CANopen v8、OMX MIT Mode v7、PJI106、HI14）；再散布權利待確認 | 協定與規格 |

## 3. 問題 → 依據

| 問題 | 先看 | 再查 |
|---|---|---|
| 專案能做什麼、不能做什麼（安全） | `CLAUDE.md` | 全域 `CLAUDE.md`（機器本地） |
| 架構、ROS topic／service contract、gates | `docs/PROJECT_PLAN.md` | 對照程式碼 |
| 某功能「現在有沒有實作」 | 程式碼（`can_control/`、`ros2_ws/src/`） | `docs/PROJECT_PLAN.md` 僅說明設計意圖 |
| 某項硬體「有沒有驗證」 | progress §9 矩陣 | `docs/evidence/README.md` 的「不可推論事項」；核對測試條件（日期、介面、位元率、馬達是否接上） |
| 目前阻塞 | `CLAUDE.md` MUST 段 + progress §10–11 | `docs/HANDOFF.md` |
| 現在在做什麼、下一步 | `docs/HANDOFF.md` | 若為「待確認」，問操作員；不要從最新計畫檔推定 |
| 為什麼當初這樣決定 | `docs/PROJECT_MEMORY.md` | `git log`、`docs/archive/` |
| 某原始讀值／參數 | `docs/evidence/` 的 JSONL | 原廠 PDF；不要用 `106.PELB` 取代實機讀回 |
| 每顆馬達經 CAN 讀到的正式參數（含 `07-23/24/25`） | `docs/motor_can_params.md`（僅 CAN 側；2026-09-30 起為正式資料） | 上一列的證據 JSONL |
| 交付前還缺什麼 | `docs/HANDOVER_GUIDE_zh-TW.md` | 第 5 節衝突登記 |
| Dexmart CAN 協定細節 | `Robot dog tech file/` PDF | 機器本地的 `dexmart-can` skill（含機密內容，不在 repo 內；換機器不保證存在） |

## 4. 狀態詞彙

沿用既有詞彙，不在此重新定義：`VERIFIED`、`OBSERVED`、`UNVERIFIED`、`UNKNOWN`、`TBD`、`UNRESOLVED`、`BLOCKED`、`NOT_STARTED`、`IMPLEMENTED_OFFLINE`（見 progress §9 與 `docs/README.md`「狀態解讀」）。

每個結論要能歸入三類之一並註明：**硬體驗證**、**人工 bench 觀察（ROS 2 以外）**、**mock／離線**。歷史通過不代表目前重跑過。

## 5. 已知文件衝突與缺口（2026-09-28 起登記；#11–13 為 2026-09-30）

| # | 位置 | 差異 | 處理 |
|---|---|---|---|
| 1 | `docs/HANDOVER_GUIDE_zh-TW.md`「正式交付前待補 1」 | 寫「本資料夾沒有 Git 歷史」；實際 git 根在上層 `Dexmart/`，有 3 個 commit（`git log`，2026-09-27～28），remote 為 `origin`（GitHub） | 未改動交付稿；交付前由負責人更新 |
| 2 | `docs/evidence/README.md` | 把 `latest_m2_mock_gui.png`、`latest_m2_mock_gui_zh.png` 列在 evidence 底下；實際檔案在 `docs/screenshots/`，`docs/evidence/` 內沒有 | evidence 只能新增、不可改；在此登記。兩張皆為 MOCK GUI 截圖，非硬體證據 |
| 3 | progress §9「HI14 TPDO decode — VERIFIED：Existing decoder/tests」 | 引用的專案測試已於 2026-09-25 移除；HI14 Gate A 的 12.16 s 原始 frame log 不在 repo（progress §3、§13） | 視為歷史／操作員回報加截圖；不可稱為目前可重跑的驗證 |
| 4 | 多份文件寫「沒有專案測試可重跑」 | 存在 `.claude/hooks/test_can_guard.py` 與 `.claude/skills/can-trace-analysis/tests/`；**2026-09-30 補：** 專案測試 `tests/` 已於 2026-09-29 起重建（離線），但 `docs/HANDOVER_GUIDE_zh-TW.md`（第 23、29、30、56 行）仍寫「測試程式已移除、無法重跑」 | harness／分析工具測試不是專案測試套件；`CLAUDE.md`、`README.md`、`PROJECT_PLAN.md` 已於 2026-09-30 改正，HANDOVER_GUIDE 是交付稿，交付前由負責人更新 |
| 6 | 「最新 colcon build 成功」（progress §1、§2） | build log 已於 2026-09-25 移除；目前副本未重建 | 不得引用為目前建置狀態 |
| 7 | `docs/superpowers/plans/2026-09-28-project-harness-migration.md` | 計畫要新增 `.claude/hooks/vendor/`、`.claude/guard_rules.toml`；目前樹中兩者都不存在，25 個 checkbox 皆未勾選；`CLAUDE.md` Harness 一節描述的是目前的 regex 版 `can_guard.py`（與程式碼相符） | 計畫尚未執行；是否為進行中任務見 `docs/HANDOFF.md`（待確認） |
| 8 | `.claude/settings.json`（`git status` 顯示 modified） | 未 commit 的修改新增 `extraKnownMarketplaces`／`enabledPlugins`（`ros2-engineering-skills` v1.6.0）；`CLAUDE.md` Harness 表未提及；plugin 內容本次未檢查 | 遷移計畫 Task 0 由操作員決定是否 commit |
| 10 | `docs/evidence/2026-09-30_A_HMI_export_ID{2,3,6,8,9}.PELB`、`2026-09-30_A_HMI_param_comparison.md`（新增）；`docs/機器狗馬達數據/motor*.PELB` 為原檔 | `docs/evidence/README.md` 不可改、未列入這批新檔；原檔資料夾在 `docs/evidence/` 之外。五顆匯出的 SHA-256 與原檔一致；比對結論見該 `.md`（A_HMI 讀值，非 CAN 側讀取） | 在此登記；當時 ID 1、4、7、10 沒有匯出。**補：** ID 10 匯出已另存為 `docs/evidence/2026-09-30_A_HMI_export_ID10.PELB`（該 `.md` 未涵蓋）；ID 1、4、7 已由 CAN 讀到（`docs/motor_can_params.md`） |
| 9 | `SHA256SUMS.txt` | 只涵蓋整理快照當時的檔案；本次新增的 `docs/CONTEXT_INDEX.md`、`docs/HANDOFF.md`、`docs/PROJECT_MEMORY.md` 未列入，`CLAUDE.md` 系列本來就不在清單內 | 正式交付前依 HANDOVER 指示重新產生 |
| 11 | `docs/progress/2026-09-24_hardware_ros2_progress.md` | 2026-09-29／30 的未 commit 變更刪除了整段 §6（`JOINT_LIMIT_SOURCE_UNRESOLVED` 調查）與 §9／§10 的對應列，沒有被取代紀錄；`docs/HANDOFF.md` §3 仍引用「progress §6」 | 2026-09-30 晚以 `git checkout HEAD -- <該檔>` 還原（該 diff 只有刪除、沒有新增）；狀態的實際變化登記在 `docs/PROJECT_MEMORY.md` §5 |
| 12 | `can_control/fence_stamp.py`（未追蹤）、`tests/conftest.py`、`tests/test_tx_policy_fence.py`（16:00 新增）、`scratch/guard_stage/` | `tests/conftest.py` 在全綠後寫 `~/.local/state/dexmart/fence_stamp.json`（repo 外）；`.claude/hooks/can_guard.py` **目前**還沒有檢查這個 stamp，只有 `scratch/guard_stage/can_guard.py` 草稿有。`CLAUDE.md` Harness 表未描述 | 另一個 session 的 harness 工作，落地中；`tests/` 與 `fence_stamp.py` 耦合，commit 要同批或 harness 先進；落地時同步更新 `CLAUDE.md` Harness 表與本列 |
| 13 | `README.md`、`docs/PROJECT_PLAN.md`、`Dexmart/README.md`、`CLAUDE.md`（至 2026-09-30 下午） | 仍寫「只確認 ID 6、其餘 11 個未知」「slot 1 暫登 ID 6」「測試已移除無法重跑」「單一 SocketCAN owner」，與 `docs/motor_can_params.md`、`config/motors.json`、`multibus_runtime.py` 矛盾 | 2026-09-30 晚已改為指標或現況；`docs/HANDOVER_GUIDE_zh-TW.md` 未改（見 #4） |
| 14 | `docs/evidence/2026-10-01_ros_gate_c2_120256_logs/launch.log` | 資料夾名是 12:02:56 那次 Gate C，但 `launch.log` 的內容是 **13:26 那次**啟動（第一行的 log 目錄 `2026-10-01-13-26-23-…`，時間戳 1790832386＝13:26:26，`can0` ERROR-PASSIVE → TX interlocked）；12:03 那次的 driver 輸出沒有保存（`~/.ros/log/2026-10-01-12-03-16-…/` 只有 launcher 的 `launch.log`）。所以 12:10 那次「19 秒沉默」時 bus 是否 `unhealthy` **無法從現有 log 判斷，`UNKNOWN`** | 2026-10-05 凌晨台架前乾跑時發現；證據檔不改。今天的檢查表 §3 每顆開新資料夾並 `tee -a`，不會再發生 |
| 15 | `docs/design/2026-10-01_hmi_design_note.md`（§8、Q14）、`docs/design/ui_inputs.md`、`docs/design/2026-10-02_pose_mode_decisions.md`、`docs/design/2026-10-05_hmi_multi_live_and_sweep_calib.md` | 寫「Esc＝釋放（送 Disable，承重的腿會掉）」、姿勢模式「Esc＝停住保持」、「放這顆」。2026-10-14 操作員決定改成：停止（Esc、「這顆回零點」、離開即時／姿勢、換頁）＝出力中的關節以 10°/s 回 URDF 0 rad 後保持；放掉力矩改成「按住 1 秒：放掉力矩」；F12 不變 | 設計筆記是當時的紀錄，不改。現行規格以 `docs/PROJECT_PLAN.md`「Command hold」停止段為準，被取代紀錄在 `docs/PROJECT_MEMORY.md` 被取代的結論表（2026-10-14 列） |
