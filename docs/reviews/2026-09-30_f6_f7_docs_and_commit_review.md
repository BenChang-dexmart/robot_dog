# 2026-09-30 F6／F7：文件架構稽核與 commit 前總審

**性質：** 離線、唯讀審查加文件修改；沒有碰 CAN、沒有碰硬體、沒有改程式碼。所有檢查結果是 **mock／離線**。
**範圍：** F6＝`CLAUDE.md`（Harness 一節除外，由另一個 session 負責）、`CLAUDE_zh-TW.md`、`README.md`、`docs/PROJECT_MEMORY.md`、`docs/PROJECT_PLAN.md`、`docs/CONTEXT_INDEX.md`、上層 `Dexmart/CLAUDE.md`／`README.md`；F7＝目前未 commit 的 25 個修改檔與新檔（排除 `.claude/`、`scratch/`、`can_control/fence_stamp.py`）。
**模型：** Claude Fable 5.1（effort high）；F7 的程式碼比對由一個唯讀 subagent 執行。
**狀態：** 完成。F6 已套用；F7 見 §3–4。

## 1. 阻擋提交的問題（commit 前必須處理）

| # | 問題 | 證據 | 處理 |
|---|---|---|---|
| B1 | **具名阻塞項 `JOINT_LIMIT_SOURCE_UNRESOLVED` 被整批刪除、沒有被取代紀錄。** 未 commit 的 diff 把它從 `CLAUDE.md` MUST、`README.md`、`docs/HANDOFF.md`、`docs/PROJECT_MEMORY.md`（P-10 整列被覆寫成另一個陷阱）、`docs/archive/task_list.md` 與 **2026-09-24 硬體進度報告**（整段 §6、§9 矩陣列、§10 阻塞列）刪除；`docs/PROJECT_MEMORY.md` §5 沒有對應列；`docs/HANDOFF.md` §3 仍引用「progress §6」；`docs/evidence/2026-09-29_id6_bench_joint_limits.md` 仍寫「兩端是否為機構擋塊：UNKNOWN」。這違反 `CLAUDE.md`「結論失效不刪除、摘要不得讓具名阻擋項消失」 | `git grep JOINT_LIMIT_SOURCE_UNRESOLVED HEAD` 12 處 vs 工作樹 2 處；`git diff --numstat` 該 progress 檔＝0 新增／25 刪除 | **已做：** `git checkout HEAD -- docs/progress/2026-09-24_hardware_ros2_progress.md`（只有刪除、無新增，還原不損失任何內容）；`PROJECT_MEMORY.md` §5 新增「縮小，未消失」列；被覆寫的陷阱以 **P-12** 還原；`CLAUDE.md` 撰寫慣例加一句「具名阻擋項不刪除」。MUST 規則不再單獨列它（一般規則已涵蓋）。**若操作員當時是有意宣告此阻塞已解除，請告知，我改成在 §5 登記「已解除」而不是「縮小」；還原 progress 報告的決定不變** |
| B2 | **入口文件與權威計畫和現況矛盾。** `CLAUDE.md` MUST 寫「只有 Motor ID 6 實體確認、其餘 11 個未知」；`README.md` 寫「slot 1 暫登 ID 6、其餘 11 個未指派」「單一 SocketCAN owner」「測試已移除、144 通過」；`docs/PROJECT_PLAN.md`（權威）寫「本副本沒有測試可重跑」「只確認 ID 6」；`Dexmart/README.md` 同。實際：`config/motors.json` 登錄 9 顆、slot 6 有限位並啟用、`docs/motor_can_params.md` 有 9 顆讀值、`multibus_runtime.py` 多 bus、`tests/` 存在 | 上述檔案 vs `config/motors.json`、`docs/motor_can_params.md`、`tests/` | **已做：** 全部改為指標或現況（§2）。`docs/HANDOVER_GUIDE_zh-TW.md` 第 23／29／30／56 行仍寫「測試已移除」，是交付稿，未改，登記在 `CONTEXT_INDEX.md` §5 #4 |
| B3 | **`tests/` 與落地中的 harness 檔耦合。** `tests/conftest.py` 與 `tests/test_tx_policy_fence.py`（harness session 2026-09-30 15:59–16:00 新增）匯入 `can_control/fence_stamp.py`（未追蹤）；conftest 在全綠後寫 `~/.local/state/dexmart/fence_stamp.json`（repo 外），該 stamp 是 `scratch/guard_stage/can_guard.py` 草稿放行 socketcan motor launch 的前提，但 `.claude/hooks/can_guard.py` 目前還沒有這個檢查。若 `tests/` 進 commit 而 `fence_stamp.py` 不進 → conftest ImportError，0 個測試可收集 | `tests/conftest.py:13,36`；`tests/test_tx_policy_fence.py:14`；stamp 檔 mtime 16:27＝F7 跑測試的時間 | 操作員二選一：(a) `fence_stamp.py`＋`conftest.py`＋`test_tx_policy_fence.py` 隨 harness commit 先進；(b) `tests/` 整體等 harness commit 之後。落地時同步更新 `CLAUDE.md` Harness 表。`.claude/hooks` 的 1 個失敗測試屬同一工作線。登記 `CONTEXT_INDEX.md` §5 #12 |
| B4 | **`config/motors.json` 的 diff 不只 `mit_*`。** 相對 HEAD 有三項：9 槽新增 `mit_*`；槽 5 `motor_id` 5→null；**槽 6 新增限位 −1.02／0.29／1.0／3.0／20／2 並把 `enabled_in_config`／`mapping_confirmed` 改 true**（HEAD 全 null／false）。`docs/HANDOFF.md` §2.1 原本寫「只動 `mit_*` 三欄…未動」，描述的是其中一步 | `git diff -- config/motors.json` hunks（F7 §F） | HANDOFF §2.1 已加註；commit message 三項都列，槽 6 限位的來源 `docs/evidence/2026-09-29_id6_bench_joint_limits.md` 必須同一或更早的 commit |

| B5 | **槽 6 的限位／`enabled_in_config`／`mapping_confirmed: true` 寫入沒有核准紀錄，且與證據和文件矛盾。** `docs/HANDOFF.md` §2.1 只記錄 `mit_*` 三欄「操作員核准」；`docs/evidence/2026-09-29_id6_bench_joint_limits.md` §1 明寫「這些數字不得直接寫入 `min_position`／`max_position`…要寫入需先完成零點／限位確認與另行核准」；HEAD 的 HANDOFF 寫「`mapping_confirmed` 逐顆改 true 需實體驗證對應」，而 ID 6＝`FR_calf` 至今是口述、`UNVERIFIED`。`mapping_confirmed: true` 因此記錄了一個沒有發生的驗證 | `grep 核准` 於 HANDOFF／PROJECT_MEMORY／evidence 只命中 `mit_*` 那一句；`git diff -- config/motors.json` 槽 6 hunk | **未動 `motors.json`**（安全關鍵、操作員所有）。操作員回答：這次寫入是否你核准？`mapping_confirmed` 是否該改回 false 直到實體驗證？在回答前 `config/motors.json` 不進「先 commit」那桶 |

非阻擋但要知道：`docs/機器狗馬達數據/motor{2,3,6,8,9,10}.PELB` 與 `docs/evidence/2026-09-30_A_HMI_export_ID*.PELB` 逐 byte 相同（`cmp`），擇一進版控（建議只進 `docs/evidence/`）。

## 2. F6：文件稽核發現與處理

### 2.1 原則

沿用 `CLAUDE.md`「一個事實只有一個主人」：入口文件（`CLAUDE.md`、`README.md`、`Dexmart/*`）只放**規則、地圖、指標**；會變的事實（哪顆馬達在線、哪一槽已調試、測試通過數、阻塞狀態）只住在 `docs/HANDOFF.md`／`docs/progress/`／`docs/motor_can_params.md`。判斷標準：一句話如果一週後可能變成假的，就不該在入口文件裡。

### 2.2 `CLAUDE.md`（同步 `CLAUDE_zh-TW.md`；Harness 一節未動）

| 位置 | 之前 | 之後 | 理由 |
|---|---|---|---|
| MUST 第 1 條 | 「Motor ID 6 是唯一實體確認的馬達；其餘 11 個 ID 未知」 | 「只有槽內同時有 `mapping_confirmed`＋非 null 限位＋`enabled_in_config` 才視為已調試（今天只有槽 6）；每顆的現況看 HANDOFF §4 與 motor_can_params」 | 舊句已是假的；新句是不變式加指標 |
| 「Hardware status」整節 | 2026-09-24 快照四點 | 一段指標（progress §9／evidence、HANDOFF §3–4、motor_can_params、PROJECT_PLAN 常數） | 快照一週內過期，且與 progress／HANDOFF 重複 |
| 關鍵檔案表 `config/motors.json` 列 | 一整段現況（哪些 ID 已登錄、哪些欄位已填、來源） | 兩行：欄位語意在 `PROJECT_PLAN.md`「Motor configuration」、現況在 HANDOFF §4、提案不寫入 | 現況搬到 HANDOFF，語意搬到權威計畫 |
| 建置與執行：測試段 | 「171 passed on 2026-09-30」加測試清單 | 指令加涵蓋範圍；通過數與日期只記在 HANDOFF §3 | 通過數是易變事實 |
| 文件地圖 | 缺 `motor_can_params.md`、`reviews/`、`todolist.md`、`checklists/` | 補上，並標明 todolist／checklists 不是證據 | 這幾個檔案兩天內新增，沒有進地圖 |
| 撰寫慣例 | 舉例 `JOINT_LIMIT_SOURCE_UNRESOLVED` | 舉例兩個，並加「具名阻擋項不刪除；狀態改變時縮小並在 PROJECT_MEMORY §5 加列」 | 直接對應 B1 |

行數 191 → 196：長度沒有變短（測試段多了一個 code block），但**易變事實已清空**。目前最大的一段是 Harness（約 20 行），屬另一個 session。

### 2.3 `docs/PROJECT_PLAN.md`（權威計畫）

- 「Confirmed facts」表：馬達清點列改為指標；ID 6 列補 2026-09-29 行程量測與阻塞名稱；安全設定列改為「MIT 範圍已讀 9 顆並寫入、關節限位只有 slot 6」。
- 新增 **「Motor configuration (`config/motors.json`)」** 小節：12 槽命名、`motor_id`、`enabled_in_config`（唯一的閘）vs `mapping_confirmed`、原始座標的安全限位（速度模式也受位置限位）、`mit_*` 量化範圍（null＝拒絕）、`direction`／`zero_offset` 成對與 `q = direction*(p − zero_offset)`、`bus`、提案檔規則。這段原本散在 `CLAUDE.md` 表格與 `PROJECT_MEMORY.md` 決策列，沒有一個權威位置。
- 「測試已移除、無法重跑」→「原套件移除、`tests/` 2026-09-29 起重建、最新通過數在 HANDOFF §3」。
- 「12-motor commissioning status」首段改為現況（實體不足 12 顆、9 顆已讀參數、對應 `UNVERIFIED`、擴充接頭與 bus 分配 `UNKNOWN`）；程序段不變。

### 2.4 `README.md`

範圍列補多 bus、每顆量化範圍、關節座標、命令保持、離線測試與工具；「12 顆回報／只確認 ID 6／其餘未捏造」段改為「硬體狀態不在此維護」加四個指標；架構圖與說明改「每條 bus 一個 SocketCAN owner」；`motors.json` 段改為指標加四句摘要；Motor 6 段移除「144 通過、測試已移除」，補 2026-09-29 行程量測與阻塞現況；套件版面補 `derived_proposal.json`、`tests/`；「Current evidence」前三點改為現況並加「tests 為 mock／離線」一點。

### 2.5 `docs/PROJECT_MEMORY.md`

- §3 新增一列：本次入口文件整理的決策與理由。
- §4：P-9 移回 P-8 之後（原本排在最後）；新增 **P-12**（ID 9 塑膠外殼過轉裂開、金屬連桿彎曲的教訓，原 P-10 被覆寫的內容）。
- §5 新增 `JOINT_LIMIT_SOURCE_UNRESOLVED` 的「縮小，未消失」列（見 B1）。

### 2.6 `docs/CONTEXT_INDEX.md`

日期更新；分層表補 `motor_can_params.md`、`reviews/`、`todolist.md`／`checklists/`；§5 #4 補「tests 已重建、HANDOVER_GUIDE 仍舊」；新增 #11（progress §6 刪除與還原）、#12（`fence_stamp.py` 半落地）、#13（入口文件過期敘述已改、HANDOVER_GUIDE 未改）。

### 2.7 上層 `Dexmart/CLAUDE.md`、`Dexmart/README.md`

`README.md`「四足機器人現況」三點中兩點已是假的（只有 ID 6、144 通過測試已移除）→ 改為「現況以 HANDOFF 為準」加一句評價邊界；入口列補「情境索引」「目前狀態」連結。`CLAUDE.md` 加一條：「本層 README 的現況只是摘要，狀態改變時更新 HANDOFF，不要改這裡」。其餘未動（已夠短）。

### 2.8 稽核後判定不改的

- `docs/HANDOVER_GUIDE_zh-TW.md`：交付稿，過期敘述登記在 CONTEXT_INDEX，交付前由負責人一次更新。
- `docs/todolist.md`、`docs/checklists/`：準備文件，內容正確。
- `CLAUDE_zh-TW.md` 的存在方式：目前規則是「同一次變更內同步」，本次照做；是否改成「只留一段指標、不再全文翻譯」是操作員決定（見 §5）。

## 3. F7：程式碼與文件一致性（唯讀 subagent，16:35 快照；程式碼檔的 diff 在審查期間未變）

### 3.1 Launch／參數安全預設 — CONFIRMED 全部安全

`motor_node.py` `MotorDriverNode.__init__`：`backend="mock"`、`motor_can_interface=""`、`motor_can_interfaces=""`、`bus_fault_policy="isolate"`、`motor_tx_policy="RX_ONLY"`、`command_timeout_sec=0.35`；`imu_node.py`：`backend="mock"`、`imu_can_interface=""`。`MitMotorRuntime.__init__` 在 `tx_policy is None` 時取 `RX_ONLY`，非三個合法值即 raise。兩個介面參數同時設定 → `ValueError`，節點不啟動；socketcan 且皆空 → raise。`system.yaml` 拿掉三個鍵後預設由 `declare_parameter` 提供，仍是安全值；取捨：以前 YAML 會把 `RX_ONLY` 蓋在 launch 參數上（連 `motor_can_interface:=can0` 都被靜默忽略），現在 launch 參數真的生效——這是正確行為，但意味 `motor_tx_policy:=FD_ONLY` 不再被 YAML 擋回，防線回到 guard 與操作員。

### 3.2 `CLAUDE.md` 關鍵檔案表七項主張 — 全部 CONFIRMED

TX 圍籬（`_send_locked`：先 `_transmit_ready`，RX_ONLY raise，FD_ONLY 比對固定 8 bytes）；多 bus 廣播與 `isolate`／`all_stop`（含 RX 執行緒死亡回呼）；命令保持（20 Hz 常數其實在 `gui.py` `HOLD_RESEND_PERIOD_S = 0.05`，`command_hold.py` 只提供 `tick()`；釋放路徑三條、無自動恢復；driver 0.35 s 在 `motor_runtime` 排程器）；`mit_*` null 拒 Enable（`motor_manager.request_enable`）與拒命令（`panel_safety.validate_motor_command`，ROS 與 Direct Debug 共用；排程器再檢一次）；關節座標成對檢查、`joint_position`、限位用 raw；`node6_cli` 1–15 與 Node 6 限制；推算工具只寫 proposal（測試斷言 `motors.json` 未被寫）。

### 3.3 介面變更 vs 呼叫端

- 全部有預設值或呼叫端已更新；`NODE/REQUEST_ID/RESPONSE_ID` 常數移除後無殘留引用；`MotorConfig.from_dict` 用 `.get`，舊檔可載入。
- 🟡 **CONFIRMED，前兩輪 code review 未涵蓋，未修：** `can_control/m2_can_backend.py`（`decode_feedback` 呼叫處）未傳每顆 `limits`，以 `DEFAULT_LIMITS`（±12.5／±65／±18）解碼；ROS 路徑 `motor_runtime._decode_limits` 用每顆 `mit_limits`。對 ID 3／6／9（`mit_p_max` 3.2）Direct Debug 的位置尺度差 12.5/3.2 ≈ 3.9 倍，且 `validate_motor_command` 的 VELOCITY 分支在 Direct Debug 下會拿錯尺度的 `state.position_rad` 對 raw 限位比較。**無運動風險**（該 backend 的 TX 面只有 FD），但兩個 GUI 對同一顆的位置讀值不一致，commissioning 時會誤導。`mit_panel.py` 內沒有任何 `limits`／`load_preflight` 概念。修正需操作員核准。
- 🟢 不對稱（非 bug）：`node6_cli listen/decode --preflight` 只接受 Node 6 的 preflight 檔（`load_preflight(expected_node=6)`），`preflight` 卻接受 1–15。
- 🟢 疑似未用 import（AST 粗掃）：`motor_runtime.py` `MotorState`、`motor_node.py` `MITCodecError`／`MotorConfig`、`node6_cli.py` `InterfaceStatus, parse_interface_status`、`imu_node.py` `deque`。未動。

### 3.4 GUI 的 ROS 介面 — CONFIRMED 無變更

`gui.py` 的 diff 只新增 `create_timer(HOLD_RESEND_PERIOD_S, …)`；訂閱五個 topic、六個服務的名稱與型別和 `motor_node.py`／`imu_node.py` 一致；`_command_fields()` 的欄位集合與 `MotorCommand.idl` 一致；`ros2_ws/src/dexmart_msgs/` 無變更。其餘為 hold 邏輯、繁中翻譯表（+103 行）與樣式。

### 3.5 未追蹤程式檔

`multibus_runtime.py`、`command_hold.py`：有使用者、有文件。`joint_frame_derivation.py`、`stand_sequence.py`、`motors.derived_proposal.json`、`tests/`：`CLAUDE.md` 有、`PROJECT_PLAN.md` 沒有（前兩者是離線 CLI／規劃器，未接 runtime，HANDOFF 已註明）。`docs/checklists/can_bench_helpers.sh`：**沒有** `ip link set`／`cansend`／`modprobe`／`slcand`；唯一會送 frame 的是 `pf()` 呼叫 `node6_cli preflight`（唯讀 SDO，但確實 TX），且在 `can state != ERROR-ACTIVE` 時拒絕；其餘是 `ip -details -statistics link show`（唯讀）與 `sleep`。檔頭自述只用假 `ip`／`python3` 離線測過。

### 3.6 `config/motors.json`

見 §1 B4。`load_motor_configs('config/motors.json')` 離線載入成功、12 槽、槽 6 `frame_active=False`、所有 `bus=None`；`tests/test_per_motor_ranges.py` 覆蓋範圍換算、null 拒命令與舊檔相容。`docs/evidence/` 既有檔：`git diff --name-only -- docs/evidence/` 為空。

## 4. 建議的 commit 分批（排除 `.claude/`、`scratch/`、`can_control/fence_stamp.py`、`中研院機器狗/` 之外的一切）

**先解 B3**（`tests/` 與 `fence_stamp.py` 的耦合），再選一種切法：

**務實切法（diff 實際支持，每個中間 commit 都能跑測試；建議）：**
1. 證據＋登記表：`docs/evidence/2026-09-29_*`、`docs/evidence/2026-09-30_*`（全部是新檔）、`docs/motor_can_params.md`、`config/motors.development.example.json`。`config/motors.json` **等 B5 回答後**再進（commit message 列三項變更）。
2. 全部程式碼＋`tests/*.py`＋`tests/conftest.py`（B3 定案後）：`can_control/` 修改檔與新檔、`ros2_ws/src/dexmart_bringup/`、`config/motors.derived_proposal.json`。
3. 文件：`CLAUDE.md`、`CLAUDE_zh-TW.md`（**扣除 harness hunks**：`can_guard.py` 列、`test_can_guard_paths.py` 列、Known limits 新增三行——用 `git add -p`）、`README.md`、`docs/PROJECT_PLAN.md`、`docs/HANDOFF.md`、`docs/PROJECT_MEMORY.md`、`docs/CONTEXT_INDEX.md`、`docs/todolist.md`、`docs/checklists/`、`docs/archive/task_list.md`、`docs/reviews/2026-09-30_code_review.md`、本檔。

**五桶切法（依原要求；四個程式檔需 `git add -p`，中間 commit 不保證全綠）：** (1) 安全修正＋測試：`panel_safety.py` VELOCITY hunk、`motor_runtime.py` `_fail_bus_locked`／`on_bus_fault`／速率視窗、`motor_node.py` `RX ERROR` 診斷／`destroy_node` guard、`imu_node.py`、`imu_runtime.py`、`system.yaml`、`test_velocity_limits.py`、`test_runtime_rx_failure.py`、`test_runtime_rates.py`、`test_mit_codec.py`、`test_m2_fd_only.py`、`test_imu_runtime.py`。(2) 多 bus＋hold＋launch：`multibus_runtime.py`、`command_hold.py`、`motor_node.py` multibus hunks、`motor_runtime.py` `bus_healthy`、`motor_model.py` `bus`、`gui.py`、`system.launch.py`、`test_command_hold.py`、`test_multibus_runtime.py`。(3) 每顆 MIT 範圍＋preflight 任意節點＋設定＋證據：`motors.json`、example json、`motor_model.py` `mit_*`、`motor_manager.py`、`panel_safety.py` limits hunk、`motor_runtime.py` `_decode_limits`／`pack_control(limits=)`、`sdo_preflight.py`、`drive_ranges.py`、`node6_cli.py`、`docs/motor_can_params.md`、`test_per_motor_ranges.py`、`test_sdo_preflight_node.py`、全部新證據檔。(4) 關節座標＋推算＋斜坡：`joint_frame_derivation.py`、`stand_sequence.py`、`derived_proposal.json`、`motor_model.py` frame hunks、`motor_runtime.py` `_to_raw_command`／`joint_feedback`、`motor_node.py` 顯示轉換、`test_joint_frame*.py`、`test_stand_sequence.py`。(5) 文件（同上）。跨桶檔：`motor_runtime.py`（1/2/3/4）、`motor_node.py`（1/2/4）、`motor_model.py`（2/3/4）、`panel_safety.py`（1/3）、`gui.py`（2＋樣式）。

**不建議現在進：** `docs/機器狗馬達數據/*.PELB`（與 evidence 重複）；`tests/__pycache__/`（用 `git add tests/*.py tests/conftest.py`）。

**屬 harness session：** `.claude/hooks/can_guard.py`、`.claude/settings.json`、`.claude/hooks/test_can_guard_paths.py`、`.claude/skills/`、`can_control/fence_stamp.py`、`scratch/guard_stage/`、`docs/superpowers/plans/2026-09-28-project-harness-migration.md`、`CLAUDE.md`／zh-TW 的 harness hunks、`tests/conftest.py`＋`tests/test_tx_policy_fence.py`（耦合）。

## 5. 交給 harness session／操作員的提案（本次未做）

1. `CLAUDE.md` 關鍵檔案表仍占約 25 行，每個 session 都付這些 token。可評估把 `can_control/ros2/**`、`can_control/mit_panel.py` 等路徑相關的說明改成 `.claude/rules/` 依路徑載入；這屬 `.claude/`，由 harness session 決定。
2. `CLAUDE_zh-TW.md` 全文翻譯與英文版必然漂移（本次就要改 12 處）。選項：(a) 維持現狀；(b) 只留「規則」與「從這裡開始」兩節的翻譯，其餘寫「見英文版」；(c) 加一個離線檢查比對兩檔的 `## ` 標題數。操作員決定。
3. `.claude/hooks` 失敗的 `test_motion_policy_cannot_be_written_into_config`：`system.yaml` 已不含 `motor_tx_policy` 行，測試預期 deny、實得 ask；guard 仍 fail-closed。屬 harness session。
4. `can_control/fence_stamp.py` 與 `scratch/guard_stage/`：落地前不進 commit；落地時同步更新 `CLAUDE.md` Harness 表與 `CONTEXT_INDEX.md` §5 #12。

## 6. 本次實際跑過的檢查（全部 mock／離線）

- `git grep JOINT_LIMIT_SOURCE_UNRESOLVED HEAD` vs 工作樹 grep：12 處 → 2 處（修改前）。
- `git diff --numstat -- docs/progress/2026-09-24_hardware_ros2_progress.md`：0 新增／25 刪除 → 已還原。
- 修改後 grep 過期敘述（`只有 ID 6|only.*ID 6|144|Slot 1|no project tests|single SocketCAN owner|其餘 11|known ID 6 only`）於本次負責的檔案：0 個殘留（命中的都是刻意保留的歷史敘述或指標）。
- `git status --short docs/evidence | grep -v '^??'`：無既有證據檔被修改。
- `CLAUDE.md` 與 `CLAUDE_zh-TW.md` 的 `## ` 標題數皆為 11。
- `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests -q` → **195 passed in 2.87s**（2026-09-30 16:27，F7 subagent；mock／離線）。副作用：寫了 `~/.local/state/dexmart/fence_stamp.json`（見 B3）。
- `load_motor_configs('config/motors.json')` 離線載入成功（F7 subagent）。
- `cmp` `docs/機器狗馬達數據/motor*.PELB` vs `docs/evidence/2026-09-30_A_HMI_export_ID*.PELB`：6 檔相同（F7 subagent）。
- 沒有執行任何 CAN 指令、`ros2 launch`、`colcon build`。`.claude/hooks` 測試未重跑（屬 harness session）。

## 附錄：Fable 任務列表（F1–F7，2026-09-30 提出）

F1 TX 圍籬與停機路徑對抗式審查｜F2 ID 9 過轉事故根因與防線｜F3 原廠規格與編解碼逐條比對｜F4 `can_guard` 繞過審查（harness session）｜F5 Gate C 前置條件與設計審查（等 F1–F3）｜F6 文件架構稽核（本檔）｜F7 commit 前總審（本檔）。共同限制：離線唯讀、不碰 CAN、發現分 `CONFIRMED`／`PLAUSIBLE`／`UNVERIFIED`、未知值維持 `UNKNOWN`、產出寫 `docs/reviews/`。
