# 當前工作與交接（Handoff）

**最後更新：2026-10-04 深夜（§6「現況」條：全部已 commit、未 push；guard 四輪、文件稽核）；前次 2026-10-04（§6「週一前清單處理」「複審與修正」條）；前次 2026-10-02 14:20（§2.10 最後一條：「重置」與 IMU 完成、審查「可以合併」、截圖重拍；§6）；前次 2026-10-01 20:25（§2.10 GUI 第二階段：五輪審查、driver FC 失敗補 FD、測試步驟；§5 第 9 項；§6）；更早 2026-10-01 傍晚（§2.9 GUI 第一階段與 `/doctor`、§4 腿的裝法與 q 定義）**　|　**這份是易變狀態**：使用前先核對日期與 `git status`。硬體事實不在此維護，請看 `docs/PROJECT_PLAN.md`、`docs/progress/2026-09-24_hardware_ros2_progress.md`、`docs/motor_can_params.md`。路由見 `docs/CONTEXT_INDEX.md`。本檔只保留目前狀態；舊 session 的過程紀錄已精簡，被取代的結論在 `docs/PROJECT_MEMORY.md` §5。

## 1. 目前目標

**交付（操作員 2026-09-30）：** 12 顆馬達的軟體支援＋HI14 IMU；IPC 上跑 ROS 2；操作員在**筆電**上跑 GUI，經 **SSH 隧道**連 ROS 2 送控制命令（只有控制命令，不寫驅動器參數／EEPROM）；要 **ROS 2 driver 跑真 CAN 的實機驗收**；**10 月中**。實體只有 9 顆（ID 5、11、12 沒有馬達），軟體支援 12 顆、實機驗收現有顆數；RL_calf（ID 9）修復並重量零點後才列入。前後各一條獨立 CAN 匯流排（每個擴充接頭 6 顆）加 IMU 一條，IPC 需 3 個 CAN 通道；擴充接頭是否已到、前後 bus 上實際是哪幾個 ID：`UNKNOWN`。法務、驗收文件格式、聯絡信箱由操作員方另有負責人。

**目前進度（2026-10-04 深夜）：** 週一 2026-10-05 台架日的軟體與檢查表已備齊（`docs/checklists/2026-10-05_monday_rr_rl_bench.md`）：RR 腿 ID 1/2/3 校準→候選檔→逐顆 `MOTION`（操作員執行），再 19 秒問題重現，再 RL 腿 7/8/9。以下舊的「目前進度」保留：9 顆馬達的驅動器重點參數已完成（§2.1）；2026-09-30 晚完成 ROS 2 層缺口審查與修補（§2.6）；`bus` 分配仍待操作員（§5）。

## 2. 目前狀態（2026-10-01 午後已 commit 到分支 `bench-2026-10-01`，見 §6；以下各節寫於 commit 之前，仍寫「未 commit」處以 §6 為準）

### 2.1 馬達重點參數（2026-09-30 下午；類別＝硬體、真實 CAN；操作員在自己的終端機執行 `node6_cli preflight`）

整理在 `docs/motor_can_params.md`，證據在 `docs/evidence/2026-09-30_preflight_id*.jsonl`（ID 10 為 `2026-09-30_A_HMI_export_ID10.PELB`）。

- CAN 已讀 ID 1、2、3、4、6、7、8、9；**ID 10 的 CAN 接不上，操作員指定改用 A_HMI 匯出**（登記表整欄標示 A_HMI；韌體字串與匯出時刻 `UNKNOWN`；A_HMI 與 CAN 對 5 顆的 14 項 70/70 相同，離線比對）。操作員決定：CAN 只讀重點參數（識別字串加 14 項），不擴充 `preflight`；09-23／09-24／09-29 只是測試量測，不列入。
- `07-23/24/25`：ID 3、6、9＝32/0/600（±3.2 rad／±65.0 rad/s／±60.0 Nm）；ID 1、2、4、7、8、10＝0/0/0（預設 ±12.5 rad／±65.0 rad/s／±18.0 Nm）。**已寫入 `config/motors.json`（操作員核准）：** 只動 `mit_*` 三欄，`enabled_in_config`／安全限位／`direction`／`zero_offset` 未動，仍只有槽 6 可 Enable；`load_motor_configs` 正常、範圍與來源讀值換算 0 差異、當時 171 個離線測試通過。**注意（2026-09-30 晚 F7 核對）：** 「未動」只描述這一步；整個待 commit 的 `motors.json` diff 相對 HEAD 有三項變更——9 槽新增 `mit_*`、槽 5 `motor_id` 5→null、**槽 6 新增限位（−1.02／0.29／1.0／3.0／20／2）並把 `enabled_in_config`／`mapping_confirmed` 改為 true**（HEAD 全為 null／false；來源 `docs/evidence/2026-09-29_id6_bench_joint_limits.md`，僅當次上電有效）。**這第三項原本沒有核准紀錄（報告 B5）；操作員 2026-09-30 深夜核准全部保留**（限位、`enabled_in_config`、`mapping_confirmed: true`）。核准寫入不等於 Gate 驗證：限位只來自 09-29 當次上電的手動行程內縮，ID 6＝`FR_calf` 仍是口述對應；依 `CLAUDE.md` MUST，槽 6 在 `docs/PROJECT_PLAN.md` 的 Gate 驗證前不算 commissioned。`motors.json` 已可 commit（仍只在操作員要求時）；commit message 要三項都列並註明核准日期。
- CAN 已讀八顆分四組（登記表 §4）：ID 1、2、4、7、8 除 Node ID 外完全相同；ID 3 的韌體字串為 `…Test` 且 `01-31`／`03-05`／`05-30` 不同；ID 6 的 `01-12`＝4；ID 9 的 `03-05`＝500。差異原因與對行為的影響 `UNKNOWN`。
- ID 1 首次讀取曾遇 can0 錯誤而逾時，重設介面後重試成功；原因 `UNKNOWN`，未重現。教訓：讀取前先確認匯流排上有哪些馬達。`preflight` 不會擋 ERROR-PASSIVE／BUS-OFF，台架輔助指令 `docs/checklists/can_bench_helpers.sh`（`idle`／`pf`／`pfs`）補上這層：正常路徑已在真機跑過，停止分支只以假的 `ip`／`python3` 離線測過。
- 未做：`bus` 欄位（等擴充接頭分配確認）；ID 10 的 CAN 側讀取。

### 2.2 已實作（mock／離線；**未在真實 CAN 驗證**）

- 保持位置（`can_control/ros2/command_hold.py`、GUI「Hold Command (20 Hz)」；driver 的 0.35 秒命令逾時不動）、多 bus（`multibus_runtime.py`、節點參數 `motor_can_interfaces`、`bus_fault_policy`）、關節座標換算（`q = direction*(p − zero_offset)`，兩者成對；`config/motors.json` 沒有任何槽設定，所以行為與未套用時相同）、每顆 MIT 範圍（`mit_p_max`／`mit_v_max`／`mit_t_max`，null 時拒絕 Enable 與指令）、`preflight` 接受任意確認的 Node 1–15。決策與理由見 `docs/PROJECT_MEMORY.md` §3。
- `config/motors.derived_proposal.json`（`python3 -m can_control.joint_frame_derivation`）是**提案，非驗證值**：ID 6 direction −1（手動量測）、零點 −1.0039 rad（`DERIVED_UNVERIFIED`）；ID 3 direction +1（口述）；ID 9 因事故不可用；「站起來」被 16 項條件擋住（`standing_blockers`）。離線斜坡規劃器 `can_control/stand_sequence.py` 未接 GUI。
- code review 兩輪已修（`VELOCITY` 模式缺位置限位、RX 執行緒失敗後未 disable 等；見 `docs/reviews/2026-09-30_code_review.md`）；`gui.py` 不審（操作員說會重做）、`mit_panel.py` 只審 TX 路徑。
- GUI（`gui.py`）2026-09-29 只改視覺層（按鈕啟用條件、確認對話框、ROS service 呼叫不變）；已知小瑕疵未修：「馬達 CAN」卡片在 `/motor_status` 與 `/diagnostics` 兩種格式間交替、多 bus 下只顯示彙總；slot 11／12 狀態文字被截斷。未在真實 `ros2 launch` 下開啟 GUI 檢查。

### 2.3 權限與安全層（2026-09-29）

- 專案 `.claude/hooks/can_guard.py` 修補（檔案路徑依 payload `cwd` 解析並跟隨 symlink；含 `>` 的指令不再視為唯讀）、新增 `test_can_guard_paths.py`；全域 guard 在 `~/claude-harness`（機器本地，另一個 git repo，也有未 commit 變更）。系統層（操作員執行）：安裝 `socat`、AppArmor 停用內建 `bwrap-userns-restrict` 並改裝官方 `bwrap` profile。還原：`sudo rm /etc/apparmor.d/bwrap /etc/apparmor.d/disable/bwrap-userns-restrict && sudo apparmor_parser -r /etc/apparmor.d/bwrap-userns-restrict && sudo systemctl reload apparmor`（還原後沙箱無法啟動，需同時把 `sandbox.failIfUnavailable` 改為 false；教訓見 P-8）。
- 沙箱內看不到 `can0`（隔離網路介面），Claude 唯讀檢查 CAN 介面要在沙箱外執行；沙箱內 `docs/evidence/` 唯讀。

### 2.4 文件整理與 commit 前總審（2026-09-30 晚；F6／F7，Fable 5.1；離線、唯讀、未改程式碼）

報告：`docs/reviews/2026-09-30_f6_f7_docs_and_commit_review.md`。要點：

- **還原** `docs/progress/2026-09-24_hardware_ros2_progress.md` 到 HEAD：未 commit 的變更曾刪除整段 §6（`JOINT_LIMIT_SOURCE_UNRESOLVED`）而無被取代紀錄（該 diff 0 新增／25 刪除）。狀態變化登記在 `PROJECT_MEMORY.md` §5（縮小，未消失）；被覆寫的陷阱以 P-12 還原。**若操作員當時是有意宣告解除，請告知，改登記為「已解除」。**
- `CLAUDE.md`／`CLAUDE_zh-TW.md`（Harness 一節未動）、`README.md`、`PROJECT_PLAN.md`（新增「Motor configuration」小節）、`CONTEXT_INDEX.md`、上層 `Dexmart/CLAUDE.md`／`README.md`：過期敘述（只確認 ID 6、slot 1 暫登、測試已移除、單一 SocketCAN owner）改為指標或現況；入口文件不再放易變事實。
- F7 新發現（CONFIRMED，前兩輪 code review 未涵蓋，**未修**）：`can_control/m2_can_backend.py` 的 `decode_feedback` 未傳每顆 `limits`，Direct Debug 對 ID 3／6／9（`mit_p_max` 3.2）顯示的位置尺度差約 3.9 倍，且 VELOCITY 驗證會拿這個錯尺度的位置比對 raw 限位；無運動風險（該 backend 只能送 FD），但兩個 GUI 對同一顆的位置讀值不一致。修正需操作員核准（`mit_panel.py` 目前完全沒有 limits 概念）。**操作員 2026-09-30 深夜核准修正**，處理結果見 §2.8。
- commit 分批與阻擋見報告 §1、§4；`tests/conftest.py` 依賴 `can_control/fence_stamp.py`，`tests/` 與 harness 工作要一起或先後進。
- **操作員 2026-09-30 深夜回答：** (1) `JOINT_LIMIT_SOURCE_UNRESOLVED` 維持「縮小，未解除」（不是宣告解除）；(2) 槽 6 的限位、`enabled_in_config`、`mapping_confirmed: true` 全部保留，操作員核准（§2.1）。

### 2.5 Harness 改版（2026-09-30 晚；已部署；mock／離線驗證）

- **政策（操作員）：** 只有可能讓馬達運轉或出力的訊號限操作員；其餘 Claude 不必詢問。決策與理由見 `docs/PROJECT_MEMORY.md` §3 同日列；`CLAUDE.md` 安全規則、Harness 一節與 `docs/PROJECT_PLAN.md` 的 Gate 已同步。
- **專案：** `.claude/hooks/can_guard.py` 改寫（`cansend`／`canplayer` 逐 frame 白名單、介面只限 CAN、DEXMART 匯流排鎖、socketcan launch 需 fence stamp、harness 自我保護）、`session_context.py`、`.claude/settings.json`（deny 只留一律不允許的工具）、`Dexmart/.claude/settings.local.json` 清理；舊版備份在 `scratch/guard_stage/backup/`。新增 `can_control/fence_stamp.py`、`tests/test_tx_policy_fence.py`、`tests/conftest.py`。
- **全域：** `~/claude-harness-v2`（`hook.py` 在任何目錄執行專案 guard、`session.py`、狀態列、`CLAUDE.md`、`install.py`）16:46 裝進 `~/.claude`；設定備份 `~/.claude/backups/settings.json.claude-harness-v2-20260930T164621`，`python3 ~/claude-harness-v2/install.py --uninstall` 可還原。Semgrep plugin 在 16:37 前已從 `enabledPlugins` 移除（非本 session 所為），安裝時再明確設為 false。
- **部署經過：** auto 模式分類器第一次以 `[Self-Modification]` 拒絕 Claude 部署；操作員明確要求後重試通過（`docs/PROJECT_MEMORY.md` P-13）。
- **已知限制：** guard 掃描腳本內容時，說明文字裡出現 `motor_tx_policy` 加 `MOTION` 也會被當成設定而擋下（例如直接執行 guard 原始碼）；hook 本身不受影響。

### 2.6 ROS 2 層缺口審查與修補（2026-09-30 晚；Fable 5.1；mock／離線，未碰 CAN）

報告：`docs/reviews/2026-09-30_ros2_gap_review.md`。操作員在本 session 決定：八項缺漏全部補、Enable 採 A1、`/motor/set_mapping` 維持「指派即 `mapping_confirmed=true`」。

- **Enable 後回授保鮮（A1；硬體 `UNVERIFIED`）：** `enable_motor` 改為鎖內原子接手（先驗新鮮度、再自行停掉 FD-only 安全輪詢、再送 FC；discovery 進行中仍拒絕）。排程器對「已 Enable、無命令」的馬達：回授年齡 > 0.1 秒時以 ≤ `enable_keepalive_hz`（`system.yaml` 5.0；0 關閉；只在 MOTION）重送 FC；回授超過 0.35 秒則 disable 並盡力送 FD。0.35 秒與新鮮度檢查未放寬。這改變了「已 Enable 閒置時什麼都不送」的舊不變量；驅動器對重送 FC 的反應原廠文件未載明，**需 Gate C 在有支撐的腿上實測**（§5 第 2 項）。圍籬測試 `tests/test_enable_keepalive.py`。
- **排程器逐槽隔離：** 一槽驗證失敗不再中斷整輪；`RuntimeMetrics.scheduler_faults` 計數並進 `/diagnostics`；TX 執行緒的任何例外都計數、不再靜默死亡。`tests/test_scheduler_isolation.py`。
- **參數啟動後唯讀：** 兩個節點的參數讀取後以 `set_descriptor(read_only=True)` 鎖定，`ros2 param set` 會被拒絕（之前回報成功但無效，runtime 改 `motor_tx_policy` 為 RX_ONLY 也不會停 TX）。launch／yaml 覆寫仍生效。
- **IMU RX 執行緒死亡改為黏性：** `_rx_failed` 不會被介面輪詢清掉；`/diagnostics` 為 ERROR 並要求重啟節點（之前 0.5 秒後被清空、永遠 WARN）。
- 其他：`/diagnostics` 的 `interface_operstate` 不再重複；`_publish_state` 只呼叫一次 `metrics()`；`/joint_states` 沒有新鮮關節時不再發空訊息；launch 四個參數補 description（驗證器 0 警告）；`setup.cfg` 加 `[tool:pytest]`（根目錄裸跑 `pytest` 不再因 `ros2_ws/src/can_control` symlink 迴圈卡死，P-19）。
- **新增 ROS 層 mock 測試** `tests/test_ros_nodes_mock.py`：行程內起兩個節點、暫存設定檔（不依賴 `config/motors.json`）、服務往返、E-stop、唯讀參數、診斷 key、IMU 黏性失敗。只在 sourced workspace 加 `/usr/bin/python3` 下執行，否則整檔 skip（P-18）。
- 未改：`config/motors.json`、`docs/evidence/`、`.claude/`、IDL、`gui.py`。檢查結果見 §3；fence stamp 已因 TX 路徑檔案變更而在全綠後重寫。

### 2.7 Gate A 後續處理（2026-09-30 17:50–18:05；Fable 5.1；程式與文件離線，另加兩次 30 秒唯讀旁聽）

回應 `docs/evidence/2026-09-30_ros_gate_a_rx_only_can0.md` 給審查 session 的三點：

- **WARN 雜訊：** `motor_node` 的匯流排健康訊息改為「只在變化時記一行」（`_note_bus_health`）；訊息以 `bus_healthy` 判斷，不再用 `transmit_ready`，所以 RX_ONLY 下健康的 bus 記一行 INFO、ERROR-ACTIVE↔PASSIVE 轉換各一行 WARN／INFO，等於免費得到狀態時間軸。`tests/test_ros_nodes_mock.py`。
- **`bus_error_count` 不一致：** 根因是 `interface_status.parse_interface_status` 沒讀 iproute2 放計數器的 `linkinfo.info_xstats`，永遠回 None。已改讀，並新增 `error_passive_count`／`bus_off_count`／`restarts` 進 `/diagnostics`。fixture 是 17:5x 抓的真實 `can0` JSON（`tests/fixtures/`），`tests/test_interface_status.py`。gs_usb 不支援 BERR-REPORTING 也沒有 berr-counter（`ctrlmode_supported` 只有 LOOPBACK、LISTEN-ONLY、CC-LEN8-DLC），所以 `bus_error_count` 永遠 0、REC／TEC 讀不到。
- **domain 隔離：** run1 撞到的兩個 mock launch 是本 session 抓架構圖時留下的殘留程序（預設 domain），17:45 已清掉。規則寫進 `docs/PROJECT_PLAN.md` Gate 一節與 P-20。
- **ERROR-PASSIVE（縮小，原因仍 `UNKNOWN`）：** 期間本機零 TX，控制器只可能因接收錯誤計數（REC）進入 passive，也就是線上有東西產生位元錯誤（不同鮑率的節點、雜訊、接線／終端），一顆安靜的 1 Mbps 馬達或空匯流排都做不到。17:3x 的 RX +1（508→509）與轉換同時發生，推論是核心送上來的狀態變化錯誤幀被計數（推論，未證實；當時 candump 未啟動）。今日 17:52 與 17:53 各旁聽 30 秒（含錯誤幀遮罩）：0 幀、計數不變、仍 ERROR-PASSIVE，只能說「現在匯流排安靜」。要分辨 RX／TX 端只能在轉換當下抓到錯誤幀，執行腳本已把 `candump -L 'can0,0:0,#FFFFFFFF'` 排在 launch 之前。
- **E-stop 未測、CLI daemon 問題：** `docs/checklists/ros_gate_a.sh` 加 `ros_gate_a_probe.py`（行程內 rclpy，不用 `ros2 topic hz`／`service type`），探測含 E-stop stop→reset 並比對 RX_ONLY 回覆文字與 TX 計數。腳本先驗 fence stamp、確認沒有 driver 在跑、記錄前後 `ip -details -statistics`、用另一 session 已證實可用的 `timeout -s INT … &`／`wait` 模式，結束後清殘留 PID。
- **Gate A 剩餘目標的判斷：** repo 裡馬達說話的每一筆都是回覆（FD ping、SDO 請求），唯一主動流量是 09-23 的 boot-up 洪流。若閒置驅動器不主動回授，RX_ONLY 重跑只會再得到靜默；`/joint_states` 對台架讀值的核對移到 Gate B 的安全輪詢。RX_ONLY 重跑仍有價值：driver 起來後再給馬達上電，boot-up 幀（`0x700+ID`，資料 `00`）會零 TX 證明哪些 ID 在線；同時驗 E-stop 與 WARN 去重。
- 操作員回答（18:0x）：17:35–17:42 有無馬達上電「不確定」（該證據檔維持 UNKNOWN）；同意重跑並在途中上電。18:02 重跑結果見 §3 與 `docs/evidence/2026-09-30_ros_gate_a_rx_only_rerun_1802.md`：ID 6 boot-up 零 TX 證明在線，之後 60 秒靜默（閒置不主動回授），E-stop 通過，WARN 去重生效，ERROR-PASSIVE 縮小為 REC 飽和 255／TEC 0。

### 2.8 今晚離線工作（2026-09-30 深夜；Opus／Sonnet 實作、Fable 審查；mock／離線，未碰真實 CAN）

操作員核准的清單：Gate B 腳本＋vcan0 乾跑、`m2_can_backend` 位置尺度修正、IMU drain timer 降 CPU、mock 讓 9 顆有回授；文件類（GUI 需求骨架、HANDOVER_GUIDE、SHA256SUMS）先不做。三項程式修正各經一輪 Fable 審查，結論皆「可以合併」；只有 README 一句過時敘述（🟡）已修。

- **Gate B 執行腳本（新）：** `docs/checklists/ros_gate_b.sh noload [秒數≥poll+40] [domain=78] [介面=can0] [poll秒=10]` 加 `ros_gate_b_probe.py`，仿 Gate A：必須帶 `noload`（FD 會放力矩）→ fence stamp → 重設 can0／can1 並要求 `UP ERROR-ACTIVE 1000000 listen_only=False` → candump（含錯誤幀）→ `FD_ONLY` 啟動 → Discover、5 Hz 安全輪詢、停輪詢後看回授年齡、E-stop → 逐幀檢查「本機送出的每一幀都是 FD、且數量等於核心 TX 計數、且大於 0」。Fable 審查提出四個 🟡（零 TX 不得 PASS、秒數與輪詢時間不符、證據資料夾覆寫、乾跑像證據），已修。**乾跑（vcan0＋只放在 scratchpad 的假 `ip`，因 driver 不接受 vcan 的 TX 互鎖）：** 60 秒、455 個 FD 幀、0 個非 FD、核心 TX 455＝一致，`PASS`；這只證明工具鏈與判定邏輯，**vcan 上沒有馬達回覆，`/joint_states`、REC 遞減、真實匯流排行為全部未驗證，屬 Gate B 本身**。
- **`m2_can_backend` 位置尺度（F7，操作員核准）：** `SocketCANWorker.set_feedback_limits`；Connect 前與「指派偵測到的馬達」後重建 motor_id→`MITLimits` 對照表，規則與 ROS 端 `_decode_limits` 相同（槽位範圍為 null 或 ID 不在任何槽用 `DEFAULT_LIMITS`）。TX 面沒動（仍 FD-only）。**修正 F7 措辭：** 審查指出 Direct Debug 的 VELOCITY 驗證在 SOCKETCAN 模式根本不會被呼叫，所以這次改的是「顯示尺度與 ROS 端一致」，不是「驗證行為變了」。已知小事：指派後舊狀態的位置仍是舊尺度直到下一個回授幀（未修，可選）。`tests/test_m2_feedback_limits.py`。
- **IMU drain（mock／離線量測）：** mock 模式不再有 drain timer（`_mock_tick` 入列後直接處理）；socketcan 模式 2 ms→10 ms。IMU 節點 CPU（CPU 秒／牆鐘秒，25 秒、機器負載 1–5）：mock 0.87→約 0.41；socketcan 閒置匯流排 0.78→約 0.22；socketcan 每 10 ms 4 個 TPDO 的假傳輸 0.94→約 0.42；`/imu/data`、`/imu/euler` 約 100 Hz 不變。有一次離群（負載 6.25 時 80.7／89.7 Hz、最大間隔 3.5 秒，後四次正常，未重現、未查根因）。socketcan 端最多多 10 ms 延遲（`tpdoN_age_sec` 也多最多約 10 ms）**未在真實 HI14 或真實 CAN 上量測**；IPC 上的 CPU 數字仍 `UNKNOWN`。`tests/test_imu_node_drain.py`。
- **mock 9 顆回授：** `mock_feedback_tick` 把字面 fixture 的 ID nibble 改成各已指派槽位的 motor_id（ID 1–4、6–10；槽 5、11、12 無回授）；mock launch 的 `/joint_states` 每次 9 個關節。九顆位置相同（同一個 fixture）；只有槽 6 `enabled_in_config`，其他顆 Enable 會被拒為 `disabled in config`。`gui.py` 未改也未在有顯示器下檢查。`tests/test_mock_feedback.py`，並更新 `test_ros_nodes_mock.py`、`test_multibus_runtime.py`。`motor_runtime.py` 只動 mock 路徑。
- **檢查（mock／離線）：** 23:36 sourced workspace＋`/usr/bin/python3` → **224 passed**；shell `python3` → **214 passed, 1 skipped**；`.claude/hooks` → 180 passed；fence stamp 23:36:00。
- **順帶：** 合蓋不休眠已設（`/etc/systemd/logind.conf.d/lid.conf`，`HandleLidSwitch*=ignore`；還原＝刪檔再對 `systemd-logind` 送 HUP）。乾跑建的 vcan0 已刪。
- **尚未做／已知：** `SHA256SUMS.txt` 的 `m2_can_backend.py`、`mit_panel.py`（及先前改過的檔）雜湊已不符（交付前重產，P-5）；`CLAUDE.md`／`CLAUDE_zh-TW.md` 的測試涵蓋句未補；上述全部**未 commit**（`tests/`＋`fence_stamp.py` 同一批，見 §6）。Gate B 隔天到台架照 §5 第 2 項執行：先重設 can0、確認 ERROR-ACTIVE、確認沒有馬達承重，再 `docs/checklists/ros_gate_b.sh noload`。

### 2.9 GUI 第一階段：設計＋3D 原型（2026-10-01 下午～傍晚；ui-designer 規則由 general-purpose＋Opus 代行、reviewer 兩輪；**全部 mock／離線**，未碰 CAN、未啟動 driver、未用 ROS）

- **產出（未 commit，§6）：** 設計筆記 `docs/design/2026-10-01_hmi_design_note.md`；截圖 `docs/design/screens/`（11 張，版面 A／B、各狀態、彈出元件、關節掃動）；原型 `can_control/hmi/`（`urdf_model.py` URDF 解析＋正向運動學、`robot_view.py` VTK 3D 窗、`theme.py`、`mock_source.py`、`prototype.py`、`build_assets.py`、`assets/cra373/`：17 個減面網格共 3.25 MB、與原檔逐 byte 相同的 `cra373.urdf`、`PROVENANCE.md`；原檔沒動）；測試 `tests/test_hmi_urdf.py`。3D 技術：VTK 離屏渲染（預設 EGL）→ QImage 畫在一般 QWidget，兩窗共用 `vtkCamera`；理由與量測見設計筆記 §5。
- **檢查（mock／離線）：** `tests/test_hmi_urdf.py` 9 passed；reviewer 第一輪「修正後可合併」（5 個 🟡 已修：非有限值輸入、預覽與可送範圍分開＋斷線作廢錨點、Esc 不再是對話框取消、缺網格直接失敗、`/tmp` 固定路徑），第二輪「可以合併」，剩 🟢（陰影快取無上限、`HoldButton` 任何滑鼠鍵都會觸發且移出不取消、`actual_angle` 會改狀態、parser 三條 raise 路徑沒測）；強制深色調色盤的截圖與淺色逐像素相同。
- **量測（本機、offscreen、load 7–10）：** 冷載入 6.5–8.6 s、熱載入 1.3–1.9 s；1366 寬拖轉一步中位數 49–52 ms（約 20 fps），1920 寬 47–83 ms。**ui_inputs 要的拖移約 30 fps 在這台負載下沒達到**（agent 低負載量到 30–42 ms）；筆電上 `UNKNOWN`；改善選項列在設計筆記 §5。
- **操作員決定（第八輪）：** 版面 B 等，全部在 `docs/design/ui_inputs.md` §1 第八輪。
- **發現：** URDF 零位是膝蓋彎約 85–90°，不是腿拉直；URDF 的 `*_foot` frame 不在腳掌上（膝關節正後方水平 0.154 m，看得到的腳掌網格離它約 0.33 m），IK 不能用它；`config/motors.json` slot 11／12 名稱是 `Joint 11`／`Joint 12`，URDF 的 FL_thigh／FL_calf 沒有 slot；driver 在 E-stop 鎖住時 `/motor/set_command` 回 `mock E-stop is latched`，真實 CAN 且 TX policy 允許動作時也是這句（`panel_safety.validate_motor_command`，讀碼，reviewer 確認）。
- **未做：** 3D 建不起來時的降級畫面；即時模式、ROS 橋接、20 Hz 保持、「進階」分頁、操作日誌等第二階段項目（§5 第 9 項）。
- **同日 `/doctor`（操作員要求）：** `.claude/agents/pm.md`、`ui-designer.md` 的 `description` 含「: 」使 YAML 解析失敗，這兩個 agent 從未載入（transcript 有 `Agent type 'pm' not found`），已改為加雙引號（`PROJECT_MEMORY` P-27）；`CLAUDE.md`／`CLAUDE_zh-TW.md` 的 `motor_manager`／`panel_safety` 那一列改正（ROS driver 也用）；上層 `Dexmart/CLAUDE.md` 兩行過時的 CAN 規則改成 09-30 政策；使用者設定停用 github、property-based-testing、spec-to-code-compliance 三個 plugin 與 `prompt-master`，預設權限模式改為 auto（備份 `~/.claude/backups/settings.json.pre-doctor-20261001`）。

### 2.10 GUI 第二階段：實作（2026-10-01 晚；ui-designer agent 實作、主 session 依審查修正；**全部 mock／離線**，未碰 CAN、未啟動 driver、未對真機跑 ROS）

- **狀態（20:25）：** `reviewer`（Opus）五輪審查，第五輪結論 **「可以合併」**；所有 🔴／🟡 已修，第五輪的 🟢 也修了 3 項（剩 1 項：app 顯示沒有測試守住 VELOCITY 修正）。**全部 mock／離線，未 commit。** 操作員要求「全部修好、等我測試功能」：測試步驟 `docs/checklists/2026-10-01_hmi_phase2_test.md`（準備文件，非證據；第 1 節 mock、第 2 節 `FD_ONLY`、第 3 節 `MOTION` 由操作員執行）；啟動腳本 `docs/checklists/hmi_clean.sh [domain] [--ros|--mock]`。
- **審查與修正（2026-10-01 18:xx–19:58）：**
  - 第一輪：🔴 進階頁 `raw_extra`（RAW_MIT 的 velocity／torque_ff）在釋放後殘留，重新 Enable 後第一個命令會帶上舊值 → `_enable_result` 每次重設為（0, 軟 Kp, 軟 Kd, 0）。🟡 ×6 已修：ROS executor 執行緒遇 callback 例外不再結束（`spin()` 迴圈）；送出拋例外視為「未送出」，`release_all` 迴圈不中斷（`_try_send`）；Qt 超過 1 秒沒 refresh 且有出力 → 全部釋放（`gui_heartbeat`、`gui_stale_s`）；SIGINT／SIGTERM／SIGHUP → 關窗走 `closeEvent` 送 Disable；Enable 超過 2 秒沒回覆 → Disable；`hold.start` 移進鎖內（避免孤兒 20 Hz 保持）。🟢 已修 3 項（回呼重複、`rejected` 與 `rtt` 讀取競態）；未修：夾限位邊界 1 ulp（目前無槽設 frame，不觸發）、SSH 下實際重送率 = min(20 Hz, 1/RTT)（不要寫成固定 20 Hz）、部分 0.0 佔位值未轉 None（只影響顯示）、日誌失敗橫幅在下一筆成功即消失。Pyright 的 Optional 警告審查判定全為型別雜訊、執行時到不了。
  - 第二輪：🟡 第一輪加的「Enable 失敗一律補 Disable」會在 driver 明確拒絕時（例如別的 client 已有 target）清掉別人的命令、`MOTION` 下送 FD 讓出力中的關節失去扭力；`FD_ONLY` 下每按一次確認多一個 FD → 改為只在**傳輸失敗**（呼叫拋例外、future 取消；回覆文字加前綴 `傳輸失敗：`，`TRANSPORT_FAILED`）或 2 秒逾時才 Disable。🟢 已修：舊回覆以 `_gen` 比對，不清掉新請求的 pending、不干擾新的保持；訊號 handler 改 `QTimer.singleShot(0, win.close)`，`closeEvent` 防重入；`screens.py` 截圖時 `gui_stale_s=30`。未修：`_try_send` 不保留例外原文（畫面只顯示「service 不可用」）。
  - 第三輪：確認以上正確、無 import 循環、driver 的 `success=False` 訊息不會以 `傳輸失敗：` 開頭；🟢 傳輸失敗分支補 `_gen` 檢查（已修）。
  - 第四輪（driver＋GUI 收尾）：driver 端改動 TX path 審查可合併；🟡 VELOCITY 的 `target_position` 改 None 後，三處顯示誤判「沒有暫存命令」→ 改以 `mode != DISABLED` 判斷（已修）。🟢 已修：`last_send_error` 改 `threading.local`、`sent_times` 建立順序、補「FC 與 FD 都失敗 → 排程器重送 FD」測試。
  - 第五輪：「可以合併」。🟢 已修：檢查面板「driver 暫存 p」補新鮮度檢查；`hmi_clean.sh --mock` 單獨使用時的參數；driver except 分支兩行冗餘（可能把 None 放進 `_fd_pending`）刪除。
- **driver：FC 送失敗補 FD（20:0x 已修，原「已知限制」；mock／離線）：** `motor_runtime.enable_motor` 送 FC 拋例外時，除了 `request_disable`，現在也 `_last_disabled.discard` 後 `_send_exit_locked` 送 FD；FD 也失敗就進 `_fd_pending`，由 `_retry_pending_fd_locked` 重送（只送 FD、跳過重新 Enable 的馬達）。只在 socketcan＋`MOTION` 走得到（其他 policy 在更前面就拒絕）。測試 `tests/test_hold_release_timeout.py` 新增 2 個（第一個在 HEAD 上確認會失敗）。fence 測試全綠、fence stamp 20:21:15 重寫。真實匯流排上 FC 送失敗的時序與驅動器是否收到那個 FC：`UNKNOWN`／`UNVERIFIED`。
- **設計筆記：** `docs/design/2026-10-01_hmi_phase2_note.md`（單一提交路徑規則、版面、狀態表、文字來源、0.0→None 轉換、執行緒設計、§12 待決問題、§13 驗證、§14 未驗證）。
- **新增（`can_control/hmi/`）：** `live.py`（唯一提交路徑 `LiveController`，不依賴 Qt／ROS，20 Hz 保持重用 `command_hold.CommandHold`）、`model.py`（`MotorStatus` 的 0.0 佔位值轉 None）、`ros_bridge.py`（ROS 客戶端，斜坡與重送跑在 executor 執行緒）、`sim_source.py`（模擬 driver，MOCK）、`oplog.py`（`~/dexmart_hmi_logs/` 每日 JSON Lines）、`charts.py`（QPainter 曲線）、`widgets.py`（自 `prototype.py` 搬出；`HoldButton` 改為只認左鍵、移出取消）、`app.py`（主視窗，版面 B，五頁：姿勢／總表／診斷／進階／日誌；3D 失敗降級畫面）、`screens.py`（offscreen 截圖）。改：`prototype.py`、`theme.py`、`__init__.py`（皆本工作線未追蹤檔）。測試：`tests/test_hmi_live.py`、`tests/test_hmi_oplog.py`、`tests/test_hmi_app.py`。截圖：`docs/design/screens/p2_*.png`（17 張；2026-10-02 已全部重拍為 24 張，見本節最後一條）。driver、TX path、`config/`、`docs/evidence/`、`.claude/`、`gui.py` 未動（agent 回報；審查會核對）。
- **安全行為（agent 回報，未經審查）：** 拉桿、輸入框、「目標＝實際」、預設姿勢只改預覽；會送命令的只有即時模式下三個動作（目標窗拖移、「送出目標」、進階頁「送出並保持」）；首次出力要按住 1 秒＝送 Enable；一次只一顆出力；Enable 後第一個命令＝目前位置，之後 ≤15°/s 且 ≤ driver 回報的 `max_velocity`，有原始限位時夾在限位內；Esc、F12、換頁、關窗、`/motor_status` 超過 0.5 秒未更新、回授中斷、命令被拒 → 停保持並明確送 Disable；Esc／F12 改用應用程式層事件過濾器（模態對話框開著也有效）。
- **檢查（mock／離線）：** 20:21 最終：shell `python3`（venv）→ **272 passed、3 skipped**；sourced workspace＋`/usr/bin/python3` → **284 passed**。19:58 那次 sourced 環境曾有一次 1 failed（負載約 10，沒記下是哪個測試，推測是已知不穩定的 `tests/test_ros_nodes_mock.py`，**未證實**），之後連續 4 次全綠。**端到端 mock（20:0x）：** `ros2 launch dexmart_bringup system.launch.py backend:=mock`（`ROS_DOMAIN_ID=91`）＋ HMI 的 `RosSource`／`LiveController` 腳本（scratchpad，不入庫）：`/motor_status` 收到、FR_calf Enable 成功、第一個命令＝目前位置、斜坡跟上、Esc → `/motor/enable(false)` 收到 driver 回覆；這是 mock driver，不是硬體。`hmi_clean.sh --mock` 以 offscreen 啟動、SIGINT 後 1 秒內正常結束（rc 0）；本機負載約 9 時視窗建立超過 10 秒，那之前按 Ctrl-C 會在建構中以 KeyboardInterrupt 結束（尚未出力，無影響）。實作階段（agent）：截圖讀回檢查並修三輪；修正後**沒有重拍截圖**（只改行為、沒改版面）。
- **`UNVERIFIED`：** 沒連真 driver（`ros_bridge.py` 只測過組 request 與轉換訊息，沒起節點、沒實際呼叫 service；關窗 0.5 秒寬限送 Disable 未驗證）；降級畫面只用注入例外測，原生崩潰（如 X `BadAccess`）接不住；幀率與載入時間沿用第一階段數字；筆電 EGL／字型／DPR、SSH 隧道延遲 `UNKNOWN`；真實視窗（非 offscreen）的滑鼠鍵盤未測。
- **啟動指令：** `docs/checklists/hmi_clean.sh 78 --ros`（或 `--mock`）；仿 `ros_gui_clean.sh` 清 snap 環境變數、`ROS_LOCALHOST_ONLY=1`、`/usr/bin/python3 -m can_control.hmi.app`。`--mock` 已 offscreen 啟動過；`--ros` 對真 driver、實際有顯示器的視窗：`UNVERIFIED`。沒有 console entry。
- **已知行為：** 釋放後 driver 送 FD，閒置驅動器不再回授（§3），畫面變「無資料」再變「需重新對齊」；要再出力需先開安全輪詢、再按「目標＝實際」。設計上當正常狀態。
- **待操作員決定（設計筆記 §12；目前依現行做法）：** (1) 一次一顆：出力中拖另一顆得到 GUI 拒絕而非 driver 原文，可否；(2) 安全輪詢開關放診斷頁、出力中停用，可否；(3) 進階頁位置也走 15°/s 斜坡，研究用是否改原樣送出；(4) Esc 後回預覽、需重進即時，可否；(5) `/motor_status` 0.5 秒未更新即全部釋放，門檻是否調；(6) 中、硬兩檔 Kp／Kd 數值（目前停用）；(7) 日誌寫入失敗時只顯示橫幅，是否改為禁止進即時。
- **未做：** 探測頁、對應頁（P-23）、語言切換、IK 拖足端。
- **「重置」與 IMU（2026-10-01 晚開始、2026-10-02 完成；**全部 mock／離線**，未碰 CAN、未啟動 driver、未用 ROS 節點；未 commit）：** 規格＝設計筆記 §15，實作結果與偏差＝§15.5。接手時程式大致已寫好：當初記的「`model.py` 用 `math` 但未 import」在接手時已經修好（有 import），pyflakes 沒有未定義名稱。這次修補與新增：
  - 重置：連動時目標窗也標記預設視角；重新連動會讓分段鈕重新亮起；停用原因分成「先按 Esc 釋放」（出力中）和「等待 Enable 回覆」兩種，完整原因放 tooltip；原因標籤改成工具列的彈性空間，出力中／等待時隱藏「目標姿勢」選單，因為 1280 寬時工具列原本溢出，視角鈕被擠成「···」、右側面板被裁。
  - IMU：NaN／inf 整筆丟棄；yaw 曲線固定 ±180°；大範圍刻度改用整數。
  - 截圖腳本：reset 場景補 `pump_fresh`；新增 `ensure_held`，因為截圖阻塞 Qt 超過 0.5 s，控制器會照設計全部釋放；新增 1280×720 出力中截圖。
  - 測試：`tests/test_hmi_app.py` +9、新檔 `tests/test_hmi_imu.py` 3 項；5 個 mutation 都會讓測試失敗。
  - **審查：** `reviewer`（Opus）四輪。第一輪「需要修改」：3 🟡（NaN 會讓 refresh 中斷、yaw 沒有固定 ±180、GUI 層 IMU 行為沒有測試）、2 🟢。第二～四輪「可以合併」（第三、四輪審截圖後的版面修正與 `screens.py`）；第一、三、四輪的 🟢 已修，第二輪的 🟢（HI14 yaw 範圍可能是 0～360）登記為 `UNKNOWN`，待實機確認。審查確認：重置不會走到 `LiveController` 的任何提交路徑，也不會寫入錨點；IMU 路徑沒有任何送出；`live.py` 沒有改動。
  - **檢查（2026-10-02 14:1x，mock／離線）：** shell `python3`（venv）→ **284 passed、3 skipped**；sourced workspace＋`/usr/bin/python3` → **296 passed**。offscreen 截圖 24 張：`docs/design/screens/p2_*.png`，新增 7 張 IMU／重置截圖，其餘 17 張同名重拍。強制深色比對 8 個場景全為 `None`；截圖已讀回檢查。
  - **桌面：** 14:1x 用 `docs/checklists/hmi_clean.sh --mock` 在本機桌面啟動（原生 Wayland，process 在跑、log 無錯誤）。畫面是否正常顯示要操作員目視：我在 Wayland 下無法截桌面，這是 `OBSERVED` 待確認，不是驗證。
  - **`UNVERIFIED`／`UNKNOWN`：**
    - HI14 安裝軸向（PROVISIONAL，假設 REP-103）與 yaw 輸出範圍（0～360 或 ±180：`UNKNOWN`）。
    - 接 ROS 時 IMU 頁的頻率與年齡。mock 只有約 8–16 Hz，因為模擬 driver 跟畫面共用 Qt 執行緒，是 mock 的限制。
    - 真實視窗（非 offscreen）的滑鼠拖視角後分段鈕狀態，以及鍵盤操作。
    - 筆電上的版面：字型與 DPR 不同時，工具列彈性空間是否足夠。
  - **待操作員確認（不阻擋）：** 目標窗的機身不傾斜、只畫同一個 IMU 軸標（§15.3）。
  - 測試步驟已補進 `docs/checklists/2026-10-01_hmi_phase2_test.md`：第 1 節 12–16 項、第 2 節第 8 步。
  - **範圍外未動：** `docs/PROJECT_MEMORY.md`、`docs/CONTEXT_INDEX.md`、driver、TX path、`config/`、`docs/evidence/`、`.claude/`。
- **姿勢頁精簡（2026-10-02 下午；**全部 mock／離線**；未 commit）：** 操作員回饋「有點單調跟雜亂」，選擇四項全改、淺色加強層次、先改姿勢頁。3D 質感、動畫、流程導引條有討論，操作員決定不做。由 `ui-designer` 實作；中途被停一次，之後接續，最後由主 session 收尾。內容見設計筆記 §16。改動前、已審查的版本備份在 session scratchpad 的 `hmi_backup_pre_declutter/`（暫存，不是永久位置）。`live.py` 沒改。檢查：venv 295 passed／3 skipped；sourced＋`/usr/bin/python3` 307 passed；深色比對 9 個場景都是 `None`。`reviewer`（Opus）「可以合併」：送出路徑、按住確認與送出的啟用條件和舊版逐字相同；異常項目都各自有晶片。4 個 🟢：1280 寬最壞情況的頂列測試補檢查連線／TX／急停三顆，已修。另外 3 項沒修，記為待操作員決定：driver 狀態原文、MOS／馬達溫度、可送範圍數字，現在要展開「詳細」或滑過 ⓘ 才看得到。截圖已量化存入 `docs/design/screens/p2_*.png`，同名覆蓋。桌面：`hmi_clean.sh --mock` 已啟動，畫面待操作員目視確認（`OBSERVED`）。
- **拿掉「實際」3D 窗（2026-10-02 傍晚；**mock／離線**；未 commit）：** 操作員要求。姿勢頁只剩目標窗，「連動／獨立」刪除；原本實際窗上的警示（離線、資料過期、需重新對齊、未標定／暫定、無馬達摘要、Roll／Pitch、IMU 軸標）全部搬到目標窗，見設計筆記 §17。備份在 scratchpad `hmi_backup_pre_single_view/`。檢查：venv 295 passed／3 skipped；sourced 307 passed；截圖讀回。`reviewer`（Opus）第一輪「需要修改」：🔴 目標窗收到 `unknown` 之後，會擋住無馬達／無 slot 關節的拖曳，違反操作員 10-01「照常可拖、由 driver 拒絕」的決定；另有 3 個 🟡。已修：淡化只改外觀，`RobotView` 在可拖窗不擋拖曳、選取與「被拒」標籤照常顯示；新增測試，mutation 會失敗。第二輪「可以合併」。檢查：venv 296 passed／3 skipped；sourced 308 passed。前一次 sourced 跑有 1 failed／307 passed，測試名稱沒記到，當時負載約 4、桌面 GUI 也在跑，重跑全過；是否與改動無關**未證實**。截圖 28 張已重拍並量化存入 `docs/design/screens/`（同名覆蓋），深色比對全為 `None`。桌面已用新版重開，畫面待操作員目視。第一階段筆記 `2026-10-01_hmi_design_note.md` 裡描述「實際窗」的段落是歷史紀錄，以 phase-2 筆記 §17 為準。

### 2.11 驗收師 agent（2026-10-02 晚；只建檔，尚未實際呼叫過；已 commit）

- 操作員要求一個「專案驗收師」。決定：範圍包含任務收尾把關和交付驗收兩種；驗收標準先建一份清單；agent 唯讀，但可以自己重跑離線測試與 offscreen 截圖；只在操作員要求時呼叫，結果只放在對話裡。
- 新增 `.claude/agents/acceptance.md`（Opus、high）。清單草稿 `docs/acceptance/acceptance_checklist.md`：§A 任務把關 9 項、§B 交付 12 項、§C 待操作員確認。`docs/HARNESS.md` 已補 agent 說明。
- **驗收範圍（操作員 2026-10-02 確認）：** 清單對應 10 月中交接，不是舊提案的 M1。馬達實機這次只驗 6 號。中研院交付項目選了 D1（URDF 交付）、D2（通訊介面定義）、D4（GUI 控制 12 顆馬達擺姿勢）、D5（馬達建模參數）。感測器（LiDAR、相機）不納入。工作區找不到中研院正式的驗收文件，§D 是從舊提案 M1 裡選出來的。
- **新缺口：** D4 要求 GUI 能讓 12 顆一起擺姿勢，但目前 GUI 一次只讓一顆出力，這部分**未實作**。依安全規則，多顆一起致能之前，每顆都要先完成 commissioning。
- **操作員回覆（2026-10-02 晚）：**
  - D4：還沒有詳細規劃，可以先討論；現階段目標是姿勢，動作行為放到之後的階段。
  - D1：交最新版 URDF，由操作員確認是哪一版。
  - D2：採用完整的 ROS 2 架構。
  - D5：這次不處理，之後統一調整，已移出這次交付。
  - B7：延遲還沒研究過，這次先量測並記錄，門檻之後再定。
- **D4 姿勢模式方向（操作員 2026-10-02 兩輪問答）：** 用 3D 拖出姿勢並存成具名姿勢；12 顆同步限速移動；依 commissioning 狀態自動開放；新增「姿勢模式」，跟單顆模式互斥；姿勢模式下 Esc＝停住保持、F12＝全部釋放；硬度先用「軟」；姿勢檔放 `config/poses/`；角度以 URDF 關節角記錄，只有已標定的關節能送出。完整內容與衍生相依見 `docs/design/2026-10-02_pose_mode_decisions.md`（尚未設計細節、尚未實作）。
- **第 2、3 項已決定（2026-10-02 晚）：**
  - Esc＝停住保持，凍結在最後送出的命令位置，畫面固定標示「Esc＝停住　F12＝放力（會倒）」。**姿勢模式上實機前，必須先在 6 號重現並解決 Gate C2 那次「19 秒沒有 FD」**；在那之前只跑 mock。
  - 狀態中斷：懸空階段沿用「全部放力」。「斷線不倒」要改 driver，落地站立前再討論。
  - 查到的事實：driver 自己會在命令或回授 0.35 s 沒更新時失能並送 FD。
- **待辦：** `direction`／`zero_offset` 從哪裡來（driver 回報要改 IDL）；Gate C2 那次「19 秒沒有 FD」的硬體重現（由操作員以 `MOTION` 執行）；D2 介面文件。agent 要重新啟動 `claude`（從 `robot_dog/` 啟動）之後才會載入，載入前沒有實際跑過。

## 3. 已驗證事項與未驗證項目

**硬體（2026-09-24，非近期 session，主要位置 progress §9）：** HI14 獨立 RX-only Gate A `VERIFIED`（`can0`、500 kbps、馬達拔除）；Motor 6 Raw MIT 通訊、FC、FD、50 Hz 週期命令 `VERIFIED`（人工 bench，**不是** ROS 2 driver）；60 RPM 位置相依運動為 `OBSERVED`。範圍限制與其餘項目（含 `UNVERIFIED`／`UNKNOWN`／`BLOCKED`）以 progress §9 為準，本檔不複製。

**硬體（2026-09-30 17:35–17:42，ROS Gate A，Claude 依長期許可執行；`docs/evidence/2026-09-30_ros_gate_a_rx_only_can0.md`）：** ROS 2 driver 首次以 `socketcan` 接真實 `can0`（1 Mbps、`RX_ONLY`、IMU mock），三輪共 210 秒：driver 起得來、`/motor_status`／`/diagnostics` 正常、**零 TX**（含 SIGINT 關機；核心 TX 計數 252→252 與旁聽 `candump` 0 行兩個來源）。但匯流排全程無任何 frame（RX 509→509），馬達是否上電 `UNKNOWN`，所以 `/joint_states` 對台架讀值的核對**未做**。`can0` 在期間變成 ERROR-PASSIVE（`error-pass` 320→321、`bus-errors 0`），原因 `UNKNOWN`。E-stop 服務未測（ROS CLI 問題）。給審查 session 的三點：RX_ONLY 下每 0.5 秒的 `Motor CAN TX locked` WARN 是雜訊；`/diagnostics` `bus_error_count` 為 `unknown` 而 `/motor_status` 為 `0`；硬體 Gate 一律設 `ROS_DOMAIN_ID` 隔離（run1 撞到另一 session 的 mock launch）。

**人工 bench（2026-09-29，非 ROS 2、非 Gate；記錄在 `docs/evidence/2026-09-29_*`）：** FD-ping 掃描確認 ID 1/2/3/4/6/7/8/9/10 在線、ID 5/11/12 無回應；操作員逐顆手動行程、小幅試動與 ID 6／3 慢速掃描。ID 9 事故後位置碼與事故前差約半個碼範圍（原因未確認，`UNKNOWN`）。ID 6 的 MIT 位置範圍 ±3.2 rad 與 progress §6 記載的 bench 觀察值 4.59 rad 對不上（引自 09-29 記錄，本次未重查，`UNVERIFIED`）。slot 6 的安全限位（`min_position` −1.02／`max_position` 0.29 rad、`max_velocity` 1.0、`max_torque` 3.0、`max_kp` 20、`max_kd` 2）取自手動行程內縮，**僅當次上電有效**。

**硬體（2026-09-30 18:02–18:04，ROS Gate A 重跑，Claude 依長期許可執行，操作員途中上電；`docs/evidence/2026-09-30_ros_gate_a_rx_only_rerun_1802.md`）：** 隔離 domain、零 TX（252→252 含關機）、E-stop 在 RX_ONLY 下 `VERIFIED`（latched、無 FD）。上電瞬間收到錯誤幀（stuff error，REC=255、TEC=0）與 **Node 6 boot-up `706#00`**：ID 6 在 `can0` 且上電，零 TX 證明；之後約 60 秒無任何幀 → **閒置驅動器不主動回授（OBSERVED，單顆單次）**，`/joint_states` 核對改在 Gate B。`can0` 仍 ERROR-PASSIVE（累積接收錯誤，driver TX 互鎖會擋 Gate B 的 FD，見 §4）。

**硬體（2026-10-01 09:27–09:29，ROS Gate B，Claude 依長期許可執行；`docs/evidence/2026-10-01_ros_gate_b_092747_logs/`）：** `can0`、1 Mbps、`FD_ONLY`、IMU mock、isolated domain 78；操作員口頭確認 ID 6 已上電、沒有承重（其餘 ID 的上電狀態 `UNKNOWN`）。重設後 `UP ERROR-ACTIVE`，全程 `error_passive_count=0`、錯誤幀 0（上次的 ERROR-PASSIVE 沒有重現，原因仍 `UNKNOWN`）。本機送出 453 幀全是 FD（核心 TX 453＝一致、非 FD 0）；只有 ID 6 回覆（50 個 MIT 回授幀），ID 1–4、7–10 各收到約 50 個 FD 但無回覆，ID 5、11–15 各 1 個。`/joint_states` 10 秒 496 則、只有 `FR_calf`。停止輪詢後 3 秒回授年齡 3.06 秒 → **FD 之後閒置驅動器不主動回授（OBSERVED，單顆單次）**，Enable 後 FC keep-alive 仍需 Gate C 驗。E-stop（FD_ONLY）stop→reset 通過。範圍：單顆（ID 6）、單 bus，不涵蓋多馬達同匯流排。腳本判定 `ALL HOST TX IS FD: PASS`；本次沒有另寫 evidence 摘要檔，原始檔即證據。

**硬體（2026-10-01 09:36–10:51，ROS Gate C，操作員在自己的終端機與 GUI 執行；`docs/evidence/2026-10-01_ros_gate_c_093606_logs/`，摘要 `SUMMARY_2026-10-01_gate_c_slot6.md`）：** 單顆 ID 6、`can0`、`MOTION`、IMU mock、腿懸空（口述）。**OBSERVED（單顆單次）：** Enable 後 FC keep-alive 約 5 Hz、每個 FC 有回授；GUI Raw MIT 命令送到馬達（解碼的 p／Kp／Kd 與設定一致，約 50 Hz），位置依命令移動、Torque 回授與 Kp×誤差吻合；單次命令 0.363 s 後 FD（0.35 s 逾時成立）；E-stop 在 `MOTION` 下按過（FD 突發）。全程只有 FC／FD／MIT 且只對 ID 6（FC／MIT），沒有 FE，錯誤幀 0，ERROR-ACTIVE。**未達成／未驗證：** 位置追蹤精度（靜摩擦約 0.5–0.9 Nm，Kp 2–7.9 下腿停在死區；操作員 2026-10-01 口述：阻力是馬達連桿彎曲頂到，非驅動器特性；**之後口述 ID 6 連桿已修好、可正常無異常阻力地動——這一段 Gate C 的精度與限位結論是彎曲狀態下的，修好後需重量行程、重做 Gate C，未做**）、往伸方向、阻力區、行程重新確認、Kp 超過 7.9。過程中操作員誤按 Mapping 的 Unassign，slot 6 被寫成未指派，已還原（`mapping_confirmed` true，限位未動）；`gui.py` 被修改（未 commit，見 summary）。

**硬體（2026-10-01 11:35–11:46，RR 腿 ID 1／2／3，FD_ONLY，操作員手動轉關節；`docs/evidence/2026-10-01_ros_leg123_fd_only_112751_logs/`，摘要 `SUMMARY_2026-10-01_leg123_fd_only_sweeps.md`）：** 1、2、3 號同匯流排各自回覆、無重複 ID（`OBSERVED`，只涵蓋這三顆）；全程只有 FD、錯誤幀 0、ERROR-ACTIVE，沒有 FC／MIT／FE。手動掃描（原始回授，非校準值）：ID 1 往外＝p 減少（約 −1.19 到 +0.79 rad）；ID 2 往前＝p 減少（約 −1.72 到 +1.00 rad，ID 1／2 尺度用預設 ±12.5，`UNVERIFIED`）；ID 3 伸＝p 增加（約 −0.02 到 +1.33 rad，收端 32574 碼不變停約 10 秒，疑為停止點）。**操作員口述各端是機構擋塊（腳太長，要收腿才轉得動；ID 2／1 掃描時 ID 3、ID 2 被收腿帶動不是異常；逐端未確認，見該資料夾 ADDENDUM）；`motors.json` 沒動，1／2／3 仍不可 Enable，數字也尚未寫入限位。** 3 號偶發 SDO abort（`583#80FFFFFF01000405`，7 次，原因 `UNKNOWN`）。馬達上電瞬間會讓 `can0` 進 ERROR-PASSIVE（REC 255），全上電後要重設 `can0` 再啟動 driver（`PROJECT_MEMORY` P-26）。

**硬體（2026-10-01 11:56–，ID 6 連桿修好後的 FD-only 行程重量；`docs/evidence/2026-10-01_ros_id6_recheck_115622_logs/`，摘要 `SUMMARY_2026-10-01_id6_recheck_fd_only.md`）：** ID 6 在線、只有 FD、無錯誤幀、ERROR-ACTIVE；手動掃描（原始回授）收＝p 增加（與 09-29 一致），範圍 −1.1216 到 +0.2704 rad（約 79.8°，與彎曲時的約 80° 相近）；高端 0.2704 低於 `motors.json` 的上限 0.29，是否擋塊未確認，限位未改；阻力以操作員手感為準（口述正常）。修好後的 Gate C（追蹤精度）尚未重做。

**硬體（2026-10-01 12:03–12:10，ROS Gate C 重做，ID 6 連桿修好後，操作員執行；`docs/evidence/2026-10-01_ros_gate_c2_120256_logs/`，摘要 `SUMMARY_2026-10-01_gate_c2_id6_after_repair.md`）：** 三次 Enable、FC keep-alive 約 30 秒穩定、Raw MIT Hold（Kp 2.9、Kd 1）可用；目標 −0.800 時位置不動，目標跳到 +0.100（0.9 rad 大步）時位置 −0.803→−0.095（約 4 秒，通過 09-29 阻力區的 Torque 回授最大約 1.04 Nm，與「連桿修好後阻力消失」一致）後**停住、離目標差約 0.2 rad**；停的位置 −0.095～−0.107，修好前（Kp 7.9）也停在 −0.096，原因 `UNKNOWN`。位置全程在限位內，無 FE、錯誤幀 0。**12:10:06 最後一個 MIT 後 19 秒沒有 ID 6 的 TX；12:10:25 的全 ID FD 是 Ctrl-C 後的關機 FD（ROS launch log 時間戳相差 2 ms）。操作員記不得 12:10:06 按了什麼（去吃飯）。若是 Hold 放開，逾時失能沒有送 FD，馬達可能停在馬達模式 19 秒（原因 `UNKNOWN`，見該資料夾 ADDENDUM_2026-10-01_hold_release_gap.md）——下次 Gate C 要先重現：放開 Hold 後什麼都不按，看 `candump` 是否在約 0.35 秒後出現 FD；在確認前，離開馬達前一律先按 Disable／E-stop，不要靠逾時。**（2026-10-01 午後離線處理：`motor_runtime.py` 加了「FD 送失敗就重送」——`_fd_pending`、`_retry_pending_fd_locked`，每 0.1 秒、只送 FD、不對重新 Enable 的馬達送，`/diagnostics` 新增 `fd_pending_ids`；`tests/test_hold_release_timeout.py` 6 個測試；`reviewer` 審過「可以合併」。這只處理「送失敗不重試」**一個假設**，屬 mock／離線，正常放開路徑修改前就是對的，所以**根因仍 `UNKNOWN`、不是「已修好」**；其餘假設（`_last_disabled` 誤判、排程卡住、GUI 重送中斷）沒排除；硬體重現仍待做。離線測試：一般環境 220 passed、1 skipped；ROS 層環境 230 passed；fence stamp 13:15:03。） 追蹤精度、小步長、往伸方向、Kp>2.9 仍 `UNVERIFIED`。

**離線／mock 檢查（不是硬體驗證）：** **最新：2026-10-04 21:49** venv 全套含 `.claude/hooks` **880 passed／4 skipped**；sourced workspace 加 `/usr/bin/python3` **496 passed**；fence stamp 21:49:36（commit `3054ef5`）。較早的數字：2026-09-30 18:00（§2.7 之後）：sourced workspace 加 `/usr/bin/python3` → **221 passed**；fence stamp 18:00:40。17:17（§2.6 之後）：sourced workspace 加 `/usr/bin/python3` → **218 passed**；shell 的 `python3`（`mit_sdk/.venv`，無 rclpy，P-18）→ **209 passed, 1 skipped**（ROS 層模組整檔 skip）；根目錄 `pytest --collect-only` 收 209 個、3 秒；`launch_validator` 0 issue；mock `ros2 launch`（`backend:=mock`，8 秒後 SIGINT）兩節點 ready、乾淨結束（第一次嘗試與平行測試同時跑，8 秒內未初始化完即被中斷，重跑正常）。舊數字：195（16:27，F7 唯讀 subagent）；171 是寫入 `motors.json` 範圍當時，之後 harness session 新增了 `tests/test_tx_policy_fence.py` 與 `tests/conftest.py`。**副作用：** `tests/conftest.py` 在全綠後呼叫 `fence_stamp.write_stamp()`，寫 `~/.local/state/dexmart/fence_stamp.json`（repo 外）；這個 stamp 是新 guard 放行 socketcan motor launch 的前提；`.claude/hooks` → 180 passed（2026-09-30 晚，新 guard 部署後就地重跑；原本過時的那個測試已隨改寫修正）；`~/claude-harness-v2/tests` → 13 passed；實際 hook 路徑以無害的 `ip link set eth9 down` 測過（被 `[can_guard/global]` 拒絕）；`colcon build --symlink-install` 與 mock launch（單／雙 bus、GUI stub、Enable／命令／E-stop）2026-09-30 驗證過（當時 `motors.json` 尚未寫入範圍），寫入之後未重跑。mock backend 不執行排程器，命令逾時只能用 fake transport 測。

**安全層仍未驗證（`UNVERIFIED`）：** `denyRead` 的實際阻擋（`~/.config/gh` 顯示 No such file，未區分被遮蔽或不存在）；`permissions.disableAutoMode` 的位置（官方文件兩處寫法不同）；`/permissions`、`/hooks`、`/sandbox` 在新 session 的實際呈現；「假憑證讀取限制」測試未做（憑證路徑相關指令被 `personal` 規則 deny，不繞過）；`git push` 的確認提示是否真的跳出。已知限制：WebFetch／WebSearch 不受沙箱網路白名單限制（白名單只管沙箱內 Bash，且已實測生效）。以上沙箱相關項目只適用舊帳號 `~/.claude-personal`。新 harness（`~/.claude`）未驗證：`permissions.deny` 對憑證讀取的實際阻擋、新 session 的狀態列與 SessionStart 訊息。

## 4. 未完成與阻塞（名稱與狀態沿用原文件；細節與來源在 progress §9–12）

- `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK`：回授 ID > `0x0F` 編碼不明；runtime 只支援 `0x01`–`0x0F`。
- 關節對應（操作員口述，2026-09-29，**未經硬體驗證**，易變；表中編號為馬達 ID，與 GUI Slot 編號是兩回事）。由內到外每腿 hip → thigh → calf，構型是否為標準髖側擺／大腿／小腿**待實體確認**：

  | 腿 | hip | thigh | calf |
  |---|---|---|---|
  | 右後 RR | 1 | 2 | 3 |
  | 右前 FR | 4 | 5 | 6 |
  | 左後 RL | 7 | 8 | 9 |
  | 左前 FL | 10 | 11 | 12 |

- 在手 9 顆：ID 1–4、6–10（ID 5、11、12 沒有馬達；slot 5 `FR_thigh` 的實際馬達 ID `UNKNOWN`）。驅動器重點參數 9 顆完成（§2.1）。`config/motors.json`：只有 slot 6 的 `enabled_in_config`／`mapping_confirmed` 為 true 且有安全限位，所有槽的 `direction`／`zero_offset` 皆 null；**ID 6 以外的關節對應、方向、零點、安全限位 `UNKNOWN`**；ID 6 的方向（−1，手動量測）與零點（−1.0039 rad，推算）只在提案檔，`DERIVED_UNVERIFIED`。Motor 6 ＝ `FR_calf` 只是口述對應；反向（負方向）運動 `UNVERIFIED`。RL_calf（ID 9）有過度旋轉事故（外殼裂、腿連桿彎），修復並重量零點後才列入驗收。
- calf 三顆的 Node ID（`09-19`）由 CAN 讀到 3／6／9，各自不同；9 顆同時在同一匯流排上的重複 ID 檢查未做（`UNVERIFIED`；2026-10-01 只在 ID 1／2／3 同匯流排各自回覆、無重複，`OBSERVED`，見 §3）。
- CAN 擴充接頭是否已到：`UNKNOWN`。2026-09-30 操作員把 7 顆（ID 1、2、3、4、7、8、9）串在同一條 can0 做 SDO 讀取（口述，未逐顆確認）；全匯流排探索、多馬達同匯流排運轉、前後 bus 的 ID 分配皆未驗證。
- ROS 2 driver 對真實馬達 CAN：Gate A（RX_ONLY）2026-09-30 17:35 與 18:02 在 `can0` 跑過兩輪：零 TX、E-stop、domain 隔離 `VERIFIED`；18:02 那輪 ID 6 上電後只送一個 boot-up、之後靜默，**閒置驅動器不主動回授（OBSERVED）**，所以回授解碼與 `/joint_states` 核對要等 Gate B 的安全輪詢，仍 `UNVERIFIED`。**`can0` ERROR-PASSIVE（REC 飽和 255、TEC 0，累積接收錯誤，來源 `UNKNOWN`）會讓 driver 的 TX 互鎖擋住 Gate B 的 FD：Gate B 前必須重設 `can0` 並確認回到 ERROR-ACTIVE。** Gate B 2026-10-01 09:27 跑過一輪、Gate C 2026-10-01 09:36 起由操作員跑過一輪（見 §3）。ROS Gate A／B 已有操作員長期許可（2026-09-30）。3 通道同時運作、遠端實機、`rmw_zenoh` 經 SSH 隧道（未安裝、未測；隧道延遲是否超過 0.35 秒命令逾時 `UNKNOWN`）、PySide6 在筆電端：皆未驗證。
- 馬達 1 Mbps 與 HI14 500 kbps 無法同一條 Classical CAN；同時拓樸未驗證；量產 Linux／原生 CAN／介面名稱 `UNKNOWN`。
- LiDAR（CANopen，細節未知）、3× D435f：`NOT_STARTED`。ROS 2 安全／認證：`NOT_STARTED`。
- 最近一次 `+1 rad/s` 重複測試的實際運動結果：`UNKNOWN`（progress §5）。
- **（已處理，見 §2.8：drain timer 改過、mock 量測 IMU 約降一半；IPC 數字仍 `UNKNOWN`）節點 CPU 用量（2026-09-30 晚，mock launch，開發筆電 4 核、load ≈ 5、有其他工作同時跑）：** IMU 節點約 67–78% 單核、馬達節點約 36–55%；topic 頻率仍達標（50 Hz、約 93 Hz）。機制推測（讀碼）：IMU 的 2 ms drain timer 加 100 Hz mock timer，socketcan 模式下 mock timer 消失、500 Hz drain timer 仍在；IPC 上的數字 `UNKNOWN`。Gate A 前先在 IPC 量一次（`ps -o %cpu`）；尚未修。
- **Enable／第一個指令的時序（2026-09-30 晚已決定 A1 並離線實作；硬體 `UNVERIFIED`）：** 原疑慮（09-30 下午，讀碼 L0）：`enable_motor` 同時要求「輪詢已停止」與「回授 ≤ 0.35 秒」，FC 之後閒置馬達沒有任何幀維持回授，第一個指令必被拒為 `motor feedback is stale`（GUI 的 Enable 與 Hold 是兩個按鈕，人手超過 0.35 秒）。現況見 §2.6：driver 原子接手加 FC keep-alive（fake transport 加模擬時鐘重現並測過），0.35 秒與新鮮度檢查未放寬。仍 `UNKNOWN`：驅動器是否自行串流回授、對重送 FC 的反應（原廠文件未載明）。Gate B 末段停輪詢後看 `feedback_age_sec` 可回答前者；後者只能在 Gate C 看。
- `bus_fault_policy`（操作員 2026-09-30 決定分階段）：台架單顆／單 bus 用 `isolate`（預設）；整機吊掛或站立測試改 `all_stop`（啟動參數）。壞掉那條 bus 送不出 FD，其馬達會不會自行失能取決於驅動器端命令逾時行為，`UNKNOWN`（待問 Dexmart）。`config/motors.json` 沒有 `bus` 值；前 bus 若只有 FR＋FL 的 3 顆、後 bus 6 顆，是**推論，未確認**。
- 零點與方向（2026-09-30 討論，非硬體驗證）：零點姿勢＝腿接近拉直、垂直向下；calf q>0＝伸（已定）；hip／thigh 的 q>0 約定**量完再定**。工程師表示參數之後還會調、零點粗略即可（粗略值只進提案檔並標 `PROVISIONAL`，不進 `config/motors.json`）。**待驗證假設（操作員口述）：** 對角腿伸縮 q 變化方向相同（FL＝RR、FR＝RL）；與 ID 2／8、ID 3／6 的既有觀察不衝突，但無直接檢驗；若也適用 hip，用 ID 1 對 10、ID 4 對 7 檢驗。未進推算工具。**2026-10-01 取代（操作員口述，未驗證）：** 前後腳裝法一樣、不鏡像；6 號 p 增加＝腳往後、p 減少＝腳往前。這與上面的對角假設、§3 的「ID 6 收＝p 增加」及 ID 3／6 前後相反的觀察、提案檔 ID 6 方向 −1 都衝突（「收／伸」的說法可能不一致），**下次台架要重量 ID 3／6 的方向，用「腳往前／往後」記錄**（`docs/PROJECT_MEMORY.md` §5）。關節角 q 的定義改為跟 URDF 一致（零位＝URDF 零位，膝蓋彎約 85–90°），取代「零點姿勢＝腿接近拉直」（`docs/design/ui_inputs.md` 第八輪）。
- 交付前待補：見 `docs/HANDOVER_GUIDE_zh-TW.md`；文件衝突見 `docs/CONTEXT_INDEX.md` 第 5 節。

## 5. 下一步

**2026-10-04 改為週一直接做 RR 腿（檢查表 `2026-10-05_monday_rr_rl_bench.md`；ID 6 在第 3 部分要斷電）；「單顆 6 號 GUI 拖曳」是否仍要先做，HANDOFF 沒有紀錄，週一開始前問操作員。** 以下為 2026-10-02 晚定的舊順序：
1. 用 GUI 拖曳，實機控制單顆 6 號（`docs/checklists/2026-10-01_hmi_phase2_test.md` 第 3 節；`MOTION` 由操作員執行）。
2. 6 號過了之後，接 1、2、3 號（RR 腿），做一條腿的完整測試。

第 2 步的前提：
- slot 1–3 目前都是 `enabled_in_config` false、`mapping_confirmed` false、限位 null，driver 會拒絕所有命令。要先把 10-01 FD_ONLY 掃描得到的行程內縮成限位，並確認對應與方向，再經操作員核准寫入 `config/motors.json`。
- ID 3 的方向有衝突（見 §4）。
- 三顆同時出力屬於姿勢模式，**還沒實作**，而且依決定，上實機前要先解決「19 秒沒有 FD」的問題。目前的 GUI 可以一顆一顆測。
- **限位做法 A（操作員 2026-10-02）：** 以台架實測為準，把 URDF 限位改成實測行程往內縮餘量，馬達限位用同一組。對照提案見 `docs/design/2026-10-02_urdf_limits_from_bench_proposal.md`。
  - 重要發現：09-29 的「視覺零點」跟 URDF 零位不是同一個姿勢（URDF 零位是膝蓋約彎 90°；ID 3 的視覺零點幾乎在伸到最長的那一端），零點要照 URDF 零位重新量。
  - 推算的方向：ID 1 −1、ID 2 +1、ID 3 +1。ID 6 有方向衝突。
  - 待定：安全餘量（建議 5°）、要改哪一份 URDF。


優先順序由操作員決定；下次開始時先確認要做哪一項，不要從最新計畫檔推定。

1. **操作員：** 確認前後 bus 的 ID 分配後填 `config/motors.json` 的 `bus`（多 bus 實機使用前必做）。
2. **硬體（逐 bus、逐顆，依 `docs/PROJECT_PLAN.md` 的 Gate）：** Gate A／B 由 Claude 執行（長期許可；先確認 fence stamp 有效、沒有馬達承重）：Gate A `motor_backend:=socketcan imu_backend:=mock motor_can_interface:=can0 motor_tx_policy:=RX_ONLY`（09-30 17:35、18:02 跑過兩輪，零 TX、E-stop 通過；閒置馬達不主動回授，`/joint_states` 核對改在 Gate B；再跑用 `docs/checklists/ros_gate_a.sh [秒數] [domain] [介面]`，見 §2.7）→ **Gate B 前先重設 `can0`**（`ip link set can0 down && ip link set can0 type can bitrate 1000000 && ip link set can0 up`，長期許可涵蓋、但不能在 driver 持有介面時做；重設後確認 `can state ERROR-ACTIVE`，有馬達上電時再看 `error-pass` 是否又增加）→ Gate B `FD_ONLY`（操作員先確認沒有馬達承重；預期 FD 回覆會讓 REC 遞減、ID 6 回授進 `/joint_states`）。Gate C `MOTION` 由操作員執行（GUI 選 slot 6、Enable、Raw MIT、小步）；2026-10-01 已備好步驟與中止條件：`docs/checklists/2026-10-01_gate_c_slot6_procedure.md`（準備文件，非證據；尚未執行；限位行為與 Kp×誤差不受 `max_torque` 限制兩點要你先看）。Gate C 同時驗證 §2.6 的 FC keep-alive：Enable 後先不下命令，看 `/motor_status` 的 `feedback_age_sec` 是否維持 < 0.35 秒、`/diagnostics` 的 `tx_rate_hz` 約 5、馬達無異狀；異常就把 `system.yaml` 的 `enable_keepalive_hz` 設 0 並回報。IMU 另用 500 kbps：`imu_backend:=socketcan imu_can_interface:=can0 motor_backend:=mock`。
3. **補方向與零點：** 逐顆 FD-only 手動掃描，用 `--directions` 餵回推算工具；清單見 `docs/checklists/2026-10-01_bench_todo.md`（準備文件，非證據；量到的原始檔另存 `docs/evidence/` 新日期檔）。
4. **個別運轉測試前提：** `mapping_confirmed` 逐顆改 true（實體驗證對應）、填 `direction`／`zero_offset`／`min_position`／`max_position`／`max_velocity`／`max_torque`（除 slot 6 外目前 null，driver 無法驗證動作命令）、`enabled_in_config` 改 true，以及 Gate 各自的當次授權。
5. 安裝並評估 `rmw_zenoh`（apt 有 `ros-lyrical-rmw-zenoh-cpp` 0.10.6；未安裝、未測）。
6. **操作員待辦（權限與安全層）：** 開新 session 確認狀態列（CAN LIVE）、SessionStart 訊息與 `/hooks` 內容；`settings.local.json` 清理與過時 guard 測試已在 §2.5 處理。舊的 harness 遷移計畫 `docs/superpowers/plans/2026-09-28-project-harness-migration.md`（25 個 checkbox 皆未勾選）沒有照做，2026-09-30 改用 §2.5 的改版；是否封存由操作員決定。
7. **正式交付前：** 更新 `docs/HANDOVER_GUIDE_zh-TW.md` 的 Git 歷史敘述與測試位置，重新產生 `SHA256SUMS.txt`。
8. **操作員列出的未完成大項（2026-10-01，口述）：** (1) ROS 2 實機控制 6 號馬達（即 Gate C slot 6，第 2 項；操作員執行）；(2) 馬達零位校準（第 3–4 項；ID 6 零點目前只有 `DERIVED_UNVERIFIED` 提案值）；(3) GUI 重新設計（範圍與需求 `TBD`；現況見 §2.2 GUI 一條）；(4) 馬達與 IMU 的資料更新同步（要同步的是時間戳、發布頻率或其他，`TBD`，需操作員定義；架構上兩個節點各自以主機 RX 時間戳記錄，`docs/PROJECT_PLAN.md` Architecture）。(3)、(4) 尚無設計或實作。**（2026-10-01 傍晚：(3) 第一階段設計＋原型完成，mock／離線，見 §2.9；需求與決定在 `docs/design/ui_inputs.md` 第八輪。）**
9. **GUI 第一階段之後（2026-10-01 傍晚，操作員已同意方向）：** (a) GUI 第二階段：ROS 橋接、即時模式（只對 slot 6 送命令、硬度「軟」Kp 2.9／Kd 1）、20 Hz 保持（`command_hold.py`）、「進階」分頁（Raw MIT 五參數）、12 關節總表、即時曲線、時序與匯流排診斷、命令回顯、操作日誌（`~/dexmart_hmi_logs/` JSON Lines）、3D 建不起來時的降級畫面；(b) 另開 driver 小任務：`/motor_status` 回報 `direction`／`zero_offset`／是否已標定（改 IDL），以及拿掉 `mock E-stop is latched` 的「mock」——兩者都改 driver，經 reviewer；(c) 台架：用「腳往前／往後」重量 ID 3、ID 6 的方向（§4 衝突）；(d) 初步驗收（拖 FR 腳、6 號跟著轉）由操作員在自己的終端機以 `MOTION` 啟動 driver，同時錄 `candump`（含錯誤幀）、操作日誌與截圖。**（2026-10-01 20:25：(a) 已實作、五輪審查「可以合併」、driver 端 FC 失敗補 FD 已修，全部 mock／離線，見 §2.10；下一步＝操作員照 `docs/checklists/2026-10-01_hmi_phase2_test.md` 測試功能（第 3 節 `MOTION` 即 (d)），回答 §2.10 的 7 個待決問題，之後依要求 commit。(b) 的 IDL 回報與 E-stop 文字已於 2026-10-03 完成，見 §6。）**

## 6. 未提交狀態與整合注意事項

- **現況（2026-10-04 深夜）：** 工作樹乾淨（只剩無關的未追蹤 `.playwright-mcp/`，已加進 `.gitignore`）；`bench-2026-10-01` 領先 `origin` 9 個 commit，**未 push**（操作員指示）。下面各條寫的「未 commit」「全部未 commit」都已過時，保留作紀錄；其中引用的 `9b94d14`、`a178a32`、`e876c23`、`6f37632`、`358d87d`、`6a9f916` 在 2026-10-03 拆成獨立 repo 後**已不存在**，撤銷指令不可用；對應的現有 commit：driver FC 失敗補 FD `6cd5904`、HMI 第二階段 `df0cc9e`（`git log --oneline` 查其餘）。文件稽核（2026-10-04 深夜，Sonnet 子代理、唯讀）其餘發現已處理：檢查表 §3 加 `cd` 與 `LEG` 變數、§4 加 ROS 環境與操作員註記、§6 寫明 RL 要改的三處；`REPO_MAP`／`CONTEXT_INDEX`／`HARNESS` 補漏列檔案；`.gitignore` 加 `scratch/`、`.playwright-mcp/`、候選檔。**待操作員：** §2.10 的 7 項設計決定是否已口頭決定；`Robot dog tech file/` 的廠商 PDF（12.9 MB 等 4 份）放 GitHub 的授權；`CLAUDE.md` 的「`settings.local.json` 從 git root `Dexmart/` 載入」已過時（robot_dog 現在自己是 git 根），改 CLAUDE.md 要你同意。

- **2026-10-02 晚 commit（分支 `bench-2026-10-01`，未 push）：** `9b94d14` driver（`enable_motor` 在 FC 送失敗時補送 FD，加 2 個測試）；`a178a32` HMI（`can_control/hmi/` 含 `assets/cra373/`、`tests/test_hmi_*.py`、HMI 設計筆記、截圖、`ui_inputs.md`、HMI 測試步驟、`hmi_clean.sh`）。**還沒 commit：** `docs/HANDOFF.md`、`docs/PROJECT_MEMORY.md`、`docs/CONTEXT_INDEX.md`、`CLAUDE.md`／`CLAUDE_zh-TW.md`、`.claude/agents/`（`pm.md`、`ui-designer.md` 修改，`acceptance.md` 新增）、`docs/HARNESS.md`、`docs/REPO_MAP.md`、`docs/acceptance/`、`docs/design/2026-10-02_*.md`、`docs/checklists/2026-10-02_bench_day_plan.md`；這些晚於這兩個 commit 改過的檔也一樣（例如 `2026-10-01_hmi_phase2_test.md`）。
- **`/motor_status` 標定欄位與 E-stop 文字（2026-10-03；mock／離線；未 commit）：** `MotorStatus.idl` 尾端新增 `frame_active`、`direction`（int8，未設＝0）、`zero_offset`、`mapping_confirmed`；`motor_node._motor_status` 填入；`panel_safety.py`、`motor_manager.py`（兩處）、`sim_source.py`、`mock_source.py` 的 `mock E-stop is latched` 改為 `software E-stop is latched`（與 `motor_runtime.py` 一致）。測試 `tests/test_ros_nodes_mock.py` +1、E-stop 測試加驗 set_command 回覆文字。`reviewer`（Opus）「可以合併」。**IDL 已改，要 `colcon build` 才生效；本機 `ros2_ws/build` 是舊目錄名 `中研院機器狗` 建的，CMakeCache 路徑不符會失敗，我改建到 session scratchpad 驗證，操作員要用的 workspace 需自行清掉 `build/`、`install/` 重建（未動）。** **GUI 已讀新欄位（2026-10-03；mock／離線；`reviewer` 已審、🟡 已修）：** `motor_from_msg` 讀四個欄位，`MotorView.frame_active`／`calibrated` 來自 `frame_active`，未啟用時 `direction`／`zero_offset` 為 `None`；`pose.py` 的 `to_p`／`to_q` 在 `frame_active` 時恆等（避免轉第二次：direction −1、zero_offset 0.5、q 0.2 若再轉會送 0.3，正確 raw 是 0.3）；單顆模式在 `frame_active` 時隱藏「原始座標，未標定」chip（3D 視圖的「原始座標未標定」badge 未依 `frame_active` 切換，偏保守）。driver 的 joint q 與 URDF q 是否一致仍 `UNKNOWN`（零位定義見 §5 限位做法 A）。姿勢模式仍只開放 MOCK（`POSE_SOURCES`），ROS 路徑還卡「Gate C2 19 秒沒有 FD」台架重現。
- **姿勢模式 mock 版完成（2026-10-03；全部 mock／離線；未 commit）：** 設計見設計筆記 §18、決定見 `docs/design/2026-10-02_pose_mode_decisions.md`。`reviewer` 兩輪：第一輪「需要修改」（🔴 進入後沒有把目標設成實際，第一次送出會往舊預覽值移動；🟡 確認後不再檢查參與條件、缺 `mapping_confirmed`），已修並加測試，mutation 會失敗；第二輪「可以合併」。檢查：venv 342 passed／4 skipped；sourced 355 passed；截圖 40 張存入 `docs/design/screens/`，深色比對全為 `None`。`live.py` 只多 5 行（互斥掛鉤）。**只在 MOCK 開放；連 ROS 時停用**（`/motor_status` 沒有標定與 `mapping_confirmed`，IDL 要改；Gate C2 的 19 秒問題未解）。MOCK 標定值是虛構的。reviewer 留的 🟢 沒修：參與關節進入時沒有回授就沿用舊目標、pending 一開始含全部成員（多送 Disable，方向安全）。
- **姿勢模式在 ROS 下可由操作員明確開啟（2026-10-03；mock／離線；未硬體驗證）：** GUI 加 `--ros --allow-pose-ros`（預設關；沒帶旗標時 ROS 仍停用，`--mock` 不受影響）。開啟後：只有 driver 回報 `frame_active` 且 commissioned 的關節參與（目前只有 6 號符合，其餘 `UNKNOWN`）；confirm／送出／Enable 回覆／每個 tick 都要 `/motor_status` 回報出力模式（policy 為 `MOTION`）且 `tx_authorized`（`FD_ONLY` 也會讓 `tx_authorized` 為真，所以不能只看它；GUI 只讀不設 TX policy），條件中途消失就全部 Disable；姿勢列固定顯示警語（F12／Disable 在 Gate C2 未解時可能不會立即放力，以實體急停為準）。`reviewer` 一輪「需要修改」的 4 個 🟡 已修。**命名阻塞項 Gate C2「最後一個 MIT 之後 19 秒沒有 FD」未解除**，操作員 2026-10-02 的前提（先在 6 號台架重現並解決）改由旗標由操作員自負；真正出力仍需操作員在自己的終端機以 `MOTION` 啟動 driver。
- **週一台架軟體準備（2026-10-04；全部 mock／離線；未 commit，未 push）：** 操作員目標：週一 GUI 依序動 RR 腿（ID 1／2／3），URDF 模擬提限位，週一與實機比對校準；RL 腿（ID 7／8／9）備同一套流程。決定：腿對應不變（4–6＝FR、7–9＝RL；操作員說的「456 左後」是口誤）；先單顆、三顆姿勢模式等 19 秒問題；限位每端內縮 5°（建議值）。
  - **19 秒問題（Gate C2）離線根因候選（P-32）：** `snapshots()`／`joint_feedback()` 的 `mark_stale_motors` 清掉 `requested_enable` 卻不送 FD，排程器之後跳過該馬達。mock 相位掃描 1240 組：修前 66 組永遠不送 FD，修後 0 組。修法 `motor_runtime.py` `_armed`＋`_send_owed_fd_locked`（走訪 `_armed`，不看 slot，改對應也不漏；bus 不健康時不送，恢復後補送；失敗進 `_fd_pending`）。`tests/test_hold_release_timeout.py` +9。`reviewer`：A 部分可以合併，🟡（改對應漏送、bus 恢復後才釋放扭力的時間點）已修並加測試。**注意：bus 不是 ERROR-ACTIVE 時 driver 互鎖不送 FD（`motor_runtime.py` 的 `_transmit_ready`；ERROR-PASSIVE 的控制器本身仍能送幀，只有 BUS-OFF 真的送不出去），恢復後才補送，負載中的關節會在那一刻失去扭力。匯流排安靜時 REC 停在 255 不會下降（§2.7），「恢復」可能永遠不來，這段期間連關機 FD 也送不出，只有實體急停能讓馬達放掉扭力；這是原本就有的限制，是否在 ERROR-PASSIVE 放行 FD 需操作員決定（未做）。** **Gate C2 命名阻塞項沒有解除**：兩個假設都只是 mock／離線，實機重現（週一台架清單第 4 部分）仍未做。
  - **URDF 模擬限位（`can_control/urdf_limits.py`、`config/motors.urdf_limits_proposal.json`、`docs/design/2026-10-04_urdf_sim_limits.md`）：** 點雲碰撞代理，提案 hip ±85°、thigh −50°～+40°、calf −30°～+57°（RR 與 RL 相同）。`PROVISIONAL`。**弱點：機身–大腿在零位就接觸，點雲分不出結構接觸與穿入，這一對不檢查（`unchecked_pairs`），所以 hip／thigh 沒有大腿對機身的檢查；相鄰連桿與格點之間的姿勢也沒檢查。** 沒有模擬地面。沒有寫 `config/motors.json`，沒有改 URDF。
  - **站立姿勢改版（2026-10-04 晚；mock／離線；`reviewer` 一輪「需要修改」：3 個 🟡 已修——sim-only 候選未檢查站立點在限位內、提案檔沒有站立角度時擷取鈕仍可按且會清掉舊資料、一處舊「零位」文字；加比對 session 與提案檔站立角度、`propose_leg` 站立點須嚴格在限位內，並補非零站立角度、direction ±1 的測試；**這些修正沒有再請 `reviewer` 複審**）：** 操作員要求週一把腿手擺成站立、與模擬站立角度比對再修正，且之後要送 Isaac Sim 訓練。`urdf_limits.py` 新增 `STAND_DEG`（目前 hip 0°、thigh 0°、calf 0°，即 URDF 零位）與 `stand_report`；提案檔每條腿多 `stand` 區塊與每關節 `stand_q_rad`，限位盒改成「包含站立姿勢」（目前站立＝零位，所以限位數字沒變，RR 1226、RL 1289 個被標記姿勢也沒變）。`calibrate.py` 的參考姿勢從「零位」改成「站立姿勢」：`zero_p`→`ref_p`、新增 `ref_q`、`zero_offset ＝ ref_p − direction × ref_q`、schema 2、旗標改名；GUI 頁、`leg_candidate.py`、測試、檢查表、設計筆記同步（細節 `docs/design/2026-10-01_hmi_phase2_note.md` §19.2、`docs/design/2026-10-04_urdf_sim_limits.md` §6）。**我犯過一個錯：** 第一次用 `*_foot` frame 當腳底推站姿，得到大腿 −75°／小腿 +20°，違反上面 §2 已記載的「`*_foot` frame 不在腳掌上」；改用腳掌網格最低點重算，URDF 零位本身就是站立（腳底在大腿關節軸正下方 8 mm 內、低 0.292 m、膝蓋朝後彎約 90°）。**零點準確度＝手擺姿勢與站立角度的吻合度；沒算重心、力矩、地面。**
  - **校準與候選設定：** GUI 新頁「校準」（唯讀：擷取站立姿勢、量方向、記錄行程、存檔；不送任何東西）＋ `can_control/hmi/calibrate.py`＋ `can_control/leg_candidate.py`（輸出 `config/motors.<LEG>_candidate.json`＋notes，不寫 `motors.json`、不覆寫既有檔）。防呆：session 記 backend／interface，非 SOCKETCAN 的資料不能成為候選，來源換了就清掉先前擷取；方向沒實測、行程沒掃或只用模擬值時拒絕 `--enable`／`--mapping-confirmed`；速度／力矩／Kp／Kd 上限只是從 slot 6 複製的提案值，notes 按欄位標示。`reviewer` 兩輪：工具一輪「需要修改」（已修）、GUI 一輪「需要修改」🔴（MOCK 資料可改標 SOCKETCAN，已修＋測試）。
  - **週一步驟：** `docs/checklists/2026-10-05_monday_rr_rl_bench.md`（`hmi_clean.sh` 可帶 `--allow-pose-ros`）。操作員執行所有 `MOTION`／Enable／MIT。
  - **檢查（mock／離線）：** venv `python3` 423 passed、6 skipped；sourced workspace＋`/usr/bin/python3` 439 passed（ROS_DOMAIN_ID 87；注意 sourced 環境下 `PYTHONPATH` 要附加 `:$PWD`，直接設 `PYTHONPATH=.` 會蓋掉 ROS 路徑、`rclpy` 匯入失敗而整批 skip）。`tests/test_hmi_pose_app.py::test_page_change_and_close_release_pose_mode` 在兩個 agent 同時跑時失敗過一次，單獨連跑 3 次通過，根因未查（負載下的時序，推測）。fence stamp 隨 `tests/` 全綠更新。
  - **未驗證：** 全部實機行為；URDF 站立姿勢（＝零位 0／0／0）與實機站姿是否相同（`UNKNOWN`）；ID 3 方向衝突；RR 方向推算值（hip −1、thigh +1、calf +1）；校準頁在真 driver、筆電螢幕上的樣子（只有 mock 截圖 `docs/design/screens/cal_*.png`）；1280×720 最壞情況（急停橫幅＋日誌橫幅＋提示列同時出現）。
  - **審查留下的 🟢 未做：** 有危險提示時仍可按「擷取站立姿勢」「量方向」；底部回覆列的絕對路徑在 1280 寬被截斷；橙色提示列沒有圖示；MOCK 來源晶片為中性色。
  - **複審與修正（2026-10-04 夜；mock／離線）：** `reviewer` 複審 TX 修改（`1666184`）：程式無 🔴／🟡，文件修正見 `379a079`（P-32 前提：驅動器須在最後約 0.35 s 停止回覆 MIT，假設才成立，週一用 `candump` 看 0x16 是否跟在每個 MIT 之後；ERROR-PASSIVE 說法更正）。複審校準頁：無 🔴；🟡 已修——`vcan`／`vxcan`（含多 bus 字串 `front=can0,rear=vcan1`、空 interface）不再算台架資料、json 數值檢查有限性；🟢 已修：危險提示時禁止擷取／量方向、`.notes.json` 與 `urdf_limits --out` 防覆寫（**重新產生提案前要先移走舊檔**）、換來源 reset 的 notice、缺關節訊息與 `KeyError`、MOCK 來源晶片 caution 色。測試：venv 468 passed、4 skipped（sourced 環境上一輪 476 passed，多 bus 修正後尚未重跑）。**已決定（2026-10-04 夜，操作員外出前批覆）：(1) 選 A，`--enable` 改逐關節＋`--confirm-copied-limits`，已實作（下一條）；(2) ERROR-PASSIVE 不放行 FD，只記在檢查表 §4。** 原文：(1) `leg_candidate --enable` 目前一次套用整條腿，且複製自 slot 6 的速度／力矩／Kp／Kd 不算 blocker（建議改逐關節＋額外確認旗標）；(2) ERROR-PASSIVE 時是否放行 FD（REC 卡 255 時關機 FD 也送不出）。🟢 未做：`leg_candidate` 不檢查提案檔數值有限性、`calib_notice` 不分腿、FD 出現延遲測試。
  - **週一前清單處理（2026-10-04 夜；全部 mock／離線；操作員外出，事前核准：重建 `ros2_ws`、`--enable` 選 A、ERROR-PASSIVE 不改、不 push）：**
    - `leg_candidate --enable` 改逐關節點名（`--enable RR_calf …`）：必須同時 `--mapping-confirmed`；被點名關節有從 slot 6 複製的欄位時須加 `--confirm-copied-limits`；未知關節名、`None`／`str`／`bool`／`int` 的 `enable` 拒絕；`--enable` 重複給會累加；提案檔 `stand_q_rad`、`proposed_q_limit_rad` 非有限值拒絕；notes 新增 `copied_limit_fields`、`enabled_by_operator_flag`、`copied_limits_confirmed`（只標被點名的關節）。`--mapping-confirmed` 仍是整條腿：任何一顆有 blocker 旗標就整條被拒（刻意保留，已寫進檢查表）。`reviewer`：🟡×5 已修（半狀態「enabled 但 mapping 未確認」、`copied_limits_confirmed` 沒看是否點名、多 bus 測試漏 `front=vcan0,rear=can1`、一個測試其實沒測到 bench 判斷、docstring 與行為不符），🟢 大多已修；**修正後沒有再請 reviewer 複審**。用 `ip link add … type vcan` 建出自訂名稱的虛擬介面仍會被 `is_bench_source` 當成台架（只看名稱；改看 `bitrate`／`operstate` 要動 GUI 存檔，週一後）。
    - 週一檢查表修正：§3 的 `tee` 會覆寫 FD_ONLY 那次的 `launch.log`（改成每顆一個帶關節名的新資料夾、`tee -a`、候選檔留底）、ID 6 要斷電、先照 FD-only §7 結束、`mv -n` 加時間戳、`pkill` 要在第四個終端機、失敗時先 `/motor/e_stop` 再 `cansend` FD（讀碼推論，未實測）、ERROR-PASSIVE 警語、重建指令用括號。`ros2_ws` 已重建（exit 0，`MotorStatus` 有 `frame_active`／`direction`／`zero_offset`／`mapping_confirmed`）；先前「install 搜不到 `frame_active`」是 `grep -r` 不跟隨符號連結造成的誤判，要用 `grep -R`。
    - 補測試：`/diagnostics` 在真實 backend 下 `RX ERROR`→ERROR、`ERROR-PASSIVE`→WARN、`ERROR-ACTIVE`→OK（2026-09-30 審查 #9 原本只做 `py_compile`）。`tests/test_hmi_pose_app.py` 的 `_hold` 由固定等 0.2 s 改為輪詢（全套跑時失敗一次、單獨重跑 3 次都過，判定為負載下的時序問題；這也可能就是 10-02 那次「名稱沒記到的 1 failed」，**未證實**）。
    - 測試（mock／離線）：sourced＋`/usr/bin/python3` 486 passed（`60f9c83` 之後；之後只動了 `leg_candidate` 與兩個測試檔，`test_ros_nodes_mock.py` 單跑 14 passed）；venv 全套 473 passed、1 failed（上述時序測試，已修並單檔 18 passed）、4 skipped；校準相關 116 passed。
    - **`reviewer` 對 CAN guard（`.claude/hooks/can_guard.py`）的探測，全部是字串判定，沒送任何 CAN；🔴 三組與 🟡 已於同晚依操作員要求修正，並經 `reviewer` 第二輪複審：複審找到我第一次修正引入的回歸（反斜線換行在註解或 quoted heredoc 內不會接行，卻被先接起來而放行 FC；已改成兩種讀法都判、取較嚴）與沒關乾淨的幾類（絕對路徑 `/usr/bin/cansend` 在字串裡、`cat F | bash`／`< F bash`／`bash 0< F`、引號內的 `#` 與 key 跳脫、`gh alias set --shell`、引號或變數拼出的服務名），這些也已修並補測試；`gh` 不再列入純提及工具。**driver 現在自己檢查 fence stamp**（`MotorDriverNode` 的 socketcan 分支，沒有有效 stamp 就拒絕啟動；`motor_node.py` 在 stamp 摘要內，改動後 fence 測試已重跑、stamp 已更新）——任何終端機啟動 socketcan driver 前都要先過 fence 測試（週一檢查表第 0 部分已有這步）。修正內容與仍未修的缺口見 `docs/HARNESS.md` Known limits。**第三輪複審（同晚）找到第二輪修正的回歸與沒關乾淨的類別，也已修並補測試（2026-10-04 夜，細節見 `docs/HARNESS.md` Known limits）：** 註解剝除遇 `\"` 或單引號會讓 `#` 後面的真 `motor_tx_policy` key 消失（改成引號狀態不可信時保留該行）；pytest `-k` 豁免只要命令裡有 pytest 字樣就生效（改成 pytest 必須是命令本身）；接行判斷沒看註解與 quoted heredoc（改 `join_continuations`，原文也一併判）；無法讀到程式文字的 shell／Python 一律 `ask`（`head F | bash`、`bash -c "$(…)"`、`eval`、`bash <(…)`、`/dev/stdin`、前置重導向、同一命令才寫出的腳本、`setsid`／`busybox`／`find -exec` 後面的 shell…）；腳本每個命令只讀一次（自我呼叫 20 次的腳本原本 71 s，現在秒內）、深度 >6 或檔案 >40 改 `ask`；`git -c`／前置 `VAR=`／`man -P`／`apt -o`／`dpkg --pre-invoke` 撤銷「只提及」豁免；Python 原始碼同時出現傳送工具名稱與執行命令的呼叫就 deny。`tests/conftest.py`：只跑部分 fence 測試（`--collect-only`、單一 node id）不再寫 stamp；`MotorDriverNode` 的 stamp 失敗改丟 `MotorRuntimeError`。Gate A/B 腳本改直接寫 `/usr/bin/python3`（命令名來自變數會被 guard 擋）。**已知仍會誤問或漏的：** `eval "$(…)"`／`bash -c "$(…)"` 一律 ask（含無害的 `eval "$(dircolors)"`）；`pytest -k cansend`（裸字）仍被擋；通用 launcher 清單只涵蓋「命令名之後出現 shell 名稱」，遠端或自組字串仍是 Known gaps。測試（mock／離線）：`.claude/hooks` 全過、venv 全套（含 hooks）865 passed／4 skipped、sourced 環境 495 passed；**第四輪複審（同晚，只看第三輪改動）找到第三輪引入的回歸，已修：** `<<3`（算術位移）被當 here-document 吃掉後面的行；無終止行的 `<<EOF` 字樣（`echo "<<EOF"`、commit message、註解）現在不再剝除後面的行；continuation 接行成本改回線性並加 2 MB 總量上限；`sed -i 's/python3/bash/'`、`xargs grep bash` 不再當成 shell；`$(…)` 當命令名改 `ask`；`read_text` 限讀 1 MB；`tests/conftest.py` 改與另一次完整收集比對，只跑每個函式的一個參數不再寫 stamp。另有一批構造出來的繞過（`|&`、`bash < <(…)`、`/dev/./stdin`、`curl -o` 後執行、`$'\\''`、`git config core.pager`…）**刻意不修**，已列在 `docs/HARNESS.md` Known limits。**停損：guard 不再開審查**，除非實際使用發現誤擋或漏擋；測試（mock／離線）venv 全套含 hooks 880 passed／4 skipped、sourced 496 passed，stamp 已重新產生。以下是修正前的發現：** 🔴 一般寫法的 FC 不被判定：`(cansend can0 006#…FC)`、`bash -lc "cansend …FC"`、`sh -ec`、`bash <<< "…"`、`eval`、`env -S`、`script -qc`／`flock -c`／`watch`／`ssh`／`busybox sh -c`（tokenizer 只認首字等於 `cansend`）；`. file.sh` 與 `bash < file.sh` 不掃檔案內容；params 檔把 `motor_tx_policy` 值換行或用 YAML anchor、`ros2 service call motor/enable`（相對名稱）、`-r 1`、`topic pub motor_commands`（無斜線）在「can0 被鎖」狀態下不判定。🟡 自寫的 launch `.py`／`.launch.xml` 不被讀、`canplayer` 多個 `-I`、`motor_backend:=socket"can"` 跳過 fence stamp（driver 本身不查 stamp）、刻意混淆（`$'cansend'`、變數拼接）。🟢 誤擋：含 MOTION 字樣的 heredoc 文字（連文件編輯的 inline Python 也被擋）、`canplayer -h 2>&1`。「None」代表 guard 不判定、交給 auto mode 分類器，不等於放行。**週一 MOTION driver 佔著 `can0` 時 Claude 的 session 不得呼叫任何 `/motor/*` 或 `motor_commands`。** 建議修法（待操作員決定）：`decide_bash` 加兜底（命令文字出現 `cansend` 等字樣卻沒被任何已檢查單元消化就 deny）、`source`／`.` 與 `<` 重導向都掃檔案、`MOTION_IN_CONFIG` 跨行、driver 在 socketcan 啟動時自己呼叫 `fence_stamp.stamp_status()`。
- **（舊紀錄，已被上一條取代）暫停（2026-10-02 晚，操作員關 session）：** 姿勢模式 mock 版的 `ui-designer` 在截圖第二輪時被停下。**程式是半成品、未經主 session 測試、未審。**
  - 改到的檔案：`can_control/hmi/app.py`、`live.py`（**提交路徑**，必須審）、`model.py`、`screens.py`、`sim_source.py`、`docs/design/2026-10-01_hmi_phase2_note.md`。
  - 新增的檔案：`can_control/hmi/pose.py`、`poses.py`、`tests/test_hmi_pose.py`、`tests/test_hmi_pose_app.py`。
  - 基準是 commit `a178a32`：`git diff a178a32 -- can_control/hmi` 就是姿勢模式的全部改動。
  - 要撤掉：`git checkout a178a32 -- can_control/hmi docs/design/2026-10-01_hmi_phase2_note.md`，再刪掉上面 4 個新檔。這會丟掉改動，先確認再做。
  - 下一步：跑兩個環境的測試，讀回截圖（scratchpad 的 `pose_shots/` 是暫存，關 session 後可能不在），送 `reviewer`，特別看 `live.py` 的 diff。
- **（原紀錄）進行中（2026-10-02 晚）：** 姿勢模式 mock 版由 `ui-designer` 實作中（只限 MOCK；ROS 下停用，要等「19 秒沒有 FD」的問題解決），完成後要送 `reviewer`。台架日步驟：`docs/checklists/2026-10-02_bench_day_plan.md`，分 6 號拖曳、19 秒問題重現（用 `pkill -KILL` 強制結束 GUI，看 0.35 s 內有沒有 FD）、RR 腿零點／方向／擋塊量測、RR 腿逐顆出力。

- **2026-10-01 已 commit（分支 `bench-2026-10-01`，從 `master` 切出，未 push、未合併回 `master`）：** harness＋fence（`e876c23`）、driver＋離線測試（`6f37632`）、GUI（`358d87d`）、`config/motors.json`（`6a9f916`）、文件（下一個 commit）、證據（最後一個 commit；`2026-10-01_ros_gate_c3_*` 當時還在錄，之後另 commit）。**沒有 commit：** `scratch/`、`docs/機器狗馬達數據/`（與 evidence 內 PELB 重複）、上層 `Dexmart/` 的 `CLAUDE.md`／`README.md` 與四足無關的資料夾。下面幾條「全部未 commit」的敘述是 commit 之前寫的，已過時。
- **2026-10-01 傍晚之後未 commit（§2.9）：** 新增 `can_control/hmi/`（**要連 `assets/cra373/` 一起 stage**，否則 `tests/test_hmi_urdf.py` 會照設計失敗；`__pycache__/` 不要）、`tests/test_hmi_urdf.py`、`docs/design/2026-10-01_hmi_design_note.md`、`docs/design/screens/`；修改 `docs/design/ui_inputs.md`、`docs/HANDOFF.md`、`docs/PROJECT_MEMORY.md`、`CLAUDE.md`、`CLAUDE_zh-TW.md`、`.claude/agents/pm.md`、`.claude/agents/ui-designer.md`。上層 `Dexmart/CLAUDE.md`（不在 git）也改了兩行。
- **2026-10-02 追加未 commit（§2.10 最後一條）：** `can_control/hmi/`（`app.py`、`charts.py`、`screens.py` 等，皆未追蹤檔）、`tests/test_hmi_app.py`、新檔 `tests/test_hmi_imu.py`、`docs/design/2026-10-01_hmi_phase2_note.md`（§7 更正、§15.5）、`docs/design/screens/p2_*.png`（24 張）、`docs/checklists/2026-10-01_hmi_phase2_test.md`。跟 §2.10 的 HMI 同一批 commit。
- **2026-10-01 晚追加未 commit（§2.10）：** `can_control/hmi/` 新增 9 檔、改 3 檔；`tests/test_hmi_app.py`、`test_hmi_live.py`、`test_hmi_oplog.py`；`tests/test_hold_release_timeout.py`（加 2 個測試）；`can_control/ros2/motor_runtime.py`（`enable_motor` 的 except 分支，TX path）；`docs/design/2026-10-01_hmi_phase2_note.md`、`docs/design/screens/p2_*.png`；`docs/checklists/hmi_clean.sh`、`docs/checklists/2026-10-01_hmi_phase2_test.md`。`motor_runtime.py` 建議跟 HMI 分開 commit（driver 一批）。等操作員要求再 commit。

- 全部未 commit：`config/motors.json`、docs、程式、`tests/`、`.claude/hooks/`；`~/claude-harness` 是另一個本機 git repo，也有未 commit 變更。只 stage 明確路徑，不在 `Dexmart/` 用 `git add .`／`-A`；未經要求不 push。`tests/` 用 `git add tests/*.py tests/conftest.py`（不要 `tests/`，避免 `__pycache__`；`tests/fixtures/gate_a_mock/` 是空目錄）。
- Harness 改版（§2.5）未 commit：`.claude/hooks/can_guard.py`、`test_can_guard.py`、`test_can_guard_paths.py`、`session_context.py`、`.claude/settings.json`、`can_control/fence_stamp.py`、`tests/conftest.py`、`tests/test_tx_policy_fence.py`。`scratch/guard_stage/`（部署暫存與舊版備份）不要 commit；`~/claude-harness-v2` 不是 git repo。
- `tests/conftest.py`、`tests/test_tx_policy_fence.py` 匯入 `can_control/fence_stamp.py`（harness session 2026-09-30 16:00 新增）：若 `tests/` 進 commit 而 `fence_stamp.py` 不進，conftest ImportError → 0 個測試可收集。兩者同一批或 harness 先進。
- §2.6 這批（2026-09-30 晚）：`can_control/ros2/motor_runtime.py`、`multibus_runtime.py`、`motor_node.py`、`imu_node.py`、`ros2_ws/src/dexmart_bringup/launch/system.launch.py`、`config/system.yaml`、`setup.cfg`、`tests/test_enable_keepalive.py`、`tests/test_scheduler_isolation.py`、`tests/test_ros_nodes_mock.py`、`tests/test_velocity_limits.py`（改 1 處）、`docs/reviews/2026-09-30_ros2_gap_review.md`，以及 `docs/`、`CLAUDE*.md`、`README.md` 的對應段落。建議與 `tests/`、`fence_stamp.py` 同一批。
- `docs/機器狗馬達數據/motor{2,3,6,8,9,10}.PELB` 與 `docs/evidence/2026-09-30_A_HMI_export_ID*.PELB` 逐 byte 相同（`cmp`，F7）：擇一進版控，建議只進 `docs/evidence/`。
- 與四足無關的未追蹤資料夾（`JIRA reports/`、`knowledge_base/`、`mit_sdk/`、`tech file/`、`日誌週誌/`、`機器人手臂/`、`README.md`）不要 commit；`logback-claude` 用途不明（內容為憑證檔案相關個人指令，未檢視其對應檔案），不建議 commit，也未記錄其內容。
- 沙箱內 `git status` 多出的 `.bashrc`、`.gitconfig` 等 0 位元組項目是掩蔽掛載點，只存在於沙箱視圖，不要 stage（P-9）。
- `SHA256SUMS.txt` 已與實際檔案不符（未重產，依 P-5）。

## 7. 授權狀態

**長期許可（操作員 2026-09-30，只涵蓋不會讓馬達運轉的操作）：** 讀取與監聽、送 FD 與 SDO 讀取請求（guard 逐 frame 檢查）、CAN 介面設定（只限 CAN 介面）、以 `RX_ONLY`／`FD_ONLY` 執行 ROS driver（Gate A／B）。**仍需操作員另行、當次明確授權，並由操作員執行：** `MOTION`、馬達 enable／動作、Set Zero、drive 參數／EEPROM 寫入、多馬達同時致能，以及其他可能讓馬達運轉或出力的訊號。2026-09-24 的手動 bench 測試（FC／FD、週期 MIT 速度命令、HI14 RX-only）是當次授權，不延續。

## 8. 更新規則（摘要；完整規則在 `CLAUDE.md`「Maintaining context」）

- 目標、阻塞或驗證狀態改變時，當下更新本檔，不等結束才寫。
- 交接時記錄：本次變更、實際跑過的檢查與結果（標明類別）、剩餘工作、下一個具體動作。
- 被取代的結論不刪除：在 `docs/PROJECT_MEMORY.md` 的「被取代的結論」註明由什麼取代與原因。
- 本檔只保留目前狀態；舊 session 紀錄不累積在此（需追溯用 `git log`）。
