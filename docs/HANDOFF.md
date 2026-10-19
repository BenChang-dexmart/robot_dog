# 當前工作與交接（Handoff）

**最後更新：2026-10-19（新增「2026-10-19 藍牙手把控制」段；§0 起為 10-18 晚以前的狀態）。** 這份是易變狀態：使用前先核對日期與 `git status`。2026-09-29 到 2026-10-15 的完整過程紀錄原文封存在 `docs/archive/HANDOFF_2026-09-29_to_2026-10-15.md`，需要追溯時看那裡與 `git log`。硬體結果與 Verified/Unverified 矩陣在 `docs/progress/` 與 `docs/evidence/`；架構與 Gate 在 `docs/PROJECT_PLAN.md`；被取代的結論在 `docs/PROJECT_MEMORY.md`。其他文件（`PROJECT_MEMORY`、`docs/evidence/`、`docs/checklists/`、`docs/design/`）引用的舊章節（§2.x、§3 Gate C2、§5 日期條目、§6）指的是封存檔。

## 2026-10-19 藍牙手把控制（新工作線 `/data/Dexmart/bluetooth-motor`）

**目標（操作員 2026-10-19）：** 用 BTEAM 藍牙手把經 ROS 2 控制馬達。短期 1 顆（motor_id 6，操作員：「無連桿」），長期 12 顆（操作方式 `TBD`）。
- 獨立本地 git repo，未 push。設計 `docs/superpowers/specs/2026-10-19-joystick-teleop-design.md`，計畫 `docs/superpowers/plans/2026-10-19-joystick-teleop.md`，使用與台架步驟見該 repo `README.md`。
- 架構：`joy_node` → `joystick_teleop`（新）→ `/motor_commands`（POSITION）→ 本 repo 的 `dexmart_motor_driver`（**未修改**，`motor_protocol` cia402）。teleop 不 enable、不送 POSITION 以外的模式；左搖桿上下增量移動目標（滿桿 0.5 rad/s），目標最多領先回授 0.15 rad；B 鍵呼叫 `/motor/e_stop`，解鎖只由操作員；`/joy` 逾時 0.3 s 停發（driver `hold`）。
- 設定檔在 bluetooth-motor，以 `joint_config_path` 傳給 driver，**本 repo 的 `config/motors.json` 沒動**：`motors_motor6.json`（實機用，只啟用 slot 6 FR_calf，`direction`／`zero_offset`／限位／`cia402_inc_*` 為 null、`mapping_confirmed` false，driver 會拒絕 enable）；`motors_mock.json`（假值 ±1.0 rad，launch 在 backend 非 mock 時拒絕載入）。
- 手把（硬體，唯讀，操作員操作）：接收器在本機為 `/dev/input/js0`，SDL 名稱「Xbox Wireless Controller」（同日另一次為「ZhiXu Gamepad」）。左搖桿上下 = axis 1（上推 +1.0），**B = button 0**、A = 1、LB = 4（A／B 與標準 Xbox 相反）。
- 檢查（全部 mock／離線，沒有硬體、沒有 CAN）：pytest 22 passed；`scripts/mock_e2e.sh`（mock driver）exit 0：推桿目標 0.77→1.14、FR_calf 回授 0.99、停發 `/joy` 進 JOY_LOST、按 B 後 `estop_latched: True`。最後審查 4 個重要問題已修（各有先失敗的測試）；4 個次要問題延後（見該 repo 歷史）。
- 本機環境：**本 repo 的 `ros2_ws/install` 已失效**（10-04 build，symlink 指向 `/home/ben.chang@dexmart.local/…`，`dexmart_msgs` 無法 import、`can_control` 找不到）。bluetooth-motor 另在 `bluetooth-motor/underlay/` 從本 repo `ros2_ws/src` build 一份（本 repo 檔案未動）。是否重 build 本 repo 的 install 由操作員決定。系統 python 以 `pip --user` 裝了 `python-can` 4.6.1（操作員同意）。
- motor_id 6 是桌上那顆（§6 的桌上 node 6），無機構限制、無連桿（操作員 2026-10-19）。依操作員決定，`motors_motor6.json` 已填 direction 1、zero_offset 0、`cia402_inc_at_mit_zero` 90000、`cia402_inc_sign` 1（實測 ≈90002／+1，`docs/evidence/2026-10-16_node6_mit_p_vs_cia402_inc.md`）。限位定為「測試當下位置 ±0.52 rad（±30°）」，要上機讀位置後才填，目前為 null，`mapping_confirmed` 仍為 false。
- `UNVERIFIED`／`UNKNOWN`：teleop 從未接實機；cia402 實機追蹤誤差是否在 0.15 rad 領先量內；JOY_LOST 後恢復時 driver step 參考值（上次送出的目標）與回授差太大會拒絕命令；手把關機但接收器仍插著時 `joy_node` 回報最後值或中立值——若是最後值且搖桿正推著，目標會持續增加直到 driver 限位（操作員 10-19 決定：先上機實測再決定是否加 deadman 鍵）。
- **motor 6 位置與限位（2026-10-19 約 13:41，硬體，`FD_ONLY`）：** SOULDE USB2CAN 序號 397E35543035 通道 1（bridge `--tx --no-auto-preop` 由操作員啟動，`vcan01`）；statusword 0x0140（switch_on_disabled）；6064h = 135189 inc，p = 1.5774 rad（讀三次相同）；`candump` 只見 SDO upload（0x40，6041h／6064h，另對 601–60C 無回應的 ID）。操作員把 `motors_motor6.json` FR_calf 限位填 1.0574／2.0974（p±0.52）並設 `mapping_confirmed` true。重新上電後要重讀 p。bluetooth-motor 私有 underlay 改為 `--symlink-install`（複製安裝時 fence stamp 找不到 robot_dog 檔案，driver 拒絕 socketcan）。
- **桌上實測（2026-10-19 約 14:00–14:30，硬體，操作員執行可出力部分）：** motor 6 以 MOTION、cia402 由手把控制可動。操作員為桌上無連桿狀態把限位放寬到 ±3.2（`mit_p_max` 上限）、`max_velocity` 2.0，profile 參數放在 bluetooth-motor `config/driver_motor6.yaml`（`params_file`）；**裝機構前要改回真實限位**。停頓原因：safe poll 開著時 driver 每輪也輪詢不存在的 ID 1–5、7–12，每顆卡到逾時；enable 後要關 poll。B 急停：0.5 rad/s 轉動中按下即停。推著搖桿關手把：`js0` 消失、`/joy` 停送，0.3 s 內 JOY_LOST，馬達多走約 0.13 rad 後停；這支手把不需要 deadman 鍵（換手把要重測）。連續旋轉不支援（cia402 只有 POSITION，限位不能超過 ±3.2）。
- **下一步：** 待操作員決定（候選：桌上多顆一條腿、RViz 顯示、rosbag 量延遲與停頓）。

## 0. 2026-10-16 先看這裡：CiA402（CAN）控制

**10-16 收尾（最新，以本段為準；下面較早的段落部分已過時，例如「ROS driver 沒有 CiA402 路徑」「mit_hmi 未 commit」）：**
- Commit（未 push，分支 `bench-2026-10-01`）：`04ccf88`（CiA402 runtime、`motor_protocol` 預設 cia402、橋接 DLC 0–8＋auto Pre-op、motors.json cia402 欄位、證據）、`f81adc8`（CiA402 下 Disable／E-stop／Enable 回覆改用 controlword 用語；GUI 判斷「未送出」同時認 `FD 未送出` 與 `Disable not sent`；說明書 5.8）。mit_hmi `e48778a`。
- 審查：runtime 重作（停止重送到 6041h 確認、Enable 確認、6081h 檢查）複審「可以合併」；回覆文字一輪「需要修改」→ 修正後「可以合併」。
- 交付：`scratch/ITRI_delivery_20261016_cia402/`＋`.zip`（舊的 `ITRI_delivery_20261016*` 未動）。安裝包版本 `itri-delivery-20261014-23-g623dd25-20261016`；AAEON 安裝步驟 `scratch/aaeon_cia402_install_20261016.md`（操作員執行，`MOTOR_TX_POLICY` 由操作員自己改）。
- 硬體驗證只到 `04ccf88` 之前的版本（筆電、FL_calf）；重作後的停止／Enable 確認與回覆文字只有 mock／離線。`UNVERIFIED`：IPC（Humble）上跑 cia402、GUI 在 cia402 下出力、多關節、承重、0x00 後到 `switch_on_disabled` 的時間（`ENABLE_POLLS` 連讀無延遲，慢的驅動器會讓 Enable 被拒）、`QUICK_STOP_GRACE_S`＝1.0 是否足夠、`switched_on` 下 0x02 的效果、`shutdown()` 只送一次 0x00。
- AAEON 已安裝 `itri-delivery-20261014-23-g623dd25-20261016`（操作員執行，10-16 約 10:10；Claude 經網路線唯讀核對，硬體）：`RESULT: PASS`；`motors.json` 已換成 bundle 版；`robot.env` 的送訊模式由操作員改為可出力；重開機後 `dexmart-can`、`dexmart-robot`、`dexmart-usb2can@0/1` 皆 active，driver 以 `motor_protocol:=cia402` 啟動並 ready；橋接在 TPDO 出現時自動送 Pre-operational（log 有 0x184、0x188、0x18A）。IPC 時鐘仍錯（journal 顯示 Oct 15）。CiA402 在 IPC 上出力 `UNVERIFIED`。網路線：AAEON 兩個網口的 link-local 是 `fe80::f657:b011:3e86:4359`（MAC `00:07:32…`）與 `fe80::da91:d425:f26d:b20b`（MAC `48:b0:2d…`，同一把 SSH 主機金鑰）。
- AAEON 接上 IMU 與 12 顆馬達的匯流排後（10-16 約 10:20，硬體，唯讀＋操作員同意的 `/motor/safe_feedback_poll`）：`/imu/data` 50.0 Hz、`/motor_status` 46.2 Hz、`tx_policy: MOTION`、未急停。輪詢後 `online_count: 10`：RR 1–3、FR_hip 4、RL 7–9、FL 10–12 online；FR 5、6 未裝。FR_hip 的 `position_rad` 為 0.0 且不在 `/joint_states`，因為 slot 4 依操作員決定沒有 cia402 欄位。`/joint_states` 9 個關節：FL 0.293／−0.212／−0.156，RL 1.026／−0.113／−0.153，RR −1.200／0.101／0.369 rad（FL_hip、FL_thigh 與筆電上的讀值相差 ≤ 0.001 rad）。輪詢回覆文字仍是 MIT 用語「FD only」，CiA402 下實際是 SDO 讀取（文字待修）。
- AAEON FL_calf 實機一步（硬體，操作員執行）：Enable 經 6041h 確認、POSITION −0.106 到位 −0.10605、Disable 後急停回覆 no stop owed；證據 `docs/evidence/2026-10-16_aaeon_ros_cia402_fl_calf.md`。該檔「RL／RR 讀值差 1.14 rad，原因 UNKNOWN」已由操作員說明：期間操作員用手把後腿放正（口述，10-16）。
- GUI＋CiA402（筆電，FL_calf，硬體＋操作員觀察）：出力、小腿跟上目標，操作員回報一切正常；證據 `docs/evidence/2026-10-16_gui_cia402_fl_calf_laptop.md`。
- 已修（離線，審查「可以合併」，未上機）：不回應的 idle node 每 `SILENT_RETRY_S`＝2 s 才再詢問，slot 之間 `time.sleep(0.001)`；repo `system.yaml` 規劃速度／加速度改 5000／5000。上機要量：保留不在線的馬達時 `/motor_status` 是否穩定。原問題記錄如下。
- **原問題：設定檔裡有馬達不回應時，CiA402 driver 的 `/motor_status` 會斷斷續續**（8 s 只有 3 筆、最長 3.3 s，GUI 0.5 s 就判離線）。原因：bus thread 對每個 node 的 SDO 讀取持有 runtime lock，不回應的 node 佔滿逾時與重試，發佈等同一把鎖。建議修法：對不回應的 node 拉長輪詢間隔（例如 2 s 一次）；交 haiku-worker＋reviewer。AAEON 上缺 6 號時也會受影響（未量間隔）。暫時繞法：`scratch/motors_laptop_front_only_20261016.json`（只拿掉不在線的 `motor_id`／`bus`）。
- **AAEON 上手改了 `system.yaml`（10-16 約 10:10，操作員執行 sudo sed）**：`cia402_profile_velocity_inc_s` 1000→5000、`cia402_profile_accel_inc_s2` 2000→5000（repo 預設仍是 1000／2000）。`system.yaml` 在 `FENCE_FILES` 內，改完 driver 拒絕啟動（fence stamp stale）；Claude 在 IPC 上跑 `tests/test_tx_policy_fence.py`（161 passed，離線）重寫 stamp，之後 driver ready，`ros2 param get` 讀到 5000／5000、cia402、MOTION（硬體，唯讀）。重新安裝交付包會蓋回 1000／2000；操作員確認速度後要改 repo 預設並重新打包。筆電測試用 `scratch/system_cia402_fast_20261016.yaml`（同樣兩行）。
- **交付包最新版（11:05）**：`itri-delivery-20261014-32-gfd0c885-20261016`（`fd0c885`），`scratch/ITRI_delivery_20261016_cia402/`＋zip（sha256 開頭 `d34197e5`），離線測試 1115 passed／5 skipped。AAEON 上目前仍是 `623dd25` 安裝＋手改 system.yaml；新版由操作員安裝（`scratch/aaeon_cia402_install_20261016.md`，版本已更新）。
- AAEON 已裝 `fd0c885`（11:1x，操作員；RESULT: PASS）：driver ready、5000／5000、cia402、MOTION；`/motor_status` 輪詢關 340 筆／8 s、輪詢開 106 筆／8 s（最長 0.239 s），online 10、IMU 50 Hz（硬體，證據 `docs/evidence/2026-10-16_aaeon_fd0c885_status_rate.md`）。輪詢開時只剩約一半餘裕；7 顆不在線的情況未在修正版上重測。
- **驅動器參數統一（10-16 約 11:57，操作員執行 EEP 寫入＋斷電重開，硬體）**：兩塊板子移到筆電讀 10 顆 288 個暫存器後，寫入 node 3（7 個）、node 9（`03-05` 500→100）、node 2（`03-01` 1500→1000）。現在只剩 ID、每顆的 Encoder 校正 `01-23/01-24`、依關節分組的 `07-23/07-25/03-01`，以及 node 3 韌體 `…2026052510Test` 不支援的 `01-31`／`05-30`（範圍 0..0）和保留欄位 `09-25`／`06-27`。改後未出力、未承重測試（`03-05` 降低對 node 3、9 的影響 `UNVERIFIED`）。證據 `docs/evidence/2026-10-16_param_unify_10_motors.md`。兩塊 USB2CAN 要插回 AAEON 原埠並 `sudo systemctl restart dexmart-robot`（操作員）。
- **10-17 交付包 `scratch/ITRI_delivery_20261017_cia402/`＋zip**（操作員要求；範圍只到「打通 CiA402-CAN 用法」，見 PROJECT_MEMORY 10-17）：`.run` 與 mit_hmi 不變（程式與 `fd0c885` 相同；mit_hmi source 已等同 `859dd94`）。換掉報告 PDF（1.1，CiA402 為主，原始 HTML 在 session scratchpad `report/report.html`）與三份 manual。依操作員決定，manual 與報告的「交付時送訊模式」改成 AAEON 目前的 `MOTION`（原寫 `FD_ONLY`）；報告 §4 的 MANIFEST 數量改為 fd0c885 的 506／553、pluggy 1.7.0；加目錄、頁首、頁碼，口語改書面（13 頁）。zip sha256 開頭 `8851217a`（操作員 10-17 已上傳）。**10-17 晚補 CiA402 操作細節**（操作員要求）：`MOTOR_5_6_SETUP` 加 `01-11`=5（Dexmart HMI 寫 EEP、重新上電）、FR 三顆 `cia402_inc_at_mit_zero`=90000／`cia402_inc_sign`=1、CiA402 拒絕訊息排除；`USER_MANUAL` 5.3／5.4／5.5／5.6／§7／§8／§9 補 CiA402 行為（Disable Voltage、Quick stop、回授中斷放力、MIT 頁被拒、故障用 Dexmart HMI Fault reset）。報告不變。新 zip sha256 開頭 `43a1a00e`（解壓後兩份 SHA256SUMS 通過）；**待操作員重新上傳**（Drive MCP 需重新登入，且 1.2 GB 超出 MCP 上傳）。
- **10-18 報告待改清單（只改 HTML，PDF 與 zip 等操作員說「可以重產」才做）**：原始檔 session scratchpad `report/report.html`，副本 `scratch/report_src_20261017/report.html`（兩份同步）。重產步驟：`python3 toc.py`（兩輪頁碼）→ 複製 PDF 到 `ITRI_delivery_20261017_cia402/3_報告/軟體套件清單與系統架構說明.pdf`（先 rm，再 cp，chmod 444）→ 重算外層 `SHA256SUMS` → 重新 zip → 解壓驗證。
  1. §1.3：改成「下列文件以交付資料夾 `1_四足控制軟體/manual/` 內的版本為準。安裝包內也附有這些文件……但版本較舊；兩者內容不同時，以交付資料夾的版本為準。」（已改 HTML；確認過 `.run` 內 `src/docs/manual/` 是 `fd0c885` 版，與交付資料夾不同）10-16 版保留未動。
  2. 10-18 操作員要求「簡短明瞭」：全文改成條列與表格（13→12 頁，字數 −16%），§3.4 改 CiA402／MIT 對照欄，§4.1 manual 改為以交付資料夾為準，§3.8 第 5 點指向右前腿流程；技術數值未刪。備份 `report.pre-concise.{html,pdf}`。**已重產 PDF 與 zip**：sha256 開頭 `38db7e5f`（解壓驗證通過），取代 `43a1a00e`；待操作員上傳。
  3. 10-18 操作員要求「確保工研院研究生從壓縮檔知道一切」（IPC 已出貨，只改文件，改完直接重產）：三份 manual 依冷讀稽核補齊（登入 4.6、HMI 換板 4.7、CiA402↔MIT 切換 5.9、修改與重建 §10、各設定生效方式、交付關節狀態表等）；報告加 §3.3 `/motor_status` 使用重點、§3.5 到位判斷與輪詢重開、§3.8 RX_ONLY 橋接例外與 9 個可出力關節、§3.10 URDF 列、新 §3.11 URDF 與座標（12→13 頁）。交付包另改：外層 README（版本 10-18、密碼另行交付、4.7 步驟、Windows `Get-FileHash`）、VERIFICATION §5／§7（fd0c885 已裝在 IPC：RESULT PASS、0.239 s）、兩份 PC README（manual 以交付資料夾為準）、mit_hmi README／CHANGELOG（兩份副本；exe 名稱、MIT 範圍規則、180000 inc、急停先 FD 再 CiA402／Multi-Drive 停止）。核對：兩個 exe 的 models.json 含兩種韌體、PYZ 含 CiA402 頁與 `auto_preop`。備份 `report.pre-audit.html`、`USER_MANUAL.pre-audit.md`、`HMI_README.pre-audit.md`（session scratchpad）。**已重產 PDF 與 zip**：sha256 開頭 `ed56da6b`（1210310909 bytes；解壓後兩份 SHA256SUMS 通過、`diff -r` 相同），取代 `38db7e5f`；待操作員上傳。
     **待回補（只改在交付包內）**：外層 README、VERIFICATION、兩份 PC README 的範本在 `deploy/`／建包流程；mit_hmi README／CHANGELOG 在 mit_hmi repo。下次重建交付包會蓋回舊文字。
  4. **10-18 新交付包 `scratch/ITRI_delivery_20261018_cia402/`＋`.zip`**（操作員 /goal「改到沒有任何問題」；10-17 的資料夾與 zip 未動）。授權改 MIT、文件與 GUI 文字依多輪稽核修正（PROJECT_MEMORY 10-18 兩列）。Commit：`c27f3c0`、`f93b737`、`de6989d`、`2d20948`、`62b520f`、`47b8bdd`、`1254fbb`、`eca5a4a`、`961fa91`、`a8295f5`（未 push）。安裝包版本 `itri-delivery-20261014-51-ga8295f5-20261018`，以 `scratch/repack_20261018/repack.sh` 重包：debs／wheels／gs_usb 沿用 fd0c885 版逐位元組相同，src 取自 `git archive a8295f5`；`assemble.sh` 放入 manual、LICENSE、報告（v1.2，15 頁，原始檔 `scratch/report_src_20261018/`）。外層 README 與 VERIFICATION 只在交付資料夾內（未回補到 repo）。mit_hmi 的 README／CHANGELOG／LICENSE 改為 MIT 版只在交付資料夾內（exe 與原始碼仍是 `859dd94`；待回補 mit_hmi repo）。
     檢查（全部 mock／離線，沒有硬體）：AST 行為等價 vs fd0c885 PASS（只有 GUI／日誌字串、註解、套件資訊、兩個刻意的測試修改、`build_assets` 預設路徑）；`pytest tests` 1115 passed、5 skipped；`tests/test_tx_policy_fence.py` 161 passed；兩份 SHA256SUMS 通過；zip 解壓與資料夾 `diff -r` 相同、非 ASCII 檔名都有 UTF-8 旗標。重包的安裝包**沒有在任何機器上安裝過**。zip 1210895034 bytes、91 個檔案，sha256 `8df65a3c864e7bc2eebe5b482210d52c18f9e58ea4c9ca5a342990ea05567923`（2026-10-19 00:26；10-19 最終檢查（4 個 agent）的 2 個中等、12 個小問題全部修正，修正後離線測試 1115 passed、5 skipped；電腦安裝包（交付的同一個 .run）在無網路的 Ubuntu 22.04.5 bwrap 沙箱（假 root）離線安裝 RESULT: PASS（fontconfig chown 是沙箱限制，第二次執行完成），GUI --mock 40 s 未中止，裝好的樹 1139 passed、3 skipped（mock／離線，紀錄 scratch/sandbox_jammy_a8295f5*.log；交付文件依操作員決定不改）；第 0 步迴圈加 `|| break`、MIT 先確認兩塊轉接板；README 第零節第 2、3 點也改成只講內容；操作員要求刪掉「IPC 上是舊版說明書」等說明，報告 4.1 的 IPC 段落只留內容說明）。第 6 輪稽核與最後的針對性複查之後的修正（第 0 步回覆判斷改為只認兩種開頭、刪掉 journalctl 檢查）沒有再複查；離線測試 1115 passed、5 skipped。
     IPC 現況不變：仍是 fd0c885 版與可出力的送訊模式，`~/robot_dog/docs/manual/` 是舊說明書；zip 待操作員上傳。
- 已知未修：`can_control/hmi/pose.py` 的 e_stop／disable 回覆不檢查「未送出」（MIT 也一樣）；CiA402 的 `pending` 在 GUI 顯示為已接受（停止會重送）。

**10-16 早上結果（硬體，數值取自 HMI 截圖，方向是人工觀察）：** 桌上 node 6：45000 inc 約等於輸出軸 90°（目測），inc 增加時順時鐘轉，觀看方向 `UNKNOWN`；斷電重開後讀取正常，證據 `docs/evidence/2026-10-16_hmi_cia402_desk_node6*.md`。狗上 node 4：+500、+5000 inc 都走到目標，誤差 0，target reached 亮，沒有 EMCY，方向順時鐘；已按 Disable Voltage，證據 `docs/evidence/2026-10-16_hmi_cia402_dog_node4.md`。發現的 HMI 問題：「估算輸出角度」是用絕對位置換算，和實際轉了多少無關；目標欄填 `+45000` 會被當成絕對位置。修正（改成相對中心顯示，並加 CSV log）進行中。

**10-16 上午追加（硬體，操作員執行）：**
- MIT p 與 6064h 的換算：11 顆量測後得到 `6064h = 90000 + p × 180000/2π`，正負號為 +1；前腿 4 顆是先寫預測值、再讀實測值，最大差 107 inc。證據：`docs/evidence/2026-10-16_node6_mit_p_vs_cia402_inc.md`、`…_dog_rear_…`、`…_dog_front_…`。
- 依操作員決定，`config/motors.json` 的 slot 1–3、7–12 寫入 `cia402_inc_at_mit_zero=90000`、`cia402_inc_sign=1`；4 號（FR_hip）不寫。
- **12 顆馬達的 `01-11` 現在都是 5（CiA402）。**
- ROS driver 新增 `motor_protocol`，預設 `cia402`；`robot.env` 以 `MOTOR_PROTOCOL` 設定。筆電上用前腿板跑 FL_calf：讀角度、POSITION 移到 −0.011（到位）、急停（0x02，接著 0x00），都正常。證據：`docs/evidence/2026-10-16_ros_cia402_fl_calf_laptop.md`。實測時用的版本，還沒加入審查要求的「停止幀重送直到確認」修正。
- 交付 AAEON 要裝新的 IPC 包，步驟見 `scratch/aaeon_cia402_install_20261016.md`。裝完必須把 `motors.json` 換成 bundle 版。

**目標（操作員 2026-10-15）：** 工研院習慣用 CiA402-CAN 控制馬達。在原本的 MIT 之外新增 CiA402 模式；先在桌上 node 6 測，再上狗只動 4 號。狗下週送；10-16 的驗收不用這幾顆。

**10-15 根因（硬體，證據 `docs/evidence/2026-10-15_soulde_cia402_pdo_loss.md`）：** `01-11`＝5（CIA402_CAN）的 PJI106 上電後自己進 Operational，每 10 ms 送 TPDO1。SOULDE 板遇到兩幀幾乎同時到達會丟一幀，所以 SDO 回覆掉約 1.5 %，這就是 HMI 出現「node 4: no SDO reply」的原因。送 NMT Enter Pre-operational 後掉包變 0（4291 次）；重新上電後 TPDO 又會出現。在 Pre-op 下，CiA402 PP 仍可經 SDO 操作（node 6）。

**馬達模式現況：** 4、10、11、12 的 `01-11` 已是 5（RAM 與 EEP，操作員改）。**ROS driver 與交付包走 MIT（`01-11`＝6）：在改回 6 之前，FL 10–12 不會回應 MIT。** 狗出貨前要由操作員決定各顆的模式（`docs/motor_can_params.md` §5）。

**mit_hmi 未 commit 的改動（全部 mock／離線，未上實機）：**

- SDO 讀取逾時自動重試 2 次（寫入不重試）。代價：沒回應的節點要等 3 × `sdo_timeout` 才報錯。
- `soulde_serial` 在某個通道看到 TPDO（0x181–0x4FF）時，就在那個通道送 NMT Enter Pre-operational，每個通道每秒最多送一次。開啟時不送。MIT 模式（`01-11`＝6）的馬達不送 TPDO，所以收不到 NMT；NMT 對 MIT 會有什麼影響目前 `UNKNOWN`。`nmt_start()` 或 `close()` 會停止重送。HMI 的掃描與 `hmi_readonly_check.py` 不送 NMT。
- HMI 新增第四頁「CiA402」：Prepare、Enable、Move（絕對位置，限制在 Enable 時位置 ± N inc）、Halt、Quick stop、Disable Voltage、Fault reset。預設 N＝500 inc（上限 50000）、vmax＝1000 inc/s（上限 10000）、加減速＝2000（上限 20000）。說明見 `mit_hmi/docs/CIA402_PAGE.md`。
- 離線測試結果：見本節末「檢查」。

**啟動 HMI（用原始碼，不要用交付包裡的執行檔，執行檔沒有這些改動）：**

```bash
cd ~/桌面/Dexmart/mit_hmi
scripts/hmi_linux.sh --backend soulde_serial --channel /dev/serial/by-id/usb-SOULDE_Studio_USB2CAN_<序號>-if00@1+2 --node <ID>
```

一定要用 `@1+2`。只連一個通道時，看不到另一個通道上的馬達重新上電後送出的 TPDO，就壓不下來。桌上板序號 `397E35543035`，前腿板 `394F354B3035`。

**明天的步驟（每一步出力都由操作員按）：**

1. 桌上 node 6：連線 → 狀態列不再出現「no SDO reply」；在 CiA402 頁按 Prepare，狀態應是 `switch_on_disabled`。
2. 按 Enable 前先決定 vmax：預設 1000 inc/s，走 45000 inc 要約 45 s；想快一點可設 5000，約 9 s。vmax 在 Enable 時才套用。Enable（記下中心位置）→ 把 N 調到 45000 → Move 到「中心＋45000」。記下實際位置差和轉了幾度，用來決定換算係數（45000 inc 是否等於輸出軸 90°）。目前頁面上的角度是估算值：inc × 360 ÷ (20000 × 9)，未驗證。
3. 檢查 target reached 有沒有亮。10-15 走 200 inc 實際只走了 191，5 s 內沒亮，原因 `UNKNOWN`。
4. Disable Voltage。測試中驅動器斷電再上電一次，確認 TPDO 被自動壓下、讀取沒有中斷。
按過 Halt 或 Quick stop 之後，要先按 Disable Voltage 才能再 Enable；按 Disable Voltage 會清掉安全窗口中心，要再 Enable 才能 Move。
5. 上狗只動 4 號（FR_hip，前腿板 ch1）：腿先撐住，N 用小值（預設 500）。**Disable Voltage 會釋放扭矩，負載關節會掉。** 10、11、12 不要 Enable。

**未驗證：**

- HMI 的 CiA402 頁從沒上過實機。
- inc 與角度的換算：20000 inc 是馬達軸一圈還是輸出軸一圈 `UNKNOWN`。
- target reached 沒亮的原因。
- `607Dh`＝0/0：驅動器的軟體限位是關的，只有 HMI 的 ± N 窗口在保護。
- `09-27`＝4368 的意義。
- ROS driver 沒有 CiA402 路徑。另外 IPC 橋接只轉送 DLC 8 的幀，2 byte 的 NMT 送不過去；要走 ROS 2 需要另外設計。

**檢查（mock／離線，不是硬體驗證）：** `mit_hmi` 的 `bash scripts/check.sh`：ruff 通過；pytest 656 passed、1 failed、1 skipped。失敗的是 `test_models_match_datasheets`，原因是操作員未 commit 的 `models.json` 多了 node 3 韌體，這是預期中的失敗。reviewer 第一輪結論「有阻擋問題」：再次 Enable 失敗時沿用舊的安全窗口中心；讀取重試期間鎖住節點，停止指令會被擋住。修正後複審結論「可以合併」。`mit_hmi` 所有改動都沒有 commit。

**複審列出、要上機確認：** NMT Pre-op 廣播（node 0）會送到觸發的那個通道，同通道上的 MIT 馬達也會收到；HI14 若和 SOULDE 在同一條匯流排上，它的 TPDO 也會觸發 Pre-op，讓 IMU 停止送資料（狗上的 IMU 接在 AAEON 板載 `can0`，不在 SOULDE 上）。

## 1. 目前目標

- **工研院驗收：週五 2026-10-16**（操作員 2026-10-12 決定）。範圍：整隻狗、AAEON IPC、IMU、交付資料（安裝包、說明書、報告、Dexmart HMI）。軟體支援 12 顆馬達；交付時狗上裝 10 顆，右前腿 5、6 號待接（馬達在工研院，操作員 2026-10-13）。右前腿 4、5、6 號由工研院照 `docs/manual/MOTOR_5_6_SETUP_zh-TW.md` 校準（操作員 2026-10-13 決定）。
- 工研院可能不用 GUI，改用自己的 ROS 2 程式（例如 Isaac Sim，未測）。報告 3.5 節與說明書 5.7 節寫了直接控制的方法。
- **驗收之後的目標：`TBD`**，開始前問操作員。2026-10-19 操作員開了新工作線「藍牙手把控制馬達」，見文首「2026-10-19 藍牙手把控制」段。
- **2026-10-15 15:00 操作員：「機器狗專案告一段落」。** 同日下午 Jira DRT2-9～15 全部轉「完成」，各附一頁 PDF 報告（`scratch/drt2_reports/`，不進 git）。本機未提交：本檔、`docs/evidence/2026-10-15_aaeon_autostart_wired_check_1338.md`、`…_1351_cleanup.md`。下次開工先問操作員目標，不要從這裡推斷。

## 2. 目前狀態

### 2.1 交付物（不進 git，在 `scratch/`）

| 項目 | 位置與內容 |
|---|---|
| 給工研院的整包 | `scratch/ITRI_delivery_20261016/`（唯讀）與 `scratch/ITRI_delivery_20261016.zip`（Python `zipfile` 打包，中文檔名有 UTF-8 標記；不要用 Info-ZIP 的 `zip`）。內容：最上層 `README_zh-TW.txt`、`1_四足控制軟體/`、`2_馬達工具_mit_hmi/`、`3_報告/軟體套件清單與系統架構說明.pdf`、`SHA256SUMS`。最後重打 2026-10-15 11:26（`VERIFICATION_zh-TW.txt` 加了 10-15 最後檢查與 5.7 節實機結果，`manual/` 換成 5.7 實機版，`delivery-20261016/` 同步）：90 檔，解壓後最上層、`1_四足控制軟體/` 的 `SHA256SUMS` 與三個 `.run.sha256` 都通過，與資料夾逐檔相同（離線檢查） |
| 安裝包 | `1_四足控制軟體/` ＝ `scratch/delivery-20261016/` 的內容：`dexmart-ipc-20261016.run`（sha256 `0abb520b6f11…`）、`dexmart-pc-20261016.run`（`e03a03483fdd…`，Linux 與 Windows 資料夾共用）、兩個 MANIFEST、`VERIFICATION_zh-TW.txt`、`manual/`。`.run` 是 commit `7b14341`（tag `itri-delivery-20261014`）建的，只改了檔名；安裝後報告顯示的版本是 `7b14341-20261014` |
| 說明書 | `manual/` 是 repo `docs/manual/` 的最新版（含 5.7 節）。`.run` 內附與 IPC 上裝的是 `7b14341` 的舊版；最上層 README 已註明以 `manual/` 為準 |
| Dexmart HMI | `mit_hmi` commit `ade641c` 重建的 Linux 與 Windows 執行檔（含 `soulde_serial`）與原始碼。`LICENSE` 寫僅限內部使用，照原樣附上，授權由操作員方處理。2026-10-15 依操作員決定拿掉 `source/docs/` 的三份內部開發文件（`ACCEPTANCE.md`、`DEVELOPMENT.md`、`STATUS.md`）；README 的「已知限制與未驗證項目」改寫成限制要點，README／CHANGELOG／最上層 README 指向這三份文件與 `bench_evidence/`、`dist/` 的引用已改掉。原始碼註解與 `requirements-*.txt` 註解仍提到這三份文件，沒動。只改交付副本，`mit_hmi` repo 沒改 |
| 報告 PDF | 原始 HTML 在另一個 session 的 scratchpad（`e205bcab…/scratchpad/report/`），可能已被清除；PDF 在交付包 `3_報告/`。2026-10-15 修正：驗證狀態改指向 `VERIFICATION_zh-TW.txt`、說明書以交付資料夾 `manual/` 為準、1.3 節內容欄、4.1 節加 Dexmart HMI 一列（改前備份 `report.pre-20261015.html`，PDF 仍 11 頁） |

`7b14341` 之後 repo 只改了文件，沒有改程式。

### 2.2 AAEON IPC（交付的那一台）

依 2026-10-15 09:28 最後檢查與 09:34 清理（硬體，證據 `docs/evidence/2026-10-15_aaeon_final_check_0928.log`、`…_local_test_settings_removed_0934.md`）：

- 安裝 `7b14341`（10-14 15:33，`RESULT: PASS`）；181 個出貨檔 md5 與 `7b14341` 相同。
- `/etc/dexmart/robot.env`：`MOTOR_TX_POLICY=FD_ONLY`（交付值），`MOTOR_CAN_INTERFACES=FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12`，`IMU_CAN_INTERFACE=can0`。
- 四個服務 active、NRestarts 0；`/motor_status`、`/imu/data` 50 Hz；`/motor/discover`（`FD_ONLY`）10 顆都回應且在預期匯流排。
- 已刪除：`/etc/sudoers.d/aaeon`（sudo 要密碼）、`~/.ssh/authorized_keys`、`~/.ros/log`、`~/.cache/pip`、`~/.bash_history`。**Claude 已不能 SSH 進 IPC。**
- **12:05 用網路線重新檢查**（硬體，證據 `docs/evidence/2026-10-15_aaeon_wired_check_1205.md`）：結果同上；這次兩塊板開機就出現，序號對到前／後；md5 對 `git archive 7b14341` 也相同。為了這次檢查暫時加回的 `authorized_keys` 與暫存檔已刪，金鑰登入已確認被拒。driver 沒有網路位址時只在本機啟動，接上網路後要 `sudo systemctl restart dexmart-robot`。IMU 靜止 z 讀 +9.80（早上桌上倒放是 -9.74），是否已裝上狗 `UNKNOWN`。
- **13:38 開機自啟再檢查**（硬體，證據 `docs/evidence/2026-10-15_aaeon_autostart_wired_check_1338.md`、`…_1351_cleanup.md`）：上電後 `dexmart-robot`、`dexmart-can` 自己起來（enabled、active、NRestarts 0），兩個 node 與 8 個 topic 都在，`/imu/data` 約 49.6 Hz、`/motor_status` 50 Hz（DRT2-13）。版本、`robot.env`、第 7 節檔案與 `ENVIRONMENT_zh-TW.md` 一致；不一致一項：IPC 另有 `rtl8xxxu.ko` 與 `/etc/modules-load.d/rtl8xxxu.conf`（備用 TL-WN823N），文件第 6 節沒寫（DRT2-14）。這次開機 IPC 完全沒看到 Genesys 集線器（`lsusb` 無 `05e3:*`），兩塊 USB2CAN 板與 Wi-Fi 都不在，所以馬達端沒測、DRT2-12 沒量（操作員：2-12 不用）。只是一次冷開機，不是重複冷開機測試。key 與暫存檔已刪，金鑰登入已被拒。
- 網路設定檔：操作員回報已全部刪除（口述）；12:05 核對時只剩 NM 自動建的 `Wired connection 1`、`Wired connection 2` 與 `Default`（gsm）、`docker0`。IPC 現在沒有網路設定，到工研院照說明書 4.5 節接螢幕鍵盤重新連 Wi-Fi。
- USB 集線器（Genesys）：1、2 孔接兩塊 USB2CAN 板，4 孔接 Wi-Fi（NetGear A6210）；3 孔故障，已用絕緣膠帶封住。
- `~/Downloads/boxer_test_tools_v2.7.2*`（AAEON 測試工具）10-15 時仍在；`~/.ssh/known_hosts*` 是否已刪未核對。去留由操作員決定。

### 2.3 程式與分支

- 分支 `bench-2026-10-01`，領先 `origin` 數個只改文件的 commit（未 push）；沒有合進 `master`。
- **2026-10-19 更新：** 依操作員決定，`bench-2026-10-01` 到 `66f5801`（雙語 README）已 push 到 `origin/bench-2026-10-01` 與 `origin/master`（fast-forward）；上一行是之前的狀態。交付 tag `itri-delivery-20261014` ＝ `7b14341`。
- 另一個 repo `~/桌面/Dexmart/mit_hmi`：`master`，`ade641c` 已 push。

### 2.4 第二台 IPC（`nvidia-desktop`，Orin NX）

不交付，留公司給第二隻狗（操作員 2026-10-14）。最後一次更新是 10-12 下午：在 10-12 安裝包上複製 13 個檔，加上 `start_robot.sh` 等網路的修正；10-14 連不到，版本未核對。若要更新，用 `7b14341` 的 IPC 安裝包。本機狀態：`elle.service`（Axiomtek 導航容器）已 `disable --now`，還原用 `sudo systemctl enable --now elle.service`；`/etc/sudoers.d/nvidia` 免密碼 sudo 仍在（`docs/ipc_environment.md`）。

## 3. 已驗證事項與未驗證項目

只列目前有效的最新結果；較早的硬體結果見 `docs/progress/` §9、`docs/evidence/` 與封存檔。

**硬體（真實目標）：**

- 2026-10-15 最後檢查：見 2.2。
- 2026-10-14：IPC 安裝包 `7b14341` 在 AAEON `RESULT: PASS`（`docs/evidence/2026-10-14_aaeon_install_7b14341_1533.log`），開機檢查通過（`…_boot_check_7b14341_1641.log`）；HI14 在板載 `can0` 四個 TPDO 各約 100 Hz、`can0` 送出 0（`…_hi14_tpdo_on_aaeon_onboard_can0.candump.log`）。
- 2026-10-14：RR、RL、FL 三條腿以三點擷取流程重新校準（操作員在自己的終端機以 `MOTION` 操作，commit `4cc6ae4`）。
- 2026-10-13：SOULDE 板與腿的對應（逐通道標記，`docs/evidence/2026-10-13_soulde_board_channel_leg_marking_candump.log`）；狗上 10 顆 `FD_ONLY` 掃描（`…_fd_only_discover_10motors_aaeon_soulde.candump.log`）。
- 2026-10-08：DRT2-12 IMU 與馬達時間戳同步 PASS，配對差 p95 9.93 ms（`docs/evidence/2026-10-08_drt2_12_sync_ipc_fd_only_130921_logs/`；當時是 gs_usb 接法）。

**人工觀察（操作員口述，沒有匯流排紀錄，不是硬體證據）：**

- 2026-10-14 傍晚 `MOTION` 下用 9 顆（RR、RL、FL）試動，回報「全部正常」，沒有逐項說明試了哪些。
- Dexmart HMI 經 SOULDE USB2CAN 讀寫馬達參數可用（桌上；平台與日期未說明）。
- 2026-10-11 電腦安裝包（較早版本）在 Windows 11 WSL2 `RESULT: PASS`。

**mock／離線（不是硬體驗證）：**

- 2026-10-14：`tests` 902 passed、5 skipped；`test_ros_nodes_mock` 16 passed；fence stamp `2026-10-14T14:20:56+0800`（目前有效）。IPC 上安裝測試 771 passed、12 skipped（在 IPC 上跑的離線測試）。
- 2026-10-14：電腦安裝包 `7b14341` 在無網路的 Ubuntu 22.04 沙箱 `RESULT: PASS`，`--full-tests` 925 passed、3 skipped。沒有在實體電腦上裝過。
- 2026-10-15：說明書 5.7 節的 `ros2` 指令在 mock driver 上逐行跑過（格式與回覆）；同日在實機上跑過（筆電 Lyrical＋SOULDE＋桌上一顆 node 6 馬達、無連桿，操作員執行 `MOTION`）：Enable 成功、kp 20 到達 +3° 目標（kp 10 被摩擦卡住）、20 Hz 連續送、停送後保持、Disable 後只剩 FD。證據 `docs/evidence/2026-10-15_manual_5_7_desk_node6.md`。說明書因此加了兩句：`online` 要等第 4 步安全輪詢、小移動量 kp 太低推不動。

## 4. 未完成與阻塞

### 4.1 每顆馬達（`config/motors.json` 與 2026-10-15 掃描）

| slot | 關節 | ID | 狀態 |
|---|---|---|---|
| 1–3 | RR hip／thigh／calf | 1／2／3 | 啟用，10-14 校準 |
| 4 | FR_hip | 4 | 在狗上、有回應；未啟用、未校準。MIT 範圍 09-30 在台架用 CAN 讀過（`07-23/24/25`＝0/0/0，即預設 12.5／65／18，`docs/evidence/2026-09-30_preflight_id4.jsonl`），裝上狗後沒有重讀。留給工研院 |
| 5 | FR_thigh | `UNKNOWN`（`motor_id` null） | 馬達待接；整個 slot 是空的。留給工研院 |
| 6 | FR_calf | 6 | 馬達待接；未啟用，方向、零點、限位已清空。留給工研院 |
| 7–9 | RL hip／thigh／calf | 7／8／9 | 啟用，10-14 校準 |
| 10–12 | FL hip／thigh／calf | 10／11／12 | 啟用，10-14 校準 |

「啟用＋校準」不等於已依 `docs/PROJECT_PLAN.md` 的 Gate 完成 commissioning：校準後的出力只有操作員口述（第 3 節），多顆同時出力、回零點、斷線保持都沒有硬體證據。

### 4.2 有名稱的阻塞

- `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK`：回授 ID 大於 `0x0F` 的編碼不明；runtime 只支援 ID 1–15。
- `JOINT_LIMIT_SOURCE_UNRESOLVED`：2026-09-30 起「縮小，未解除」（Motor 6 台架上的位置相依卡住；`docs/progress/2026-09-24_hardware_ros2_progress.md`、`docs/PROJECT_MEMORY.md`）。
- Gate C2「最後一個 MIT 之後 19 秒沒有 FD」：未解除。10-05 在 ID 12 單顆 3 輪沒有重現，根因 `UNKNOWN`；ID 12 的結果是否算前提達成，等操作員決定（`PROJECT_MEMORY` 超越表；`docs/acceptance/acceptance_checklist.md` B11）。

### 4.3 硬體問題（原因 `UNKNOWN`）

- **USB2CAN 板開機時晚列舉或沒列舉：** 10-15 開機後 164–167 s 才出現；10-14 18:11 那次開機完全沒偵測到（兩塊板都沒有 `ttyACM*`）。driver 會等介面出現；板子晚到或重插後若沒接上，`sudo systemctl restart dexmart-robot`。
- **集線器：** Genesys 3 孔故障（已封）；Terminus 集線器接 Wi-Fi 網卡兩次都斷線，不要用。直插 AAEON 時也偶有 `error -32`。
- **IMU 已裝到狗上**（操作員 2026-10-15 口述；Claude 未確認，軸向未量）。原記錄：還沒裝到狗上（只在桌上測過）。要照 x 朝前、y 朝左、z 朝上安裝（報告 3.7 節，操作員決定）；HI14 規格書的載體系是 X 右、Y 前、Z 上，driver 不旋轉，裝上後要量 `/imu/data` 確認。GUI 仍顯示「軸向暫定」。HI14 的 yaw 輸出範圍（0～360 或 ±180）`UNKNOWN`。
- **驅動器在 MIT 停送、又沒收到 FD 時是否繼續出力：`UNKNOWN`**（待問 Dexmart）。橋接停止、USB2CAN 斷線或 driver 關閉時會遇到；在那之前以實體急停為準。
- **網路線直連約 3～4 分鐘後 IPC 在線上就沒有封包**（carrier 仍在），重插網路線才回來；IPC 沒有 IPv4（DHCP 沒有回應），只有 IPv6 link-local。筆電的有線網路設定每次重插都把 IPv6 關掉，要 `sudo sysctl -w net.ipv6.conf.enp3s0f1.disable_ipv6=0`。推測是 IPC 的 NetworkManager 放棄 DHCP 後清掉位址，未驗證。
- DDS `sequence size exceeds remaining buffer`（Lyrical 電腦對 Humble IPC 時出現）；IPC 沒有 RTC 時間、沒有 persistent journal。

### 4.4 `UNVERIFIED`（要上機）

- 說明書 5.7 節：在狗上（關節承重）與 IPC（Humble）上執行；6b 超過 10° 被拒的回覆文字、從軸端看的轉向、Disable 後能否手轉沒有記錄。
- Wi-Fi 下出力的延遲與長時間穩定度；命令逾時保持（`command_timeout_action=hold`）在實機斷線時的行為。
- GUI 回零點、按住放掉、斷線恢復後回零點、關窗等待（只有操作員口述）。
- 同一條匯流排多顆 MIT、一條腿三顆同時、整機多腿同時。
- `vcan` 上的 FD 送達確認、關機時橋接晚於 driver 停、序列埠長時間寫入、ModemManager 不碰埠。
- 電腦安裝包 `7b14341` 在實體 Ubuntu 或 Windows 電腦上安裝；Dexmart HMI 的 Windows 執行檔在 Windows 上執行。
- 右前腿 4、5、6 號的設定與校準流程，沒有在實機上完整跑過。
- 斷電重開後原始 p 是否不變（`zero_offset`、限位都依賴它）：`UNKNOWN`；10-14 校準後 IPC 重開過，沒有做位置核對。
- 驅動器在 ±`mit_p_max` 是繞回還是飽和：`UNKNOWN`；RR_calf 下限 −2.9、FL_calf 上限 2.9，離 ±3.2 只有 0.3 rad。
- DRT2-12 同步在現行接法（馬達走 SOULDE 序列埠、IMU 在板載 `can0`）沒有重量；舊值 p95 9.93 ms，上限 10 ms。操作員 2026-10-15：DRT2-12 用 10-08 的對齊結果，不重測（現行接法仍 `UNVERIFIED`）。

### 4.5 已知限制（審查列出、沒改程式）

- 馬達接錯板通道時，該腿顯示 OFFLINE，沒有「偵測到」的提示；缺一塊板時 driver 等四條 `vcan`，四條腿都不連。
- 範本 `deploy/ipc/robot.env` 的預設值仍是 `can_motor`／`can_imu`（說明書已寫要改）。
- GUI 回零點：RAW_MIT 沿用操作員的 kp、kd、τ_ff，帶負載時停在偏離 0 的位置；kp 很低或為 0 時逾時可能直接放掉；細節見封存檔 §5「GUI 回零點的已知限制」。
- `command_timeout_action=hold`（預設）：GUI 或筆電斷線時，出力中的關節保持僵硬，只能按實體急停、關機，或重連後操作。
- `vcan` 路徑：driver 關閉時 FD 只送一次；不是這個 driver 行程 enable 的馬達，E-stop 的 FD 也只送一次；橋接結束時佇列中的 FD 遺失；`vcan` 沒有匯流排錯誤狀態，斷線只能靠回授逾時發現。
- **CAN guard 沒有序列埠規則**，也不知道 `vcan01`／`02`／`11`／`12` 後面是真實馬達。guard 只能由操作員改。
- repo 內沒有 Isaac Sim 橋接，也沒有搖桿節點（工研院之後想用藍芽手把，不在 10-16 範圍）。

### 4.6 未開始

LiDAR（CANopen）、3 支 D435f、ROS 2 安全與認證：`NOT_STARTED`。`rmw_zenoh` 未評估。

## 5. 下一步

1. 交付包已定稿（`scratch/ITRI_delivery_20261016.zip`，11:26），可以上交。IPC 已回到交付狀態（12:13 核對，Claude 已不能 SSH 進去）。
2. **驗收當天（操作員）：** 兩塊 USB2CAN 板插集線器 1、2 孔後開機；等板子出現（可能超過 3 分鐘），`ls -l /dev/dexmart_usb2can*` 確認兩個都在，必要時重啟 driver；接螢幕鍵盤連 Wi-Fi，連上後 `sudo systemctl restart dexmart-robot`（否則其他電腦看不到節點）；確認 `MOTOR_TX_POLICY` 是 `FD_ONLY`。
3. IMU 裝上狗後量一次方向。
4. 驗收後：問操作員下一個目標；新 commit 是否 push。

## 6. 未提交狀態與整合注意事項

- `bench-2026-10-01` 已 push 並快轉合進 `master`（2026-10-15 收工時兩者同一個 commit）；工作仍在 `bench-2026-10-01`。
- 筆電：網路線檢查時暫時打開的 `enp3s0f1` IPv6，操作員已改回（`disable_ipv6=1`，12:20 核對）。2026-10-15 依操作員要求清理筆電：`scratch/jammy`、`bundle_work`、`bundles`、pip 快取、舊 kernel 7.0.0-34 已刪（重建安裝包要重新下載），swappiness 改 10（`/etc/sysctl.d/99-swappiness.conf`）。
- `scratch/bench_5_7/motors_desk_id6.json`：5.7 桌上測試用的單顆設定檔（node 6，限位是測試範圍，不是量測值），不進 git，可刪。
- `docs/機器狗馬達數據/motor{2,3,6,8,9,10}.PELB` 與 `docs/evidence/` 的 PELB 逐 byte 相同，兩邊都在 git；擇一保留（建議只留 evidence），由操作員決定。
- `.claude/skills/project-status/SKILL.md` 引用「`HANDOFF.md` §5 item 8」已不存在；skill 屬 harness，由操作員或 harness session 改。
- `scratch/` 不進 git（交付資料夾、安裝包、沙箱）。`scratch/screens_rig_20261014.patch` 是沒 commit 的截圖工具修改（審查「需要修改」2 項，只影響說明書沒用到的場景）。
- git：只 stage 明確路徑，不在 `Dexmart/` 用 `git add .`／`-A`；`tests/` 用 `git add tests/*.py tests/conftest.py`。
- 與四足無關的未追蹤資料夾（`JIRA reports/`、`knowledge_base/`、`mit_sdk/`、`tech file/`、`日誌週誌/`、`機器人手臂/`）不要 stage。
- `SHA256SUMS.txt` 與實際檔案不符（未重產，依 `PROJECT_MEMORY` P-5）；`docs/HANDOVER_GUIDE_zh-TW.md` 的 Git 歷史敘述過時。

## 7. 授權狀態

**長期許可（操作員 2026-09-30，只涵蓋不會讓馬達運轉的操作）：** 讀取與監聽、送 FD 與 SDO 讀取請求（guard 逐 frame 檢查）、CAN 介面設定（只限 CAN 介面）、以 `RX_ONLY`／`FD_ONLY` 執行 ROS driver（Gate A／B）。**仍需操作員另行、當次明確授權，並由操作員執行：** `MOTION`、馬達 enable／動作、Set Zero、drive 參數／EEPROM 寫入、多馬達同時致能，以及其他可能讓馬達運轉或出力的訊號。

## 8. 更新規則（摘要；完整規則在 `CLAUDE.md`「Maintaining context」）

- 目標、阻塞或驗證狀態改變時，當下更新本檔，不等結束才寫。
- 交接時記錄：本次變更、實際跑過的檢查與結果（標明類別）、剩餘工作、下一個具體動作。
- 被取代的結論不刪除：在 `docs/PROJECT_MEMORY.md` 的「被取代的結論」註明由什麼取代與原因。
- **本檔只保留目前狀態**：完成的工作寫一行結果與證據路徑，過程不累積在這裡。檔案變長時，把舊段落原文搬到 `docs/archive/` 的新封存檔。
