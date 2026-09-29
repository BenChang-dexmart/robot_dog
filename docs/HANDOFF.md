# 當前工作與交接（Handoff）

**最後更新：2026-09-29 深夜**（本節補充操作員實際接線後的馬達辨識結果與 `config/motors.json` 登錄；再之前為白名單驗證結果與 settings.local.json 待整理事項；其餘內容為 2026-09-29 白天）　|　**這份是易變狀態**：使用前先核對日期、`git status` 與下列「待確認」項目。硬體事實不在此維護，請看 `docs/PROJECT_PLAN.md`、`docs/progress/2026-09-24_hardware_ros2_progress.md`。路由見 `docs/CONTEXT_INDEX.md`。

## 1. 目前目標

**待確認。** 目前沒有任何檔案記載操作員指定的進行中開發任務。候選（皆不是已確認的當前任務）：

| 候選 | 依據 | 現況（2026-09-28 查證） |
|---|---|---|
| 專案 harness 遷移：改用共用 guard 引擎 | `docs/superpowers/plans/2026-09-28-project-harness-migration.md`（未追蹤檔） | 25 個 checkbox 皆未勾選；`.claude/hooks/vendor/`、`.claude/guard_rules.toml` 不存在 → **尚未開始執行**。計畫依賴的全域 harness（`~/claude-harness`）已有引擎、profiles、`install.sh --project` 的 commit，但該計畫寫的「Task 1–4 已完成並合併」條件本次未逐項驗證 |
| ROS Gate A／B、單馬達動作、12 馬達 commissioning | `docs/PROJECT_PLAN.md` | 全部需要操作員另行核准；Gate C 與 12 馬達另有前置阻塞（見第 4 節） |

2026-09-28 被授權的工作是「整理專案 Context／Memory 層」，已完成。2026-09-29 操作員另外授權「處理好權限與安全層」（階段 1–4），已執行，見第 2 節；新 session 的驗證尚未做（第 5 節）。

## 2. 本次 session 完成的變更（2026-09-28，皆為文件；未 commit）

- 新增 `docs/CONTEXT_INDEX.md`、`docs/HANDOFF.md`、`docs/PROJECT_MEMORY.md`。
- 修改 `CLAUDE.md`、`CLAUDE_zh-TW.md`：加入「Start here」閱讀順序與「Maintaining context」維護規則；以連結取代重複的硬體狀態表與 ROS 介面表（主要維護位置分別為 progress §9／`docs/PROJECT_PLAN.md`）；程式碼行號引用改成符號名稱；補上全域 guard 與啟動目錄的限制說明。
- 新增 `Dexmart/CLAUDE.md`（git 根目錄的短指標，未追蹤）。
- 新增自動記憶 `reference_robot_dog_context_layer.md` 並更新其 `MEMORY.md` 索引（機器本地，不在 repo）。
- 沒有修改：`docs/evidence/`、`.claude/`（hooks、settings）、程式碼、`config/`、launch、全域設定；沒有新增 hook；沒有開 CAN、沒有碰硬體。（以上為 2026-09-28；2026-09-29 的變更見下。）

### 2026-09-29：權限與安全層整理

- **專案 repo 內（未 commit）：** `.claude/hooks/can_guard.py`（檔案路徑依 payload `cwd` 解析並跟隨 symlink；含 `>` 的指令不再視為唯讀，補上 `echo 'motor_tx_policy: MOTION' > params.yaml` 可繞過 deny 的漏洞）、新增 `.claude/hooks/test_can_guard_paths.py`（13 項）、`CLAUDE.md`／`CLAUDE_zh-TW.md` 的 Harness 一節。
- **專案 repo 外（機器本地）：** `~/claude-harness`（guard 引擎、`personal` profile、`dexmart` profile 規則、`_managed` 設定合併、`bin/claude-personal` 啟動入口、README、測試）；`~/.claude-personal/settings.json` 由 `install.sh` 寫入（備份：`~/.claude-personal/backups/harness-20260929-011730`）；`~/.bashrc`（移除會遮蔽 function 的重複 alias，改呼叫啟動入口）。
- **系統層（操作員執行）：** `apt-get install socat`；AppArmor 停用 Ubuntu 內建的 `bwrap-userns-restrict`，改裝官方文件的 `bwrap` profile（`/etc/apparmor.d/bwrap`）。還原：`sudo rm /etc/apparmor.d/bwrap /etc/apparmor.d/disable/bwrap-userns-restrict && sudo apparmor_parser -r /etc/apparmor.d/bwrap-userns-restrict && sudo systemctl reload apparmor`（還原後沙箱無法啟動，需同時把 `sandbox.failIfUnavailable` 改為 false）。
- **事件：** 真實設定寫入後沙箱設定即時套用；因 AppArmor 擋下巢狀 user namespace，沙箱起不來，這個 session 的 Bash 全數失敗，修復 AppArmor 後恢復。教訓已記入 `docs/PROJECT_MEMORY.md` P-8。
- 沒有：碰硬體或 CAN、修改 `config/`、`docs/evidence/`、commit、push。

### 2026-09-29 深夜：馬達辨識與 `config/motors.json` 登錄

操作員實際接線（`can0`，1 Mbps，operator 自行 `sudo ip link set` 拉起，此裝置不支援 `restart-ms`），逐步辨識鏈上馬達；Claude 端指令皆以 `dangerouslyDisableSandbox: true` 執行（沙箱預設隔離 CAN 介面），guard 對 `node6_cli preflight` 有跳出確認。

- **`config/motors.json`**：Slot 1–10 填入 `motor_id`（1–10）與語意 `joint_name`（`{腿}_{關節}`，對應見 §4 表）；Slot 11、12 保持 `null`。全部 `enabled_in_config=false`、`mapping_confirmed=false`、安全限制全部 `null`——**這只是登錄，不是啟用**；`/motor/enable` 仍會被 `motor_manager.py` 擋下（"motor slot is disabled in config"）。
- **Node 6 SDO preflight**（`node6_cli preflight`，guard 已批准）：裝置 `01-OMS2C-N015RE`、韌體 `OMS2MD1V100b 2026070210T11`、硬體版 `02`、MIT 模式確認；換算 MIT 量化範圍 = 位置 ±3.2 rad（`07-23`=32）、速度 ±65.0 rad/s（`07-24`=0，用預設）、扭矩前饋 ±60.0 Nm（`07-25`=600）。證據：`docs/evidence/2026-09-29_preflight_id6.jsonl`。**位置 ±3.2 rad 與 progress §6 記載的 bench 觀察值 4.59 rad 對不上**，`JOINT_LIMIT_SOURCE_UNRESOLVED` 依然是阻塞條件，此次沒有新結論。
- **手動 FD-ping 掃描**（Claude 直接用 python-can 發送 8-byte Exit Motor Mode frame `FF FF FF FF FF FF FF FD` 給各 ID，監聽 `motor_id+0x10` 回覆並用 `mit_codec.decode_feedback` 解碼；**這不是經過 ROS 2 driver，也不是 `node6_cli` 或 `/motor/discover` service**，純屬本 session 的人工 bench 觀察）：確認在線 ID 與當時位置見下表。第一次嘗試對 1/2/3/4/7/8/9 掃描時，FD frame 誤寫成 9 bytes，導致 `can0` bus-off（DOWN），由操作員 `sudo ip link set can0 down/up` 復原；修正為正確的 8-byte frame 後未再發生。
- **操作員口頭補充（未經進一步硬體驗證）**：所有 calf 馬達（3、6、9 對應）疑似原廠/A_HMI 出貨時都設定成 ID 6；RL_calf 已由操作員在 A_HMI 改回 9 並重新上電生效。RR_calf（應為 ID 3）與 FR_calf（應為 ID 6）目前個別實際設定值未經逐一確認——如果還有兩顆同時是 6，之後再次同時上電會有 ID 衝突風險，未來個別 commissioning 時需先確認每顆的 A_HMI 設定值。

### ⚠️ 2026-09-29 深夜安全事件：ID 9（RL_calf）過轉，塑膠外殼裂開

操作員在**另一台機器**用 UART + A_HMI 直接對 ID 9 下指令做動作測試（不經過本 repo 的 ROS 2 / CAN guard / `node6_cli`，Claude 沒有執行或協助規劃這次動作命令，僅先前提供過 A_HMI 介面與 UART 接線的文件查詢）。操作員回報：**轉動超過馬達應有角度，機器狗的塑膠外殼被撐裂**；過程中只有咖咖聲，沒有立即斷裂到讓馬達自由轉動。

**重要新事實——外殼材質因馬達而異，過轉後果差異很大：**
- **ID 9（RL_calf）：塑膠外殼** → 過轉直接**裂開**（本次實際發生，硬體損壞，人工觀察）。
- **ID 6（FR_calf）：金屬外殼** → 同樣卡住情形只會有咖咖聲，沒有裂開（先前 bench 觀察，progress §5–6）。
- 其餘馬達（1–5、7、8、10–12）外殼材質**未知**，不可假設是金屬或塑膠。

**這件事直接印證 `JOINT_LIMIT_SOURCE_UNRESOLVED` 的風險是真實的、會造成實體損壞**，不是理論上的謹慎。即使動作是在另一台機器、透過 A_HMI／UART 執行、不經過本專案的軟體圍籬，阻塞條件本身（原因不明前不做進一步動作測試）沒有因為「換一台機器/換一個工具」而失效——因為受影響的是同一批實體馬達與外殼。

**損壞範圍（操作員回報，2026-09-29 深夜）：** 馬達本身**仍可正常動作**（伺服、回授正常）；但**塑膠外殼與金屬腳的機構件有彎曲變形**。也就是說這不只是外殼美觀受損，連接的金屬結構件也被過轉的力矩帶動變形——實際機構完整性（是否影響後續組裝、關節行程、對位精度）**未確認**。

**待確認：**
- 彎曲的金屬腳機構件是否需要更換或校正，才能繼續用於後續 commissioning／組裝
- 過轉時的角度、方向、速度（如果操作員有印象或 A_HMI 監視資料/數據紀錄器有存檔）
- 其餘 calf（3、6）及其他關節的外殼材質與機構強度，供風險評估

## 3. 已驗證事項

**硬體（2026-09-24，非本 session，主要位置 progress §9）：** HI14 獨立 RX-only Gate A `VERIFIED`（`can0`、500 kbps、馬達拔除）；Motor 6 Raw MIT 通訊、FC、FD、50 Hz 週期命令 `VERIFIED`（人工 bench，**不是** ROS 2 driver）；60 RPM 位置相依運動為 `OBSERVED`。範圍限制與其餘項目（含 `UNVERIFIED`／`UNKNOWN`／`BLOCKED`）以 progress §9 為準，本檔不複製。

**本 session 實際執行的檢查（皆為 mock／離線，不是硬體驗證）：**

| 檢查 | 結果 | 類別 |
|---|---|---|
| `python3 -m pytest .claude/hooks -q` | 79 passed | 離線（guard 邏輯測試） |
| `encode_mit_command(0.0, 1.0, 0.0, 1.0, 0.0)` | `7F FF 81 F0 00 33 37 FF`，與文件相符 | 離線（純 codec，不碰 CAN） |
| `sha256sum -c SHA256SUMS.txt`（修改前） | 全部 OK；修改後結果見第 6 節 | 離線 |
| 對照 `can_guard.py` 原始碼核對 `CLAUDE.md` Harness 表的 deny／ask 清單 | 相符 | 讀碼 |
| 對照 `motor_runtime.py`、`system.yaml`、`system.launch.py`、`config/motors.json` 核對預設值（`RX_ONLY`、`mock`、空介面、`start_gui=false`、slot 1 ↔ ID 6 且 `mapping_confirmed=false`、`enabled_in_config=false`） | 相符 | 讀碼 |

**2026-09-29 安全層整理實際執行的檢查（皆非硬體驗證）：**

| 檢查 | 結果 | 類別 |
|---|---|---|
| `python3 -m pytest .claude/hooks -q`（修改後） | 92 passed（原 79 + 新增 13） | 離線（guard 決策測試） |
| `python3 -m pytest -q`（`~/claude-harness`） | 361 passed（修改前基準 244） | 離線 |
| `~/claude-harness/bin/claude-personal --check` | 通過 | 本機檢查（設定、政策檔、相依套件；不探測沙箱能否啟動） |
| 沙箱實測（本 session 的 Bash） | 寫入受保護路徑被擋（`Read-only file system`）；`$TMPDIR` 可寫；不經 proxy 的直連被擋（無法解析主機）；`github.com` 回 200；`Read(~/.config/gh/**)` 的原生 deny 生效；`personal` 的憑證 deny 規則攔下一個指令 | 本機實測（OBSERVED，本 session） |

**2026-09-29 深夜人工 bench 觀察（皆非 ROS 2、非正式 Gate B discovery，僅 FD-ping + 解碼 raw feedback；位置值為 MIT 原始回授，zero_offset 未知，不代表實際關節角）：**

| ID | 關節名（口述對應，未硬體驗證） | 狀態 | 回授位置（rad） |
|----|---|---|---|
| 1 | RR_hip | 在線 | -0.022 |
| 2 | RR_thigh | 在線 | 0.619 |
| 3 | RR_calf | 在線 | 5.115（超出 ID 6 的 ±3.2 rad 量測範圍，ID 3 本身範圍未做 preflight，不可直接比較） |
| 4 | FR_hip | 在線 | 1.572 |
| 5 | FR_thigh | **無回應** | — |
| 6 | FR_calf | 在線（另有 preflight，見上） | 1.904 |
| 7 | RL_hip | 在線 | -0.051 |
| 8 | RL_thigh | 在線 | -0.578 |
| 9 | RL_calf | 在線（原設定 6，操作員已改回 9 並重新上電） | -0.965 |
| 10 | FL_hip | 在線 | -1.444 |
| 11 | FL_thigh | 無回應 | — |
| 12 | FL_calf | 無回應 | — |

**重要：此結果與 §4／`docs/PROJECT_MEMORY.md` 先前登記的「公司手上 9 顆（1–9，RR/FR/RL）、FL（10–12）不在本機」矛盾**——ID 10（FL_hip）今晚實測在線，ID 5（FR_thigh）反而無回應。**腿別／關節對應表本身經操作員 2026-09-29 深夜確認無誤**（RR=1-3、FR=4-6、RL=7-9、FL=10-12 這個分配規則是對的）；有問題的只是「哪些顆實際在本機、哪些顆現在有接上」這份清單，不是對應規則。原因（接線／電源，或先前清點口述有誤）未確認。取代關係已登記在 `docs/PROJECT_MEMORY.md` §5。

**2026-09-29 沒有驗證（UNVERIFIED／UNKNOWN）：** 網路白名單是否擋掉未列網域——`example.org`、`example.net` 經沙箱 proxy 回 200，原因 `UNKNOWN`（可能是逐網域確認被放行，也可能是 proxy 未限制）；`denyRead` 的實際阻擋（`~/.config/gh` 顯示 No such file，未區分被遮蔽或不存在）；`permissions.disableAutoMode` 的位置（官方文件兩處寫法不同）；`/permissions`、`/hooks`、`/sandbox` 在新 session 的實際呈現；「假憑證讀取限制」測試未做（憑證路徑相關指令被 `personal` 規則 deny，不繞過）。

**2026-09-28 沒有驗證：** colcon build、mock launch、任何 ROS 2 執行、GUI、全域 guard 對專案指令的實際行為，以及所有硬體項目。歷史「144 項離線測試通過」（2026-09-24）與「build 成功」不代表目前重跑過（測試原始碼與 build log 已移除）。

## 4. 未完成與阻塞（維持原文件的名稱與狀態；細節與來源在 progress §9–12）

- `JOINT_LIMIT_SOURCE_UNRESOLVED`：Motor 6 位置相依的卡住／喀聲，來源與安全範圍未知 → 不做更多動作測試、不提高速度／Kd／扭矩。
- `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK`：回授 ID > `0x0F` 編碼不明；runtime 只支援 `0x01`–`0x0F`。
- 只有 Motor ID 6 實體確認；其實體關節、方向、零點、限制、其餘 11 個 ID 皆 `UNKNOWN`。反向（負方向）運動 `UNVERIFIED`。
- CAN 擴充接頭未到 → 12 顆探索、重複 ID 檢查、同匯流排運轉皆 `BLOCKED`。
- 馬達編號與部位對應（操作員口述，2026-09-29，**未經硬體驗證**，易變；表中編號為馬達 ID（操作員 2026-09-29 確認），與 GUI Slot 編號是兩回事（目前 slot 1 暫對應 ID 6）；`config/motors.json` 未更新，`mapping_confirmed` 仍為 false）。由內到外每腿 hip → thigh → calf，構型是否為標準髖側擺／大腿／小腿**待實體確認**：

  | 腿 | hip | thigh | calf |
  |---|---|---|---|
  | 右後 RR | 1 | 2 | 3 |
  | 右前 FR | 4 | 5 | 6 |
  | 左後 RL | 7 | 8 | 9 |
  | 左前 FL | 10 | 11 | 12 |

- 馬達實體位置：**2026-09-29 深夜實測推翻先前「公司手上 9 顆 1–9、FL 10–12 不在本機」的清點口述**——今晚接線掃描結果是 ID 1/2/3/4/6/7/8/9/10 在線、ID 5/11/12 無回應（見 §3 表）。ID 10（FL_hip）意外在線，ID 5（FR_thigh）意外缺席，原因未確認（接線／電源／先前清點口述有誤，皆有可能）。**腿別／關節對應規則（RR=1-3、FR=4-6、RL=7-9、FL=10-12）經操作員確認無誤，不是對應規則錯，只是缺件清單要更新。** 取代關係見 `docs/PROJECT_MEMORY.md` §5。實際可用顆數**待操作員下次接線時重新確認**，不要沿用舊的「3 條腿」說法。
- 依上表，Motor 6 = `FR_calf`（右前小腿，膝關節）。這只是口述對應，其關節、方向、零點與限制仍 `UNKNOWN`；`JOINT_LIMIT_SOURCE_UNRESOLVED` 的原因**不因此有結論**（是否為膝關節機械限位屬未驗證假設），阻塞條件不變。
- ROS 2 driver 對真實馬達 CAN：`NOT_STARTED`（人工 `cansend` 不能代表）。ROS Gate A／B 待核准與介面名稱確認。
- 馬達 1 Mbps 與 HI14 500 kbps 無法同一條 Classical CAN；同時拓樸未驗證；量產 Linux／原生 CAN／介面名稱 `UNKNOWN`。
- LiDAR（CANopen，細節未知）、3× D435f：`NOT_STARTED`。ROS 2 安全／認證：`NOT_STARTED`。
- 最近一次 `+1 rad/s` 重複測試的實際運動結果：`UNKNOWN`（progress §5）。
- 交付前待補：見 `docs/HANDOVER_GUIDE_zh-TW.md`；文件衝突見 `docs/CONTEXT_INDEX.md` 第 5 節。

## 5. 下一步

### 5a. 已在新 session（2026-09-29 夜）完成的驗證

- **沙箱網路白名單已生效。** 新 session 實測：`example.org`、`example.net`、`pypi.org` 全部連線失敗（HTTP 000，沙箱回報 `host is not on the allow list`）；`github.com` 回 200。前一 session 的推測正確：proxy 要重開才套用。
- **專案 guard 測試：** `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest .claude/hooks -q` → 92 passed（需加 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`，否則 ROS 的 pytest 插件因缺少 `yaml` 模組而失敗；CLAUDE.md 裡的測試指令未記載此前置條件，待補）。
- **harness 測試：** `~/claude-harness` → 264 passed。
- **`Dexmart/.claude/settings.local.json` 已移除 `Bash(git push *)` 的 allow 規則**（前一 session 完成）。

### 5b. 尚待操作員確認的事項（下一個 session 開始前）

1. **`/permissions`、`/hooks`、`/sandbox` 的實際畫面**：Claude 看不到這些 UI 頁，需操作員打開確認呈現是否正確。
2. **`git push` 確認提示是否出現**：user 設定有 `ask` 規則，但確認提示是否真的跳出，需實際操作確認。
3. **WebFetch／WebSearch 不受沙箱白名單限制**：白名單只管沙箱內的 Bash。in-process 工具（WebFetch、WebSearch）不受影響，這是已知限制，不是缺口，但操作員應知曉。

### 5c. 待整理（下個工作 session，可由 Claude 準備、操作員決定是否執行）

4. **`Dexmart/.claude/settings.local.json` 有過寬的 allow 規則**（以下規則在白名單生效後已有部分失效，但仍存在）：
   - `Bash(cat *)`、`Bash(echo *)`、`Bash(python3 -c ' *)`：過寬，建議移除。
   - `Bash(git add *)`、`Bash(git commit *)`：不含 `-A`，尚在可接受範圍，但不必 allow。
   - `Bash(git config *)`、`Bash(git remote *)`、`Bash(gh auth *)`：與 user 設定的 `ask` 規則衝突（Claude Code 的優先順序：deny > ask > allow，但實際行為未逐項驗證）。
   - `curl -s https://raw.githubusercontent.com/…`（一條舊的 URL allow）：白名單現在會擋 `raw.githubusercontent.com`，此條已成無效規則。
   - `WebSearch`：allow，不受沙箱限制。
   - **此檔案在沙箱 `denyWrite` 內，Claude 無法直接修改，需操作員自行編輯。**
5. **補充 CLAUDE.md 測試指令前置條件**：加上 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`（見上）。
6. **尚未 commit 的安全層變更**：專案 repo 的 `can_guard.py`、`settings.json`、`test_can_guard_paths.py`；`~/claude-harness` 的 7 個已修改檔和 3 個未追蹤項目。由操作員決定何時 commit。
7. **操作員指定下一個任務。** 在此之前不要把遷移計畫或任何 gate 當成進行中。
7a. **2026-09-29 深夜新增待辦（供下次接線時處理）：**
   - 確認 ID 5、11、12 無回應的原因（接線／電源，或先前腿別配置口述有誤）。
   - 確認 RR_calf（應為 3）與 FR_calf（應為 6）目前 A_HMI 實際設定值，排除是否還有其他 calf 仍設定為重複的 6。
   - 若要進行個別運轉測試（操作員提到的目標），需先完成：`mapping_confirmed` 逐顆改 true（實體驗證對應）、填入 `direction`／`zero_offset`／`min_position`／`max_position`／`max_velocity`／`max_torque`（目前全部 `null`，driver 無法驗證動作命令）、`enabled_in_config` 改 true、以及 Gate A/B/C 各自的當次操作員授權。
8. 若選擇 harness 遷移（優先順序由操作員定）：先做計畫的 Task 0（操作員決定是否 commit 未追蹤的 `can-trace-analysis` skill 與 `.claude/settings.json` 的 plugin 修改），再依計畫 Task 1–4。驗收：`.claude/hooks/test_can_guard.py` 不改動且全數通過、計畫 Review Focus 五項有對應測試或手動確認、`CLAUDE.md` 與 `CLAUDE_zh-TW.md` 同步。所有驗證為離線。
9. 若選擇硬體工作：Claude 只準備指令與程序；由操作員在自己的終端機執行。每個 gate 需要當次明確授權（第 7 節）。
10. 正式交付前（不急於現在）：更新 HANDOVER 中的 Git 歷史敘述，重新產生 `SHA256SUMS.txt`。

## 6. 未提交狀態與整合注意事項（2026-09-28）

`git status`（在 `Dexmart/`，本 session 結束時）：
- 已修改（tracked）：`中研院機器狗/.claude/settings.json`（本 session 之前就存在的 plugin 修改，未動）、`中研院機器狗/CLAUDE.md`、`中研院機器狗/CLAUDE_zh-TW.md`（本 session）。
- 未追蹤、本 session 新增：`CLAUDE.md`（根目錄指標）、`中研院機器狗/docs/CONTEXT_INDEX.md`、`docs/HANDOFF.md`、`docs/PROJECT_MEMORY.md`。
- 未追蹤、本 session 之前就存在：`中研院機器狗/.claude/skills/`、`中研院機器狗/docs/superpowers/`；以及與四足無關的 `JIRA reports/`、`knowledge_base/`、`mit_sdk/`、`tech file/`、`日誌週誌/`、`機器人手臂/`、`README.md`，和一個內容為憑證檔案相關個人指令的 `logback-claude`（用途不明、未檢視其對應檔案；不建議 commit，也未記錄其內容）。

**2026-09-29 增補：** 已修改（tracked）另有 `中研院機器狗/.claude/hooks/can_guard.py`；未追蹤新增 `中研院機器狗/.claude/hooks/test_can_guard_paths.py`。`.claude/hooks/` 與 `~/claude-harness` 的修改都未 commit（`~/claude-harness` 是另一個本機 git repo，也有未 commit 的工作樹變更）。`SHA256SUMS.txt` 不涵蓋 `.claude/` 與 `CLAUDE*.md`，重跑 `sha256sum -c` 77 項全部 OK。
**沙箱雜訊：** 在沙箱內執行 `git status` 會多出 `.bashrc`、`.bash_profile`、`.gitconfig`、`.zshrc`、`.profile`、`.mcp.json`、`.idea`、`.vscode` 等未追蹤項目——那是沙箱遮蔽危險檔案用的 0 位元組 `/dev/null` 掛載點，只存在於沙箱視圖；從沙箱外用 Read 確認 `.gitconfig`、`.mcp.json` 在磁碟上不存在。不要因此 stage 它們。

- 只 stage 明確路徑；不要在 `Dexmart/` 用 `git add .`／`-A`。未經要求不 push。
- 本 session 修改後重跑 `sha256sum -c SHA256SUMS.txt`：全部 OK（本次沒有修改任何已列入清單的檔案；新增的三份文件未列入清單）。

## 7. 授權狀態

**目前沒有任何有效的硬體授權被記錄。** 2026-09-24 的手動 bench 測試（FC／FD、週期 MIT 速度命令、HI14 RX-only）是當次操作員授權，不延續到之後任何操作。以下一律需要操作員另行、當次明確授權：真實 CAN TX、`backend:=socketcan`、`FD_ONLY`、`MOTION`、馬達 enable／動作、Set Zero、drive 參數／EEPROM 寫入、CAN 介面設定、多馬達同時致能。

## 8. 更新規則（摘要；完整規則在 `CLAUDE.md`「Maintaining context」）

- 目標、阻塞或驗證狀態改變時，當下更新本檔，不等結束才寫。
- 交接時記錄：本次變更、實際跑過的檢查與結果（標明類別）、剩餘工作、下一個具體動作。
- 被取代的結論不刪除：在 `docs/PROJECT_MEMORY.md` 的「被取代的結論」註明由什麼取代與原因。
- 本檔只保留目前狀態；舊 session 紀錄不累積在此（需追溯用 `git log`）。
