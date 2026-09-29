# 專案長期記憶（Project Memory）

**只收：** 會影響未來工作的穩定偏好、重要決策與理由、可重現的陷阱、被取代的結論。
**不收：** 硬體數值與驗證狀態（主要位置：`docs/PROJECT_PLAN.md`、`docs/progress/`）、目前任務（`docs/HANDOFF.md`）、暫時輸出、完整對話、未驗證猜測、一次性失敗、任何密鑰／憑證／無關個人資訊。
**使用規則：** 每項附來源與日期。「易變」標記的項目使用前須重新確認。新增前先檢查是否已有同一事實的主要位置，有就引用，不複製。路由見 `docs/CONTEXT_INDEX.md`。

## 1. 穩定事實（指標，不複製內容）

| 事實 | 來源 | 備註 |
|---|---|---|
| git 根目錄是 `Dexmart/`，專案檔在 `中研院機器狗/` 底下；remote `origin` = `github.com/BenChang-dexmart/robot-dog` | `git remote -v`（2026-09-28）；使用者 2026-09-28 決定「先不動」、不重整結構 | 易變：remote 與可見性使用前重新確認 |
| 本機是硬體基準測試機，真實 CAN 馬達可能接在匯流排上 | 使用者確認 2026-09-28（`CLAUDE.md`） | 每次仍以 SessionStart 回報與操作員說法為準 |
| `docs/PROJECT_PLAN.md` 是架構與 gates 的權威；`docs/archive/task_list.md` 不是 | `CLAUDE.md`；`docs/archive/README.md` | |
| `dexmart_msgs` 用 `.idl`，因為 Lyrical `.msg/.srv` 轉接器在非 ASCII 路徑下損壞 | `README.md`、`docs/PROJECT_PLAN.md`（記錄環境：ROS 2 Lyrical、Python 3.14） | 易變：ROS 升級後需重新確認 |
| 正式 GUI 是 ROS 2 用戶端，不擁有 CAN socket；Direct Debug（`mit_panel`）是 commissioning／debug 用途 | `docs/PROJECT_PLAN.md`、progress §2 | |
| 全域 harness 在 `~/claude-harness`（機器本地 git repo），安裝到 `~/.claude-personal`；專案特有規則留在專案 `.claude/` | 自動記憶 `claude-harness`（2026-09-28）；`~/.claude-personal/settings.json` 內 hook 設定（2026-09-28 查證） | 機器本地，不在本 repo；換機器不保證存在 |

## 2. 已確認偏好

- 使用者閱讀的文件與回覆用繁體中文（台灣用語）；程式碼、識別字、指令、路徑、commit message 用英文。來源：全域 `CLAUDE.md`。
- 真實硬體（機器人、馬達、CAN）只由使用者驅動；Claude 只準備指令。來源：全域 `CLAUDE.md`。
- git：只 stage 明確路徑；只在被要求時 push。來源：全域 `CLAUDE.md`。
- 不重整 repo 結構（`Dexmart/` 為根、專案在子目錄），除非使用者提出。來源：使用者 2026-09-28。
- 全域 guard 規則不在專案內繞過或改寫；被 deny 就說明並交給使用者。來源：全域 `CLAUDE.md`。

## 3. 重要決策與理由

| 日期 | 決策 | 理由 | 來源 |
|---|---|---|---|
| 2026-09-24 | 馬達 runtime 用 Raw MIT，不用 CANopen／CiA402／RPDO／TPDO；HI14 用自己的僅接收 TPDO 解碼器 | PJI106 走 Raw MIT；HI14 只需接收遙測 | `README.md`、`docs/PROJECT_PLAN.md` |
| 2026-09-24 | 預設 `backend=mock`、`motor_tx_policy=RX_ONLY`、CAN 介面空白、`start_gui=false` | 硬體絕不自動選用；TX 圍籬是真正的軟體安全邊界 | `docs/PROJECT_PLAN.md` |
| 2026-09-24 | 不曝露 Set Zero；不寫 EEPROM／drive 參數（startup 或 runtime） | 改變參考點屬明確操作，不是一般 debug | progress §14 |
| 2026-09-25 | 移除專案離線測試原始碼與 colcon build log（交付副本整理） | 交付整理要求；歷史「144 通過」保留在 progress，不可重跑 | `README.md`、`docs/HANDOVER_GUIDE_zh-TW.md` |
| 2026-09-24 | 範圍內不包含 Radar；LiDAR 為 CANopen 但細節未知 | 設備清單更新 | progress 「OUTDATED_INFORMATION_FOUND」表 |
| 2026-09-29 | 關節命名採 `{腿}_{關節}`：腿 `FL/FR/RL/RR`，關節由內到外 `hip`（側擺）→ `thigh`（大腿）→ `calf`（小腿）；編號對應表見 `docs/HANDOFF.md` §4 | 業界通用（Unitree 風格）；`joint_name` 是控制介面識別字，須語意明確。命名只是慣例，**不代表馬達 ID 與部位的對應已驗證**：對應為操作員口述、構型待實體確認；`config/motors.json` 在逐顆 commissioning 確認前不改（目前仍為 `Joint NN`） | 操作員 2026-09-29 對話；`config/motors.json` |
| 2026-09-29 | 個人 Claude 設定（`~/.claude-personal`）採「日常開發自動、高影響操作確認、實機操作由操作員執行」：`acceptEdits`、停用 `bypassPermissions` 與 auto、Bash 沙箱（網域白名單只有 `github.com`）、每次 MCP 呼叫確認、`git push`／`git config`／`gh` 寫入確認、認證 token 與私鑰讀取 deny；`sandbox.allowUnsandboxedCommands` 維持預設，逃逸請求由 guard 逐次要求確認 | 操作員 2026-09-29 決定；沙箱與 hooks 只是防護層，不取代 TX 圍籬與實體急停 | 操作員對話；`~/claude-harness/profiles/personal/`（機器本地）；`docs/HANDOFF.md` §2 |
| 2026-09-29 | 沙箱因 AppArmor 起不來時，選擇換成官方文件的 `bwrap` AppArmor profile（停用 Ubuntu 內建 `bwrap-userns-restrict`），不選放行全部 Unix socket，也不選關掉 `failIfUnavailable` | 保持沙箱完整嚴格；代價是這台機器任何程式都能透過 bwrap 建立有 capability 的 user namespace（內建 profile 原本要擋的面） | 操作員 2026-09-29 選擇；`docs/HANDOFF.md` §2 有還原指令 |
| 2026-09-28 | Claude Code 專案 harness 只是防護層；真正的安全邊界是程式碼層 TX 圍籬加實體急停 | guard 只看指令字串、hook 失效時 Claude Code 照常執行 | `CLAUDE.md` |
| 2026-09-28 | 專案上下文採分層：入口（`CLAUDE.md`）→ 路由（`docs/CONTEXT_INDEX.md`）→ 狀態（`docs/HANDOFF.md`）→ 記憶（本檔）；同一事實只有一個主要維護位置 | 避免入口膨脹與硬體狀態在多處漂移 | 本次整理（見 `docs/HANDOFF.md`） |

## 4. 可重現的陷阱

| # | 陷阱 | 如何確認／來源 | 因應 |
|---|---|---|---|
| P-1 | 從 `Dexmart/` 啟動 `claude`：專案 `CLAUDE.md` 與 `.claude/` hooks 不會在啟動時載入 | 2026-09-28 那個 session 從 `Dexmart/` 啟動，啟動內容只有使用者層 `CLAUDE.md` 與自動記憶（觀察）；hooks 載入規則依 `CLAUDE.md` | 從 `中研院機器狗/` 啟動；`Dexmart/CLAUDE.md` 只是提醒，不取代專案入口與 hooks |
| P-2 | 文件引用程式碼行號（如 `:670-672`）會隨修改漂移 | 2026-09-28 核對當日仍正確，但無機制保證 | 文件改引用符號名稱（`_send_locked`）；引用行號時附日期 |
| P-3 | 「READ-ONLY SDO」不等於匯流排上沒有 TX（SDO upload request 是 TX） | `docs/evidence/README.md` | 描述證據時分清 read-only 參數與 bus TX |
| P-4 | 回授 error code 0 不代表伺服已致能；frame 計數增加不代表有動作 | progress §4、§5、§10 | 不以這兩者推論「馬達動了／已致能」 |
| P-5 | 修改 `SHA256SUMS.txt` 已列入的檔案（含 `docs/README.md`、`docs/PROJECT_PLAN.md`、`docs/HANDOVER_GUIDE_zh-TW.md`、程式碼與 config）會使 `sha256sum -c` 失敗 | 2026-09-28 修改前全部 OK；`CLAUDE.md` 系列不在清單內 | 有意修改後於正式交付前依 HANDOVER 重新產生；不要為了通過檢查而隱藏差異 |
| P-6 | 編輯 `.claude/` 或安全關鍵檔案會觸發 `can_guard` 的 ask | `.claude/hooks/can_guard.py` 的 `decide_file`（2026-09-28 讀碼） | 這是預期行為，由操作員逐次核准；不要繞過 |
| P-7 | 舊 `can0`／`gs_usb`／`1 Mbps` 是 bench 專用，不是量產介面分配 | progress §8、`docs/PROJECT_PLAN.md` | 不寫死；介面名稱須由操作員在目標主機確認 |
| P-8 | 把 `sandbox.failIfUnavailable: true` 寫進設定前沒確認沙箱能起來：設定**即時**套用，沙箱起不來時該 session 的 Bash 全數失敗，新 session 也會拒絕啟動 | 2026-09-29 實際發生：錯誤 `apply-seccomp: write /proc/self/setgroups`，根因是 Ubuntu 內建 AppArmor `bwrap-userns-restrict` 擋下巢狀 user namespace；單層 `bwrap --unshare-user` 能跑不代表沙箱能起來 | 先裝 `bubblewrap`／`socat`、換 AppArmor `bwrap` profile，並確認沙箱起得來，再寫入設定；細節在 `~/claude-harness/README.md`（機器本地） |
| P-9 | 在沙箱內跑 `git status` 會多出 `.bashrc`、`.gitconfig`、`.mcp.json`、`.idea` 等未追蹤項目 | 這些是沙箱遮蔽用的 `/dev/null` 掛載點，只存在於沙箱視圖（從沙箱外 Read 確認磁碟上不存在） | 不要 stage 它們；判斷真實 git 狀態時忽略這些名稱 |
| P-10 | `JOINT_LIMIT_SOURCE_UNRESOLVED` 過轉的後果不是理論風險，且各顆外殼材質不同、後果差很大：ID 9（RL_calf）**塑膠外殼**過轉裂開、**連接的金屬腳機構件也彎曲變形**（馬達本身仍可正常動作，但機構完整性未確認）；ID 6（FR_calf）**金屬外殼**同樣卡住只會咖咖聲、不裂不彎。其餘馬達外殼材質未知 | 2026-09-29 深夜操作員在另一台機器用 UART＋A_HMI 對 ID 9 動作測試時實際發生（人工觀察，硬體損壞）；`docs/HANDOFF.md` §2 | 阻塞條件不因換機器／換工具（ROS2、node6_cli、A_HMI 皆同）而失效；個別 commissioning 前不假設外殼材質或機構強度，逐顆確認；彎曲的機構件用於後續組裝前需先確認是否要更換/校正 |

## 5. 被取代的結論（保留追溯）

| 舊結論 | 現行 | 取代依據與日期 |
|---|---|---|
| 9 顆馬達可用、3 顆不可用 | 設備清單回報 12 顆在手；仍未做全匯流排探索 | progress 「OUTDATED_INFORMATION_FOUND」，2026-09-24 |
| 設備清單「12 顆在手」 | 12 顆是總數；公司手上實際 9 顆（編號 1–9），編號 10–12（左前腿）不在本機：2 顆在中研院、1 顆送修，哪一號送修待確認。**操作員口述，未經硬體驗證**；位置屬易變，現況以 `docs/HANDOFF.md` 第 4 節為準 | 操作員口述，2026-09-29 |
| 「公司手上 9 顆（1–9）、FL 10–12 不在本機」 | 2026-09-29 深夜實測接線掃描：ID 1/2/3/4/6/7/8/9/10 在線，ID 5/11/12 無回應——ID 10（FL_hip）反而在線，ID 5（FR_thigh）反而缺席。**注意：腿別／關節對應規則（RR=1-3、FR=4-6、RL=7-9、FL=10-12）本身經操作員確認無誤，被取代的只是「哪些顆現場實際有」這份清點，不是對應規則。** 原因未確認（接線／電源／先前清點口述有誤皆有可能），實際可用顆數待下次接線重新確認 | 人工 bench FD-ping 掃描（非 ROS 2、非正式 Gate B discovery），2026-09-29 深夜；操作員確認對應表，2026-09-29 深夜；`docs/HANDOFF.md` §3–4 |
| 尚未做過 MIT 動作測試 | Motor 6 已有人工 bench 的 FC／FD 與週期速度命令觀察（ROS 2 以外） | 同上，2026-09-24 |
| EtherCAT Radar 子系統 | 無 Radar；LiDAR 為 CANopen、細節未知 | 同上，2026-09-24 |
| `db45d0e` 新增的 406 行 `CLAUDE.md` | 由 `52555e8` 改寫並修正；其後的入口文件精簡由本次整理接手 | commit `52555e8`（2026-09-28）；`git log --stat` |
| 未核准的 T020 mode-switch 草案 | 已依操作員要求移至系統垃圾桶；不得依舊草案操作硬體 | `docs/README.md`、`docs/archive/README.md` |
