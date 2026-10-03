# 專案長期記憶（Project Memory）

**只收：** 會影響未來工作的穩定偏好、重要決策與理由、可重現的陷阱、被取代的結論。
**不收：** 硬體數值與驗證狀態（主要位置：`docs/PROJECT_PLAN.md`、`docs/progress/`）、目前任務（`docs/HANDOFF.md`）、暫時輸出、完整對話、未驗證猜測、一次性失敗、任何密鑰／憑證／無關個人資訊。
**使用規則：** 每項附來源與日期。「易變」標記的項目使用前須重新確認。新增前先檢查是否已有同一事實的主要位置，有就引用，不複製。路由見 `docs/CONTEXT_INDEX.md`。

## 1. 穩定事實（指標，不複製內容）

| 事實 | 來源 | 備註 |
|---|---|---|
| git 根目錄是 `Dexmart/`，專案檔在 `robot_dog/` 底下；remote `origin` = `github.com/BenChang-dexmart/robot-dog` | `git remote -v`（2026-09-28）；使用者 2026-09-28 決定「先不動」、不重整結構 | 易變：remote 與可見性使用前重新確認 |
| 本機是硬體基準測試機，真實 CAN 馬達可能接在匯流排上 | 使用者確認 2026-09-28（`CLAUDE.md`） | 每次仍以 SessionStart 回報與操作員說法為準 |
| `docs/PROJECT_PLAN.md` 是架構與 gates 的權威；`docs/archive/task_list.md` 不是 | `CLAUDE.md`；`docs/archive/README.md` | |
| `dexmart_msgs` 用 `.idl`，因為 Lyrical `.msg/.srv` 轉接器在非 ASCII 路徑下損壞 | `README.md`、`docs/PROJECT_PLAN.md`（記錄環境：ROS 2 Lyrical、Python 3.14） | 易變：ROS 升級後需重新確認 |
| 正式 GUI 是 ROS 2 用戶端，不擁有 CAN socket；Direct Debug（`mit_panel`）是 commissioning／debug 用途 | `docs/PROJECT_PLAN.md`、progress §2 | |
| 全域 harness 在 `~/claude-harness`（機器本地 git repo），安裝到 `~/.claude-personal`；專案特有規則留在專案 `.claude/` | 自動記憶 `claude-harness`（2026-09-28）；`~/.claude-personal/settings.json` 內 hook 設定（2026-09-28 查證） | 機器本地，不在本 repo；換機器不保證存在。只適用舊帳號，新帳號見下一列 |
| 新帳號（`~/.claude`，auto 模式）的全域 harness 在 `~/claude-harness-v2`（機器本地，非 git），2026-09-30 以其 `install.py` 安裝、`--uninstall` 可還原；CAN 規則只有一份（專案 `.claude/hooks/can_guard.py`），全域 hook 在任何啟動目錄都執行它 | `~/.claude/.claude-harness-v2.json`（manifest）、`~/claude-harness-v2/README.md`（2026-09-30 查證） | 機器本地，不在本 repo；換機器不保證存在 |

## 2. 已確認偏好

- 使用者閱讀的文件與回覆用繁體中文（台灣用語）；程式碼、識別字、指令、路徑、commit message 用英文。來源：全域 `CLAUDE.md`。
- Claude 盡量自己完成工作，操作員只做最終成果驗收；只有可能讓馬達運轉或出力的訊號由操作員執行，其餘（讀、聽、FD 與 SDO 讀取、CAN 介面設定、`RX_ONLY`／`FD_ONLY` 的 driver）不必詢問；有危險的選擇先給操作員選項。來源：操作員 2026-09-30（取代舊偏好，見 §5）。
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
| 2026-09-30 | 多 bus 以**組合**實作：新增 `MultiBusMotorRuntime`，每條 bus 一個原封不動的單 bus `MitMotorRuntime`；`/motor_status` 維持單一訊息（bus 欄位彙總、細項進 `/diagnostics`），不改 IDL | 單 bus runtime 是 TX 圍籬所在，不動它就不會弱化任何既有檢查；避免改 IDL 與 GUI。代價：GUI 的「馬達 CAN」卡片只顯示彙總 | 操作員 2026-09-30 對話；`can_control/ros2/multibus_runtime.py`；`docs/PROJECT_PLAN.md` |
| 2026-09-30 | bus 故障策略提供 `isolate`（預設，只停該 bus）與 `all_stop`（全部 E-stop）；**站立時該用哪個尚未決定** | 計畫核准的預設是 isolate；但單邊放鬆的機器人可能比整體放鬆更危險，需操作員決定 | 本 session 討論；`bus_fault_policy` 參數 |
| 2026-09-30 | 保持位置採 GUI／ROS 端 20 Hz 重送；driver 的 0.35 秒命令逾時不動 | 逾時是斷線保護（SSH／GUI 掛掉→0.35 秒內 FD）；重送不放在 Qt 繪圖執行緒；被拒絕或服務不可用就釋放、不自動恢復 | 操作員 2026-09-30 選擇；`can_control/ros2/command_hold.py` |
| 2026-09-30 | 關節座標 `q = direction*(p − zero_offset)`；安全限位維持**原始**座標；`direction` 與 `zero_offset` 必須成對，兩者皆 null＝恆等；推算值只放 `config/motors.derived_proposal.json`，不寫 `motors.json` | 限位是在原始座標量到的；半套座標系會靜默地反向驅動（ID 9 事故的教訓）；`enabled_in_config` 才是實際啟用閘，`mapping_confirmed` 不是 | 讀碼（`motor_manager.py`、`panel_safety.py`，2026-09-30）；`can_control/motor_model.py` |
| 2026-09-30 | 遠端方式：筆電端 GUI 經 SSH 隧道連 IPC 上的 ROS 2，先評估 `rmw_zenoh`（apt 有 `ros-lyrical-rmw-zenoh-cpp` 0.10.6，**未安裝、未測**）；退路 `ssh -X` 在 IPC 上跑 GUI | DDS 預設 UDP 多播，SSH 隧道只轉 TCP | 操作員 2026-09-30 選擇；`apt-cache policy` |
| 2026-09-30 | 髖馬達（ID 1、4、7、10）的 A_HMI UART 被固定住、無法匯出：改由 CAN 側讀 `07-23/24/25`。`node6_cli preflight` 改為接受任意確認的 Node 1–15；裝置識別不符預設中止，需明確加 `--allow-unknown-identity`（證據會記錄 override）；`special enable/disable` 仍只限 Node 6 | 髖馬達範圍為 null 時 Enable 會被拒絕，且不能用 thigh／calf 的值外推（thigh 0/0/0、calf 32/0/600，同一種關節左右一致，髖馬達未讀＝`UNKNOWN`）；範圍不明就放寬會讓位置解碼比例錯誤 | `docs/evidence/2026-09-30_A_HMI_param_comparison.md`、`tests/test_sdo_preflight_node.py`（離線） |
| 2026-09-30 | CAN 側只讀重點參數（識別字串加 14 項，EEP）即可，不擴充 `preflight`；完整參數快照用 A_HMI 匯出。ID 10 因 CAN 接不上，改用 A_HMI 匯出並在登記表標示 | 操作員決定。A_HMI 匯出較齊全（384 筆），但原廠文件只定義其中 17 筆；A_HMI 與 CAN 對 5 顆的 14 項 70/70 相同（離線） | `docs/motor_can_params.md` |
| 2026-09-30 | `VELOCITY` 模式也要受位置安全範圍約束（驗證函式檢查回授位置在範圍內、邊界上不得往外推）；RX 執行緒失敗一律 fail-closed（disable 全部作用中馬達、bus 標記不健康、只有重啟節點能復原），`all_stop` 對此也生效 | 速度命令沒有自己的位置界限，加上 GUI Hold 會一直重送，可推過機構擋塊；RX 死掉後排程停止，沒有任何東西再監督回授過期 | `docs/reviews/2026-09-30_code_review.md`、`tests/test_velocity_limits.py`、`tests/test_runtime_rx_failure.py`（離線） |
| 2026-09-30 | 零點姿勢維持「站著」（腿接近拉直、垂直向下），不改趴姿；工程師表示參數之後還會調，零點粗略即可，粗略值只寫進提案檔並標 `PROVISIONAL`／`UNVERIFIED` | 限位維持原始碼、不依零點換算，所以粗略零點不放寬保護；沒有依據的值不編造 | 操作員 2026-09-30 |
| 2026-09-30 | 實體只有 9 顆馬達（缺 ID 5、11、12），「站起來」硬體上做不到；可交付的是 9 顆各自的設定與支援 12 顆的軟體 | 操作員確認；`standing_blockers` 中缺馬達的項目不會因零點粗略而消失 | 操作員 2026-09-30 |
| 2026-09-30 | 入口文件不再放易過期的事實：`CLAUDE.md`「Hardware status」改為指標、MUST 規則改寫成「只有槽內同時有 `mapping_confirmed`＋限位＋`enabled_in_config` 才算已調試」、`config/motors.json` 的欄位語意移到 `docs/PROJECT_PLAN.md`「Motor configuration」、測試通過數只記在 `docs/HANDOFF.md` §3；`README.md` 只保留實作摘要與證據邊界 | `CLAUDE.md`／`README.md` 一週內就與 `docs/motor_can_params.md` 矛盾（「只確認 ID 6、其餘 11 個未知」對「9 顆已讀參數」）；同一事實兩個位置必然漂移 | 本次整理（F6；`docs/reviews/2026-09-30_f6_f7_docs_and_commit_review.md`） |
| 2026-09-30 | Enable 後回授保鮮採 **A1**：`enable_motor` 鎖內原子接手（驗新鮮度 → 自行停 FD-only 輪詢 → FC）；排程器對「已 Enable、無命令」的馬達在回授 > 0.1 秒時以 ≤ `enable_keepalive_hz`（預設 5 Hz，0 關閉，只在 MOTION）重送 FC，回授 > 0.35 秒則 disable 加 FD；不放寬 0.35 秒與新鮮度檢查 | 原廠文件把回授時機列為 UNKNOWN，台架只看到 FD 有回覆；沒有 keep-alive 時 Enable 後第一個命令必被拒為 stale，GUI 的 Enable／Hold 是兩個按鈕。選 FC 而非零增益 MIT 幀或保持位置命令：FC 不帶目標、Enable 本來就送過、FD_ONLY／RX_ONLY 圍籬不變。這改變「已 Enable 閒置時什麼都不送」的舊不變量；驅動器對重送 FC 的反應 `UNVERIFIED`，Gate C 實測 | 操作員 2026-09-30 晚選擇；`can_control/ros2/motor_runtime.py`（`_keepalive_locked`）；`tests/test_enable_keepalive.py`（離線）；`docs/reviews/2026-09-30_ros2_gap_review.md` |
| 2026-09-30 | `/motor/set_mapping` 維持「指派即 `mapping_confirmed=true`」，不改 IDL | 操作員決定；GUI 對應頁的指派動作本身就是實體驗證步驟。與 `docs/HANDOFF.md` §2.4 第二題（直接寫進檔案的 true）不同，後者仍待答 | 操作員 2026-09-30 晚 |
| 2026-09-30 | 兩個 ROS 節點的參數在啟動讀取後全部鎖成唯讀（`set_descriptor(read_only=True)`，描述子要帶目前 type） | 參數只在 `__init__` 讀一次，`ros2 param set` 之前會回報成功但完全無效；尤其 runtime 把 `motor_tx_policy` 改成 RX_ONLY 不會停 TX，誤導方向不安全 | 同上；`tests/test_ros_nodes_mock.py`（離線） |
| 2026-09-30 | Claude 權限政策：只有可能讓馬達運轉或出力的訊號限操作員（`MOTION`、FC、MIT 命令、零點、SDO 寫入、NMT／SYNC／PDO）；讀、聽、FD 與 SDO 讀取（`cansend`／`canplayer` 逐 frame 白名單）、CAN 介面設定（只限 CAN 介面，匯流排被 DEXMART driver 持有時不改）、`RX_ONLY`／`FD_ONLY` 的 ROS driver（Gate A／B）不必詢問；編輯安全關鍵檔不問，改由 fence stamp（TX 路徑沒通過圍欄測試就不准 socketcan launch）與 Gate 報告附 diff 把關；停用 Semgrep Guardian plugin；狀態列用 harness 版（CAN LIVE）；新帳號採 auto 模式、不開沙箱 | 操作員要 Claude 自動做事、只驗收成果；危險只在「會轉」；程式碼層 TX 圍籬加 stamp 讓沒測過的 TX 路徑到不了硬體；沙箱看不到 `can0` | 操作員 2026-09-30 對話；`.claude/hooks/can_guard.py`、`~/claude-harness-v2/`（同日部署） |
| 2026-10-01 | 關節角 q 的定義跟 URDF（`CRA373_isaacsim/cra373.urdf`）一致：零位＝URDF 零位（膝蓋彎約 85–90°），小腿正＝伸（腳往後）、大腿正＝往後、髖正＝往機器狗右側（左右同角度不對稱） | 3D 模型與馬達用同一套角度，GUI 不必另加每關節固定偏移；腿拉直的姿勢可能超出 URDF 限位（小腿上限 +62°，拉直約需 +92°，計算值）。代價：標定時要量出對應 URDF 零位的原始值，方法 `TBD` | 操作員 2026-10-01 表單回答；`docs/design/ui_inputs.md` 第八輪；設計筆記 §9 |
| 2026-09-30 | `config/motors.json` 槽 6 的限位（−1.02／0.29／1.0／3.0／20／2）、`enabled_in_config: true`、`mapping_confirmed: true` 全部保留，由操作員核准（2026-09-30 深夜）；`JOINT_LIMIT_SOURCE_UNRESOLVED` 維持「縮小，未解除」 | 原本是未經核准的寫入（F7 報告 B5）；操作員選擇保留而非改回 false 或 HEAD。核准的是寫入，不是驗證：限位只來自 09-29 當次上電的手動行程內縮、ID 6＝`FR_calf` 仍是口述，Gate 驗證前槽 6 不算 commissioned（`CLAUDE.md` MUST） | 操作員在 session 表單回答，2026-09-30 深夜；`docs/HANDOFF.md` §2.1、§2.4 |

## 4. 可重現的陷阱

| # | 陷阱 | 如何確認／來源 | 因應 |
|---|---|---|---|
| P-1 | 從 `Dexmart/` 啟動 `claude`：專案 `CLAUDE.md` 與 `.claude/` hooks 不會在啟動時載入 | 2026-09-28 那個 session 從 `Dexmart/` 啟動，啟動內容只有使用者層 `CLAUDE.md` 與自動記憶（觀察）；hooks 載入規則依 `CLAUDE.md` | 從 `robot_dog/` 啟動；`Dexmart/CLAUDE.md` 只是提醒，不取代專案入口與 hooks |
| P-2 | 文件引用程式碼行號（如 `:670-672`）會隨修改漂移 | 2026-09-28 核對當日仍正確，但無機制保證 | 文件改引用符號名稱（`_send_locked`）；引用行號時附日期 |
| P-3 | 「READ-ONLY SDO」不等於匯流排上沒有 TX（SDO upload request 是 TX） | `docs/evidence/README.md` | 描述證據時分清 read-only 參數與 bus TX |
| P-4 | 回授 error code 0 不代表伺服已致能；frame 計數增加不代表有動作 | progress §4、§5、§10 | 不以這兩者推論「馬達動了／已致能」 |
| P-5 | 修改 `SHA256SUMS.txt` 已列入的檔案（含 `docs/README.md`、`docs/PROJECT_PLAN.md`、`docs/HANDOVER_GUIDE_zh-TW.md`、程式碼與 config）會使 `sha256sum -c` 失敗 | 2026-09-28 修改前全部 OK；`CLAUDE.md` 系列不在清單內 | 有意修改後於正式交付前依 HANDOVER 重新產生；不要為了通過檢查而隱藏差異 |
| P-6 | 編輯 Claude Code harness（專案 `.claude/`、`~/.claude` 的設定／hooks／skills、`~/claude-harness*`）會觸發 `can_guard` 的 ask；安全關鍵檔自 2026-09-30 起不再 ask（原本也會） | `.claude/hooks/can_guard.py` 的 `decide_file`、`is_harness`（2026-09-30 讀碼） | 這是預期行為，由操作員逐次核准；不要繞過 |
| P-7 | 舊 `can0`／`gs_usb`／`1 Mbps` 是 bench 專用，不是量產介面分配 | progress §8、`docs/PROJECT_PLAN.md` | 不寫死；介面名稱須由操作員在目標主機確認 |
| P-8 | 把 `sandbox.failIfUnavailable: true` 寫進設定前沒確認沙箱能起來：設定**即時**套用，沙箱起不來時該 session 的 Bash 全數失敗，新 session 也會拒絕啟動 | 2026-09-29 實際發生：錯誤 `apply-seccomp: write /proc/self/setgroups`，根因是 Ubuntu 內建 AppArmor `bwrap-userns-restrict` 擋下巢狀 user namespace；單層 `bwrap --unshare-user` 能跑不代表沙箱能起來 | 先裝 `bubblewrap`／`socat`、換 AppArmor `bwrap` profile，並確認沙箱起得來，再寫入設定；細節在 `~/claude-harness/README.md`（機器本地） |
| P-9 | 在沙箱內跑 `git status` 會多出 `.bashrc`、`.gitconfig`、`.mcp.json`、`.idea` 等未追蹤項目 | 這些是沙箱遮蔽用的 `/dev/null` 掛載點，只存在於沙箱視圖（從沙箱外 Read 確認磁碟上不存在） | 不要 stage 它們；判斷真實 git 狀態時忽略這些名稱 |
| P-10 | mock backend 測不到命令逾時：`step_scheduler_once` 在 `backend != "socketcan"` 時直接 return，所以「一次 `/motor/set_command` 只維持 0.35 秒就被 disable」在 mock launch 下看不出來 | 2026-09-30 讀碼（`motor_runtime.py`）；`tests/test_command_hold.py::test_single_command_is_disabled_by_driver_after_timeout` | 逾時、重送、E-stop 一律用假 transport 加模擬時鐘測；不要拿 mock launch 通過當證據 |
| P-11 | 前後同側小腿的馬達位置符號相反（ID 3 p 增加＝伸、ID 6 p 增加＝收），不能把後腳的 `direction`／零點直接複製到前腳 | `docs/evidence/2026-09-29_id123_bench_limits_and_nudge.md` §1、`2026-09-29_id6_bench_joint_limits.md` §1 | 用 `can_control/joint_frame_derivation.py` 推算並保留 `UNKNOWN_NEEDS_BENCH`；hip／thigh 的前後關係至今沒有量測 |
| P-12 | 過轉（超過機構行程）的後果不是理論風險，且各顆外殼材質不同、後果差很大：ID 9（RL_calf）**塑膠外殼**過轉裂開、**連接的金屬腳機構件也彎曲變形**（馬達本身仍可正常動作，機構完整性未確認）；ID 6（FR_calf）**金屬外殼**同樣卡住只會咖咖聲、不裂不彎。其餘馬達外殼材質未知 | 2026-09-29 深夜操作員在另一台機器用 UART＋A_HMI 對 ID 9 做動作測試時實際發生（人工觀察，硬體損壞）；commit `eae9a38`；`docs/HANDOFF.md` §4 | 阻塞條件不因換機器／換工具（ROS 2、`node6_cli`、A_HMI 皆同）而失效；個別 commissioning 前不假設外殼材質或機構強度，逐顆確認；彎曲的機構件用於後續組裝前先確認是否更換／校正。（本列原為 P-10，2026-09-30 的未 commit 整理曾把它覆寫成 mock 逾時的陷阱；本次還原並重新編號） |
| P-13 | auto 模式分類器以 `[Self-Modification]` 拒絕 Claude 部署自己的 harness（`.claude/` hooks、設定） | 2026-09-30 實際發生；操作員明確要求後重試才通過 | harness 變更由 Claude 準備、操作員明確要求後才部署；被拒絕時不換工具、不拆指令重試 |
| P-14 | `.claude/settings.local.json` 從 git 根目錄（`Dexmart/`）載入，從 `robot_dog/` 啟動也會生效（Claude Code ≥ 2.1.211） | 官方 permissions 文件原文（2026-09-30 讀）；當時該檔含 `Bash(gh auth *)`、`Read(//home/…/**)` 等過寬 allow | 保持 `Dexmart/.claude/settings.local.json` 精簡（2026-09-30 已清理） |
| P-15 | WebFetch 的摘要會編造官方文件內容 | 2026-09-30：hooks 頁的 WebFetch 摘要寫「hook 的 allow 會蓋過 deny 規則」「分類器會學習」，與原文相反 | 查 Claude Code 行為用 `curl -sL <頁面>.md` 讀原文再 grep |
| P-16 | 用 `importlib` 依路徑載入含 `@dataclass` 的模組卻沒放進 `sys.modules`，Python 3.14 在 dataclass 處理時 `AttributeError` | 2026-09-30 開發 guard 時實際發生（離線） | hook 用一般 class，或載入前先放進 `sys.modules` |
| P-17 | Semgrep Guardian plugin 未登入時，PreToolUse 擋 Edit；Write 可過，但每次寫檔後 PostToolUse 報錯 | 2026-09-30 本機觀察 | 已停用（`enabledPlugins` 設 false）；需要掃描改用本機 semgrep |
| P-18 | 這台機器的 shell `python3` 是 `Dexmart/mit_sdk/.venv/bin/python3`（PATH 第一個），缺 `em`（empy），`import rclpy` 與 `dexmart_msgs` 都會失敗；colcon 與 `ros2` 指令用的是 `/usr/bin/python3`，所以 build 與 launch 正常 | 2026-09-30 `which -a python3`、`python3 -c "import rclpy"` 觀察；colcon build log 記錄 `/usr/bin/python3` | 任何要 import rclpy 的東西（ROS 層測試、行程內節點、`ros2 param` 探測）用 `/usr/bin/python3` 並 source workspace；文件的 `python3 -m pytest tests` 在 venv 下會把 `tests/test_ros_nodes_mock.py` 整檔 skip（仍全綠，但少 9 項） |
| P-19 | 從專案根目錄裸跑 `pytest`（不指定路徑）永遠收集不完：`ros2_ws/src/can_control` 是指回根目錄的 symlink，pytest 跟進去無限遞迴 | 2026-09-30 `pytest --collect-only` 60 秒被 timeout 殺掉 | `setup.cfg` 的 `[tool:pytest]` 已設 `testpaths = tests` 與 `norecursedirs`；指定路徑的呼叫（如 `.claude/hooks`）不受影響 |
| P-20 | 硬體 Gate 若用預設 ROS domain，會與同機其他 session 的 mock launch 共用 graph：節點名重複、`ros2 param get` 讀到對方的 `backend=mock`、探測數據混入 mock | 2026-09-30 17:35 ROS Gate A run1 撞到本機另一 session 殘留的兩個 mock launch（`docs/evidence/2026-09-30_ros_gate_a_rx_only_can0.md`） | 每次硬體 Gate 都設專用 `ROS_DOMAIN_ID` 加 `ROS_LOCALHOST_ONLY=1`，記錄前先看 `ros2 node list` 只有自己的節點；`docs/checklists/ros_gate_a.sh` 已內建；背景 mock launch 用完要清乾淨（`pgrep -f 'dexmart_(motor|imu)_driver --ros-args'`） |
| P-21 | CAN guard 掃描腳本時，**註解裡的反引號**也會被當成命令替換解析：`ros_gate_b.sh` 的註解含 `ip link set` 加反引號，被拒為 `ip link: no interface named`（`bash -n` 也一樣） | 2026-09-30 深夜寫 Gate B 腳本；改成無反引號後放行 | 給 guard 掃描的腳本（含註解、heredoc 說明文字）不要用反引號；`ip link set` 只能寫字面介面名稱（`can0`、`can1`），所以腳本用 `case` 展開字面行 |
| P-22 | 在這台機器開 GUI（`dexmart_ros_gui`、`QApplication`）會死於 `symbol lookup error: /snap/core20/.../libpthread.so.0: undefined symbol: __libc_pthread_init`，exit 127；桌面 session 匯出 VS Code snap 的 `GTK_PATH`、`GIO_MODULE_DIR`、`XDG_DATA_DIRS`、`LOCPATH` 等，換終端機也沒用 | 2026-10-01 Gate C 準備時重現：default／xcb／wayland 皆失敗，拿掉這些變數後 `QApplication ok xcb`（僅測視窗系統啟動，未測完整 GUI；哪一個變數是主因 `UNKNOWN`） | 用 `docs/checklists/ros_gui_clean.sh`（`env -u` 拿掉 snap／GTK 變數再 `ros2 run can_control dexmart_ros_gui`）；`ros2 launch` 帶 GUI 在這個環境也會同樣失敗（driver 不受影響），GUI 要另外啟動 |
| P-23 | GUI「Mapping / Commissioning」的 Detected ID 下拉預設是 Unassign；選到已指派的槽時按「Assign / Save Mapping」會**取消指派並立刻寫入 `config/motors.json`**（slot 6：`motor_id` 6→null、`mapping_confirmed` true→false），馬達隨即永遠 OFFLINE，Enable 灰掉 | 2026-10-01 10:14 Gate C 測試中發生，`config/motors.json` mtime 與內容、`PROJECT_MEMORY` 無其他槽受影響；10:24 Discover＋指派還原 | `gui.py` 已加「取消已指派的槽」確認；`ros2 service call /motor/set_mapping` 在 driver 持有匯流排時被 guard 擋，還原只能在 GUI（Discover → 選 ID／槽 → Assign）；保持馬達 Hold 或 Enable 時不要碰這個分頁 |
| P-24 | GUI 的 Apply 只送一次，0.35 s 後 driver 逾時失能（人手來不及補勾 Hold）；勾 Hold 的當下就用欄位值開始 20 Hz 重送，不需先 Apply。Raw MIT 目標欄過去預設 0.000（離目前位置很遠），單次命令曾讓腿往 0 移 0.12 rad | 2026-10-01 Gate C：第一個 MIT 幀 `p_des`＝0.0，0.363 s 後 FD | 正確順序：Enable → Raw MIT（現在會自動填目前位置）→ 勾 Hold → 改目標再 Apply；小 Kp 遇到靜摩擦（約 0.5–0.9 Nm）會有死區，步長要大於 摩擦÷Kp，且 Kp×誤差不受 `max_torque` 限制，所以 Kp 逐步加 |
| P-25 | ID 6 行程內的阻力區（p −0.82～−0.45）與 Gate C 看到的 0.5–0.9 Nm 靜摩擦，操作員說是**馬達連桿彎曲頂到**，不是驅動器或馬達本身的特性 | 2026-10-01 操作員口述（未量測、未驗證；是 ID 6 這條腿的連桿或別條，`UNKNOWN`） | 阻力數字、09-29 的限位（−1.02／0.29 來自手動行程，含這個干涉）與摩擦估值都不能當驅動器參數；不要用拉高 Kp 去穿過機構干涉；要量馬達本身需脫開連桿；`JOINT_LIMIT_SOURCE_UNRESOLVED` 狀態不因此改變 |
| P-26 | 馬達**上電瞬間**會在匯流排上造成 stuff error，接收錯誤計數 REC 衝到 255，`can0` 進 ERROR-PASSIVE；driver 啟動時看到 passive 就把 TX 鎖住（`motor TX interlocked`），Discover／Safe Poll 全灰。另一種情況：馬達沒上電時送 FD 會沒有 ACK，TEC 升到 128 也進 ERROR-PASSIVE，每按一次 Discover 都會再推 | 2026-10-01 11:17（無 ACK，錯誤幀 `20000024#0030000000008000`）與 11:28–11:32（上電錯誤幀 `2000000C#00300400000000FF`，boot-up `701#00`–`703#00`）；與 09-30 Gate A 重跑一致 | 順序：馬達全部上電、穩定後再重設 `can0`（`ip link set can0 down`／`type can bitrate 1000000`／`up`，沒有 driver 持有介面時）→ 確認 ERROR-ACTIVE → 才啟動 driver；之後不要讓馬達再斷電上電。可先零 TX 用 `candump` 聽 boot-up（`70n#00`）確認接線。馬達沒上電時不要按 Discover |
| P-27 | agent 定義檔（`.claude/agents/*.md`）的 `description:` 值裡有「: 」（冒號加空白）時 YAML 解析失敗，Claude Code 靜默不載入該 agent，呼叫時才出現 `Agent type 'pm' not found` | 2026-10-01 `/doctor`：`pm.md`、`ui-designer.md` 都中，ui-designer 從建立起就沒載入過 | 值含冒號、`#` 或引號時整段用雙引號包起來；新增或修改 agent 後用 YAML 解析一次 frontmatter（例：`yaml.safe_load`）再交付 |
| P-28 | `pkill -f '<pattern>'` 會殺掉自己的 shell：pattern 出現在 `bash -c` 的命令文字（含背景工作的腳本）裡就會自我比對 | 2026-09-30 本機 Claude session 實際發生（來源：Claude memory `bench-machine-claude-session-pitfalls`，今天未重現） | 用括號 pattern，如 `pkill -f '[d]exmart_motor_driver --ros-args'`，或用 PID 殺 |
| P-29 | 在非互動 `bash -c` 內背景執行 `ros2 launch … &` 會忽略 SIGINT：`kill -INT $LP; wait $LP` 會卡住，改送 SIGTERM 則留下孤兒 driver 行程（殘留 launch 會汙染預設 ROS domain，見 P-20） | 2026-09-30 本機三輪 Gate A 的做法（來源同 P-28，今天未重現） | `timeout -s INT <秒數> ros2 launch … &` 再 `wait`，結束後用 `pgrep -f '[d]exmart_(motor\|imu)_driver --ros-args'` 掃行程確認清乾淨 |
| P-30 | `candump -e` 與 `-L` 不相容；gs_usb 轉接器不回報 BERR-REPORTING 也沒有 berr-counter，錯誤幀是看 REC/TEC 的唯一管道 | 2026-09-30 本機觀察（來源同 P-28；錯誤幀格式的實例見 P-26） | 記錄錯誤幀用 `candump -L 'can0,0:0,#FFFFFFFF'`；candleLight 風格錯誤幀的 TEC 在 data[6]、REC 在 data[7]（此為 memory 記載，未對照原始碼確認） |
| P-31 | GUI（ROS client）在 Enable 失敗後「保險起見」送 `/motor/enable(false)` 並不安全：driver 明確拒絕時馬達本來就沒 enable，這個 Disable 會清掉同關節別的 client 的 target，`MOTION` 下還送 FD 讓出力中的關節失去扭力；`FD_ONLY` 下每按一次確認都多一個 FD | 2026-10-01 GUI 第二階段 reviewer 第二輪（讀碼：`motor_runtime.enable_motor`、`motor_manager.request_disable`，mock／離線） | 只在傳輸失敗（呼叫拋例外、future 取消）或回覆逾時才補 Disable（`can_control/hmi/live.py` `TRANSPORT_FAILED`）。driver 送 FC 拋例外的那條路徑由 driver 自己補 FD（2026-10-01 20:0x 修，`motor_runtime.enable_motor`，mock／離線；HANDOFF §2.10），GUI 不必比對 driver 文字 |

## 5. 被取代的結論（保留追溯）

| 舊結論 | 現行 | 取代依據與日期 |
|---|---|---|
| 「真實硬體只由使用者驅動；Claude 只準備指令」（§2，舊全域 `CLAUDE.md`）；「硬體授權只限單次操作、單次 session，絕不存成長期通行證」（`CLAUDE.md`） | 只有可能讓馬達運轉或出力的訊號由操作員逐次執行；其餘由 Claude 直接做、guard 逐一檢查；Gate A／B 是長期許可 | 操作員 2026-09-30；本檔 §3 同日決策列 |
| 個人設定採 `acceptEdits`、停用 auto、Bash 沙箱（§3，2026-09-29） | 只適用舊帳號 `~/.claude-personal`；新帳號 `~/.claude` 採 auto 模式、不開沙箱（沙箱看不到 `can0`），全域 harness 改用 `~/claude-harness-v2` | 操作員 2026-09-30 |
| 9 顆馬達可用、3 顆不可用 | 設備清單回報 12 顆在手；仍未做全匯流排探索 | progress 「OUTDATED_INFORMATION_FOUND」，2026-09-24 |
| 設備清單「12 顆在手」 | 12 顆是總數；公司手上實際 9 顆（編號 1–9），編號 10–12（左前腿）不在本機：2 顆在中研院、1 顆送修，哪一號送修待確認。**操作員口述，未經硬體驗證**；位置屬易變，現況以 `docs/HANDOFF.md` 第 4 節為準 | 操作員口述，2026-09-29 |
| 「公司手上 9 顆（1–9）、FL 10–12 不在本機」 | 2026-09-29 深夜實測接線掃描：ID 1/2/3/4/6/7/8/9/10 在線，ID 5/11/12 無回應——ID 10（FL_hip）反而在線，ID 5（FR_thigh）反而缺席。**注意：腿別／關節對應規則（RR=1-3、FR=4-6、RL=7-9、FL=10-12）本身經操作員確認無誤，被取代的只是「哪些顆現場實際有」這份清點，不是對應規則。** 原因未確認（接線／電源／先前清點口述有誤皆有可能），實際可用顆數待下次接線重新確認 | 人工 bench FD-ping 掃描（非 ROS 2、非正式 Gate B discovery），2026-09-29 深夜；操作員確認對應表，2026-09-29 深夜；`docs/HANDOFF.md` §3–4 |
| ID 5 無回應「原因未確認」；`config/motors.json` slot 5 登錄 ID 5 | 操作員確認**沒有 5 號馬達**；slot 5（FR_thigh）改為未指派（`motor_id: null`），FR_thigh 實際馬達 ID `UNKNOWN`；登錄 9 顆（1/2/3/4/6/7/8/9/10）。**操作員口述，未經硬體驗證** | 操作員口述，2026-09-29 晚；`docs/HANDOFF.md` 2026-09-29 晚驗收一節 |
| 單一馬達 CAN 匯流排（單一 `motor_can_interface`）；「CAN 擴充接頭未到就無法多顆同接」 | 操作員口述：每個擴充接頭接 6 顆、前後兩個接頭各自是獨立匯流排，加 IMU 共 3 個 CAN 通道；driver 已支援多 bus（離線）。**未經硬體驗證**：擴充接頭是否已到、每條 bus 上實際是哪幾個 ID、與 2026-09-29 單一 `can0` 掃到 9 顆的紀錄如何並存，皆未確認 | 操作員 2026-09-30 |
| 「第一版只針對 ID 6」（`docs/HANDOFF.md` §1，2026-09-29） | 交付目標：12 顆馬達＋IMU＋IPC 上 ROS 2＋筆電端 GUI 遠端控制；軟體支援 12 顆、實機驗收現有顆數；要 ROS 2 driver 跑真 CAN 的證據；10 月中 | 操作員 2026-09-30 |
| ID 5、11、12 無回應「原因未確認」 | 操作員：馬達不足 12 顆（實體約 9 顆）；具體缺哪幾顆未逐一確認，與「沒有 5 號馬達」的口述一致。RL_calf（ID 9）修復後才列入驗收 | 操作員 2026-09-30 |
| 尚未做過 MIT 動作測試 | Motor 6 已有人工 bench 的 FC／FD 與週期速度命令觀察（ROS 2 以外） | 同上，2026-09-24 |
| EtherCAT Radar 子系統 | 無 Radar；LiDAR 為 CANopen、細節未知 | 同上，2026-09-24 |
| `db45d0e` 新增的 406 行 `CLAUDE.md` | 由 `52555e8` 改寫並修正；其後的入口文件精簡由本次整理接手 | commit `52555e8`（2026-09-28）；`git log --stat` |
| 未核准的 T020 mode-switch 草案 | 已依操作員要求移至系統垃圾桶；不得依舊草案操作硬體 | `docs/README.md`、`docs/archive/README.md` |
| 髖馬達（ID 1、4、7、10）的 A_HMI 無法匯出，全部改由 CAN 側讀 `07-23/24/25`（本檔 §3，2026-09-30 上午） | ID 1、4、7 已由 CAN 讀到；**ID 10 反過來**：CAN 接不上，改用 A_HMI 匯出（`docs/機器狗馬達數據/motor10.PELB`），值標示為 A_HMI（非 CAN）；ID 10 的 CAN 側未讀 | 操作員 2026-09-30；`docs/motor_can_params.md` |
| `direction`／`zero_offset` 只在載入時驗證、runtime 未套用，`/joint_states` 為馬達原始座標（HANDOFF，2026-09-29 晚） | 2026-09-30 起已套用：`q = direction*(p − zero_offset)`，限位維持原始座標；`config/motors.json` 沒有任何槽設定，所以現況行為與未套用時相同 | 本檔 §3 同日決策列 |
| 除 ID 6 外各顆 MIT 範圍為 null／未讀；calf 出廠可能皆為 ID 6，RR_calf、FR_calf 的實際設定未逐一確認（HANDOFF，2026-09-29；後者為操作員口述） | 2026-09-30：9 顆重點參數完成並把範圍寫入 `config/motors.json`（ID 10 為 A_HMI）；calf 三顆 `09-19` 由 CAN 讀到 3／6／9，各自不同；9 顆同時在同一匯流排的重複 ID 檢查未做 | `docs/motor_can_params.md`；操作員 2026-09-30 |
| 「只有 Motor ID 6 實體確認、其餘 11 個 ID 皆 `UNKNOWN`」；「CAN 擴充接頭未到 → 12 顆探索、重複 ID 檢查、同匯流排運轉 `BLOCKED`」（HANDOFF §4，2026-09-29） | 在手 9 顆（ID 1–4、6–10）驅動器參數已讀；關節對應、方向、零點、限位除 ID 6 外仍 `UNKNOWN`。擴充接頭是否已到 `UNKNOWN`；7 顆已串在同一條 can0 做 SDO 讀取（口述），但探索、重複 ID 檢查、多馬達運轉未驗證 | 操作員 2026-09-30；`docs/HANDOFF.md` §4 |
| 槽 6 的限位與 `enabled_in_config`／`mapping_confirmed: true` 寫入「沒有核准紀錄，`motors.json` 不先 commit」（F7 報告 B5；`docs/HANDOFF.md` §2.1） | 操作員核准全部保留；`motors.json` 可 commit（仍只在操作員要求時）；核准不等於 Gate 驗證 | 操作員 2026-09-30 深夜；本檔 §3 同日列 |
| `JOINT_LIMIT_SOURCE_UNRESOLVED`＝「Motor 6 在某些位置卡住／喀聲，來源與安全範圍未知；不做更多動作測試、不提高速度／Kd／力矩」（2026-09-24 progress §6；`CLAUDE.md` MUST，至 commit `eae9a38`） | **縮小，未消失：** 2026-09-29 人工 bench 量到 ID 6 手動行程約 [−1.07, +0.34] rad（原始碼、零點未知），slot 6 的安全限位由其內縮而來，所以「安全範圍未知」這半句已由當次量測取代；**卡住的來源（機構擋塊或驅動器側限制）仍 `UNKNOWN`**，兩端是否為擋塊未確認。2026-09-29／30 的未 commit 整理曾把這個名稱從 `CLAUDE.md` MUST、`README.md`、`HANDOFF.md`、本檔 P-10 與 2026-09-24 progress 報告（整段 §6 與矩陣列）刪除而沒有登記；2026-09-30 晚已把 progress 報告還原到 HEAD，其餘文件改為「名稱保留、狀態縮小」，MUST 規則不再單獨列它（一般規則「不驗證就不動」已涵蓋）。操作員 2026-09-30 深夜確認維持「縮小，未解除」，不是宣告解除 | `docs/evidence/2026-09-29_id6_bench_joint_limits.md` §1–2；本次整理 2026-09-30 |
| 「驅動器是否對每一幀都回授、回授時機」只有原廠 UNKNOWN，Enable keep-alive 依假設設計（本檔 §3，2026-09-30） | 2026-09-30 18:02 ROS Gate A 重跑（硬體、RX_ONLY、零 TX）：ID 6 上電只送一個 CANopen boot-up `706#00`，之後約 60 秒沒有任何幀 → **閒置驅動器不主動回授、無 heartbeat（OBSERVED，單顆單次）**；keep-alive 的前提成立，keep-alive 本身仍 `UNVERIFIED`。另：`can0` ERROR-PASSIVE 為 REC 飽和 255／TEC 0，driver 互鎖會擋 Gate B，前置為重設介面 | `docs/evidence/2026-09-30_ros_gate_a_rx_only_rerun_1802.md` |
| `/motor/set_command` 在 E-stop 鎖住時回 `mock E-stop is latched`（`docs/design/2026-10-01_hmi_design_note.md` §10-5、Q12；`docs/HANDOFF.md` §2.9） | 改為 `software E-stop is latched`（`panel_safety.py`、`motor_manager.py`），與 `motor_runtime.py` 一致；`/motor_status` 同日加 `frame_active`／`direction`／`zero_offset`／`mapping_confirmed`，取代「MotorStatus 無標定欄位、GUI 一律顯示未標定」的前提（GUI 尚未讀取） | 改字是因為真 CAN 也會出現這句；2026-10-03，mock／離線，`reviewer` 審過；`docs/HANDOFF.md` §6 |
| 姿勢模式在 ROS 下一律停用，直到 Gate C2「19 秒沒有 FD」在 6 號台架解決（`docs/design/2026-10-02_pose_mode_decisions.md`，2026-10-02） | 2026-10-03 操作員要求開放：GUI 加 `--allow-pose-ros`，預設仍關；開啟後需 driver 回報 `frame_active` 與 `tx_authorized`，中途失去授權即全部 Disable。**Gate C2 命名阻塞項沒有解除**，台架重現（操作員以 `MOTION` 執行）仍未做；旗標只是把「上實機前先解決」的責任交給操作員。mock／離線，未硬體驗證。 |
| 零點姿勢＝「站著」（腿接近拉直、垂直向下）（§3，2026-09-30） | 關節角 q 的定義跟 URDF 一致，零位＝URDF 零位（膝蓋彎約 85–90°）；站姿仍可當量測姿勢，但要換算到 URDF 零位（方法 `TBD`） | 操作員 2026-10-01；§3 同日列 |
| 對角腿伸縮 q 變化方向相同（FL＝RR、FR＝RL）（`docs/HANDOFF.md` §4，操作員口述 2026-09-30，待驗證假設） | 操作員口述：前後腳裝法一樣、不鏡像；6 號 p 增加＝腳往後、p 減少＝腳往前（**未驗證**）。依 URDF（小腿正＝腳往後）推論 6 號方向＝+1。與 `docs/HANDOFF.md` §3「ID 6 收＝p 增加」、ID 3／6 前後相反的觀察、`config/motors.derived_proposal.json` 的 ID 6 方向 −1 衝突，原因 `UNKNOWN`（「收／伸」的說法可能不一致）；下次台架用「腳往前／往後」重量 ID 3、6 | 操作員 2026-10-01 表單回答；`docs/design/ui_inputs.md` 第八輪 |
| ID 6 行程內的阻力區（p −0.82～−0.45）與 Gate C 看到的 0.5–0.9 Nm 靜摩擦是 ID 6 的特性（P-25 原為「連桿彎曲頂到」） | 2026-10-01 操作員口述：**ID 6 的連桿已修好，可正常、無異常阻力地動**。所以 09-29 的阻力剖面、手動限位 −1.02／0.29、Gate C 的死區與追蹤精度結論，都是**連桿彎曲狀態**下的量測，不能代表修好後的 ID 6；修好後需重新量行程並重做 Gate C（未做，`UNVERIFIED`）。`config/motors.json` slot 6 的限位仍是舊值，是否過保守或過鬆 `UNKNOWN` | 操作員口述 2026-10-01（未量測）；P-25 保留不刪 |
