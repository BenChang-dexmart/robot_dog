# CAN guard 需求（2026-10-08）

操作員在 mit_hmi 對話裡用 grill-me 逐題確認的結論。這份文件只寫需求，實作交給 harness 對話。現況事實來自 2026-10-08 對 `~/claude-harness-v2/hook.py`、`.claude/hooks/can_guard.py`、`~/.local/state/dexmart/guard.jsonl` 的唯讀調查。

## 不變的原則

- 會讓馬達運轉或出力的動作只由操作員在自己的終端機執行。Claude 準備指令與說明，操作員執行，Claude 再讀紀錄與 candump 整理結果。guard 改完後這條分工不變。
- guard 判斷不出內容、且看得到 CAN 相關字眼時，擋下，不放行。
- 範圍只有 CAN guard（`can_guard.py` 與全域 `hook.py` 的 `relay()`）。fence stamp、statusline 等其他 harness 功能不在這次範圍。
- 補漏洞只補實際使用會遇到的；刻意構造的繞過手法繼續記在 `HARNESS.md` Known limits（2026-10-04 的決定）。
- Codex 寫入模式（`/codex:rescue`、`--write`）完全繞過 guard：維持「實機上只用 Codex 唯讀審查」的規則，不在 guard 裡處理。

## 三種結果

操作員自主讓 Claude 跑時不會運轉馬達，所以自主工作不能卡在確認視窗。「詢問」只留一類。

| 結果 | 內容 |
|---|---|
| 詢問（操作員按確認） | 修改 guard 本體：`.claude/hooks/can_guard.py`、`~/claude-harness-v2/hook.py`、各 settings 檔裡的 hook 設定。只在操作員要求改 harness 時才會發生。 |
| 一律擋 | 會讓馬達運轉或出力的：FD 與 SDO 讀取以外的 frame（FC、FE、MIT、SDO 寫入、NMT、SYNC、PDO…）；無法檢查內容的傳送工具（cangen、cangw…）與迴圈或 xargs 裡的 `cansend`；TX policy 設為運轉模式、`special enable`；送 CAN 的程式碼；匯流排被驅動程式占用時改介面或呼叫 `/motor/*` 服務；沒有 stamp 的 socketcan 啟動；手寫 fence stamp；改既有的 `docs/evidence`；改非 CAN 的網路設定。 |
| 一律擋 | 判斷不出內容（`eval "$(…)"`、`bash <(…)`、管線送給 shell、指令名稱來自變數或 `$(…)`），而且整段文字出現 CAN 字眼：傳送工具名、`can0`／`can1`／`vcan*` 等介面名、`AF_CAN`、`PF_CAN`、`CAN_RAW`、`import can`、`can.Bus`、`motor_tx_policy`。擋下時附原因，Claude 改寫成 guard 看得懂的寫法，不需要等操作員。 |
| 放行 | 判斷不出內容但沒有 CAN 字眼（例：`eval "$(dircolors -b)"`、同一行寫腳本再執行、管線送給 python、超過 1 MB 的檔案）；harness 的其他檔案（記憶、skill、agent、statusline）；讀取與監聽、設定 CAN 介面、FD、SDO 讀取（照舊）。 |

已知剩餘風險：完全不含 CAN 字眼、卻能讓馬達動的指令（例：執行下載來的腳本）會被放行。這要刻意繞才做得到；靠驅動程式預設 RX_ONLY、fence stamp 與實體急停。

## 要修的誤擋

1. **`$(…)` 內的 `|` 被當成分段點**（根本原因）：`scan_segments` 不追蹤 `$(…)` 的巢狀，`t=$(echo "$v" | cut …)` 被切成 `t=$(echo "$v"`，`strip_wrappers` 丟掉賦值後剩 `$v` 當指令名稱而拒絕。同一原因造成 2026-10-07 `build_windows_exe_wine.sh` 的 `'$v'`、`task-done` 的 `'$plan)'`、2026-10-04 的 `'$true'`。
2. **`$(…)` 加傳送工具整段拒絕**（`can_guard.py` 約 1326 行）：縮小成只拒絕含 `$(…)` 的那一段；其他段落的 `cansend` 照原規則逐行檢查。前提是第 1 項先修好。
3. **motion 規則太寬**：shell 指令與設定檔目前是「整段文字同時出現 motion 一詞與 `motor_tx_policy`」就拒絕；改成和 Python 用的 `MOTION_IN_CODE` 一樣，限同一行或同一個設定項。寫入 `.json`／`.yaml` 時只要指令裡有 motion 一詞就拒絕的規則也一併縮小。
4. **不改**：迴圈裡的 `cansend` 維持拒絕（guard 不建 shell 關鍵字模型）；要對多個 node 送 FD 或 SDO 讀取時，一行寫一個 `cansend`。

## 要補的漏洞

1. 確認 subagent 與 Workflow 的工具呼叫也經過 PreToolUse hook，加一個可重跑的檢查。
2. 用數字常數開 CAN socket（例：`socket.socket(29, 3, 1)`）要算進 `CAN_API`。
3. 用 `os.write(sock.fileno(), …)`、`.write(` 寫 CAN socket 要算進 `TX_CALL`。

## 測試與文件

- `relay()` 補測試：詢問（只限 guard 本體）、拒絕、guard 內部錯誤、判斷不出且有 CAN 字眼、判斷不出且沒有 CAN 字眼。2026-10-08 09:20 的 `relay()` 修改目前沒有測試。
- 稽核紀錄 `guard.jsonl` 改成記最終結果（`relay()` 改寫之後），不只記 guard 自己的判斷。
- 更新 README、`HARNESS.md`、`hook.py` 說明裡過時的「詢問一律拒絕」（`ASK_AS_DENY`）。
- 完成標準：
  - 現有 guard 測試（409 項）與指令語料（`guard_corpus.jsonl`）全部通過，危險指令仍被擋。
  - 新增放行測試組：從 `guard.jsonl` 把拒絕與詢問的紀錄逐筆分類成誤擋或正確擋下，誤擋的指令全部改成放行。
  - harness 測試（`~/claude-harness-v2/tests`）通過。

## 實作順序

1. commit 2026-10-07 未 commit 的 ruff 例外（`TRUSTED_LARGE_BINARIES`，稽核紀錄中 110 次詢問），commit 前跑 guard 全部測試。
2. 修 `$(…)` 切分（誤擋第 1 項）。
3. 依「三種結果」調整 `relay()`，同時補 `relay()` 測試、更新文件、稽核紀錄改記最終結果。
4. 誤擋第 2 項。
5. 誤擋第 3 項。
6. 三個漏洞。
7. 從稽核紀錄分類誤擋，建成放行測試組，驗收。

## 備註

- `~/claude-harness-v2` 不是 git repo：改 `hook.py` 前先備份（慣例：`backup-YYYY-MM-DD/`）。
- 本 repo 的 `can_guard.py`、`HARNESS.md` 等目前有另一個對話未 commit 的修改，實作前先確認那些修改的歸屬。
