# 2026-09-30 ROS Gate A（RX_ONLY）— ROS 2 driver 首次接真實 `can0`

**類別：硬體（真實 CAN 介面、真實 ROS 2 driver）— 但匯流排全程無任何 frame，馬達是否上電 `UNKNOWN`。**
執行者：Claude（操作員 2026-09-30 長期許可涵蓋 Gate A；當次由操作員口頭指示「跑 Gate A」）。原始檔在 `2026-09-30_ros_gate_a_rx_only_logs/`。

## 1. 條件

| 項目 | 值 |
|---|---|
| 時間 | 17:35–17:42（本機時間） |
| 介面 | `can0`（gs_usb，USB 1-1:1.0），1 000 000 bps，sample-point 0.750，link UP |
| 啟動 | `ros2 launch dexmart_bringup system.launch.py motor_backend:=socketcan motor_can_interface:=can0 imu_backend:=mock motor_tx_policy:=RX_ONLY` |
| fence stamp | 有效：`fence tests passed 2026-09-30T17:29:03+0800 for the current TX-path code`（三次啟動 guard 皆放行） |
| 程式碼 | 未 commit 的工作樹（§2.6 ROS 缺口修補之後；當時另一個 session 正在審查 ROS 2 層，本次執行期間未觀察到 TX 路徑檔案變更，stamp 在結束時仍有效） |
| 執行輪次 | run1 90 s（預設 ROS domain；與另一 session 的兩個 `backend:=mock` launch 共用 graph，`ros2 param get backend` 回 `mock` 是撞到對方節點，run1 的 CLI 查詢不採信）；run2 60 s、run3 60 s（`ROS_DOMAIN_ID=77`、`ROS_LOCALHOST_ONLY=1`，隔離） |
| 匯流排旁聽 | `candump -L can0` 17:35–17:42 全程背景記錄（同一介面，會看到本機送出的 frame） |
| 馬達 | 是否上電、有幾顆接在 `can0`：`UNKNOWN`（Claude 無法從 IPC 端判斷；操作員未告知） |

## 2. 觀察（run3 為準，run1／run2 一致）

| 項目 | 結果 |
|---|---|
| driver 啟動 | `Motor driver ready: backend=socketcan, interface=can0, slots=12, control_rate=50 Hz`；IMU mock ready |
| 參數（隔離 domain） | `backend=socketcan`、`motor_tx_policy=RX_ONLY`、`motor_can_interface=can0`、`motor_can_bitrate=1000000` |
| `/motor_status` | `backend: SOCKETCAN`、`bus_interface: can0`、`tx_policy: RX_ONLY`、`tx_authorized: false`、`scheduler_running: true`、`configured_count: 9`、`online_count: 0`、`rx_total: 0`、`tx_total: 0`、9 個已指派槽全部 `OFFLINE` |
| `/diagnostics`（run1；雖 run1 的 CLI 查詢整體不採信，此訊息以 `hardware_id: can0`、`backend: socketcan` 自我識別為本 driver，故採用） | `dexmart/motor_can` WARN：`CAN state ERROR-PASSIVE; motor TX interlocked`；`interface_rx_packets 509`、`interface_tx_packets 252` |
| `/joint_states` | 未發布（5 秒內無訊息；符合「無新鮮回授不發空訊息」的設計） |
| `can0` TX 計數 | 三輪前後皆 **252 → 252**；含 SIGINT 關機都沒有送出任何 frame（RX_ONLY 連 shutdown FD 都擋住，符合設計） |
| `can0` RX 計數 | 509 → 509；`candump` 記錄檔 0 行：記錄視窗（17:35–17:42）內匯流排上沒有任何 frame。注意：17:3x 第一次唯讀檢查時 RX 為 508，到 `can0_stats_before_17-35.txt` 為 509，即 `candump` 啟動前曾收到 1 個 frame（內容未記錄） |
| 關機 | 三輪皆 `process has finished cleanly`（launch rc=124 是 `timeout` 送 SIGINT） |

## 3. 可下的結論

- **ROS Gate A 通過的部分**：driver 能以 `socketcan` 後端開啟真實 `can0`、跑排程器（匯流排鎖的實際持有狀態本次未檢查）、發布 `/motor_status` 與 `/diagnostics`，且在 `RX_ONLY` 下（含關機）**零 TX**——由核心 TX 計數與旁聽的 `candump` 兩個獨立來源證實。
- **未能驗證**（因匯流排無流量）：`/joint_states` 的位置值與台架讀值核對、被動回授的解碼、`rx_rate_hz`。這些要在有馬達上電且有回授時重跑，或留到 Gate B 之後。

## 4. 異常與待釐清（皆 `UNKNOWN` 原因，未處理）

1. **`can0` 進入 ERROR-PASSIVE**：17:3x 啟動前 `ip -details` 為 ERROR-ACTIVE（`error-pass` 轉換計數已是 320；**僅終端輸出，未存檔**——`can0_stats_before_17-35.txt` 沒帶 `-details`，無狀態列）；run1 driver 第一次讀狀態就是 ERROR-PASSIVE，結束時計數 321、`bus-errors 0`、期間本機零 TX 零 RX。原因 `UNKNOWN`（候選：匯流排上沒有其他節點應答、終端電阻、馬達未上電；本次未重設介面、未驗證）。driver 對此的處置是「TX interlocked」，在 RX_ONLY 下無影響。
2. **driver 每 0.5 秒重複 WARN `Motor CAN TX locked: can0 state=ERROR-PASSIVE …`**（90 秒 105 條）。RX_ONLY 本來就不會 TX，這個警告在 RX_ONLY 下是雜訊；建議改成狀態變化時記一次或 throttle。屬 ROS 2 層，交給審查 session。
3. `/diagnostics` 的 `bus_error_count` 為 `unknown`，`/motor_status` 同一時刻為 `0`，兩者不一致。
4. `ros2 topic hz`／`ros2 node list` 在隔離 domain 下偶發 `the given context is not valid` 或空結果（ROS CLI／daemon 問題，非 driver）；`/motor/e_stop` 服務型別查詢因此回空，**E-stop 服務本次未測**。
5. run1 與另一 session 的 mock launch 共用預設 domain，出現重複節點名警告；後續硬體 Gate 一律設 `ROS_DOMAIN_ID` 隔離。

## 5. 不可推論的事項

不代表任何馬達在線；不代表回授解碼在真機正確；不代表 Gate B／C；不代表馬達上電時 driver 行為相同。
