# 2026-09-30 18:02 ROS Gate A 重跑（RX_ONLY）— 馬達在旁聽中上電

**類別：硬體（真實 `can0`、真實 ROS 2 driver、真實馬達 ID 6 上電）。全程零 TX。**
執行者：Claude（Fable 5.1；操作員 2026-09-30 長期許可涵蓋 Gate A；當次操作員指示「跑，我會在途中上電」，並回報「上電了」）。原始檔：`2026-09-30_ros_gate_a_1802_logs/`（`docs/checklists/ros_gate_a.sh 90 77 can0`）。第一次 17:35 的紀錄：`2026-09-30_ros_gate_a_rx_only_can0.md`。

## 1. 條件

| 項目 | 值 |
|---|---|
| 時間 | 18:02:22–18:03:57（本機時間） |
| 介面 | `can0`（gs_usb），1 000 000 bps；啟動前已是 ERROR-PASSIVE，`error-pass` 321 |
| 啟動 | `motor_backend:=socketcan motor_can_interface:=can0 imu_backend:=mock motor_tx_policy:=RX_ONLY`；`ROS_DOMAIN_ID=77`、`ROS_LOCALHOST_ONLY=1`；`ros2 node list` 只有 `/dexmart_motor_driver`、`/dexmart_hi14_imu_driver` |
| fence stamp | 有效（`fence tests passed 2026-09-30T18:00:40+0800`） |
| 程式碼 | HANDOFF §2.6＋§2.7 修補後的工作樹（WARN 去重、`info_xstats` 解析、FC keep-alive；keep-alive 在 RX_ONLY 下不可能觸發） |
| 旁聽 | `candump -L 'can0,0:0,#FFFFFFFF'`（含錯誤幀）從 launch 前 1 秒到結束 |
| 馬達 | 操作員在 driver ready 後約 23 秒上電；上電了哪幾顆操作員未說明；匯流排上只出現 Node 6 的 boot-up |

## 2. 觀察

| 項目 | 結果 |
|---|---|
| driver | ready 18:02:32；`/motor_status`：backend SOCKETCAN、`tx_policy RX_ONLY`、`tx_authorized false`、`scheduler_running true`、configured 9、online 0（探測在 t+12 s，上電之前）；`rx_total 0`、`tx_total 0` |
| 零 TX | 核心 TX 計數 252→252（含 SIGINT 關機）；candump 無本機幀 |
| 上電瞬間 | 18:02:55.18 錯誤幀 `2000000C#00300400000000FF`：class CRTL+PROT；data[1]=0x30 RX_PASSIVE+TX_PASSIVE（candleLight 類韌體在 error-passive 時兩個旗標一起設，不區分）；data[2]=0x04 **STUFF error**；data[6] TEC=**0**；data[7] REC=**255**；`error-pass` 321→322 |
| boot-up | 18:02:55.51 `706#00`：Node 6 的 CANopen boot-up → **ID 6 在 `can0` 且已上電**，零 TX 證明 |
| 之後約 60 秒 | 沒有任何幀：**上電後閒置的 ID 6 不主動送 MIT 回授，也沒有 heartbeat** |
| E-stop | `stop=true` 成功，訊息 `RX_ONLY policy blocked all CAN TX, so no FD disable was sent`；`estop_latched true`；`stop=false` 成功 |
| 健康訊息去重 | 90 秒只有 1 條 `Motor CAN bus can0 unhealthy: … ERROR-PASSIVE …`（17:35 那輪每 0.5 秒 1 條） |
| 關機 | SIGINT，兩節點 `process has finished cleanly`；無殘留程序 |
| 結束狀態 | 仍 ERROR-PASSIVE；RX 509→510 |

## 3. 可下的結論

- **Gate A 通過項目：** socketcan 開啟、排程器、`/motor_status`／`/diagnostics`、E-stop 在 RX_ONLY 下的行為（latched、無 FD）、零 TX 含關機、ROS domain 隔離、真實幀進入 driver 的 RX 路徑（boot-up 幀被核心與 candump 記到；driver 端 `unknown_rx` 計數本次沒抓到，探測跑在上電之前）。
- **硬體觀察（單顆、單次）：閒置驅動器不主動回授。** 所以 RX_ONLY 下 `/joint_states` 不會有資料；`/joint_states` 對台架讀值的核對移到 Gate B 的安全輪詢。這也是 HANDOFF §2.6 FC keep-alive 設計前提的硬體依據（keep-alive 本身仍 `UNVERIFIED`）。
- **ERROR-PASSIVE 縮小：** 接收錯誤計數 REC=255（飽和）、TEC=0，是**累積的接收端錯誤**，不是本機 TX 造成；當次上報的協定錯誤是 stuff error，與馬達上電同時。REC 每收到一個正確幀才減 1，匯流排安靜就永遠 passive；17:3x 那次轉換（零 TX）推論同類。**後果：driver 的 TX 互鎖要求 ERROR-ACTIVE，`can0` 回到 ERROR-ACTIVE 前 Gate B 發不出 FD。** 處置：Gate B 前重設 `can0`（down/up 清計數），再看有馬達上電時是否再度累積；累積來源（雜訊、終端電阻、接線、上電瞬間）仍 `UNKNOWN`。gs_usb 沒有 BERR-REPORTING／berr-counter，只能靠錯誤幀。

## 4. 不可推論的事項

只證明 ID 6 上電且在 `can0`；其他 ID 是否上電 `UNKNOWN`（沒有其他 boot-up）；回授解碼在真機是否正確未驗證（沒有回授幀）；不代表 Gate B／C。
