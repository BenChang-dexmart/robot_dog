# 2026-10-01 RR 腿 ID 1／2／3：FD-only 探測與手動掃描摘要

**類別：硬體、ROS 2 driver（`FD_ONLY`）、`can0` 1 Mbps、IMU mock、操作員手動轉關節（馬達不激磁，只有 FD 與接收）。** 本檔是新增檔案，由 Claude 事後依 `candump_can0.log` 解碼寫成；哪一段是哪個關節，來自操作員當下口述（「ID n 做完，第一個方向是…」）與 log 時間軸。馬達沒有運轉：沒有 Enable、沒有 FC、沒有 MIT、沒有 FE。
原始檔：`candump_can0.log`（SHA-256 `ae4ae5da6aa6cfd521d2a0ffa60cf8f14496f3f3bbc315034207cce2b604f980`，11:35:03–11:46:43）、`launch.log`（SHA-256 `1731e8b8adad9325fdd1eb723b07a13bfda08540f00e2eff8ebf1906a200ffef`，最後一次 driver 啟動 11:34）。資料夾名稱的時間 112751 是建立時間，不是這份 log 的開始時間。

## 條件

- driver：`motor_backend:=socketcan imu_backend:=mock motor_can_interface:=can0 motor_tx_policy:=FD_ONLY`，`ROS_DOMAIN_ID=78`、`ROS_LOCALHOST_ONLY=1`；GUI 用 `docs/checklists/ros_gui_clean.sh`（`PROJECT_MEMORY` P-22）。
- 馬達：ID 1、2、3（RR_hip／RR_thigh／RR_calf，口述對應）上電；ID 4、6–10 沒上電（收到 FD、無回覆）。腿由支架撐住、腳離地、不承重（口述）。
- 整個 log：37187 幀、700 秒；FD 27887（對 ID 1–4、6–10 各 3098；ID 5、11–15 各 1，來自 Discover）；ID 1／2／3 回授各約 3098（每個 FD 一個）；`583#80FFFFFF01000405` 7 幀；**沒有 FC、MIT、FE，非 FD 的 TX 類幀 0，錯誤幀 0**；`can0` 開始與結束都是 ERROR-ACTIVE。
- `config/motors.json` 沒有變化（mtime 仍是 10:24:16 的還原寫入）。

## 觀察到的事（`OBSERVED`，單次）

**1. 多顆同匯流排、無重複 ID。** ID 1、2、3 各自回覆，每個 FD 剛好一個回授（3098／3098／3098），沒有多餘回覆。這是「多顆同匯流排重複 ID 檢查」第一次在硬體觀察到，只涵蓋 ID 1／2／3。

**2. 手動掃描（位置是原始回授，不是校準值；ID 1、2 的 07-23 讀到 0＝協定預設 ±12.5 rad，尺度 `UNVERIFIED`；ID 3 的 07-23＝32，尺度 ±3.2 rad）**

| 關節 | 第一個方向（口述）→ 位置變化 | 範圍（碼／p rad／角度） | 備註 |
|---|---|---|---|
| ID 1 hip | 往外 → **p 減少** | 29647（−1.1904）到 34851（+0.7948）；5204 碼，1.985 rad，約 113.7° | 外端碼不變約 1–2 秒；同期 ID 2 散佈 1186 碼、ID 3 散佈 970 碼（被帶動） |
| ID 2 thigh | 往前 → **p 減少** | 28252（−1.7226）到 35376（+0.9951）；7124 碼，2.72 rad，約 155.7° | 前端碼不變約 1 秒；同期 ID 3 在約 1.5 秒內從 46314 掉到 32574 並**碼不變停約 10 秒**後回到 45565，ID 1 同期 32236–32973（約 16°） |
| ID 3 calf | 伸 ← **p 增加**（兩次掃描一致） | 第二次完整掃描：33913（+0.1119）到 46352（+1.3266）；12439 碼，1.2148 rad，約 69.6°。ID 2 掃描期間曾到 **32574（−0.0189）** | 32574 比 09-29 的 33283 與本次 33913 都更靠收端，碼完全不變，**推定是收端的停止點**（推論，擋塊是否為機構極限 `UNKNOWN`）；伸端 46352–46357 與 09-29 的 46400 只差約 45 碼，ID 3 零點跨斷電穩定的一個資料點（ID 6 仍 `UNVERIFIED`） |

- **各端是機構擋塊還是手轉到頭：操作員未回答，`UNKNOWN`。這些數字不得直接寫進 `config/motors.json` 當限位。**
- 三顆方向匯總（手動、FD-only、單次或兩次）：ID 1 往外＝p 減少；ID 2 往前＝p 減少；ID 3 伸＝p 增加。hip／thigh 的 q>0 約定量完再定，這份只是物理描述。
- 掃描不是「單一關節」：腿的連動或重力使其他關節同時移動（ID 2 掃描時 ID 3 與 ID 1 大幅移動），原因是手的動作還是 FD 釋放力矩後重力，`UNKNOWN`。

**3. 3 號偶發 SDO abort。** 11:37:14、11:37:23、11:37:31、11:40:12、11:40:24、11:40:29、11:41:34 共 7 次 `583#80FFFFFF01000405`（約 3098 個送給 ID 3 的 FD 中 7 次），1、2 號沒有。依 CANopen 標準 SDO 格式解讀：`0x80` abort、index 0xFFFF／sub 0xFF、abort code `0x05040001`（command specifier 無效或未知）；沒有用 `dexmart-can` 資料對照。看起來像 3 號偶爾把 FD 幀當 SDO 請求，3 號韌體字串結尾 `Test` 且參數與其他顆不同（`docs/motor_can_params.md`），原因 `UNKNOWN`。沒有運動，driver 忽略此幀。之前的證據檔沒有出現過。

## 事件（不是硬體結果）

- **11:17 第一次嘗試：** 馬達沒上電就啟動 driver 並按 Discover，只送出 3 個 FD（ID 1、2、3）就沒有 ACK，TEC 升到 128，`can0` 掉到 ERROR-PASSIVE（`ip` 的 `error-pass` 累積 202），driver 鎖住 TX（`motor TX interlocked`）；`candump` 錯誤幀 `20000024#0030000000008000`（ACK 錯誤，TEC 128、REC 0）。該次 log 在 `docs/evidence/2026-10-01_ros_leg123_fd_only_111705_logs/`。
- **11:28 第二次：** 馬達上電後才重設 `can0`、再啟動 driver，仍是 ERROR-PASSIVE。11:32 Claude 在 `/tmp`（未存進 repo）只聽 120 秒並請操作員重新上電：收到 `703#00`、`702#00`、`701#00`（boot-up）與錯誤幀 `2000000C#00300400000000FF`（stuff error、REC 255）。結論：**馬達上電瞬間會在匯流排上造成 stuff error，使 REC 飽和到 255、進入 ERROR-PASSIVE**（與 09-30 Gate A 重跑一致）。重設 `can0`（`ip link set can0 down/type can/up`，沒有 driver 持有介面時）後維持 ERROR-ACTIVE，本檔的 11:35 起的 log 即是這次。
- 結論與操作順序：**馬達全上電並穩定後，再重設 `can0`，確認 ERROR-ACTIVE，才啟動 driver；之後不要再讓任何馬達斷電再上電。** 上電後可先零 TX 聽 boot-up 確認接線。

## 沒做、沒驗證

- 任何 Enable／動作；ID 1、2、3 的限位、`enabled_in_config`、`mapping_confirmed`：都沒動，Enable 仍被 driver 拒絕。
- 各端是否機構極限、hip／thigh 的 q>0 約定、零點、direction、joint frame、ID 1／2 的 07-23 實際尺度（默認 ±12.5 `UNVERIFIED`）。
- 多顆同時運轉、前後 bus、`bus` 欄位。
