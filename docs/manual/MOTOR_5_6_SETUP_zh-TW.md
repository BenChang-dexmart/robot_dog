# 右前腿 5 號、6 號馬達：裝回後的設定流程

對象：把 5 號（右前大腿 `FR_thigh`）和 6 號（右前小腿 `FR_calf`）馬達裝回機器狗的人。
前提：已照《安裝與操作說明書》（`USER_MANUAL_zh-TW.md`）裝好 IPC 和電腦，GUI 開得起來。

做完這份流程後，這兩個關節可以從 GUI 控制。全程大約 30 分鐘。

## 0. 這兩顆現在的狀態（2026-10-13）

| 關節 | 設定檔欄位 | 狀態 | 還缺什麼 |
|---|---|---|---|
| 右前小腿 `FR_calf` | slot 6 | 已啟用，`motor_id` 6，有限位 | `direction`、`zero_offset` 是空的；限位是在測試台上量的，不是在這隻狗上量的 |
| 右前大腿 `FR_thigh` | slot 5 | 未啟用，整個欄位是空的 | `motor_id`、MIT 範圍、方向、零點、限位，全部要做 |

這份流程本身**還沒有在實機上從頭到尾跑過一次**。各步驟用到的功能（安全輪詢、手掃校準、單一關節出力）在其他關節上跑過。

## 1. 安全

- 實體急停放在手邊，先確認它有作用。
- 機器狗懸空，四條腿不碰地、不碰支架。
- 第 2～5 步全程不讓馬達出力。第 6 步才出力，而且一次只動一顆。
- 送「退出馬達模式」（安全輪詢、重啟 driver）會讓馬達放掉力矩。做之前確認沒有關節在撐重量。

## 2. 接線與馬達 ID

1. 右前腿三顆馬達（4、5、6 號）接成一串，接到**前腿轉接板（序號 `394F354B3035`）的 CAN1**。
2. 線的種類：轉接板到第一顆馬達用**黑線**，馬達和馬達之間用**紅線**。接錯時，後面的馬達都不會回應。
3. 馬達的 CAN ID 必須是：大腿 **5**、小腿 **6**。同一串上不可以有兩顆相同的 ID。
4. ID 不對時，用另外提供的 Dexmart HMI（`mit_hmi`）改馬達的 ID。一次只接一顆來改。

## 3. 先填 slot 5 的兩項基本資料

slot 5 沒有 `motor_id` 和 MIT 範圍，driver 讀不懂這顆馬達的回授，要先手動填。

**3.1 讀出 5 號馬達的 MIT 範圍。** 用 Dexmart HMI（`mit_hmi`）連上 5 號馬達，在參數頁讀這三個參數，記下數值：

| 驅動器參數 | 設定檔欄位 |
|---|---|
| `07-23`（P_Max） | `mit_p_max` |
| `07-24`（V_Max） | `mit_v_max` |
| `07-25`（T_Max） | `mit_t_max` |

只讀，不要改。**不可以從別顆馬達抄**：同樣是大腿，各顆的設定值不一定相同。

**3.2 在電腦上改設定檔。** 用文字編輯器開 `~/robot_dog/config/motors.json`，找到 `"joint_name": "FR_thigh"` 那一段，只改這四行（數字換成你讀到的）：

```json
    "motor_id": 5,
    "mit_p_max": <07-23 的值>,
    "mit_v_max": <07-24 的值>,
    "mit_t_max": <07-25 的值>,
```

其他行不要動。`enabled_in_config` 維持 `false`，第 5 步會自動改。

**3.3 複製到 IPC 並用 `FD_ONLY` 重啟。** 在電腦的終端機執行（`<IPC>` 換成 IPC 的位址，帳號不是 `aaeon` 時一併換掉）：

```bash
scp ~/robot_dog/config/motors.json aaeon@<IPC>:robot_dog/config/motors.json
ssh -t aaeon@<IPC> 'sudo sed -i "s/^MOTOR_TX_POLICY=.*/MOTOR_TX_POLICY=FD_ONLY/" /etc/dexmart/robot.env && sudo systemctl restart dexmart-robot'
```

`FD_ONLY` 模式下 driver 只能送「退出馬達模式」，不能讓馬達出力。

## 4. 確認兩顆都有回授

1. 開 GUI：`~/robot_dog/deploy/pc/dexmart_gui.sh`
2. 左側「進階」→「診斷」→ 按「開始安全輪詢（送 FD）」。
3. 看 `FR_thigh` 和 `FR_calf` 兩列都有回授頻率，而且用手輕推關節時角度數字會跟著變。

沒有回授時，依序檢查：馬達有沒有上電、線的顏色（第 2 步）、馬達 ID、`motors.json` 有沒有複製到 IPC。看 driver 訊息：`ssh aaeon@<IPC> 'journalctl -u dexmart-robot -n 30'`。

## 5. 手掃校準（兩顆都做，一次一顆）

這一步量出方向、零點、限位，並把該關節設成啟用。GUI 在這一頁不送任何命令。

1. 左側「進階」→「校準」→「手掃校準（一次一顆）」。
2. 「關節」選 `FR_thigh`。
3. 「第一次往」選 ＋ 或 −。＋ 的意思是：在 3D 模型上把這個關節角度調大時，模型轉過去的那一邊。不確定就先在 3D 模型上看。
4. 按「開始記錄」。用手把關節往剛才選的那一邊推到底、停一下，再推到另一邊到底、停一下。動作要慢。
5. 把關節擺到站姿的角度，**停 3 秒以上**，按「完成」。
6. 畫面列出「舊值 → 新值」。確認限位範圍合理（沒有超過機構實際能轉的角度），按住「按住 1 秒：核准並寫入」。
7. 對 `FR_calf` 重複 2～6。slot 6 原本的限位是測試台上的值，重掃一次才是這隻狗上的值。

畫面顯示「不可用」和原因時，照原因重掃。常見原因：轉動幅度不到 20°、站姿停不滿 3 秒、中途回授中斷。

寫入的是**電腦上**的 `motors.json`，舊檔會自動備份成 `motors.json.bak-<時間>`。

## 6. 複製到 IPC，切到 `MOTION`，逐顆測試

**6.1 複製並重啟**（重啟會放掉力矩）：

```bash
scp ~/robot_dog/config/motors.json aaeon@<IPC>:robot_dog/config/motors.json
ssh -t aaeon@<IPC> 'sudo sed -i "s/^MOTOR_TX_POLICY=.*/MOTOR_TX_POLICY=MOTION/" /etc/dexmart/robot.env && sudo systemctl restart dexmart-robot'
```

設成 `MOTION` 後，同一個網路上 `ROS_DOMAIN_ID` 相同的電腦都能讓馬達出力。

**6.2 一次測一顆**（說明書 5.3 節）：

1. 關掉 GUI 再重開，讓它讀到新的設定檔。
2. 選 `FR_thigh`，按「即時」，按住確認 1 秒。
3. 按住「按住 1 秒：讓 FR_thigh 出力」。馬達應該保持在原位，不跳動。
4. 把目標往一邊移 5°～10°，按「送出目標（限速跟上）」。確認：關節往 3D 模型顯示的同一邊轉、停在目標、沒有異音或抖動。
5. 往另一邊同樣測一次。
6. 按 **Esc** 放掉。
7. 對 `FR_calf` 重複 2～6。

方向和 3D 模型相反時：立刻按 Esc，回到第 5 步重掃，「第一次往」改選另一邊。

**6.3 兩顆都單獨通過後**，才可以和其他關節一起出力。

**6.4 結束時**改回只收模式：

```bash
ssh -t aaeon@<IPC> 'sudo sed -i "s/^MOTOR_TX_POLICY=.*/MOTOR_TX_POLICY=RX_ONLY/" /etc/dexmart/robot.env && sudo systemctl restart dexmart-robot'
```

## 7. 完成檢查

- [ ] 「診斷」頁 `FR_thigh`、`FR_calf` 都有回授
- [ ] 兩顆都做過手掃校準並寫入
- [ ] 電腦和 IPC 上的 `motors.json` 內容相同
- [ ] 兩顆都單獨出力、兩個方向都測過，方向和 3D 模型一致
- [ ] Esc 和軟體急停都能讓它們放掉力矩

## 8. 出問題時

| 現象 | 處理 |
|---|---|
| 「校準」頁選不到關節或沒有數字 | 回第 4 步，先讓安全輪詢看得到回授 |
| 寫入時顯示「motor_id … 手掃的是 ID …：不寫入」 | 馬達 ID 和設定檔不一致。檢查第 2、3 步 |
| driver 啟動失敗 | `ssh aaeon@<IPC> 'journalctl -u dexmart-robot -n 30'`。多半是 `motors.json` 格式錯誤（少逗號、少引號）；用備份檔還原後重改 |
| 出力時 GUI 顯示命令被拒絕 | 「命令回覆」會寫原因：未啟用、缺限位、目標超過限位、不是 `MOTION` 模式 |
| 想回到修改前 | 把 `motors.json.bak-<時間>` 複製回 `motors.json`，再複製到 IPC 並重啟 driver |

其餘問題見《安裝與操作說明書》第 9 節。
