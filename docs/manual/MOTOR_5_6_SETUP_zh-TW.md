# 右前腿 4、5、6 號馬達：設定與校準流程

對象：把 5 號（右前大腿 `FR_thigh`）和 6 號（右前小腿 `FR_calf`）馬達裝回機器狗，並校準整條右前腿（含 4 號，右前髖 `FR_hip`）的人。
前提：已照《安裝與操作說明書》（`USER_MANUAL_zh-TW.md`）裝好 IPC 和電腦，GUI 開得起來，而且 IPC 已依 `USER_MANUAL_zh-TW.md` 4.3 節設定好 USB2CAN 的 `MOTOR_CAN_INTERFACES`。

做完這份流程後，右前腿三個關節可以從 GUI 控制。全程大約 45 分鐘。

## 0. 這三顆現在的狀態（2026-10-14）

| 關節 | 設定檔欄位 | 狀態 | 還缺什麼 |
|---|---|---|---|
| 右前小腿 `FR_calf` | slot 6 | 未啟用，`motor_id` 6；2026-10-14 停用，方向、零點、限位都已清空 | 方向、零點、限位（第 4～6 步）。原本的限位是在測試台上量的，已不使用 |
| 右前大腿 `FR_thigh` | slot 5 | 未啟用，整個欄位是空的 | `motor_id`、MIT 範圍、方向、零點、限位，全部要做 |
| 右前髖 `FR_hip` | slot 4 | 未啟用，`motor_id` 4；馬達在狗上，2026-10-13 掃描有回應 | 方向、零點、限位（第 4～6 步）。檔案裡的 MIT 範圍（`12.5`／`65.0`／`18.0`）沒有在這顆馬達上讀過，建議照 3.1 讀一次確認 |

這份流程本身**還沒有在實機上從頭到尾跑過一次**。各步驟用到的功能（安全輪詢、單一關節出力）在其他關節上跑過；第 5 步的三點校準（2026-10-14 起）還沒在實機上用過。

## 1. 安全

- 實體急停放在手邊，先確認它有作用。
- 機器狗懸空，四條腿不碰地、不碰支架。
- 第 2～5 步全程不讓馬達出力。第 6 步才出力，而且一次只動一顆。
- 送「退出馬達模式」（安全輪詢、重啟 driver）會讓馬達放掉力矩。做之前確認沒有關節在撐重量。

## 2. 接線與馬達 ID

1. 右前腿三顆馬達（4、5、6 號）接成一串，接到**前腿 USB2CAN 轉接板（序號 `394F354B3035`）的通道 1**。通道 1 在 IPC 上對應介面 `vcan01`，`FR` 的對應見 `USER_MANUAL_zh-TW.md` 4.3 節。
2. 線的種類：轉接板到第一顆馬達用**黑線**，馬達和馬達之間用**紅線**。接錯時，後面的馬達都不會回應。
3. 馬達的 CAN ID 必須是：大腿 **5**、小腿 **6**。同一串上不可以有兩顆相同的 ID。
4. ID 不對時，用另外提供的 Dexmart HMI（`mit_hmi`）改馬達的 ID。一次只接一顆來改。

   **Dexmart HMI 的限制（目前提供的是 2026-10-08 版）：**
   - 它不支援機器狗上的 SOULDE 轉接板。要另外準備一顆 gs_usb 型的 USB-CAN 轉接頭（1 Mbps），把要處理的那一顆馬達單獨接到轉接頭上。接線前先在 IPC 上停止 driver（`sudo systemctl stop dexmart-robot`），並確認沒有關節在撐重量；做完把線接回轉接板，再啟動 driver。
   - 執行環境：Windows 10／11（x64）用 exe。Linux 版只能在較新的 x86-64 系統執行，Ubuntu 22.04 和 IPC 上不能執行。
   - 用它改馬達 ID 沒有在實機驗證過，而且只對特定韌體版本開放寫入。改不了時用下面的替代做法。

   若 ID 無法改：把 `motor_id` 填成這顆馬達**實際的** ID。全部匯流排的 `motor_id` 必須互不相同（同一個 ID 出現在兩處，driver 建立時就會拒絕啟動）。第 3.2 步的 `motor_id` 要和這個值一致。

## 3. 先填 slot 5 的兩項基本資料

slot 5 沒有 `motor_id` 和 MIT 範圍，driver 讀不懂這顆馬達的回授，要先手動填。

**3.1 讀出 5 號馬達的 MIT 範圍。** 用 Dexmart HMI（`mit_hmi`）連上 5 號馬達，在參數頁讀這三個參數，記下數值（連線方式與執行環境見第 2 節第 4 點的限制）：

| 驅動器參數 | 設定檔欄位 | 參數頁顯示的值（原始值） | 填進 `motors.json` 的值 |
|---|---|---|---|
| `07-23`（P_Max） | `mit_p_max` | 0 | `12.5` |
| `07-24`（V_Max） | `mit_v_max` | 0 | `65.0` |
| `07-25`（T_Max） | `mit_t_max` | 0 | `18.0` |

參數頁的數字是**原始值**，不是 MIT 範圍。換算規則：

- 原始值是 `0`：填上表最後一欄的預設值（`07-23` 是 `12.5`，`07-24` 是 `65.0`，`07-25` 是 `18.0`）。
- 原始值不是 `0`：原始值 × 0.1。例如 `07-23` 讀到 `32` 填 `3.2`；`07-24` 讀到 `600` 填 `60.0`。

**不可以填 `0`，也不可以直接填原始值。** 填 `0` 或負數，driver 會啟動失敗（見第 8 節）；直接填原始值（例如 `32`）時，數值會大了 10 倍。

只讀，不要改。**不可以從別顆馬達抄**：同樣是大腿，各顆的設定值不一定相同。

**3.2 在電腦上改設定檔。** 先把 IPC 上**目前**的設定檔拉到電腦，不要直接用電腦上的舊檔（舊檔可能沒有 `bus` 欄位）。電腦上原來的檔案先另存：

```bash
cp ~/robot_dog/config/motors.json ~/robot_dog/config/motors.json.pc-bak
scp aaeon@<IPC>:robot_dog/config/motors.json ~/robot_dog/config/motors.json
```

用文字編輯器開 `~/robot_dog/config/motors.json`，找到 `"joint_name": "FR_thigh"` 那一段，確認有 `"bus": "FR"`，然後只改這四行（數字換成你讀到並換算後的值）：

```json
    "motor_id": 5,
    "mit_p_max": <07-23 換算後的值>,
    "mit_v_max": <07-24 換算後的值>,
    "mit_t_max": <07-25 換算後的值>,
```

其他行不要動。`enabled_in_config` 維持 `false`，第 5 步會自動改。

**3.3 複製到 IPC 並用 `FD_ONLY` 重啟。** 在電腦的終端機執行（`<IPC>` 換成 IPC 的位址，帳號不是 `aaeon` 時一併換掉）：

```bash
scp ~/robot_dog/config/motors.json aaeon@<IPC>:robot_dog/config/motors.json
ssh -t aaeon@<IPC> 'sudo sed -i "s/^MOTOR_TX_POLICY=.*/MOTOR_TX_POLICY=FD_ONLY/" /etc/dexmart/robot.env && sudo systemctl restart dexmart-robot'
```

`FD_ONLY` 模式下 driver 只能送「退出馬達模式」，不能讓馬達出力。

## 4. 確認三顆都有回授

1. 開 GUI：`~/robot_dog/deploy/pc/dexmart_gui.sh`
2. 左側「進階」→「診斷」→ 按「開始安全輪詢（送 FD）」。
3. 看 `FR_hip`、`FR_thigh`、`FR_calf` 三列都有回授頻率。角度數字不在診斷頁：到「進階」→「總表」，或校準頁的「目前原始 p」，用手輕推關節時數字會跟著變。

沒有回授時，依序檢查：馬達有沒有上電、線的顏色（第 2 步）、馬達 ID、`motors.json` 有沒有複製到 IPC。看 driver 訊息：`ssh aaeon@<IPC> 'journalctl -u dexmart-robot -n 30'`。

如果診斷頁整條 `FR` 腿都是 OFFLINE，而 `RL` 或 `RR` 那條腿有流量，表示前腿的線接到了另一塊轉接板的通道（見第 8 節）。

## 5. 三點校準（三顆都做，一次一顆）

這一步量出方向、零點、限位，並把該關節設成啟用。GUI 在這一頁不送任何命令。每顆關節擷取三次：＋端、−端、零位，三次分開按，可以任意順序，每一列都能單獨重按覆蓋。

需要：GUI 的 3D 模型（零位的角度在上面對齊、讀數）。不用傾角儀。

1. 左側「進階」→「校準」→「校準（一次一顆：＋端、−端、零位各自擷取）」。
2. 「關節」選 `FR_thigh`。
3. **＋端**：用手把關節推到＋那一端、停住，按「＋端」。＋ 的意思是：在 3D 模型上把這個關節角度調大時，模型轉過去的那一邊。不確定就先在 3D 模型上看。
4. **−端**：推到另一端、停住，按「−端」。
5. **零位**：把關節擺到任意角度（例如站姿）、停住。在 3D 模型上把這個關節拖到和實際的腿一樣，讀出 3D 顯示的這個關節角度（度），填進輸入框，按「零位」。實際的腿在 URDF 零位時填 0。
   - 髖、大腿、小腿都一樣，只填一個數字：3D 模型上這個關節的角度。不用傾角儀，也不用算小腿桿與大腿桿的差。
6. 三個都擷取後畫面列出「舊值 → 新值」。確認限位範圍合理（沒有超過機構實際能轉的角度），按住「按住 1 秒：核准並寫入」。
7. 對 `FR_calf` 和 `FR_hip` 各重複 2～6。

每次擷取取最近 0.5 秒的讀數；關節還在動、沒有新鮮回授、或馬達可能出力時，那一列不會擷取，畫面寫原因。換關節或換馬達會清掉已擷取的三點。

畫面顯示「不可用」和原因時，照原因重新擷取。常見原因：

- 還缺某一列。
- ＋端與−端的行程小於 20°：兩端要分開再擷取。
- 讀數超出馬達可回報的範圍（±`mit_p_max`）。

幾件事先知道：

- **限位就是擷取到的兩端。** 不再另外內縮 0.01 rad。
- **限位會因量程內縮。** 馬達只能回報 ±`mit_p_max`（這三顆是 ±3.2 rad）以內的位置。端點離這個範圍不到 0.3 rad 時，GUI 會把限位截在離邊界 0.3 rad，並顯示「注意：…那一端少一段行程」。這是預期行為，不用重新擷取。
- **零點不在限位內只會警告，不擋寫入。** 看到這個警告先檢查填的角度是否正確，3D 模型是否和實際的腿一樣。
- **零點只來自「零位」這一次擷取。** 舊的 `config/stand_zero.json` 已移除，不再使用。
- 馬達對關節是 1:1 是假設。單點零位驗不出比例；校準後出力測試（第 6 步）看到角度越偏越多時，停下來回報。

寫入的是**電腦上**的 `motors.json`，舊檔會自動備份成 `motors.json.bak-<時間>`。寫入後要再複製到 IPC（第 6.1 步）。

在這一頁完成校準之前，`FR_hip`、`FR_thigh`、`FR_calf` 都是停用的，driver 會拒絕讓它們出力。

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
6. 按 **Esc**：關節以每秒最多 10° 回到零點（URDF 0），到了之後保持出力。要放掉：按住 1 秒「按住 1 秒：放掉力矩」（承重的腿會掉）。
7. 對 `FR_calf` 和 `FR_hip` 各重複 2～6。

方向和 3D 模型相反時：按住 1 秒「放掉力矩」（緊急時按 F12，立刻放掉），回到第 5 步，把＋端和−端對調重新擷取。

**6.3 三顆都單獨通過後**，才可以和其他關節一起出力。

**6.4 結束時**改回只收模式：

```bash
ssh -t aaeon@<IPC> 'sudo sed -i "s/^MOTOR_TX_POLICY=.*/MOTOR_TX_POLICY=RX_ONLY/" /etc/dexmart/robot.env && sudo systemctl restart dexmart-robot'
```

## 7. 完成檢查

- [ ] 「診斷」頁 `FR_hip`、`FR_thigh`、`FR_calf` 都有回授
- [ ] 三顆都做過三點校準並寫入
- [ ] 電腦和 IPC 上的 `motors.json` 內容相同
- [ ] 三顆都單獨出力、兩個方向都測過，方向和 3D 模型一致
- [ ] Esc 讓它們回到零點並保持；「放掉力矩」（按住 1 秒）和軟體急停（F12）都能讓它們放掉力矩

## 8. 出問題時

| 現象 | 處理 |
|---|---|
| 「校準」頁選不到關節或沒有數字 | 回第 4 步，先讓安全輪詢看得到回授 |
| 寫入時顯示「… 在 config 是 motor_id …，校準的是 ID …：不寫入」 | 馬達 ID 和設定檔不一致。檢查第 2、3 步 |
| journal 出現 `MIT ranges must be positive` | 3.1 節的 `mit_p_max`、`mit_v_max`、`mit_t_max` 有一個是 `0`、負數，或是直接填了原始值。依 3.1 節換算後重填，再複製到 IPC 並重啟 |
| journal 出現 `has motor_id … but no bus; set 'bus' to one of […]` | 這個 slot 有 `motor_id` 但沒有 `bus`。多匯流排設定下 driver 會拒絕啟動。用 3.2 節的方法從 IPC 拉回設定檔，確認 `FR` 的每個 slot 都有 `"bus": "FR"`，不要用電腦上的舊檔覆蓋 |
| 出力時 GUI 顯示命令被拒絕 | 「命令回覆」會寫原因：未啟用、缺限位、目標超過限位、不是 `MOTION` 模式 |
| 想回到修改前 | 把 `motors.json.bak-<時間>` 複製回 `motors.json`，再複製到 IPC 並重啟 driver |

driver 啟動失敗時，先看 journal（第 4 節的 `journalctl` 指令）。常見原因：

- `motors.json` 格式錯誤（少逗號、少引號）。用備份檔還原後重改。
- `bus` 欄位缺少（見上表）。
- `direction` 和 `zero_offset` 只填了一個，journal 出現 `direction and zero_offset must both be set or both be null`。
- `mit_p_max`、`mit_v_max`、`mit_t_max` 只填了一、兩個，journal 出現 `must all be set or all be null`。
- `min_position` 不小於 `max_position`，journal 出現 `min_position must be less than max_position`。
- `/etc/dexmart/robot.env` 同時設了 `MOTOR_CAN_INTERFACE` 和 `MOTOR_CAN_INTERFACES`，driver 以結束碼 2 退出，訊息是 `set MOTOR_CAN_INTERFACES or MOTOR_CAN_INTERFACE, not both`。兩者只能設一個（見 `USER_MANUAL_zh-TW.md` 4.3 節）。

其餘問題見《安裝與操作說明書》第 9 節。
