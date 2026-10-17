# 右前腿 4、5、6 號馬達：設定與校準流程

對象：把 5 號（右前大腿 `FR_thigh`）和 6 號（右前小腿 `FR_calf`）馬達裝回機器狗，並校準整條右前腿（含 4 號，右前髖 `FR_hip`）的人。
前提：已照《安裝與操作說明書》（`USER_MANUAL_zh-TW.md`）裝好 IPC 和電腦，GUI 開得起來，而且 IPC 已依 `USER_MANUAL_zh-TW.md` 4.3 節設定好 USB2CAN 的 `MOTOR_CAN_INTERFACES`。

做完這份流程後，右前腿三個關節可以從 GUI 控制。全程大約 45 分鐘。

## 0. 交付時這三顆的狀態

| 關節 | 設定檔欄位 | 狀態 | 還缺什麼 |
|---|---|---|---|
| 右前小腿 `FR_calf` | slot 6 | 馬達待接。未啟用，`motor_id` 6 | 馬達 ID（第 2 步）、驅動器 `01-11` 與 MIT 範圍（3.1）、CiA402 換算欄位（3.2）、方向、零點、限位（第 4～6 步） |
| 右前大腿 `FR_thigh` | slot 5 | 馬達待接。未啟用，整個欄位是空的 | 馬達 ID、`motor_id`、MIT 範圍、驅動器 `01-11`、CiA402 換算欄位、方向、零點、限位，全部要做 |
| 右前髖 `FR_hip` | slot 4 | 馬達在機器狗上、有回應。未啟用，`motor_id` 4 | 驅動器 `01-11`（3.1）、CiA402 換算欄位（3.2）、方向、零點、限位（第 4～6 步）。檔案裡的 MIT 範圍（`12.5`／`65.0`／`18.0`）沒有在這顆馬達上讀過，建議照 3.1 讀一次確認 |

本流程依交付時的設定 `MOTOR_PROTOCOL=cia402`（CiA402 模式）撰寫；與 MIT 模式不同的地方會註明。

這份流程**尚未在實機上完整執行過**。

## 1. 安全

- 實體急停放在手邊，先確認它有作用。
- 馬達的機構安裝、電源接線與 CAN 線的終端處理不在本文件範圍，依機構圖與馬達廠商的資料；本文從馬達已裝上、已接電源開始。
- 機器狗懸空，四條腿不碰地、不碰支架。
- 第 2～5 步全程不讓馬達出力。第 6 步才出力，而且一次只動一顆。
- 重啟 driver 會讓出力中的馬達放掉力矩（CiA402 模式送 Disable Voltage；MIT 模式送「退出馬達模式」）。MIT 模式的安全輪詢也會放掉力矩；CiA402 模式的安全輪詢只讀取，不放掉力矩。做這些動作之前，確認沒有關節在撐重量。

## 2. 接線與馬達 ID

1. 右前腿三顆馬達（4、5、6 號）接成一串，接到**前腿 USB2CAN 轉接板（序號 `394F354B3035`）的通道 1**。通道 1 在 IPC 上對應介面 `vcan01`，`FR` 的對應見 `USER_MANUAL_zh-TW.md` 4.3 節。
2. 線的種類：轉接板到第一顆馬達用**黑線**，馬達和馬達之間用**紅線**。接錯時，後面的馬達都不會回應。
3. 馬達的 CAN ID 必須是：大腿 **5**、小腿 **6**。同一串上不可以有兩顆相同的 ID。新馬達的出廠 ID 可能和 4 號或彼此相同，所以**一次只接一顆新馬達**設定 ID：
   1. 依《安裝與操作說明書》4.7 節第 1～3 步，把前腿轉接板（板 0）移到電腦。
   2. 只接這一顆新馬達到通道 1。Dexmart HMI 連線設定的介面選 `soulde_serial`、通道選 `<序列埠>@1`，按「偵測通道與 Node」（掃描 node 1～15）找出它目前的 ID，連線。
   3. 確認韌體：Dexmart HMI 只允許對韌體已登記的馬達寫入（`OMS2MD1V100b 2026070210T11`、`OMS2MD1V100b 2026052510Test`）。新馬達的韌體不在其中時，HMI 只能讀取，請洽 Dexmart。
   4. 參數頁雙擊 `09-19`（Node ID），小算盤選「數值」（寫入 EEP），填 5（大腿）或 6（小腿）。馬達斷電再上電後生效。
   5. 用新的 ID 重新連線確認，再接下一顆。三顆都設好後，照第 2 步的線序全部串起來。

## 3. 驅動器設定與設定檔的基本資料

slot 5 沒有 `motor_id` 和 MIT 範圍；slot 4、5、6 都沒有 CiA402 換算欄位。缺這些資料時，driver 讀不到這三顆的角度，校準頁也沒有數字，要先手動填。

**3.1 用 Dexmart HMI 確認驅動器參數。** 用 Dexmart HMI（交付資料夾 `2_馬達工具_mit_hmi/`）連上 4、5、6 號馬達：依《安裝與操作說明書》4.7 節把前腿轉接板（板 0）移到電腦，通道選 `<序列埠>@1`，Node IDs 填 `4,5,6`。做完 3.1 再依 4.7 節第 5、6 步把轉接板接回 IPC。

1. **通訊模式 `01-11`**：三顆都要是 `5`（CiA402）。不是 `5` 時用 Dexmart HMI 改成 `5`：參數頁雙擊 `01-11`，在小算盤選「數值」（寫入 EEP）填 `5`，寫完把馬達重新上電才生效。Dexmart HMI 只允許對韌體已登記的馬達寫入（見 `2_馬達工具_mit_hmi/README.md`）。`01-11` 不是 `5` 的馬達不會回應 driver 的 CiA402 讀取，診斷頁看不到它的回授。
2. **MIT 範圍**：讀出 5 號與 6 號馬達驅動器的下面三個參數（4 號建議也讀一次確認）。設定檔裡 slot 6 已有的 `3.2`／`65.0`／`60.0` 是另一顆馬達的值，要換成這顆實際讀到並換算的值：

| 驅動器參數 | 設定檔欄位 | 讀到的值（原始值） | 填進 `motors.json` 的值 |
|---|---|---|---|
| `07-23`（P_Max） | `mit_p_max` | 0 | `12.5` |
| `07-24`（V_Max） | `mit_v_max` | 0 | `65.0` |
| `07-25`（T_Max） | `mit_t_max` | 0 | `18.0` |

讀到的數字是**原始值**，不是 MIT 範圍。換算規則：

- 原始值是 `0`：填上表最後一欄的預設值（`07-23` 是 `12.5`，`07-24` 是 `65.0`，`07-25` 是 `18.0`）。
- 原始值不是 `0`：原始值 × 0.1。例如 `07-23` 讀到 `32` 填 `3.2`；`07-25` 讀到 `600` 填 `60.0`。

**不可以填 `0`，也不可以直接填原始值。** 填 `0` 或負數，driver 會啟動失敗（見第 8 節）；直接填原始值（例如 `32`）時，數值會大了 10 倍。

MIT 範圍只讀，不要改。**不可以從別顆馬達抄**：同樣是大腿，各顆的設定值不一定相同。

**3.2 在電腦上改設定檔。** 先把 IPC 上**目前**的設定檔拉到電腦，不要直接用電腦上的舊檔（舊檔可能沒有 `bus` 欄位）。電腦上原來的檔案先另存：

```bash
cp ~/robot_dog/config/motors.json ~/robot_dog/config/motors.json.pc-bak
scp aaeon@<IPC>:robot_dog/config/motors.json ~/robot_dog/config/motors.json
```

用文字編輯器開 `~/robot_dog/config/motors.json`。

1. 找到 `"joint_name": "FR_thigh"` 那一段，確認有 `"bus": "FR"`，然後改這四行（數字換成你讀到並換算後的值）。`FR_calf` 那一段同樣把 `mit_p_max`、`mit_v_max`、`mit_t_max` 改成 6 號馬達的值：

   ```json
       "motor_id": 5,
       "mit_p_max": <07-23 換算後的值>,
       "mit_v_max": <07-24 換算後的值>,
       "mit_t_max": <07-25 換算後的值>,
   ```

2. `FR_hip`、`FR_thigh`、`FR_calf` 三段都在 `"bus": "FR"` 那一行後面加上 CiA402 換算欄位（`"bus": "FR"` 後面要加逗號）：

   ```json
       "bus": "FR",
       "cia402_inc_at_mit_zero": 90000,
       "cia402_inc_sign": 1
   ```

   這兩個值和其他 9 個關節相同，是驅動器位置讀數（6064h）與 MIT 位置的換算關係，不用量。缺這兩項時，driver 讀不出這個關節的角度，校準頁也沒有數字。

其他行不要動。`enabled_in_config`、方向、零點、限位維持原樣，第 5 步會自動填；`max_velocity`、`max_torque`、`max_kp`、`max_kd` 是空的時，第 5 步會填入 `1.0`、`3.0`、`20.0`、`2.0`。

**3.3 複製到 IPC 並用 `FD_ONLY` 重啟。** 在電腦的終端機執行（`<IPC>` 換成 IPC 的位址，帳號不是 `aaeon` 時一併換掉）：

```bash
scp ~/robot_dog/config/motors.json aaeon@<IPC>:robot_dog/config/motors.json
ssh -t aaeon@<IPC> 'sudo sed -i "s/^MOTOR_TX_POLICY=.*/MOTOR_TX_POLICY=FD_ONLY/" /etc/dexmart/robot.env && sudo systemctl restart dexmart-robot'
```

`FD_ONLY` 模式下 driver 不能讓馬達出力：CiA402 模式只送讀取（SDO 讀取），MIT 模式只送「退出馬達模式」。

## 4. 確認三顆都有回授

1. 開 GUI：`~/robot_dog/deploy/pc/dexmart_gui.sh`
2. 左側「進階」→「診斷」→ 按「開始安全輪詢（送 FD）」。按鈕文字寫「送 FD」；CiA402 模式下實際只讀取狀態與位置（6041h／6064h），不送 FD，也不放掉力矩。
3. 看 `FR_hip`、`FR_thigh`、`FR_calf` 三列都有回授頻率。角度數字不在診斷頁：到「進階」→「總表」，或校準頁的「目前原始 p」，用手輕推關節時數字會跟著變。

沒有回授時，依序檢查：馬達有沒有上電、線的顏色（第 2 步）、馬達 ID、驅動器 `01-11` 是不是 `5`（3.1）、`motors.json` 有沒有複製到 IPC。有回授頻率但沒有角度數字時，是 3.2 的 `cia402_inc_at_mit_zero`、`cia402_inc_sign` 沒有填，或填了沒有複製到 IPC。看 driver 訊息：`ssh aaeon@<IPC> 'journalctl -u dexmart-robot -n 30'`。

如果診斷頁整條 `FR` 腿都是 OFFLINE，而 `RL` 或 `RR` 那條腿有流量，表示前腿的線接到了另一塊轉接板的通道（見第 8 節）。

開過安全輪詢後才看得到角度；driver 重啟後要再按一次。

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

- **限位就是擷取到的兩端。**
- **限位會因量程內縮。** 馬達只能回報 ±`mit_p_max` 以內的位置。端點離這個範圍不到 0.3 rad 時，GUI 會把限位截在離邊界 0.3 rad，並顯示「注意：…那一端少一段行程」。這是預期行為，不用重新擷取。
- **零點不在限位內只會警告，不擋寫入。** 看到這個警告先檢查填的角度是否正確，3D 模型是否和實際的腿一樣。
- **零點只來自「零位」這一次擷取。**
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
4. 把目標往一邊移 5° 以內，按「送出目標（限速跟上）」。CiA402 模式下驅動器以約每秒 10° 移動（速度設定見《安裝與操作說明書》5.8 節）。確認：關節往 3D 模型顯示的同一邊轉、停在目標、沒有異音或抖動。
5. 往另一邊同樣測一次。
6. 結束：腿有支撐時，按住 1 秒「按住 1 秒：放掉力矩」。第一次測試不要按 Esc：Esc 會把關節帶回零點（URDF 0），中間可能經過還沒測過的行程。兩個方向都確認後，再另外用「這顆回零點」確認零點。
7. 對 `FR_calf` 和 `FR_hip` 各重複 2～6。

方向和 3D 模型相反時：按住 1 秒「放掉力矩」（緊急時按 F12，立刻放掉），回到第 5 步，把＋端和−端對調重新擷取。

**6.3 三顆都單獨通過後**，才可以和其他關節一起出力。

**6.4 結束時**改成 `FD_ONLY`（重啟會放掉力矩）。交付時的設定是 `MOTION`，要恢復時依《安裝與操作說明書》第 6 節修改：

```bash
ssh -t aaeon@<IPC> 'sudo sed -i "s/^MOTOR_TX_POLICY=.*/MOTOR_TX_POLICY=FD_ONLY/" /etc/dexmart/robot.env && sudo systemctl restart dexmart-robot'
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
| 命令回覆出現 `Enable refused, slot not calibrated for CiA402: missing …` | `missing` 後面列出的欄位沒有值。`cia402_*` 照 3.2 節補；方向、零點、限位照第 5 步校準；補完複製到 IPC 並重啟 driver |
| 命令回覆出現 `Enable refused, profile velocity … above max_velocity …` | 這個關節的 `max_velocity` 小於驅動器的移動速度（預設約 0.175 rad/s）。`max_velocity` 至少填 `0.2`（校準頁預設填 `1.0`） |
| 命令回覆出現 `motor fault is latched` | 驅動器回報故障。處理方式見《安裝與操作說明書》第 9 節 |
| 命令回覆出現 `motor_protocol cia402 supports POSITION only` | 用了進階 MIT 頁。CiA402 模式只接受位置命令，用關節頁的「即時」操作 |
| 診斷頁整條 `FR` 腿都是 OFFLINE，`RL` 或 `RR` 卻有流量 | 右前腿的線接到後腿轉接板（板 1）。`FR` 要接前腿板（板 0，序號 `394F354B3035`）的通道 1（第 2 步） |
| 想回到修改前 | 把 `motors.json.bak-<時間>` 複製回 `motors.json`，再複製到 IPC 並重啟 driver |

driver 啟動失敗時，先看 journal（第 4 節的 `journalctl` 指令）。常見原因：

- `motors.json` 格式錯誤（少逗號、少引號）。用備份檔還原後重改。
- `bus` 欄位缺少（見上表）。
- `direction` 和 `zero_offset` 只填了一個，journal 出現 `direction and zero_offset must both be set or both be null`。
- `mit_p_max`、`mit_v_max`、`mit_t_max` 只填了一、兩個，journal 出現 `must all be set or all be null`。
- `min_position` 不小於 `max_position`，journal 出現 `min_position must be less than max_position`。
- `/etc/dexmart/robot.env` 同時設了 `MOTOR_CAN_INTERFACE` 和 `MOTOR_CAN_INTERFACES`，driver 以結束碼 2 退出，訊息是 `set MOTOR_CAN_INTERFACES or MOTOR_CAN_INTERFACE, not both`。兩者只能設一個（見 `USER_MANUAL_zh-TW.md` 4.3 節）。

其餘問題見《安裝與操作說明書》第 9 節。
