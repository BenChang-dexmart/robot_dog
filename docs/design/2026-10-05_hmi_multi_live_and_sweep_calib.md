# GUI 改版：即時模式多顆出力、姿勢頁版面、手掃校準（2026-10-05）

狀態：**規格草案，待操作員核准**。核准後才寫實作計畫與程式。所有驗證先在 mock／離線做，實機由操作員執行。

## 1. 目標與完成定義

- 即時模式（「目標＝實際」「保留目標」兩種）可以同時讓多顆馬達出力（第一個目標：RR 腿 1／2／3 三顆），不再鎖住其他顆。
- 姿勢頁右側只留控制必要的東西，3D 圖放大。
- 校準頁把 10-05 的手掃流程自動化：手掃 → GUI 算 `direction`／`zero_offset`／限位 → 操作員核准 → 寫入 `config/motors.json`。

完成定義（離線）：`tests/test_hmi_live.py`、新的 `tests/test_sweep_calib.py` 先紅後綠；venv 全套通過；姿勢頁與校準頁 offscreen 截圖；`reviewer` 一輪（A 級）。實機驗收由操作員做（§7）。

## 2. 操作員決定（2026-10-05 下午）

| 問題 | 決定 |
|---|---|
| 多顆控制方式 | 即時模式可多顆同時出力（每顆各自確認 Enable），不另做整腿面板，不改姿勢模式 |
| 實機開放條件 | **不加 GUI 旗標**。「calf、hip 先各做完單顆 `MOTION`」由操作員自己把關（CLAUDE.md NEVER：每顆個別驗證前不得同時 Enable） |
| 3D 旁的單顆資訊 | 拿掉，3D 放大；數值移到總表頁 |
| 一顆失效時 | **全部放力**（與姿勢模式相同） |
| 校準頁 | 把手掃流程自動化；GUI 顯示「舊值 → 新值」，操作員按「核准並套用」才寫 `config/motors.json`，寫前自動備份 |

背景決定（同日）：URDF 不是真值；方向、零點、限位以實測為準（`docs/PROJECT_MEMORY.md`）。

## 3. A — 即時模式多顆出力（`can_control/hmi/live.py`，A 級：GUI 唯一的出力路徑）

不變的規則：每個 `/motor/enable(true)` 都要操作員按住 1 秒；第一個命令＝該顆目前位置；20 Hz 重送（`CommandHold`，本來就支援多個關節）；限位、Kp／Kd 上限由 driver 決定；每次停止都送明確的 Disable；軟度只開 soft；`/motor_status` 超過 0.5 秒、E-stop、GUI 凍結 → 全部放力。

改變：

1. 狀態改成每顆一份：`held` 由單一關節改為集合；`goal`、`p_cmd`、限速中、到限位旗標改成以關節為鍵。
2. 拿掉 `why_not` 的「一次只能一個關節出力」。
3. **加入條件：** 已有關節在出力時，新的 Enable 要求新關節與所有出力中的關節都符合 `why_not_member`（config 啟用、對應已確認、有限位、已標定；與姿勢模式同一個函式，移到 `model.py` 共用）。不符合的關節只能在沒有其他顆出力時單顆出力（維持現狀）。
4. Enable 請求一次只處理一個（`pending` 仍是單一），避免回覆交錯。
5. 拖拉桿只改選中那顆的目標；其他顆保持自己的目標。每顆各自限速：min(15°/s, 該顆 `max_velocity`)。
6. 「目標＝實際」只對選中且未出力的關節生效（現狀）。
7. **失效 → 全部放力：** 任一出力中的關節回授不新鮮、driver 拒絕命令、`CommandHold` 停止、Enable 傳輸失敗 → 對每顆出力中的關節送 Disable。
8. 新增「放這顆」：只對選中關節送 Disable，其他顆繼續保持（操作員明確動作）。Esc 仍是全部放力，F12 仍是軟體急停加逐顆 Disable。
9. 進階頁（Raw MIT）維持一次一顆：有其他顆出力時拒絕 Enable，進階頁有關節出力時拒絕其他 Enable。
10. 姿勢模式與即時模式仍互斥（現有 `exclusive`）。

不改：driver、TX path、`pose.py` 的行為。

威脅模型：防的是 GUI 誤送（多顆時目標串到別顆、放力漏一顆、失效後殘留出力），不是對手。Gate C2「最後一個 MIT 之後 19 秒沒有 FD」根因仍 `UNKNOWN`：F12／Disable 可能不會立即放力，以實體急停為準；多顆時這個風險乘以出力顆數。

## 4. B — 姿勢頁版面（B 級）

- 右側面板只留：關節選單；一行「實際 x°／目標 y°」；拉桿；「目標＝實際」；「按住 1 秒出力」；「送出目標」；「放這顆」；拒絕原因與錯誤碼（安全訊息不得藏起來）。
- 拿掉：大字讀數區、「詳細」（原始 p、命令回顯、回授）、旗標說明、硬度選擇（只有 soft，改成一行文字）。這些值改在總表頁看；總表缺的欄位（命令回顯、追蹤誤差）補上。
- 面板變窄，3D 拿到寬度。出力中的關節在 3D 上用顏色標示（不只選中的那顆）。

## 5. C — 手掃校準（新純函式模組＋校準頁重做；寫 config 的部分 A 級）

### 流程（每顆一次）

1. 校準頁選關節，按「開始記錄」。條件：`/motor_status` 新鮮、該顆回授新鮮、即時模式沒有任何關節出力或等待 Enable。
2. 操作員手掃：**先往自己定義的＋方向**，到兩端各停一下，最後擺到站姿停 ≥3 秒。
3. 按「完成」。GUI 顯示結果與「舊值 → 新值」。
4. 按「核准並套用」才寫檔。

### 計算（純函式，無 Qt／ROS，離線測試）

- 原始 p：driver 未套標定時就是回報值；已套標定（`frame_active`）時 p = `zero_offset + direction × q`（`MotorStatus` 帶 direction／zero_offset），所以已設定過的關節也能重校。
- `direction`：第一個偏離起點超過 10° 的樣本的符號（操作員定義第一次移動＝＋）。
- 行程：記錄期間 raw p 的最小、最大值。
- `zero_offset`：記錄結尾最後一段 ≥3 秒、起伏 ≤0.5° 的平台平均值。
- `min_position`／`max_position`（raw）：行程兩端各往內縮 0.01 rad（2026-10-06 操作員改；原 0.05 rad。calf 有擋塊，垂下時靠在上端擋塊；hip、thigh 沒有擋塊，範圍是操作員選的。即時模式另允許在限位外 3° 內出力，第一個命令為最近的限位）。
- 拒絕（不給套用）：沒有結尾平台；相鄰樣本跳動 > π（疑似繞圈）；總行程 < 20°；站姿不在限位內；限位超出 ±`mit_p_max`。接近 ±`mit_p_max`（0.3 rad 內）只警告。
- `max_velocity`／`max_torque`／`max_kp`／`max_kd` 原本是 null 時填 1.0／3.0／20／2（10-05 沿用 6 號的決定）；已有值不動。`enabled_in_config`、`mapping_confirmed` 設 true。全部列在「舊值 → 新值」裡讓操作員看。

### 寫入

- 只改選中 slot 的上述欄位，其他 slot 原樣。
- 先用 `load_motor_configs` 驗證新內容，失敗就不寫。
- 備份成 `config/motors.json.bak-YYYYmmdd-HHMMSS`，再以暫存檔＋`os.replace` 原子寫入（`indent=2`）。
- 寫完顯示「driver 要重啟才會讀到」。
- 記錄序列與結果存到 `~/dexmart_hmi_logs/sweep_<joint>_<時間>.json`，oplog 記一筆。不自動寫 `docs/evidence/`（證據只增不改，由操作員或 Claude 另存）。

### 舊校準頁

舊頁（URDF 站姿、「量方向」、行程表、儲存、`leg_candidate`）被新頁取代。`calibrate.py` 與 `leg_candidate.py` 先保留給 CLI 與檢查表；是否刪除另外決定（backlog）。

## 6. 不做

- 不改 driver、TX policy、guard、`pose.py` 行為。
- 不做整腿一鍵 Enable、不做多顆同步姿勢（姿勢模式已有）。
- 不開中／硬硬度。
- 不加實機旗標（操作員決定）。

## 7. 測試與驗證

離線（mock）：
- `tests/test_hmi_live.py`：兩顆同時出力；拖 A 不動 B 的目標；任一顆失效 → 每顆都送 Disable；Esc 全放；「放這顆」只放一顆；不符合條件的關節在別顆出力時被拒；進階頁一次一顆；既有斷言單顆限制的測試改寫。
- `tests/test_sweep_calib.py`：用 10-05 證據 candump 抽出的 ID 1／2／3 序列當 fixture，算出的 `direction` 要等於操作員確認的值（1 號 −1、2 號 +1、3 號 +1），1 號 `zero_offset` 在 −0.0010 ± 0.002 rad；邊界案例（無平台、繞圈、行程太短、限位超出）；寫入：只改目標 slot、有備份、驗證失敗不寫。
- 姿勢頁、校準頁 offscreen 截圖。
- venv 全套。

實機（操作員）：
1. `FD_ONLY`：用新校準頁重校一顆（建議 3 號），結果與 slot 3 現值比較。
2. `MOTION`：calf、hip 各先單顆出力一輪（thigh 已做）；再 calf 出力時 Enable thigh，各自拖 ≤5°，Esc 全放；看 candump 兩顆都有 FD。
