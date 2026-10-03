# 新 GUI（第二階段）功能測試步驟 — 2026-10-01

準備文件，**不是證據**。實測的 log、截圖、筆記請另存到 `docs/evidence/` 的新日期資料夾（只新增，不改既有檔）。
設計與行為細節：`docs/design/2026-10-01_hmi_phase2_note.md`；目前狀態與已知限制：`docs/HANDOFF.md` §2.10。

新 GUI 是 ROS client：不開 CAN、不啟動 driver。馬達會不會動，由 driver 的 `motor_tx_policy` 決定。
**`MOTION` 只由操作員在自己的終端機啟動**（第 3 節）。

## 0. 啟動指令（每一節都用這個）

```bash
docs/checklists/hmi_clean.sh 78 --mock   # 模擬 driver，不經 ROS，不碰 CAN
docs/checklists/hmi_clean.sh 78 --ros    # 連同一個 ROS_DOMAIN_ID 的 driver
```

- 第一個參數是 `ROS_DOMAIN_ID`，要跟 driver 一樣。
- 本機負載高時，視窗要 10–30 秒才出現（VTK 3D 載入）。
- 操作日誌：`~/dexmart_hmi_logs/`（每天一個 JSON Lines 檔，第一筆事件時才建立）。

## 1. 先用 mock 熟悉操作（不碰 CAN）

`docs/checklists/hmi_clean.sh 78 --mock`

依序試，每項看畫面是否符合「預期」：

| # | 操作 | 預期 |
|---|---|---|
| 1 | 拉桿、輸入框、預設姿勢、「目標＝實際」 | 只有目標窗的模型動；回覆列沒有任何 `/motor/*` 呼叫 |
| 2 | 切到「即時」 | 跳出確認對話框；確認後頂端出現即時橫幅 |
| 3 | 選 FR_calf，按住「讓 FR_calf 出力」1 秒 | 回覆列出現 `/motor/enable` 成功；狀態變「出力中・20 Hz 保持」；送出 p 等於目前位置（不跳） |
| 4 | 拖目標窗的 FR 小腿，或改目標後按「送出目標」 | 送出 p 以 ≤15°/s 慢慢跟上；超過限位時顯示到邊界 |
| 5 | 出力中再按住 FR_hip 的確認 | GUI 拒絕「一次只能一個關節出力」，標「未送出」 |
| 6 | 按 Esc | 回到預覽；回覆列有 Disable；狀態不再是出力中 |
| 7 | 再進即時、出力，按 F12 | 軟體急停鎖住；要按住重設才解除 |
| 8 | 進階頁：出力後改五個數值，按「送出並保持」 | mode 顯示 RAW_MIT；位置一樣走斜坡 |
| 9 | 診斷頁 | 看得到 `/motor_status` 間隔、各 service 延遲、「命令實際重送率」（出力中約 20 Hz） |
| 10 | 日誌頁 | 上面每個動作都有一列 |
| 11 | 終端機按 Ctrl-C | 視窗關閉，出力中的關節先送 Disable（日誌最後幾列） |
| 12 | 姿勢頁：轉動、平移或縮放 3D 視角 | 工具列的「斜前方」等視角鈕**全部不亮**（相機已離開預設視角） |
| 13 | 拖幾個關節的目標（含 FR_thigh 這種無馬達、FL_thigh 這種無 slot 的關節），再按工具列「重置」 | 3D 視窗回到斜前方、「斜前方」亮起；有回授的關節目標＝實際，其他回到 0°；回覆列與日誌頁**沒有新的列**（重置只改預覽） |
| 14 | 讓 FR_calf 出力（第 3 步），看「重置」 | 按鈕停用，旁邊出現「先按 Esc 釋放」（滑鼠停在上面看完整原因「出力中（FR_calf）…」）；「目標姿勢」選單暫時隱藏；按 Esc 後兩者恢復 |
| 14b | 按住確認後、driver 回覆前（mock 只有約 0.01 秒，不一定看得到） | 「重置」停用，旁邊「等待 Enable 回覆」 |
| 15 | 左側「IMU」頁 | 姿態（°）、角速度（°/s）、線加速度（m/s²）三張卡各有 x／y／z 數值與「正常・頻率・年齡」；標「軸向暫定 PROVISIONAL」；四張曲線在動，yaw 到 ±180° 時斷開、不畫垂直線；線加速度 z 約 +9.8（MOCK 值） |
| 16 | 回姿勢頁看 3D | 機身中心有紅 x／綠 y／藍 z 軸標（旁註「暫定」），隨 roll／pitch 傾斜、不跟 yaw 轉；右下角顯示 Roll／Pitch 數字（2026-10-02 起只有一個 3D 窗） |

mock 下 IMU 頁的「頻率（估計）」會比 50 Hz 低很多：模擬 driver 跟畫面共用 Qt 執行緒，IMU 頁四張曲線重畫時模擬會變慢。這是 mock 的限制，接 ROS 時頻率由 ROS 執行緒上的收到時間計算，不受影響（`UNVERIFIED`，見第 2 節第 8 步）。

## 2. 接真機但馬達不出力（`FD_ONLY`；Claude 可代跑，你也可以自己跑）

目的：確認 GUI 在真 driver 下看得到 FR_calf 的回授、按鈕的啟用條件與拒絕文字正確。**FD 會釋放力矩：腿要懸空、沒有承重。**

1. 馬達全部上電、穩定後重設 `can0`，確認 `ERROR-ACTIVE`（`PROJECT_MEMORY` P-26）。
2. 終端機 A 錄 CAN：
   ```bash
   D=docs/evidence/$(date +%F)_hmi_p2_fdonly_$(date +%H%M%S)_logs && mkdir "$D" && echo "$D"
   candump -L 'can0,0:0,#FFFFFFFF' | tee "$D/candump_can0.log" > /dev/null
   ```
3. 終端機 B 起 driver：
   ```bash
   source /opt/ros/lyrical/setup.bash && source ros2_ws/install/setup.bash
   export ROS_DOMAIN_ID=78 ROS_LOCALHOST_ONLY=1
   ros2 launch dexmart_bringup system.launch.py motor_backend:=socketcan imu_backend:=mock \
     motor_can_interface:=can0 motor_tx_policy:=FD_ONLY 2>&1 | tee "$D/launch.log"
   ```
4. 終端機 C：`docs/checklists/hmi_clean.sh 78 --ros`
5. 診斷頁開「安全輪詢」→ FR_calf 有回授，右側面板的「實際」角度跟著你手轉的腿變（2026-10-02 起沒有「實際」3D 窗）。
6. 進即時、按住確認出力 → **預期被 driver 拒絕**，回覆列顯示 driver 原文 `motor Enable is blocked by FD_ONLY TX policy`，**GUI 不應因此多送 Disable**（日誌頁沒有 `/motor/enable(false)`）。
7. 關輪詢後回授變「無資料」→「需重新對齊」（閒置驅動器不主動回授，正常）。
8. IMU 頁（這一節 `imu_backend:=mock`，資料來自 ROS 的 mock IMU 節點，不是 HI14）：兩個 topic 都「正常」，頻率接近 `system.yaml` 的 `mock_rate_hz: 100.0`（每個 tick 送同一組固定 TPDO，所以**數值固定不變**是正常的）。真的 HI14 要另外用 500 kbps 起 `imu_backend:=socketcan`（HANDOFF §5 第 2 項），軸向仍是 PROVISIONAL：把機身往前低頭、往右側傾，記下 pitch／roll 的正負，回報給我核對 REP-103 假設。

## 3. 實際出力（`MOTION`，**只由操作員執行**）

前提：第 1、2 節都正常；FR 腿懸空、手能碰到實體急停；只有 slot 6（ID 6＝FR_calf）可以出力。

1. 照第 2 節步驟 1–2 錄 CAN（資料夾名改 `_hmi_p2_motion_`）。
2. 終端機 B：同第 2 節，但 `motor_tx_policy:=MOTION`。
3. 終端機 C：`docs/checklists/hmi_clean.sh 78 --ros`；診斷頁開安全輪詢，等 FR_calf 有回授。
4. 進即時 → 按住「讓 FR_calf 出力」1 秒。預期：馬達不跳、停在原位（第一個命令＝目前位置，Kp 2.9／Kd 1）。
5. 小步拖目標（例如 5°），看右側面板的「實際」與位置曲線跟上。之後試「送出目標」。
6. **每次離開前都按 Esc 或 F12，不要靠逾時**（HANDOFF §3 Gate C2 的 19 秒無 FD 根因仍 `UNKNOWN`）。
7. 驗收重點，candump 要看到：
   - Esc 後約 0.1 秒內有 ID 6 的 `FF…FD`；
   - 關視窗（或 Ctrl-C 終端機 C）後也有 FD；
   - 全程只有 FC／MIT／FD 且只對 ID 6，沒有 FE，沒有錯誤幀。
8. 中止條件：馬達異音、亂跳、位置超出 [−1.02, 0.29] rad、`can0` 進 ERROR-PASSIVE／BUS-OFF → 實體急停，記下時間。

## 4. 測完請告訴我

- 哪一步不符合「預期」，附時間點；
- `$D` 資料夾路徑、GUI 截圖、日誌檔名；
- 第 7 個待決問題（HANDOFF §2.10）有沒有新的想法。
