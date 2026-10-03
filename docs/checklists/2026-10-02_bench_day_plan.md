# 下一次台架日：6 號拖曳＋19 秒問題重現＋RR 腿量測

**性質：** 準備文件，不是證據；結果另存成 `docs/evidence/` 下的新日期資料夾，只新增、不改既有檔。**`MOTION` 只由操作員在自己的終端機執行**；FD_ONLY 量測由 Claude 代跑或操作員自己跑。
**順序：** 第 1 部分過了才做第 2 部分；第 3 部分要等 `config/motors.json` 經操作員核准之後。
**依據：** `docs/checklists/2026-10-01_hmi_phase2_test.md`、`2026-10-01_gate_c_slot6_procedure.md`、`2026-10-01_leg123_fd_only_procedure.md`、`docs/design/2026-10-02_pose_mode_decisions.md`、`docs/design/2026-10-02_urdf_limits_from_bench_proposal.md`。

## 0. 每次開始前（共用）

- [ ] 腿懸空、不承重；實體急停放在手邊，旁邊有人。
- [ ] 只有這一部分要用的馬達上電：第 1 部分只開 ID 6；第 2、3 部分開 ID 1、2、3。
- [ ] 沒有 DEXMART driver 在跑：`pgrep -fa 'dexmart_(motor|imu)_driver'` 應無輸出。
- [ ] 馬達**全部上電之後**再重設 `can0`（上電會讓它進 ERROR-PASSIVE，`PROJECT_MEMORY` P-26），確認 `ERROR-ACTIVE 1000000`：
  ```bash
  sudo ip link set can0 down && sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up
  ip -details link show can0 | grep -E "can state|bitrate"
  /usr/bin/python3 -c "from can_control import fence_stamp; print(fence_stamp.stamp_status())"   # 要 True
  ```

## 1. 6 號：用新 GUI 拖曳（操作員執行 `MOTION`）

照 `docs/checklists/2026-10-01_hmi_phase2_test.md` **第 3 節**做：錄 candump → `MOTION` 起 driver（`start_gui:=false`）→ `docs/checklists/hmi_clean.sh 78 --ros` → 診斷頁開安全輪詢 → 姿勢頁進即時 → 按住讓 FR_calf 出力 → 小步拖（先 5° 以內）→ 每次離開都按 Esc 或 F12。

**這次要順便確認的：**
- 方向：拖「腳往後」時，實際窗（右側面板「實際」）是不是往同一邊變。6 號的方向有衝突，記下實際觀察。
- GUI 診斷頁的 service 往返延遲、`/motor_status` 間隔（B7 要的量測，先在本機記錄）。

## 2. 19 秒問題重現（緊接在第 1 部分之後，同一組 driver＋GUI）

**目的：** 驗證「GUI 突然消失、沒有送 Disable 時，driver 約 0.35 秒後會自己送 FD」。這是姿勢模式上實機前的硬條件（2026-10-01 Gate C2：最後一個 MIT 之後 19 秒都沒有 FD，根因 `UNKNOWN`）。

1. 6 號保持出力、停在目前位置（不拖，讓它靜止保持）。腿懸空。
2. 開另一個終端機，**強制結束 GUI**，GUI 就沒有機會送 Disable：
   ```bash
   pkill -KILL -f 'python3 -m can_control.hmi.app'
   ```
3. 看腿：預期約 0.35 秒後失去力矩（腿會鬆）。**不要按任何東西**，等 30 秒。
4. 終端機 A 的 candump 繼續錄，之後交給 Claude 分析：最後一個 `006#`（MIT）跟下一個 `006#FFFFFFFFFFFFFFFD`（FD）相隔多久。

**判定：**
- 0.5 秒內出現 FD → 通過，記下時間差。
- 超過 1 秒還沒有 FD、腿仍在出力 → **重現了**。立刻用下面任一種方式放力，然後停止這部分的測試：
  ```bash
  cansend can0 006#FFFFFFFFFFFFFFFD        # 只送 FD（guard 允許；Claude 也可以送）
  ```
  或實體急停。之後把 candump、launch.log 交給 Claude 找原因。

這部分重複 3 次（每次重開 GUI、重新出力），三次都通過才算通過。

## 3. RR 腿（ID 1、2、3）：零點、方向、擋塊量測（FD_ONLY，馬達不出力；Claude 可代跑）

照 `docs/checklists/2026-10-01_leg123_fd_only_procedure.md` 起 FD_ONLY driver 並開安全輪詢，但 GUI 改用新的 `docs/checklists/hmi_clean.sh 78 --ros`：
- 安全輪詢在「診斷」頁。
- 每顆的原始 p 在「總表」頁。

逐顆量（一次只動一個關節）：

1. **零點（照 URDF 零位）：** 在姿勢頁按「重置」，3D 目標窗就是 URDF 零位（所有關節 0°）。把 RR 腿擺成一樣的姿勢，在總表記下 ID 1、2、3 的 p。
2. **方向：** 每顆往 URDF 的正方向轉一點，記錄 p 是增加還是減少。URDF 正方向：hip＝腳往機器狗右邊（RR 是往外）；thigh＝腳往後；calf＝膝蓋打開（伸）。對照提案的推算：ID 1 −1、ID 2 +1、ID 3 +1。
3. **擋塊：** 每顆轉到兩端，**逐端**記 p，並口述確認是不是機構擋塊。腳太長時先把小腿收起來再轉。
4. 量完由 Claude 用對照提案的公式換算成 URDF 角度，扣掉安全餘量（建議 5°，待你定），整理成 URDF 限位與 `motors.json` 限位的提案，**等你核准才寫入**。

## 4. RR 腿逐顆出力（等第 3 部分核准寫入之後；操作員執行 `MOTION`）

ID 1、2、3 各自照第 1 部分做一次，**一次一顆**：單顆模式只允許一顆出力。三顆一起動屬於姿勢模式，要等第 2 部分通過才上實機。

## 5. 中止條件（任何一項成立就按 F12，必要時用實體急停）

- 馬達在沒下命令時動，或動的方向、幅度跟命令不符。
- 位置接近限位，力矩回授異常大，有異音或頂住的感覺。
- `can0` 進 ERROR-PASSIVE／BUS-OFF，或 candump 出現錯誤幀。
- GUI 顯示 stale、offline、fault，或命令一直被拒。
- 任何你覺得不對的事。

## 6. 結束後交給 Claude

每部分的 `$D` 資料夾路徑、GUI 截圖、操作日誌（`~/dexmart_hmi_logs/` 當天的檔）、第 3 部分的讀值。Claude 會分析 candump、更新 HANDOFF，並準備 URDF／`motors.json` 的限位提案。
