# Gate C 操作步驟：ROS 2 driver 實機控制 ID 6（slot 6 `FR_calf`）

**性質：** 準備文件，不是證據。**操作員在自己的終端機執行，Claude 不跑、不送任何會讓馬達運轉的訊號。** 這份準備不等於授權；授權只在你當次下令執行時成立，不延續。
**範圍：** 單顆 ID 6、單條 `can0`、1 Mbps、IMU 用 mock。不涵蓋多馬達、方向／零點校準、遠端 SSH。
**備好日期：** 2026-10-01。依據：`docs/PROJECT_PLAN.md` Hardware gates、`docs/evidence/2026-09-29_id6_bench_joint_limits.md`、`docs/evidence/2026-10-01_ros_gate_b_092747_logs/`、讀碼（`can_control/panel_safety.py`、`ros2/motor_runtime.py`）。

## 0. 先讀：已知風險與 `UNKNOWN`

| 項目 | 狀態 |
|---|---|
| Enable（FC）後驅動器保留什麼目標、馬達會不會動 | `UNKNOWN`（原廠文件未載明；`panel_safety` 要操作員自己確認） |
| 重送 FC（keep-alive，5 Hz）驅動器怎麼反應 | `UNVERIFIED`；本次 Gate C 要驗 |
| `max_torque`（3.0 Nm）只檢查 `torque_ff`。**Kp × 位置誤差不受它限制**（讀碼）。MIT 公式 τ = Kp·Δp + Kd·Δv + τ_ff 依 OMX 文件，驅動器實際飽和行為 `UNKNOWN` | 所以用小 Kp、小步；`max_kp`=20 是上限不是建議值 |
| 限位 −1.02／0.29 是 09-29 當次上電的**原始回授 p**（`direction`／`zero_offset` 為 null，所以命令直接用原始 p）；零點是否跨斷電穩定 `UNVERIFIED` | 步驟 3 重新確認 |
| 09-29 斷電前馬達曾到 +0.4253，高於現在的上限 0.29，原因未確認（blocker `JOINT_LIMIT_SOURCE_UNRESOLVED` 縮小未解除）；ID 6 的 MIT 範圍 ±3.2 rad 與 bench 觀察值 4.59 rad 對不上，`UNVERIFIED` | `PROJECT_PLAN` 要求再做動作測試前先釐清限位行為：**由你判斷步驟 3 的結果夠不夠** |
| 阻力區 p −0.82～−0.45（往伸峰值約 2.9 Nm，最大約 3.3）；離開伸直端前約 11°（p −1.06～−0.87）曾頂住 5–6 Nm 未通過 | 初次測試不進這兩段 |
| 使用的 GUI 是現有 `gui.py`，從未在真實 `ros2 launch` 下開過；要重做 | 步驟 1 先 mock 預演 |
| ID 6 = `FR_calf` 只是口述對應；反向（往伸）運動 `UNVERIFIED` | 先往收，往伸最後做 |

## 1. 預演（mock，不碰 CAN；操作員或 Claude 皆可）

```bash
source /opt/ros/lyrical/setup.bash && source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=78 ROS_LOCALHOST_ONLY=1
ros2 launch dexmart_bringup system.launch.py backend:=mock start_gui:=true
```

在 GUI 走一遍：選 slot 6 → Enable → Mode 選 Raw MIT → 「Use Current Position」（使用目前位置）→ 「Apply Command」（套用命令）→ 「Hold Command (20 Hz)」（保持命令）→ 停 Hold → E-stop（軟體急停）。確認每個按鈕你都看得懂。Ctrl-C 結束。mock 結果不是硬體驗證。

## 2. 實體準備（逐項勾）

- [ ] 腿／馬達固定在支架，**腿懸空、不承重**；行程兩端有你能立刻頂住或擋住的方法（物理停止方案）。
- [ ] 實體急停在手邊，旁邊有人。
- [ ] **只有 ID 6 上電**，其他馬達斷電；沒有其他 CAN 傳送者（沒有別的 `cansend`、GUI、driver）。
- [ ] 沒有 DEXMART driver 在跑：`pgrep -fa 'dexmart_(motor|imu)_driver'` 應無輸出。
- [ ] `can0` 為 `UP ERROR-ACTIVE 1000000`：`ip -details link show can0 | grep -E "can state|bitrate"`。若是 PASSIVE，先照 Gate B 的重設（`ros_gate_b.sh` 內有指令）再回來。
- [ ] fence stamp 有效：`/usr/bin/python3 -c "from can_control import fence_stamp; print(fence_stamp.stamp_status())"`（TX 路徑有改動就要重跑 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_tx_policy_fence.py -q`）。
- [ ] 你清楚第 6 節的**中止條件**。

## 3. 重新確認行程（FD_ONLY，馬達不激磁；Claude 可做）

目的：確認這次上電後原始 p 的兩端仍在 [−1.02, 0.29]。照 `docs/checklists/ros_gate_b.sh noload` 的方式起 `FD_ONLY` driver 與安全輪詢，你用手慢慢轉全行程，看 `/joint_states`（或 `ros2 topic echo /joint_states`）的位置。

- 兩端都落在範圍內 → 往下。
- 任一端超出或差很多 → **停**。限位要重量、重新核准才能改 `config/motors.json`；不要在這份流程裡改。
- 把兩端讀值記進實驗記錄（新檔，不改 09-29 的檔）。

## 4. 錄製與啟動（兩個終端機）

**終端機 A — 錄 CAN（含錯誤幀），先開：**

```bash
D=docs/evidence/$(date +%F)_ros_gate_c_$(date +%H%M%S)_logs && mkdir "$D" && echo "$D"
candump -L 'can0,0:0,#FFFFFFFF' | tee "$D/candump_can0.log" > /dev/null
```

**終端機 B — 啟動 driver（`MOTION` 是操作員專屬）：**

```bash
source /opt/ros/lyrical/setup.bash && source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=78 ROS_LOCALHOST_ONLY=1
ros2 launch dexmart_bringup system.launch.py motor_backend:=socketcan imu_backend:=mock \
  motor_can_interface:=can0 motor_tx_policy:=MOTION start_gui:=true 2>&1 | tee "$D/launch.log"
```

（`$D` 要在 B 也設成 A 印出的路徑。）GUI 標籤應顯示 REAL CAN／`MOTION`，slot 6 回授有效；若不是就 Ctrl-C，不要繼續。

## 5. 操作步驟（每步等你看完再下一步）

0. **讓 Enable 按得下去（2026-10-01 實測發現，GUI 一開始是灰的）：**
   - 終端機 C 啟動 GUI：`docs/checklists/ros_gui_clean.sh`（launch 帶的 GUI 在這台會因 snap 環境變數死掉，driver 不受影響，見 `PROJECT_MEMORY` P-22；第 4 節的 launch 指令把 `start_gui:=true` 改成 `start_gui:=false` 更乾淨）。
   - 若右上角軟體急停是 LATCHED：按左下「重置急停」。
   - 「ID 對應 / 調試」分頁 → 「開始安全輪詢（僅 FD）」（FD 會釋放力矩，腿要懸空）。
   - 回「馬達控制」分頁：State 要是 online、回授年齡 < 350 ms，Enable 才會亮。沒有輪詢就沒有回授（閒置驅動器不主動回授，Gate A 重跑與 Gate B 皆 `OBSERVED`），按鈕會因 OFFLINE 保持灰色。
   - Enable 會由 driver 自己停掉輪詢再送 FC，不必手動停。

1. **只 Enable。** GUI 選 slot 6 → Enable，**先不下命令**。看 20 秒：
   - `feedback_age_sec` 持續 < 0.35 s；`/diagnostics` 的 `tx_rate_hz` 約 5；馬達不動、無異音、無錯誤幀。
   - 這一步驗 FC keep-alive。馬達動了或 age 超過 0.35 s → **E-stop 或實體急停**，記下現象；之後把 `ros2_ws/src/dexmart_bringup/config/system.yaml` 的 `enable_keepalive_hz` 改 0 再回報（那是 Claude 與你討論後的後續，不要現場改）。
2. **原地保持。** Mode 選 Raw MIT（切換時 Position Target 會自動填目前位置；**確認它等於左邊的 Position**），`v=0`、`τ_ff=0`；**Kp 建議起始 2、Kd 建議起始 1（建議值，未驗證，你自己調）**。**直接勾「Hold Command (20 Hz)」，不要先按 Apply**：Apply 只送一次，0.35 s 後 driver 就失能（2026-10-01 實測：單次 MIT 命令 0.363 s 後送 FD），人手來不及勾 Hold；勾 Hold 的當下就用欄位值開始 20 Hz 重送。看 10 秒：位置不漂、`torque` 回授小。被拒時 GUI 的 service 回覆文字就是原因，記下原文。
3. **小步往收（p 增加）。** 目標 = 目前 p + 0.02 rad（約 1°），Apply，等 2 秒，看實際 p 跟上多少。逐步加到 0.05 rad。記每步的「目標／實際／力矩回授」。不要超過 0.29，也不要進阻力區。
4. **小步往伸（p 減少，`UNVERIFIED`）。** 同樣 0.02 rad 起，從收端回到起點附近即可；**不要進 p −0.82～−0.45 與伸直端 −1.0 附近**。
5. **命令逾時（驗 0.35 s）。** Hold 中關掉 Hold（取消勾選）。預期：約 0.35 s 後 driver 失能並送 FD；`/motor_status` 變 disabled，candump 出現 `FF…FD`。**腿會失去力矩**，確認懸空無承重。
6. **E-stop。** 重新 Enable＋Hold 後按 E-stop。預期：latched、目標清除、FD 送出。再 reset，確認馬達仍是 disabled。
7. **結束。** Disable → 終端機 B 按 Ctrl-C（SIGINT；預期 shutdown 會盡力送 FD）→ 終端機 A 再多錄 5 秒後 Ctrl-C。

## 6. 中止條件（任何一項成立就 E-stop，必要時實體急停，並停止測試）

- 馬達在你沒下命令時動；或動的方向／幅度與命令不符。
- `feedback_age_sec` 持續 > 0.35 s，或 GUI 出現 stale／offline／fault latched。
- `can0` 掉到 ERROR-PASSIVE／BUS-OFF，或 candump 出現錯誤幀。
- 力矩回授超過 3 Nm、聽到異音或感到頂住（尤其伸直端）。
- 位置接近 −1.02 或 0.29。
- 任何你自己覺得不對的事。

## 7. 通過標準（每項分開判，只能判到你實際看到的）

| 項目 | 通過看什麼 |
|---|---|
| Enable＋keep-alive | 步驟 1：age < 0.35 s、`tx_rate_hz` 約 5、無異動 |
| ROS 命令通到馬達 | 步驟 2–4：RAW_MIT 被接受、位置依命令移動；candump 有 MIT 幀（8 位元組、ID 6） |
| 命令逾時 | 步驟 5：約 0.35 s 後 FD |
| E-stop | 步驟 6：FD 送出、latched、reset 後仍 disabled |
| 關機 | 步驟 7：結束時有 FD，沒有 MIT 幀殘留 |

## 8. 事後

- 把 `$D` 資料夾（`candump_can0.log`、`launch.log`）、GUI 截圖、你的筆記（含每步的目標／實際／力矩、拒絕原文）放進 `docs/evidence/` 新日期檔；只新增，不改既有檔。
- 告訴 Claude 結果。Claude 依此更新 `docs/HANDOFF.md` §3／§4（標明「硬體、ROS 2、單顆 ID 6、操作員執行」）；沒做的項目維持 `UNVERIFIED`。反向、阻力區、重複性都不要寫成已驗證，除非這次真的測了。
