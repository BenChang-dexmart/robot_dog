# 2026-10-01 ROS Gate C（ID 6／slot 6 `FR_calf`）摘要

**類別：硬體、ROS 2 driver、單顆 ID 6、`can0` 1 Mbps、IMU mock、操作員在自己的終端機與 GUI 執行（2026-10-01 09:36 起）。** 本檔是新增檔案，由 Claude 事後依 `candump_can0.log` 解碼寫成；GUI 上的操作順序來自操作員口述與 candump 時間軸，沒有螢幕錄影。原始檔：`candump_can0.log`（SHA-256 `ce506ce2…bee09e`，含錯誤幀遮罩，錄製中途寫入、此值為整理時的值）、`launch.log`（只含啟動段，不含關機段）。

## 條件

- driver：`motor_backend:=socketcan imu_backend:=mock motor_can_interface:=can0`，`motor_tx_policy` `MOTION`（操作員啟動）；`ROS_DOMAIN_ID=78`、`ROS_LOCALHOST_ONLY=1`。啟動時 `ros2 launch` 帶的 GUI 因 snap 環境變數死掉（`PROJECT_MEMORY` P-22），GUI 之後另用 `docs/checklists/ros_gui_clean.sh` 起；driver 不受影響。
- 只有 ID 6 上電並有回覆（口述）；slot 6 限位 p [−1.02, 0.29]、`|V|≤1.0`、`|T|≤3.0`、`Kp≤20`、`Kd≤2`（`config/motors.json`）。腿懸空（口述）。
- 整個 log：157871 幀、4090 秒；FD 108920、FC 2554（全部送 ID 6）、MIT 15873（全部送 ID 6）、ID 6 回授 30524；**沒有 FE（Set Zero）、沒有送給其他 ID 的 FC／MIT、錯誤幀 0**；`can0` 全程 ERROR-ACTIVE（`error-pass`／`bus-off` 0）。

## 觀察到的事

| 項目 | 結果（`OBSERVED`，單顆單次） |
|---|---|
| Enable ＋ FC keep-alive | 10:10:03 起約 5 Hz 的 FC，每個 FC 驅動器回一個回授幀；回授位置碼不變、馬達沒動 |
| 單次 MIT（未開 Hold） | 10:13:16，`p_des`＝0.0（GUI 當時 Position Target 為 0.000，不是目前位置 −0.424），Kp≈2、Kd≈1、τ_ff 0；位置 −0.424→−0.306（約 0.12 rad）；第一個 MIT 幀後 0.363 s 送 FD，**命令逾時 0.35 s 在真機上觀察到** |
| Hold（20 Hz，約 50 MIT 幀/秒） | 目標序列（Kp／Kd）：−0.315（2／1，32.7 s）、−0.311（2／1，30.3 s）、−0.177（2／1，33.5 s）、−0.030（2／1，16.1 s）、−0.177（4.9／1，18.1 s）、−0.030（4.9／1，24 s）、−0.112（7.9／1，21.6 s）、−0.030（7.9／1，49 s）。MIT 幀解碼出的 `p_des`／Kp／Kd 與設定一致 |
| 追蹤與摩擦 | 目標差 0.146 rad：Kp 2 位置不動（約 0.29 Nm）；Kp 4.9 只動 0.005 rad（Torque 回授約 0.6–0.9，最大 1.07 Nm）；Kp 7.9 從 −0.112 動到 −0.096 後停（Torque 約 0.45–0.55 Nm）。回授 Torque 與 Kp×誤差吻合，馬達有出力但腿停在力矩≈靜摩擦處（摩擦估約 0.5–0.9 Nm、隨位置變，原因 `UNKNOWN`）；死區大小約 摩擦÷Kp。**位置精度未達成，也未量化** |
| 外力事件 | 第二次 Hold（目標 −0.311、Kp 2）期間回授位置到 −1.015（離下限 −1.02 只差 0.005 rad，Torque 1.4–1.6 Nm），目標未變，推定腿被外力移動（原因 `UNKNOWN`，未確認是手或重力） |
| E-stop（`MOTION` 下） | 最後的 FD 突發（全部 ID 1–4、6–10）對應操作員按軟體急停；E-stop 之後的 reset、關機 FD 在 log 內無法與前者分開，**不單獨判定** |

## 沒做、沒驗證

- 往伸（p 減少）方向的受控動作：`UNVERIFIED`（外力事件不算）。進入阻力區（p −0.82～−0.45）：未做。
- 位置追蹤精度、重複性、Kp 提高後的行為（只到 Kp 7.9）：`UNKNOWN`。
- 方向、零點、joint frame、多馬達、前後 bus、IMU 同步：不在這次範圍。
- 步驟 3（重新確認行程）沒有執行；ID 6 p 兩端是否仍在 [−1.02, 0.29]：`UNVERIFIED`。

## 過程中的事件（不是硬體結果）

- 10:14 操作員在 GUI 的 Mapping 分頁按 「Assign / Save Mapping」，「Detected ID」預設為 Unassign，**slot 6 被取消指派並寫入 `config/motors.json`**（`motor_id` 6→null、`mapping_confirmed` true→false；限位與其他槽沒動）。10:24 操作員用 Discover＋指派還原（`motor_id` 6、`mapping_confirmed` true）。GUI 現在對「取消已指派的槽」會跳確認。
- `can_control/ros2/gui.py` 在本次期間被 Claude 修改（未 commit）：預設選第一個啟用的槽、Enable 灰掉時顯示原因、下拉與數字框白底（深色主題下看不清）、切到 Raw MIT 自動填目前位置、取消指派確認。`reviewer` 審過前兩項，其餘為後續小改。
