# 2026-10-16 ROS 2 driver CiA402（motor_protocol=cia402）狗上 FL_calf 實機（操作員執行）

**類別：** 硬體。橋接、driver（`motor_tx_policy:=MOTION`）、所有 service call 由操作員在自己的終端機執行；Claude 只建立空的 `vcan2`／`vcan3`、錄 `candump vcan1`、讀操作員貼上的輸出。

## 條件

- 筆電 Ubuntu、ROS 2 Lyrical；程式為未 commit 的工作樹（CiA402 runtime 第一版，審查 🔴「停止幀不確認」修正前的版本），`config/motors.json` 含 `cia402_inc_at_mit_zero`＝90000／`cia402_inc_sign`＝+1（slot 1–3、7–12）。
- 前腿板 `394F354B3035`：`python3 -m can_control.usb2can_bridge --tty …394F354B3035-if00 --ch1 vcan0 --ch2 vcan1 --tx`（auto Pre-op 預設開）。
- `ros2 launch dexmart_bringup system.launch.py backend:=socketcan motor_can_interfaces:=FR=vcan0,FL=vcan1,RR=vcan2,RL=vcan3 start_imu:=false motor_protocol:=cia402 motor_tx_policy:=MOTION`（`ROS_DOMAIN_ID=78`，LOCALHOST）。RR／RL 是空 vcan（後腿板未接橋接）。第一次啟動只給 FR、FL 時 driver 拒絕啟動：`slot 1 (RR_hip) names unknown bus 'RR'`。
- 狗架高，FL 腿無負載以外的支撐；FL 10–12 `01-11`＝5。

## 結果

| 步驟 | 結果 |
|---|---|
| `safe_feedback_poll` 開啟前 | vcan 上沒有任何幀，`/joint_states` 沒有資料（只發佈新鮮回授） |
| 開啟後 `/joint_states` | FL_hip 0.2939、FL_thigh −0.2110、FL_calf −0.0609；與 HMI 量測（`2026-10-16_dog_front_mit_p_vs_cia402_inc.md`）＋MIT 校準換算的 0.2945／−0.2112／−0.0609 相符 |
| `/motor/enable` FL_calf | success（回覆文字仍是 MIT 用語） |
| POSITION −0.011 | 到位 −0.011003 |
| POSITION −0.061 | 讀值時移動中（−0.0500），方向正確 |
| `/motor/e_stop {stop: true}` | candump：`60C#2B40600002000000`（quick stop）→ ack `58C#60…`，1.0 s 後 `60C#2B40600000000000`（disable voltage）→ ack；之後輪詢停止。操作員：「小腿鬆了」 |

證據：`2026-10-16_ros_cia402_fl_calf_estop_vcan1.candump.log`（vcan1，13180 幀）。

## 未驗證

- 急停後 statusword 沒有被讀（輪詢已停），驅動器狀態只有操作員手感確認。
- 審查要求的「停止幀重送直到 statusword 確認」修正版尚未上機。
- 小腿實際轉向（操作員未回報）、`/motor/enable false` 單獨放掉、多關節同時、IPC（Humble）上執行。
