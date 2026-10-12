# 2026-10-12 裸 IPC 冷開機後 ROS 2 節點存在（`nvidia-desktop`，Orin NX）

**類別：硬體（IPC 實機），沒有送任何 CAN 幀。** 沒有 gs_usb 轉接頭、沒有馬達、沒有 IMU；`MOTOR_TX_POLICY=RX_ONLY`；`robot.env` 未改（`MOTOR_CAN_INTERFACE=can_motor`、`IMU_CAN_INTERFACE=can_imu`、`ROS_DOMAIN_ID=78`）。

**受測版本：** `8c71cd9` 加未 commit 的 13 個檔（節點等待 CAN 介面；見 `docs/HANDOFF.md` §5 第一條末 2026-10-12 下午）。安裝方式：只複製這 13 個檔到 `/home/nvidia/robot_dog`（其餘檔案的 SHA-256 與 repo 相同），在 IPC 上跑 fence 測試（46 passed，stamp 13:23:35）與 `tests/test_ipc_can_setup.py`、`test_ipc_start_script.py`、`test_ros_nodes_waiting_can.py`（30 passed），再 `sudo deploy/ipc/install.sh`。舊檔備份：IPC 的 `~/robot_dog_backup_pre_wait_20261012.tgz`。

## 1. 安裝後重啟服務（13:23）

- `dexmart-robot` active、`NRestarts=0`；`dexmart-can` 失敗後自動重試（`restart counter is at 1`）。
- `ros2 node list`：`/dexmart_hi14_imu_driver`、`/dexmart_motor_driver`。

## 2. 操作員重開機（開機時間 13:27:27，檢查於約 13:28:45）

```
can0             DOWN           <NOARP,ECHO>          # 只有板載 mttcan，沒有 gs_usb
dexmart-can      activating                            # 找不到轉接頭，重試中
dexmart-robot    active  NRestarts=0  ActiveEnterTimestamp=13:27:40
systemctl is-system-running: running
list-jobs: dexmart-can.service start running           # 只有這一個 job
journal "socketcan backend refused": 0 筆

[dexmart_motor_driver]: waiting for CAN interface can_motor
[dexmart_motor_driver]: Motor driver ready: backend=socketcan, interface=can_motor, slots=12, control_rate=50 Hz
[dexmart_hi14_imu_driver]: waiting for CAN interface can_imu
[dexmart_hi14_imu_driver]: HI14 driver ready: backend=socketcan, interface=can_imu, node_id=8, frame_id=imu_link; receive-only

nodes:  /dexmart_hi14_imu_driver  /dexmart_motor_driver
topics: /diagnostics /imu/data /imu/euler /joint_states /motor_commands /motor_status /parameter_events /rosout
/diagnostics:
  dexmart/motor_can     message: waiting for CAN interface can_motor
  dexmart/hi14_canopen  message: waiting for all TPDO1-4 / stale feedback; waiting for CAN interface can_imu
```

開機到 driver 啟動約 13 秒。

## 不可推論

- 只測了這一台、這一次冷開機、沒有接網路線以外的變化；AAEON 那台未測。
- 轉接頭之後插上、節點自動接上：**未測**（只有離線測試）。
- `dexmart-can` 的 start job 在重試期間一直是 running：`systemctl start dexmart-can`（不加 `--no-block`）是否會卡住未測。
- 從另一台電腦或 Isaac Sim 看到這些節點：這次未測（上午舊版、有轉接頭時台架筆電看得到）。
- IMU 節點當掉後 respawn：未測。
