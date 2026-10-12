# 2026-10-12 裸 IPC 冷開機後，另一台電腦看得到 topic（`nvidia-desktop`，Orin NX）

**類別：硬體（IPC 實機＋台架筆電），沒有送任何 CAN 幀。** 沒有 gs_usb 轉接頭、沒有馬達、沒有 IMU；`MOTOR_TX_POLICY=RX_ONLY`；`robot.env` 未改（`ROS_DOMAIN_ID=78`、`DEXMART_DISCOVERY_RANGE=SUBNET`）。IPC 與台架筆電以網路線直連，兩邊都是 link-local（IPC `eth0` 169.254.33.163，NetworkManager 設定檔 `bench-link`；筆電 `enp3s0f1` 169.254.37.240）。筆電 ROS 2 Lyrical，IPC Humble。

接續 `2026-10-12_bare_ipc_boot_nodes_nvidia_desktop.md`（那次只在 IPC 本機檢查）。

## 1. 問題：13:27 那次冷開機後，筆電看不到任何 topic

- 筆電 `ros2 topic list`（domain 78、`--spin-time 8`）只有 `/parameter_events`、`/rosout`；IPC 本機兩個節點都在。
- IPC 開機 log：`Reached target Network is Online` 13:27:40.47 → driver 啟動 13:27:40.64 → `eth0` carrier 13:27:43.26 → NetworkManager `activated` 13:27:44.46 → avahi 登記 169.254.33.163 於 13:27:49.63。driver 啟動時 `eth0` 還沒有 IPv4。
- 13:3x 在 IPC `sudo systemctl restart --no-block dexmart-robot` 後，筆電立刻看到 8 個 topic（`ros2 node list` 仍是空的；Lyrical 對 Humble，未追）。

判讀：DDS participant 建立時沒有該網路位址，之後不重新掃描介面。**推論**，依據是上面兩個觀察與時間順序；沒有另外抓 DDS 封包。

## 2. 修正後冷開機（`start_robot.sh` 啟動前等 IPv4，最多 30 秒；未 commit 的工作樹，IPC 上的檔案 SHA-256 `6dd17c56…` 與 repo 相同）

操作員重開機，開機時間 13:57:54；之後沒有重啟任何服務。

```
13:58:04.54  Started DEXMART robot dog ROS 2 drivers
13:58:07.20  eth0 carrier: link connected
13:58:09.17  eth0 Activation: successful
13:58:13.80  avahi: Registering new address record for 169.254.33.163 on eth0.IPv4
13:58:14.20  start_robot.sh: dexmart-robot: network address on eth0 after 9 s
13:58:15.57  [dexmart_motor_driver]: waiting for CAN interface can_motor
13:58:15.66  [dexmart_hi14_imu_driver]: waiting for CAN interface can_imu

dexmart-robot  active  NRestarts=0
dexmart-can    activating（dexmart-can: no gs_usb CAN adapter found，重試中）
```

筆電（沒有重啟 IPC 的服務）：

```
ros2 topic list: /diagnostics /imu/data /imu/euler /joint_states /motor_commands /motor_status /parameter_events /rosout
ros2 topic echo /diagnostics --once:
  name: dexmart/motor_can
  message: waiting for CAN interface can_motor
```

開機到節點就緒約 21 秒。

## 3. 操作員觀察

開機畫面出現 `Failed to start DEXMART CAN interfaces (bitrate and up; no frames sent)`。沒有轉接頭時這是預期的：`dexmart-can` 找不到 gs_usb 而失敗，之後每約 40 秒重試；不影響 `dexmart-robot`。

## 不可推論

- 只測了這一台、一次冷開機、網路線直連 link-local。接到有 DHCP 的區網時 `bench-link` 仍是 link-local，與對方不同網段：**未測，預期找不到**。
- 開機後才插網路線：未測；依設計 30 秒內插上可以，之後要 `sudo systemctl restart dexmart-robot`。
- AAEON 那台有 USB 橋接介面 `l4tbr0`（192.168.55.1）；腳本看到任何一個有 IPv4 的 UP 介面就不再等，可能不等網路孔：未測。
- Isaac Sim 端：未測。
