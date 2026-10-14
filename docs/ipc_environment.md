# 機器狗 IPC 環境設定文件（DRT2-14）

照這份文件可以重建 IPC 的執行環境。標註「已在 IPC 實測」的事實來自 2026-10-07 透過 SSH 讀取，原始紀錄存在 IPC 的 `~/env_record_2026-10-07.txt` 和 `~/dpkg_list_2026-10-07.txt`。標 `UNKNOWN`／`UNVERIFIED` 的項目還沒在 IPC 上確認。

## 1. 硬體與系統（已在 IPC 實測，2026-10-07）

| 項目 | 值 |
|---|---|
| 機型 | AAEON BOXER-8652AI-B1（`/proc/product`：`BOXER-8652AI-B1_J6.2.1_A00_1.0.0_20260205`） |
| OS | Ubuntu 22.04.5 LTS arm64 |
| Jetson | L4T R36.4.4，JetPack 6.2.1，kernel 5.15.148-tegra |
| 記憶體／儲存 | 7.4 GiB；NVMe 219 GB |
| Python | 3.10.12（`/usr/bin/python3`） |
| ROS 2 | Humble（`ros-humble-ros-base`，用 ros2-apt-source 1.3.0 安裝） |
| 帳號 | `aaeon` |
| 網路 | 有線 `ether0`／`ether1`；機身沒有 Wi-Fi 模組。2026-10-08 起用 USB Wi-Fi 網卡 **Netgear A6210**（MT7612U，2.4／5 GHz，802.11ac 2×2，插在 USB 3 孔）→ `wlan0`，連 `Dexmart`（DHCP，當天拿到 `192.168.11.56`），驅動見 §2。先試過的 TL-WN823N（RTL8192EU）訊號太差，已拔掉，留作備用 |
| 內建 CAN | `can0`（mttcan），支援 CAN FD，**不使用**。機器狗的 CAN 全部走 USB gs_usb 轉接頭（見 §4） |
| iproute2 | 5.15.0。不開 listen-only 時 JSON 不輸出 `ctrlmode`，`can_control.interface_status` 已處理（2026-10-08） |

**不要執行 `sudo apt upgrade`**：會蓋掉 AAEON 的 kernel、DTB 和 bootloader。安裝套件前先用 `apt-get -s install …` 乾跑，確認沒有 `nvidia-l4t-*` 或 `linux-*` 被更動。

## 2. 安裝套件

- apt：`ros-humble-ros-base`、`python3-colcon-common-extensions` 等 colcon 工具。完整清單見 `~/dpkg_list_2026-10-07.txt`。
- pip（`--user`）：`pytest 8.4.2`、`python-can 4.6.1`。apt 版本不能用：pytest 6.2.5 沒有 `pytest.StashKey`；python3-can 3.3.2 不符合 `setup.py` 要求的 `>=4.6,<5`。版本範圍見 repo 的 `requirements.txt`。
- IPC 不跑 GUI，所以不用裝 PySide6。需要 PySide6 的測試會自動跳過。
- **gs_usb kernel 模組（自己編譯，2026-10-08）：** L4T 的 kernel 沒有開 `CONFIG_CAN_GS_USB`，所以 USB CAN 轉接頭沒有驅動。做法：
  1. 從 kernel.org stable 下載 v5.15.148 的 `drivers/net/can/usb/gs_usb.c`（sha256 `d1ee028f…ac06`）。
  2. 在 IPC 的 `~/gs_usb_build/` 放這個檔和一行 Makefile `obj-m += gs_usb.o`，執行 `make -C /lib/modules/$(uname -r)/build M=$PWD modules`。用到的是已安裝的 `nvidia-l4t-kernel-headers` 36.4.4 和 gcc 11.4。
  3. 安裝：`sudo install -D -m 0644 gs_usb.ko /lib/modules/$(uname -r)/updates/gs_usb.ko && sudo depmod -a`，開機載入設在 `/etc/modules-load.d/gs_usb.conf`。
  4. 模組沒有簽章，kernel 會標示 tainted（kernel 沒有強制簽章，所以可以載入）。

  kernel 換版本（例如 L4T 更新）後要重新編譯。移除方式：刪掉 `.ko` 和 `.conf`，再執行 `depmod -a`。
- **mt76x2u Wi-Fi 模組（A6210 用，自己編譯，2026-10-08）：** L4T 完全沒編 mt76 系列。做法：
  1. 從 kernel.org v5.15.148 下載 `drivers/net/wireless/mediatek/mt76/` 根目錄的 `.c`、`.h`、Makefile，以及 `mt76x2/` 子目錄（共 48＋21 個檔案）。
  2. 在 `~/mt76_build/` 執行 `make -C /lib/modules/$(uname -r)/build M=$PWD CONFIG_MT76_CORE=m CONFIG_MT76_USB=m CONFIG_MT76x02_LIB=m CONFIG_MT76x02_USB=m CONFIG_MT76x2_COMMON=m CONFIG_MT76x2U=m modules`，會產生 6 個模組。
  3. 安裝到 `/lib/modules/$(uname -r)/updates/mt76/`，再執行 `depmod -a`。插上網卡時會依 USB ID 自動載入。

  韌體 `mt7662u.bin`、`mt7662u_rom_patch.bin` IPC 本來就有。
- **rtl8xxxu Wi-Fi 模組（TL-WN823N 備用卡，自己編譯，2026-10-08）：** L4T 沒有 `CONFIG_RTL8XXXU`。做法和 gs_usb 一樣：
  1. 從 kernel.org v5.15.148 下載 `drivers/net/wireless/realtek/rtl8xxxu/` 的 8 個檔案（Makefile、`rtl8xxxu.h`、`rtl8xxxu_regs.h`、`rtl8xxxu_core.c`、`rtl8xxxu_8192e.c`、`rtl8xxxu_8723a.c`、`rtl8xxxu_8723b.c`、`rtl8xxxu_8192c.c`）。
  2. 在 `~/rtl8xxxu_build/` 執行 `make -C /lib/modules/$(uname -r)/build M=$PWD CONFIG_RTL8XXXU=m modules`。
  3. 安裝到 `/lib/modules/$(uname -r)/updates/`，開機載入設在 `/etc/modules-load.d/rtl8xxxu.conf`。

  TL-WN823N（`2357:0109`）在驅動裡標示為實測可用。韌體 `rtlwifi/rtl8192eu_nic.bin` IPC 本來就有。NetworkManager 原本把 Wi-Fi 無線電關著，已用 `nmcli radio wifi on` 打開，重開機後保留。Wi-Fi 連線由操作員自己用 `sudo nmcli --ask dev wifi connect "Dexmart"` 建立，密碼不寫進文件。

## 3. 程式碼與建置

```bash
# 從台架機同步：要用 -a，保留 ros2_ws/src/can_control 的 symlink。
# 只排除 .git、.claude。不要排除 docs/evidence：有幾個測試會讀證據檔，少了會失敗，fence stamp 就寫不出來。
rsync -a --delete --exclude .git --exclude .claude \
  ~/桌面/Dexmart/robot_dog/ aaeon@<IPC>:~/robot_dog/

# 在 IPC 上：
cd ~/robot_dog/ros2_ws && source /opt/ros/humble/setup.bash
colcon build --symlink-install     # 一定要 --symlink-install：driver 要從 source tree 讀 fence 檔
cd .. && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests -q --ignore=tests/test_ros_nodes_mock.py
```

只有當次執行的測試全部通過、而且包含整個 `tests/test_tx_policy_fence.py` 時，才會寫入 fence stamp。只要 stamp 就單獨跑 `python3 -m pytest tests/test_tx_policy_fence.py -q`。stamp（`~/.local/state/dexmart/fence_stamp.json`，每台機器各一份）。motor driver 用 socketcan 時會檢查這個 stamp，沒有就拒絕啟動。所以每次更新程式碼後，都要在 IPC 上重跑一次測試。

## 4. CAN 接線（DRT2-10）

| 裝置 | 介面 | bitrate | 備註 |
|---|---|---|---|
| HI14 IMU（Node 8） | USB gs_usb，聽得到 IMU 資料的那顆 → **`can_imu`** | 500 kbps | 供電 7–48 V（CAN 版），功耗小於 0.4／0.6 W（R3／R5）；TPDO1–4 是 `0x188`／`0x288`／`0x388`／`0x488`，約 100 Hz |
| 馬達（MIT，ID 1–12） | USB gs_usb，另一顆 → **`can_motor`** | 1 Mbps | 每顆的參數見 `docs/motor_can_params.md` |

- 名稱由 `dexmart-can-setup`（`deploy/ipc/can_setup.sh`）在啟動時依匯流排上的資料決定（2026-10-12 起）：每顆 gs_usb 轉接頭以 IMU 的 bitrate、listen-only 聽一次，聽得到資料的是 `can_imu`，另一顆是 `can_motor`。哪顆轉接頭接哪條線、插哪個 USB 孔都可以，不用登記序號。舊的 `80-dexmart-can.rules`（依序號固定，2026-10-08）已移除，`install.sh` 會刪掉 IPC 上的舊檔；兩顆已知轉接頭的序號是 `004500284348570320383931` 和 `001E00205046570B20333535`。
- 有接 IMU 時 IMU 要先上電。IMU 聽不到、而且全部只有一顆轉接頭時，那顆當馬達匯流排（腳本會印出說明）；其他分不出來的情況服務失敗、所有轉接頭留在 down，`dexmart-can` 每 10 秒重試一次，原因在 `journalctl -u dexmart-can`。（UNVERIFIED：IPC 上尚未實測，僅離線測試。）已經命名正確且 up 的介面，`dexmart-can` 重啟時不會動它；要強制重新偵測：先停 `dexmart-robot`，對兩個介面各下 `ip link set <name> down`，再重啟 `dexmart-can`。只探測一個 bitrate：2026-10-12 在 Orin NX 上連續切換 bitrate 讓兩顆轉接頭韌體當機（`Couldn't set bittimings`），要拔插才恢復，原因 `UNKNOWN`。
- **IPC 實測（2026-10-08，硬體）：** `can_imu` 500 kbps、`can_motor` 1 Mbps，兩個都是 ERROR-ACTIVE；馬達 ID 10、11、12 回覆 FD。
- 接線腳位：`UNKNOWN`，待操作員補充（M12 接頭的 CANH、CANL、V+、GND）。

## 5. ROS 2 介面

- 節點：`dexmart_motor_driver`、`dexmart_hi14_imu_driver`。
- 開機後應該看到的完整 topic 清單（2026-10-08 台架機實測，也是 `ros2 topic list` 的驗收比對依據）：
  `/diagnostics`、`/imu/data`、`/imu/euler`、`/joint_states`、`/motor_commands`、`/motor_status`、`/parameter_events`、`/rosout`。
- `/imu/data` 的頻率由參數 `imu_publish_rate_hz` 設定，預設 50 Hz，在 `ros2_ws/src/dexmart_bringup/config/system.yaml`（DRT2-11）。**IPC 實測 50.0 Hz**；台架機透過網路線收也是 50.0 Hz。台架機單獨跑時是 49.4–49.5 Hz。
- 時間戳（DRT2-12）：`/imu/data` 和 `/joint_states` 都用同一個 ROS 時鐘，在**收到 CAN 幀的當下**蓋章，不是發佈當下。用 `docs/checklists/drt2_12_sync_check.py` 量測，容許誤差 10 ms。**IPC 實測 PASS（2026-10-08 13:09）：** 配對差 p95 9.93 ms，兩邊同一個時鐘。量測時用 FD_ONLY 安全輪詢 ID 10–12，證據在 `docs/evidence/2026-10-08_drt2_12_sync_ipc_fd_only_130921_logs/`。有兩點要注意：
  - `RX_ONLY` 時閒置的馬達可能完全不送回授，沒有 `/joint_states`。量測要在 FD_ONLY 安全輪詢或出力時做。
  - 50 Hz 的 IMU 樣本間隔是 20 ms，配對差的理論最大值剛好是 10 ms，餘裕很小：IMU 一漏樣本，p95 就可能超標。實際結果要看 IPC 上 HI14 的週期抖動（`UNVERIFIED`）。
- 筆電連 IPC：用網路線接在同一個網段，直接跑 DDS，`ROS_DOMAIN_ID` 兩邊要一樣。**SSH 隧道不能轉送 DDS**，因為 DDS 走 UDP。台架機（Lyrical）和 IPC（Humble）互通在 2026-10-07 測過可以收發，會出現 `sequence size exceeds remaining buffer` 警告，但不影響收發。

## 6. 開機自啟（DRT2-13）

檔案在 `deploy/ipc/`：

| 檔案 | 作用 |
|---|---|
| `robot.env` | 安裝到 `/etc/dexmart/robot.env`：介面名稱、bitrate、`MOTOR_TX_POLICY`、`ROS_DOMAIN_ID`、discovery 範圍 |
| `can_setup.sh` | `install.sh` 會把它複製成 root 擁有的 `/usr/local/sbin/dexmart-can-setup`，由 `dexmart-can.service`（root，oneshot）執行：等 gs_usb 轉接頭出現（最多 30 秒），依匯流排上的資料判斷哪顆是 IMU、哪顆是馬達（listen-only，只聽 IMU 的 bitrate），改名後設定 bitrate 並 up。不送任何幀，不動其他網路介面。改了腳本要重跑 `install.sh` |
| `start_robot.sh` | `dexmart-robot.service`（使用者 `aaeon`）：source Humble 和 workspace 後跑 `ros2 launch dexmart_bringup system.launch.py`。啟動前會等一個狀態 `UP` 的介面出現 IPv4 位址（最多 `DEXMART_NET_WAIT_S` 秒，預設 120，0 = 只檢查一次）。`lo`、`docker*`、`br-*`、`veth*`、`virbr*`、`l4tbr*`、`vcan*`、`can*`、`tun*`、`wg*` 不算；`DEXMART_NET_IF` 有設時只等那個介面。逾時仍會啟動，但其他電腦要等 `sudo systemctl restart dexmart-robot` 才看得到節點。2026-10-14 AAEON 開機紀錄：舊版（30 秒）逾時後才出現 Wi-Fi，因為 USB hub 與 Wi-Fi 轉接器在開機後 132 秒才列舉（看起來是開機後才插上）。新版只有 mock/offline 測試，IPC 冷開機未實測 |
| `dexmart-can.service`、`dexmart-robot.service` | systemd unit。`dexmart-robot` 只 `Wants` `dexmart-can`（不 `Requires`、不 `After`）；driver 等 CAN 介面出現，介面不存在時不退出。馬達 driver 結束時 launch 會整個停掉（`on_exit=Shutdown`，exit 0），`Restart=always` 3 秒後重啟；IMU driver 結束時只由 launch 重新拉起（respawn，3 秒後），不影響馬達 driver。`dexmart-can` 失敗時 `Restart=on-failure`，每 10 秒重試；設定錯誤（exit 2）不重啟。等待 CAN 介面的 driver 收到的 Disable 不會送出，介面出現後也不會補送 FD（連線不送任何幀）。（UNVERIFIED：僅離線測試。） |
| `install.sh` | `sudo deploy/ipc/install.sh`：安裝 unit 和 env（不覆蓋已存在的 env）、`loginctl enable-linger`、enable 兩個服務。檔案裡寫的帳號 `aaeon`／uid 1000 會換成執行 `sudo` 的帳號（§8 第二台用） |

- 啟用：`sudo deploy/ipc/install.sh`，編輯 `/etc/dexmart/robot.env`，再 `sudo systemctl start dexmart-can dexmart-robot`。
- 停用：`sudo systemctl disable --now dexmart-robot dexmart-can`。
- 看 log：`journalctl -u dexmart-robot -f`。
- **`MOTOR_TX_POLICY`** 預設是 `RX_ONLY`（只收不送）。改成 `MOTION` 只能由操作員自己手動改（操作員決定，2026-10-08）。`MOTION` 只是允許 driver 送命令，開機後馬達不會自己動，仍要在 GUI 按住 1 秒逐顆 Enable。
- 停止服務時送 SIGINT，driver 的關機流程會送 FD；`RX_ONLY` 時什麼都不送。
- 鎖檔：服務設定 `XDG_RUNTIME_DIR=/run/user/1000`，和 `aaeon` 互動登入時用同一個路徑，手動啟動的 driver 和服務才會互相排斥。這需要先執行 `enable-linger`。
- **狀態：** 腳本在台架機上只驗證了「launch、topic 清單、driver 結束就整個停掉」，而且是用寫死的 `RX_ONLY` 跑的。`start_robot.sh` 本身由操作員在 IPC 上執行驗證（CAN guard 不允許 Claude 執行 policy 來自變數的腳本）。冷開機重複測試：`UNVERIFIED`。

## 7. 已知未完成

- **時鐘：** 2026-10-08 起經 Wi-Fi 用 `systemd-timesyncd` 對時（`0.pool.ntp.org`），已同步，並用 `hwclock -w` 寫進 RTC。RTC 斷電後能不能保住時間是 `UNKNOWN`（10-07 開機時是 1970 年）。沒有網路時開機，時間可能是錯的；兩個 topic 用同一個時鐘，所以 DRT2-12 的對齊不受影響。
- **Wi-Fi 品質（2026-10-08 實測）：**
  - **A6210：** 5 GHz、−69 dBm、連線速率 468／390 Mbps。ping 8.8.8.8 平均 5.8 ms、最大 11 ms；台架機經 Wi-Fi ping IPC 平均 6.8 ms、最大 49 ms，都沒有掉封包。
  - **DDS 經公司 Wi-Fi 可以互通：** IPC 跑 mock launch 時，台架機看到 8 個 topic，`/imu/data` 間隔都在 19–21 ms。SSH 也可以直接連 `aaeon@192.168.11.56`，host key 和網路線那條相同。
  - **還沒驗證：** 長時間穩定度，以及經 Wi-Fi 用 GUI 出力（hold 逾時 0.25 s、driver 命令逾時 0.35 s；預設 `command_timeout_action=hold`，逾時後保持位置，見 `docs/PROJECT_PLAN.md`）。要出力前先長時間量延遲；不確定時用網路線。
  - DHCP 拿到的 IP 可能會變，建議請 IT 做 DHCP 保留。
  - TL-WN823N（2.4 GHz）訊號只有 −94 dBm、延遲最大 318 ms，不適合用。
- **sudo：** `/etc/sudoers.d/aaeon`（免密碼）是安裝時暫時用的，**交付前要刪除**。apt 的 SOCKS 代理已在 2026-10-08 移除（備份在 `~/95socks-proxy.removed-2026-10-08`），apt 改成直接經 Wi-Fi 連線。
- **兩個 USB CAN 轉接頭的名稱：** 2026-10-12 起由 `dexmart-can-setup` 依匯流排資料決定（§4），不再依序號；換轉接頭不用改任何檔案。

## 8. 第二台 IPC：nvidia-desktop（2026-10-08）

操作員要求第二台做到和 AAEON 相同的進度（DRT2-9～14）。以下是 2026-10-08 透過 SSH 在這台實測或執行的結果；原始紀錄在這台的 `~/env_record_2026-10-08.txt`、`~/dpkg_list_2026-10-08.txt`。

| 項目 | 值 |
|---|---|
| 主機名／帳號 | `nvidia-desktop`／`nvidia`（uid 1000） |
| 機型 | `/proc/device-tree/model` = `EX5 - ONX-16GB`（Jetson Orin NX 16GB；家目錄有 `Axiomtek` 資料夾，廠商 `UNVERIFIED`） |
| 系統 | L4T R36.4.4、Ubuntu 22.04.5、kernel 5.15.148-tegra、Python 3.10.12、iproute2 5.15.0 |
| 記憶體／儲存 | 15 GiB；NVMe 467 GB |
| ROS 2 | Humble `ros-humble-ros-base` 0.10.0、`python3-colcon-common-extensions` 0.3.0 |
| pip（`--user`） | `pytest 8.4.2`、`python-can[gs-usb] 4.6.1` |
| 內建 CAN | `can0`（mttcan），不使用 |
| 網路 | 沒有 Wi-Fi 網卡、沒有網際網路。`eth0` 用 nmcli 連線 `bench-link`（link-local，自動連線），2026-10-08 是 `169.254.33.163`；台架機 `ssh nvidia@169.254.33.163` |

和 AAEON 不同的安裝方式：

- **離線裝 ROS：** 這台不能上網。在台架機建一個 arm64 jammy 的 apt 根目錄（sources 和 dpkg status 都從這台複製），`apt-get update` 後 `apt-get -d install --no-install-recommends ros-humble-ros-base python3-colcon-common-extensions` 下載 279 個 deb（36 MB），連同套件索引複製到這台的 `/var/cache/apt/archives/` 和 `/var/lib/apt/lists/`，再 `apt-get --no-download install`。乾跑確認沒有更動 `nvidia-l4t-*`、`linux-*`；連帶升級了 `libsqlite3-0`、`libxml2`、`libxml2-dev`（jammy-updates 安全更新）。`ros2-apt-source 1.3.0` 和 pip wheel 也是台架機下載後複製過去。
- **gs_usb：** 同 §2，原始碼 sha256 相同（`d1ee028f…ac06`），vermagic `5.15.148-tegra`。
- **測試（2026-10-08 18:09，這台實機）：** 建置通過；sourced workspace＋`/usr/bin/python3` 全套 550 passed、7 skipped，fence stamp 已寫入。

還沒做（要轉接頭或操作員）：

- **CAN 轉接頭：** 2026-10-12 插上原本 AAEON IPC 用的那兩顆（硬體：自動判斷角色後 `can_imu` 800 筆／2 秒、`/imu/data` 50 Hz、兩條都 ERROR-ACTIVE，`RX_ONLY`）。這台自己的轉接頭序號仍 `UNKNOWN`，但已不需要登記。
- **DRT2-10～12 實測**（IMU 50 Hz、FD_ONLY 同步量測）：`UNVERIFIED`，要轉接頭。
- **DRT2-13：** `install.sh` 由操作員在這台執行，再做冷開機重複測試：`UNVERIFIED`。
- **NTP：** 沒有網路，沒有對時；2026-10-08 讀到的時間是正確的。RTC 斷電後是否保住：`UNKNOWN`。
- **sudo：** `/etc/sudoers.d/nvidia`（免密碼）是安裝時暫時用的，**交付前要刪除**。
