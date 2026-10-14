# DEXMART 四足機器人軟體：環境設定總表

版本：2026-10-13

本文把「哪個設定在哪裡、交付時的值是什麼、換環境時要改什麼」集中在一處。安裝步驟與操作方式見 `USER_MANUAL_zh-TW.md`；本文只列設定。

系統有三個環境要對得起來：**IPC**（裝在機器狗上，跑 driver）、**電腦**（跑操作介面 GUI）、**網路**（讓兩邊互相找到）。

## 1. IPC（機器狗上）

| 項目 | 交付時的值 | 設定在哪裡 |
|---|---|---|
| 機型／系統 | AAEON BOXER-8652AI，Ubuntu 22.04（arm64），kernel `5.15.148-tegra` | 出廠系統，不要升級 |
| ROS 2 版本 | Humble | 安裝包安裝 |
| 軟體位置 | `/home/aaeon/robot_dog` | `robot.env` 的 `DEXMART_ROOT` |
| driver 設定檔 | `/etc/dexmart/robot.env` | 見下表 |
| 關節設定檔 | `/home/aaeon/robot_dog/config/motors.json` | 見 `USER_MANUAL_zh-TW.md` 第 7 節 |
| 開機自動啟動的服務 | `dexmart-robot`（driver）、`dexmart-usb2can@0`、`dexmart-usb2can@1`（轉接板橋接）、`dexmart-can`（gs_usb 轉接頭用） | systemd |
| 轉接板規則 | `/etc/udev/rules.d/81-dexmart-usb2can.rules` | 內含兩塊板的序號 |
| Wi-Fi 轉接器 | TP-Link TL-WN823N（只支援 2.4 GHz），驅動是另外編譯的模組 | 見第 3 節 |

**`/etc/dexmart/robot.env` 交付時的內容：**

| 設定 | 值 | 意思 |
|---|---|---|
| `MOTOR_CAN_INTERFACES` | `FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12` | 四條腿各走哪個介面。左邊的名字要和 `motors.json` 的 `bus` 相同 |
| `MOTOR_CAN_INTERFACE` | 空白 | 用上面那一行時必須空白；兩行都有值時 driver 不啟動 |
| `IMU_CAN_INTERFACE` | 空白 | 空白時 IMU driver 不啟動。IMU 尚未設定 |
| `MOTOR_TX_POLICY` | `RX_ONLY` | 只接收。要讓馬達出力時由操作員改成 `MOTION`，見 `USER_MANUAL_zh-TW.md` 第 6 節 |
| `ROS_DOMAIN_ID` | `78` | 要和電腦相同 |
| `DEXMART_DISCOVERY_RANGE` | `SUBNET` | 在同一個網段內互相搜尋 |
| `DEXMART_ROOT` | `/home/aaeon/robot_dog` | 軟體位置 |
| `ROS_SETUP` | `/opt/ros/humble/setup.bash` | ROS 2 的環境檔 |

改完 `robot.env` 要重啟 driver：`sudo systemctl restart dexmart-robot`。重啟時馬達會放掉力矩，先確認沒有關節在撐重量。

**轉接板與腿的對應：**

| 轉接板 | 序號 | 通道 1 | 通道 2 |
|---|---|---|---|
| 0（前腿） | `394F354B3035` | `vcan01`＝`FR`（右前） | `vcan02`＝`FL`（左前） |
| 1（後腿） | `397E354C3035` | `vcan11`＝`RL`（左後） | `vcan12`＝`RR`（右後） |

## 2. 電腦（操作介面）

| 項目 | 值 | 設定在哪裡 |
|---|---|---|
| 支援的系統 | Ubuntu 22.04（離線安裝，ROS 2 Humble）；Ubuntu 24.04（線上安裝，Jazzy）；Ubuntu 26.04（線上安裝，Lyrical）；Windows 11（WSL2 裡的 Ubuntu 22.04） | 安裝包自動判斷 |
| 軟體位置 | `~/robot_dog` | 安裝包的 `--dest` 可改 |
| 啟動 GUI | `~/robot_dog/deploy/pc/dexmart_gui.sh` | 桌面圖示也是執行這個檔 |
| `ROS_DOMAIN_ID` | `78` | 啟動指令的第一個參數，例如 `dexmart_gui.sh 78` |
| 搜尋範圍 | `SUBNET` | 啟動程式內建，不用設 |

電腦上的 ROS 2 版本可以和 IPC 不同（Humble、Jazzy、Lyrical 之間互通測過，見 `USER_MANUAL_zh-TW.md` 第 10 節）。電腦不接任何 CAN 轉接頭。

## 3. 網路

| 條件 | 說明 |
|---|---|
| 同一個網段 | 電腦和 IPC 接同一台路由器 |
| 同一個頻段 | IPC 的 Wi-Fi 只有 2.4 GHz。電腦也連 2.4 GHz，或路由器要在兩個頻段之間轉送多播。在 Dexmart 的辦公室網路上，電腦用 5 GHz、IPC 用 2.4 GHz 時，`ping` 會通，但 GUI 找不到 driver |
| 允許多播 | 機構網路常擋多播。建議用一台小型專用路由器，放在機器狗附近 |
| `ROS_DOMAIN_ID` 相同 | 兩邊都是 `78` |

IPC 連 Wi-Fi 的步驟見 `USER_MANUAL_zh-TW.md` 4.5 節。

**Wi-Fi 不是急停。** 出力時實體急停要在伸手可及的地方。

## 4. 換環境時要改什麼

| 情況 | 要做的事 |
|---|---|
| IPC 換到另一個 Wi-Fi | 在 IPC 上連新的 Wi-Fi（4.5 節），讀出新位址，然後 `sudo systemctl restart dexmart-robot` |
| IPC 的位址變了（重新取得位址、換網卡） | `sudo systemctl restart dexmart-robot`。不重啟的話電腦看不到任何資料 |
| 同一個網路上有兩隻機器狗 | 每一隻用不同的 `ROS_DOMAIN_ID`（IPC 改 `robot.env`，電腦改啟動參數），否則兩隻的資料會混在一起 |
| 換一塊轉接板 | 改 udev 規則裡的序號，步驟見 `USER_MANUAL_zh-TW.md` 4.3 節 |
| 換一顆馬達或改接線 | 改 `motors.json`（`motor_id`、`bus`），新馬達要重新手掃校準，見 `MOTOR_5_6_SETUP_zh-TW.md`。手掃前先把這個關節從 `config/stand_zero.json` 刪掉（那是舊馬達的站姿讀數） |
| 在 IPC 上重新安裝 | 原有的 `robot.env`、`motors.json` 和改過序號的 udev 規則會保留。安裝包帶的新預設另存成 `config/motors.json.bundle-<版本>` |
| 在全新的 IPC 上安裝 | `robot.env` 是預設值（`can_motor`、`can_imu`），要照第 1 節的表改成 `vcan` 那一組，並改 udev 規則裡的序號 |
| 換一台電腦 | 在新電腦上執行電腦安裝包即可，不用改 IPC |

## 5. 快速檢查

在 IPC 上：

```bash
systemctl is-active dexmart-robot dexmart-usb2can@0 dexmart-usb2can@1   # 三個都應該是 active
ls -l /dev/dexmart_usb2can*                                             # 兩塊轉接板都在
grep -E '^(MOTOR|IMU|ROS)_' /etc/dexmart/robot.env                      # 對照第 1 節的表
ip -br addr                                                             # IPC 現在的位址
journalctl -u dexmart-robot -n 30 --no-pager                            # driver 最近的訊息
```

在電腦上：

```bash
ping -c 3 <IPC 位址>                          # 網路通不通
~/robot_dog/deploy/pc/dexmart_gui.sh          # 開 GUI；上方狀態列顯示連線狀態
```

`ping` 通但 GUI 沒有資料時，依序檢查：兩邊的 `ROS_DOMAIN_ID`、兩邊是不是同一個頻段、IPC 的位址是不是開機後才變過（重啟 driver）、網路有沒有擋多播（換專用路由器）。

## 6. IPC 的版本與已安裝套件

以下在交付的 IPC 上讀到（2026-10-13）。

| 項目 | 版本 |
|---|---|
| 機型（`/proc/product`） | `BOXER-8652AI-B1_J6.2.1_A00_1.0.0_20260205` |
| 系統 | Ubuntu 22.04.5 LTS（arm64），L4T R36.4.4（JetPack 6.2.1） |
| kernel | `5.15.148-tegra` |
| Python | 3.10.12 |
| ROS 2 | Humble（`ros-humble-ros-base` 0.10.0），DDS 是 Fast DDS（`rmw_fastrtps_cpp`） |

**安裝包裝上去的系統套件（apt）：** `ros-humble-ros-base`、`python3-colcon-common-extensions`、`python3-pip`、`build-essential`、`cmake`、`can-utils`，以及它們的相依套件。這台 IPC 上 `ros-humble-*` 共 191 個。

**Python 套件（pip，裝在使用者目錄）：**

| 套件 | 版本 |
|---|---|
| `python-can` | 4.6.1 |
| `pytest` | 8.4.2 |
| `exceptiongroup` | 1.3.1 |
| `tomli` | 2.4.1 |
| `packaging` | 26.3 |
| `pluggy` | 1.6.0 |
| `typing_extensions` | 4.16.0 |

**另外編譯的 kernel 模組**（在 `/lib/modules/5.15.148-tegra/updates/`，kernel 升級後會失效）：`rtl8xxxu.ko`（TP-Link Wi-Fi）、`mt76/`（NetGear Wi-Fi）、`gs_usb.ko`（gs_usb 轉接頭）。`gs_usb.ko` 的原始碼在安裝包裡，安裝時自動編譯；兩個 Wi-Fi 模組不在安裝包裡。

**完整清單怎麼查：**

```bash
bash dexmart-ipc-<版本>.run --list        # 安裝包內每一個 deb 與 wheel 的名稱和版本
cat ~/robot_dog/INSTALL_REPORT.txt        # 安裝當下的紀錄
dpkg -l | grep '^ii  ros-humble-'         # IPC 上現有的 ROS 2 套件
python3 -m pip list --user                # IPC 上現有的 pip 套件
```

## 7. 開機自動啟動

| 檔案 | 位置 | 作用 |
|---|---|---|
| `dexmart-robot.service` | `/etc/systemd/system/` | 開機後以使用者 `aaeon` 執行 `~/robot_dog/deploy/ipc/start_robot.sh`，啟動 driver。結束後 3 秒自動重啟 |
| `start_robot.sh` | `~/robot_dog/deploy/ipc/` | 讀 `robot.env`，等網路位址出現（最多 30 秒），再啟動 ROS 2 的 launch |
| `dexmart-usb2can@.service` | `/etc/systemd/system/` | 轉接板橋接。插上轉接板時由 udev 規則啟動 `@0` 或 `@1`，不需要手動啟用 |
| `81-dexmart-usb2can.rules` | `/etc/udev/rules.d/` | 依序號認轉接板，建立 `/dev/dexmart_usb2can0`、`/dev/dexmart_usb2can1` |
| `dexmart-can.service` | `/etc/systemd/system/` | 執行 `/usr/local/sbin/dexmart-can-setup`，設定 gs_usb 轉接頭（IMU 用）。`robot.env` 的 `MOTOR_CAN_INTERFACE`、`IMU_CAN_INTERFACE` 都空白時它直接結束；有設定而沒插 gs_usb 轉接頭時才會失敗並反覆重試。兩種情況都不影響馬達 |
| `robot.env` | `/etc/dexmart/` | 上面各服務共用的設定 |

這些檔案的來源都在 `~/robot_dog/deploy/ipc/`，由 `sudo ~/robot_dog/deploy/ipc/install.sh` 安裝。

```bash
# 看狀態
systemctl status dexmart-robot
journalctl -u dexmart-robot -f

# 這次開機先停掉（下次開機仍會啟動）。會放掉力矩，先確認沒有關節在撐重量
sudo systemctl stop dexmart-robot

# 停用開機自動啟動
sudo systemctl disable --now dexmart-robot dexmart-can

# 重新啟用
sudo systemctl enable --now dexmart-can dexmart-robot
```

停用後轉接板的橋接仍會在插上時啟動。要連橋接一起停：`sudo systemctl stop 'dexmart-usb2can@*'`，並移除 `/etc/udev/rules.d/81-dexmart-usb2can.rules`。

## 8. IMU 接線

**交付的 IPC 上 IMU 沒有設定，以下是軟體支援的接法，在這台 IPC 現在的配置上沒有驗證過。**

| 項目 | 內容 |
|---|---|
| IMU | HI14，CANopen 節點 8，只接收它送出的資料，driver 不對 IMU 送任何訊號 |
| 鮑率 | 500 kbps。馬達的 SOULDE 轉接板固定 1 Mbps，所以 IMU 不能接在那兩塊板上 |
| 轉接頭 | 另外一顆 gs_usb 型的 USB-CAN 轉接頭，插在 IPC 的 USB 孔 |
| 供電 | 7–48 V |
| 上電順序 | IMU 先上電，再開 IPC 或重啟 `dexmart-can`。`dexmart-can` 靠「聽得到 IMU 資料」認出這顆轉接頭，並把介面命名為 `can_imu` |

接好之後：

1. 在 `/etc/dexmart/robot.env` 設 `IMU_CAN_INTERFACE=can_imu`。
2. `sudo systemctl restart dexmart-can dexmart-robot`（會放掉力矩）。
3. `ip -br link show can_imu` 應該是 UP；GUI 的 IMU 頁應該有資料，頻率 50 Hz。

2026-10-08 在這台 IPC 上用兩顆 gs_usb 轉接頭（一顆馬達、一顆 IMU）實際跑過，`/imu/data` 是 50 Hz。改成 SOULDE 轉接板接馬達之後，「SOULDE 接馬達＋gs_usb 接 IMU」這個組合只做過離線測試。IMU 的安裝方向沒有驗證，GUI 標示「軸向暫定」。

## 9. 從頭重建一台 IPC

1. 系統：AAEON 出廠的 JetPack 6.2.1（Ubuntu 22.04，kernel `5.15.148-tegra`）。不要 `apt upgrade`。
2. 把 `dexmart-ipc-<版本>.run` 複製到 IPC，執行 `bash dexmart-ipc-<版本>.run`。它會安裝第 6 節的套件、建置軟體、安裝第 7 節的服務。不需要網路。
3. 照第 1 節改 `/etc/dexmart/robot.env`（預設值是給 gs_usb 轉接頭用的）。
4. 轉接板不是原本那兩塊時，改 udev 規則裡的序號（`USER_MANUAL_zh-TW.md` 4.3 節）。
5. Wi-Fi：安裝包不含 Wi-Fi 驅動。重灌後要用 Wi-Fi，得重新編譯 `rtl8xxxu`，或改用系統內建支援的網卡或網路線。
6. 重開機，用第 5 節的指令檢查。
