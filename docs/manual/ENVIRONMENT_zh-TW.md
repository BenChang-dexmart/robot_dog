# DEXMART 四足機器人軟體：環境設定總表

版本：2026-10-18

本文把「哪個設定在哪裡、交付時的值是什麼、換環境時要改什麼」集中在一處。安裝步驟與操作方式見《安裝與操作說明書》（`USER_MANUAL_zh-TW.md`）；本文只列設定。

系統有三個環境要對得起來：**IPC**（裝在機器狗上，跑 driver）、**電腦**（跑操作介面 GUI）、**網路**（讓兩邊互相找到）。

## 1. IPC（機器狗上）

| 項目 | 交付時的值 | 設定在哪裡 |
|---|---|---|
| 機型／系統 | AAEON BOXER-8652AI，Ubuntu 22.04（arm64），kernel `5.15.148-tegra` | 出廠系統，不要升級 |
| ROS 2 版本 | Humble | 安裝包安裝 |
| 軟體位置 | `/home/aaeon/robot_dog` | `robot.env` 的 `DEXMART_ROOT` |
| driver 設定檔 | `/etc/dexmart/robot.env` | 見下表 |
| 關節設定檔 | `/home/aaeon/robot_dog/config/motors.json` | 見 `USER_MANUAL_zh-TW.md` 第 7 節 |
| 開機自動啟動的服務 | `dexmart-robot`（driver）、`dexmart-usb2can@0`、`dexmart-usb2can@1`（轉接板橋接）、`dexmart-can`（確認 IMU 的 `can0`） | systemd |
| 轉接板規則 | `/etc/udev/rules.d/81-dexmart-usb2can.rules` | 內含兩塊板的序號 |
| Wi-Fi 轉接器 | NetGear A6210（2.4／5 GHz），驅動是另外編譯的模組 | 連線步驟見《安裝與操作說明書》4.5 節；模組見本文第 6 節 |
| USB 集線器 | Genesys Logic USB 3 集線器（同一個實體集線器，`lsusb` 顯示 `05e3:0610` 與 `05e3:0626` 兩個裝置，4 個下游孔）：1、2 孔插兩塊轉接板（不分順序，udev 用序號認），4 孔插 Wi-Fi。系統編號第 3 孔測試時無法辨識裝置，已用絕緣膠帶封住，不要使用（孔號以膠帶標示為準）。曾有一次開機 IPC 完全沒有偵測到集線器（原因不明）；轉接板也可能在開機約 3 分鐘後才出現，用第 5 節的指令確認 | 硬體 |

**`/etc/dexmart/robot.env` 交付時的內容：**

| 設定 | 值 | 意思 |
|---|---|---|
| `MOTOR_CAN_INTERFACES` | `FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12` | 四條腿各走哪個介面。左邊的名字要和 `motors.json` 的 `bus` 相同 |
| `MOTOR_CAN_INTERFACE` | 空白 | 用上面那一行時必須空白；兩行都有值時 driver 不啟動 |
| `IMU_CAN_INTERFACE` | `can0` | IPC 板載 CAN 接孔，HI14 接在這裡。空白時 IMU driver 不啟動 |
| `MOTOR_TX_POLICY` | `MOTION` | driver 可以送出力命令；開機後馬達不會自己動，每個關節要在 GUI 上按住確認（或呼叫 `/motor/enable`）才會出力。**同一個網路上 `ROS_DOMAIN_ID` 相同的任何電腦都能呼叫 `/motor/enable`、`/motor/set_command`、`/motor/e_stop`、`/motor/set_mapping`：讓設定檔中已啟用的關節出力並移動、讓出力中的關節放掉力矩（承重的腿會掉）、解除軟體急停，或修改 IPC 上儲存的關節對應**，請用獨立的網路。只觀察時可以改成 `FD_ONLY`（CiA402 模式只讀取；MIT 模式只送 FD），driver 完全不送用 `RX_ONLY`；這兩個模式下 CiA402 的軟體停止命令送不出去；其他電腦仍能呼叫 `/motor/set_mapping`（修改 IPC 上儲存的關節對應，該關節要重新確認才能啟用）與 `/motor/e_stop`（解除軟體急停）。USB2CAN 橋接服務不看這個設定。見 `USER_MANUAL_zh-TW.md` 第 6 節 |
| `MOTOR_PROTOCOL` | （沒有這一行） | 沒有時是 `cia402`；`mit` 切換為 MIT 模式（`USER_MANUAL_zh-TW.md` 5.9 節） |
| `MOTOR_CAN_BITRATE`、`IMU_CAN_BITRATE` | `1000000`、`500000` | 馬達與 IMU 的鮑率。馬達的 USB2CAN 板固定 1 Mbps，`MOTOR_CAN_BITRATE` 對它沒有作用 |
| `ROS_DOMAIN_ID` | `78` | 要和電腦相同 |
| `DEXMART_DISCOVERY_RANGE` | `SUBNET` | 在同一個網段內互相搜尋 |
| `DEXMART_ROOT` | `/home/aaeon/robot_dog` | 軟體位置 |
| `ROS_SETUP` | `/opt/ros/humble/setup.bash` | ROS 2 的環境檔 |

改完 `robot.env` 要重啟 driver：`sudo systemctl restart dexmart-robot`；改的是 `IMU_CAN_*` 時用 `sudo systemctl restart dexmart-can dexmart-robot`（各種設定怎麼生效見 `USER_MANUAL_zh-TW.md` 4.3 節）。重啟 driver 不保證放掉力矩（CiA402 模式只對它啟用過的驅動器送一次 Disable Voltage，不等回覆、不重送；MIT 模式送 FD；見《安裝與操作說明書》第 8 節第 2 點）：重啟前先把腿支撐好，依《安裝與操作說明書》第 6 節第 0 步放掉力矩並確認，或按實體急停。

**轉接板與腿的對應：**

| 轉接板 | 序號 | 通道 1 | 通道 2 |
|---|---|---|---|
| 0（前腿） | `394F354B3035` | `vcan01`＝`FR`（右前） | `vcan02`＝`FL`（左前） |
| 1（後腿） | `397E354C3035` | `vcan11`＝`RL`（左後） | `vcan12`＝`RR`（右後） |

## 2. 電腦（操作介面）

| 項目 | 值 | 設定在哪裡 |
|---|---|---|
| 支援的系統 | Ubuntu 22.04（離線安裝，ROS 2 Humble）；Ubuntu 24.04（線上安裝，Jazzy）；Ubuntu 26.04（線上安裝，Lyrical）；Windows 11 22H2 以上（WSL2 裡的 Ubuntu 22.04）。Windows 10 不支援 | 安裝包自動判斷 |
| 軟體位置 | `~/robot_dog` | 安裝包的 `--dest` 可改 |
| 啟動 GUI | `~/robot_dog/deploy/pc/dexmart_gui.sh` | 桌面圖示也是執行這個檔 |
| `ROS_DOMAIN_ID` | `78` | 啟動指令的第一個參數，例如 `dexmart_gui.sh 78` |
| 搜尋範圍 | `SUBNET` | 啟動程式內建，不用設 |

電腦上的 ROS 2 版本可以和 IPC 不同：26.04（Lyrical）的電腦連 Humble 的 IPC 在實機上測過（較早的建置）：topic 與 service 正常，GUI 只用這兩種；但從 Lyrical 電腦執行 `ros2 node list`、`ros2 param get` 看不到 IPC 的節點（回覆 `Node not found`），IPC 的 driver log 會出現 `sequence size exceeds remaining buffer`，原因都未確認，topic 與 service 仍正常（《安裝與操作說明書》4.2 節）。24.04（Jazzy）未測試。操作介面不使用 CAN 轉接頭（只有用 Dexmart HMI 時才把轉接板移到電腦，見《安裝與操作說明書》4.7 節）。

## 3. 網路

| 條件 | 說明 |
|---|---|
| 同一個網段 | 電腦和 IPC 接同一台路由器 |
| `ROS_DOMAIN_ID` 相同 | 兩邊都是 `78` |
| 允許多播 | 擋多播的網路上 `ping` 會通，GUI 仍找不到 driver。只能改用專用路由器；不用多播的 DDS 設定本交付沒有提供，也沒有驗證 |
| 不用網路線直接接 | 電腦用網路線直接接 IPC 時，IPC 拿不到 IPv4 位址（沒有 DHCP），driver 只在 IPC 本機啟動，電腦看不到；連線約 3～4 分鐘後還會中斷（原因不明）。經有 DHCP 的路由器用網路線接，未在實機驗證 |

IPC 連 Wi-Fi 的步驟見《安裝與操作說明書》（`USER_MANUAL_zh-TW.md`）4.5 節；登入 IPC（帳號 `aaeon`，密碼另行交付）與找 IPC 位址見同一份文件 4.6 節。

**Wi-Fi 不是急停。** 出力時實體急停要在伸手可及的地方。

## 4. 換環境時要改什麼

| 情況 | 要做的事 |
|---|---|
| IPC 換到另一個 Wi-Fi | 在 IPC 上連新的 Wi-Fi（《安裝與操作說明書》4.5 節），讀出新位址，然後 `sudo systemctl restart dexmart-robot`（先把腿支撐好，見表下說明） |
| IPC 的位址變了（重新取得位址、換網卡） | `sudo systemctl restart dexmart-robot`（先把腿支撐好，見表下說明）。不重啟的話電腦看不到任何資料 |
| 同一個網路上有兩隻機器狗 | 每一隻用不同的 `ROS_DOMAIN_ID`（IPC 改 `robot.env`，電腦改啟動參數），否則兩隻的資料會混在一起 |
| 換一塊轉接板 | 改 udev 規則裡的序號，步驟見 `USER_MANUAL_zh-TW.md` 4.3 節 |
| 換一顆馬達或改接線 | 照 `MOTOR_5_6_SETUP_zh-TW.md` 第 2～6 節做一次：馬達 ID、驅動器 `01-11`、MIT 範圍、`motors.json` 的 `motor_id`／`bus`／CiA402 換算欄位、三點校準、出力測試。舊馬達的零點與限位在重新校準前不能用 |
| 在 IPC 上重新安裝 | 原有的 `robot.env`、`motors.json` 和改過序號的 udev 規則會保留。安裝包帶的新預設另存成 `config/motors.json.bundle-<版本>` |
| 在全新的 IPC 上安裝 | `robot.env` 是預設值（`can_motor`、`can_imu`），要照第 1 節的表改成 `vcan` 那一組。udev 規則已含兩塊轉接板的序號，只有換了轉接板才要改 |
| 換一台電腦 | 在新電腦上執行電腦安裝包即可，不用改 IPC |

表中的重啟 driver 不保證放掉力矩（見《安裝與操作說明書》第 8 節第 2 點）：重啟前先把腿支撐好，依《安裝與操作說明書》第 6 節第 0 步放掉力矩並確認，或按實體急停。電腦看不到 driver 時 GUI 的「放掉力矩」送不到，改按實體急停。

## 5. 快速檢查

在 IPC 上：

```bash
systemctl is-active dexmart-robot dexmart-can dexmart-usb2can@0 dexmart-usb2can@1   # 四個都應該是 active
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

`ping` 通但 GUI 沒有資料時，依序檢查：兩邊的 `ROS_DOMAIN_ID`、兩邊是不是同一個網段、IPC 的位址是不是開機後才變過（重啟 driver；重啟不保證放掉力矩，先支撐好腿，依《安裝與操作說明書》第 6 節第 0 步放掉力矩並確認）、網路有沒有擋多播（換專用路由器）。

## 6. IPC 的版本與已安裝套件

以下在交付的 IPC 上讀到。

| 項目 | 版本 |
|---|---|
| 機型（`/proc/product`） | `BOXER-8652AI-B1_J6.2.1_A00_1.0.0_20260205` |
| 系統 | Ubuntu 22.04.5 LTS（arm64），L4T R36.4.4（JetPack 6.2.1） |
| kernel | `5.15.148-tegra` |
| Python | 3.10.12 |
| ROS 2 | Humble（`ros-humble-ros-base` 0.10.0），DDS 是 Fast DDS（`rmw_fastrtps_cpp`） |

**系統時間：** 沒有網路對時（NTP）時，IPC 開機後的系統時間是錯的；硬體時鐘斷電後能否保住時間是 UNKNOWN。ROS 訊息的時間戳只能用來比較先後與間隔（《安裝與操作說明書》第 11 節）。

**套件清單：** 安裝包內每一個套件的名稱與版本在交付資料夾的 `*.MANIFEST.txt`，主要套件見報告《軟體套件清單與系統架構說明》。

**另外編譯的 kernel 模組**（kernel 升級後會失效）：`mt76x2u`（NetGear A6210 Wi-Fi）、`rtl8xxxu`（備用的 TP-Link TL-WN823N Wi-Fi，開機時由 `/etc/modules-load.d/rtl8xxxu.conf` 載入）、`gs_usb.ko`（`/lib/modules/5.15.148-tegra/updates/`）。`gs_usb.ko` 的原始碼在安裝包裡，安裝時自動編譯；兩個 Wi-Fi 模組不在安裝包裡。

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
| `dexmart-robot.service` | `/etc/systemd/system/` | 開機後以使用者 `aaeon` 執行 `~/robot_dog/deploy/ipc/start_robot.sh`，啟動 driver。結束後 3 秒自動重啟；`robot.env` 設定錯誤（結束碼 2）時不重啟，看 journal 修正後手動重啟 |
| `start_robot.sh` | `~/robot_dog/deploy/ipc/` | 讀 `robot.env`，等 Wi-Fi 或有線網路拿到 IPv4 位址（最多 120 秒），再啟動 ROS 2 的 launch。`docker0`、橋接（`l4tbr0` 等）、CAN、`vcan` 不算。逾時仍會啟動，但其他電腦看不到節點，要重啟 driver。`robot.env` 可設 `DEXMART_NET_WAIT_S`（秒數）與 `DEXMART_NET_IF`（只等這個介面）。log：`network address on wlan0 after N s` 是正常；`no network address after 120 s, starting anyway` 要重啟 |
| `dexmart-usb2can@.service` | `/etc/systemd/system/` | 轉接板橋接。插上轉接板時由 udev 規則啟動 `@0` 或 `@1`，不需要手動啟用。不看 `MOTOR_TX_POLICY`：收到驅動器的 TPDO 時會自己送 NMT Pre-operational（關閉方法見《安裝與操作說明書》第 6 節；重新安裝會蓋回這個檔） |
| `81-dexmart-usb2can.rules` | `/etc/udev/rules.d/` | 依序號認轉接板，建立 `/dev/dexmart_usb2can0`、`/dev/dexmart_usb2can1` |
| `dexmart-can.service` | `/etc/systemd/system/` | 執行 `/usr/local/sbin/dexmart-can-setup`：確認 `IMU_CAN_INTERFACE`（`can0`）up 在 IMU 鮑率。設定的介面不存在時失敗並每 10 秒重試。不影響馬達 |
| `robot.env` | `/etc/dexmart/` | 上面各服務共用的設定 |

這些檔案的來源都在 `~/robot_dog/deploy/ipc/`，由 `sudo ~/robot_dog/deploy/ipc/install.sh` 安裝。

```bash
# 看狀態
systemctl status dexmart-robot
journalctl -u dexmart-robot -f

# 這次開機先停掉（下次開機仍會啟動）。不保證放掉力矩：先支撐好腿，依《安裝與操作說明書》第 6 節第 0 步放掉力矩並確認
sudo systemctl stop dexmart-robot

# 停用開機自動啟動（--now 也會立刻停掉 driver，不保證放掉力矩：先支撐好腿，依《安裝與操作說明書》第 6 節第 0 步放掉力矩並確認）
sudo systemctl disable --now dexmart-robot dexmart-can

# 重新啟用
sudo systemctl enable --now dexmart-can dexmart-robot
```

停用後轉接板的橋接仍會在插上時啟動。要連橋接一起停：`sudo systemctl stop 'dexmart-usb2can@*'`，並移除 `/etc/udev/rules.d/81-dexmart-usb2can.rules`。

## 8. IMU 接線

| 項目 | 內容 |
|---|---|
| IMU | HI14，CANopen 節點 8，只接收它送出的資料，driver 不對 IMU 送任何訊號 |
| 鮑率 | 500 kbps。馬達的 SOULDE 轉接板固定 1 Mbps，所以 IMU 不能接在那兩塊板上 |
| 接孔 | IPC 機身上的 CAN 接孔（板載 `can0`，mttcan），用公母頭轉接 |
| 介面設定 | IPC 開機時由原廠設定把 `can0` 設成 500 kbps。`dexmart-can` 只在 `can0` 沒 up、鮑率不是 `IMU_CAN_BITRATE` 或處於 listen-only 時重設 |
| 供電 | 7–48 V |

設定：`/etc/dexmart/robot.env` 設 `IMU_CAN_INTERFACE=can0`，再 `sudo systemctl restart dexmart-can dexmart-robot`（重啟不保證放掉力矩：先支撐好腿，依《安裝與操作說明書》第 6 節第 0 步放掉力矩並確認，見《安裝與操作說明書》第 8 節第 2 點）。

檢查：`ip -details link show can0` 是 UP、`bitrate 500000`；`candump can0` 看得到 `188`、`288`、`388`、`488`；GUI 的 IMU 頁有資料，`/imu/data` 50 Hz。

軸向：IMU driver 不旋轉座標軸，`/imu/data` 就是 HI14 模組本身的軸向（只做單位換算）。規劃的安裝方式是讓 `/imu/data` 的 x 朝機器狗前方、y 朝左、z 朝上（REP-103）；IMU 在狗上的實際安裝方向沒有量測（UNKNOWN），GUI 因此標示「軸向暫定」。使用前請先確認，方法見《安裝與操作說明書》5.5 節。

## 9. 從頭重建一台 IPC

1. 系統：AAEON 出廠的 JetPack 6.2.1（Ubuntu 22.04，kernel `5.15.148-tegra`）。不要 `apt upgrade`。
2. 用要執行 driver 的帳號（交付的 IPC 是 `aaeon`）登入，把 `dexmart-ipc-<版本>.run` 複製到 IPC，執行 `bash dexmart-ipc-<版本>.run`。它會安裝第 6 節的套件、建置軟體、安裝第 7 節的服務。不需要網路。系統沒有 kernel headers 時，安裝會停在 gs_usb 步驟（`kernel headers are missing`），要先安裝 `nvidia-l4t-kernel-headers`（需要 NVIDIA 的 apt 來源）。
3. 照第 1 節改 `/etc/dexmart/robot.env`（範本的預設值不符合這台 IPC；交付的 IPC 用板載 `can0` 與四條 `vcan`）。
4. 轉接板不是原本那兩塊時，改 udev 規則裡的序號（`USER_MANUAL_zh-TW.md` 4.3 節）。
5. 網路：安裝包不含 Wi-Fi 驅動。重灌後要用 Wi-Fi，得自行為 kernel `5.15.148-tegra` 編譯 `mt76x2u`（NetGear A6210），或改用系統內建支援的網卡，或用網路線把 IPC 機身的網路孔接到有 DHCP 的路由器（driver 等到任一網路介面取得 IPv4 位址就啟動；以網路線連 GUI 未在實機驗證）。不要用網路線直接接電腦（第 3 節）。
6. 重開機，用第 5 節的指令檢查。
