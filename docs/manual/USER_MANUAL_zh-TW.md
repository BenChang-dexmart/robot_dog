# DEXMART 四足機器人軟體：安裝與操作說明書

版本：2026-10-16

各項設定的位置與交付時的值、IPC 的版本與套件清單、開機自動啟動、IMU 接線，集中寫在 `ENVIRONMENT_zh-TW.md`。

本文給第一次接觸這套軟體的人看。讀完應該能做到：把軟體裝到 IPC 和電腦上、開啟操作介面、讓一個關節轉動、遇到問題知道先看哪裡。

交付前的驗證結果在交付資料夾的 `VERIFICATION_zh-TW.txt`。沒有在實機驗證過的項目，本文不會寫成「可以用」。

---

## 1. 系統怎麼運作

```
電腦（操作介面 GUI）                IPC（裝在機器狗上）
┌──────────────┐   同一個網路    ┌──────────────┐   CAN    ┌──────────┐
│     GUI      │ ◄────────────► │   driver     │ ◄──────► │ 馬達、IMU │
└──────────────┘  ROS 2（DDS）   └──────────────┘          └──────────┘
```

- **driver** 跑在 IPC 上，是唯一接觸 CAN 匯流排的程式。它檢查每一筆命令（限位、速度、力矩），通過才送給馬達。
- **GUI** 跑在電腦上，不接觸 CAN。它經由 ROS 2 讀取狀態、送出命令。
- GUI 和 driver 之間用 ROS 2 的網路通訊（DDS）。兩台機器在同一個網路、`ROS_DOMAIN_ID` 相同，就會自動找到對方，不需要填 IP。
- **SSH 不參與 GUI 和 driver 的通訊。** SSH 只用來登入 IPC 下指令（看 log、改設定、重啟 driver）。

## 2. 交付內容

| 項目 | 內容 | 裝在哪 |
|---|---|---|
| `dexmart-ipc-<版本>.run` | driver、ROS 2 Humble、USB CAN 驅動、開機自動啟動 | IPC |
| `dexmart-linux-<版本>/` | 電腦安裝包 `dexmart-pc-<版本>.run`、`README_zh-TW.txt` | Ubuntu 電腦 |
| `dexmart-windows-<版本>/` | 同一個電腦安裝包，加上 `1_setup.bat`、`2_start_gui.bat`、`3_start_gui_mock.bat`、`README_zh-TW.txt` | Windows 11 電腦 |
| `*.MANIFEST.txt` | 安裝包內全部套件與版本（也可以用 `bash dexmart-*.run --list` 列出）。主要套件見報告《軟體套件清單與系統架構說明》 | 參考用 |
| `*.run.sha256` | 檢查檔案有沒有損壞：`sha256sum -c <檔名>.run.sha256` | 參考用 |
| `VERIFICATION_zh-TW.txt` | 本版安裝包交付前的驗證結果（實機、離線分開列） | 參考用 |
| 本說明書 | 安裝後也在 `~/robot_dog/docs/manual/` | |
| 維修用工具 | 舊版 ROS GUI（`can_control/ros2/gui.py`）、`can_control/mit_panel.py`、`can_control/node6_cli.py`。**一般操作只用新 GUI**；這些只給維修人員排查用，不在本說明書的操作步驟內 | 安裝包內（`~/robot_dog/can_control/`） |
| Dexmart HMI（mit_hmi） | 直接連接馬達驅動器的維修工具：讀寫驅動器參數、修改馬達 ID。用法見交付資料夾最上層的 `README_zh-TW.txt` | 交付資料夾 `2_馬達工具_mit_hmi/`，在 Linux 或 Windows 電腦上執行 |

需不需要網路：

- IPC、Ubuntu 22.04 的電腦：**不需要**，所有套件都在安裝包裡。
- Ubuntu 24.04、26.04 的電腦：**需要**，安裝包會從網路下載對應版本的套件。
- Windows 11：第一次安裝 WSL 和 Ubuntu 22.04 需要網路，之後的安裝不需要。

## 3. 系統需求

### IPC

| 項目 | 需求 |
|---|---|
| 機型 | NVIDIA Jetson。這隻機器狗用 AAEON BOXER-8652AI |
| 系統 | L4T R36.4.4（JetPack 6.2.1）、Ubuntu 22.04、kernel `5.15.148-tegra` |
| 磁碟 | 家目錄至少 4 GB 可用（複製安裝包之前） |
| CAN（馬達） | SOULDE USB2CAN 轉接板 2 顆，序號已寫在 IPC 的 udev 規則裡（見 4.3）。不需要另外的 gs_usb 轉接頭 |
| CAN（IMU） | IPC 板載 CAN 接孔 `can0`，500 kbps（見 4.3） |
| Wi-Fi | USB Wi-Fi 轉接器 NetGear A6210（2.4／5 GHz），見 4.5 |
| USB 集線器 | 兩塊轉接板和 Wi-Fi 轉接器經同一個 Genesys USB 集線器（4 孔）接到 IPC：1、2 孔插轉接板（哪塊插哪孔都可以，系統用序號認板子），4 孔插 Wi-Fi。**3 孔故障，已用絕緣膠帶封住，不要使用** |

kernel 版本不是 `5.15.148-tegra` 時安裝包會停止，不會安裝。

**不要在 IPC 上執行 `sudo apt upgrade`。** 這會覆蓋廠商的 kernel 與開機檔。

### 電腦

| 項目 | 需求 |
|---|---|
| 系統 | Ubuntu 22.04（x86_64）：離線安裝。Ubuntu 24.04、26.04：同一個安裝包，改為線上安裝（需要網路）。Windows 11（22H2 以上）：用 WSL2 裡的 Ubuntu 22.04，見 4.2。Windows 10 和其他系統不支援，安裝程式會停止並說明原因 |
| 磁碟 | 家目錄至少 5 GB 可用（複製安裝包之前） |
| 顯示 | 最小解析度 1280×720；3D 畫面需要 OpenGL |

### 網路

- 電腦和 IPC 接在同一個網段（同一台交換器或同一個 Wi-Fi）。
- 網路要允許多播（multicast）。有些公司網路會擋多播：這時 `ping` 會通，GUI 仍找不到 driver。補救方法是改用一台小型專用路由器，見 [4.5 節](#45-ipc-連上客戶的-wi-fi)。
- 本說明書只寫 Wi-Fi 的連線方式。Wi-Fi 延遲對出力的影響還沒有長時間量過。

## 4. 安裝

### 4.1 IPC

1. 把 `dexmart-ipc-<版本>.run` 複製到 IPC（隨身碟或 `scp`）。
2. 如果 driver 正在執行，先確認**沒有馬達在撐重量**，再停掉它：
   ```bash
   sudo systemctl stop dexmart-robot
   ```
   停止 driver 時馬達會放掉力矩，撐著重量的關節會掉下來。
3. 用一般帳號執行（不要加 `sudo`，安裝包會自己詢問密碼）：
   ```bash
   bash dexmart-ipc-<版本>.run
   ```
4. 安裝包會顯示要新裝幾個系統套件、哪些會被升級，然後詢問。輸入 `y` 繼續。
5. 結束時看到 `RESULT: PASS` 才算成功。報告存在 `~/robot_dog/INSTALL_REPORT.txt`。
6. 檢查 `/etc/dexmart/robot.env`（見 4.3），然後重新開機。

安裝包做的事：安裝 ROS 2 與相依套件、安裝 Python 套件、把軟體放到 `~/robot_dog`、建置、安裝 USB CAN 驅動（`gs_usb`）、設定開機自動啟動、執行自我檢查。它**不會啟動 driver，也不會送任何 CAN 訊號**。

如果 `~/robot_dog` 已經存在：
- 舊的資料夾會改名成 `~/robot_dog.prev-<日期時間>` 保留。
- 舊的 `config/motors.json`（各關節的限位、方向、零點）會**保留沿用**。安裝包內的版本另存為 `config/motors.json.bundle-<版本>`。要出力前請比對兩份。
- 舊的 `/etc/udev/rules.d/81-dexmart-usb2can.rules`（轉接板序號）手動改過的話會**保留沿用**，安裝包的版本另存為同資料夾的 `81-dexmart-usb2can.rules.bundle`。沒改過的（與上次安裝存的 `.bundle` 相同）會換成新版。安裝時印出 `NOTE: existing ... KEPT` 就是保留了舊檔，請比對兩份的序號。
- 舊的 `/etc/dexmart/robot.env` 也會**保留沿用**，安裝不會覆蓋它。所以 `MOTOR_TX_POLICY` 可能不是 `RX_ONLY`。安裝後請用 `grep MOTOR_TX_POLICY /etc/dexmart/robot.env` 看一次。
- 保留的 `config/motors.json` 如果沒有 `bus` 欄位，在多匯流排設定下 driver 會拒絕啟動。檢查方法見 [第 7 節](#7-關節設定檔-configmotorsjson)。

### 4.2 電腦

1. 把 `dexmart-pc-<版本>.run` 複製到電腦。
2. 用一般帳號執行：
   ```bash
   bash dexmart-pc-<版本>.run
   ```
3. 看到 `RESULT: PASS` 才算成功。

安裝程式會讀這台電腦的 Ubuntu 版本，自己決定安裝方式：

| Ubuntu | ROS 2 | 安裝方式 |
|---|---|---|
| 22.04 | Humble | 離線：套件全部來自安裝包，不用網路 |
| 24.04 | Jazzy | 線上：從網路下載 ROS 2 與 Python 套件 |
| 26.04 | Lyrical | 線上：同上（GUI 套件改用系統的 apt 套件） |
| 其他 | 無 | 停止並顯示原因，不會安裝。請改用上面的版本或 Windows 11 |

線上安裝時，如果這台電腦還沒有 ROS 2 的套件來源，安裝程式會先說明並詢問，同意後才加入 `packages.ros.org`（寫入 `/etc/apt/sources.list.d/ros2.list` 和 `/usr/share/keyrings/ros-archive-keyring.gpg`）。電腦上的 ROS 2 版本和 IPC（Humble）不同也可以互通。

#### Windows 11：用 WSL2

沒有 Ubuntu 電腦時，可以在 Windows 11（22H2 以上）的 WSL2 裡安裝同一個安裝包。交付的 `dexmart-windows-<版本>` 資料夾裡有：

| 檔案 | 用途 |
|---|---|
| `1_setup.bat` | 第一次安裝，執行一次 |
| `2_start_gui.bat` | 啟動 GUI，連 IPC 上的 driver |
| `3_start_gui_mock.bat` | 啟動 GUI，模擬機器狗 |
| `dexmart-pc-<版本>.run` | 離線安裝包 |
| `README_zh-TW.txt` | 這一節的內容 |

1. （只有第一次，需要網路）用系統管理員身分開 PowerShell，執行 `wsl --install -d Ubuntu-22.04`，依指示重新開機，設定 Ubuntu 的帳號和密碼。
2. 把整個資料夾複製到電腦上，點兩下 `1_setup.bat`。它會檢查環境、在 `%USERPROFILE%\.wslconfig` 寫入 `networkingMode=mirrored`（原檔先備份）、重啟 WSL、在 Ubuntu 裡執行離線安裝包。過程會先問 Ubuntu 密碼，再問是否繼續（輸入 y）。看到 `RESULT: PASS` 和 `DONE` 才算成功。
3. 點兩下 `3_start_gui_mock.bat` 確認視窗會出現；連 IPC 用 `2_start_gui.bat`。

`networkingMode=mirrored` 讓 Ubuntu 和 Windows 共用區網位址，GUI 才找得到 IPC。工作列圖示是企鵝（WSL 的預設圖示）。

視窗沒出現、只有工作列多一個企鵝時：點企鵝後按 `Win + ↑`；仍沒有就在 PowerShell 執行 `wsl --update` 和 `wsl --shutdown` 後再試。

### 4.3 IPC 上的 CAN 轉接頭和設定檔

**馬達用兩塊 SOULDE USB2CAN 轉接板。** 每一塊是 USB 序列埠裝置（不是 SocketCAN 介面），系統用轉接板的序號認出它，並把它橋接成 Linux 的虛擬 CAN 介面（`vcan`）。driver 只連 `vcan`。

| 轉接板 | 序號（udev 規則） | 腿 | 通道 1 | 通道 2 |
|---|---|---|---|---|
| 0（前腿板） | `394F354B3035` | 前腿：`FR`、`FL` | `vcan01`（FR） | `vcan02`（FL） |
| 1（後腿板） | `397E354C3035` | 後腿：`RL`、`RR` | `vcan11`（RL） | `vcan12`（RR） |

- 規則檔：`/etc/udev/rules.d/81-dexmart-usb2can.rules`（安裝時由 `deploy/ipc/81-dexmart-usb2can.rules` 複製過來）。插上轉接板時，udev 會建立 `/dev/dexmart_usb2can0`（板 0）或 `/dev/dexmart_usb2can1`（板 1），並啟動 `dexmart-usb2can@0` 或 `dexmart-usb2can@1`。
- 每個 `dexmart-usb2can@N` 服務建立兩個 `vcan`（板 N 的通道 1、2），並把 `vcan` 上的命令轉送到轉接板。**轉送是開啟的**：能不能送到馬達，由 driver 的 `MOTOR_TX_POLICY` 決定（見第 6 節）。
- 每條腿的對應要和 `config/motors.json` 裡每個 slot 的 `bus` 欄位相同（`FR`、`FL`、`RL`、`RR`）。
- 檢查：`ls -l /dev/dexmart_usb2can*` 看兩個裝置是否都在；`systemctl status dexmart-usb2can@0` 看板 0 的服務。

**換一塊轉接板**（先確認沒有關節在撐重量）：

1. 停止 driver：`sudo systemctl stop dexmart-robot`。
2. 找出新板的序號。只插新板，然後執行下面的指令，`ATTRS{serial}` 後面引號裡的字串就是序號（兩塊板都插著時，另一塊是 `/dev/ttyACM1`）：
   ```bash
   udevadm info -a -n /dev/ttyACM0 | grep -m1 'ATTRS{serial}'
   ```
3. 編輯 `/etc/udev/rules.d/81-dexmart-usb2can.rules`，把換掉那一行的 `ATTRS{serial}=="…"` 改成新板的序號。`SYMLINK` 那幾個字不要改。
4. 重新載入規則並觸發：
   ```bash
   sudo udevadm control --reload && sudo udevadm trigger --subsystem-match=tty
   ```
5. 已經插著的板，要另外啟動它的服務（只靠 `trigger` 不會啟動）。`N` 是板號 0 或 1：
   ```bash
   sudo systemctl start dexmart-usb2can@N
   ```
6. 確認 `ls -l /dev/dexmart_usb2can*` 有對應的裝置，然後啟動 driver：`sudo systemctl start dexmart-robot`。

**IMU**：HI14 接在 IPC 機身上的 CAN 接孔（板載 `can0`），`IMU_CAN_INTERFACE=can0`，500 kbps。`dexmart-can` 只在 `can0` 沒 up 或鮑率不對時重設成 `IMU_CAN_BITRATE`。IMU 只接收，driver 不從 `can0` 送任何訊框。

**`/etc/dexmart/robot.env`**：driver 的設定。交付的 IPC 已經設定好，不用改。只有在全新的系統上重新安裝時才需要改：安裝包的預設值是 `MOTOR_CAN_INTERFACE=can_motor`、`IMU_CAN_INTERFACE=can_imu`，不符合這台 IPC（見下表）。

| 設定 | 預設 | 說明 |
|---|---|---|
| `MOTOR_CAN_INTERFACES` | 空白（安裝後要填） | 多條匯流排的對應，格式 `FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12`。左邊的名字要和 `config/motors.json` 的 `bus` 相同。交付的 IPC 使用這一行 |
| `MOTOR_CAN_INTERFACE` | `can_motor`（安裝後要改成空白） | 單一匯流排時使用。**使用 `MOTOR_CAN_INTERFACES` 時這一行必須留空**；兩行都有值時 driver 不啟動 |
| `IMU_CAN_INTERFACE` | `can_imu`（交付的 IPC 要改成 `can0`） | IMU 的 CAN 介面。交付的 IPC 是板載 `can0`。**留空時 IMU driver 不啟動**，GUI 的 IMU 頁沒有資料 |
| `MOTOR_TX_POLICY` | `RX_ONLY`（交付的 IPC 設成 `FD_ONLY`） | 見 [第 6 節](#6-三種送訊模式) |
| `MOTOR_PROTOCOL` | `cia402` | 馬達的通訊協定：`cia402`（CiA402 位置模式，經 SDO）或 `mit`（Raw MIT）。選 `mit` 時，驅動器的 `01-11` 要設為 `6`。只接受小寫；寫錯時 driver 不啟動 |
| `ROS_DOMAIN_ID` | `78` | 要和電腦端相同 |
| `DEXMART_DISCOVERY_RANGE` | `SUBNET` | ROS 2 的搜尋範圍。電腦端的啟動程式也是 `SUBNET` |
| `DEXMART_ROOT` | `/home/<帳號>/robot_dog` | 軟體位置 |

交付的 IPC 上這三行是這樣（要改時用 `sudo nano /etc/dexmart/robot.env`）：

```bash
MOTOR_CAN_INTERFACE=
MOTOR_CAN_INTERFACES=FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12
IMU_CAN_INTERFACE=can0
```

改完設定要重啟 driver：`sudo systemctl restart dexmart-robot`。重啟時馬達會放掉力矩，先確認沒有關節在撐重量。

### 4.4 安裝包的選項

| 選項 | 作用 |
|---|---|
| `--list` | 只列出安裝包內的套件清單 |
| `--yes` | 不詢問，直接安裝系統套件 |
| `--dest <資料夾>` | （電腦）改裝到別的位置（預設 `~/robot_dog`）。IPC 固定裝在 `~/robot_dog`，加這個選項會直接停止 |
| `--full-tests` | 結束時跑完整離線測試（15–30 分鐘） |
| `--skip-tests` | 結束時不跑測試。IPC 上仍會跑幾秒的送訊防護測試（`tests/test_tx_policy_fence.py`）；driver 要有這個測試的通過紀錄才肯連實體 CAN |
| `--no-autostart` | （IPC）不設定開機自動啟動 |
| `--online` | （電腦）在 Ubuntu 22.04 上也改用線上安裝 |

### 4.5 IPC 連上客戶的 Wi-Fi

交付的 IPC 只用 Wi-Fi 連網：USB Wi-Fi 轉接器 NetGear A6210（驅動 `mt76x2u`，2.4 GHz 和 5 GHz）。

- 只插**一顆** Wi-Fi 轉接器。
- 開機前就插好。開機後才插，driver 可能已經啟動、看不到網路（見本節最後）。
- IPC 沒有螢幕和鍵盤的設定畫面。第一次設定要先接螢幕和鍵盤到 IPC；或是 IPC 已經在某個網路上，用 SSH 登入。
- 電腦要接到同一台路由器（同一個網段）。

1. 在 IPC 上找出 Wi-Fi 介面的名稱。看 `TYPE` 是 `wifi` 的那一列，記下 `DEVICE` 欄：
   ```bash
   nmcli device status
   ```
2. 連上 Wi-Fi。只有一顆 Wi-Fi 轉接器時，不需要指定介面名稱：
   ```bash
   sudo nmcli device wifi connect "<SSID>" password "<密碼>"
   ```
3. 讀出 IPC 的位址。`<Wi-Fi 介面>` 換成第 1 步看到的名稱，然後記下它的 IPv4 位址：
   ```bash
   ip -br addr show <Wi-Fi 介面>
   ```
   之後電腦上的指令（例如 `scp`、`ssh`）的 `<IPC>` 就填這個位址。

**不要升級 kernel，也不要執行 `sudo apt upgrade`。** Wi-Fi 驅動是另外編譯安裝的模組，kernel 升級後就不能用，Wi-Fi 會斷線。

**開機時 driver 會先等 Wi-Fi 拿到位址（最多 2 分鐘）再啟動。** Wi-Fi 轉接器開機後才插上、超過 2 分鐘才連上，或 IPC 位址改變了，電腦上看不到 ROS 2 的節點。在 IPC 上用 `journalctl -u dexmart-robot -b | grep "network address"` 確認：`network address on wlan0 after N s` 是正常；`no network address after 120 s` 表示 driver 沒等到 Wi-Fi。這時在 IPC 上重啟 driver：

```bash
sudo systemctl restart dexmart-robot
```

重啟時馬達會放掉力矩。先確認沒有關節在撐重量。

**建議用一台小型專用路由器，放在機器狗附近。** 訊號弱時延遲會忽大忽小，超過 0.35 秒時，driver 預設會保持該關節位置、不放力（見第 8 節第 2 點）。很多機構的網路會擋多播。擋掉時 `ping` 仍然會通，但 GUI 找不到 driver（見 [第 9 節](#9-故障排除)）。用專用路由器時，電腦和 IPC 都接在它上面即可。

## 5. 日常操作

### 5.1 開機到看到狀態

1. 機器狗與 IPC 上電。driver 會自動啟動。交付時是 `FD_ONLY`：只送放掉力矩的訊號（FD），馬達不會出力（見第 6 節）。
2. 在電腦上開 GUI。Ubuntu：點桌面或應用程式選單的「Dexmart 操作介面」（英文介面顯示 `Dexmart GUI`；第一次可能要按右鍵選「允許啟動」），或在終端機執行下面這行。Windows：點兩下 `2_start_gui.bat`。
   ```bash
   ~/robot_dog/deploy/pc/dexmart_gui.sh
   ```
   `ROS_DOMAIN_ID` 不是 78 時把它當第一個參數，例如 `dexmart_gui.sh 42`。
3. 視窗要 10–30 秒才出現（載入 3D 模型）。
4. 上方的狀態列會顯示一個綜合的 chip。「系統正常・…」只有在連線、TX 模式（`RX_ONLY` 或 `FD_ONLY`）、急停、IMU 四項都正常時才會出現。IMU 沒資料時看到的是「其餘正常・…」，旁邊會有「IMU 無資料」的 chip。`MOTION` 模式下 TX 項目會顯示為警示，也不會出現「系統正常」。「其餘正常」表示 GUI 已經收到 driver 的狀態，只是有項目不正常，看旁邊的 chip 找原因。

先不接機器狗、只想熟悉介面（Ubuntu 的圖示是「Dexmart 操作介面（模擬）」，Windows 是 `3_start_gui_mock.bat`）：

```bash
~/robot_dog/deploy/pc/dexmart_gui.sh --mock
```

這是 GUI 內建的模擬機器狗，不經過網路，也不碰 CAN。畫面右下角會標示 `MOCK`。

### 5.2 畫面說明

![主畫面](img/01_main_preview.png)

本說明書的截圖都是模擬畫面（`MOCK`）。

| 位置 | 內容 |
|---|---|
| 左側 | 「關節」：主畫面。「IMU」：姿態與慣性量測。「進階」：展開其餘五頁 |
| 上方 | 目前模式、系統狀態、「回零點 Esc」、「軟體急停 F12」 |
| 中間 | 3D 模型。可以直接拖曳關節設定目標角度 |
| 右側 | 選中的關節：實際角度、目標角度、拉桿、出力按鈕 |
| 下方 | 命令回覆：driver 對最近一筆命令的回答 |

換頁時出力中的關節會慢慢回到零點並保持出力（見 5.4），畫面回到預覽。

### 5.3 讓一個關節轉動

前提：driver 是 `MOTION` 模式（[第 6 節](#6-三種送訊模式)），而且該關節已經完成設定（[第 7 節](#7-關節設定檔-configmotorsjson)）。

1. 在右側「選中關節」選一個關節，或直接點 3D 模型上的關節。
2. 按工具列的「即時」。確認對話框要按住 1 秒。畫面出現橘色框，表示進入即時模式，但還沒有出力。

   ![即時模式，尚未出力](img/02_live_not_powered.png)

3. 按住「按住 1 秒：讓 <關節> 出力」。馬達開始出力，並保持在目前的位置（不會跳動）。
4. 拖曳 3D 模型上的關節，或移動拉桿後按「送出目標（限速跟上）」。關節以每秒最多 15° 的速度移動到目標。

   ![出力中](img/03_live_holding.png)

5. 結束：按 **Esc**（全部回零點），或按「這顆回零點」（只有選中的關節）。回零點的做法見 5.4。要放掉力矩：按住 1 秒「按住 1 秒：放掉力矩」。

注意：
- 目標超過限位時，只會走到限位邊界。
- 「按住 1 秒：整腿出力」會同時讓一條腿的多顆馬達出力。每顆都單獨測試過之前不要使用。
- 出力中如果 GUI 與 driver 之間的通訊中斷，driver 預設**不會放掉力矩**，有出力的關節會保持在最後的位置。連線恢復後，GUI 會自動讓它們回零點。要放掉只能按實體急停、關機，或重新連上後按住 1 秒「放掉力矩」（見第 8 節第 2 點）。
- GUI 卡住（超過幾秒沒有回應）時也一樣：保持原位，恢復後自動回零點。
- 某一顆的回授中斷時：全部關節保持原位並顯示提示，那一顆不會被帶回零點；回授回來後，其他關節接著回零點。

### 5.4 停止

| 動作 | 效果 |
|---|---|
| **Esc** 或「回零點」 | 出力中的關節以每秒最多 10° 回到零點（URDF 0 rad），到了之後**保持出力**，等下一個指令。不放掉力矩。畫面回到預覽 |
| 「這顆回零點」 | 只有選中的關節回零點；其他出力中的關節繼續保持 |
| 「按住 1 秒：放掉力矩」 | 每顆出力中的關節送 Disable：driver 送 FD，**放掉力矩，承重的腿會掉** |
| **F12** 或「軟體急停」 | 立刻放掉所有力矩，並鎖住 driver：拒絕所有出力與命令，直到按住「重設急停」1 秒 |
| 關閉視窗、終端機按 Ctrl-C | 出力中的關節先回零點，畫面顯示進度，最多等 30 秒，然後關閉。不送放掉：driver 保持在最後的位置 |

回零點的細節：

- 零點在限位外時，關節停在最接近的限位內，命令回覆顯示「沒到 0，停在限位」。
- 沒有標定的關節（方向、零點、限位未知）不回零點，保持原位並提示。
- 回零點途中送新目標（拖曳 3D 模型、拉桿、送出），回零點就中斷，改去新目標。
- 按 Enable 被拒絕或逾時：只取消還沒出力的那一顆，已經在出力的關節回零點。
- 回零點會讓腿移動。機器狗要掛起來（腳不著地），人和物品離開關節的運動範圍。

![軟體急停](img/04_estop.png)

**軟體急停不是實體急停。** 它依賴電腦、網路、IPC 都正常運作。現場必須另外有能直接切斷馬達電源的實體急停，並且操作者伸手可及。Wi-Fi 也不是急停：無線連線斷掉時 driver 預設**保持出力、不放掉力矩**（見第 8 節第 2 點），所以更需要實體急停。

### 5.5 IMU 頁

![IMU 頁](img/05_imu.png)

顯示姿態（roll／pitch／yaw）、角速度、線加速度的數值與 10 秒曲線。IMU 的安裝方向：x 朝狗的前方、y 朝左、z 朝上。

IMU 接在 IPC 板載 `can0`（見 4.3）；沒資料時照第 9 節「IMU 頁沒有資料」檢查。

### 5.6 進階選單

按左側「進階」展開五個頁面，再按一次收起。

![進階選單展開，診斷頁](img/06_advanced_diag.png)

| 頁面 | 用途 |
|---|---|
| 總表 | 12 個關節的狀態一覽 |
| 診斷 | 匯流排狀態、通訊時間、每顆馬達的回授頻率；「安全輪詢」 |
| 校準 | 用手推動關節，三次擷取（＋端、−端、零位）量出方向、零點、限位，見 `MOTOR_5_6_SETUP_zh-TW.md` 第 5 節 |
| MIT | 直接設定 MIT 模式的五個參數（位置、速度、Kp、Kd、力矩） |
| 日誌 | 這次操作的每一個動作與 driver 的回覆 |

操作日誌同時存在電腦的 `~/dexmart_hmi_logs/`，每天一個檔。

診斷頁的「開始安全輪詢（送 FD）」會讓馬達放掉力矩。按之前確認沒有馬達在撐重量。

### 5.7 不用 GUI：用 ros2 指令控制（MIT 模式）

本節適用 `MOTOR_PROTOCOL=mit`。預設的 CiA402 模式見 5.8 節。

不開 GUI，也可以在電腦的終端機用 `ros2` 指令讀狀態、讓一個關節以 MIT 模式出力。driver 對這些指令做與 GUI 相同的檢查。自己寫 ROS 2 程式時的規則（QoS、單位、呼叫順序）見報告《軟體套件清單與系統架構說明》3.5 節。

前提與 5.3 相同：`MOTOR_TX_POLICY` 是 `MOTION`，該關節已完成設定（第 7 節）。機器狗要掛起來，實體急停在手邊。下面以 `RR_hip` 為例，換關節時把每一行的名字一起換掉。

**1. 設定環境**（每開一個新終端機都要做；Windows 在 WSL 的 Ubuntu 終端機裡做）：

```bash
source /opt/ros/humble/setup.bash               # Ubuntu 24.04 換成 jazzy，26.04 換成 lyrical
source ~/robot_dog/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=78 ROS_LOCALHOST_ONLY=0 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
```

**2. 看狀態。** 第一行看送訊模式與急停；第二行看這個關節。`enabled_in_config`、`mapping_confirmed`、`safety_limits_configured`、`online` 都要是 `true`，`fault_latched` 要是 `false`。`position_rad` 是目前角度（rad）。沒有在運轉的馬達要等第 4 步開了安全輪詢，`online` 才會變成 `true`、`position_rad` 才是實際角度：

```bash
ros2 topic echo --once /motor_status | grep -E '^(tx_policy|estop_latched):'
ros2 topic echo --once /motor_status | grep -A38 'joint_name: RR_hip' | grep -E 'enabled_in_config|mapping_confirmed|safety_limits_configured|online|fault_latched| position_rad'
```

**3. 解除急停**（`estop_latched: true` 時）：

```bash
ros2 service call /motor/e_stop dexmart_msgs/srv/SetEStop "{stop: false}"
```

**4. 取得回授。** 沒有在運轉的馬達不會主動回報，要先開安全輪詢。安全輪詢送 FD，**會放掉力矩**，先確認沒有關節在撐重量：

```bash
ros2 service call /motor/safe_feedback_poll dexmart_msgs/srv/SetSafePoll "{enable: true}"
```

**5. 讓這個關節出力（Enable）。** 回覆 `success=True` 才算成功；`False` 時 `message` 寫原因。目前位置在限位外超過 3° 時會被拒絕：

```bash
ros2 service call /motor/enable dexmart_msgs/srv/SetMotorEnable "{joint_name: RR_hip, enable: true}"
```

**6. 送一筆 MIT 命令。** `mode: 3` 是 MIT（`RAW_MIT`）。欄位與單位：`position`（rad）、`velocity`（rad/s）、`kp`、`kd`、`torque_ff`（N·m）。`position` 填第 2 步讀到的角度加上想移動的量，例如目前是 `0.20`、想轉 3° 就填 `0.25`：

```bash
ros2 service call /motor/set_command dexmart_msgs/srv/SetMotorCommand "{command: {joint_name: RR_hip, mode: 3, position: 0.25, velocity: 0.0, kp: 10.0, kd: 0.5, torque_ff: 0.0}}"
```

- 每一筆的 `position` 和上一筆最多差 0.1745 rad（10°）；Enable 後的第一筆和目前位置比。超過時整筆被拒絕，回覆 `exceeds max_position_step_rad`。要轉更多，分成幾筆逐步送。
- `kp`、`kd`、`torque_ff`、`velocity` 不可以超過 `config/motors.json` 的 `max_kp`、`max_kd`、`max_torque`、`max_velocity`。`position` 超過限位時整筆被拒絕（`position safety limit exceeded`），不像 GUI 會停在限位邊界。
- 第一次用小角度（5° 以內）和小 `kp`，確認方向正確再加大。
- 移動量很小時，`kp` 太低產生的力矩可能推不過減速機的摩擦，關節會停在目標前面。這時在 `max_kp` 以內提高 `kp`（例如 10 改成 20），再送一次同一個目標。

**7. 連續送命令**（例如 20 Hz）。按 Ctrl-C 停止：

```bash
ros2 topic pub -r 20 /motor_commands dexmart_msgs/msg/MotorCommandArray "{commands: [{joint_name: RR_hip, mode: 3, position: 0.25, velocity: 0.0, kp: 10.0, kd: 0.5, torque_ff: 0.0}]}"
```

經 `/motor_commands` 送出而被拒絕的命令不會有回覆。不確定命令會不會被接受時，先用第 6 步的 `/motor/set_command` 送一次看回覆。

**停止送命令之後：** 超過 0.35 秒沒有新命令時，`kp` 大於 0 的關節保持在最後的位置、繼續出力（見第 8 節第 2 點）；`kp` 為 0 時 driver 放掉力矩，關節會掉。

**8. 結束。** 兩者都會送 FD **放掉力矩，承重的腿會掉**：

```bash
ros2 service call /motor/enable dexmart_msgs/srv/SetMotorEnable "{joint_name: RR_hip, enable: false}"   # 只放掉這個關節
ros2 service call /motor/e_stop dexmart_msgs/srv/SetEStop "{stop: true}"                              # 軟體急停：全部放掉並鎖住
```

這組指令已在實機上執行過（單顆馬達，未接連桿）。

### 5.8 CiA402 模式：用 ros2 指令控制

`MOTOR_PROTOCOL` 預設是 `cia402`（4.3 節）。driver 經 SDO 以 CiA402 位置模式（Profile Position）控制馬達，只支援位置命令。

**前提**

- 驅動器參數 `01-11` 是 `5`（用 Dexmart HMI 設定）。
- `config/motors.json` 的關節除了第 7 節的條件，還要有 `direction`、`zero_offset`、`cia402_inc_at_mit_zero`、`cia402_inc_sign`。缺任何一項，Enable 與位置命令會被拒絕，回覆列出缺少的欄位。
- 從舊版升級時，IPC 上原本的 `motors.json` 會被保留，它沒有 `cia402_*` 欄位。先比對，再換成安裝包附的版本：
  ```bash
  cd ~/robot_dog
  diff config/motors.json config/motors.json.bundle-<版本>
  cp config/motors.json.bundle-<版本> config/motors.json
  sudo systemctl restart dexmart-robot
  ```
- `MOTOR_TX_POLICY` 是 `MOTION`（第 6 節）；機器狗掛起來，實體急停在手邊。

**操作**（環境設定與 5.7 第 1 步相同；以 `FL_calf` 為例）

```bash
# 1. 開位置讀取（只讀 6041h／6064h，不會放掉力矩）
ros2 service call /motor/safe_feedback_poll dexmart_msgs/srv/SetSafePoll "{enable: true}"
ros2 topic echo --once /joint_states
# 2. Enable（進入位置模式）
ros2 service call /motor/enable dexmart_msgs/srv/SetMotorEnable "{joint_name: FL_calf, enable: true}"
# 3. 位置命令：mode 1（POSITION），position 單位 rad
ros2 service call /motor/set_command dexmart_msgs/srv/SetMotorCommand "{command: {joint_name: FL_calf, mode: 1, position: -0.011, velocity: 0.0, kp: 0.0, kd: 0.0, torque_ff: 0.0}}"
# 4. 結束：放掉這個關節（Disable Voltage，承重的腿會掉）
ros2 service call /motor/enable dexmart_msgs/srv/SetMotorEnable "{joint_name: FL_calf, enable: false}"
```

- 只接受 `mode: 1`（POSITION）。`velocity`、`kp`、`kd`、`torque_ff` 不使用；`VELOCITY` 與 `RAW_MIT` 會被拒絕。
- 每一筆和上一筆最多差 10°（0.1745 rad）；超過限位時整筆被拒絕，與 5.7 相同。
- 移動速度由驅動器的位置規劃決定：`system.yaml` 的 `cia402_profile_velocity_inc_s`（預設 5000 inc/s，約每秒 10°；加速度 `cia402_profile_accel_inc_s2` 預設 5000 inc/s²；輸出軸一圈 180000 inc）。改了 `system.yaml` 之後要重跑 TX 安全測試（`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_tx_policy_fence.py -q`，在 `~/robot_dog` 執行），否則 driver 會拒絕啟動（`fence stamp is stale`）。
- 到達目標後，關節出力保持在目標位置。`/joint_states` 只有位置，沒有速度與力矩。
- 軟體急停 `ros2 service call /motor/e_stop dexmart_msgs/srv/SetEStop "{stop: true}"`：先送 Quick stop，再送 Disable Voltage，**放掉力矩，承重的腿會掉**。
- 改回 MIT：`/etc/dexmart/robot.env` 加一行 `MOTOR_PROTOCOL=mit`，每顆驅動器的 `01-11` 改回 `6`，重新開機。

## 6. 三種送訊模式

driver 能不能送訊號給馬達，由 IPC 上 `/etc/dexmart/robot.env` 的 `MOTOR_TX_POLICY` 決定。

| 模式 | driver 的行為 | 用途 |
|---|---|---|
| `RX_ONLY` | 只接收，完全不送 | 安裝範本的預設值。觀察匯流排、確認接線 |
| `FD_ONLY` | 只送「退出馬達模式」這一種訊號 | 交付時的設定。取得馬達回授（安全輪詢）。**會放掉力矩** |
| `MOTION` | 可以送出力與運動命令 | 控制關節 |

切換步驟（在 IPC 上，或從電腦用 SSH 登入 IPC）：

```bash
sudo nano /etc/dexmart/robot.env      # 改 MOTOR_TX_POLICY 那一行
sudo systemctl restart dexmart-robot  # 重啟 driver；重啟時馬達會放掉力矩
```

要知道的事：
- 設定存在 IPC 上，重新開機後仍然有效。
- `RX_ONLY` 時，沒有在運轉的馬達不會主動回報，GUI 上可能看不到關節角度。這是正常的。
- `MOTION` 只是允許 driver 送命令。開機後馬達不會自己動，仍然要在 GUI 上按住確認才會出力。
- **設成 `MOTION` 之後，同一個網路上任何 `ROS_DOMAIN_ID` 相同的電腦都能讓馬達出力。** ROS 2 預設沒有身分驗證。不使用時改回 `FD_ONLY` 或 `RX_ONLY`，並使用獨立的網路。

## 7. 關節設定檔 `config/motors.json`

每個關節一個欄位（slot），共 12 個，名稱是 `{腿}_{關節}`，例如 `RR_hip`。

driver 接受一個關節的運動命令前，會檢查下列條件：

- `enabled_in_config` 為 true
- `mapping_confirmed` 為 true（已確認這個欄位對應到哪一顆實體馬達）
- 有 `motor_id`
- 安全限位：`min_position`、`max_position`、`max_velocity`、`max_torque`、`max_kp`、`max_kd` 都有值
- MIT 範圍：`mit_p_max`、`mit_v_max`、`mit_t_max` 都有值（數值必須大於 0，啟動時檢查）
- 馬達有回授、沒有故障鎖存、軟體急停沒有鎖住
- CiA402 模式（預設）另外要有 `direction`、`zero_offset`、`cia402_inc_at_mit_zero`、`cia402_inc_sign`（5.8 節）

缺任何一項，driver 會拒絕命令，GUI 的命令回覆會顯示原因。

**`direction`（方向）和 `zero_offset`（零點）不在這份檢查內。** 兩者都空白時，driver 仍然接受命令，角度是馬達的原始角度，沒有套用方向和零點。GUI 會把這個關節顯示為「未標定」，不計入整腿出力。要讓關節按 3D 模型的方向動作，必須先用校準頁量出這兩個值。

**`bus`（匯流排）**：填這顆馬達所在的匯流排名字，例如 `FR`，名字要和 `MOTOR_CAN_INTERFACES` 裡的左邊相同。

- 多匯流排設定（`MOTOR_CAN_INTERFACES`）時，有 `motor_id` 而 `bus` 是 `null` 的 slot，driver 會拒絕啟動，journal 出現 `has motor_id … but no bus`。
- 單一匯流排設定（`MOTOR_CAN_INTERFACE`）時，`bus` 為 `null` 可以使用，所有關節走同一條匯流排。

馬達的 CAN ID 要和這個檔案裡該關節的 `motor_id` 相同。ID 不同時，把 `motor_id` 改成馬達實際的 ID（全部匯流排的 `motor_id` 不可重複），然後重啟 driver。要改馬達本身的 ID，用 Dexmart HMI（交付資料夾 `2_馬達工具_mit_hmi/`），改完再更新這裡的 `motor_id`。

重要：
- **IPC 上的那一份才是 driver 實際使用的。** 電腦上的那一份只用來顯示。兩份要保持相同。
- 這些數值要在實機上量測，不可以用猜的或從別台機器複製。
- GUI 校準頁寫出的檔案在**電腦**上，不會自動傳到 IPC。校準後要自己把檔案複製到 IPC 並重啟 driver。

## 8. 安全注意事項

1. **實體急停**要在操作者手邊，測試前先確認它有作用。
2. **放掉力矩時關節會掉。** 下列動作都會放掉力矩：按住 1 秒「放掉力矩」、軟體急停（F12）、停止或重啟 driver、安全輪詢。做這些動作前，確認腿是懸空的或有支撐。Esc **不會**放掉力矩：關節回到零點後繼續出力。
   **筆電或 GUI 斷線（通訊中斷）時，driver 預設不放力**：有出力的腿會保持在最後送出的位置，不會自己放掉。連線恢復後 GUI 會自動回零點。要放掉只能按實體急停、關機，或重新連上 GUI 後按住 1 秒「放掉力矩」。
   保持只適用位置控制（關節頁的即時與姿勢模式；進階 MIT 頁 Kp 大於 0 時）。保持期間速度與前饋力矩（τ_ff）為 0，靠前饋力矩撐住的關節會下沉。進階 MIT 頁 Kp 為 0 時，斷線超過 0.35 秒 driver 會放掉力矩，關節會掉。
   要改回「斷線 0.35 秒就放掉」：把 IPC 上 `~/robot_dog/ros2_ws/src/dexmart_bringup/config/system.yaml` 的 `command_timeout_action` 改成 `release`，再重啟 driver。
3. **一次一顆。** 每顆馬達單獨測試過之前，不要讓多顆同時出力。
4. **第一次出力用小角度**（5° 以內），確認方向正確再加大。
5. **人和物品離開關節的運動範圍。**
6. 不使用時把 `MOTOR_TX_POLICY` 改回 `FD_ONLY`（交付時的值）或 `RX_ONLY`，不要留在 `MOTION`。

## 9. 故障排除

| 現象 | 先檢查 |
|---|---|
| GUI 顯示沒有資料、找不到 driver | (1) 兩台是否在同一個網段：互相 `ping`。(2) `ROS_DOMAIN_ID` 是否相同。(3) driver 是否在執行：IPC 上 `systemctl status dexmart-robot`。(4) 網路是否擋多播：`ping` 通但 GUI 仍找不到時，多半是這個。改用小型專用路由器（見 4.5）。(5) driver 啟動時 IPC 還沒有位址（log 有 `no network address after 120 s`，見 4.5）：`sudo systemctl restart dexmart-robot`（會放掉力矩） |
| 看得到 IMU，看不到關節角度 | 沒有在運轉的馬達不會主動回報，這是正常的。`FD_ONLY` 下按「診斷」頁的「開始安全輪詢」（會放掉力矩）；`RX_ONLY` 下看不到 |
| IMU 頁沒有資料 | (1) IMU 線是否插在 IPC 板載 CAN 接孔。(2) `/etc/dexmart/robot.env` 的 `IMU_CAN_INTERFACE` 是否為 `can0`。(3) IPC 上 `ip -details link show can0`：要 UP、`bitrate 500000`。(4) `candump can0` 看得到 `188`、`288`、`388`、`488`。見 4.3 |
| 按出力後被拒絕 | 看下方命令回覆的文字。常見原因：模式不是 `MOTION`、關節設定不完整、軟體急停鎖住中 |
| driver 沒有啟動 | IPC 上 `journalctl -u dexmart-robot -n 50`。常見原因：`MOTOR_CAN_INTERFACE` 和 `MOTOR_CAN_INTERFACES` 同時有值；`config/motors.json` 有錯（見 `MOTOR_5_6_SETUP_zh-TW.md` 第 8 節）。log 出現 `waiting for CAN interface …`：有一塊轉接板沒有被偵測到，用 `ls -l /dev/dexmart_usb2can*` 看缺哪一塊，再檢查 USB 線與序號（見 4.3）。log 出現 `socketcan backend refused`：在 IPC 執行 `cd ~/robot_dog && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_tx_policy_fence.py -q`，通過後 `sudo systemctl restart dexmart-robot` |

![driver 離線時的畫面](img/07_offline.png)

IPC 上常用的指令：

```bash
systemctl status dexmart-robot        # driver 狀態
journalctl -u dexmart-robot -f        # 即時 log
ls -l /dev/dexmart_usb2can*           # 兩塊 USB2CAN 轉接板的裝置
systemctl status dexmart-usb2can@0    # 板 0（前腿）的橋接服務
systemctl status dexmart-usb2can@1    # 板 1（後腿）的橋接服務
ip -details link show vcan01          # 虛擬 CAN 介面狀態（vcan01/02/11/12）
ip -br addr                           # IPC 的位址（Wi-Fi 見 4.5）
sudo systemctl restart dexmart-robot  # 重啟 driver（馬達會放掉力矩）
sudo systemctl disable --now dexmart-robot dexmart-can   # 停用開機自動啟動
```
