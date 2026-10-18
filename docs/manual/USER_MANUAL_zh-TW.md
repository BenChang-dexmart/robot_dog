# DEXMART 四足機器人軟體：安裝與操作說明書

版本：2026-10-18

各項設定的位置與交付時的值、IPC 的版本與套件清單、開機自動啟動、IMU 接線，集中寫在 `ENVIRONMENT_zh-TW.md`。

本文給第一次接觸這套軟體的人看。讀完應該能做到：把軟體裝到 IPC 和電腦上、開啟操作介面、讓一個關節轉動、遇到問題知道先看哪裡。

交付前的驗證結果在交付資料夾的 `VERIFICATION_zh-TW.txt`。沒有在實機驗證過的步驟，本文會標示「未在實機驗證」，並集中列在 [第 11 節](#11-已知限制與未驗證項目)。

> **交付狀態，請先讀：** 交付的 IPC 開機後自動啟動 driver，送訊模式是 `MOTION`（可以送出力命令）。開機後馬達不會自己動，但**同一個網路上任何 `ROS_DOMAIN_ID` 相同的電腦，都能呼叫 `/motor/enable`、`/motor/set_command`、`/motor/e_stop`、`/motor/set_mapping`：讓設定檔中已啟用的關節出力並移動、讓出力中的關節放掉力矩（承重的腿會掉）、解除軟體急停，或修改 IPC 上儲存的關節對應**（ROS 2 沒有身分驗證）。請使用獨立的網路（例如專用路由器），出力時實體急停放在操作者手邊。送訊模式的說明與切換見第 6 節。

---

## 1. 系統怎麼運作

```
電腦（操作介面 GUI）                IPC（裝在機器狗上）
┌──────────────┐   同一個網路    ┌──────────────┐   CAN    ┌──────────┐
│     GUI      │ ◄────────────► │   driver     │ ◄──────► │ 馬達、IMU │
└──────────────┘  ROS 2（DDS）   └──────────────┘          └──────────┘
```

- **driver** 跑在 IPC 上，是唯一送出馬達命令的程式（IPC 上的 USB2CAN 橋接服務把 CAN 幀轉送到轉接板，另外會自己送 NMT Pre-operational，見第 6 節）。它檢查每一筆命令（限位、速度、力矩），通過才送給馬達。
- **GUI** 跑在電腦上，不接觸 CAN。它經由 ROS 2 讀取狀態、送出命令。
- GUI 和 driver 之間用 ROS 2 的網路通訊（DDS）。兩台機器在同一個網路、`ROS_DOMAIN_ID` 相同，就會自動找到對方，不需要填 IP。
- **SSH 不參與 GUI 和 driver 的通訊。** SSH 只用來登入 IPC 下指令（看 log、改設定、重啟 driver）。

## 2. 交付內容

| 項目 | 內容 | 裝在哪 |
|---|---|---|
| `dexmart-ipc-<版本>.run` | driver、ROS 2 Humble、`gs_usb` 驅動（供 gs_usb 型 USB CAN 轉接頭使用；本機的馬達轉接板不需要它）、開機自動啟動 | IPC |
| `dexmart-linux-<版本>/` | 電腦安裝包 `dexmart-pc-<版本>.run`、`README_zh-TW.txt` | Ubuntu 電腦 |
| `dexmart-windows-<版本>/` | 同一個電腦安裝包，加上 `1_setup.bat`、`setup_windows.ps1`（`1_setup.bat` 實際執行的內容）、`2_start_gui.bat`、`3_start_gui_mock.bat`、`README_zh-TW.txt` | Windows 11 電腦 |
| `*.MANIFEST.txt` | 安裝包內全部套件與版本（也可以用 `bash dexmart-*.run --list` 列出）。主要套件見報告《軟體套件清單與系統架構說明》 | 參考用 |
| `*.run.sha256` | 檢查檔案有沒有損壞：`sha256sum -c <檔名>.run.sha256` | 參考用 |
| `VERIFICATION_zh-TW.txt` | 本版安裝包交付前的驗證結果（實機、離線分開列） | 參考用 |
| 本說明書 | 交付資料夾 `1_四足控制軟體/manual/`。用本交付資料夾的安裝包安裝後，`~/robot_dog/docs/manual/` 內的版本與它相同 | 參考用 |
| 維修用工具 | 舊版 ROS GUI（`can_control/ros2/gui.py`）、`can_control/mit_panel.py`、`can_control/node6_cli.py`。**一般操作只用新 GUI**；這些只給維修人員排查用，不在本說明書的操作步驟內。與送訊模式的關係見第 6 節最後 | 安裝包內（`~/robot_dog/can_control/`） |
| Dexmart HMI（mit_hmi） | 直接連接馬達驅動器的維修工具：讀寫驅動器參數、修改馬達 ID、清除驅動器故障。用法見 4.7 節與 `2_馬達工具_mit_hmi/README.md` | 交付資料夾 `2_馬達工具_mit_hmi/`，在 Linux 或 Windows 電腦上執行 |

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
| USB 集線器 | 兩塊轉接板和 Wi-Fi 轉接器經同一個 Genesys USB 集線器（4 孔）接到 IPC：1、2 孔插轉接板（哪塊插哪孔都可以，系統用序號認板子），4 孔插 Wi-Fi。**3 孔（系統編號）測試時無法辨識裝置，已用絕緣膠帶封住，不要使用**。孔號以膠帶標示為準 |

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
- 網路要允許多播（multicast）。有些公司網路會擋多播：這時 `ping` 會通，GUI 仍找不到 driver。補救方法是改用一台小型專用路由器，見 [4.5 節](#45-ipc-連上客戶的-wi-fi)。不用多播的設定方式（例如 DDS 的固定對象清單或 discovery server）本交付沒有提供，也沒有驗證。
- 本說明書只寫 Wi-Fi 的連線方式。Wi-Fi 延遲對出力的影響還沒有長時間量過。
- **不要用網路線把電腦直接接到 IPC。** 直接接時 IPC 拿不到 IPv4 位址（沒有 DHCP），driver 只在 IPC 本機啟動，電腦看不到它；而且交付前實測連線約 3～4 分鐘後會中斷（重插網路線才恢復，原因不明）。IPC 機身的網路孔接到有 DHCP 的路由器時，IPC 會送出 DHCP 請求，但取得位址與以網路線連 GUI 都未在實機驗證。

## 4. 安裝

### 4.1 IPC

1. 把 `dexmart-ipc-<版本>.run` 複製到 IPC（隨身碟或 `scp`）。
2. 如果 driver 正在執行，先把腿支撐好（**沒有馬達在撐重量**），依第 6 節第 0 步放掉力矩並確認（無法確認時按實體急停），再停掉它：
   ```bash
   sudo systemctl stop dexmart-robot
   ```
   停止 driver 不保證放掉力矩：CiA402 模式只對它啟用過的驅動器送一次 Disable Voltage，不等回覆、不重送；MIT 模式送 FD（第 8 節第 2 點）。不要用停止 driver 代替「放掉力矩」。
3. 用一般帳號執行（不要加 `sudo`，安裝包會自己詢問密碼）：
   ```bash
   bash dexmart-ipc-<版本>.run
   ```
4. 安裝包會顯示要新裝幾個系統套件、哪些會被升級，然後詢問。輸入 `y` 繼續。
5. 結束時看到 `RESULT: PASS` 才算成功。報告存在 `~/robot_dog/INSTALL_REPORT.txt`。
6. 檢查 `/etc/dexmart/robot.env`（見 4.3），然後重新開機。

安裝包做的事：安裝 ROS 2 與相依套件、安裝 Python 套件、把軟體放到 `~/robot_dog`、建置、安裝 `gs_usb` 驅動、設定開機自動啟動、執行自我檢查。它**不會啟動 driver**，安裝程式本身也不送 CAN 訊號。但它會啟動已插上的 USB2CAN 轉接板的橋接服務；橋接服務收到驅動器的 TPDO 時會自己送 NMT Pre-operational（第 6 節）。

如果 `~/robot_dog` 已經存在：
- 舊的資料夾會改名成 `~/robot_dog.prev-<日期時間>` 保留。
- 舊的 `config/motors.json`（各關節的限位、方向、零點）會**保留沿用**。安裝包內的版本另存為 `config/motors.json.bundle-<版本>`。要出力前請比對兩份。
- 舊的 `/etc/udev/rules.d/81-dexmart-usb2can.rules`（轉接板序號）手動改過的話會**保留沿用**，安裝包的版本另存為同資料夾的 `81-dexmart-usb2can.rules.bundle`。沒改過的（與上次安裝存的 `.bundle` 相同）會換成新版。安裝時印出 `NOTE: existing ... KEPT` 就是保留了舊檔，請比對兩份的序號。
- 舊的 `/etc/dexmart/robot.env` 也會**保留沿用**，安裝不會覆蓋它。所以 `MOTOR_TX_POLICY` 可能不是 `RX_ONLY`。安裝後請用 `grep MOTOR_TX_POLICY /etc/dexmart/robot.env` 看一次。
- 保留的 `config/motors.json` 如果沒有 `bus` 欄位，在多匯流排設定下 driver 會拒絕啟動。檢查方法見 [第 7 節](#7-關節設定檔-configmotorsjson)。

### 4.2 電腦

**未在實機驗證：** 本交付的電腦安裝包（`dexmart-pc-<版本>.run`，Windows 資料夾內是同一個檔案）沒有在任何機器上安裝過；前一版的電腦安裝包也沒有在實體電腦上安裝過（`VERIFICATION_zh-TW.txt` 第 7 節）。安裝失敗時請保留畫面輸出與 `~/robot_dog/INSTALL_REPORT.txt`。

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

線上安裝時，如果這台電腦還沒有 ROS 2 的套件來源，安裝程式會先說明並詢問，同意後才加入 `packages.ros.org`（寫入 `/etc/apt/sources.list.d/ros2.list` 和 `/usr/share/keyrings/ros-archive-keyring.gpg`）。Ubuntu 22.04 的電腦與 IPC 同為 Humble。26.04（Lyrical）的電腦連 Humble 的 IPC 在實機上測過（較早的建置）：topic 與 service 正常，GUI 只用這兩種；但從 Lyrical 電腦執行 `ros2 node list`、`ros2 param get` 看不到 IPC 的節點（回覆 `Node not found`），而且 IPC 的 driver log（`journalctl -u dexmart-robot`）會出現 DDS 訊息 `sequence size exceeds remaining buffer`，原因都未確認；topic 與 service 仍正常，不是故障。24.04（Jazzy）未測試。

#### Windows 11：用 WSL2

沒有 Ubuntu 電腦時，可以在 Windows 11（22H2 以上）的 WSL2 裡安裝同一個安裝包。交付的 `dexmart-windows-<版本>` 資料夾裡有：

| 檔案 | 用途 |
|---|---|
| `1_setup.bat` | 第一次安裝，執行一次 |
| `setup_windows.ps1` | `1_setup.bat` 實際執行的內容，不必直接執行 |
| `2_start_gui.bat` | 啟動 GUI，連 IPC 上的 driver |
| `3_start_gui_mock.bat` | 啟動 GUI，模擬機器狗 |
| `dexmart-pc-<版本>.run` | 離線安裝包 |
| `dexmart-pc-<版本>.run.sha256` | 檢查安裝包有沒有損壞 |
| `README_zh-TW.txt` | 這一節的內容 |

1. （只有第一次，需要網路）用系統管理員身分開 PowerShell，執行 `wsl --install -d Ubuntu-22.04`，依指示重新開機，設定 Ubuntu 的帳號和密碼。
2. 把整個資料夾複製到電腦上，點兩下 `1_setup.bat`。它會檢查環境、在 `%USERPROFILE%\.wslconfig` 寫入 `networkingMode=mirrored`（原檔先備份）、重啟 WSL、在 Ubuntu 裡執行離線安裝包。過程會先問 Ubuntu 密碼，再問是否繼續（輸入 y）。看到 `RESULT: PASS` 和 `DONE` 才算成功。
3. 點兩下 `3_start_gui_mock.bat` 確認視窗會出現；連 IPC 用 `2_start_gui.bat`。

`networkingMode=mirrored` 讓 Ubuntu 和 Windows 共用區網位址，GUI 才找得到 IPC。工作列圖示是企鵝（WSL 的預設圖示）。

`ROS_DOMAIN_ID` 不是 78 時，在命令提示字元執行 `2_start_gui.bat 42`（數字換成實際的值）。

視窗沒出現、只有工作列多一個企鵝時：點企鵝後按 `Win + ↑`；仍沒有就在 PowerShell 執行 `wsl --update` 和 `wsl --shutdown` 後再試。

### 4.3 IPC 上的 CAN 轉接頭和設定檔

**馬達用兩塊 SOULDE USB2CAN 轉接板。** 每一塊是 USB 序列埠裝置（不是 SocketCAN 介面），系統用轉接板的序號認出它，並把它橋接成 Linux 的虛擬 CAN 介面（`vcan`）。driver 只連 `vcan`。

| 轉接板 | 序號（udev 規則） | 腿 | 通道 1 | 通道 2 |
|---|---|---|---|---|
| 0（前腿板） | `394F354B3035` | 前腿：`FR`、`FL` | `vcan01`（FR） | `vcan02`（FL） |
| 1（後腿板） | `397E354C3035` | 後腿：`RL`、`RR` | `vcan11`（RL） | `vcan12`（RR） |

- 規則檔：`/etc/udev/rules.d/81-dexmart-usb2can.rules`（安裝時由 `deploy/ipc/81-dexmart-usb2can.rules` 複製過來）。插上轉接板時，udev 會建立 `/dev/dexmart_usb2can0`（板 0）或 `/dev/dexmart_usb2can1`（板 1），並啟動 `dexmart-usb2can@0` 或 `dexmart-usb2can@1`。
- 每個 `dexmart-usb2can@N` 服務建立兩個 `vcan`（板 N 的通道 1、2），並把 `vcan` 上的命令轉送到轉接板。**轉送是開啟的**：driver 送不送，由 driver 的 `MOTOR_TX_POLICY` 決定；但橋接服務會把任何程式寫進這些 `vcan` 的 CAN 幀原樣送到馬達，也會自己送 NMT Pre-operational（見第 6 節）。
- 每條腿的對應要和 `config/motors.json` 裡每個 slot 的 `bus` 欄位相同（`FR`、`FL`、`RL`、`RR`）。
- 檢查：`ls -l /dev/dexmart_usb2can*` 看兩個裝置是否都在；`systemctl status dexmart-usb2can@0` 看板 0 的服務。

**換一塊轉接板**（先把腿支撐好，依第 6 節第 0 步放掉力矩並確認 `armed_ids` 是 `none`；不是 `none` 時不要停止 driver 或拔板子，見 4.7 第 1 步）：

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

**IMU**：HI14 接在 IPC 機身上的 CAN 接孔（板載 `can0`），`IMU_CAN_INTERFACE=can0`，500 kbps。`dexmart-can` 只在 `can0` 沒 up 或鮑率不對時重設成 `IMU_CAN_BITRATE`。IMU 只接收，driver 不從 `can0` 送任何 CAN 幀。

**`/etc/dexmart/robot.env`**：driver 的設定。交付的 IPC 已經設定好，不用改。只有在全新的系統上重新安裝時才需要改：安裝包的預設值是 `MOTOR_CAN_INTERFACE=can_motor`、`IMU_CAN_INTERFACE=can_imu`，不符合這台 IPC（見下表）。

| 設定 | 預設 | 說明 |
|---|---|---|
| `MOTOR_CAN_INTERFACES` | 範本裡只有註解掉的範例 `#MOTOR_CAN_INTERFACES=…`，等於未設定（安裝後去掉 `#` 啟用，並把 `MOTOR_CAN_INTERFACE` 改成空白） | 多條匯流排的對應，格式 `FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12`。左邊的名字要和 `config/motors.json` 的 `bus` 相同。交付的 IPC 使用這一行 |
| `MOTOR_CAN_INTERFACE` | `can_motor`（安裝後要改成空白） | 單一匯流排時使用。**使用 `MOTOR_CAN_INTERFACES` 時這一行必須留空**；兩行都有值時 driver 不啟動 |
| `IMU_CAN_INTERFACE` | `can_imu`（交付的 IPC 要改成 `can0`） | IMU 的 CAN 介面。交付的 IPC 是板載 `can0`。**留空時 IMU driver 不啟動**，GUI 的 IMU 頁沒有資料 |
| `MOTOR_TX_POLICY` | `RX_ONLY`（交付的 IPC 設成 `MOTION`） | 見 [第 6 節](#6-三種送訊模式) |
| `MOTOR_PROTOCOL` | `cia402`（交付的 IPC 沒有這一行，等於 `cia402`） | 馬達的通訊協定：`cia402`（CiA402 位置模式，經 SDO）或 `mit`（Raw MIT）。選 `mit` 時，驅動器的 `01-11` 要設為 `6`。只接受小寫；寫錯時 driver 不啟動 |
| `ROS_DOMAIN_ID` | `78` | 要和電腦端相同 |
| `DEXMART_DISCOVERY_RANGE` | `SUBNET` | ROS 2 的搜尋範圍。電腦端的啟動程式也是 `SUBNET` |
| `DEXMART_ROOT` | `/home/<帳號>/robot_dog` | 軟體位置 |

交付的 IPC 上這三行是這樣（要改時用 `sudo nano /etc/dexmart/robot.env`）：

```bash
MOTOR_CAN_INTERFACE=
MOTOR_CAN_INTERFACES=FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12
IMU_CAN_INTERFACE=can0
```

改完設定後依下表讓它生效。重啟 driver 不保證放掉力矩（CiA402 模式只送一次 Disable Voltage、不確認；MIT 模式送 FD；第 8 節第 2 點）：重啟前先把腿支撐好，依第 6 節第 0 步放掉力矩並確認，或按實體急停。

| 改了什麼 | 怎麼生效 |
|---|---|
| `robot.env` 的 `MOTOR_*`、`ROS_DOMAIN_ID`、`DEXMART_*` | `sudo systemctl restart dexmart-robot` |
| `robot.env` 的 `IMU_CAN_INTERFACE`、`IMU_CAN_BITRATE` | `sudo systemctl restart dexmart-can dexmart-robot` |
| `config/motors.json` | `sudo systemctl restart dexmart-robot` |
| `ros2_ws/src/dexmart_bringup/config/system.yaml` | 先重跑送訊防護測試，再重啟 driver（見第 10 節） |

- `MOTOR_CAN_INTERFACE` 與 `MOTOR_CAN_INTERFACES` 都空白時，driver 以模擬（`MOCK`）啟動，不連任何馬達；GUI 狀態列會顯示 `backend MOCK`。
- `robot.env` 有錯（例如兩行介面都有值、`MOTOR_TX_POLICY` 拼錯）時，driver 結束且**不會自動重啟**。用 `journalctl -u dexmart-robot -n 30` 看原因，改好再 `sudo systemctl restart dexmart-robot`。
- 馬達轉接板的鮑率固定 1 Mbps，`MOTOR_CAN_BITRATE` 對這兩塊板沒有作用，不用改。

另有一塊備用轉接板（序號 `397E35543035`），不在 udev 規則裡；要使用時依上面「換一塊轉接板」的步驟。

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
- 第一次設定時 IPC 還沒有網路，要在 IPC 接螢幕和 USB 鍵盤登入（4.6 節）；IPC 已經在某個網路上時，也可以用 SSH 登入。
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

重啟 driver 不保證放掉力矩（第 8 節第 2 點）。重啟前先把腿支撐好，依第 6 節第 0 步放掉力矩並確認，或按實體急停。

**建議用一台小型專用路由器，放在機器狗附近。** 訊號弱時延遲會忽大忽小，超過 0.35 秒時，driver 預設會保持該關節位置、不放力（見第 8 節第 2 點）。很多機構的網路會擋多播。擋掉時 `ping` 仍然會通，但 GUI 找不到 driver（見 [第 9 節](#9-故障排除)）。用專用路由器時，電腦和 IPC 都接在它上面即可。

### 4.6 登入 IPC

| 項目 | 內容 |
|---|---|
| 帳號 | `aaeon`（driver 也以這個帳號執行） |
| 密碼 | 另行交付，不寫在交付資料中。`sudo` 也要輸入這個密碼 |
| 本機登入 | IPC 接螢幕與 USB 鍵盤，以 `aaeon` 登入 |
| SSH 登入 | `ssh aaeon@<IPC 位址>` |

找出 IPC 的位址（任一種）：

- 在 IPC 上執行 `ip -br addr`，看 Wi-Fi 介面（或有線網路介面）的 IPv4 位址。
- 在路由器的管理頁面看已連線裝置（DHCP 用戶）清單。

確認 IPC 上安裝的軟體版本：

```bash
grep -m1 'version:' ~/robot_dog/INSTALL_REPORT.txt
```

- 交付時的 IPC 顯示 `itri-delivery-20261014-32-gfd0c885-20261016`。
- 用本交付資料夾的 IPC 安裝包重新安裝後，顯示的是交付資料夾中安裝包檔名裡的版本（`dexmart-ipc-<版本>.run` 的 `<版本>`）。

交付的 IPC 已裝好並設定好，可以直接使用。本交付資料夾的安裝包與 IPC 上的版本相比，只改了文件、註解、GUI 文字等不影響行為的部分（完整清單見交付資料夾 `VERIFICATION_zh-TW.txt` 的「版本說明」）；driver 與 GUI 的行為相同，內含的系統與 Python 套件也相同，所以不一定要重新安裝。本版 IPC 安裝包沒有在任何機器上安裝過（未在實機驗證，`VERIFICATION_zh-TW.txt` 第 7 節）。說明書請看交付資料夾 `1_四足控制軟體/manual/`。

第一次使用前，照《環境設定總表》（`ENVIRONMENT_zh-TW.md`）第 5 節確認：兩塊 USB2CAN 轉接板都插在集線器的 1、2 孔，`ls -l /dev/dexmart_usb2can*` 兩個裝置都在，四個服務都是 `active`。交付前轉接板曾拔下來接到其他電腦，之後是否接回、服務是否重啟沒有紀錄。

### 4.7 把轉接板移到電腦使用 Dexmart HMI

Dexmart HMI（`2_馬達工具_mit_hmi/`）用來讀寫驅動器參數、修改馬達 ID、清除驅動器故障。一塊 USB2CAN 板同時只能被一個程式開啟，所以要先把板子從 IPC 拔下，接到執行 Dexmart HMI 的電腦。**板 0 同時帶右前、左前兩條腿，板 1 同時帶左後、右後兩條腿。**

1. 腿懸空或有支撐，依第 6 節第 0 步放掉力矩並確認。`armed_ids` 不是 `none` 時不要停止 driver 或拔板子：停止 driver 只送一次停止命令、不確認，板子拔下後什麼都送不出去；Dexmart HMI 的急停不一定停得住 driver 啟用的驅動器（UNKNOWN：driver 啟用的 CiA402 驅動器不會收到 Disable Voltage，FD 對 `01-11`＝`5` 的驅動器有沒有作用也是 UNKNOWN）。
2. 在 IPC 上停止 driver：`sudo systemctl stop dexmart-robot`。板子拔下後 driver 送不出停止命令，所以要先停。
3. 拔下要用的板子（板 0 前腿、板 1 後腿；序號見 4.3），接到電腦。
4. 開 Dexmart HMI：介面選 `soulde_serial`，通道選 `<序列埠>@1` 或 `@2`（板上的 CAN1、CAN2，對應見 4.3 的通道 1、2），例如 Linux 的 `/dev/ttyACM0@1`、Windows 的 `COM3@1`（Windows 的 COM 編號在「裝置管理員」的「連接埠 (COM 和 LPT)」查）。Node IDs 填這條腿的馬達 ID（見第 7 節）。Linux 權限不足時，把帳號加入 `dialout` 群組後重新登入。
5. 用完關閉 Dexmart HMI，板子接回 IPC 集線器的 1 或 2 孔（不要用 3 孔）。
6. 在 IPC 上啟動 driver：`sudo systemctl start dexmart-robot`，然後在 GUI 重新開安全輪詢（5.1）。

使用 Dexmart HMI 時要知道：

- **兩個程式的 Esc 意思相反。** Dexmart HMI 的 Esc（和 ■ 按鈕）是緊急停止：對連線設定 Node IDs 中已加入的 MIT 可用馬達（node 1～15）送 FD（沒加入的馬達不會收到），再對這個程式 Enable 過的 CiA402 驅動器送 Disable Voltage，**放掉力矩，承重的腿會掉**。四足 GUI 的 Esc 是「回零點並保持出力」，GUI 的急停是 F12（5.4）。兩個程式的按鍵都不能改。
- Dexmart HMI 直接連轉接板，不經過 driver，不受 `MOTOR_TX_POLICY` 限制。其他程式（例如 driver）啟動的運轉，Dexmart HMI 的急停不一定停得住（UNKNOWN）；反過來，GUI 的軟體急停也停不住 Dexmart HMI 啟動的驅動器。
- Dexmart HMI 的 MIT 控制視窗需要驅動器參數 `01-11`＝`6`。交付時狗上的驅動器是 `01-11`＝`5`（CiA402）：在 MIT 控制視窗按 Enable 或 Prepare 會顯示錯誤 `RAM 01-11 = 5; MIT control needs 6`，不會送出 FC；按 Enable 時，錯誤處理會對這顆馬達送一次 FD（FD 對 `01-11`＝`5` 驅動器有沒有作用是 UNKNOWN，見 `2_馬達工具_mit_hmi/README.md`）。交付狀態下要單顆測試，用 CiA402 頁。改成 `6` 見 5.9 節。

## 5. 日常操作

### 5.1 開機到看到狀態

1. 機器狗與 IPC 上電。driver 會自動啟動。交付時是 `MOTION`：driver 可以送出力命令，但開機後馬達不會自己動，要在 GUI 上按住確認才會出力（見第 6 節）。
2. 在電腦上開 GUI。Ubuntu：點桌面或應用程式選單的「Dexmart 操作介面」（英文介面顯示 `Dexmart GUI`；第一次可能要按右鍵選「允許啟動」），或在終端機執行下面這行。Windows：點兩下 `2_start_gui.bat`。
   ```bash
   ~/robot_dog/deploy/pc/dexmart_gui.sh
   ```
   `ROS_DOMAIN_ID` 不是 78 時把它當第一個參數，例如 `dexmart_gui.sh 42`。
3. 視窗要 10–30 秒才出現（載入 3D 模型）。
4. 上方的狀態列會顯示一個綜合的 chip。「系統正常・…」只有在連線、TX 模式（`RX_ONLY` 或 `FD_ONLY`）、急停、IMU 四項都正常時才會出現。IMU 沒資料時看到的是「其餘正常・…」，旁邊會有「IMU 無資料」的 chip。`MOTION` 模式下 TX 項目會顯示為警示，也不會出現「系統正常」。「其餘正常」表示至少一項正常、其他項目不正常（可能包括沒收到 driver 的狀態），看旁邊的 chip 找原因。
5. **開位置讀取。** 左側「進階」→「診斷」→ 按「開始安全輪詢」（較早版本的 GUI 寫「開始安全輪詢（送 FD）」，是同一個按鈕）。沒有在出力的馬達不會主動回報，不開就看不到關節角度，Enable 也會被拒絕（`motor is offline`）。CiA402 模式下這個按鈕只讀取狀態與位置（6041h／6064h），不送 FD、不放掉力矩；MIT 模式下會送 FD，放掉力矩。CiA402 模式下命令回覆仍會顯示 driver 的英文原文 `Safe disabled polling active at 5 Hz per known motor; FD only.`，以本說明書為準。**每次 driver 重啟、IPC 開機，以及重設軟體急停之後，都要再按一次。**

狀態列的 chip：

| chip | 意思 |
|---|---|
| 預覽／即時／出力中 `<關節>` | 目前模式。預覽不送命令；即時已進入控制但還沒出力；出力中列出正在出力的關節 |
| `ROS・backend SOCKETCAN・…` | 已收到 driver 的狀態。`backend MOCK` 表示 driver 沒有連馬達（4.3） |
| `離線・無 /motor_status …` | 超過 0.5 秒沒收到 driver 的狀態（網路、`ROS_DOMAIN_ID`、driver 沒在跑，見第 9 節） |
| `TX RX_ONLY`／`TX FD_ONLY`／`TX MOTION` | driver 的送訊模式（第 6 節）。`MOTION` 以警示色顯示 |
| 急停未鎖／急停已鎖住 | 軟體急停狀態（5.4） |
| IMU 正常／`IMU 無資料 …` | IMU 資料是否持續收到 |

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

換頁時出力中的關節會慢慢回到零點並保持出力（見 5.4「GUI 自動回零點的情況」），畫面回到預覽。

### 5.3 讓一個關節轉動

前提：driver 是 `MOTION` 模式（[第 6 節](#6-三種送訊模式)），該關節已經完成設定（[第 7 節](#7-關節設定檔-configmotorsjson)），而且已開安全輪詢、看得到這個關節的角度（5.1 第 5 步）。

**本節的流程未在實機驗證：** GUI 經網路連 IPC 上的 driver 出力：CiA402 模式與本版安裝包都沒有做過；2026-10-14 曾以前一次交付的版本 `itri-delivery-20261014`（提交碼 `7b14341`）在 MIT 模式下由操作者試動 9 個關節，口述正常，沒有紀錄，試了哪些項目不明（不算驗證）。GUI 在 CiA402 模式下出力只做過一次（Ubuntu 電腦上的本機 driver、左前腿 calf、較早的建置，操作者目視回報）。第一次使用時一次一顆、小角度，實體急停在手邊。

1. 在右側「選中關節」選一個關節，或直接點 3D 模型上的關節。
2. 按工具列的「即時」。確認對話框要按住 1 秒。畫面出現橘色框，表示進入即時模式，但還沒有出力。

   ![即時模式，尚未出力](img/02_live_not_powered.png)

3. 按住「按住 1 秒：讓 <關節> 出力」。馬達開始出力，並保持在目前的位置。例外：目前位置在限位外 3° 以內時（例如垂下靠在擋塊上的小腿），第一個命令是最近的限位，關節會立刻往限位內移動，最多約 3°（日誌顯示「起點在限位外 …：第一個命令改為限位」）；CiA402 驅動器原本就在啟用狀態時，見下方「注意」最後一點。
4. 拖曳 3D 模型上的關節，或移動拉桿後按「送出目標（限速跟上）」。關節以每秒最多 15°（暫定值）的速度移動到目標；CiA402 模式下驅動器另外限在約每秒 10°（5.8 節；以這個速度出力未在實機驗證）。

   ![出力中](img/03_live_holding.png)

5. 結束：按 **Esc**（全部回零點），或按「這顆回零點」（只有選中的關節）。回零點的做法見 5.4。要放掉力矩：按住 1 秒「按住 1 秒：放掉力矩」。

注意：
- 目標超過限位時，只會走到限位邊界。
- 「按住 1 秒：整腿出力」會同時讓一條腿的多顆馬達出力。每顆都單獨測試過之前不要使用。整腿出力與多關節同時出力未在實機驗證。
- 出力中如果 GUI 與 driver 之間的通訊中斷，driver 預設**不會放掉力矩**，有出力的關節會保持在最後的位置（依程式；實機斷線未驗證）。連線恢復後，GUI 會自動讓它們回零點。要放掉只能按實體急停（切斷馬達電源），或重新連上後按住 1 秒「放掉力矩」（見第 8 節第 2 點）。
- 例外（關節頁的即時模式）：通訊中斷的原因如果是 driver 重新啟動（當機後自動重啟、`systemctl restart`、IPC 重開機），新的 driver 不認得之前的出力狀態，連線恢復後 GUI **不會**回零點，而是在約 1 秒內對原本出力中的每個關節送 Disable（CiA402 模式送 Disable Voltage，MIT 模式送 FD），**放掉力矩，承重的腿會掉**。出力中 GUI 呼叫 `/motor/set_command` 失敗（service 不可用）而 driver 狀態仍正常時也一樣（依程式，未在實機驗證）。新的 driver 如果還在等轉接板（log 有 `waiting for CAN interface`），這個 Disable 沒有送出，但 GUI 仍會顯示「driver 已接受放掉」；這時按實體急停。
- GUI 卡住（超過 1 秒沒有更新畫面）時也一樣：保持原位，恢復後自動回零點。
- 某一顆的回授中斷時：回授中斷的那一顆會被 driver 放掉力矩（見下一點）。GUI 先不送放掉並顯示提示，但 driver 拒絕這一顆的下一個命令後（約 0.05 秒內），GUI **通常會對所有出力中的關節送放掉，其他承重的腿也會掉**；姿勢模式下一定全部放掉（依程式，離線重現；未在實機驗證）。所以有關節承重時，任何一顆回授中斷都要當成整隻狗放力。
- 回授中斷的那一顆會被 driver 放掉力矩，承重的腿會掉。MIT 模式：回授超過 0.35 秒後送 FD。CiA402 模式：出力中關節的讀取失敗後（每次讀取最多 3 次 × 0.05 秒逾時，合計約 0.15～0.35 秒）送 Disable Voltage，每 0.1 秒重送到確認驅動器關閉為止；同一條匯流排上有多顆同時不回應時會更久。以上依程式，未在實機量測。中斷原因如果是 CAN 線、轉接板、USB 或橋接服務，停止命令送不到驅動器；driver 沒有設定驅動器端的通訊逾時，這時驅動器是否繼續出力是 UNKNOWN，以實體急停為準。
- CiA402 模式：驅動器若已經在啟用狀態（driver 當機自動重啟前啟用的、或用 Dexmart HMI 啟用的），按「讓 <關節> 出力」時 driver 會先送 Disable Voltage（0x00）、等驅動器關閉後再重新啟用，中間會放掉力矩，承重的腿會掉（依程式，未在實機驗證）。driver 重啟後或用過 Dexmart HMI 之後，先把腿懸空或支撐好再出力。

### 5.4 停止

| 動作 | 效果 |
|---|---|
| **Esc** 或「回零點」 | 出力中的關節以每秒最多 10° 回到零點（URDF 0 rad），到了之後**保持出力**，等下一個指令。不放掉力矩。畫面回到預覽。還在等 driver 回覆 Enable 的那一顆會被取消並送 Disable。（未在實機驗證） |
| 「這顆回零點」 | 只有選中的關節回零點；其他出力中的關節繼續保持（未在實機驗證） |
| 「按住 1 秒：放掉力矩」 | 每顆出力中的關節送 Disable：CiA402 模式下 driver 送 Disable Voltage，MIT 模式下送 FD。**放掉力矩，承重的腿會掉**（GUI 的放掉力矩在 CiA402 模式下未在實機驗證；driver 的 Disable 只以終端機 `/motor/enable … false` 在 IPC 上做過，6041h 確認驅動器已關閉，關節是否落下沒有記錄） |
| **F12** 或「軟體急停」 | GUI 先呼叫軟體急停，緊接著對每個出力中的關節送 Disable。driver 鎖住：拒絕所有出力與命令，直到按住「重設急停」1 秒，或有人呼叫 `/motor/e_stop`（`stop: false`，見 5.7 第 3 步；同網路上任何 `ROS_DOMAIN_ID` 相同的電腦都能呼叫）。MIT 模式立刻送 FD。CiA402 模式 driver 先送 Quick stop，緊接著收到 Disable 就送 Disable Voltage，所以力矩幾乎立刻放掉，**承重的腿會掉**，不會等 Quick stop 減速（依程式；GUI 的 F12 在 CiA402 模式下未在實機驗證）。急停也會關掉安全輪詢：重設後要在「診斷」頁重新按「開始安全輪詢」 |
| 關閉視窗、終端機按 Ctrl-C | 出力中的關節先回零點，畫面顯示進度，最多等 30 秒（全部關節到零點 1° 以內就提早關閉），然後關閉。不送放掉：driver 保持在最後的位置。再按一次 Ctrl-C 會立刻關閉，同樣不送放掉 |

**CiA402 模式的軟體急停只停得住「目前這個 driver 啟用的關節」。** 用 Dexmart HMI 或其他工具啟用的驅動器，以及 driver 重啟之前啟用的驅動器，軟體急停不會對它送命令，要用實體急停；MIT 模式則對所有設定或掃描到的馬達 ID 送 FD。

**GUI 與 Dexmart HMI 的 Esc 意思相反：** GUI 的 Esc 是回零點、保持出力；Dexmart HMI 的 Esc 是緊急停止、放掉力矩（4.7 節）。按鍵不能改。兩個程式交替使用時特別注意。

**GUI 的 Esc 和 F12 在每個視窗都有效**：包括確認對話框、存姿勢對話框、警告訊息、選單與輸入框（例如校準頁的零位角度輸入框）。在這些地方按 Esc 不會關閉對話框，也不會取消輸入，而是讓所有出力中的關節回零點。要關閉對話框，請按「取消」或「OK」，不要按 Esc。（依程式碼，未在實機驗證）

**GUI 自動回零點的情況**（每秒最多 10°，到了之後繼續出力，不放掉力矩；未在實機驗證）：

- 按 Esc 或「回零點」。
- 換頁。
- 切回「預覽」、按「回到預覽」或「結束姿勢模式」。
- 關閉視窗，或在啟動 GUI 的終端機按 Ctrl-C（或 GUI 收到結束訊號）。
- 與 driver 的連線中斷（超過 0.5 秒沒有收到狀態）後恢復（driver 在中斷期間重新啟動過時除外：改為放掉力矩，見 5.3）。
- GUI 卡住超過 1 秒後恢復。
- 另一顆的 Enable 被拒絕、2 秒沒有回覆或送不出去。
- 「整腿出力」中途失敗。

回授中斷後恢復**不在**此列（回授中斷時 GUI 通常已放掉全部關節，見 5.3）。零點是由設定檔的方向與零點算出來的。剛校準、還沒確認零點的關節，在以上任何情況都會被帶到這個零點，所以先讓腿懸空，用「這顆回零點」確認零點正確。

回零點的細節：

- 零點在限位外時，關節停在最接近的限位內，命令回覆顯示「沒到 0，停在限位」。
- 沒有標定的關節（方向、零點、限位未知）不回零點，保持原位並提示。
- 回零點途中送新目標（拖曳 3D 模型、拉桿、送出），回零點就中斷，改去新目標。
- 按 Enable 被拒絕或逾時：只取消還沒出力的那一顆，已經在出力的關節回零點。
- 回零點會讓腿移動。機器狗要掛起來（腳不著地），人和物品離開關節的運動範圍。

`MOTOR_TX_POLICY` 是 `RX_ONLY`，或 CiA402 模式下是 `FD_ONLY` 時，軟體急停與「放掉力矩」只會鎖住軟體狀態，送不出停止命令。

![軟體急停](img/04_estop.png)

**軟體急停不是實體急停。** 它依賴電腦、網路、IPC 都正常運作。現場必須另外有能直接切斷馬達電源的實體急停，並且操作者伸手可及。Wi-Fi 也不是急停：無線連線斷掉時 driver 預設**保持出力、不放掉力矩**（見第 8 節第 2 點），所以更需要實體急停。

### 5.5 IMU 頁

![IMU 頁](img/05_imu.png)

顯示姿態（roll／pitch／yaw）、角速度、線加速度的數值與 10 秒曲線。

**軸向是暫定的。** IMU driver 不旋轉座標軸：`/imu/data` 的 x、y、z 就是 HI14 模組本身的軸向（只做單位換算）。規劃的安裝方式是讓 x 朝機器狗前方、y 朝左、z 朝上（ROS REP-103），GUI 也照這個假設畫；但 IMU 在狗上的實際安裝方向沒有量測（UNKNOWN），所以 IMU 頁與 3D 畫面都標示「暫定 PROVISIONAL」。使用前請先確認：例如靜止時 z 約 +9.8 m/s²，把機頭往下傾時看哪一軸變化。yaw 的輸出範圍（0～360° 或 ±180°）未確認。

IMU 接在 IPC 板載 `can0`（見 4.3）；沒資料時照第 9 節「IMU 頁沒有資料」檢查。

### 5.6 進階選單

按左側「進階」展開五個頁面，再按一次收起。

關節頁的「姿勢」模式（多個關節同步移動到存好的姿勢）只在模擬（`--mock`）時可用；連 IPC 上的 driver 時預設關閉，要在終端機用 `~/robot_dog/deploy/pc/dexmart_gui.sh 78 --ros --allow-pose-ros` 啟動 GUI 才開啟（`78` 換成實際的 `ROS_DOMAIN_ID`；`--ros` 不可省略；Windows 在命令提示字元執行 `2_start_gui.bat 78 --ros --allow-pose-ros`）。姿勢模式連實機沒有驗證過，而且有一個已知問題（第 11 節第 5 點）。

![進階選單展開，診斷頁](img/06_advanced_diag.png)

| 頁面 | 用途 |
|---|---|
| 總表 | 12 個關節的狀態一覽 |
| 診斷 | 匯流排狀態、通訊時間、每顆馬達的回授頻率；「安全輪詢」 |
| 校準 | 用手推動關節，三次擷取（＋端、−端、零位）量出方向、零點、限位，見 `MOTOR_5_6_SETUP_zh-TW.md` 第 5 節 |
| MIT | 直接設定 MIT 模式的五個參數（位置、速度、Kp、Kd、力矩）。只在 MIT 模式可用。CiA402 模式下不要用這一頁：按住 1 秒「讓這顆出力」仍會啟用這顆驅動器，但第一筆命令就被 driver 拒絕（`supports POSITION only`），GUI 隨即對這顆送 Disable 放掉力矩（依程式，未在實機驗證）。CiA402 模式用關節頁的「即時」 |
| 日誌 | 這次操作的每一個動作與 driver 的回覆 |

操作日誌同時存在電腦的 `~/dexmart_hmi_logs/`，每天一個檔。

診斷頁的「開始安全輪詢」：driver 以每顆每秒 5 次讀取沒有出力的馬達。CiA402 模式下只讀取狀態與位置（6041h／6064h），不送 FD，也不放掉力矩；MIT 模式下會送 FD，讓馬達放掉力矩，按之前確認沒有馬達在撐重量。出力中按鈕停用。CiA402 模式下 driver 的英文回覆仍寫 `FD only`（掃描馬達的回覆寫 `FD-only discovery`），以本說明書為準。

### 5.7 不用 GUI：用 ros2 指令控制（MIT 模式）

本節適用 `MOTOR_PROTOCOL=mit`。預設的 CiA402 模式見 5.8 節。本版的 MIT 模式沒有在實機執行過，而且 MIT 模式有一個未解決的問題：曾有一次 driver 沒有自動送出停止命令（第 11 節第 3 點）。

不開 GUI，也可以在電腦的終端機用 `ros2` 指令讀狀態、讓一個關節以 MIT 模式出力。driver 對這些指令做與 GUI 相同的檢查。自己寫 ROS 2 程式時的規則（QoS、單位、呼叫順序）見報告《軟體套件清單與系統架構說明》3.5 節。

前提與 5.3 相同：`MOTOR_TX_POLICY` 是 `MOTION`，該關節已完成設定（第 7 節）。機器狗要掛起來，實體急停在手邊。下面以 `RR_hip` 為例，換關節時把每一行的名字一起換掉。

**1. 設定環境**（每開一個新終端機都要做；Windows 在 WSL 的 Ubuntu 終端機裡做）：

```bash
source /opt/ros/humble/setup.bash               # Ubuntu 24.04 換成 jazzy，26.04 換成 lyrical
source ~/robot_dog/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=78 ROS_LOCALHOST_ONLY=0 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
```

**2. 看狀態。** 第一行看送訊模式與急停；第二行看這個關節。`enabled_in_config`、`mapping_confirmed`、`safety_limits_configured`、`online` 都要是 `true`，`fault_latched` 要是 `false`。`position_rad` 是目前角度（rad）。沒有在運轉的馬達要等第 4 步開了安全輪詢，`online` 才會變成 `true`、`position_rad` 才是實際角度。`feedback_valid` 是 `false` 時，`position_rad` 顯示的 0.0 不是實際角度：

```bash
ros2 topic echo --once /motor_status | grep -E '^(tx_policy|estop_latched):'
ros2 topic echo --once /motor_status | grep -A38 'joint_name: RR_hip' | grep -E 'enabled_in_config|mapping_confirmed|safety_limits_configured|online|fault_latched|feedback_valid| position_rad'
```

**3. 解除急停**（`estop_latched: true` 時）：

```bash
ros2 service call /motor/e_stop dexmart_msgs/srv/SetEStop "{stop: false}"
```

**4. 取得回授。** 沒有在運轉的馬達不會主動回報，要先開安全輪詢。MIT 模式的安全輪詢送 FD，**會放掉力矩**，先確認沒有關節在撐重量：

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

**停止送命令之後：** 超過 0.35 秒沒有新命令時，`kp` 不小於約 0.12 的關節保持在最後的位置、繼續出力（見第 8 節第 2 點）；`kp` 小於約 0.12（包括 0）時 driver 放掉力矩，關節會掉。

**8. 結束。** 兩者都會送 FD **放掉力矩，承重的腿會掉**：

```bash
ros2 service call /motor/enable dexmart_msgs/srv/SetMotorEnable "{joint_name: RR_hip, enable: false}"   # 只放掉這個關節
ros2 service call /motor/e_stop dexmart_msgs/srv/SetEStop "{stop: true}"                              # 軟體急停：全部放掉並鎖住
```


### 5.8 CiA402 模式：用 ros2 指令控制

`MOTOR_PROTOCOL` 預設是 `cia402`（4.3 節）。driver 經 SDO 以 CiA402 位置模式（Profile Position）控制馬達，只支援位置命令。

**前提**

- 驅動器參數 `01-11` 是 `5`（用 Dexmart HMI 設定）。
- `config/motors.json` 的關節除了第 7 節的條件，還要有 `direction`、`zero_offset`、`cia402_inc_at_mit_zero`、`cia402_inc_sign`。缺任何一項，Enable 與位置命令會被拒絕，回覆列出缺少的欄位。
- 交付的 IPC 已經有這些欄位（右前腿除外，見 `MOTOR_5_6_SETUP_zh-TW.md`）。日後重新安裝時，IPC 上原本的 `motors.json` 會被保留；安裝包附的版本另存為 `config/motors.json.bundle-<版本>`。**不要整份覆蓋**（會蓋掉現場做的校準），只把缺少的 `cia402_inc_at_mit_zero`、`cia402_inc_sign` 補進原本的檔案，然後 `sudo systemctl restart dexmart-robot`（重啟不保證放掉力矩：先把腿支撐好，依第 6 節第 0 步放掉力矩並確認，見第 8 節第 2 點）。
- `MOTOR_TX_POLICY` 是 `MOTION`（第 6 節）；機器狗掛起來，實體急停在手邊。
- 環境設定與解除急停同 5.7 第 1、3 步。確認目前的協定：在 IPC 上執行 `ros2 param get /dexmart_motor_driver motor_protocol`（先執行 `source /opt/ros/humble/setup.bash` 與 `export ROS_DOMAIN_ID=78`，數字換成 `robot.env` 的值；26.04 電腦上這個指令會回 `Node not found`，見 4.2 節）。

**操作**（以 `FL_calf` 為例）

```bash
# 1. 開位置讀取（只讀 6041h／6064h，不會放掉力矩）
ros2 service call /motor/safe_feedback_poll dexmart_msgs/srv/SetSafePoll "{enable: true}"
ros2 topic echo --once /joint_states
# 2. Enable（進入位置模式）
ros2 service call /motor/enable dexmart_msgs/srv/SetMotorEnable "{joint_name: FL_calf, enable: true}"
# 3. 位置命令：mode 1（POSITION），position 單位 rad。<目標> 填第 1 步讀到的角度加上想移動的量（第一次 5° 以內）
ros2 service call /motor/set_command dexmart_msgs/srv/SetMotorCommand "{command: {joint_name: FL_calf, mode: 1, position: <目標>, velocity: 0.0, kp: 0.0, kd: 0.0, torque_ff: 0.0}}"
# 4. 結束：放掉這個關節（Disable Voltage，承重的腿會掉）
ros2 service call /motor/enable dexmart_msgs/srv/SetMotorEnable "{joint_name: FL_calf, enable: false}"
```

- 只接受 `mode: 1`（POSITION）。`velocity`、`kp`、`kd`、`torque_ff` 不使用；`VELOCITY` 與 `RAW_MIT` 會被拒絕。
- 每一筆和上一次**實際寫入驅動器**的目標最多差 10°（0.1745 rad）；Enable 後的第一筆和目前位置比。超過限位時整筆被拒絕，與 5.7 相同。
- 回覆 `success=True` 只表示命令通過檢查、已排入；是否到位看 `/motor_status` 該關節的 `position_rad` 與 `target_position`。
- 移動速度由驅動器的位置規劃決定：`system.yaml` 的 `cia402_profile_velocity_inc_s`（預設 5000 inc/s，約每秒 10°；加速度 `cia402_profile_accel_inc_s2` 預設 5000 inc/s²；輸出軸一圈 180000 inc）。交付前實機出力時的規劃速度沒有完整記錄（UNKNOWN）；以 5000 inc/s 出力是否做過不確定，視為未驗證（UNVERIFIED）。driver 每次 Enable 都會把這些值寫進驅動器（6060h、6081h、6083h、6084h），不送儲存命令（1010h），也不寫 Dexmart 驅動器參數（01-xx～09-xx）；這些物件在驅動器斷電後是否保留是 UNKNOWN。改了 `system.yaml` 之後要重跑 TX 安全測試（`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_tx_policy_fence.py -q`，在 `~/robot_dog` 執行），否則 driver 會拒絕啟動（`fence stamp is stale`）。
- 到達目標後，關節出力保持在目標位置（`command_timeout_action` 為預設 `hold` 時；改成 `release` 時見第 8 節第 2 點）。`/joint_states` 只有位置，沒有速度與力矩。
- 軟體急停 `ros2 service call /motor/e_stop dexmart_msgs/srv/SetEStop "{stop: true}"`：先送 Quick stop（0x02），每 0.1 秒讀一次狀態；驅動器還在減速時，約 1 秒後送 Disable Voltage（0x00），**放掉力矩，承重的腿會掉**。只對目前這個 driver 啟用的關節有效（5.4）。交付前只在 Ubuntu 電腦上以較早的建置實測過一次（Quick stop，1.0 秒後 Disable Voltage）；1 秒是否足夠讓負載停下未驗證。命令回覆 `stop owed: … queued and re-sent every 0.1 s` 是正常的「停止命令處理中」，不是錯誤。
- driver 與 Dexmart HMI 都不讀也不寫驅動器的軟體位置限位 607Dh。2026-10-15 桌上一顆 PJI106（不是狗上的馬達）讀到 607Dh＝0/0（停用）；狗上各顆沒有讀過（UNKNOWN）。關節位置只由 driver 的命令檢查（`motors.json` 的限位）或 Dexmart HMI 的「中心 ± N」窗口保護；用其他工具直接以 CiA402 控制驅動器時沒有這層保護。
- 切換到 MIT 模式見 5.9 節。

### 5.9 切換 CiA402 與 MIT

兩種模式共用 `motors.json` 的方向、零點與限位，不用重新校準。

1. 腿懸空或有支撐，依第 6 節第 0 步放掉力矩並確認。
2. 依 4.7 節第 2～4 步（第 1 步就是上面的第 1 步，不用再做；4.7 的第 5、6 步不要做；driver 停止後，到本節第 5 步之前不要再啟動），把兩塊轉接板輪流接到電腦，用 Dexmart HMI 把**每一顆**驅動器的 `01-11` 改成目標值（CiA402＝`5`，MIT＝`6`）：參數頁雙擊 `01-11`，小算盤選「數值」（寫入 EEP）。
3. 把轉接板接回 IPC，所有馬達斷電再上電，新的 `01-11` 才生效。
4. 在 IPC 上編輯 `/etc/dexmart/robot.env`：MIT 寫 `MOTOR_PROTOCOL=mit`；回到 CiA402 時把這一行刪掉或寫 `MOTOR_PROTOCOL=cia402`（已經有這一行時改它，不要再加一行）。
5. 先把腿支撐好、放掉力矩（第 8 節第 2 點），`sudo systemctl restart dexmart-robot`，在 IPC 上執行 `ros2 param get /dexmart_motor_driver motor_protocol`（先執行 `source /opt/ros/humble/setup.bash` 與 `export ROS_DOMAIN_ID=78`，數字換成 `robot.env` 的值；26.04 電腦上這個指令會回 `Node not found`，見 4.2 節）確認，再開安全輪詢看角度是否正確。

`01-11` 與 `MOTOR_PROTOCOL` 不一致時，driver 拿不到該馬達的正確回授（CiA402 模式下 `01-11`＝`6` 時 6041h、6064h 都讀成 0：診斷頁有回授頻率，填了換算欄位後角度固定在約 −180°，推關節也不變；2026-10-16 實測）。Dexmart HMI 的 MIT 控制視窗需要 `01-11`＝`6`，CiA402 頁需要 `5`。

## 6. 三種送訊模式

driver 能不能送訊號給馬達，由 IPC 上 `/etc/dexmart/robot.env` 的 `MOTOR_TX_POLICY` 決定。

| 模式 | driver 的行為 | 用途 |
|---|---|---|
| `RX_ONLY` | driver 只接收，完全不送（IPC 上的 USB2CAN 橋接服務仍會自己送 NMT Pre-operational，見下方） | 安裝範本的預設值。觀察匯流排、確認接線（driver 收不到關節回授，GUI 不顯示關節角度）。軟體急停送不出停止命令 |
| `FD_ONLY` | CiA402 模式：只送讀取（SDO 讀取）。MIT 模式：只送「退出馬達模式」這一種訊號 | 取得馬達回授（安全輪詢）。MIT 模式下**會放掉力矩**。CiA402 模式下軟體急停與「放掉力矩」送不出停止命令 |
| `MOTION` | 可以送出力與運動命令 | 交付時的設定，開機自動啟動。控制關節。CiA402 模式下只有這個模式能用軟體送出停止命令 |

切換步驟（在 IPC 上，或從電腦用 SSH 登入 IPC）：

0. **放掉力矩並確認。** 停止或重啟 driver、改送訊模式、拔 USB2CAN 板之前都要做；其他章節寫「依第 6 節第 0 步」指的就是這一步。
   - 腿懸空或有支撐（沒有馬達在撐重量）。在 GUI 按住 1 秒「放掉力矩」，等 1～2 秒（driver 會重送停止命令，直到確認為止）。
   - 在 IPC 上（ssh，見 4.6）確認 `armed_ids` 是 `none`：

     ```bash
     source /opt/ros/humble/setup.bash && source ~/robot_dog/ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=78   # 數字換成 robot.env 的值；下面的 Disable 也在這個終端機執行
     ros2 topic echo /diagnostics | grep -m1 -A1 armed_ids          # 等到印出 value 那一行，最多約 1 秒
     ```

     `armed_ids` 是 driver 還沒確認已停止的馬達 ID（十六進位，例如 `0x0b,0x0c`）：CiA402 模式是還沒以 6041h 確認已關閉的驅動器，MIT 模式是還沒確認收到 FD 的馬達（交付的 IPC 是 vcan，要在 FD 之後收到該馬達的回授才移除）。GUI「進階」→「診斷」頁的「/diagnostics 原始鍵值」表也有這一列，但表格會在馬達 driver（`dexmart/motor_can`）與 IMU driver（`dexmart/hi14_canopen`）兩組資料之間切換，這一列每秒只出現不到 0.5 秒；以終端機為準，看不到這一列不代表是 `none`。GUI 的狀態列與「放掉尚未確認」的提示只表示 driver 已接受放掉的要求，不表示驅動器已關閉。MIT 模式下，轉接板被拔掉或橋接服務停止時，driver 仍能把 FD 寫進 `vcan`，但送不到馬達；所以先確認兩塊轉接板都在：`ls -l /dev/dexmart_usb2can0 /dev/dexmart_usb2can1` 兩個都要列出來，`systemctl is-active dexmart-usb2can@0 dexmart-usb2can@1` 兩行都要是 `active`。不是時按實體急停。
   - `armed_ids` 只包含這次啟動的 driver 啟用過或送過停止命令的馬達。driver 重啟過（包括當機後自動重啟、`systemctl restart`、IPC 重開機），或用 Dexmart HMI 啟用過驅動器時，`none` 不代表已關閉，GUI 的「放掉力矩」也不會對這些關節送命令。這時趁送訊模式還是 `MOTION`，對每個已裝上馬達的關節送 Disable（CiA402 模式 driver 會重送到 6041h 確認已關閉為止；MIT 模式送一次 FD、不確認），再做一次上一步：

     ```bash
     for j in RR_hip RR_thigh RR_calf FR_hip RL_hip RL_thigh RL_calf FL_hip FL_thigh FL_calf; do
       ros2 service call /motor/enable dexmart_msgs/srv/SetMotorEnable "{joint_name: $j, enable: false}" || break
     done
     ```

     每一行回覆都要是 `success=True`，而且 message 以 `Disable; stop owed:`（CiA402 模式）或 `Disable; FD (Exit Motor Mode) sent`（MIT 模式）開頭。其他任何回覆都表示 Disable 沒有送出，包括：message 含 `nothing sent`（driver 還在等某一塊轉接板，兩塊板的關節都沒有送出；回覆裡的「Nothing could have been enabled while waiting」只對這次啟動的 driver 成立）、`未送出` 或 `not sent`；`success=False`；`The passed service type is invalid`；只印出 `waiting for service to become available...` 就停住、幾秒內沒有 `response:`（driver 沒在執行：按 Ctrl+C，迴圈會停止）。這些情況下 `armed_ids` 是 `none` 也不代表已關閉，按實體急停。

     關節清單是交付時狗上裝有馬達的 10 個關節。`FR_calf`（slot 6）在 `motors.json` 已填 6 號，但這顆馬達沒有裝，不要列入（CiA402 模式下對沒有回覆的馬達送 Disable，`armed_ids` 會一直列出 `0x06`）。依 `MOTOR_5_6_SETUP_zh-TW.md` 裝好 5、6 號並填好 `FR_thigh` 的 `motor_id` 後，再加上 `FR_thigh`、`FR_calf`。**送 Disable 會放掉力矩，承重的腿會掉**，先支撐好腿。不在 `motors.json` 裡的馬達、`armed_ids` 一直不是 `none`，或無法確認時，按實體急停。
   - 重啟 driver 只送一次停止命令、不確認，不能用重啟代替這一步（第 8 節第 2 點）。
1. 改設定並重啟：

```bash
sudo nano /etc/dexmart/robot.env      # 改 MOTOR_TX_POLICY 那一行
sudo systemctl restart dexmart-robot  # 重啟 driver；只送一次停止命令，不保證放掉力矩（第 8 節第 2 點）
```

要知道的事：
- 設定存在 IPC 上，重新開機後仍然有效。
- `RX_ONLY` 時 driver 不送任何讀取請求，所以收不到關節回授：CiA402 模式下 GUI 看不到任何關節的角度，包括仍在出力的驅動器（看不到角度不代表沒有關節出力）；MIT 模式下也只有在別的程式讓馬達回覆時才看得到。要看角度請改成 `FD_ONLY`（CiA402 模式只讀取）並開始安全輪詢。
- `MOTION` 只是允許 driver 送命令。開機後馬達不會自己動，仍然要在 GUI 上按住確認才會出力。
- **`MOTION` 模式下，同一個網路上任何 `ROS_DOMAIN_ID` 相同的電腦都能呼叫 `/motor/enable`、`/motor/set_command`、`/motor/e_stop`、`/motor/set_mapping`：讓設定檔中已啟用的關節出力並移動、讓出力中的關節放掉力矩（承重的腿會掉）、解除軟體急停，或修改 IPC 上儲存的關節對應。** ROS 2 預設沒有身分驗證。交付時是 `MOTION`：請使用獨立的網路。網路上有其他人、又長時間不操作機器狗時，可以改成 `FD_ONLY` 或 `RX_ONLY`，要出力時再改回 `MOTION`。取捨：CiA402 模式下 `FD_ONLY`／`RX_ONLY` 送不出停止命令，這時只能靠實體急停。改成 `FD_ONLY`／`RX_ONLY` 後，其他電腦仍能解除軟體急停、修改 IPC 上儲存的關節對應；`FD_ONLY` 的 MIT 模式下還能送 FD 讓關節放掉力矩。

**`RX_ONLY` 不代表整台 IPC 完全不送。** `MOTOR_TX_POLICY` 只限制 driver：

- **USB2CAN 橋接服務自己會送 NMT Pre-operational。** 它不看 `MOTOR_TX_POLICY`：在任何送訊模式下（driver 沒在跑時也一樣），某個通道收到驅動器的 TPDO，就在該通道廣播 NMT Enter Pre-operational（CAN ID `0x000`，資料 `80 00`），每個通道每秒最多一次。CiA402 驅動器每次上電後都會觸發。目的是避免 SOULDE 轉接板在 TPDO 持續送出時漏掉 SDO 回覆。這不是啟用或運動命令。driver 不送 NMT Start，所以 CiA402 驅動器在橋接服務運作時通常已經在 Pre-operational，之後再收到這個廣播時狀態不變；但已啟用（出力中）的 CiA402 驅動器收到它會有什麼反應，沒有實機量測（UNKNOWN）。對同一通道上 MIT 模式驅動器的影響也是 UNKNOWN。有關節出力時，盡量不要讓同一通道上其他驅動器上電或重開。要關掉：在 `/etc/systemd/system/dexmart-usb2can@.service` 的 `ExecStart` 那一行最後加 `--no-auto-preop`，然後 `sudo systemctl daemon-reload`，在 driver 停止、沒有關節出力時 `sudo systemctl restart 'dexmart-usb2can@*'`。`robot.env` 沒有這個設定；重新安裝會蓋回原本的服務檔。關掉後 SDO 讀取可能偶爾失敗。
- **直接寫入 `vcan` 的程式完全繞過送訊模式。** IPC 上任何程式寫進 `vcan01`、`vcan02`、`vcan11`、`vcan12` 的 CAN 幀（例如 `cansend`、`canplayer`、自己寫的腳本），橋接服務都原樣送到馬達。Dexmart HMI 直接連轉接板，同樣不經過 driver。
- 維修用工具：舊版 ROS GUI（`can_control/ros2/gui.py`）經過 driver，受送訊模式限制。`can_control/mit_panel.py` 只能送 FD，`can_control/node6_cli.py` 只接受實體 CAN 介面；兩者在 IPC 的 `vcan` 上都送不出命令，也都不看 `MOTOR_TX_POLICY`。
- 直接寫入 `vcan`（`cansend`、`canplayer`、自己寫的腳本）或用 Dexmart HMI 送命令之前，先把腿支撐好，依第 6 節第 0 步放掉力矩並確認，再停止 driver（`sudo systemctl stop dexmart-robot`），並確認實體急停在手邊。

## 7. 關節設定檔 `config/motors.json`

每個關節一個欄位（slot），共 12 個，名稱是 `{腿}_{關節}`，例如 `RR_hip`。

**交付時各關節的狀態：**

| 腿 | hip／thigh／calf 馬達 ID | 狀態 |
|---|---|---|
| `RR` 右後 | 1／2／3 | 已校準、已啟用 |
| `RL` 左後 | 7／8／9 | 已校準、已啟用 |
| `FL` 左前 | 10／11／12 | 已校準、已啟用 |
| `FR` 右前 | 4／（未裝）／（未裝） | 4 號在匯流排上但未校準、未啟用；5、6 號馬達未安裝。三顆都依 `MOTOR_5_6_SETUP_zh-TW.md` 設定後才能使用 |

「已校準、已啟用」是設定檔的狀態，不代表都在實機驗證過。交付前以 ROS 2 driver 在 CiA402 模式下實際出力過的只有 `FL_calf`（單關節、狗架高、無負載、小角度；見 `VERIFICATION_zh-TW.txt`）；另外 8 個已啟用的關節在 CiA402 模式下沒有出力紀錄。2026-10-16 出力測試之後，驅動器參數又做過一次統一（第 11 節第 8 點），之後沒有出力或承重測試。每個關節第一次出力時，照 5.3 節一次一顆、小角度確認方向。

**限位的座標：** `min_position`、`max_position` 存的是馬達的原始角度 p（rad），不是關節角度。關節角度 q = `direction` × (p − `zero_offset`)。GUI 與 `/motor_status` 顯示的是換算後的 q。用手改限位時要填 p；一般用校準頁寫入，不要手改。

driver 接受一個關節的運動命令前，會檢查下列條件：

- `enabled_in_config` 為 true
- `mapping_confirmed` 為 true（已確認這個欄位對應到哪一顆實體馬達）
- 有 `motor_id`
- 安全限位：`min_position`、`max_position`、`max_velocity`、`max_torque`、`max_kp`、`max_kd` 都有值
- MIT 範圍：`mit_p_max`、`mit_v_max`、`mit_t_max` 都有值（數值必須大於 0，啟動時檢查）
- 馬達有回授、沒有故障鎖存、軟體急停沒有鎖住
- CiA402 模式（預設）另外要有 `direction`、`zero_offset`、`cia402_inc_at_mit_zero`、`cia402_inc_sign`（5.8 節）

缺任何一項，driver 會拒絕命令，GUI 的命令回覆會顯示原因。

**MIT 模式下，`direction`（方向）和 `zero_offset`（零點）不在這份檢查內。** 兩者都空白時，driver 仍然接受命令，角度是馬達的原始角度，沒有套用方向和零點。CiA402 模式下兩者是必要欄位，空白時 Enable 被拒絕。GUI 會把這個關節顯示為「未標定」，不計入整腿出力。要讓關節按 3D 模型的方向動作，必須先用校準頁量出這兩個值。

**`bus`（匯流排）**：填這顆馬達所在的匯流排名字，例如 `FR`，名字要和 `MOTOR_CAN_INTERFACES` 裡的左邊相同。

- 多匯流排設定（`MOTOR_CAN_INTERFACES`）時，有 `motor_id` 而 `bus` 是 `null` 的 slot，driver 會拒絕啟動，journal 出現 `has motor_id … but no bus`。
- 單一匯流排設定（`MOTOR_CAN_INTERFACE`）時，`bus` 為 `null` 可以使用，所有關節走同一條匯流排。

馬達的 CAN ID 要和這個檔案裡該關節的 `motor_id` 相同。ID 不同時，把 `motor_id` 改成馬達實際的 ID（全部匯流排的 `motor_id` 不可重複），然後重啟 driver。要改馬達本身的 ID，用 Dexmart HMI（交付資料夾 `2_馬達工具_mit_hmi/`），改完再更新這裡的 `motor_id`。

重要：
- **IPC 上的那一份才是 driver 實際使用的。** 電腦上的那一份只用來顯示。兩份要保持相同。
- 這些數值要在實機上量測，不可以用猜的或從別台機器複製。例外：PJI106 的 `cia402_inc_at_mit_zero`、`cia402_inc_sign` 可以先填預測值 `90000`／`1`（已量測的 11 顆都符合；新馬達本身未量測，UNVERIFIED），讓 driver 讀得出角度、做校準；但在讓這個關節啟用出力之前，**必須**依 `MOTOR_5_6_SETUP_zh-TW.md` 3.1 節第 3 步讀值確認。
- GUI 校準頁寫出的檔案在**電腦**上，不會自動傳到 IPC。校準後要自己把檔案複製到 IPC 並重啟 driver。
- 本節所有「重啟 driver」都不保證放掉力矩：先支撐好腿，依第 6 節第 0 步放掉力矩並確認，或按實體急停（第 8 節第 2 點）。

## 8. 安全注意事項

1. **實體急停**要在操作者手邊，測試前先確認它有作用。
2. **放掉力矩時關節會掉。** 下列動作都會放掉力矩：按住 1 秒「放掉力矩」、軟體急停（F12）、停止或重啟 driver（只送一次、不保證，見下段）、CiA402 模式下對仍在啟用狀態的驅動器按 Enable（先送 Disable Voltage 再重新啟用，5.3）、某顆回授中斷（MIT 模式超過 0.35 秒；CiA402 模式約 0.15～0.35 秒；GUI 通常接著放掉所有出力中的關節，見 5.3）、驅動器回報故障、MIT 模式的安全輪詢（CiA402 模式的安全輪詢只讀取位置，不放掉力矩）、出力中 driver 重新啟動（含當機後自動重啟）後 GUI 重新連上（關節頁的即時模式下，GUI 對原本出力中的關節送 Disable，5.3）、CiA402 模式下在進階 MIT 頁按住 1 秒「讓這顆出力」（第一筆命令被 driver 拒絕後 GUI 對該關節送 Disable，5.6）、出力中 GUI 的 `/motor/set_command` 呼叫失敗。做這些動作前，確認腿是懸空的或有支撐。Esc **不會**放掉力矩：關節回到零點後繼續出力。

   **driver 放掉力矩要靠送出停止命令。** 停止 driver（`systemctl stop`、重新開機）時，CiA402 模式的 driver 對它啟用過的驅動器送一次 Disable Voltage，不等回覆、不重送；MIT 模式送一次 FD。關機時服務的順序設定成先停 driver、再停橋接服務，讓這個命令還能送出；這些都未在實機驗證。driver 當機、被強制結束、IPC 斷電、USB2CAN 板被拔掉或橋接服務中斷時，什麼都送不出去，驅動器可能停在最後位置繼續出力（UNKNOWN），要用實體急停。driver 自動重啟後不記得之前啟用過哪些驅動器；這時對還在出力的關節按 Enable，會先放掉力矩再重新啟用。所以不要把停止或重啟 driver 當成放掉力矩的方法：先支撐好腿，依第 6 節第 0 步放掉力矩並確認，或按實體急停。

   **筆電或 GUI 斷線（通訊中斷）時，driver 預設不放力**：有出力的腿會保持在最後送出的位置，不會自己放掉。連線恢復後 GUI 會自動回零點（依程式；實機斷線未驗證）；driver 在斷線期間重新啟動時例外：關節頁的即時模式下 GUI 改為放掉力矩（5.3）。要放掉只能按實體急停（切斷馬達電源），或重新連上 GUI 後按住 1 秒「放掉力矩」。

   保持只適用位置控制（關節頁的即時與姿勢模式；進階 MIT 頁 Kp 不小於約 0.12（MIT 編碼的最小刻度 500/4095）時；CiA402 模式一律是位置控制，驅動器停在最後的目標）。保持期間速度與前饋力矩（τ_ff）為 0，靠前饋力矩撐住的關節會下沉。進階 MIT 頁 Kp 小於約 0.12（包括 0）時，斷線超過 0.35 秒 driver 會放掉力矩，關節會掉。

   要改回「0.35 秒沒有新命令就放掉」：把 IPC 上 `~/robot_dog/ros2_ws/src/dexmart_bringup/config/system.yaml` 的 `command_timeout_action` 改成 `release`，重跑送訊防護測試，再重啟 driver（第 10 節）。改成 `release` 後，不只斷線，任何 0.35 秒沒有新命令的情況都會放掉力矩：5.7、5.8 用 `ros2 service call` 送的單筆命令在 0.35 秒後就放掉，不論關節是否已到位（CiA402 以約每秒 10° 移動，5° 約需 0.5 秒），承重的腿會掉。要持續出力，須像 5.7 第 7 步那樣連續送 `/motor_commands`（例如 20 Hz）。
3. **一次一顆。** 每顆馬達單獨測試過之前，不要讓多顆同時出力。
4. **第一次出力用小角度**（5° 以內），確認方向正確再加大。
5. **人和物品離開關節的運動範圍。**
6. 交付時 `MOTOR_TX_POLICY` 是 `MOTION`，開機自動啟動：同一個網路上 `ROS_DOMAIN_ID` 相同的任何電腦都能呼叫 `/motor/enable`、`/motor/set_command`、`/motor/e_stop`、`/motor/set_mapping`：讓設定檔中已啟用的關節出力並移動、讓出力中的關節放掉力矩（承重的腿會掉）、解除軟體急停，或修改 IPC 上儲存的關節對應。使用獨立的網路；網路上有其他人、又長時間不操作時，可以改成 `FD_ONLY` 或 `RX_ONLY`（第 6 節，含取捨）。
7. **按過實體急停或馬達斷電之後：** 確認周圍安全後放開急停、馬達上電；軟體急停有鎖住時按住 1 秒「重設急停」；在「診斷」頁重新開安全輪詢，確認每個關節的角度正常後，再照 5.3 節重新讓關節出力。

## 9. 故障排除

| 現象 | 先檢查 |
|---|---|
| GUI 顯示沒有資料、找不到 driver | (1) 兩台是否在同一個網段：互相 `ping`。(2) `ROS_DOMAIN_ID` 是否相同。(3) driver 是否在執行：IPC 上 `systemctl status dexmart-robot`。(4) 網路是否擋多播：`ping` 通但 GUI 仍找不到時，多半是這個。改用小型專用路由器（見 4.5）。(5) driver 啟動時 IPC 還沒有位址（log 有 `no network address after 120 s`，見 4.5）：`sudo systemctl restart dexmart-robot`（不保證放掉力矩：先支撐好腿，依第 6 節第 0 步放掉力矩並確認，見第 8 節第 2 點） |
| 看得到 IMU，看不到關節角度 | driver 只有在讀取（CiA402）或送出命令（MIT）時才收得到馬達回授。`FD_ONLY` 或 `MOTION` 下按「診斷」頁的「開始安全輪詢」（CiA402 模式只讀取位置；MIT 模式會放掉力矩）；`RX_ONLY` 下看不到 |
| CiA402 模式：診斷頁有回授頻率，但沒有角度 | 這個關節在 `config/motors.json` 缺 `cia402_inc_at_mit_zero` 或 `cia402_inc_sign`。補上（PJI106 的預測值是 `90000` 與 `1`，未量測的新馬達在啟用出力前必須讀值確認，方法見 `MOTOR_5_6_SETUP_zh-TW.md` 3.1、3.2 節），複製到 IPC 並重啟 driver（不保證放掉力矩，先支撐好腿，第 6 節第 0 步） |
| CiA402 模式：某顆沒有回授，或角度固定在約 −180°、推關節不變 | 該馬達驅動器的 `01-11` 不是 `5`（`01-11`＝`6` 時 6041h、6064h 都讀成 0：診斷頁有回授頻率，填了換算欄位後角度固定在約 −180°，推關節也不變；2026-10-16 實測）。用 Dexmart HMI 改成 `5`（見 `MOTOR_5_6_SETUP_zh-TW.md` 3.1 節） |
| 命令回覆 `Enable refused, slot not calibrated for CiA402: missing …` | `missing` 後面列出的欄位沒有值。補齊（見第 7 節與 5.8 節），複製到 IPC 並重啟 driver（不保證放掉力矩，先支撐好腿，第 6 節第 0 步） |
| 命令回覆 `motor fault is latched` 或 `drive reports a fault (statusword bit 3); Enable refused`，或「總表」的狀態是 `FAULT`（CiA402 模式下錯誤碼欄一律顯示 `0 Normal`，關節面板顯示「錯誤碼 0（Normal）・fault」；`0`／`Normal` 不代表沒有故障） | 驅動器回報故障，driver 已放掉這顆的力矩，並拒絕 Enable。(1) 依 4.7 節把轉接板移到電腦，用 Dexmart HMI 連上這顆馬達，在「監視資料」頁的「歷史紀錄（Alarm）」看故障原因並排除。(2) 在 CiA402 頁按 Prepare，再按 Fault reset（HMI 的 Fault reset 未在實機驗證；按了之後故障沒有清除，就把馬達斷電再上電）。通訊逾時故障（alarm 21）要把馬達斷電再上電才能清除。(3) 依 4.7 節第 5、6 步接回 IPC、啟動 driver |
| 執行中某一條腿（或同一塊板的兩條腿）突然全部 `OFFLINE` | 那塊 USB2CAN 板或它的橋接服務斷了。這些關節的回授中斷，driver 會放掉它們，但停止命令可能送不到（第 8 節第 2 點），先確認腿有支撐。其他板的腿不受影響。檢查 `ls -l /dev/dexmart_usb2can*`、`systemctl status dexmart-usb2can@0`（或 `@1`）、USB 線與集線器；接回後服務會自動重啟，再重新開安全輪詢 |
| GUI 狀態列顯示 `backend MOCK` | driver 沒有連馬達：`robot.env` 的 `MOTOR_CAN_INTERFACE` 與 `MOTOR_CAN_INTERFACES` 都是空白（4.3） |
| IMU 頁沒有資料 | (1) IMU 線是否插在 IPC 板載 CAN 接孔。(2) `/etc/dexmart/robot.env` 的 `IMU_CAN_INTERFACE` 是否為 `can0`。(3) IPC 上 `ip -details link show can0`：要 UP、`bitrate 500000`。(4) `candump can0` 看得到 `188`、`288`、`388`、`488`。見 4.3 |
| 按出力後被拒絕 | 看下方命令回覆的文字。常見原因：模式不是 `MOTION`、關節設定不完整、軟體急停鎖住中 |
| driver 沒有啟動 | IPC 上 `journalctl -u dexmart-robot -n 50`。常見原因：`MOTOR_CAN_INTERFACE` 和 `MOTOR_CAN_INTERFACES` 同時有值；`config/motors.json` 有錯（見 `MOTOR_5_6_SETUP_zh-TW.md` 第 8 節）。log 出現 `waiting for CAN interface …`：有一塊轉接板沒有被偵測到，用 `ls -l /dev/dexmart_usb2can*` 看缺哪一塊，再檢查 USB 線與序號（見 4.3）。log 出現 `socketcan backend refused` 或 `fence stamp is stale`（改過 `system.yaml` 或程式之後）：依第 10 節重跑送訊防護測試，通過後 `sudo systemctl restart dexmart-robot` |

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
sudo systemctl restart dexmart-robot  # 重啟 driver（不保證放掉力矩：先支撐好腿，依第 6 節第 0 步）
sudo systemctl disable --now dexmart-robot dexmart-can   # 停用開機自動啟動（同時停掉 driver，不保證放掉力矩：先支撐好腿，依第 6 節第 0 步）
```

## 10. 修改與重建軟體

原始碼在 IPC 與電腦的 `~/robot_dog`（`can_control/` 是 Python 套件，`ros2_ws/src/` 是 ROS 2 套件）。在 IPC 上以 `aaeon` 帳號操作，**不要加 `sudo`**。下面的指令以 IPC（ROS 2 Humble）為例；在 Ubuntu 24.04 或 26.04 的電腦上，把 `/opt/ros/humble` 換成 `/opt/ros/jazzy` 或 `/opt/ros/lyrical`。

**1. 建置 ROS 2 套件**（改了 `ros2_ws/src/` 或 `dexmart_msgs` 時）：

```bash
source /opt/ros/humble/setup.bash
cd ~/robot_dog/ros2_ws && colcon build --symlink-install
```

一定要加 `--symlink-install`：這樣 driver 讀到的設定檔就是 `src/` 裡的那一份，與送訊防護測試檢查的是同一份。

**2. 重跑送訊防護測試**（改了 `system.yaml`、`system.launch.py` 或 `can_control/` 裡的 driver 程式時必做）：

```bash
cd ~/robot_dog && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_tx_policy_fence.py -q
```

全部通過時，測試會寫下「通過紀錄」（存在 `~/.local/state/dexmart/`，所以要用執行 driver 的同一個帳號跑）。driver 連實體 CAN 前會比對這份紀錄與目前的檔案；檔案改過而沒有重跑時，driver 拒絕啟動（`fence stamp is stale`）。

**3. 完整離線測試**（選用，15–30 分鐘，模擬環境，不碰 CAN）：

```bash
source /opt/ros/humble/setup.bash && source ~/robot_dog/ros2_ws/install/setup.bash
cd ~/robot_dog && QT_QPA_PLATFORM=offscreen PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest tests -q
```

**4. 重啟 driver：** `sudo systemctl restart dexmart-robot`（不保證放掉力矩：先支撐好腿，依第 6 節第 0 步放掉力矩並確認，見第 8 節第 2 點）。

自己寫 ROS 2 程式時，先 `source ~/robot_dog/ros2_ws/install/setup.bash`，就能使用 `dexmart_msgs` 的訊息與 service；介面規則見報告《軟體套件清單與系統架構說明》3.3～3.5 節。

## 11. 已知限制與未驗證項目

交付前每一項的驗證結果見交付資料夾的 `VERIFICATION_zh-TW.txt`（「未驗證」一節）。下面用使用者的角度整理。

**已知限制**

1. **馬達 ID 只支援 1–15。** ID 大於 15 時 MIT 回授的編碼原廠文件不明，兩種模式都限制在 1–15。
2. **關節限位來自手推。** 限位是校準時用手把關節推到兩端讀到的位置，不是機構設計值；兩端是否是機構的硬擋塊未確認（另有一顆馬達在台架上某些位置會卡住，原因 UNKNOWN）。例外：`RR_calf` 的下限 −2.9 與 `FL_calf` 的上限 2.9 不是手推到的端點，是 GUI 把端點截在 MIT 可回報範圍（±3.2 rad）內 0.3 rad 的值，那一端少一段行程；MIT 模式下關節超出 ±3.2 rad 時，回授位置是繞回還是停在邊界 UNKNOWN（CiA402 模式讀 6064h，不受此範圍限制）。9 個已啟用關節是 2026-10-14 在 MIT 模式下用校準頁三次擷取校準的，零點是操作者把 3D 模型拖到與實際的腿一致後讀出的角度（人工觀察），沒有外部角度量測。不要用高速或高增益去撞限位。
3. **MIT 模式的停止命令沒有自動送出（未解決）。** 2026-10-01 台架測試時，最後一個 MIT 命令之後 driver 沒有自動送出 FD（放掉力矩的命令）；19 秒後操作者停止 driver，FD 才由關機程序送出（當時的設定是命令超過 0.35 秒沒有更新就送 FD 放掉力矩，這次應送而沒有送。現行預設 `command_timeout_action` 為 `hold`：停送命令後關節保持在最後位置出力、不送 FD，是設計行為，不是這個問題；這個問題影響的是應該送 FD 的情況，例如 `release` 設定、回授中斷、急停）。這段時間馬達可能維持最後的命令出力；若未停止 driver 會持續多久 UNKNOWN，原因 UNKNOWN。之後程式加了補送機制；2026-10-05 用單顆馬達重測 3 次沒有再發生，多顆同時出力沒有測過。使用 MIT 模式時，不要依賴軟體放掉力矩，以實體急停為準。CiA402 模式的停止走不同的程式路徑，沒有觀察到這個現象，也沒有做對應的測試。
4. **CiA402 軟體停止的範圍與回覆。** 軟體急停只對目前這個 driver 啟用的關節送命令（5.4）。命令回覆 `no stop owed by this node: … or this node never enabled it` 表示 driver 沒有送停止命令：那個驅動器如果仍在出力，用實體急停。回覆 `stop owed: … queued and re-sent every 0.1 s …` 表示停止命令還在處理（driver 每 0.1 秒重送，直到驅動器回報已關閉），GUI 會以「成功」的樣式顯示。要確認驅動器已關閉，依第 6 節第 0 步看 `armed_ids`；狀態列、「放掉尚未確認」的提示與日誌的「driver 已接受放掉」只表示 driver 已接受放掉的要求（`/motor_status` 的 `requested_enable`），不表示驅動器已關閉。「診斷」頁的 /diagnostics 表格只顯示最新一筆資料，馬達 driver 那一組（含 `armed_ids`）與 IMU driver 那一組輪流出現。這版不修改程式。
5. **姿勢模式的回覆顯示**（只在啟動 GUI 時加 `--allow-pose-ros` 連實機才會遇到）。按 F12 或「放掉力矩」後，driver 若回覆停止命令沒有送出（回覆原文含 `FD 未送出` 或 `Disable not sent`，例如 CAN 匯流排還沒就緒），姿勢模式仍以「成功」的樣式顯示，也不會出現「放掉尚未確認」的提示。GUI 仍會每 0.5 秒重送 Disable，直到 driver 狀態顯示已放掉。請以回覆原文與狀態列為準，必要時按實體急停。單顆即時模式沒有這個問題。這版不修改程式。
6. **CiA402 模式下部分 driver 回覆的英文原文寫 FD**：安全輪詢回覆 `…; FD only.`，掃描馬達回覆 `FD-only discovery …`。CiA402 模式實際只送 SDO 讀取，以本說明書為準。
7. **IMU 軸向是暫定的**，安裝方向未量測（5.5）。
8. **驅動器參數在出力測試之後改過。** 2026-10-16 所有出力測試之後，交付前統一了 10 顆驅動器的參數（寫入 EEP 並重新上電：3 號改 7 項、9 號與 2 號各改 1 項）。改完後沒有出力、也沒有承重測試。內容見 `MOTOR_5_6_SETUP_zh-TW.md` 3.4 節。
9. **IPC 的時間。** IPC 開機後若沒有網路對時（NTP），系統時間是錯的（交付前實測曾顯示錯誤的日期）；IPC 的硬體時鐘斷電後能否保住時間是 UNKNOWN。`/imu/data` 的時間戳是 IPC 收到 IMU CAN 幀的時間；`/joint_states` 是 IPC 收到最新一筆馬達回授的時間（CiA402 模式是讀到位置回覆的時間，不是驅動器取樣的時間）。這些時間戳只能用來比較先後與間隔，不能當成真實的日期時間；完成對時的那一刻會跳一次。GUI 判斷資料新不新鮮用的是電腦自己的時鐘，不受影響。IMU 與關節時間對齊的實測是舊的接法（MIT 模式、gs_usb 轉接頭），目前的接法未重測。
10. **發佈頻率。** `/joint_states` 與 `/motor_status` 的設定值是 50 Hz，CiA402 模式下實際較低。交付的 IPC（安裝的是 `itri-delivery-20261014-32-gfd0c885-20261016`，10 顆在線、沒有關節出力）實測 `/motor_status`：安全輪詢開啟約 13 Hz，關閉約 42 Hz；本版安裝後沒有重測（driver 行為與該版相同）。`/joint_states` 只包含 0.35 秒內有新回授的關節，安全輪詢關閉、也沒有關節出力時沒有資料；velocity、effort 是 NaN。關節出力中、多顆馬達不在線時的頻率未量測。
11. **網路**：不能用網路線直接接 IPC；擋多播的網路只能換專用路由器（第 3 節）。

**未在實機驗證的使用方式**（交付前沒有驗證過，第一次使用時一次一顆、小角度，實體急停在手邊）

- GUI 經網路連 IPC 上的 driver 出力（CiA402 模式與本版沒有做過；2026-10-14 曾以前一次交付的版本 `itri-delivery-20261014`（提交碼 `7b14341`）在 MIT 模式下試動，只有口述）；GUI 的回零點（Esc 與自動回零點，包括在對話框與輸入框按 Esc）、整腿出力、姿勢模式；GUI 的 F12 與「放掉力矩」在 CiA402 模式下的行為。
- CiA402 模式下對已在啟用狀態的驅動器按 Enable（先放掉力矩再重新啟用，5.3）。
- GUI 或網路斷線時 driver 保持出力（`hold`）、連線恢復後自動回零點，以及 driver 在斷線期間重新啟動時 GUI 改為放掉力矩（關節頁的即時模式，5.3）；姿勢模式下 driver 重新啟動後的行為。
- IPC 機身網路孔經有 DHCP 的路由器以網路線連 GUI；Ubuntu 24.04 電腦與 IPC 互通（26.04 的情況見 4.2 節）。
- 用 Dexmart HMI 的 Fault reset 清除驅動器故障（第 9 節）。
- 以 5000 inc/s 規劃速度出力；本版安裝後在 IPC 上讓馬達出力。
- 多個關節同時以 CiA402 出力；關節承重時出力與急停。
- 回授中斷、停止 driver、關機時送出的停止命令與所需時間；Quick stop 後 1 秒是否足夠讓負載停下。
- 本版的 MIT 模式。
- 本交付的 IPC 安裝包與電腦安裝包的安裝（含 Windows 的 `1_setup.bat`）；前一版的電腦安裝包也沒有在實體電腦上安裝過。
- 設定檔中有多顆馬達同時不回應時的狀態更新間隔。
