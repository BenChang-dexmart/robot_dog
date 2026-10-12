# DEXMART 四足機器人軟體：安裝與操作說明書

版本：草稿 2026-10-11（安裝包版本見檔名與安裝後的 `INSTALL_REPORT.txt`）

本文給第一次接觸這套軟體的人看。讀完應該能做到：把軟體裝到 IPC 和電腦上、開啟操作介面、讓一個關節轉動、遇到問題知道先看哪裡。

每一項的驗證狀態寫在 [第 10 節](#10-驗證狀態)。沒有在實機驗證過的項目，本文不會寫成「可以用」。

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
| `*.MANIFEST.txt` | 安裝包內全部套件與版本 | 參考用 |
| `*.run.sha256` | 檢查檔案有沒有損壞：`sha256sum -c <檔名>.run.sha256` | 參考用 |
| 本說明書 | 安裝後也在 `~/robot_dog/docs/manual/` | |

需不需要網路：

- IPC、Ubuntu 22.04 的電腦：**不需要**，所有套件都在安裝包裡。
- Ubuntu 24.04、26.04 的電腦：**需要**，安裝包會從網路下載對應版本的套件。
- Windows 11：第一次安裝 WSL 和 Ubuntu 22.04 需要網路，之後的安裝不需要。

## 3. 系統需求

### IPC

| 項目 | 需求 |
|---|---|
| 機型 | NVIDIA Jetson（已用於 AAEON BOXER-8652AI 與 Orin NX 16GB 兩台） |
| 系統 | L4T R36.4.4（JetPack 6.2.1）、Ubuntu 22.04、kernel `5.15.148-tegra` |
| 磁碟 | 家目錄至少 4 GB 可用（複製安裝包之前） |
| CAN | gs_usb 相容的 USB CAN 轉接頭：馬達 1 個（1 Mbps）。有接 IMU 時再加 1 個（500 kbps） |

kernel 版本不是 `5.15.148-tegra` 時安裝包會停止，不會安裝。

**不要在 IPC 上執行 `sudo apt upgrade`。** 這會覆蓋廠商的 kernel 與開機檔。

### 電腦

| 項目 | 需求 |
|---|---|
| 系統 | Ubuntu 22.04（x86_64）：離線安裝。Ubuntu 24.04、26.04：同一個安裝包，改為線上安裝（需要網路）。Windows 11：用 WSL2 裡的 Ubuntu 22.04。見 4.2 |
| 磁碟 | 家目錄至少 5 GB 可用（複製安裝包之前） |
| 顯示 | 最小解析度 1280×720；3D 畫面需要 OpenGL |

### 網路

- 電腦和 IPC 接在同一個網段（同一台交換器或同一個 Wi-Fi）。
- 網路要允許多播（multicast）。有些公司網路會擋，擋掉時 GUI 找不到 driver，見 [第 9 節](#9-故障排除)。
- 要讓馬達出力時建議用有線網路。Wi-Fi 延遲對出力的影響還沒有長時間量過。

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
6. 檢查兩個設定檔（見 4.3），然後重新開機。

安裝包做的事：安裝 ROS 2 與相依套件、安裝 Python 套件、把軟體放到 `~/robot_dog`、建置、編譯並安裝 `gs_usb` 驅動、設定開機自動啟動、執行自我檢查。它**不會啟動 driver，也不會送任何 CAN 訊號**。

如果 `~/robot_dog` 已經存在：
- 舊的資料夾會改名成 `~/robot_dog.prev-<日期時間>` 保留。
- 舊的 `config/motors.json`（各關節的限位、方向、零點）會**保留沿用**。安裝包內的版本另存為 `config/motors.json.bundle-<版本>`。要出力前請比對兩份。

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

**CAN 轉接頭不用分哪一顆。** 兩顆 gs_usb 轉接頭可以任意接馬達或 IMU，也可以插任何 USB 孔。IPC 開機時（`dexmart-can` 服務）會聽每顆轉接頭上的資料：聽得到 IMU 資料的那顆命名為 `can_imu`，另一顆命名為 `can_motor`。這個判斷只接收、不發送。

- 有接 IMU 時，IMU 要先上電，否則分不出兩顆轉接頭，服務會停下。原因用 `journalctl -u dexmart-can -n 20` 看。
- 開機後才拔插轉接頭，要重新啟動：`sudo systemctl restart dexmart-can dexmart-robot`。重新啟動會讓馬達釋放力矩，先確認沒有關節在撐重量。
- 查哪顆轉接頭拿到哪個名稱：`journalctl -u dexmart-can -n 20`（會列出序號）。

**`/etc/dexmart/robot.env`**：driver 的設定。

| 設定 | 預設 | 說明 |
|---|---|---|
| `MOTOR_CAN_INTERFACE` | `can_motor` | 馬達的 CAN 介面。留空時馬達 driver 用模擬後端 |
| `IMU_CAN_INTERFACE` | `can_imu` | IMU 的 CAN 介面。**沒有接 IMU 時留空**：IMU driver 不啟動，GUI 的 IMU 頁沒有資料 |
| `MOTOR_TX_POLICY` | `RX_ONLY` | 見 [第 6 節](#6-三種送訊模式) |
| `ROS_DOMAIN_ID` | `78` | 要和電腦端相同 |
| `DEXMART_ROOT` | `/home/<帳號>/robot_dog` | 軟體位置 |

改完設定要重啟：`sudo systemctl restart dexmart-can dexmart-robot`。

### 4.4 安裝包的選項

| 選項 | 作用 |
|---|---|
| `--list` | 只列出安裝包內的套件清單 |
| `--yes` | 不詢問，直接安裝系統套件 |
| `--dest <資料夾>` | 改裝到別的位置（預設 `~/robot_dog`） |
| `--full-tests` | 結束時跑完整離線測試（15–30 分鐘） |
| `--skip-tests` | 結束時不跑測試 |
| `--no-autostart` | （IPC）不設定開機自動啟動 |
| `--online` | （電腦）在 Ubuntu 22.04 上也改用線上安裝 |

## 5. 日常操作

### 5.1 開機到看到狀態

1. 機器狗與 IPC 上電。driver 會自動啟動，預設是只收不送（`RX_ONLY`）。
2. 在電腦上開 GUI。Ubuntu：點桌面或應用程式選單的「Dexmart 操作介面」（英文介面顯示 `Dexmart GUI`；第一次可能要按右鍵選「允許啟動」），或在終端機執行下面這行。Windows：點兩下 `2_start_gui.bat`。
   ```bash
   ~/robot_dog/deploy/pc/dexmart_gui.sh
   ```
   `ROS_DOMAIN_ID` 不是 78 時把它當第一個參數，例如 `dexmart_gui.sh 42`。
3. 視窗要 10–30 秒才出現（載入 3D 模型）。
4. 上方顯示「系統正常」代表 GUI 已經收到 driver 的狀態。

先不接機器狗、只想熟悉介面（Ubuntu 的圖示是「Dexmart 操作介面（模擬）」，Windows 是 `3_start_gui_mock.bat`）：

```bash
~/robot_dog/deploy/pc/dexmart_gui.sh --mock
```

這是 GUI 內建的模擬機器狗，不經過網路，也不碰 CAN。畫面右下角會標示 `MOCK`。

### 5.2 畫面說明

![主畫面](img/01_main_preview.png)

| 位置 | 內容 |
|---|---|
| 左側 | 「關節」：主畫面。「IMU」：姿態與慣性量測。「進階」：展開其餘五頁 |
| 上方 | 目前模式、系統狀態、「釋放 Esc」、「軟體急停 F12」 |
| 中間 | 3D 模型。可以直接拖曳關節設定目標角度 |
| 右側 | 選中的關節：實際角度、目標角度、拉桿、出力按鈕 |
| 下方 | 命令回覆：driver 對最近一筆命令的回答 |

換頁時 GUI 會自動放掉所有出力並回到預覽。

### 5.3 讓一個關節轉動

前提：driver 是 `MOTION` 模式（[第 6 節](#6-三種送訊模式)），而且該關節已經完成設定（[第 7 節](#7-關節設定檔-configmotorsjson)）。

1. 在右側「選中關節」選一個關節，或直接點 3D 模型上的關節。
2. 按工具列的「即時」。確認對話框要按住 1 秒。畫面出現橘色框，表示進入即時模式，但還沒有出力。

   ![即時模式，尚未出力](img/02_live_not_powered.png)

3. 按住「按住 1 秒：讓 <關節> 出力」。馬達開始出力，並保持在目前的位置（不會跳動）。
4. 拖曳 3D 模型上的關節，或移動拉桿後按「送出目標（限速跟上）」。關節以每秒最多 15° 的速度移動到目標。

   ![出力中](img/03_live_holding.png)

5. 結束：按 **Esc**（放掉全部），或按「放這顆」（只放選中的關節）。

注意：
- 目標超過限位時，只會走到限位邊界。
- 「按住 1 秒：整腿出力」會同時讓一條腿的多顆馬達出力。每顆都單獨測試過之前不要使用。
- 出力中如果 GUI 與 driver 之間的通訊中斷，driver 會在 0.35 秒內自己放掉力矩。這是保護機制，但關節會掉下來。

### 5.4 停止

| 動作 | 效果 |
|---|---|
| **Esc** 或「釋放」 | 放掉所有出力，回到預覽 |
| **F12** 或「軟體急停」 | 鎖住 driver：拒絕所有出力與命令，直到按住「重設急停」1 秒 |
| 關閉視窗、終端機按 Ctrl-C | 先放掉出力再關閉 |

![軟體急停](img/04_estop.png)

**軟體急停不是實體急停。** 它依賴電腦、網路、IPC 都正常運作。現場必須另外有能直接切斷馬達電源的實體急停，並且操作者伸手可及。

### 5.5 IMU 頁

![IMU 頁](img/05_imu.png)

顯示姿態（roll／pitch／yaw）、角速度、線加速度的數值與 10 秒曲線。畫面標示「軸向暫定」：IMU 的安裝方向尚未驗證，軸的順序與正負號是假設值。

### 5.6 進階選單

按左側「進階」展開五個頁面，再按一次收起。

![進階選單展開，診斷頁](img/06_advanced_diag.png)

| 頁面 | 用途 |
|---|---|
| 總表 | 12 個關節的狀態一覽 |
| 診斷 | 匯流排狀態、通訊時間、每顆馬達的回授頻率；「安全輪詢」 |
| 校準 | 用手推動關節，量出方向、零點、限位 |
| MIT | 直接設定 MIT 模式的五個參數（位置、速度、Kp、Kd、力矩） |
| 日誌 | 這次操作的每一個動作與 driver 的回覆 |

操作日誌同時存在電腦的 `~/dexmart_hmi_logs/`，每天一個檔。

診斷頁的「開始安全輪詢（送 FD）」會讓馬達放掉力矩。按之前確認沒有馬達在撐重量。

## 6. 三種送訊模式

driver 能不能送訊號給馬達，由 IPC 上 `/etc/dexmart/robot.env` 的 `MOTOR_TX_POLICY` 決定。

| 模式 | driver 的行為 | 用途 |
|---|---|---|
| `RX_ONLY` | 只接收，完全不送 | 預設。觀察匯流排、確認接線 |
| `FD_ONLY` | 只送「退出馬達模式」這一種訊號 | 取得馬達回授（安全輪詢）。**會放掉力矩** |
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
- **設成 `MOTION` 之後，同一個網路上任何 `ROS_DOMAIN_ID` 相同的電腦都能讓馬達出力。** ROS 2 預設沒有身分驗證。建議不使用時改回 `RX_ONLY`，並使用獨立的網路。

## 7. 關節設定檔 `config/motors.json`

每個關節一個欄位（slot），共 12 個，名稱是 `{腿}_{關節}`，例如 `RR_hip`。

driver 只接受符合下列條件的關節的運動命令：

- `enabled_in_config` 為 true
- `mapping_confirmed` 為 true（已確認這個欄位對應到哪一顆實體馬達）
- 有限位：`min_position`、`max_position`、`max_velocity`、`max_torque`
- 有 `direction`（方向）和 `zero_offset`（零點）

缺任何一項，driver 會拒絕命令，GUI 的命令回覆會顯示原因。

**只接一隻腿時**：GUI 仍列出 12 個關節，沒有接的 9 個不會有回授，這是正常的。馬達的 CAN ID 要和這個檔案裡該關節的 `motor_id` 相同；ID 不同時，用另外提供的 Dexmart HMI（`mit_hmi`）改馬達的 ID，或改這個檔案的 `motor_id` 後重啟 driver。

重要：
- **IPC 上的那一份才是 driver 實際使用的。** 電腦上的那一份只用來顯示。兩份要保持相同。
- 這些數值要在實機上量測，不可以用猜的或從別台機器複製。
- GUI 校準頁寫出的檔案在**電腦**上，不會自動傳到 IPC。校準後要自己把檔案複製到 IPC 並重啟 driver。

## 8. 安全注意事項

1. **實體急停**要在操作者手邊，測試前先確認它有作用。
2. **放掉力矩時關節會掉。** 下列動作都會放掉力矩：按 Esc、軟體急停、停止或重啟 driver、安全輪詢、通訊中斷超過 0.35 秒。做這些動作前，確認腿是懸空的或有支撐。
3. **一次一顆。** 每顆馬達單獨測試過之前，不要讓多顆同時出力。
4. **第一次出力用小角度**（5° 以內），確認方向正確再加大。
5. **人和物品離開關節的運動範圍。**
6. 不使用時把 `MOTOR_TX_POLICY` 改回 `RX_ONLY`。

## 9. 故障排除

| 現象 | 先檢查 |
|---|---|
| GUI 顯示沒有資料、找不到 driver | (1) 兩台是否在同一個網段：互相 `ping`。(2) `ROS_DOMAIN_ID` 是否相同。(3) driver 是否在執行：IPC 上 `systemctl status dexmart-robot`。(4) 網路是否擋多播 |
| 看得到 IMU，看不到關節角度 | `RX_ONLY` 下沒有運轉的馬達不會回報。這是正常的 |
| IMU 頁沒有資料 | `IMU_CAN_INTERFACE` 留空時 IMU driver 不啟動，這是正常的。有接 IMU 就填介面名稱再重啟 |
| 按出力後被拒絕 | 看下方命令回覆的文字。常見原因：模式不是 `MOTION`、關節設定不完整、軟體急停鎖住中 |
| driver 沒有啟動 | IPC 上 `journalctl -u dexmart-robot -n 50` |
| 沒有 `can_motor`／`can_imu` 介面 | (1) 轉接頭是否插上。(2) `lsmod \| grep gs_usb`。(3) `journalctl -u dexmart-can -n 20` 看原因；有接 IMU 時 IMU 要先上電 |
| CAN 狀態是 `ERROR-PASSIVE` 或 `BUS-OFF` | 檢查接線、終端電阻、鮑率。馬達 1 Mbps，IMU 500 kbps，不能接在同一條線上 |
| GUI 視窗開不起來 | 終端機上的錯誤訊息。先試 `dexmart_gui.sh --mock` 確認是不是網路問題 |
| 3D 畫面沒出現 | GUI 會改用沒有 3D 的畫面並顯示原因，其他功能仍可使用 |
| 安裝時顯示 checksum mismatch | 檔案複製時損壞，重新複製 `.run` 檔 |

![driver 離線時的畫面](img/07_offline.png)

IPC 上常用的指令：

```bash
systemctl status dexmart-robot        # driver 狀態
journalctl -u dexmart-robot -f        # 即時 log
ip -details link show can_motor       # CAN 介面狀態
sudo systemctl restart dexmart-robot  # 重啟 driver（馬達會放掉力矩）
sudo systemctl disable --now dexmart-robot dexmart-can   # 停用開機自動啟動
```

## 10. 驗證狀態

三種類別分開列：**實機**（在真的硬體上執行過）、**離線**（模擬或沙箱，不是硬體驗證）、**未驗證**。

| 項目 | 狀態 |
|---|---|
| IPC 上 driver 建置、IMU 50 Hz、馬達回授（`FD_ONLY`） | 實機，2026-10-08，AAEON 那一台 |
| 第二台 IPC（Orin NX）接上 CAN 轉接頭後的任何功能 | 未驗證 |
| 電腦安裝包在 Ubuntu 22.04 上離線安裝 | 離線：無網路的 Ubuntu 22.04 沙箱，2026-10-10。安裝完成、整套離線測試 669 項通過、GUI 模擬模式可啟動。沒有在實體電腦上裝過 |
| IPC 安裝包 | 未驗證：只建好檔案，沒有在 IPC 上執行過 |
| 精簡後的 GUI（關節／IMU／進階） | 離線：模擬機器狗 |
| 線上安裝，Ubuntu 24.04（Jazzy） | 離線沙箱＋網路，2026-10-11：`RESULT: PASS`；和 Humble 的模擬 driver 互通（topic、急停、Enable／Disable）。未在實體電腦安裝 |
| 線上安裝，Ubuntu 26.04（Lyrical） | 離線沙箱＋網路，2026-10-11：`RESULT: PASS`。GUI 套件用 apt（`python3-pyside6.*`、`python3-vtk9`）。未在實體電腦用安裝包安裝 |
| 電腦安裝包裝在 Windows 11 WSL2（Ubuntu 22.04.5） | 人工觀察，2026-10-11，一台筆電：`RESULT: PASS`；GUI 模擬模式可顯示（做了 `Win + ↑` 和 `wsl --update` 之後；未分辨哪一項必要）；模擬 driver 的 topic 在兩個方向都經區網收到。GUI 連 IPC、service 呼叫未驗證 |
| 電腦上的 GUI 經網路控制 IPC 上的 driver | 未驗證。離線只測過：同一台機器上，ROS 2 Lyrical 的程式對 Humble 的模擬 driver 做急停與出力的 service 往返，有回覆 |
| 用 GUI 讓 IPC 上的馬達出力（`MOTION`） | 未驗證 |
| Wi-Fi 下出力的延遲 | 未驗證 |
| IMU 軸向 | 未驗證（畫面標示「暫定」） |
| DingLAB USB2CAN 轉接頭 | 不支援控制：目前只能接收 |
| Windows 電腦 | 尚未提供 |

## 11. 套件列表

完整清單（含所有相依套件與版本）在隨安裝包附上的 `MANIFEST.txt`，也可以用 `bash dexmart-*.run --list` 列出。IPC 包共 506 個系統套件，電腦包共 553 個。下面是直接指定安裝的套件。

### 11.1 IPC（Ubuntu 22.04 arm64）

系統套件（apt）：

| 套件 | 版本 | 用途 |
|---|---|---|
| `ros-humble-ros-base` | 0.10.0-1jammy.20260910.003535 | ROS 2 Humble |
| `python3-colcon-common-extensions` | 0.3.0-100 | 建置工具 |
| `python3-pip` | 22.0.2+dfsg-1ubuntu0.7 | Python 套件安裝 |
| `build-essential` | 12.9ubuntu3 | 編譯器 |
| `cmake` | 3.22.1-1ubuntu1.22.04.2 | 建置工具 |
| `can-utils` | 2020.11.0-1 | CAN 檢查工具（`candump` 等） |

Python 套件（pip）：

| 套件 | 版本 |
|---|---|
| `python-can` | 4.6.1 |
| `gs_usb` | 0.3.1 |
| `pyusb` | 1.3.1 |
| `wrapt` | 1.17.3 |
| `packaging` | 26.3 |
| `typing_extensions` | 4.16.0 |
| `pytest` | 9.1.1 |
| `pluggy` | 1.6.0 |
| `iniconfig` | 2.3.1 |
| `pygments` | 2.21.0 |
| `exceptiongroup` | 1.3.1 |
| `tomli` | 2.5.0 |

kernel 模組：`gs_usb`，原始碼取自 Linux v5.15.148，安裝時在 IPC 上編譯。

### 11.2 電腦（Ubuntu 22.04 x86_64）

系統套件（apt）：

| 套件 | 版本 | 用途 |
|---|---|---|
| `ros-humble-ros-base` | 0.10.0-1jammy.20260908.101203 | ROS 2 Humble |
| `python3-colcon-common-extensions` | 0.3.0-100 | 建置工具 |
| `python3-pip` | 22.0.2+dfsg-1ubuntu0.7 | Python 套件安裝 |
| `build-essential` | 12.9ubuntu3 | 編譯器 |
| `cmake` | 3.22.1-1ubuntu1.22.04.2 | 建置工具 |
| `libxcb-cursor0` 等 9 個 `libxcb*`、`libxkbcommon-x11-0` | 見 `MANIFEST.txt` | Qt 視窗系統 |
| `libegl1`、`libgl1`、`libopengl0`、`libxrender1` | 1.4.0-1 等 | OpenGL（3D 畫面） |
| `libfontconfig1`、`libdbus-1-3` | 見 `MANIFEST.txt` | Qt 執行時需要 |
| `fonts-noto-cjk` | 1:20220127+repack1-1 | 中文字型 |

Python 套件（pip）：IPC 的 12 個全部，再加上：

| 套件 | 版本 | 說明 |
|---|---|---|
| `PySide6-Essentials` | 6.9.3 | GUI 框架。固定在這一版：6.12.0 在 Ubuntu 22.04 上測試時會當掉 |
| `shiboken6` | 6.9.3 | PySide6 的相依套件 |
| `vtk` | 9.5.2 | 3D 畫面 |

`numpy` 使用系統套件 `python3-numpy` 1.21.5（ROS 2 Humble 以這一版建置），不另外用 pip 安裝。
