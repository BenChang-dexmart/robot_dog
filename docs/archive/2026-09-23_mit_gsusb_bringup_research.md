# MIT / gs_usb 實機讀值與 bring-up 紀錄

> **封存的歷史協定與 bench 研究（2026-09-23）。** 本文保留舊 CANopen/SDO、UART 匯出與 MIT 相容性研究作為來源紀錄；不是新架構、可直接照做的 bring-up procedure 或硬體操作授權。結論只適用於文中所列單顆 Node 6 與當時裝置，不能外推至 12 顆 PJI106 或 Robot ROS 2 runtime。最新範圍與停止條件以 [`PROJECT_PLAN.md`](../PROJECT_PLAN.md) 為準。

日期：2026-09-23（Asia/Taipei）。本紀錄包含文件核對、實機 listen-only RX 與 CANopen SDO 唯讀參數讀取。沒有寫入驅動器參數，也沒有送 MIT Enable／Disable 或運動控制幀。

## 1. 證據與範圍

### 2026-09-23 Node 6 唯讀 preflight 增補

[完整 SDO TX／RX JSONL](../evidence/2026-09-23_node6_sdo_preflight.jsonl) 讀回同一裝置 `01-OMS2C-N015RE`、HW `02`、FW `OMS2MD1V100b 2026070210T11`。`01-11=0`；`01-29=9`、`01-30=1`（減速比 9）；`01-31=910`（依 MIT v7 單位為 0.910 Nm/A）；`07-23=32`、`07-24=0`、`07-25=600`。依 MIT v7 的 0.1 單位及 0 值預設規則，P/V/T 量化範圍分別為 ±3.2 rad、±65 rad/s、±60 Nm。這些是編解碼範圍，不能視作可安全輸出的力矩或位置。`09-19=6`、`09-22=4`、`09-32=1` 再次符合 Node 6／1 Mbps／CAN。

現有 A_HMI `OMS2MD1_V0100_Note_CH.mdi2` 將 `01-11` 上限列為 5，把 `01-29/30/31` 與 `07-23/24/25` 列為保留；同目錄 OMS1MD1 V0101 的 MIT 欄位屬不同型號，不能證明此 OMS2 韌體支援。Dexmart [公開 OMS2 產品頁](https://www.dexmart.com.tw/zh-sj)列有 Joint Torque／Impedance 等模式，但沒有此確切韌體 raw MIT 01-11=6 的切換及讀回程序。故本輪不改寫 01-11，也不送 Enable／Disable 或運動。介面已恢復 DOWN／listen-only。

後續取得的 [A_HMI UART 匯出表 `106.PELB`](../evidence/106.PELB) 共 384 筆參數，`01-11` 數值／預設／最大／最小／RAM=`0/6/6/0/0`；`07-23/24/25` 數值與 RAM=`32/0/600`；`01-29/30/31=9/1/910`；`09-19/22/32=6/4/1`。這些即時值與 CAN SDO preflight 相符，且 A_HMI 匯出表的 `01-11` 最大值為 6。它是正面線索，但與 bundled `.mdi2` 的最大值 5 不一致；尚未證明精確韌體會接受／執行 mode 6，也未取得切換、重上電及讀回程序。因此 Gate 7 仍停在不寫參數、不送特殊命令。

第一階段目標是 Node 6、raw OMX MIT 控制面板、無 ROS2。最終 12 顆、4 腳 × 3 關節，PySide6 GUI，motor key 為 `(bus_id, motor_id)`。CANopen 手冊、PJI106 規格和前工程師程式只作協議／硬體參考；本專案不移植 CANopen MultiDrive 或 CiA402 控制流程。遠端方式、bus 數量、實際節點分配、關節方向、機械限制及群組故障範圍尚未定案。

來源（頁碼皆為 PDF 實際頁碼）：

- [OMX MIT Mode v7](../../../tech%20file/OMX%20MIT%20Mode-v7-20260611.pdf)：p.4 命令與 ID；p.5–6 packing／範例；p.7–8 feedback／錯誤；p.9 控制律；p.10 多節點；p.11 參數。
- [PJI106 / OMS2](../../../tech%20file/PJI106-T10R9N-DE-NB-CN-FS-A0_20260507.pdf)：p.1 馬達圖面；p.2 初版規格聲明；p.3 電氣與通訊；p.5 接頭／終端電阻。內頁 OMS2 頁碼比 PDF 頁碼少 1。
- [Dexmart 公開 OMS2 產品頁](https://www.dexmart.com.tw/sj)：系列層級列出 Speed、Position、Torque、Joint Torque、Impedance；通訊依型號可為 CANopen CiA301 或 EtherCAT DS402。這是系列概覽，未對應到本機讀得的硬體版／韌體版。
- [DEXMART CANopen 說明 v8 PDF](../../../tech%20file/DEXMART%20CANopen%20說明-v8-20260115.pdf)（[可搜尋文字版](../../../tech%20file/parsed/DEXMART%20CANopen%20說明-v8-20260115.md)）：只作文件背景；其中 §17.11／§17.12 是 CANopen/CiA402 路徑，不納入本專案 raw OMX MIT 控制器。
- [達妙手冊](../../../tech%20file/damiao_usb-can.pdf)：p.3 CH340/341；p.5 serial 921600；p.6 CAN 預設 1000 kbps。此路徑暫緩。
- 前工程師工具：`../../UART&CAN(WINDOWS)/測試快速設定/`。已靜態檢視 Python 與 Blockly HTML：頁面預選 1 Mbps、Motor ID 1；後端未收到 bitrate 欄位時才回退到 500 kbps。內建示範寫入 Position mode（01-11=2），使用 CANopen SDO/PDO/MultiDrive，不是 MIT 封包。
- [Linux SocketCAN](https://docs.kernel.org/networking/can.html)：介面、local loopback、錯誤幀與 bus-off。
- [python-can SocketCAN](https://python-can.readthedocs.io/en/stable/interfaces/socketcan.html)：收送、週期任務與關閉。
- [python-can gs_usb](https://python-can.readthedocs.io/en/stable/interfaces/gs_usb.html)：直接 USB backend 與依賴。
- [Linux gs_usb 原始碼](https://github.com/torvalds/linux/blob/master/drivers/net/can/usb/gs_usb.c)：相容裝置、USB frame 與 RX/echo 分類。上游 master 不等同本機 kernel 精確版本。

本機 PDF 標示內部機密；本次未上傳 PDF 或全文到外部服務。

## 2. 剩餘驗收與阻塞事項

| 問題 | 已知證據 | 必須取得的證據 |
|---|---|---|
| CAN bitrate | 實機 SDO 09-22=4（1 Mbps）；OMS2 p.3 亦列 1 Mp。舊工具頁面預選 1 Mbps，後端無 UI bitrate 時才預設 500 kbps | 速率已確認；本次實機讀值為 1 Mbps |
| USB-CAN 相容性 | VID:PID `1d50:606f`、gs_usb／can0；實機以 1 Mbps 收到 CAN frame 與 SDO response | adapter firmware／硬體版本仍待辨識 |
| 馬達／driver identity | SDO 1008=`01-OMS2C-N015RE`、1009=`02`、100A=`OMS2MD1V100b 2026070210T11` | 已讀到 exact device identity；還須供應商確認此 firmware 對應的 MIT 支援與切換程序 |
| Control route／mode | SDO 09-32=1（CAN）、09-19=6；SDO 01-11=0（Speed） | 本專案只採 raw OMX MIT；確認 exact firmware 支援 mode 6，並依供應商程序切換、讀回 |
| codec 比例 | 07-23/24/25 實讀 32/0/600；依 p.11 為 ±3.2/±65/±60 | P/V/T 軸端、方向及機械核准限值仍待確認 |
| Enable 初始出力 | p.4 只定義特殊 payload | Enable 前後保留命令、預設目標、失能時是否回報位置 |
| 停止與保護 | 有通訊 timeout 錯誤碼 | timeout 時間、觸發條件、卸力／保持行為、STO 接法 |
| feedback 語義 | p.7 只列欄位 | 回覆時序、溫度縮放、轉矩與位置的軸端定義 |

未解決前可以做 USB 診斷、codec 離線測試與 raw frame 紀錄；不可把未知設定當成已確認值進行運動。

### 2.1 2026-09-23 實機接收與 SDO readout

先將 `can0` 設為 1,000,000 bit/s、硬體 `LISTEN-ONLY`，短暫接收實機資料；6,479 筆 frame 全部是 standard ID `0x706`、DLC 1、data `00`。它符合 CANopen Node 6 boot-up 訊息，不是 MIT feedback（Node 6 MIT feedback 預期 ID `0x016`、DLC 8）。重複 boot-up frame 可能是 listen-only 沒有 ACK 時的重送，不能單獨當作驅動器故障證據。

完整 raw capture：[2026-09-23_node6_canopen_bootup_listen_only.jsonl](../evidence/2026-09-23_node6_canopen_bootup_listen_only.jsonl)。

為確認參數，短暫切到 normal CAN mode，送出四個參數讀取 SDO 至 Node 6 的 `0x606`，均收到匹配的 `0x586` 回覆；逐筆為：

| 參數 | SDO request data | SDO response data | 實讀值 | 語義 |
|---|---|---|---:|---|
| 01-11（`3001:0B`） | `40 01 30 0B 00 00 00 00` | `4B 01 30 0B 00 00 00 00` | 0 | Speed；MIT 需設為 6 |
| 09-22（`3009:16`） | `40 09 30 16 00 00 00 00` | `4B 09 30 16 04 00 00 00` | 4 | 1,000 kbit/s |
| 09-19（`3009:13`） | `40 09 30 13 00 00 00 00` | `4B 09 30 13 06 00 00 00` | 6 | CAN Node ID 6 |
| 09-32（`3009:20`） | `40 09 30 20 00 00 00 00` | `4B 09 30 20 01 00 00 00` | 1 | CAN interface |

同次另以 CANopen identity objects 讀取精確硬體與韌體版本：

| Object | 實讀值 |
|---|---|
| 1008:00 Manufacturer device name | Upload initiate `40 08 10 00 00 00 00 00` → `41 08 10 00 1C 00 00 00`; segments `00 30 31 2D 4F 4D 53 32`, `10 43 2D 4E 30 31 35 52`, `00 45 20 20 20 20 20 20`, `11 20 20 20 20 20 20 20` → `01-OMS2C-N015RE` |
| 1009:00 Manufacturer hardware version | `40 09 10 00 00 00 00 00` → `4B 09 10 00 30 32 00 00` → `02` |
| 100A:00 Manufacturer software version | Upload initiate `40 0A 10 00 00 00 00 00` → `41 0A 10 00 1C 00 00 00`; segments `00 4F 4D 53 32 4D 44 31`, `10 56 31 30 30 62 20 32`, `00 30 32 36 30 37 30 32`, `11 31 30 54 31 31 20 00` → `OMS2MD1V100b 2026070210T11` |

1008 與 100A 使用分段 SDO upload；本次總計 15 個主站 CAN data frames：4 個參數 upload、3 個 identity upload initiate、8 個 segmented-upload continuation。沒有寫入 SDO。讀值後將 `can0` 降回 DOWN，保留 1 Mbps 與硬體 listen-only。RX/error counters 為 0；kernel TX counter 為 15。硬體目前不在 MIT mode，因此不執行 Node 6 MIT 特殊命令或 motion test。

### 2.2 舊工程師 CAN 控制器原始碼核對

使用者指出 `../../UART&CAN(WINDOWS)/測試快速設定/` 是前工程師用來開啟並運轉馬達的程式。本次只讀取 `can_motor_server.py`、`CAN馬達控制器.html`、操作說明及隨附的 PH04-DEV CANBus 範例，沒有啟動 GUI、EXE 或 CAN backend。

- HTML 頁面預設 `gs_usb`、channel 0、1 Mbps、Motor ID 1；Python backend 的 500 kbps 是沒有帶入 UI bitrate 時的 fallback。GUI ID 欄標示支援 1–5，但實際 `parseMotorIds()` 沒有限制上限，手動輸入 6 會生成 Node 6 的 CAN ID。
- 內建「PH04-DEV 擺臂示範」先以 SDO 寫入 01-11=2（Position）、Configure、Speed=1500 RPM、Duty=100，再送 PDO 狀態碼 `05`（FREE）、`0E`（位置重置）、`06`（SVON）。後續每約 6 秒送兩筆 PDO 運轉資料，目標欄位為 45000 與 3928，最多循環 30 分鐘，最後再送 FREE。若用 Node 6，SDO／PDO arbitration ID 對應 `0x606`／`0x206`。
- 這個流程走 CANopen SDO/PDO/MultiDrive；原始碼沒有送 OMX MIT 的 Node 6 command ID `0x006`、Enter payload `...FC` 或 Exit payload `...FD`。因此它支持「曾用 CANopen 模式控制馬達」的線索，不能證明 MIT 支援。
- PJI106 / OMS2 規格 p.2–3 列出 Duty、Speed、Position、Torque Limit 運轉模式，以及 CANopen CiA301、Dexmart Multi-drive 支援。這支持該產品系列可走舊 CANopen 路線；本機目前仍是 Speed mode，且尚未讀取 PDO mapping。
- 此 PJI106 型錄的模式名稱與官方公開 OMS2 頁面不同：公開頁另列 Joint Torque、Impedance，通訊又註明依型號而異。控制面板以 OMX MIT v7 為協議來源；依使用者說明，`OMS2-MAIN-A` 是板級圖面，寫面板不需要。若後續需要核對接頭、STO 或電氣安全，再用板級圖面作硬體參考；目前真正待確認的是 exact motor/firmware 是否支援 raw MIT mode 6 及其範圍設定。
- CANopen 說明 v8 §15.1 將命令 `0x10`（十進位 16）定義為 CMA 連續絕對位置移動，HTML 下拉選單標示相符。`操作說明.md` 將相同的 `0x10` 誤稱為 JG 連續運轉；JG 是 `0x0A`。隨附 PH04-DEV PDF 指出 Position mode 需 01-11=2、09-26=0，但程式不會設定或檢查 09-26。
- 目前 Node 6 實讀 01-11=0（Speed）。程式預設序列會在送運轉指令前嘗試改成 2，且可在 SVON 後反覆下達絕對位置目標；程式碼沒有等待或檢查模式寫入的 SDO 回覆，也沒有依回饋確認每次運動完成。UI 的「停止」只取消後續軟體序列，不會送停止／FREE 幀；預設 30 分鐘結束時才會送 FREE。不要把預設序列直接接到目前實機執行。

舊程式本身不回答 raw OMX MIT 相容性；本專案以 OMX MIT v7 為實作規格，手冊與舊程式只輔助理解硬體及歷史用法。

### 2.3 CANopen v8 §17.12：文件參考，不納入本控制面板

手冊 §17.12 明稱 Basic Joint Control「based on MIT Control」，並列出 CiA402 物件與 PDO。此處保留為資料判讀紀錄；本專案控制面板採 raw OMX MIT v7 8-byte packet，不實作這套 CANopen/CiA402 流程。

- §17.12.3 指定 CiA402 Modes of Operation（6060h）設為 `-1`。因 §17.11 的 CIA402_CAN 範例設定 01-11=5，此路徑很可能還需 01-11=5；§17.12 沒有明確重述該參數，因此這只是待供應商確認的推論。
- §17.12.4 的 RPDO1 mapping 為 6040 (16 bit)、6060 (8)、6071 (16)、607A (32)、60FF (32)，總計 104 bit／13 bytes。TPDO1 的 6041 (16)、6061 (8)、6064 (32)、606C (32)、6077 (16) 也總計 104 bit／13 bytes。RPDO2 的兩個 16-bit Kp/Ks 欄位共 32 bit／4 bytes。
- Linux SocketCAN 的 Classical CAN `can_frame` 最多承載 8 data bytes；本機 `can0` read-only 狀態為 MTU 16，driver 顯示 gs_usb、bitrate 1 Mbps 及 LISTEN-ONLY，符合 Classical CAN 介面，不是可承載 13-byte PDO 的傳輸設定。[Linux SocketCAN 文件](https://docs.kernel.org/networking/can.html) 說明 Classic CAN 8-byte 與 CAN FD 64-byte frame 的差異。
- 因此 13-byte mapping 按表不能直接成為一個 Classical CAN PDO。可能是表格錯誤、需分到多個 PDO、該模式依賴 CAN FD 或手冊省略了其它設定；目前均沒有證據可選其中一種。即使改成分拆，也需供應商給出確切 COB-ID、mapping、transmission type、時序與 firmware 支援。
- v8 文件日期為 2026-01-15；本機 SDO 讀得 firmware 標記 `OMS2MD1V100b 2026070210T11`。此資料只作背景參考，不作本控制面板的協議設定依據。

前工程師程式是 CANopen MultiDrive Position；本專案則自行實作 raw OMX MIT。v8 §17.12 的 CANopen 路徑與 Mapping 長度問題留作文件註記，不改變本專案選定的協議，也不阻擋 raw OMX MIT 控制面板開發。

## 3. MIT 協定核對

### ID、DLC、特殊命令

OMX p.4：命令 CAN ID = motor_id，feedback CAN ID = 0x10 + motor_id，資料 8 bytes。

| 動作（Node 6） | CAN ID | Payload |
|---|---|---|
| Enter Motor Mode | 0x006 | FF FF FF FF FF FF FF FC |
| Exit Motor Mode | 0x006 | FF FF FF FF FF FF FF FD |
| Set Zero | 0x006 | FF FF FF FF FF FF FF FE |
| Feedback | 0x016 | 8-byte 狀態 |

0x386／0x486 不是此協定的 Node 6 feedback。bring-up 採 Classic CAN standard data frame 的工作提案；文件未明列 IDE/RTR，仍應向供應商確認，不因 ID 可容於 11 bits 就聲稱文件已明定 frame format。

文件允許 0x01–0x0F、0x21–0x2F、0x41–0x4F、0x61–0x6F；feedback Byte 0 卻寫 `(error << 4) | motor_id`。大於 0x0F 時存在欄位重疊，不能自行假定完整 ID 只看低 nibble。Node 6 不受此矛盾影響。p.10 指出跨節點辨識靠 CAN arbitration ID。

### 命令 mapping 與範圍

| 欄位 | 預設範圍 | bits | 一個 LSB |
|---|---|---:|---:|
| p | ±12.5 rad | 16 | 0.000381475547 rad |
| v | ±65 rad/s | 12 | 0.031746031746 rad/s |
| kp | 0–500 | 12 | 0.122100122100 |
| kd | 0–5 | 12 | 0.001221001221 |
| t | ±18 Nm | 12 | 0.008791208791 Nm |

OMX p.5 公式：`uint = trunc((x-min)/(max-min) * (2^bits-1))`。

```text
b0 = p >> 8
b1 = p & 0xFF
b2 = v >> 4
b3 = ((v & 0x0F) << 4) | (kp >> 8)
b4 = kp & 0xFF
b5 = kd >> 4
b6 = ((kd & 0x0F) << 4) | (t >> 8)
b7 = t & 0xFF
```

文件 nibble 串接式省略 shift；範例 1／3 與上述展開一致。協定范围、軟體 bring-up 限制、關節機械限制須分開。

### Feedback

OMX p.7：b0 高 nibble error、低 nibble Node 6；b1/b2 position；b3 與 b4 高 nibble velocity；b4 低 nibble 與 b5 torque；b6/b7 MOS／motor NTC 溫度。

反解：`x = uint/(2^bits-1) * (max-min) + min`。

| error | 定義 | error | 定義 |
|---|---|---|---|
| 0 | 正常 | 8 | 過電壓 |
| 1 | 啟動失敗／UVW 斷路 | 9 | 低電壓 |
| 2 | EEP 異常 | A | 過電流 |
| 3 | 過速 | B | MOS 過溫 |
| 4 | Encoder 異常 | C | 馬達過溫 |
| 5 | 參數設定錯誤 | D | 通訊逾時 |
| 6 | 位置超過 ±PMax | E | 過載 |
| 7 | 其他保護 | F | 保留 |

沒有 enabled bit；error=0 不證明 Enable 成功。b6/b7 暫保留 raw 數值，不把未確認縮放值標示成 °C。p.11 KT 註明減速機後轉矩，但尚不足以完全確認 feedback torque、位置／速度的軸端定義。

### 驅動器參數與硬體

OMX p.11：01-11=6 表示 MIT；07-23/24/25 單位各為 0.1 rad、0.1 rad/s、0.1 Nm，值 0 表示預設 12.5/65/18。減速比與 KT 依機種設定。03-05 為 Duty 限制，不能推定是精確的最大力矩限制。05-30 有位置保護；不為了測試而自動關閉保護或 Set Zero 清故障。

PJI106 p.1：連續額定轉矩 10 Nm；另有 20 Nm、約 150 RPM、最長 6 分鐘的條件性描述。這些不是 bring-up 建議值。

OMS2 p.3：供電 24–48 VDC、額定 15 Arms、45 Arms/10 sec；內部 loop 1 kHz 不代表 CAN 主機能以相同速率控制 12 顆。Motor／Reducer 雙編碼器不代表雙軸馬達。

OMS2 p.5：CAN pin 1=CANH、pin 2=CANL；SW1-1 ON 啟用 120 Ω。接頭視角依圖面核對；轉接器端 pinout／隔離／共地需求需用其手冊確認，不能憑線色或自行加接地線。

## 4. Codec 驗收向量

以下全部只供離線測試，不是可直接送到實體馬達的測試命令。已另以 Fraction 精確算術與 16+12+12+12+12-bit 串接驗算，未呼叫 transport。

| (p,v,kp,kd,t) | 預期 bytes |
|---|---|
| (-12.5,-65,0,0,-18) | 00 00 00 00 00 00 00 00 |
| (12.5,65,500,5,18) | FF FF FF FF FF FF FF FF |
| (0,0,0,0,0) | 7F FF 7F F0 00 00 07 FF |
| (0,0,250,2.5,0) | 7F FF 7F F7 FF 7F F7 FF |
| (0,5,0,1,0) | 7F FF 89 D0 00 33 37 FF |
| (3.14,0,100,2,0) | A0 26 7F F3 33 66 67 FF |
| (0,0,0,0,2) | 7F FF 7F F0 00 00 08 E3 |

OMX p.6 範例 2 列出 p=A026、v=7FF、kp=333、kd=666、t=7FF，卻印成 `92 25 80 03 33 66 68 00`。依 p.5 mapping 重算應為表內值，需供應商更正文檔。

合成 feedback：ID 0x016、DLC 8、`06 7F FF 7F F7 FF 19 1E`，預期 Node=6、error=0、p≈-0.000190737774、v≈-0.015873015873、t≈-0.004395604396、溫度 raw=25/30。這不是實體抓包。

必要測試：min/max、零、中點、固定向量、欄位 nibble 邊界、單調性、非預設量化範圍、每個 error nibble、錯 ID／DLC／長度、error/RTR/FD/extended frame 分流、NaN/Inf、型別、超界及無效範圍。錯 frame 應留 raw log，但不更新有效 feedback 時間。

修正原報告：一般 truncation round-trip 誤差為小於一個 LSB（考慮浮點容差）；不能普遍套用半 LSB。上述對稱零點案例恰好是半 LSB。需明定浮點量化邊界策略，避免 Python double 與 C float 在閾值附近差一碼。

額外邊界：接近全最大值的普通 control payload 可能碰撞 `FF…FC/FD/FE` 特殊命令。數學映射與發送政策分開，普通運動 API 應拒絕這三種保留 payload；只有明確特殊動作可以發送。列入離線驗收，不以真馬達測邊界。

建議 codec 嚴格拒絕協定超界；SafetyPolicy 拒絕較窄軟體限制；GUI 顯示錯誤，不靜默 clamp。範圍數字尚未獲確認，不能用示例作運動預設。

## 5. 本機與 SocketCAN

2026-09-23 先前唯讀檢查：Ubuntu 26.04.1 LTS、kernel 7.0.0-31-generic、Python 3.14.4、python-can 4.6.1；gs_usb module 存在且已載入；candump/cansend/ip 可用。現有 PySide6 6.10.2；MIT 面板通過 offscreen 視窗啟動與 payload preview smoke check，尚未連接實機或驗證正式桌面工作階段。

當時無 USB-CAN 枚舉、無 can0；Python usb／gs_usb 套件未找到。這只描述目前筆電，不代表機器狗 Linux 已準備好。

已選軟體路徑：PySide6 MIT 面板 → MIT codec／安全 interlocks → SocketCAN transport → `can0` → kernel `gs_usb` → USB-CAN → 馬達。

| 項目 | SocketCAN | Python 直接 gs_usb |
|---|---|---|
| USB owner | kernel driver | user-space libusb/PyUSB |
| channel | can0 等介面名 | 裝置 index／識別 |
| bitrate | 系統介面設定 | backend 初始化參數 |
| can-utils | 可監看同一介面 | 不直接共用此路徑 |
| 額外依賴 | Linux CAN networking | gs-usb、PyUSB、libusb |

不能同時用直接 USB backend 搶同一個 kernel-owned 裝置。SocketCAN 可多 socket／多 process 共用，因此 kernel 不替應用保證唯一命令來源；須由部署規則與協作鎖管理，協作鎖無法阻止外部 cansend。

證據分級：USB 枚舉 → driver 綁定 → 介面可用 → 有 CAN 流量 → 有 Node 6 MIT-compatible feedback → 實體 Enable/Disable → 使用者安全運動驗收。不得跳級。

SocketCAN local loopback 可能讓同機監看器看到 TX；send 成功僅是主機提交證據。ACK 也不能證明是指定 Node 6 收到，更不能證明執行命令。log 分開記錄 submitted、實際 RX、error 與無法確認的事件。

「應用只收不送」不等於 CAN controller 的硬體 listen-only；正常模式仍可能 ACK／送 error flag。只有確認 adapter 支援的 listen-only 才不參與 ACK；若 bus 只有馬達與此監聽器，缺少 ACK 本身可能影響傳輸。不要為了沒有畫面而自動亂切 bitrate 或送命令。

Raw log 記錄 wall timestamp、monotonic receive time、bus、direction、ID、flags、DLC、bytes、decode/reject reason；telemetry 記 bus/motor、P/V/T、temp raw、error、feedback age、command snapshot。TX submitted 時間不能當成硬體線上時間。

## 6. 安全狀態與故障驗收提案

不要只有 connected boolean。分開顯示 transport OPEN/FAILED/BUS_OFF、feedback FRESH/STALE、enable command 是否已提交、loop RUNNING/STOPPED、latched fault。GUI 控制意圖不等同驅動器實際狀態。

- 啟動：未連線、未請求 Enable、無週期任務、motion locked，不還原運動命令。
- Open：只取得 transport，不自動 Enable。
- 第一個 Enable：是顯式、受控的 bring-up 動作；若失能時不回位置，不可為取得 feedback 就假定 Enable 安全。先確認 firmware 初始／保留目標及治具條件。
- Fresh feedback：按已確認範圍解碼後，將 p target 初始化到目前位置、v/tff=0；不自動發送。自動更新不能覆蓋正在編輯的目標或成為隱式 motion。
- Send Once：新鮮回饋、範圍確認、limits 生效、無 fault、使用者明確操作。單幀不表示力矩只維持一個 frame 時間，watchdog／保持行為需確認。
- Continuous：開始前先完成 timeout／fault latch；首輪頻率提案為 10 Hz，不能直接沿用 100 ms timeout，須依實測 feedback 周期与 jitter 設定。
- Stop Control：停止排程，不代表物理停止或卸力。Stop 與 Disable 要分開標示；其後馬達行为必須由 firmware／硬體驗證。
- Fault：撤銷排程與待送 motion、嘗試一次 Disable、記錄是否提交成功、鎖定；不能撤回已進 kernel/USB/CAN queue 的 frame，也不能保證 Disable 已到达。
- Manual acknowledge：只解除故障處理流程，不自動 re-enable／start；需重新取得有效回饋並確認命令。
- Zero：週期已停止、機械靜止且安全固定、二次確認；是否還必須 Disable 及其生效狀態向供應商確認。之後舊 position target 作廢，不用 Zero 當一般復歸按鈕。
- 軟體 EMERGENCY DISABLE／Esc 不是硬體 STO。bus-off、拔 USB、程式凍結時可能無法送達。

必要故障測試：feedback 消失、wrong ID／DLC、只收到 error frame、TX/recv exception、worker 退出、bus-off、USB 拔除、GUI 卡住、舊 frame 遲到、wall clock 跳動、stop 與 send 競態、關閉視窗、重連、第二個控制程式啟動。

timeout 用 monotonic clock，基於驗證過的目標 feedback；不得用任意 CAN traffic 或排隊延遲的舊資料刷新。mock 可驗證邏輯，vcan 可驗證軟體收送，兩者都不能驗證實體 ACK／仲裁／bitrate／USB jitter。

遠端桌面斷線不等於程式停止；control lease/watchdog 仍待選定。遠端首次主動測試需現場人員及可用的實體停機方法。對站立機器狗直接全機卸力可能導致倒塌；群組 fault scope 與實體安全方案尚未決定。

## 7. 架構與 GUI 草案

提案分層：PySide6 → Safety Supervisor／MITMotor → MITCodec + CANTransport → SocketCANTransport。core 不依賴 Qt／ROS2，GUI 不做 packing。每 bus 一個明確 RX owner；週期與阻塞 I/O 不在 GUI thread。

未來介面概念：`MotorKey(bus_id,motor_id)`、五欄位 `MITCommand`、包含 ID/flags/DLC/timestamps 的 `CANFrame`、含 raw temperature／validity 的 `MITFeedback`。transport send 失敗須向上拋錯；send 成功不回報「motor executed」。正式 API 待該階段核准。

```text
Connection: interface / transport / CAN traffic / feedback age / fault

LF  [關節1] [關節2] [關節3]   選取對象與 bus/node
RF  [關節1] [關節2] [關節3]   P [rad] V [rad/s] Kp Kd Tff [Nm]
LR  [關節1] [關節2] [關節3]   Send Once / Start / Stop
RR  [關節1] [關節2] [關節3]   Enable / Disable / Zero

全部 12 顆狀態表：P V T temperature/raw error feedback-age
Raw CAN / Events                         EMERGENCY DISABLE (Esc)
```

位置名稱與對應待機構確認。切換選擇不發命令；群組保留各自 target、確認作用對象、全部預驗證後才開始發送。CAN 分幀不能原子提交：部分成功要可見，不宣稱群組精確同步。

控制值更新建議採明確 Apply／Send 動作的快照，避免輸入一半便成為連續命令；這是待確認的 UI 決策。Raw send 也必須通過狀態／範圍基本檢查；不能成為 fault lock 的後門。

### Bus 容量估算（推論）

Classic CAN 11-bit、8 bytes，以未 stuffing 約 111 bits（含 intermission），加保守 stuffing 預算約 135 bits/frame。忽略 error/retry/其他流量；實際 feedback rate 未知。

`load = N × (command_Hz + feedback_Hz) × 135 / bitrate`

| 每顆 command=feedback rate | 12 顆單 bus @1 Mbps | @500 kbps |
|---:|---:|---:|
| 10 Hz | 3.24% | 6.48% |
| 20 Hz | 6.48% | 12.96% |
| 50 Hz | 16.2% | 32.4% |
| 100 Hz | 32.4% | 64.8% |
| 200 Hz | 64.8% | 129.6% |
| 500 Hz | 162% | 324% |

在同一假設下四條 1 Mbps bus、每條三顆，100 Hz 約 8.1%、500 Hz 約 40.5%／bus。這不是已選硬體架構或性能承諾。除平均 load 外，還需量測每 node latency、burst、USB queue、jitter、丟包及仲裁差異。

## 8. 分階段工作與停止點

| 工作包 | 輸入 | 交付與驗收 | 停止點 |
|---|---|---|---|
| 1 Codec | OMX mapping + vectors | 完成 pack/unpack + 邊界／錯誤測試 | 離線驗收通過 |
| 2 Transport | adapter identity、bitrate | 完成 binding、open/close、raw RX、錯誤傳遞；實機 SDO read 通過 | 實機 RX 是 CANopen，不是 MIT feedback |
| 3 Node 6 CLI | 已確認 mode、安全 fixture | CLI 完成，特殊命令有互動 gate 與 listen-only 防護 | mode=Speed，MIT feedback 尚未驗收 |
| 4 Safe Send Once | fresh MIT feedback、confirmed limits | 面板 one-shot raw packet 與 interlocks 已實作；實機驗收未執行 | 等待 mode、限幅及現場安全條件 |
| 5 Core／GUI | codec、transport、Node 6 raw monitor | 單顆 PySide6 面板初版已交付，支援 raw viewer／feedback／單次命令 | 尚未實機連接；不直接擴 12 顆 |
| 6 Timeout + Continuous | 時序實測、fault tests | 先離線驗證 timeout，再 10 Hz | timeout 未過不開 continuous |
| 7 Logging／System／Theme | 穩定 core | raw/CSV、診斷與安全設定 | 不還原 dangerous state |
| 8 Plots／多馬達 | 單顆通訊證據 | 模擬 12 顆，再逐步一腳實測 | mock ≠ 硬體通過 |
| 9 ROS2／多 bus／12 顆 | 每級明確批准 | 復用 core、負載與故障驗收 | 不越級 |

相較原始階段順序，提案將 timeout 實作放到首次 continuous 之前；此變更理由是避免首次硬體連續控制沒有失聯保護，尚未授權實作。

## 9. 待確認問題

### 若先復現前工程師的 CANopen 流程

1. 請前工程師確認是否用完全相同的 `01-OMS2C-N015RE`、HW 02、韌體 `OMS2MD1V100b 2026070210T11` 實機執行；實際選的 Node ID／bitrate 是多少、是否跑過內建範例，還是使用自訂 Blockly 積木？
2. 請確認當時的 PDO mapping（範例文件要求 09-26=0）、01-11=2、speed/duty、設定值與 45000／3928 的單位及安全範圍。舊程式按「停止」不會送停止命令。
3. 向供應商確認此 exact firmware 的 Position/MultiDrive 設定、位置資料單位與方向、speed/acceleration 限制，以及 SVON、FREE、CS 和物理停止行為。

### 若新專案採 raw OMX MIT

1. 此 exact firmware 是否支援 OMX MIT Mode v7 的 01-11=6？若支援，從目前 01-11=0 切換的核准程序、失能／斷電條件與讀回方式為何？
2. 07-23/24/25=32/0/600、減速比=9、KT=910 已讀回；請確認 P/V/T 軸端與正負方向，以及治具核准的運動限值。
3. Enable 初始目標、Disabled 時 feedback、Enable/Disable 回覆、feedback 溫度縮放與故障值、communication watchdog／逾時行為為何？
4. Set Zero 前置條件、STO1/STO2 接線與有效電位為何？OMX p.6 範例 2 的 payload 是否需更正？

CANopen v8 §17.12 僅作背景文件，不列為本控制面板的供應商阻塞項。若日後另立 CANopen 控制專案，再就其 mode、PDO mapping 與 firmware 適用性另行查證。

## 10. 證據狀態總表

| 類型 | 內容 |
|---|---|
| 文件確認 | Node 6 命令／回饋 ID、特殊 bytes、mapping、錯誤碼、參數定義 |
| 本機確認 | OS/kernel/python-can、USB adapter `1d50:606f`、gs_usb、can0、bitrate、Node ID、mode 與 OMS2 identity objects |
| 計算確認 | 離線 golden vectors；不代表 firmware 執行結果 |
| 推論／提案 | SocketCAN 路徑、軟體分層、GUI、bus load、fault state |
| 待硬體／供應商 | 此 exact firmware 對 raw OMX MIT mode 6 的支援與切換流程、P/V/T limits、feedback、出力、Disable、watchdog、jitter、機械安全條件 |
| 未定案 | remote session safety、bus topology、joint map、group fault scope、UI Apply policy |

下一步請使用 [現場檢查表](BRINGUP_CHECKLIST.md)。所有設定變更與 CAN TX 都另行確認；本文件不是自動執行腳本。

## 11. 2026-09-24 A_HMI 使用者回報（後續增補）

使用者回報曾透過 A_HMI 切換到 MIT 後，無需重啟且馬達可立即運轉。此回報補充了上文「尚未證明切換後能運轉」的資訊，但未附該次測試的日期、實體身分／韌體讀值或原始通訊紀錄；因此不與 2026-09-23 的唯讀 CAN preflight 合併成同一筆測試 evidence，也不證明可由 CAN SDO 切換、MIT mode 下 SDO server 可用或 Raw MIT CAN feedback 已驗收。

2026-09-24 在目前 `can0`（gs_usb、1 Mbps）另做唯讀 SDO preflight，讀回 `01-OMS2C-N015RE`、HW `02`、FW `OMS2MD1V100b 2026070210T11`、Node ID `6`、`01-11=6`（MIT），並收到 SDO upload replies。這確認該裝置目前 mode 6 可由 CAN SDO 查詢；沒有寫參數。隨後 3 秒被動接收沒有收到 CAN frame。沒有送 Enable、MIT control 或 Disable。最後將 `can0` 設回 DOWN／硬體 LISTEN-ONLY；該次介面統計 TX 21 frames（唯讀 SDO requests）、RX 43 frames、error 0、drop 1。

目前以 [`T016-T021_DESK_FINDINGS.md`](T016-T021_DESK_FINDINGS.md) 為後續查證摘要；原未核准的 T020 草案已依操作者要求移至系統垃圾桶；模式切換寫入程序仍未驗證，不得依歷史紀錄自行執行。
