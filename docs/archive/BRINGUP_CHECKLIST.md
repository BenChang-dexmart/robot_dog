# Node 6 現場檢查與交接表

> **封存的歷史單顆 bench 紀錄（2026-09-23）。** 本文保留當時檢查步驟、CANopen/SDO 讀值與 evidence 供追溯；不是目前架構、可直接照做的 bring-up procedure 或硬體操作授權。內容只適用於當時記錄的 Node 6 裝置，不代表 12 顆 PJI106／Robot ROS 2 系統已驗收。新架構以 [`PROJECT_PLAN.md`](../PROJECT_PLAN.md) 為準；任何後續硬體操作都須依相應 milestone 的停止條件與獨立核准的硬體程序。

日期：待填。測試人／現場協助人：待填。

目標依序為「USB-CAN 可識別 → CAN 介面可用 → 有效 Node 6 raw MIT feedback → 受控單次操作」。專案有離線 codec、SocketCAN transport、Node 6 CLI 與 MIT control panel；不得把 TX submission 當成馬達已執行。

## 本機本次確認（2026-09-23）

| Gate／項目 | 結果 |
|---|---|
| 使用者現場回報 | 馬達已通電、指示燈穩定；InnoMaker CAN-USB。此為使用者回報，未獨立驗證電氣與線路。 |
| Gate 1 USB | 裝置已識別：`lsusb` 顯示 `1d50:606f`，名稱為 Geschwister Schneider CAN adapter。馬達動力關閉此前置未確認，正式安全檢查仍待確認。 |
| Gate 2 driver | PASS。`lsusb -t` 顯示 interface 0 `Driver=gs_usb`；interface 1 為 `[none]`。 |
| Gate 3 interface | `can0` 綁定 `gs_usb`。實測期間設定 1,000,000 bit/s；目前恢復 `DOWN`，保留 1M 與硬體 `LISTEN-ONLY` 設定。 |
| Gate 4 設定讀值 | CANopen SDO 實機唯讀回覆：01-11=0（Speed）、09-22=4（1,000 kbit/s）、09-19=6（Node ID 6）、09-32=1（CAN）。識別物件：`01-OMS2C-N015RE`、HW 02、SW `OMS2MD1V100b 2026070210T11`。 |
| Gate 6 原始接收 | hardware listen-only 下收到 6,479 幀：standard ID `0x706`、DLC 1、data `00`，符合 Node 6 CANopen boot-up 訊息，不是 MIT feedback。RX/error counters 無錯誤。 |
| SDO 傳送 | 只送 CANopen upload/read：4 個參數、3 個識別物件與 8 個 segmented-upload continuation frames，共 15 個 CAN data frames；收到相符 `0x586` 回覆。未寫參數，未送 Enable／Disable 或 MIT 控制幀。 |
| Runtime | Python 3.14.4、python-can 4.6.1。SocketCAN transport open/close、實機 RX 及 SDO read 均成功；最後 `can0` 已設回 DOWN／listen-only。 |
| Task 3 Node 6 CLI | 已實作 raw monitor、feedback decode 與受多項互動確認保護的單次 Enable／Disable。特殊命令前會檢查 interface state、bitrate 與硬體 listen-only；未呼叫特殊命令。 |
| MIT control panel | `python3 -m can_control.mit_panel`；只做 raw OMX MIT Node 6。啟動不開 CAN、不設參數，TX 預設鎖定；command 需 session-only 軟體安全限幅。 |
| 離線驗收 | 48 項 unittest 全數通過；compileall、CLI help、非預設 MIT 範圍編解碼通過。GUI offscreen 載入本次 mode 0 preflight 後所有 TX 按鈕仍鎖定。fake backend 測試不連接硬體。 |
| 停止點 | Raw OMX MIT Gate 7 尚未通過。A_HMI UART 匯出表顯示 01-11 最大值 6，是正面線索；但 bundled OMS2 Note_CH 仍列最大值 5，且尚無此確切韌體的模式切換程序或功能驗證。未改持久參數，也未驗證治具、實體停機與運動限值。 |

## 2026-09-23 Node 6 preflight 更新

唯讀命令 `python3 -m can_control.node6_cli preflight --channel can0 --confirm-bitrate 1000000 --confirm-node-id 6 --output <新檔>.jsonl` 已實機通過；[原始 TX／RX 與讀值](../evidence/2026-09-23_node6_sdo_preflight.jsonl) 保留 78 行。它發出 21 筆 SDO upload／segment request，沒有 download、MIT 或運動幀。讀回 `01-11=0`、`01-29=9`、`01-30=1`、`01-31=910`、`07-23=32`、`07-24=0`、`07-25=600`；Node=6、1 Mbps、CAN 路徑與識別均符合前次。對應 MIT 量化範圍為 p ±3.2 rad、v ±65 rad/s、T ±60 Nm，並非治具核准限值。結束後 `can0` DOWN／listen-only，error、drop、bus-off 均為 0。

### 2026-09-22 A_HMI UART 參數匯出

[A_HMI 匯出表 `106.PELB`](../evidence/106.PELB) 可讀取，共 384 筆參數。`01-11` 為數值／預設／最大／最小／RAM=`0/6/6/0/0`；`07-23/24/25` 的數值與 RAM 為 `32/0/600`；`01-29/30/31=9/1/910`。`09-19/22/32=6/4/1`，與 Node 6、1 Mbps、CAN 路徑相符。這份 UART 匯出表的即時值與 CAN SDO 讀值一致，且顯示該 A_HMI 資料表的 01-11 最大值為 6。

本機 bundled `OMS2MD1_V0100_Note_CH.mdi2` 仍把 `01-11` 最大值列為 5，並把 `01-29/30/31`、`07-23/24/25` 標為保留。PELB 的 01-11 `Max=6` 是正面線索，但匯出表未提供此限制與精確韌體的對應證明，也未驗證驅動器會接受／執行 mode 6。模式切換程序、重新上電及讀回方式、治具與實體停機、Enable 初始目標及 timeout 行為仍待確認；因此仍停在 Gate 7，不寫 01-11、不送 Enable／Disable 或運動命令。

adapter／driver／interface 結果只適用於本次檢查的 Linux 主機；換主機或重新插拔後，重新核對裝置與介面。

## 出發前準備

- 實際 USB-CAN 及型號／pinout 文件、有資料功能的 USB 線、備用資料線。
- CANH/CANL 對應線材、已確認的終端配置、適合的電源與可操作的斷電方式。
- 安全固定／卸載治具，避免 Enable 出力及 Disable 卸力造成人員受傷或倒塌。
- 供應商／工程師提供的 bitrate、exact firmware 對 raw OMX MIT mode 6 的支援、Node ID、P/V/T 軸端及量化範圍證據。其他文件／程式只供參考。
- 先確認是在本機筆電還是機器狗 Linux 工作；遠端主動測試需現場協助人。
- 保存本目錄及原始 PDF 於可離線閱讀的電腦；不公開上傳內部文件。

## 開始前填寫（未知就寫未知）

| 項目 | 實際值 | 來源／確認者 |
|---|---|---|
| Linux 主機／kernel | 待填 | |
| USB-CAN 型號／firmware | 待填 | |
| VID:PID／序號／USB port | 待填 | |
| driver／CAN interface | 待填，不預設必為 can0 | |
| bus_id | 待填 | |
| CAN bitrate | 已確認 1,000,000 bit/s；09-22=4 | 2026-09-23 實機 SDO read |
| motor／driver 型號與 firmware | `01-OMS2C-N015RE`，HW 02，SW `OMS2MD1V100b 2026070210T11` | 2026-09-23 CANopen identity objects 1008/1009/100A |
| motor_id | 6；09-19=6，並觀察到 `0x706` CANopen boot-up | 2026-09-23 實機 SDO read／RX |
| control mode | 01-11=0，Speed；raw OMX MIT 文件值為 6 | 2026-09-23 實機 SDO read；需供應商確認 exact model／firmware 支援該路徑 |
| PMax / VMax / TMax 量化範圍 | 07-23/24/25=32/0/600 → ±3.2 rad、±65 rad/s、±60 Nm；仍非運動核准限值 | 2026-09-23 唯讀 preflight 與 MIT v7 單位 |
| P/V/T 軸端、方向與單位 | 未確認 | |
| feedback 時序／timeout 行為 | 未確認 | |
| Kp/Kd、Tff、速度與位置軟體限制 | 未批准 | |
| 機械固定／供電／終端／停機方法 | 待確認 | |
| 其他控制程式是否已停止 | 待確認 | |

不要一次貼上全部命令。以下依觀察結果逐步執行；CAN interface 名称須以實際值替換。涉及設定與傳送的命令，現場條件確認後再給出。

## Gate 1：只插 USB，先辨識轉接器

命令：

```bash
lsusb
```

前置：馬達動力先關閉。驗收：新增裝置的 VID:PID／名稱可識別。失敗：換資料線／USB port，下一步讀 kernel log。反覆斷線或異常發熱就停止。把完整輸出帶回對話。

## Gate 2：確認 kernel 綁定

唯讀命令：

```bash
lsusb -t
```

驗收：正確 USB interface 顯示 `Driver=gs_usb`。若無綁定，讀 kernel log、核對 VID/PID／firmware；不先亂裝 Windows driver、切換到另一個 backend 或卸載 kernel module。

如需 kernel 訊息，使用 `journalctl -k -b -n 80 --no-pager`；讀不到時先確認權限，不變更設定。記錄 USB 枚舉錯誤／driver probe 訊息。

## Gate 3：確認 CAN interface

```bash
ip -details -statistics link show type can
```

驗收：存在真實 CAN interface 並記下名字、state、bitrate、error counters。DOWN 不等同故障，可能尚未設定。無介面則停在 USB/driver 層，不開馬達控制程式。

若要對應特定 interface 的 driver，可讀 `/sys/class/net/<介面>/device/driver` 的 symbolic link。多轉接器時不要只依 can0/can1 的枚舉順序決定腿別。

## Gate 4：核對模式、bitrate 與線路

實機唯讀 SDO（Node 6）已讀到 01-11=0（Speed）、09-22=4（1 Mbit/s）、09-19=6（Node ID）、09-32=1（CAN）。舊工具頁面預選 1 Mbit/s；其 Python backend 在未提供 bitrate 時才預設 500 kbit/s。目前匯流排 1 Mbit/s 已由驅動器參數與實際 frame 雙重確認。09-26 PDO mapping 尚未實讀；接頭方向、供電、終端與 exact model／firmware 仍須核對。

驗收：bitrate 與 Node ID 通過；目前最後一次讀到的模式為 Speed。Raw OMX MIT v7 指定 01-11=6，但實機讀值為 0；需確認 exact model／firmware 支援，再依供應商程序變更及讀回。CANopen v8 §17.12 和舊程式只作參考，不納入本面板控制流程。不要依推論改寫持久參數。STO 線路不清楚不得任意短接。

若需要量電阻，只能在適合量測且已斷電的配置下由熟悉硬體者操作；不要以電阻值單獨判定全部接線正確。

## Gate 5：設定 CAN interface，觀察 error state

已用 1,000,000 bit/s 設定 `can0`，確認 gs_usb 可啟用硬體 `LISTEN-ONLY`。實機讀值時短暫使用 normal mode 取得 SDO 回覆；操作結束後將 `can0` 降回 DOWN，並保留 1M／listen-only 設定。現在沒有介面在線。

觀察：listen-only capture 期間 RX error/drop 為 0；四個 SDO 讀請求收到匹配回覆。這驗證 USB-CAN、1M bus 與 Node 6 CANopen SDO 路徑，不代表 MIT mode 通過。bring-up 建議不自動 bus-off restart，便於保留故障。

失敗：檢查供電、bitrate、CANH/L、終端及 adapter 相容性。bus-off／error-passive 或持續錯誤先停止主動測試。

## Gate 6：只做應用層接收監看

2026-09-23 已以硬體 listen-only 監看實際 `can0`，不送應用 data frame：

收到 6,479 筆標準 CAN frame，全部為 ID `0x706`、DLC 1、data `00`。這符合 Node 6 CANopen boot-up 格式；不是 MIT feedback（Node 6 MIT feedback 應為 ID `0x016`、DLC 8）。

CANopen boot-up 幀在 listen-only capture 中重複出現；可能是沒有其他節點 ACK 時的重送，尚不能單憑這點判定驅動器故障。normal CAN controller 可能 ACK／參與錯誤處理，因此任何非 listen-only 監看都必須考慮 bus 上的其他 sender。

## Gate 7：raw OMX MIT 單次命令受控驗證

本面板只做 raw OMX MIT。特殊命令尚未執行；實機最後一次讀值為 Speed mode。先確認 exact firmware 支援 01-11=6，再依供應商程序處理持久參數及重新上電，本次未寫入。Enable／Disable 前仍要確認安全治具與現場停機、無其他發送程式、fresh feedback 與 Enable 保留命令行為。

### CANopen 手冊的參考註記（不納入面板控制）

§17.12 稱 Basic Joint Control「based on MIT Control」，但它使用 CANopen/CiA402 物件及 PDO，並非本面板採用的 raw OMX MIT 封包。RPDO1、TPDO1 各列 104 bit；此處記錄為文件觀察，不轉成 CAN 實作需求。

### 前工程師 CANopen 程式的靜態比對

`../UART&CAN(WINDOWS)/測試快速設定/` 的 HTML 預選 1 Mbit/s、ID 1；範例序列把 01-11 設成 2（Position），再送 FREE、CS、SVON，並循環命令 `0x10`。產品規格列出 CANopen 1 Mbit/s、Dexmart Multi-drive 與 Position mode；CANopen 手冊 §15.1 把 `0x10` 定義為 CMA 絕對位置移動。程式沒有設定／讀回 09-26，而隨附 PH04-DEV 範例要求 09-26=0。操作說明誤稱 `0x10` 為 JG；實際 JG 是 `0x0A`。

這是 MultiDrive Position 路徑，和本專案 raw OMX MIT 面板不同。Node 6 的 `01-11=0` 目前已知，09-26 及目標位置量化仍未知。該程式的預設循環長達 30 分鐘，按「停止」只中止軟體序列、不會傳送物理停止命令；不得直接在本機實機執行。

Raw OMX MIT Disable payload：`FF FF FF FF FF FF FF FD`，ID 0x006。這是單顆已安全固定 bench 的候選首個特殊命令；Disable 也可能造成卸力，不適用於未支撐的站立機器狗。

Raw OMX MIT Enable payload：`FF FF FF FF FF FF FF FC`，ID 0x006。需另外確認。若失能時無回饋且 Enable 初始目標不明，停下向供應商確認；不能假設先送全零命令可安全解決。

驗收：真實 RX 0x016、DLC=8、Node=6、error 可解析、範圍一致、數值合理；另由現場觀察 Enable/Disable 實體效果。submitted TX／echo／ACK 均不夠。Disable 沒回覆也不能單獨判定失敗。

異常：停止週期／待送命令，必要時用已確認的實體停機方法。不要靠反覆 Enable／Zero／掃描 ID 排錯。

## Gate 8：安全 Send Once

前置：codec tests 已完成、limits 已批准且生效、fresh feedback、單顆硬體特殊命令已驗收，firmware timeout／保持行為已確認。

動作：p target 接近目前位置、v=0、tff=0，Kp/Kd 使用經確認的保守值，明確 Send Once。任何文件中的最大／最小 golden vector 均不得送到馬達。

驗收：目標與回饋一致且實體行為受控，記錄完整 TX/RX。單幀可能產生持續力矩，觀察與退出方法必須事先準備。異常運動、fault、stale feedback 立刻停止測試。

## Gate 9：timeout 先通過，再連續控制

先用 fake transport 驗證無新 feedback 會停止排程、嘗試一次 Disable、fault latch、鎖定、禁止自動復歸。這只能算軟體通過。

再由使用者確認從低頻提案 10 Hz 開始；timeout 值依真實 feedback 周期／jitter 決定，不機械套用 100 ms。安全固定下驗證硬體失聯與退出流程後才升頻。

停止排程不保證已排入 kernel/USB 的命令被撤回；測試需要記錄最後 TX、故障時間、Disable 提交結果及實體行為。不要在負重站立狀態做拔線測試。

## 常見狀況對照

| 現象 | 下一個檢查 | 不能下的結論 |
|---|---|---|
| lsusb 無 adapter | 資料線、USB port、kernel log | MIT codec 壞掉 |
| 有 USB 無 can interface | binding、VID/PID、firmware | 馬達 ID 錯 |
| can interface 存在但 DOWN | 是否已用確認值設定 | 必須重裝 Python |
| 有 TX 無 RX | echo/方向、bitrate、接線、回覆時序 | motor 已 Enable |
| 只有非 0x016 流量 | 實際 mode、Node、frame source | 當成 Node 6 MIT 解碼 |
| P/V/T 不合理 | PMax/VMax/TMax、mapping、軸端、原始 bytes | 自動 clamp 後繼續 |
| error 持續增加／bus-off | 物理層、bitrate、供電、ACK | auto-restart 後當作沒事 |
| 視窗打不開 | 同一 Python 的 PySide6 import、Qt display/session | 用 sudo 啟動整套 GUI |
| 遠端斷線仍運轉 | control lease、現場停機、driver watchdog | 視窗斷線已停馬達 |

## 每一步回報格式

```text
日期／主機：
目前 Gate：
實際操作或命令：
完整輸出／原始 CAN bytes：
interface／bitrate／bus_id／motor_id：
motor 與 adapter 型號／firmware：
error counter 前後：
機械與馬達實際反應：
結果：PASS / FAIL / BLOCKED / NOT RUN
尚缺證據：
```

不要只回「有連上」。這個格式讓下一輪能直接定位在 USB、CAN、MIT 或控制安全哪一層。

本文件末尾原有的交接提示已由目前有效計畫取代。歷史讀值、原始封包與 PELB 證據仍保留在本文及 `docs/evidence/`；新架構不得把它們套用成 12 顆馬達的設定。
