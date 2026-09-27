# T016–T021 桌面查證結果

日期：2026-09-24（Asia/Taipei）  
範圍：核對供應商文件、既有 Node 6 CAN 記錄及使用者回報。本次在 `can0` 對 Node 6 送出唯讀 SDO upload 查詢並讀回裝置／參數；沒有寫參數，也沒有送 Enable、MIT control、Disable 或其他動作命令。之後被動監聽 3 秒未收到 MIT feedback；結束時將 `can0` 設回 DOWN + LISTEN-ONLY。

> 後續狀態更新：以上是本桌面查證時的範圍快照。2026-09-24 稍後已在獨立、人工執行的 bench test 中送出 Node 6 Raw MIT FC/FD 與 cyclic velocity command，並觀察到實體運動；這不代表 CAN mode-switch write procedure、Speed↔MIT 復原、ROS 2 硬體路徑或 joint limits 已驗收。詳見 [`2026-09-24 Engineering Progress`](../progress/2026-09-24_hardware_ros2_progress.md)。

## 結論摘要

- **已確認到的文件／記錄事實**：2026-09-23 Node 6 唯讀 CAN preflight 讀到裝置 `01-OMS2C-N015RE`、HW `02`、FW `OMS2MD1V100b 2026070210T11`、Node ID `6`，當時 `01-11=0`（Speed）。2026-09-24 新的唯讀 CAN preflight 讀到相同身分、`01-11=6`（MIT），且在 mode 6 下收到 SDO upload 回覆。
- **使用者實測回報**：透過 A_HMI 切換後不需重啟，馬達立即可運轉。測試日期、測試裝置身分與韌體讀值尚未附在可追溯紀錄中，故把它記作使用者回報，不與 2026-09-23 CAN preflight 合併為同一次測試證據。
- **初步參數映射**：DEXMART CANopen 說明 Rev 8 將 `3001h` 列為 Parameter EEP、`303Dh` 列為 Parameter RAM；子索引 `0Bh` 對應參數 `01-11`，型別為 `unsigned16`。手冊提醒 EEPROM 每個參數最多寫入 100,000 次。這是文件映射，不是對目前韌體的寫入驗證。
- **仍未知**：供應商確認的 CAN mode 6 寫入方法與失能條件、RAM 寫入的即時生效／重新上電行為、mode 6 下 SDO 寫入及切回 Speed 是否可行，以及原廠建議的復原流程。
- **結論**：精確 Node 6 韌體目前已由 CAN SDO 讀回 `01-11=6`，使用者亦回報 A_HMI 切換後免重啟即可運轉；MIT mode 下的 SDO 讀取已確認。T016 的切換寫入程序、T017 的 RAM/持久性、T018 的 SDO 寫回切換仍未完成。T020 草案尚未核准；T021 未送 Enable／MIT control，也未取得 MIT feedback。

## 逐項結果

### T016 — Exact firmware mode 6 與切換程序

`Can_control/docs/evidence/2026-09-23_node6_sdo_preflight.jsonl` 記錄 CAN SDO 唯讀 preflight 的身分讀值：`01-OMS2C-N015RE`、HW `02`、FW `OMS2MD1V100b 2026070210T11`；同次讀到 `01-11=0`。該次沒有改參數。

2026-09-24 在 `can0` 上重新唯讀 preflight，仍讀到同一裝置身分與韌體，`01-11=6`。所以可確認**目前這顆精確韌體處於 MIT mode**；這次 preflight 沒有執行模式切換，也不能識別之前是哪個介面切到 mode 6。

使用者於 2026-09-24 回報 A_HMI 切換到 MIT 後無需重啟且馬達立即可運轉。這能支持「A_HMI 測試中的 mode 6 可立即操作」這一實測回報；尚未有該次測試的驅動器讀值、切換前後參數讀回、原始 CAN/UART 記錄或測試日期，因此不據此判定 CAN 切換程序已確認。

工作區的 A_HMI 匯出 `../evidence/106.PELB` 將 `01-11` 最大值列為 6；隨附的舊版 `OMS2MD1_V0100_Note_CH.mdi2` 則把最大值列為 5。DEXMART 公開 OMS2 系列頁列出 CANOpen CiA301 與多種操作模式，但未列 mode 數字、此韌體版本或切換／失能程序。[原廠 OMS2 系列頁](https://www.dexmart.com.tw/sj)

**尚缺**：原廠針對 `OMS2MD1V100b 2026070210T11` 的 CAN mode 6 寫入方式書面確認，以及切換前要求的馬達狀態。任務清單先前寫的 `OMS1MD1` 與唯讀 preflight 實讀韌體不一致，應以 CAN 記錄中的 `OMS2MD1V100b 2026070210T11` 作為待確認對象。

### T017 — `01-11` EEP/RAM 物件、型別、SDO 與持久性

DEXMART CANopen 說明 Rev 8 §8.2、§9 的表格列出：

- Parameter EEP：`3001h` 至 `3009h`；`3001h:01h–20h` 對應 `01-01` 至 `01-20`，型別 `unsigned16`、可讀寫。因此 `01-11` 對應 `3001h:0Bh`。Node 6 preflight 確實對 `3001:0B` 做 SDO upload，讀到 0。
- Parameter RAM：`303Dh` 至 `3045h`；`303Dh:01h–20h` 對應 `01-01` 至 `01-20`，型別 `unsigned16`、可讀寫。因此文件映射候選為 `303Dh:0Bh`。目前沒有此 Node 6 韌體的該物件讀值或寫入回應。
- 手冊 §10.2 提醒 EEPROM 每個參數最多寫入 100,000 次。這支持避免以 EEP 作反覆切換；**不得**據此假設 RAM 的模式寫入已在此韌體驗證。

2026-09-24 唯讀 preflight 在 `01-11=6` 時再次收到 `3001:0B`（EEP）與其他 SDO upload 的匹配回覆，故可確認目前 MIT mode 下 SDO **讀取**仍可用。手冊沒有明確說明這個精確韌體何時把 EEP 複製到 RAM、RAM 寫入是否即時生效或重啟後的模式狀態。現有工具 `can_control/sdo_preflight.py` 僅實作 SDO upload，沒有 parameter download。T017 需取得原廠對精確韌體的確認或核准 bench evidence 才能關閉。

### T018 — MIT 模式期間 SDO 是否在線

2026-09-24 唯讀 preflight 在讀到 `01-11=6` 的同一工作階段收到多個 SDO upload response（Node 6 request `0x606`、response `0x586`），確認此韌體目前在 MIT mode 時仍可查詢 SDO 物件。

**結果：部分確認。** MIT mode 下 SDO 查詢可用；是否可在 MIT mode 下寫入 RAM/EEP mode 值並切回 Speed，尚未測試或獲原廠確認。

若要取得供應商書面確認，詢問項目應綁定上述 `OMS2C-N015RE`、HW `02`、FW `OMS2MD1V100b 2026070210T11`，至少確認：

1. 該韌體是否支援 `01-11=6`，以及 A_HMI 立即運轉的 mode 6 是否就是本專案 Raw MIT v7。
2. 用 CAN 切換的核准 object/index/subindex、資料型別與方式；是否只允許失能狀態寫入、是否立即生效、是否需要重啟。
3. 反覆切換應用 RAM 還是 EEP；mode 6 的 EEP/RAM 上電載入順序、斷電後預期值與原廠建議的復原流程。
4. MIT mode 下 SDO server 是否保持回應，能否讀回 `01-11` 並透過核准方法切回 Speed；若不能，如何安全復原。
5. 寫入被拒、回覆逾時或進入 mode 6 後無 feedback 時，驅動器狀態、失能方式及安全停止行為。

### T019 — ADR-002／ADR-003 的待決界線

目前計畫 ADR-002 排除 UART/A_HMI mode switching；ADR-003 排除馬達 CANopen/SDO runtime。需求 T015 卻要求以 CAN 訊號切換 Speed/MIT。候選修訂方向是只評估以 SDO 作為受控的離散模式設定／復原服務，同時繼續排除 CANopen PDO/CiA402 作為週期性馬達控制路徑；但須先完成 T016–T018 並取得適用韌體的依據。這只是提案，尚未改變有效 ADR 或核准 runtime。

### T020 — 測試程序

原未核准的 T020 草案已依操作者要求移至系統垃圾桶，不再作為專案文件。原廠允許寫入的物件／封包、失能條件、機械治具及停止功能仍待確認；模式切換程序不得從本紀錄推定。

### T021 — Speed→MIT→Speed 與重新上電驗證

2026-09-24 在 `can0` 的唯讀 preflight 確認目前 mode 6，之後 3 秒被動接收期間沒有收到 MIT feedback frame。未送 Enable、MIT control 或 Disable frame，也沒有做 mode write、切回 Speed 或重新上電測試。須先具備已核准的治具／實體停止／Enable 目標行為／Disable 卸力安全條件，再按核准程序取得實機證據。

## 下一步

1. 將上面的五項問題交由專案負責人向原廠確認；本次沒有代發郵件或對外聯絡。
2. 確認 Node 6 的機械固定、實體停止、Enable 保留目標行為、Disable 卸力結果及其他 CAN sender 已停；未確認前不送 Enable 或 control。
3. SDO mode 寫入／切回程序確認後，修訂 ADR-002/003，再核准測試草案及 T021 bench 執行。

## 本次參考資料

- `Can_control/docs/evidence/2026-09-23_node6_sdo_preflight.jsonl`：Node 6 唯讀 SDO 身分與參數讀值。
- `Can_control/docs/evidence/2026-09-24_node6_sdo_preflight.jsonl`：同一 Node 6 韌體目前 mode 6 的唯讀 SDO 身分與參數讀值；證明 mode 6 時 SDO upload 可用。
- `Can_control/docs/evidence/106.PELB`：A_HMI 參數匯出；`01-11` 上限為 6。
- `UART&CAN(WINDOWS)/A_HMI_V0301/DRIVERLIST/OMS2MD1_V0100_Note_CH.mdi2`：舊版 OMS2MD1 參數註記，`01-11` 最大值為 5，與匯出表不一致。
- `tech file/parsed/DEXMART CANopen 說明-v8-20260115.md`：§8.2、§9 物件映射，§10.2 EEPROM 寫入限制。該文件提供通用 CANopen 資料，不視為此精確韌體的 mode switching 核准。
- [DEXMART OMS2 公開系列頁](https://www.dexmart.com.tw/sj)：系列層級規格，未提供此韌體的細節。
