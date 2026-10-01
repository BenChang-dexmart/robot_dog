# Todo List

**建立：** 2026-09-30　**交付目標：** 2026-10 中旬（12 顆馬達＋IMU＋IPC 上 ROS 2＋筆電端遠端 GUI＋實機驗收）
**逐顆量測的詳細清單與記錄表：** [`docs/checklists/2026-10-01_bench_todo.md`](checklists/2026-10-01_bench_todo.md)
**規則：** 硬體只由操作員驅動；每一步的授權只限當次；不確定的值寫 `UNKNOWN`。這份是待辦，不是證據。

## 明天（2026-10-01）

### 出發前（在家）

- [ ] 決定 `bus_fault_policy`：`isolate`（只停故障那條 bus，預設）或 `all_stop`（全部急停）
- [ ] 決定 hip、thigh 的關節座標約定（calf 已定：q>0＝伸）
- [ ] 帶 A_HMI 與連接線、USB-CAN 轉接器、筆電、量角器、相機、支撐架
- [ ] 確認量測順序：1 → 2 → 3 → 7 → 8 → 9（只讀）→ 4 → 6 → 10

### 到場後
- [ ] 安全確認：機器人架高、腳離地、急停在手邊、旁邊有人
- [ ] 清點實際有幾顆馬達、缺哪些
- [ ] 自行拉起 can0（1 Mbps）；記下 IPC 型號與 CAN 通道名稱；一次只接一顆
- [ ] 逐顆量測（A：A_HMI 匯出與讀值　B：視覺零點　C：行程　D：方向　E：前／後擴接頭）
- [ ] 全部量完後檢查各顆 `09-19`（Node ID）有無重複；有就用 A_HMI 修正並記錄改前改後值
- [ ] 匯出檔與 log 放進 `docs/evidence/`（新檔），填好的表交給 Claude

### 明天的完成標準
- [ ] 後 bus 的 ID 1、2、3、7、8 完成 A～E；ID 9 只完成 A 與照片
- [ ] 每顆 `07-23/24/25` 有 A_HMI 讀值
- [ ] 每顆有「往 q>0 時位置碼增或減」的方向記錄
- [ ] 前 bus 的 ID 4、6、10 至少完成 A 與 E
- [ ] 沒有任何激磁、Enable、MOTION、寫參數（操作員自己用 A_HMI 修正重複 ID 除外）

## 量完之後（Claude 在家做）
- [ ] 讀各顆 `07-23/24/25` 與 `01-04`，比對 `01-04` 差異
- [ ] 把方向餵回推算工具（`--directions`），更新 `config/motors.derived_proposal.json`
- [ ] 依確認的擴接頭分配填 `config/motors.json` 的 `bus`（`mit_p_max/v_max/t_max` 已於 2026-09-30 寫入 9 顆，操作員核准；見 `docs/motor_can_params.md`）
- [ ] 更新 `docs/HANDOFF.md`

## 尚未排定（10 月中前要處理）
- [ ] 安裝並評估 `rmw_zenoh`（操作員自行 `sudo apt install ros-lyrical-rmw-zenoh-cpp`），測筆電端經 SSH 隧道的延遲與斷線行為
- [ ] 向 Dexmart 索取 A_HMI／驅動器參數手冊（補齊 `01-04` 與其餘參數的意義；原廠文件只記載 384 筆中的 17 筆）
- [ ] 逐 bus、逐顆走 Gate A → B → C（每步當次授權）；IMU 第三通道 Gate A
- [ ] ROS 2 實機控制 6 號馬達（Gate C slot 6，操作員執行）
- [ ] 馬達零位校準（ID 6 起，逐顆）
- [ ] GUI 重新設計（先定需求範圍，`TBD`）
- [ ] 馬達與 IMU 的資料更新同步（先定義要同步什麼：時間戳、頻率或其他，`TBD`）
- [ ] 遠端實機測試（實體急停在旁、腿有支撐架）
- [ ] RL_calf（ID 9）機構修復後補做量測與 Gate
- [ ] 補齊缺的馬達（ID 5、11、12 目前不存在；「站起來」被此條件擋住）
- [ ] 決定 `docs/HANDOFF.md` 記載的過時 guard 測試如何處理（`.claude/hooks/` 受保護，需操作員決定）
- [ ] commit 分批方式（只在操作員要求時才做；只 stage 明確路徑）
- [ ] 正式交付前：更新 `HANDOVER_GUIDE` 的 Git 歷史敘述與測試位置、重新產生 `SHA256SUMS.txt`
