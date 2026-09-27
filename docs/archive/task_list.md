# CRA-373 Robot Dog — Task List

本清單原將 [`PROJECT_PLAN.md`](../PROJECT_PLAN.md) 的 M0–M19 拆為 T001–T090。M12 Radar/EtherCAT 子任務現已退休（T057–T060 保留為空號）；架構範圍、決策和 gate 仍以 PROJECT_PLAN.md 為準。本清單不會自行核准硬體動作或把 TBD 改成已確認。

## 狀態與使用方式

- `DONE`：現有計畫或可追溯 evidence 已完成該項文件／盤點工作；不表示相關硬體已通過驗收。
- `TODO`：尚待執行。
- `BLOCKED`：已有明確外部前置條件未滿足。
- 各任務以完成標準作為關閉條件；完成後記錄日期、負責人、軟硬體／設定版本、結果及 evidence 路徑。
- 不預填日期、負責人、未確認的硬體設定、限值或驗收數字。
- 硬體任務須遵守 PROJECT_PLAN.md 的安全 gate；測試中止時保存結果與原始紀錄，不得把未確認狀態標為通過。

## M0 — Architecture Reconciliation

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T001 | 整理系統目標、硬體數量、交付邊界及排除項目 | PROJECT_PLAN.md 已列出需求矩陣、交付內容和 runtime 排除範圍。 | DONE |
| T002 | 建立 CONFIRMED／PROVISIONAL／TBD／NOT USED 的狀態規則 | 狀態定義和「需求確認不等於硬體驗證」已寫入計畫。 | DONE |
| T003 | 建立 M0–M19 gate 與停止條件 | 各 milestone 的出口條件已記錄於 PROJECT_PLAN.md；2026-09-24 狀態以最新 progress log 為準。 | DONE |

## M1 — Linux / SSH / Hardware Inventory

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T004 | 確認 Robot Linux 部署主機身分 | 記錄型號、序號、硬體版及系統 inventory；開發/bench Linux host 不視為已確認的 production host。 | BLOCKED |
| T005 | 記錄 Linux 發行版、kernel、CPU 架構與 ROS 2 狀態 | 附上唯讀命令輸出和日期；依賴 T004。 | TODO |
| T006 | 盤點網路介面、SSH 維運路徑與主機位址配置 | 介面清單與連線方式已記錄，不含密碼／私鑰；依賴 T004。 | TODO |
| T007 | 盤點 CAN adapter、USB VID/PID、驅動及 SocketCAN 裝置 | 逐一記錄 adapter 身分、driver、CAN 介面名稱；依賴 T004。 | TODO |
| T008 | 盤點 3× RealSense、Ethernet NIC 與 USB 拓樸 | 保存 `lsusb`、USB 拓樸、相機序號及 NIC inventory；目前無 EtherCAT LiDAR/Radar 需求；依賴 T004。 | TODO |

## M2 — SocketCAN / Company CAN Interface Verification

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T009 | 確認每條實體 CAN bus 與 Robot Linux 介面的對應 | 以接線／adapter 身分 evidence 對應 Motor、IMU、LiDAR bus；依賴 T007。 | TODO |
| T010 | 讀取並記錄 CAN 介面 state、bitrate、error 與統計值 | 保存 `ip -details -statistics link` 輸出；未確認的 bitrate 維持 TBD；依賴 T009。 | TODO |
| T011 | 確認 `candump` 可用並被動記錄各 bus 的原始 RX | 介面、CAN ID、flags、DLC、資料與時間戳均保留；依賴 T010。 | TODO |
| T012 | 核對 bus wiring、終端電阻、供電與 adapter 接法 | 硬體接線圖／照片和實際檢查結果互相對應；依賴 T009。 | TODO |
| T013 | 在核准條件下完成 CAN TX/RX 介面驗證 | 有獨立安全條件及指定測試對象；記錄 TX submission、ACK／RX 分開的 evidence；依賴 T010–T012。 | TODO |

## M3 — Single PJI106 Raw MIT / 模式切換查證

本專案的具體需求是能以 CAN 訊號切換 Speed/MIT，避免每次使用 MIT 都打開 A_HMI。使用者回報 A_HMI 測試切換後無需重啟、馬達可立即運轉；這項觀察尚未證明可用 CAN 訊號完成切換或已驗證 Raw MIT CAN 回授。現行 ADR-002／ADR-003 將 UART/A_HMI 模式切換和 CANopen/SDO 排除在 runtime 之外，因此先完成適用韌體與控制方式的查證，並更新相應決策，再做受控實機驗證。文件中的參數映射不是實機驗收結果。

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T014 | 登錄 Node 6 已知身分、韌體、Node ID、CAN route 和模式讀值 | 將 2026-09-23 歷史讀值連到原始 evidence；明確標示歷史讀值不代表目前狀態。 | DONE |
| T015 | 寫明模式控制需求與預期狀態流程 | 規格明確為 CAN 訊號切換 Speed=0／MIT=6、無需 A_HMI；列出啟動、切換、讀回、故障和回切情境。 | DONE |
| T016 | 確認 exact firmware 的 mode 6 支援及切換程序 | Node 6 唯讀 SDO 已記錄 OMS2C-N015RE/HW 02/FW `OMS2MD1V100b 2026070210T11`；2026-09-24 在 `can0` 讀回 `01-11=6`，使用者亦回報 A_HMI 切換後免重啟且馬達立即可運轉。仍須確認經 CAN 切換的有效寫入方式與失能條件；本次 preflight 沒有寫參數，故 CAN 切換程序未驗證；依賴 T014。詳見 [桌面查證](T016-T021_DESK_FINDINGS.md)。 | TODO |
| T017 | 核對 `01-11` 的 RAM/EEP CANopen object 與寫入副作用 | Rev 8 文件映射 `3001:0B` 為 EEP、`303D:0B` 為 RAM 候選，兩者為 unsigned16；文件列出 EEP 每參數 100,000 次寫入上限。精確韌體的 RAM 寫入、即時生效與重新上電行為仍待原廠或核准 bench evidence；避免反覆寫 EEP；依賴 T016。詳見 [桌面查證](T016-T021_DESK_FINDINGS.md)。 | TODO |
| T018 | 確認 MIT mode 期間能否透過 CAN SDO 查詢／切回 Speed | 2026-09-24 唯讀 preflight 在 `01-11=6` 時取得匹配 SDO upload 回覆，已確認 MIT mode 下 SDO 查詢可用；尚未驗證用 SDO 寫入並切回 Speed。須取得原廠依據或核准 bench evidence；依賴 T016。詳見 [桌面查證](T016-T021_DESK_FINDINGS.md)。 | TODO |
| T019 | 修訂 ADR-002／ADR-003 和 runtime 邊界 | T015 的 CAN mode-switch 需求與目前 ADR 排除 SDO 有衝突。已記錄「只允許離散模式設定／復原、持續排除 PDO/CiA402 週期控制」的候選修訂；須待 T016–T018 釐清後再決定並更新唯一有效計畫和停止條件。詳見 [桌面查證](T016-T021_DESK_FINDINGS.md)。 | TODO |
| T020 | 寫出 Node 6 單顆模式切換測試程序與復原步驟 | 原未核准草案已依操作者要求移至系統垃圾桶；原廠核准的寫入物件／封包、失能條件與復原程序仍未確認，不得依歷史紀錄執行。 | TODO |
| T021 | 在核准 gate 下驗證 Speed→MIT→Speed 及重啟行為 | 2026-09-24 確認 CAN SDO 可讀回目前 mode 6；3 秒被動監聽沒有 MIT feedback。本次未送 Enable／MIT control／Disable，也未驗證 mode write、切回 Speed 或重啟；依賴 T013、T019、T020 和核准的實體安全 gate。詳見 [桌面查證](T016-T021_DESK_FINDINGS.md)。 | TODO |

## M4 — Motor Mapping / Zero / Direction / Limits

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T022 | 取得 12 軸正式關節名稱與馬達標籤對照 | 每個邏輯關節都連到可辨識的實體馬達；無法確認者維持 TBD。 | TODO |
| T023 | 確認 Motor ID 1–12 與 CAN TX/RX arbitration ID | 每顆馬達有來源、bus、ID 和回應證據；不可用 Node ID 猜 arbitration ID。 | TODO |
| T024 | 取得每軸方向、zero offset、gear ratio 和單位來源 | 將來源與適用馬達/韌體版記入版本化設定；無來源值不啟用控制。 | TODO |
| T025 | 取得每軸 Position/Velocity/Torque/Kp/Kd 核准限制 | 每個限制有單位、來源、核准者與適用治具/軸；依賴 T022–T024。 | TODO |
| T026 | 建立設定 schema 與 fail-closed 驗證 | 缺值、重複 ID、無效尺度、越界限值、錯 bus 或未核准項目都拒絕啟動控制；依賴 T022–T025。 | TODO |

## M5 — One Leg / 3 Motor Integration

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T027 | 選定並核對一腿三軸的馬達和關節 mapping | 三軸實體標籤、ID、軸向與配置逐項對照；依賴 T026。 | TODO |
| T028 | 分軸驗證 feedback、座標轉換與設定方向 | 每軸的 raw motor 與 joint 值、方向、offset、gear conversion 有對照 evidence；依賴 T027。 | TODO |
| T029 | 在核准限值內完成一腿三軸整合驗證 | 記錄三軸共同運作、互不串軸、命令與回授；依賴 T021、T025、T028。 | TODO |
| T030 | 驗證單軸失聯／fault 時一腿安全反應與復原 | 記錄 fault isolation、命令停止狀態、人工復歸程序；依賴 T029。 | TODO |

## M6 — 12 Motor Integration / Scheduling / CAN Budget

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T031 | 完成 12 軸 mapping 與設定逐台審查 | 所有 ID 唯一、來源可追溯、無 TBD 被當成可執行值；依賴 T026、T030。 | TODO |
| T032 | 確認 MIT TX/RX frame、回授率與韌體行為 | 使用適用韌體文件和實機 evidence，明列單位與未知項目；依賴 T021。 | TODO |
| T033 | 由實測通訊需求比較 scheduler 與控制週期 | 記錄候選策略、最壞延遲、優先級與量測方法；不預設固定頻率；依賴 T032。 | TODO |
| T034 | 計算 12 軸 CAN 預估 bus utilization | 以已知 bitrate/frame size/週期計算，列出假設與餘裕；依賴 T032、T033。 | TODO |
| T035 | 在 12 軸配置下量測 bus load、延遲與丟失 | 保存原始統計及測試條件，與估算比較；超出核准門檻不得進 M7；依賴 T031–T034。 | TODO |

## M7 — ROS 2 Motor Stack + Safety

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T036 | 建立 ROS 2 workspace 與最小可重現 build | 在目標 ROS 2 distro 上 clean build，記錄依賴和版本；依賴 M1。 | TODO |
| T037 | 定義並實作 CAN transport owner 介面 | 每條實體 CAN 只有一個 owner；提供 RX/TX、timestamp、error/drop/bus state。 | TODO |
| T038 | 將已驗證 MIT codec 接到 transport owner | 使用 golden vectors、ID/frame validation 和錯誤路徑；不直接讓 HMI 開 CAN；依賴 T021、T037。 | TODO |
| T039 | 實作配置載入、馬達狀態與 ROS 2 motor manager | 12 軸只從版本化設定建立；狀態含 freshness、identity、mode 和 fault。 | TODO |
| T040 | 實作 Robot-side safety state、限制、lease 與 fault latch | 未核准配置、過期命令、stale feedback、fault 或失聯時 fail closed；閾值只使用已核准值。 | TODO |
| T041 | 驗證 boot disabled、explicit enable、disable 和 reset 流程 | 啟動不自動 enable/恢復目標；每個狀態轉移有 offline/bench evidence；依賴 T035、T039、T040。 | TODO |

## M8 — IMU

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T042 | 確認 `HI14R2-CAN-000` 實物身分及輸出設定 | 保存標籤/版本，取得實際協定、ID、bitrate、速率與手冊依據。 | TODO |
| T043 | 在 Robot Linux 以被動接收取得 IMU 原始資料 | CAN 介面、ID、DLC、頻率和原始 bytes 有時間戳 evidence；依賴 T009–T011、T042。 | TODO |
| T044 | 解碼並核實 IMU 單位、座標軸、校正和 validity | 與供應商資料或已知姿態實驗對照；記錄 covariance/無效值語義。 | TODO |
| T045 | 實作 IMU driver 與 ROS `sensor_msgs/msg/Imu` 發布 | stale/partial/bad data 有明確狀態，topic frame/timestamp/unit 經驗收；依賴 T044。 | TODO |

## M9 — LiDAR

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T046 | 確認 CANopen LiDAR 型號、版本、供電與介面 | CANopen 為目前提供的硬體資訊；型號、bitrate、Node ID、OD/PDO mapping、資料格式與速率須由實物/供應商資料核實，未知值保持 TBD。 | TODO |
| T047 | 擷取並解析 LiDAR 原始資料 | 保存 frame 樣本、頻率、長度、checksum/錯誤行為；依賴 T046。 | TODO |
| T048 | 選定 ROS message 並完成 driver 驗證 | 依實際資料選 Range/LaserScan/PointCloud2，驗證單位、frame、時間戳和 stale data；依賴 T047。 | TODO |

## M10 — Single RealSense

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T049 | 記錄單台 D435f 序號、韌體與 USB port 路徑 | 以序號識別設備，不使用 `/dev/video0` 作永久身分；保存 `lsusb -t`。 | TODO |
| T050 | 確認單台相機 RGB profile 與影像取得 | 解析度/FPS 由實測需求選定；檢查 frame rate、timestamp 和掉幀。 | TODO |
| T051 | 確認單台相機 depth profile 與 depth 對齊需求 | depth 單位、有效範圍、對齊方法有來源及 evidence。 | TODO |
| T052 | 驗證單台相機長時間 USB 穩定性 | 記錄 USB link、掉幀、CPU/RAM、disconnect/reconnect；依賴 T049–T051。 | TODO |

## M11 — Triple RealSense

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T053 | 建立三台序號到 `camera_1..3` 的配置對應 | 每台實體序號與 USB port/邏輯名稱可追溯；不假設安裝位置。 | TODO |
| T054 | 逐台增加第二、第三台並確認 RGB/depth 同步運作 | 每次增加一台後檢查 profile、timestamp 和裝置身分；依賴 T052。 | TODO |
| T055 | 量測三台同時工作時 USB 拓樸與系統資源 | 記錄 root hub、鏈路速率、CPU/RAM、頻寬和 USB errors。 | TODO |
| T056 | 量測三台相機穩定性與影格遺失 | 在核准 profile 下記錄測試時長、每台 FPS/drop/reconnect；依賴 T053–T055。 | TODO |

## M12 — Retired: Radar / EtherCAT

目前 robot scope 沒有 Radar，也沒有 EtherCAT LiDAR。舊任務 T057–T060 已退休，不應執行或排入目前整合。LiDAR 的 CANopen 身分和未確認協定細節由 M9（T046–T048）追蹤；不可從舊 EtherCAT/Radar 任務推測 LiDAR 的 Node ID、PDO 或資料格式。

## M13 — URDF / TF / Coordinate System

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T061 | 取得 CRA-373 機構尺寸、關節軸和零位資料 | 正式 CAD/圖面版本及來源可追溯。 | TODO |
| T062 | 建立 12 軸 URDF/Xacro link、joint 與命名 | 模型名稱和 joint key 對應配置；沒有推測的尺寸或軸向。 | TODO |
| T063 | 建立 sensor、camera、LiDAR frame 及外參配置 | 位置和外參來自實測/核准資料；未確認時保持 TBD。 | TODO |
| T064 | 以 URDF/TF 工具驗證模型、joint limits 和 frame tree | 結構合法、frame 唯一且和硬體配置一致；依賴 T061–T063。 | TODO |

## M14 — Timing / Synchronization

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T065 | 定義 Robot-local control loop 的量測事件與時間來源 | 區分 monotonic、ROS、CAN、camera/device-origin 及 host timestamps。 | TODO |
| T066 | 量測 MIT command/feedback 週期、age、jitter 與 CAN arbitration | 記錄負載及配置版本；以實測選 scheduling，不假設頻率；依賴 T035。 | TODO |
| T067 | 量測 IMU/LiDAR/camera cadence 和 ROS publish delay | 每個資料流都有時間戳、age 和丟失/延遲統計；依賴 M8–M11。 | TODO |
| T068 | 撰寫端到端 timing/synchronization 報告 | 對照核准門檻；無核准門檻者只報實測，不宣稱 realtime；依賴 T065–T067。 | TODO |

## M15 — Unified ROS 2 Bring-up

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T069 | 定義 robot bringup lifecycle 與 component 啟動順序 | 硬體檢查、bus、motors disabled、sensor diagnostics 和 READY 條件可追溯。 | TODO |
| T070 | 整合 motor、IMU、CANopen LiDAR、camera 與 system monitor | 以版本化 launch/config 啟動；各 subsystem 狀態能分辨。 | TODO |
| T071 | 驗證跨 subsystem stale/fault propagation 和 restart 行為 | 任一 critical subsystem 失效可見且符合核准 safety policy；依賴 T041、M8–M14。 | TODO |
| T072 | 完成整機離線/bench bringup runbook | 每步有前置、命令、預期結果、停止條件和 recovery；依賴 T069–T071。 | TODO |

## M16 — PySide6 HMI

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T073 | 核定 HMI 的 Robot API transport、認證與授權方案 | threat boundary、單一控制權、命令 lease 和角色權限形成核准 ADR。 | TODO |
| T074 | 定義 HMI 頁面資料模型和 API/topic contract | Dashboard、Motor、Diagnostics、IMU、LiDAR、Camera、System、Logs、Config 均有來源/狀態定義。 | TODO |
| T075 | 實作 PySide6 read-only dashboard 與 diagnostics | 可呈現身份、狀態、fault、freshness、unknown/stale；不直接開 motor CAN。 | TODO |
| T076 | 實作經核准的 motor command/enable UI 流程 | 控制請求經 Robot-side safety/authorization；UI 不繞過 lease 或限制；依賴 T040、T073、T074。 | TODO |
| T077 | 驗證 HMI 權限、斷線、過期請求及 audit log | reconnect 不重播舊命令，單一有效控制權和操作記錄可驗收；依賴 T076。 | TODO |

## M17 — Logging / Rosbag / Deployment

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T078 | 定義 structured log、raw CAN 欄位和事件關聯 ID | 包含 source/interface/ID/flags/DLC/bytes/time/decode/state，未知 frame 不靜默丟棄。 | TODO |
| T079 | 定義 rosbag2 選擇、啟停、保存和磁碟保護 | 頻寬、期限、容量告警、啟停驗證和 secret 排除有文件。 | TODO |
| T080 | 建立可重現版本化 build/release artifact | 依賴、版本、build 指令、artifact checksum 和配置版次可追溯。 | TODO |
| T081 | 實作安裝、systemd 啟停、日誌取回及 rollback | 僅 runtime 穩定後實作；驗證開機不 enable motor、失敗回復和設定備份。 | TODO |

## M18 — Stability Test

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T082 | 建立有版本、有前置條件的 stability test matrix | 覆蓋重複啟停、長跑、斷線、fault、資源、儲存和恢復。 | TODO |
| T083 | 執行冷開機、ROS/driver restart 和正常關機測試 | 記錄每次狀態轉換；確認開機仍 disabled；依賴 T081。 | TODO |
| T084 | 執行 CAN/USB/網路中斷與恢復測試 | 各故障有觸發、觀察、停止、復歸 evidence；只在核准安全條件下進行。 | TODO |
| T085 | 執行長時間多 subsystem 同時運作測試 | 依核准時長/負載門檻記錄 latency、drop、fault、溫度、CPU/RAM 和 disk。 | TODO |
| T086 | 關閉失敗項並重跑受影響回歸項 | 每個 failure 有 root cause、修正版本和可重現 pass evidence；依賴 T082–T085。 | TODO |

## M19 — Acceptance / Handover

| ID | 小任務 | 完成標準／依賴 | 狀態 |
|---|---|---|---|
| T087 | 建立整機驗收矩陣，映射需求、測試和證據 | 每項 CONFIRMED/VERIFIED 要求連到驗收步驟和 evidence；未完成項標示 TBD/限制。 | TODO |
| T088 | 執行核准的 12 軸、sensor、camera、LiDAR 與 HMI 整機驗收 | 同時運行結果、故障隔離、安全行為和門檻均有 evidence；依賴 T086。 | TODO |
| T089 | 整理版本、限制、已知問題、安全與維護文件 | 部署/回復、日常操作、fault response、設定來源和未關閉 TBD 齊全。 | TODO |
| T090 | 完成公司簽核、交接與 release readiness review | 簽核人、版本、測試摘要、未完成限制、支援責任及 release artifact 登錄完成。 | TODO |

## 目前執行狀態

- ROS 2 R1–R5 offline/mock implementation 已建立；repo 有 `can_control`、`dexmart_msgs`、`dexmart_bringup` 三個 workspace packages。2026-09-24 最新 build log 記錄三者成功；144 個 offline test methods 的先前 pass 狀態見 [`2026-09-24 progress log`](../progress/2026-09-24_hardware_ros2_progress.md)。本次文件整理未重跑 tests。
- M1 的 production Robot Linux host 身分仍待盤點；Linux development/bench host 存在不等於 T004 已完成。
- 2026-09-24 已獨立完成 HI14 RX-only Gate A，並以人工 Raw MIT 對 Motor ID 6 實測 FC/FD、50 Hz cyclic command 與 velocity-driven movement。這不是 ROS 2 real-CAN driver acceptance；詳見 progress log。
- Motor ID 6 的 physical joint mapping、方向、zero、safe limits 未確認；position-dependent stop behavior 為 `JOINT_LIMIT_SOURCE_UNRESOLVED`。CAN expansion connector 未到，12-ID discovery、duplicate check 與同一 bus 運行受阻。
- M7/M8/M16 仍有硬體 acceptance、commissioning、安全與 handover 工作；表格中的 TODO 不代表 corresponding offline code 不存在。依原完成標準逐項驗收後才關閉任務。
- M12 EtherCAT Radar 工作已退休；LiDAR 目前提供的資訊為 CANopen，M9 T046–T048 仍須確認型號和協定細節。
- 若後續涉及 mode/drive parameter write，必須先完成適用韌體核准程序；不可把歷史 SDO bench tool 視為 runtime mode-switch authorization。
- 各後續 milestone 須依賴 PROJECT_PLAN.md 的安全 gate 推進；本清單不是時程承諾，也不代表未知硬體資料已確認。
