# Can_control 硬體與離線證據索引

以下檔案保留原始資料。日期和結果只適用於各檔案記錄的裝置、介面及測試範圍；本索引建立時沒有開啟 CAN 或發送 CAN frame。

## 原始馬達資料

| 檔案 | 分類 | 可支持的結論 | 不可推論的事項 |
|---|---|---|---|
| `2026-09-23_node6_sdo_preflight.jsonl` | `VERIFIED — READ-ONLY SDO BENCH` | 該次記錄的 Node 6 裝置識別和 read-only parameter preflight；檔內有 SDO upload request/response。 | 不代表目前接上的硬體身分；不代表寫入、Set Zero 或 movement 已驗證。 |
| `2026-09-24_node6_sdo_preflight.jsonl` | `VERIFIED — READ-ONLY SDO BENCH` | 該次 read-only SDO preflight 記錄的 Node 6 裝置／參數讀回。 | 不代表所有 12 顆 motor ID、physical joint mapping 或安全 limits。 |
| `2026-09-24_user_connected_node6_readonly_sdo.jsonl` | `VERIFIED — USER-CONNECTED READ-ONLY SDO BENCH` | 檔內 `PREFLIGHT_PASS` 所涵蓋的身分和參數讀回。 | 不代表 ROS 2 driver 的真實 CAN 路徑通過。 |
| `2026-09-24_user_connected_mit_safety_params.jsonl` | `READ-ONLY PARAMETER SNAPSHOT` | 僅記錄該次查詢的兩個參數回覆。 | 不足以證明所有 MIT safety parameter 或任何 drive 設定已被修改。 |
| `2026-09-23_node6_canopen_bootup_listen_only.jsonl` | `RAW RX CAPTURE` | 保存當次 listen-only 接收資料供離線分析。 | 本索引未逐筆重新解碼；不能單獨作為 MIT movement 或 ROS runtime 證據。 |
| `106.PELB` | `A_HMI PARAMETER EXPORT` | 保存操作者提供的 A_HMI 匯出檔，供與特定 CAN readback 比對。 | 匯出檔不等同目前連線裝置的即時狀態，也不是寫入授權。 |

Motor 6 的人工 Raw MIT FC/FD、週期速度命令與運動觀察摘要在 [`../progress/2026-09-24_hardware_ros2_progress.md`](../progress/2026-09-24_hardware_ros2_progress.md)。該摘要保留人工測試與使用者回報的界線；本資料夾沒有等同完整命令／feedback trace 的運動 capture。

## HI14 與 GUI 截圖

| 檔案 | 分類 | 可支持的結論 |
|---|---|---|
| `hi14_canopen_gate_a.png` | `HARDWARE RX-ONLY SCREENSHOT` | HI14 Gate A 接收與 GUI 畫面證據；測試細節以 progress report 為準。 |
| `hi14_canopen_gate_a_rotation.png` | `HARDWARE ROTATION OBSERVATION` | 測試時轉動 HI14 後資料變化的畫面證據；不建立最終 body-axis mapping 或 calibration。 |
| `hi14_canopen_mock.png`、`hi14_canopen_mock_zh.png` | `MOCK GUI` | mock/offline UI 外觀；不是硬體接收證據。 |
| `latest_m2_mock_gui.png`、`latest_m2_mock_gui_zh.png` | `MOCK GUI` | M2 mock UI 外觀；不證明任何真實 CAN TX/RX。 |

## 證據使用規則

- JSONL 是歷史原始紀錄，不可改寫成看似新的測試結果。需要整理時，新增摘要並保留原件。
- read-only SDO 仍包含 CAN request TX；`READ-ONLY` 指沒有 SDO download / parameter write，不等於物理 bus 完全沒有 TX。
- `VERIFIED` 必須限定到記錄中的裝置、時間、介面和操作；operator-reported movement 與 raw bus capture 分開描述。
- 參數值、錯誤碼及 protocol interpretation 須對照原廠文件和當次 evidence；不可用 A_HMI 匯出替代實機讀回。

