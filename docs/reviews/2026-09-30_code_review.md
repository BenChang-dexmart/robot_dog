# 2026-09-30 code review（`can_control/`）

**性質：** 離線靜態審查加測試，沒有碰 CAN、沒有碰硬體。所有驗證是 **mock／離線**，不是硬體驗證。
**方法：** 依 `code-review-skill`（Phase 1–4）；安全關鍵路徑逐行讀，其餘用靜態工具掃描。嚴重度：🔴 必修、🟡 應修、🟢 可選。

## 審查範圍

| 範圍 | 深度 |
|---|---|
| `ros2/motor_runtime.py`、`ros2/multibus_runtime.py`、`ros2/command_hold.py`、`ros2/motor_node.py`（服務、bus 健康） | 逐行 |
| `motor_model.py`、`panel_safety.py`、`motor_manager.py`、`mit_codec.py`、`socketcan_transport.py`、`stand_sequence.py`、`sdo_preflight.py`、`drive_ranges.py`、`node6_cli.py` | 逐行（或安全相關段落逐行） |
| 全部 `can_control/` 與 `tests/` | `pyflakes`、`compileall`（通過；只有未使用的 import 與一個未使用的區域變數，未動） |
| 第二輪：`m2_can_backend.py`、`ros2/imu_node.py`／`imu_runtime.py`、`imu_canopen.py`、`gs_usb_transport.py`、`joint_frame_derivation.py`、`interface_status.py`、`motor_node.py` 其餘段落、`node6_cli.py` 其餘段落、`panel_safety.py`／`mit_codec.py` 檔頭 | 逐行 |
| `mit_panel.py`（2057 行） | 只審 **TX 相關路徑**（Enable／Apply／Disable／E-stop／Discover／Poll）：REAL CAN 模式下 Enable、Apply、Use Current Position 全部被鎖，能發出的只有經 `SocketCANWorker` 的 FD 請求；UI 版面與繪製未審 |
| `ros2/gui.py`（1338 行） | **不審**（操作員 2026-09-30 表示 GUI 會重做）；只讀了速度命令的組裝 |

## 已修正（每項先寫失敗測試、再修、再全綠）

| # | 嚴重度 | 位置 | 問題 | 修正與測試 |
|---|---|---|---|---|
| 1 | 🔴 | `panel_safety.validate_motor_command` | `VELOCITY` 模式不檢查位置安全範圍；GUI 的 Hold 以 20 Hz 重送，速度命令可一路推過機構擋塊，只受 `max_velocity` 約束 | 要求位置範圍已設定、回授在範圍內、在邊界上不得往外推；排程器每週期重新驗證，所以持續命令會在邊界停下。`tests/test_velocity_limits.py`（8 項） |
| 2 | 🔴 | `motor_runtime._rx_loop` | transport 接收例外時只清 `_running`：排程執行緒隨之結束，不再有週期 TX，也不會做「回授過期就 disable」，沒有送 FD，`bus_healthy` 仍為 True | 新增 `_fail_bus_locked`：disable 所有作用中馬達（TX 政策允許時盡力送 FD）、`bus_healthy=False`、`transmit_ready=False`。`tests/test_runtime_rx_failure.py` |
| 3 | 🟡 | `multibus_runtime` | `all_stop` 只在 `set_bus_health` 內觸發，RX 執行緒失敗不會經過那裡，其他 bus 不會停 | `MitMotorRuntime.on_bus_fault` 回呼，`MultiBusMotorRuntime._on_bus_fault` 在 `all_stop` 時整機 E-stop；`isolate` 行為不變（有測試） |
| 4 | 🟡 | `motor_runtime.set_bus_health` | 每 0.5 秒的介面健康輪詢會在介面看起來 UP 時把 `transmit_ready` 重新打開，並蓋掉 `RX ERROR` 狀態，但 RX 執行緒已死 | 新增 `_rx_failed`；RX 失敗後健康輪詢不能復原，狀態保持 `RX ERROR`，需重啟節點 |
| 5 | 🟢 | `motor_runtime._update_rates_locked` | 節點每個發布週期呼叫 `metrics()` 四次，每次都重設速率視窗，`rx_rate_hz`／`tx_rate_hz` 量到的是微秒間隔，幾乎總是 0 | 視窗至少累積 0.5 秒才滾動。`tests/test_runtime_rates.py` |

### 第二輪修正

| # | 嚴重度 | 位置 | 問題 | 修正與測試 |
|---|---|---|---|---|
| 6 | 🟡 | `joint_frame_derivation.derive`／`main` | `--directions` 沒有驗證：方向寫 2 或 0 會被接受，ID 打錯（例如 13）被靜默忽略 | ID 必須是 1..12、方向必須是整數 −1 或 1，否則 `ValueError`。`tests/test_joint_frame_derivation.py` 新增案例 |
| 7 | 🟡 | `joint_frame_derivation.P_MAX` | 提案的 `p_max` 依據停在「07-23 尚未讀取」，但 ID 2、3、6、8、9 已有 A_HMI 讀值（見 `docs/evidence/2026-09-30_A_HMI_param_comparison.md`） | 依據改為 `A_HMI_2026-09-30`（髖馬達 1、7 仍是 `ESTIMATE`／`ASSUMED_DEFAULT`，4、10 未讀）；重產 `config/motors.derived_proposal.json` 後只有依據與說明變動，零點、方向、阻塞項（16 項）沒變 |
| 8 | 🟢 | `ros2/imu_node.py` | 診斷的 `tpdo_ids` 寫死 `0x188,0x288,0x388,0x488`，但 `imu_node_id` 可設定 | 新增 `tpdo_cob_ids(node_id)`，診斷依實際 node 產生。`tests/test_imu_runtime.py` |
| 9 | 🟢 | `ros2/motor_node._publish_diagnostics` | RX 執行緒失敗後 `/diagnostics` 只給 `WARN` | `bus_state` 含 `RX ERROR` 時給 `ERROR`（**只做了 `py_compile`，沒有離線測試**，因為需要 rclpy） |

### 第二輪檢查後判定沒有問題（不改）

- `m2_can_backend.py`：TX 面只有 `FdOnlyTransmitter.exit_mode`，永遠只送 `FF…FD`、只送 ID 1–15，沒有任意 payload 的 API；介面不健康時鎖 TX。🟢 註記（設計取捨，不改）：介面在 `ERROR-PASSIVE` 等狀態時，連 E-stop 的 FD 也被鎖，程式碼註解說明這是刻意的。
- `imu_canopen.py`：比例係數與原廠手冊 `imu_cum_cn.pdf` §9.2.1（CANopen TPDO）完全一致：TPDO1 mG（0.001 G）、TPDO2 0.1 deg/s、TPDO3 0.01 deg、TPDO4 ×0.0001，DLC 6/6/6/8，低位元組在前；手冊註明 CANopen 的比例因子與 Modbus／J1939 不同。
- `node6_cli.py` 的 `special`：需互動式終端、輸入固定確認詞、送出前重讀介面狀態、只送一幀且限 Node 6。
- `gs_usb_transport.py`、`interface_status.py`：沒發現問題（🟢 與 `socketcan_transport.py` 有重複的驗證函式，不動）。

## 新增測試（固定現有正確行為）

- `tests/test_m2_fd_only.py`（23 項）：FD-only 圍籬（只送 FD、只送 ID 1–15、不接受非整數 ID、沒有其他公開 TX API、介面不健康時鎖 TX、E-stop 與 Discovery 只發 FD、錯誤計數增加時停止輪詢）。
- `tests/test_imu_runtime.py`（11 項）：TPDO 解碼比例、DLC／旗標、無關 ID、foreign node 計數、stale 偵測、四元數重排、**IMU 模組不得有 TX 路徑**（靜態檢查）。

- `tests/test_mit_codec.py`（23 項）：文件記載的回歸向量、特殊命令位元組、量化往返誤差、邊界、不截斷、非有限值、保留字碰撞、feedback 驗證。這個模組原本沒有單元測試。

## 檢查後判定沒有問題（不改）

- 🟢 `command_hold.py`：舊的被拒回覆遲到時可能釋放剛重新開始的 hold；方向是釋放（fail-safe），不改。
- **推測後被證偽：** 以為 `SocketCANTransport.send(timeout=None)` 在 TX 佇列滿時會無限等待、持有 runtime 鎖而卡住 E-stop。實際讀 python-can 4.6.1 的 `SocketcanBus.send`：`timeout=None` 會被當成 0，立即輪詢、失敗即丟例外，不會阻塞。**只適用於目前安裝的版本。**
- `mit_codec`：超出範圍一律拒絕、不會偷偷截斷；保留字碰撞被擋。
- `motor_model` 關節座標換算與限位：限位維持原始座標，行為與註解一致。

## 未解決／建議（需要你決定或硬體資訊）

- 🟡 **速度模式在邊界的超調量：** 只在 feedback 顯示已到邊界時才擋，超調量約等於 `max_velocity × (回授延遲＋一個控制週期)`。`max_velocity` 是操作員設定的值，超調是否可接受取決於機構；沒有硬體資料，未評估。
- 🟡 **RX 失敗後的復原：** 目前需重啟節點（fail-closed）。是否要自動重連，是操作員的決定。
- 🟡 **驅動器端命令逾時行為 `UNKNOWN`：** 壞掉的 bus 送不出 FD，馬達是否自行失能取決於驅動器端行為（待問 Dexmart，已在 todolist）。上述修正在 FD 送不出去時仍無法保證馬達停止。
- 🟢 未使用的 import（`node6_cli.py`、`motor_node.py`、`imu_node.py` 等）：可能是測試 monkeypatch 用的重新匯出，未動。
- **未審查：** `gui.py`（會重做）；`mit_panel.py` 的 UI 版面與繪製（只審了 TX 路徑）；`motor_manager.MockFeedbackGenerator` 之後的 mock 產生器。
- 🟢 `pyflakes` 仍有 10 行未使用 import／區域變數（`node6_cli.py`、`motor_node.py`、`imu_node.py`、`m2_can_backend.py`、`gs_usb_transport.py`、`mit_panel.py`、`motor_runtime.py`），未動。

## 驗證結果（mock／離線）

- `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests -q` → 全部通過（見 `docs/HANDOFF.md` 的最新數字）。
- `.claude/hooks` 測試：91 passed／1 failed（既有的過時測試，未動）。
- 這些修正沒有在真實 CAN 上驗證。
