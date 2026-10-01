# 2026-09-30 ROS 2 層缺口審查與修補（`can_control/ros2/`、`ros2_ws/`）

**性質：** 離線靜態審查加 mock／離線測試，沒有碰 CAN、沒有碰硬體（沙箱內看不到 `can0`）。所有驗證是 **mock／離線**，不是硬體驗證。
**範圍：** `motor_node.py`、`motor_runtime.py`、`multibus_runtime.py`、`imu_node.py`、`imu_runtime.py`、`command_hold.py`、`gui.py`（只看 ROS bridge 與 Enable／Hold 操作流程）、`system.launch.py`、`system.yaml`、IDL、根目錄 `setup.py`／`package.xml`／`setup.cfg`、`config/motors.json`；對照 `2026-09-30_code_review.md`、`docs/HANDOFF.md`、原廠 OMX MIT v7（機器本地 `dexmart-can` skill）。
**方法：** 核心檔逐行讀；ros2-engineering skill 的 `launch_validator`／`qos_audit` 靜態掃描；沙箱內用 `/usr/bin/python3` 行程內起 mock 節點做服務往返。嚴重度：🔴 功能缺口、🟡 應修、🟢 可選。
**執行者：** Fable 5.1；操作員在本 session 決定修補範圍與方案。

## 結論

ROS 2 層整體完整度高。找到 1 項會擋住 Gate C 的功能缺口（需操作員決定；已決定 A1 並離線實作）、8 項可直接補的缺漏（已補）、數項超出本次範圍（下方列出）。

## 操作員決定（本 session）

| 題目 | 決定 |
|---|---|
| Enable 後回授保鮮（HANDOFF §4 原登記為待決） | **A1**：`enable_motor` 原子接手加 FC keep-alive（回授 > 0.1 秒才送、≤ `enable_keepalive_hz`、只在 MOTION） |
| `/motor/set_mapping` 一指派就 `mapping_confirmed=true` | 維持現狀，不改 IDL |
| 八項可直接補的缺漏 | 全部做，含 ROS 層 mock 測試 |

## 已修正（每項先寫失敗測試、看它失敗、再修、再全綠）

| # | 嚴重度 | 位置 | 問題 | 修正與測試 |
|---|---|---|---|---|
| 1 | 🔴 | `motor_runtime.enable_motor`、`step_scheduler_once` | Enable 要求輪詢已停且回授 ≤ 0.35 秒；FC 之後「已 Enable、無命令」的馬達沒有任何幀維持回授，第一個命令必被拒為 stale（GUI 的 Enable 與 Hold 是兩個按鈕）。原廠文件把回授時機列為 UNKNOWN，台架只看到 FD 有回覆 | `enable_motor` 在鎖內：驗新鮮度 → 自行停掉 FD-only 安全輪詢 → 送 FC（discovery 進行中仍拒絕）。新增 `_keepalive_locked`：閒置且回授 > 0.1 秒時以 ≤ `keepalive_hz` 重送 FC（此路徑只能組出 FC，且只在 MOTION）；回授 > 0.35 秒則 disable 並盡力送 FD。`keepalive_hz` 限 [0, 10]，0 關閉。改變了「已 Enable 閒置時什麼都不送」的舊不變量；**驅動器對重送 FC 的反應 `UNVERIFIED`，需 Gate C 實測。** `tests/test_enable_keepalive.py`（13 項：閒置只送 FC；FD_ONLY／RX_ONLY 下什麼都不送；多 bus 傳遞） |
| 2 | 🟡 | `motor_runtime.step_scheduler_once`、`_scheduler_loop` | 一槽驗證失敗會 raise 出迴圈，同週期其餘槽少送一幀；`_scheduler_loop` 只接 `MotorRuntimeError`，其他例外會讓 TX 執行緒靜默死亡 | 逐槽 `continue`，`RuntimeMetrics.scheduler_faults` 計數（多 bus 加總、進 `/diagnostics`）；`_scheduler_loop` 接所有例外並計數。`tests/test_scheduler_isolation.py`；`test_velocity_limits` 的排程測試改為不預期 raise |
| 3 | 🟡 | `imu_node._receive_loop`、`_read_interface_status` | RX 執行緒死亡後，錯誤字串在 0.5 秒內被介面輪詢清空，`/diagnostics` 永遠停在 WARN「waiting for TPDO」（與 09-30 review 第 4 項同類） | 黏性 `_rx_failed`／`_rx_error`，介面輪詢清不掉；ERROR 等級、訊息要求重啟節點；新增 `rx_thread_failed` key。`tests/test_ros_nodes_mock.py` |
| 4 | 🟡 | `motor_node`、`imu_node` 參數 | 參數只在 `__init__` 讀一次，`ros2 param set` 回報成功但完全無效；runtime 把 `motor_tx_policy` 改成 RX_ONLY 不會停 TX，誤導方向不安全 | 讀取後全部 `set_descriptor(read_only=True)`（描述子要帶目前 type，否則 rclpy 驗證型別失敗）；`ros2 param set` 被拒，launch／yaml 覆寫仍生效。`tests/test_ros_nodes_mock.py` |
| 5 | 🟢 | `motor_node._publish_diagnostics` | 有介面狀態時 `interface_operstate` 出現兩次 | 只算一次；新增 `scheduler_faults`、`enable_keepalive_hz` |
| 6 | 🟢 | `motor_node._publish_state` | 每週期呼叫 3 次 `metrics()`；沒有新鮮關節時仍以 50 Hz 發空的 `/joint_states` | 只呼叫一次；空的不發（契約：只發布新鮮回授） |
| 7 | 🟢 | `system.launch.py` | 4 個參數沒有 description（`launch_validator` 警告） | 補齊；`launch_validator` 0 issue |
| 8 | 🟢 | `setup.cfg` | 從專案根目錄裸跑 `pytest` 無限遞迴（`ros2_ws/src/can_control` 是指回根目錄的 symlink），60 秒仍收集不完 | `[tool:pytest] testpaths = tests`、`norecursedirs`；`--collect-only` 3 秒收 209 個 |

## 新增

- `tests/test_ros_nodes_mock.py`（9 項）：行程內起兩個 mock 節點（暫存設定檔，不依賴 `config/motors.json`）、三個 topic 到達、`/joint_states` 只含有回授的槽、服務往返（Enable／命令／拒絕）、軟體 E-stop、唯讀參數、診斷 key 唯一、IMU 黏性失敗。需要 sourced workspace 加 `/usr/bin/python3`，否則整檔 skip（`docs/PROJECT_MEMORY.md` P-18）。
- `system.yaml` 新增 `enable_keepalive_hz: 5.0`；節點參數 `enable_keepalive_hz`。

## 檢查後判定沒有問題（不改）

- QoS：`qos_audit` 6 對皆 INDETERMINATE（liveliness 為 system_default），沒有不相容；`/joint_states` 維持 RELIABLE 以相容 `robot_state_publisher` 類訂閱者。
- `/imu/data` 共變異數全 0 就是 `sensor_msgs/Imu` 定義的「未知」，正確。
- `_set_mapping` 的儲存路徑：`--symlink-install` 下 install 的 `motors.json` 指回原始檔，寫入會持久。
- 多 bus `configure_motor_mapping` 對其他 bus 直接改 `record.config` 未取該 bus 的鎖：只在對應變更時發生、離線觀察，未改。
- `command_hold.py`、`imu_runtime.py`：無新發現。

## 未解決／不在本次範圍

- FC keep-alive 對驅動器的實際影響 `UNVERIFIED`（原廠 UNKNOWN）：Gate C 時 Enable 後先不下命令，看 `/motor_status` 的 `feedback_age_sec` 是否維持 < 0.35 秒、`/diagnostics` 的 `tx_rate_hz` 約 5；異常就把 `enable_keepalive_hz` 設 0 並回報。
- `m2_can_backend.decode_feedback` 未帶每顆 limits（F7 CONFIRMED，Direct Debug，等操作員核准）。
- mock 只模擬 ID 6（fixture 的 ID nibble 固定為 6），其他 8 顆在 mock 永遠 OFFLINE：可選改進。
- URDF／TF、`rmw_zenoh` 遠端、lifecycle 節點、LiDAR／相機：不在本里程碑。
- `/motor_status` 50 Hz、每筆含 12+ 個字串欄位，經 SSH 隧道的頻寬未量測；GUI 重做時再議。
- pyflakes 既有未使用 import（09-30 review 已列）未動。

## 環境發現

- 這台機器的 shell `python3` 是 `Dexmart/mit_sdk/.venv/bin/python3`（PATH 第一個），缺 `em`，`import rclpy` 失敗；colcon 與 `ros2` 指令用 `/usr/bin/python3`（P-18）。
- 沙箱內可以起 ROS 節點（loopback DDS 正常），只是看不到 `can0`。

## 驗證結果（mock／離線，2026-09-30 17:17）

- sourced workspace 加 `/usr/bin/python3`：`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest tests -q` → **218 passed**。
- shell `python3`（venv）：**209 passed, 1 skipped**（ROS 層模組）。
- 根目錄 `pytest --collect-only`：209 collected，3 秒。
- `launch_validator`：No issues；`ros2 launch dexmart_bringup system.launch.py --show-args` 顯示新的 description。
- mock `ros2 launch`（`backend:=mock`，8 秒後 SIGINT）：兩節點 ready、乾淨結束（第一次嘗試與平行測試同時跑，8 秒內未初始化完即被中斷；重跑正常）。
- pyflakes：只剩既有的未使用 import。
- 這些修正沒有在真實 CAN 上驗證。TX 路徑檔案已變更，fence stamp 在全綠後自動重寫。
