# 補充（2026-10-01）：Gate C 重做 12:10:06–12:10:25 的 19 秒沉默

**類別：操作員口述＋ROS launch log 的時間戳（硬體、ROS 2、ID 6）。** 本檔是新增檔案，補充同資料夾 `SUMMARY_2026-10-01_gate_c2_id6_after_repair.md` 標為 `UNKNOWN` 的一項；該檔未修改。

- 操作員口述：記不得 12:10:06 前後按了什麼；看到「可以正常控制、順暢移動」就去吃飯了。
- `~/.ros/log/2026-10-01-12-03-16-378626-…/launch.log` 記了 `user interrupted with ctrl-c (SIGINT)`，時間戳 1790827825.753（12:10:25.753）。`candump_can0.log` 的全 ID FD 突發在 12:10:25.755，兩者相差 2 ms，所以 **12:10:25 那一輪 FD 是 driver 收到 Ctrl-C 後的關機 FD**（`OBSERVED`）。
- 12:10:06.693 是最後一個 MIT 幀；到 12:10:25.753 之間，`candump` 沒有任何 ID 6 的 TX（沒有 MIT、FC、FD）。依 `MitMotorRuntime.step_scheduler_once`，命令超過 `command_timeout_s`（0.35 s）應該呼叫 `_disable_record_locked`，送 FD；這次沒有看到。**原因 `UNKNOWN`。** 讀碼找到的可能（都沒有證據）：
  - `_send_exit_locked` 在 `transport.send` 失敗時吞掉例外、只累計 `_transport_errors`，而 `requested_enable` 已被清掉，之後不會重試；
  - `_last_disabled` 集合誤判已送過 FD；
  - 排程執行緒或 driver 在 12:10:06 卡住；
  - 沒有 Hold 放開，而是別的原因讓 GUI 的 20 Hz 重送中斷。
- 影響：如果是 Hold 放開後逾時卻沒有送 FD，馬達在這 19 秒內可能停在馬達模式、保持最後一個 MIT 命令（Kp 約 2.9、目標 +0.100，誤差約 0.2 rad，約 0.6 Nm），直到 12:10:25 的關機 FD。驅動器沒有收到新幀時的行為 `UNKNOWN`。目前馬達已被關機 FD 釋放，driver 沒有在跑。
- 沒做：重現這個情形；查 `_transport_errors`／`scheduler_faults`（driver 已關，當時的 `/diagnostics` 沒有記錄）。
