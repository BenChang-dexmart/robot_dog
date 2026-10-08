# 2026-10-07 全專案稽核（進入「全部校準」與多顆 MOTION 之前）

**類別：全部是離線讀碼、mock 測試與離線分析。** 引用的實機 candump 都是操作員 2026-10-05／06 在台架機執行的既有證據；沒有碰 CAN、沒有啟動 socketcan driver、沒有改任何檔案。IPC 的事實來自同日 SSH 讀取（見 `docs/HANDOFF.md` §6 2026-10-07）。

**方法：** 六個唯讀審查 agent 並行（A TX 安全路徑／reviewer Opus xhigh；B HMI 操作安全／reviewer Opus xhigh；C ROS 2 層與部署／ros2-expert Opus；D 校準與設定檔管線／reviewer-b Opus high；E IPC 可攜性、腳本、測試／reviewer-b；F 文件一致性與證據紀律／Sonnet），主 session（Fable 5.1）逐條核對下列「已核對」項目後合併排序。各維度完整報告在附錄 A–F。

## 一、進入下一階段前要先處理的（合併排序）

「已核對」＝主 session 自己讀碼確認；其餘沿用 agent 的判定（CONFIRMED／PLAUSIBLE 標在附錄）。

| 序 | 等級 | 問題 | 位置 | 已核對 |
|---|---|---|---|---|
| 1 | 🔴 | slot 6（FR_calf，direction／zero_offset 為 null）與 slot 12（FL_calf，台架目測值）都是 `enabled_in_config`＝`mapping_confirmed`＝true；driver 的 `request_enable` 只看旗標、限位、`mit_*`，**不要求座標框架啟用**，也沒有欄位標「只在台架量過」。整機接上 ID 6／12 就能 Enable，沿用別顆的 raw 限位會頂住擋塊。 | `config/motors.json` slot 6／12；`can_control/motor_manager.py:220` | ✔ |
| 2 | 🔴 | POSITION／RAW_MIT 的限位只檢查**目標值**，不看實際位置。kp＝0 加 v 或 tff 等於速度／力矩命令，會越過限位一直轉，driver 不停；只有 VELOCITY 有邊界保護。kp>0 時穩態點 p＝p_des＋(kd·v＋tff)/kp 也可落在限位外。 | `can_control/panel_safety.py:178-200`；`motor_runtime.py:632` | ✔ |
| 3 | 🔴 | 手掃頁的 `direction` 是「操作員自定的正負」，3D 視圖、3D 拖拉、姿勢檔卻把 driver 的 q 當成 URDF 的 q；舊校準頁量的是「往 URDF 正方向」。同一欄位兩種定義，沒有程式或測試把兩者連起來。hip 兩側都是 −1、thigh／calf 左右相反。拖 3D 的 hip 可能動反（仍被限位夾住）。 | `can_control/hmi/app.py:1171`、`hmi/sweep.py:98`、`hmi/live.py:390`、`hmi/pose.py:282` | ✔（定義差異）；實際方向 PLAUSIBLE |
| 4 | 🔴 | 交付計畫「筆電 GUI 經 SSH 隧道連 IPC」**做不到**：SSH 只轉 TCP，DDS discovery 與資料走 UDP。10-07 的互通測試是直連乙太網，不是隧道。 | `docs/HANDOFF.md` §1；拓樸選項見附錄 C#1 | ✔（協定事實） |
| 5 | 🟠 | bus 不是 ERROR-ACTIVE 時，**所有 FD 釋放路徑都被擋**（欠送、重送、shutdown、safe poll），且 bus 靜默後 REC 可能不會自己恢復。整腿 MOTION 中一顆驅動器電源被扯（10-05 真發生過）就會進這個狀態。已登記「週一前不改安全層」，多顆前必須重新決定。 | `motor_runtime.py:212-226`、`:604`、`:702-705`、`:803-804`、`:850` | ✔ |
| 6 | 🟠 | driver 沒有步幅／斜率限制；`max_torque` 只限 tff、`max_velocity` 只限 v_des，kp·Δp 不受限；Enable 不檢查目前回授是否在限位內（3° 規則只在 GUI）。非 GUI 的 ROS client（站立序列、多顆）一步 1 rad、kp 20 ≈ 24.6 Nm。 | `panel_safety.py:166-182`；`motor_runtime.py:281-319` | ✔ |
| 7 | 🟠 | HMI 校準頁寫的是 **GUI 那台機器**的 `config/motors.json`，driver 讀 `joint_config_path`／`DEXMART_MOTOR_CONFIG`。拆機部署後校準寫到筆電、畫面說成功、IPC 沒生效。 | `hmi/app.py:1255`、`hmi/mock_source.py:14` | ✔ |
| 8 | 🟠 | 即時模式 F12 只送 `/motor/e_stop`，不逐顆送 Disable（設計 §3.8 承諾逐顆；`pose.estop` 有做）。e_stop 送不出去時沒有備援。 | `hmi/live.py:555-572` | ✔ |
| 9 | 🟠 | 20 Hz hold 走可靠 service，`reply_timeout_s=1.0` > driver 0.35 s；一個回覆遺失就全放力。有線 L2 幾乎碰不到，Wi-Fi／VPN／隧道會出事。 | `ros2/command_hold.py:39`；`hmi/live.py:112`、`hmi/pose.py:67`、`ros2/gui.py:275` | ✔ |
| 10 | 🟠 | `ROS_LOCALHOST_ONLY=1` 在 Lyrical **無效**（env hook 固定給 `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`）。台架 MOTION driver 對整個子網可見，含現在直連 IPC 的那條線。 | `bench_up.sh:20`、`hmi_clean.sh:18`、`ros_gate_b.sh:27`、`PROJECT_PLAN.md:129`、兩個測試 | ✔（實測 env） |
| 11 | 🟠 | `ros_gate_a.sh`／`ros_gate_b.sh` 預設 `IFACE=can0`，但 can0 現在是 SDK 台架。照 HANDOFF:87／227 直接打 `ros_gate_b.sh noload` 會重設 can0 並對 ID 1–15 送 FD，SDK 台架出力中的馬達會放力。 | `docs/checklists/ros_gate_b.sh:15`、`ros_gate_a.sh:11`；`HANDOFF.md:87,227` | ✔ |
| 12 | 🟠 | 手掃套用繞過 `leg_candidate` 防呆（自動設兩個旗標、`DEFAULTS` 補值不需確認、`NEAR_P_MAX` 只警告）；`/motor/set_mapping` 把 driver 記憶中的 12 slot 整份非原子寫回，會蓋掉 GUI 剛寫入的校準。 | `hmi/sweep.py:122-134`；`motor_node.py:437-460`、`motor_model.py:332` | ✔（set_mapping） |
| 13 | 🟠 | 開機自啟（DRT2-13）前提：launch 無 `on_exit`（driver 死了 systemd 不知道）；自訂 `params_file` 可覆蓋 `motor_tx_policy:=RX_ONLY`；鎖檔路徑靠 `XDG_RUNTIME_DIR`，system service 下 advisory lock 失效；fence stamp 依 service user 的 HOME 與 source tree。 | `system.launch.py:45-52`；`system.yaml:6-8`；`socketcan_transport.py:201`；`fence_stamp.py:19,39` | — |
| 14 | 🟠 | DRT2-12：`/joint_states` 時間戳是發佈當下（0–20 ms 誤差，輪詢關節可到 0.35 s）。DRT2-11：`/imu/data` 頻率不可設定（跟著 TPDO4 約 100 Hz）。修法與量測方法在附錄 C#7／#8。 | `motor_node.py:474,527`；`imu_node.py:157-158` | ✔（時間戳） |
| 15 | 🟠 | HMI 其他：已標定關節回授中斷後「目標＝實際」會對齊到錯的絕對角度；姿勢模式第一命令沒套 3° 規則（calf 靠擋塊時永遠進不了出力，每次 FC 一下再 FD）；整腿鏈進行中「放這顆」鏈不中止。 | `hmi/app.py:1630`；`hmi/pose.py:256`；`hmi/live.py:515-522` | — |
| 16 | 🟠 | IPC 測試與依賴：conftest 的 autouse fixture import PySide6，沒有它整個 `test_hmi*` 連純邏輯測試都 error；`pytest.StashKey` 需 ≥7（`requirements.txt` 沒寫）；`package.xml` 的 `python3-pyside6`／`python3-can` rosdep 解析問題；`bench_up.sh` 最後前景跑 GUI，IPC 無 PySide6 → driver 起來幾秒就被停。 | `tests/conftest.py:21-32`；`package.xml:15-16`；`bench_up.sh:67` | — |
| 17 | 🟡 | fence stamp 覆蓋缺口（一個 fence 測試因錯誤原因通過；沒斷言 `_send_locked` 唯一；MOTION 下不擋 FE；safe-poll 跳過與欠送 FD 不在 stamp 條件）；重複 `joint_name` 不被拒（持力關節可能無法單顆 Disable）；單次 ENOBUFS 就釋放關節（12 顆時 `tx_queue_len` 10 可能碰到）；executor 內呼叫 `ip` 最壞每 bus 阻 2 s；輪詢回授新鮮度餘裕只有 13 ms（實機 p99 337–376 ms vs 0.35 s，建議 poll 5→10 Hz）。 | 附錄 A#5–#8、C#10–#11 | — |
| 18 | 🟡 | 證據與路徑：`ros_gate_a.sh` 資料夾只到分鐘會覆寫證據；`config/motors.urdf_limits_proposal.json`、`motors.derived_proposal.json` 寫死台架絕對路徑（IPC 那個 fail）；`motors.json.bak-*` 未 ignore（6 個）；`docs/evidence/` 63 MB 持續成長。 | 附錄 E#7、#10、#12、#14 | — |

## 二、文件層（附錄 F）最重要的四點
1. **`docs/evidence/2026-10-06_ros_rr_leg_enable_motion_135440_logs/` 是第一次三顆同時 MOTION 的硬體紀錄**（FC 給 ID 1／2／3，三顆各約 14,335 個 MIT 幀、約 287 s），但 HANDOFF 零引用，反而寫「多顆同時出力做不到」「整腿未上實機」。當次授權與結果沒有紀錄。
2. HANDOFF §4 仍寫「只有 slot 6 可 Enable、所有 direction／zero 為 null」，與 config 的 7 個已填 slot 矛盾；`PROJECT_PLAN.md` L20／21／87／119／122／129／131、`README.md` L9／94／133／135／139、`CLAUDE.md` L82 同樣過期。
3. `docs/progress/` 最新仍是 2026-09-24（硬體結果擁有者空缺）；`motor_can_params.md` 沒有 ID 12；`evidence/README.md` 停在 09-27。
4. ID 6 與 ID 12 是否同一顆實體、Node ID 有沒有被改寫（SDO 寫入）：`UNKNOWN`，沒有任何紀錄。

## 三、要操作員決定的
1. **slot 6 與 slot 12**：在機器狗上重掃之前，要不要先把 `enabled_in_config` 設回 false？ID 6 和 ID 12 是不是同一顆、誰裝在 FL_calf？
2. **部署拓樸**：實際操作時筆電和 IPC 是不是有線在同一個區網？是的話直接跑 DDS（SSH 只用來管理），兩端都用 Humble；需要跨網段才考慮 zenoh。
3. **手掃「＋」的定義**：是否改成固定規則「＋＝URDF 正方向」（每種關節固定一個口訣），讓 3D 與姿勢檔可信？
4. **安全層要不要現在改**（項 2、5、6）：多顆 MOTION 前改 driver 的限位／FD 釋放邏輯，會動到 fence 檔、要重蓋 stamp 並重做單顆驗證。
5. **10-06 13:55 RR 三顆同時出力那次**：發生了什麼、結果如何、當時授權的範圍？要補進 HANDOFF 與 PROJECT_MEMORY。
6. **開機自啟的 policy**：只跑 `RX_ONLY`（出力時由操作員 SSH 手動以 MOTION 重啟）？
7. **DRT2-12 的同步定義與容許時間差**（要問 Gear）。

## 四、需上機確認（不是現在要修）
斷電後 raw p 是否不變（絕對／多圈）；站姿零點重現性（RR 10-05 vs 10-06 差 1.2°／1.7°／2.0°）；驅動器在 ±p_max 繞圈或飽和；MIT 中斷時驅動器保持設定點還是 0xD 放力；停 TX 後 ERROR-PASSIVE 能否自回；FD 後收 FC 的行為；12 顆 50 Hz 在 gs_usb 是否 ENOBUFS；筆電到 IPC 的 RTT 分布；Orin NX 上 50 Hz scheduler 負載；RL 手掃「＋」定義與 3D 方向是否一致。

## 五、沒問題的部分（摘要）
所有 TX 都經 `_send_locked`，RX_ONLY 全擋、FD_ONLY 比對完整 8 bytes；ID 只會 0x01–0x0F；無 Set Zero 呼叫者；Enable 與 safe-poll 的 TOCTOU 在同一把鎖下；關機 FD 在 join 之前；NaN／inf 三層擋；重複 motor_id 被拒；`mit_*` 與 SDO 讀值一致；HMI 晚到回覆一律補 Disable、放力路徑完整；校準寫入原子且先備份；證據目錄 append-only 成立；Python 3.10 語法 0 違規、driver 不需 GUI 套件；fence stamp 每機一份、部分執行不寫。

---
以下附錄 A–F 為各 agent 原始報告（主 session 僅整理格式，未改內容）。

---

## 附錄 A


1. 🔴 **POSITION/RAW_MIT 的位置限位只檢查目標值，不約束實際行程**。`can_control/panel_safety.py:178-182` 只比 `command.position`；`:184-200` 只有 VELOCITY 檢查目前回授位置；`motor_runtime.py:632` 每週期重驗的是不會變的命令欄位。kp=0 加 v 或 tff 的 POSITION/RAW_MIT 等於速度/力矩命令，沒有「目前位置須在範圍內、邊界不得往外推」規則；kp>0 時穩態點 p＝p_des＋(kd·v＋tff)/kp 可落在限位外。情境：MOTION 下 RR_hip 已 Enable，任何 ROS client 送 RAW_MIT position=0、v=1.0、kp=0、kd=2.0 每 0.1 s 重送 → 約 1 rad/s 轉，1 s 後越過限位，driver 不停（hip 無擋塊）。VELOCITY 同動作會在邊界停（`tests/test_velocity_limits.py:101`），RAW_MIT 無對應測試。`PROJECT_PLAN.md:91` 只對 VELOCITY 承諾邊界。CONFIRMED。建議：POSITION/RAW_MIT 也套回授位置檢查；或 kp=0 時 v、tff 須為 0；補對稱測試。
2. 🔴/🟢 **`motor_tx_policy` 被 `.strip().upper()` 正規化**（`motor_node.py:88`、`motor_runtime.py:94`；`tests/test_tx_policy_fence.py:56` 無小寫案例）。`motor_tx_policy:=motion` 或 YAML `motion` 都會以 MOTION 執行。嚴重度取決於 guard 比對是否分大小寫（agent 未讀 hooks）。建議兩處只接受精確字串，fence 測試加 `motion`、`Motion`、` MOTION` 必拒。driver 端 CONFIRMED。
3. 🟠 **bus 不是 ERROR-ACTIVE 時所有 FD 釋放路徑都被擋，且可能無法自行恢復**（已登記 PROJECT_MEMORY:60「週一前不改安全層」）。`motor_runtime.py:212-226` 不健康時清 `requested_enable` 但不送 FD；`:604` 排程器整輪跳過含欠送 FD 與 keepalive；`:803-804` safe poll 執行緒結束；`:850` `_send_exit_locked` 未就緒直接返回；`:702-705` shutdown FD 同樣被擋；RX 執行緒死亡路徑同（`:737`、`:749-760`）。情境：整腿 MOTION 中一顆驅動器電源被扯（10-05 14:32/14:47 真發生過，伴 ERROR-PASSIVE）→ 0.5 s 內轉不健康，bus 上所有已 Enable 馬達不再收 MIT 也收不到 FD；驅動器只在被定址才回覆（P-34），bus 靜默 REC 不遞減，可能卡在 ERROR-PASSIVE；之後關 driver 也不送 FD；關節依驅動器行為保持最後設定點，kp=0 RAW_MIT 會一直轉。ERROR-WARNING 同路徑。程式 CONFIRMED；REC 不恢復 PLAUSIBLE；驅動器 MIT 中斷行為 UNKNOWN。建議：多馬達前至少讓 FD（欠送、重送、shutdown）在 PASSIVE/WARNING 下仍能送，MIT 維持互鎖。
4. 🟠 **driver 無步幅/斜率限制；max_torque 只限 tff、max_velocity 只限 v_des**（`panel_safety.py:166-182`；`motor_runtime.py:281-319` Enable 不檢查回授與限位距離；3° 只在 HMI）。情境：RR_calf 停在 0.08 rad，`/motor/set_command` POSITION 1.31、kp=20 → kp·Δp≈24.6 Nm ≫ max_torque 3，驅動器 60 Nm 範圍不截斷；限位外 1 rad Enable 被接受後第一個目標＝1 rad 階躍。HMI 有 15°/s 斜坡和 soft kp，程式 client（站立序列、多馬達）沒有。CONFIRMED。建議 driver 端限 kp·|p_cmd−p_fb|+|tff| ≤ max_torque 或每週期步幅；Enable 要求回授在限位內（明確容許值）。
5. 🟡 **fence stamp 只靠 `_send_locked` 單元測試；一個 fence 測試因錯誤原因通過**（`tests/test_tx_policy_fence.py:84-94`、`fence_stamp.py:22-36`、`conftest.py:57-66`、`motor_runtime.py:895-902`）。(a) `test_enable_is_refused_without_motion_policy` 用 `default_motor_configs()` slot 6 motor_id=None，在 `_record_by_joint`（`:827-828`）就丟 UNASSIGNED，沒走到 `:296-297` 政策檢查；真正的測試在 `test_hold_release_timeout.py:318` 但 stamp 不要求。(b) 沒斷言 `_send_locked` 是唯一 `.send`。(c) MOTION 下 `_send_locked` 不擋 FE，Set Zero 只是沒有呼叫者。(d) safe-poll 跳過、欠送 FD、逾時、VELOCITY 邊界、FD_ONLY 不送 keepalive 都不在 stamp 條件內。(e) 雜湊清單不含 `setup.py` entry point 與 `__init__.py`。情境：改壞 `_safe_poll_loop` 跳過條件（`:809-810`）對持力關節送 FD，或 `_keepalive_locked` 直接 `self._transport.send`，fence 全過、stamp 寫入、socketcan 放行。CONFIRMED。
6. 🟡 **重複 joint_name 不被拒，持力關節可能無法單關節 Disable**（`motor_model.py:307-319` 只查 slot 與 motor_id；`motor_runtime.py:820-825`；`motor_node.py:437-449`；`multibus_runtime.py:178-192`）。情境：RR_hip 已 Enable 閒置 keepalive 中；HMI Mapping 把停用的 slot 11 joint_name 存成 "RR_hip" 成功寫入；之後 Disable/DISABLED 都回 "ambiguous joint_name" 不送 FD；排程器不看名稱 keepalive 繼續，只能 E-stop；重開 driver 載入同樣重複。CONFIRMED。建議 `validate_motor_configs` 拒重複 joint_name。
7. 🟡 **keepalive FC 會把外部 FD 已釋放的馬達拉回馬達模式**（`motor_runtime.py:676-685`）。MOTION 下關節已 Enable 無命令，操作員另終端 `cansend can1 001#FF…FD` 釋放，driver 不知道，回授過期後送 FC 重新進入馬達模式。PLAUSIBLE（FC 後是否出力 UNKNOWN）。建議檢查表註明：driver 持 bus 時只用 `/motor/enable false` 或 E-stop 釋放。
8. 🟡 **單一 MIT 送出失敗（含暫時佇列滿）就立刻釋放該關節**（`motor_runtime.py:644-650`；`socketcan_transport.py:172`；python-can 4.6.1 `send(timeout=None)`≡timeout 0，佇列滿直接 `CanOperationError`）。12 顆 MOTION 每 20 ms 約 12 個 MIT＋FD poll＋FC；can0 `tx_queue_len`=10（sysfs 讀到）。一次 ENOBUFS 被當故障 → `_disable_record_locked` → FD（FD 也可能失敗進 `_fd_pending`）；站立時該關節放力下垂。單顆看不到。程式 CONFIRMED；ENOBUFS 是否發生需上機。建議區分佇列滿與其他錯誤，同週期重試或連續 N 次才停。
9. 🟢 safe poll 因 bus 未就緒結束時不清 `_safe_poll_active`（`motor_runtime.py:803-804` return 跳過 `:816-818`；影響 `:439-440`），之後 `/motor/discover` 回 "stop safe feedback polling before discovery"。CONFIRMED。
10. 🟢 mit_* null 時回授用預設 ±12.5 解碼（`motor_runtime.py:230-236`、`motor_model.py:159`）；校準 slot 5/11 若驅動器 07-23=32，p 放大 3.9 倍寫成限位，補 3.2 後仍通過驗證但尺度錯。PLAUSIBLE。建議手掃前先 SDO 讀 07-23/24/25；mit null 時拒寫限位。
11. 🟢 multibus `release_status` 忽略 joint 參數（`multibus_runtime.py:271-272`）：同 bus 另一關節 Disable 時 FD 已送出卻回 "FD 未送出 (pending)"。CONFIRMED。

## 檢查過沒問題
所有 TX 經 `_send_locked`（唯一 `.send` 在 `motor_runtime.py:902`）；RX_ONLY 全擋、FD_ONLY 比對完整 8 bytes；執行中不能切 mock/socketcan；FD/FC ID 只會 0x01–0x0F；`pack_control` 拒與 FC/FD/FE 撞碼；無 SET_ZERO 呼叫；Enable+FC 與 poll 跳過+FD 同鎖（TOCTOU 安全）；retry/欠送 FD 排除 `requested_enable`；同週期同 ID 不交錯（故障釋放例外）；鎖順序安全；ROS 回呼單執行緒；排程器攔 Exception（但 `scheduler_running` 讀 `_running` 非 `is_alive()`）；SIGINT/SIGTERM/rclpy 先關 → finally → shutdown 在 join 前送 FD、`_transport` 鎖內設 None；0.35 s 命令/回授逾時、E-stop、fault、錯誤碼都 disable+FD，`_armed` 20 ms 內補 FD；參數啟動讀一次 read_only；system.yaml 不設 policy；launch 預設 mock/RX_ONLY；空/未知 policy 拒；multibus policy 傳每條 bus、全有或全無、目前 `bus: null` 用 multibus 會被拒；NaN/inf 三層擋；raw/joint 一致；限位須在 MIT 範圍內；kp/kd 不超協定上限；重複 motor_id 拒；bus 負載 12×50 Hz×(TX+RX)≈1200 f/s ≈ 1 Mbps 15%；`inspect_interface` 有 2.0 s timeout（HANDOFF backlog「未限時」已過時，但 `ip` 卡住時 `/motor/e_stop` 每 bus 最多延 2 s）；conftest 寫 stamp 條件嚴格（收集＝執行＝通過、無 deselect）。

## 需上機確認
每 20 ms 12 個 MIT 突發在 gs_usb（can0 tx_queue_len 10）是否 ENOBUFS；MIT 中斷時驅動器保持設定點或 0xD timeout 放力；停 TX 後 ERROR-PASSIVE 能否自回 ACTIVE；FD 後收 FC 驅動器保留什麼目標；keepalive 0.2 s 對逾時 0.35 s 在 3–12 顆的餘裕。

---

## 附錄 B


無 🔴：找不到 GUI 讓馬達出力超過 driver 0.35 s 命令逾時的路徑。

1. 🟠 **F12 在即時模式不逐顆送 Disable**（`can_control/hmi/live.py:555-572`）。`LiveController.estop` 停保持、清 `enabled`，只送 `/motor/e_stop`。設計 §3.8 寫「F12 仍是軟體急停加逐顆 Disable」，同檔 :16「every stop of a hold sends an explicit Disable」；`pose.estop` 有逐顆送；`tests/test_hmi_live.py:259-262` 只查 `estops == [True]`。情境：e_stop 沒送出（service 未 ready、send 例外、回覆 TRANSPORT_FAILED）時只顯示「請按實體急停」，無 Disable 備援，等 0.35 s 逾時；也拿掉 Gate C2 的補償（逐顆再送 Disable）。CONFIRMED。建議比照 `pose.estop`。
2. 🟠 **校準頁寫的是 GUI 主機上的 `config/motors.json`，不是 driver 讀的那份**（`hmi/app.py:1255`、`hmi/mock_source.py:14`；driver 讀 `joint_config_path` 或 `DEXMART_MOTOR_CONFIG`，`motor_node.py:53-58,78,92`）。筆電經 SSH 連 IPC 後，寫入、expect_old 比對、p_max 都用筆電檔；操作員按套用、重啟 driver，driver 仍用 IPC 舊值；畫面說已寫入實際沒生效。本機 bench 因 symlink 沒事。CONFIRMED。建議寫入目標用 driver 回報的設定路徑或 IPC 端寫入；不符拒寫。
3. 🟠 **已標定關節回授中斷後按「目標＝實際」重新對齊到錯的位置**（`hmi/app.py:1630-1631`＋`live.py:59-70`）。`Anchors.observe` 中斷時連 `frame_active` 關節的錨點也刪；`_once` 擋自動重建；之後 `realign(j, target, mv.position)` 錨點變（預覽目標, 實際 q）。情境：目標 0、RR_calf 實際 0.5 rad、閒置不回授→中斷→按「目標＝實際」→顯示 0°、3D 畫 0°，真實 28.6°；拉桿範圍偏移 0.5 rad。命令相對量、driver 夾限位，不越限不跳，但顯示絕對角度錯。CONFIRMED。建議 `frame_active` 錨點恆為 (position, position)。
4. 🟠 **姿勢模式第一個命令沒套 3° 規則**（`hmi/pose.py:256-257`）。第一命令＝`mv.position` 不夾限位、`confirm_enable` 無事前檢查。`--allow-pose-ros` 時 calf 靠擋塊在限位外→每顆先 FC→calf 第一命令被 driver `position safety limit exceeded` 拒→CommandHold 停→`release_all`。腿掛著時姿勢模式永遠進不了出力，每次都讓所有參與馬達 FC 一下再 FD（fail-closed，不亂動）。CONFIRMED。建議沿用 `OUTSIDE_OK_RAD`。
5. 🟡 **整腿出力進行中按「放這顆」鏈不中止**（`live.py:515-522`）。`release_joint` 不遞增 `_gen`、不清 `_leg`。情境：hip 已出力、thigh 等回覆，對 hip 按放這顆→thigh 成功後仍保持→`_leg_next` Enable calf→thigh/calf 出力、hip 鬆，違反「整腿不出力一半」。時間窗＝一次 RTT（SSH 幾百 ms）。CONFIRMED。
6. 🟡 **保持重送受 RTT 限制，SSH 延遲一跳就全部掉力**（`ros2/command_hold.py:99-100` vs `motor_runtime.py:619-620`）。CommandHold 等上一筆回覆（最多 1 s）才送下一筆，driver 收到間隔≈RTT+50 ms；RTT 跳 >0.3 s 觸發 0.35 s 逾時→FD→下一筆被拒（Enable is not requested）→全放力。fail-safe 但承重腿會掉。CONFIRMED。建議先上機量 RTT 分布；再決定在途重送或調 `command_timeout_sec`（操作員決定）。
7. 🟡 **Esc/F12 只在 HMI 視窗有焦點時有效**（`hmi/app.py:136-153`，application event filter 非全系統熱鍵；失焦無處理）。切到終端看 candump 按 Esc 無效，20 Hz 保持繼續。CONFIRMED。建議操作員決定（失焦提示或失焦放力）；之前以實體急停為準。
8. 🟢 `LiveEntryDialog`（`app.py:297-299`）仍寫「一次只有一顆出力」，已可多顆。
9. 🟢 出力中按「開始安全輪詢」無回應（`app.py:1824-1825` `poll(True)` 直接 return，無事件無 oplog）。
10. 🟢 `motors.json.bak-*` 寫在 `config/`（`sweep.py:165-167`），6 個未追蹤；建議改放 `~/dexmart_hmi_logs/`。

PLAUSIBLE（時間窗極小）：HoldButton `perf_counter` 計時，GUI 卡 >1 s 短按可能當成按滿；`confirm_enable` 鎖外送 Enable，與 executor 端放力交錯時靠晚到回覆 `_gen` 不符補 Disable，回覆遺失則無補送。

## 沒問題
NaN/inf 三層檢查；晚到回覆一律補 Disable（Esc/F12/status 過期/GUI 凍結/Enable 逾時都遞增 `_gen`）；鎖順序單向；20 Hz tick 與 status 在 executor 執行緒；callback 例外不停迴圈；跨執行緒經 queued signal；放力路徑：status >0.5 s、出力關節回授中斷、錨點作廢、CommandHold 停、GUI >1 s 無 heartbeat、換頁、關窗、SIGINT/TERM/HUP 都放力並送 Disable；GUI 被 kill 靠 driver 0.35 s；modal 巢狀迴圈計時器照跑、全域 Esc 在對話框有效、出力中不開 LiveEntryDialog；校準寫入比對 motor_id/expect_old、tmp 驗證→`os.replace`、`raw_p` 與 motor_model 一致、記錄期間 requested_enable/mode/motor_id 變動整次作廢；oplog 無密碼個資、無 20 Hz 洗版。

## 需上機確認
Enable 後無命令時 driver 用 FC keepalive 讓馬達無限期停在 motor mode（`motor_runtime.py:613-617`）；SSH 斷線時 Enable 回覆與 Disable 都送不到，馬達收 FC 無 MIT 的行為 UNKNOWN。Gate C2 根因 UNKNOWN。SSH RTT 分布與 0.35 s 餘裕。

未檢查：`test_hmi_app.py`、`test_hmi_calibrate_page.py`、`test_hmi_imu.py`、`test_hmi_urdf.py` 未跑完；`screens.py`、`charts.py`、`theme.py`、`prototype.py`、`build_assets.py`、`calibrate.py` 細節、`robot_view.py` 拖曳以外；driver executor 型態與服務處理順序。

---

## 附錄 C


1. 🔴 **「筆電 GUI 經 SSH 隧道連 IPC」照目前寫法做不到**。`ssh -L/-R` 只轉 TCP；Fast DDS discovery（SPDP multicast 7400）與資料走 UDP。10-07 互通測試是直連乙太網直接跑 DDS，不是隧道。CONFIRMED。選項：A 筆電與 IPC 同一 L2（有線或機上 Wi-Fi AP）直接 DDS，Wi-Fi 要用 IPC 上的 Fast DDS Discovery Server（`ROS_DISCOVERY_SERVER`）；B WireGuard（需 discovery server；MTU 1420，`MotorStatusArray` 2741 B 分片）；C rmw_zenoh 或 zenoh-bridge-ros2dds（可走 `ssh -L` 7447，但 TCP HOL、Linux 最小 RTO 200 ms，掉兩包就超 0.35 s；兩端須同 distro）；D Fast DDS TCP transport＋discovery server（XML，同 HOL）；E GUI 跑 IPC 用 VNC/X11（**VNC 把 deadman 反過來**：`GUI_STALE_S` `hmi/live.py:38` 只看 Qt 重繪，看不到 viewer，斷線機器人繼續出力；X11 斷線 Qt abort 不送 Disable）。建議 A，兩端釘 Humble。**要問操作員：實際操作時筆電是否與 IPC 有線同 L2？**
2. 🟠 **hold 走可靠 service，`reply_timeout_s=1.0` > 0.35 s**（`command_hold.py:39`；呼叫點 `ros2/gui.py:275`、`hmi/live.py:112`、`hmi/pose.py:67`）。一個回覆遺失→下次重送最快 1.0 s→driver 0.35 s 放力。service reliable 依序遞送，掉一個 datagram 後面全卡到 RTPS 修補；Fast DDS 3.6.2 `heartbeat_period {3,0}`。有線 L2 幾乎碰不到；Wi-Fi/VPN/隧道會出事。最小修法：三處傳 `reply_timeout_s=0.15`；真正修法 hold 改 best-effort `/motor_commands`，`motor_node.py:180` 的 sub 也要 best-effort（否則 INCOMPATIBLE），fence 檔要重蓋 stamp。
3. 🟠 **`ROS_LOCALHOST_ONLY=1` 在 Lyrical 上不起作用**（只認 `ROS_AUTOMATIC_DISCOVERY_RANGE`/`ROS_STATIC_PEERS`；未設時 env hook 給 SUBNET，實測）。受影響：`bench_up.sh:20`、`hmi_clean.sh:18`、`ros_gate_b.sh:27`、`PROJECT_PLAN.md:129`、`tests/test_ros_nodes_mock.py:51`、`tests/test_imu_node_drain.py:47`。後果：台架 MOTION driver（domain 78）對整個子網可見，台架 `enp3s0f1` 直連 IPC 同 domain 會互相干擾。CONFIRMED。修：`export ROS_DOMAIN_ID=$DOMAIN ROS_LOCALHOST_ONLY=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。
4. 🟠 **launch 沒 `on_exit` 也沒 respawn，autostart 偵測不到 driver 死掉**（`system.launch.py:45-52`）。driver 死後 launch 仍活、systemd Restart 不觸發。不加 respawn 是對的。mock SIGTERM 實測 exit=1 帶 traceback（`RCLError: publisher's context is invalid` at `motor_node.py:540`，`main()` 只接 ValueError/OSError/MotorRuntimeError/KeyboardInterrupt），finally 仍跑 shutdown（推論）。修：兩個 Node 加 `on_exit=Shutdown(reason=...)`；unit `KillSignal=SIGINT`。fence 檔。
5. 🟠 **autostart 只靠 launch 參數擋 MOTION 擋不住**：`system.yaml:6-8` 自註 node-scoped YAML 覆寫 launch 參數；自訂 `params_file` 有 `motor_tx_policy` 就覆蓋 `motor_tx_policy:=RX_ONLY`；`test_tx_policy_fence.py:116-119` 只查預設 system.yaml。CONFIRMED。修：`motor_node.py:88` 後加 `if tx_policy == "MOTION" and os.environ.get("DEXMART_FORBID_MOTION") == "1": raise ValueError(...)`，unit `Environment=DEXMART_FORBID_MOTION=1`，加 fence 測試。操作員決定：自啟只跑 RX_ONLY/FD_ONLY，出力時 SSH 手動 MOTION 重啟。
6. 🟠 **IPC 部署環境與 driver 假設不合**：鎖檔 `socketcan_transport.py:201` 用 `XDG_RUNTIME_DIR` 退 `/tmp`，system service 無 XDG（PrivateTmp 連 /tmp 都不同），advisory lock 失效→修：固定 `/run/lock/`；fence stamp `fence_stamp.py:19` `parents[1]` 含 `tests/`、`ros2_ws/...`，非 source tree＋`--symlink-install` 就 fail closed，`stamp_path()`（`:39`）依 service user HOME→IPC 必須 source tree＋symlink-install 且 fence 測試用 service user 跑；python-can 4.6.1 是 `pip --user`，只有 aaeon HOME 看得到，`package.xml:15` rosdep 解析到 apt 3.3.2 不符 `setup.py:18`；`python3-pyside6` 在 jammy 的 rosdep 解析未查。
7. 🟠 **DRT2-12：`/joint_states` 時間戳是發佈當下**（`motor_node.py:474`、`:527`；`imu_node.py:126` 在 RX 執行緒取 ROS 時間）。實機 candump：MIT 送出到回覆 p50 0.46–0.50 ms、p99 0.77–0.84 ms。出力關節戳記誤差 0–20 ms（發佈計時器與 scheduler 相位獨立）；只被輪詢的關節可到 0.35 s。馬達被輪詢才回覆（P-34），IMU 自跑 ~100 Hz，會拍頻；硬體同步取樣需 SYNC/TPDO 類型（SDO 寫入，操作員）。最小修法（fence 檔）：`_publish_state` 用 `last_feedback_time`（monotonic）換算：`oldest = min(r.state.last_feedback_time ...)`；`age = time.monotonic() - oldest`；`stamp = (now - Duration(nanoseconds=int(age*1e9))).to_msg()`。IMU 可選改用 `frame.timestamp`（python-can `SO_TIMESTAMPNS` kernel RX 時間，CLOCK_REALTIME）。量測：IPC 上 `candump -L any` 同時 `ros2 bag record /imu/data /joint_states /motor_status`（Humble 錄）；離線算 `e_imu = stamp − 0x488 幀 kernel ts`、`e_js = stamp − 最舊關節 0x01N 回覆 kernel ts`、各 topic 頻率、Δstamp std/p99、`/joint_states` 對最近 IMU 的 skew p50/p99/max，出力與輪詢分開；回報 `|e_imu|`、`|e_js|` p99 與 `|e_js − e_imu|` p99；改前改後各一次；門檻由操作員/Gear 定。FD_ONLY 安全輪詢就能量戳記誤差；50 Hz 迴圈需 MOTION（操作員）。
8. 🟠 **DRT2-11：`/imu/data` 頻率無法設定**（`imu_node.py:157-158` 只在 TPDO4 進來時發佈，≈裝置 TPDO 頻率 ~100 Hz）。改裝置頻率是 SDO download（操作員）。最小修法（非 fence）：`imu_decimation` 整數抽樣參數。任意 Hz 要問清楚。
9. 🟠 **拆機部署下 HMI 手掃寫 GUI 那台的 `motors.json`**（`hmi/app.py:1255`）。同 B#2。修：ROS 模式停用寫入，輸出檔案/diff，操作員在 IPC 套用；不要新增寫 config 的 service。
10. 🟡 **executor 裡呼叫 `ip` 阻擋所有 service**（`motor_node.py:200` 每 0.5 s `inspect_interface` subprocess，`interface_status.py:130` 逾時 2.0 s，與 `/motor/e_stop`、hold 同單執行緒 executor）。實測平均 28 ms；最壞每 bus 2 s，multibus 依序（`motor_node.py:239`）兩 bus 4 s；E-stop 延遲、hold 超 0.35 s 放力。CONFIRMED。修：健康輪詢改專用執行緒或獨立 callback group＋`MultiThreadedExecutor(2)`。
11. 🟡 **實機輪詢回授新鮮度餘裕只有 13 ms**（`…rl_motion_150006` candump，其他 ID 50 Hz MIT 時）：ID 4 p50 225 ms、p99 337 ms、>0.35 s 4/553；ID 9 p50 213、p99 376、2/123。回答 HANDOFF 待測項：大多可以，掉一次就 stale，第二顆 Enable 可能被拒。keepalive `_KEEPALIVE_AFTER_S` 0.1＋5 Hz＝0.3 s，對 0.35 只差 0.05。修：`motor_node.py:426` `rate_hz=5.0`→10.0（政策上限）。
12. 🟡 **跨 distro**：台架 Fast DDS 3.6.2，Humble 2.6.x；`sequence size exceeds remaining buffer` 推測 XTypes TypeInformation 格式差異（不影響收發）。Humble 不送 type hash，`dexmart_msgs` 兩端版本不一致**不會被偵測**，欄位錯位直接解成錯值，driver 限位只擋超限值。rosbag2 Humble sqlite3 vs 新版 mcap，Humble 讀 Lyrical bag 可能不行。建議 IPC 與筆電都 Humble（22.04 或 `ros:humble` 容器＋pip PySide6），同 commit 建置，每次發版在 IPC 跑 3.10 測試。
13. 🟡 **`bench_up.sh` Ctrl+C 時 candump 先死**（同 process group，driver 關機 FD 可能沒進 capture；關 GUI 視窗路徑沒問題）。PLAUSIBLE。修：`bench_up.sh:53` `setsid candump ... &`。
14. 🟡 `/motor_commands` sub reliable depth 10（`motor_node.py:180`）：不穩連線恢復時一次送進 10 筆舊命令當新命令。目前無 publisher。修 depth 1（採 #2 則 best-effort）。
15. 🟡 **IPC 只有一個板載 `can0`（500 kbps）**：馬達 1 Mbps 與 IMU 500 kbps 不能共用，兩節點同 per-interface 鎖名；`can0` 只能給 IMU；兩條馬達 bus 要 USB 轉接頭＋udev 固定名（`_validate_channel` 接受 ≤15 字元如 `can_front`，但 `bench_up.sh:12` 只收 `can[0-9]`）。介面名 UNKNOWN。
16. 🟢 50 Hz scheduler 台架實機撐得住：MIT 間隔 p50 20.00 ms、p99 27.6–32.9、max 35–67，>25 ms 3–7%；回覆 100%（ID 7 除外 6336/6394 線材）。driver 無 numpy。mock `_publish_state` p50 3.1 ms/p99 11 ms；`MotorStatusArray` 2741 B，50 Hz ≈1.1 Mbit/s（台架 load 7.7，不能推 Orin）。IPC 量法：fake transport 12 顆 enabled 跑 scheduler 量間隔（腳本含 MOTION 字串，操作員執行）。
17. 🟢 `start_gui:=true` 啟動舊 `gui.py`（`system.launch.py:53` `dexmart_ros_gui`），正式 HMI 無 console entry。
18. 🟢 1970 時鐘：安全計時全 monotonic；HMI stale 用本機收到時間；只影響 header 與 bag 時間軸跳一次。unit 不要依賴 `time-sync.target`（現場無 NTP）；用 chrony 以筆電當 server `makestep 1 3`；查 `timedatectl`、`/sys/class/rtc/rtc*/since_epoch`；RTC 電池 UNKNOWN；不用 `use_sim_time`。

## autostart unit 草稿（DRT2-13，未驗證）
`/etc/systemd/system/dexmart-drivers.service`：After/Requires `dexmart-can.service`（oneshot `ip link set … type can bitrate …` 或 systemd-networkd `[CAN] BitRate=`；確認 NetworkManager 不管 `can*`）；`User=aaeon`；`WorkingDirectory=/home/aaeon/robot_dog`；`Environment=ROS_DOMAIN_ID=<TBD> ROS_LOCALHOST_ONLY=0 DEXMART_FORBID_MOTION=1 PYTHONUNBUFFERED=1`；`ExecStart=/bin/bash -c 'source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash && exec ros2 launch dexmart_bringup system.launch.py motor_backend:=socketcan imu_backend:=socketcan motor_can_interfaces:=<TBD> imu_can_interface:=can0 motor_tx_policy:=RX_ONLY'`；`KillSignal=SIGINT`；`TimeoutStopSec=20`；`Restart=on-failure`；`RestartSec=3`；`StartLimitIntervalSec=60`/`StartLimitBurst=5`；不依賴 time-sync.target；journald。前提 #4/#5/#6 修改＋service user 跑過 fence 測試。測：拔網路線開機跑 mock，插上後確認 `ether0` 起來可被 discovery。

## 沒問題
`SocketcanBus.send` timeout=None 用 select 0 秒，`_lock` 內無阻塞 I/O；逾時全 monotonic；無死鎖（service/timer 短持鎖、無 callback 等 future、HMI `call_async`）；tx_policy strip/upper 後 runtime 驗證、不合法退出、預設有 fence 測試；關機 FD 在 join 前；IMU 獨立 process；3.10 語法 0 違規；qos_audit/launch_validator 乾淨。

未檢查：Humble/Fast DDS 2.6 端行為；rmw_zenoh 在 Humble；rosdep `python3-pyside6` jammy；IPC 核心數/RTC/WireGuard；HI14 TPDO 傳輸類型；multibus 雙 bus 時序。

---

## 附錄 D


## 發現（依嚴重度）

| 嚴重度 | 位置 | 問題 | 失敗情境 | 狀態 |
|---|---|---|---|---|
| 🔴 | `config/motors.json:98`（slot 6）、`:212`（slot 12）、`can_control/motor_manager.py:220` `request_enable` | slot 6／12 存的是台架值，卻 `enabled_in_config`＝`mapping_confirmed`＝true；`request_enable` 只查旗標、限位非 null、`mit_*` 齊全，不要求 `frame_active`，也沒有欄位標「只在台架量過」。HANDOFF:192 說 slot 6 的 −1.02／0.29 換關節後不能沿用；slot 12 零點目測、限位是台架連桿擋塊。 | 整機組裝時若 ID 6（有兩顆）或 ID 12 接上，driver 直接允許 Enable；slot 6 框架未啟用 q＝raw；各 calf 的 raw 原點差很多（ID 3 0.07..1.31、ID 9 −0.22..1.08、ID 12 −1.12..0.27），命令可能落在擋塊外，Kp 頂住擋塊。文件衝突：HANDOFF:192（裝到 FL_calf 的是 ID 6）vs :282（是 ID 12）。 | 設定/程式 CONFIRMED；實體後果 PLAUSIBLE |
| 🔴 | `can_control/hmi/app.py:1171`、`hmi/sweep.py:98`、`hmi/live.py:390`、`hmi/pose.py:282` | 手掃頁的 `direction` 用操作員自定的「＋」；3D 視圖、3D 拖拉、姿勢檔把 driver q 直接當 URDF q；舊 `calibrate.py` 量的是「往 URDF 正方向」。兩條路寫同一個欄位，定義不同。URDF 四條腿 hip 軸都是 `0 1 0`、rpy 0，無左右鏡像；實際 RR_hip、RL_hip 都是 −1，thigh/calf 左右相反。RR_thigh 實測 q −29.5..+119.8° vs URDF −90..+45°。 | 即時模式拖 3D 的 RL_hip 或 RR_hip 向上，真實關節可能反向（仍被實測限位夾住、15°/s）。`--allow-pose-ros` 姿勢模式左右對稱姿勢在一側反向。沒有程式或測試把手掃「＋」和 URDF 軸連起來。 | PLAUSIBLE；要確認 RL 手掃＋定義與 3D 方向 |
| 🟠 | `can_control/hmi/sweep.py:134`、`:37`、`:122-123` | 手掃套用繞過 `leg_candidate` 防呆：自動設 `enabled_in_config`/`mapping_confirmed`＝true；用 `DEFAULTS`（1.0/3.0/20/2）補 null 不需 `--confirm-copied-limits`；`NEAR_P_MAX` 只警告（`leg_candidate` 會擋）；`DEFAULTS` 註解「same motor type」無證據（hip/thigh 12.5/65/18 vs calf 3.2/65/60）。 | 行程接近 ±`mit_p_max` 的關節（繞圈/飽和 UNKNOWN）只出一行警告，按 1 秒就可 Enable。 | CONFIRMED |
| 🟠 | `can_control/ros2/motor_node.py:437-460` `_set_mapping` → `motor_model.py:332` `save_motor_configs` | `/motor/set_mapping` 把 driver 啟動時載入的 12 slot 整份寫回，非原子、無備份；換 ID 時舊馬達的 direction/zero/限位/enabled 原封保留，只把 `mapping_confirmed` 改 false。 | driver 不重啟、GUI 手掃套用 slot 1 後呼叫 set_mapping → 新校準被蓋掉無提示。或用它把 ID 6 搬到 slot 12 再手改 mapping_confirmed → 帶著前一顆的限位零點。 | 程式 CONFIRMED；觸發 PLAUSIBLE |
| 🟡 | `can_control/panel_safety.py:166-176`、`motor_runtime.py:281` `enable_motor` | `max_torque` 只限 `torque_ff`、`max_velocity` 只限 v 欄位，PD 輸出不受限；無單步位置跳變限制；Enable 不檢查目前回授是否在限位內。3° 規則只在 GUI（`live.py:214`）。 | 其他 ROS client：hip 甩到限位外（曾 raw +89.7°），Enable 成功，送 POSITION＝限位 Kp 20 → 一步跳回 ~30°，力矩 ≈ 20×0.5＝10 Nm ≫ `max_torque` 3。 | CONFIRMED |
| 🟡 | `motor_runtime.py:550-574` `joint_feedback` | `/joint_states` 混用座標：slot 6（框架未啟用）發 raw p，其他發 q，無標記。 | 下游把 slot 6 當關節角。 | CONFIRMED |
| 🟡 | `hmi/sweep.py:119`、`hmi/app.py:2697` | slot `mit_*` null（slot 5、11）時 `p_max` None 仍允許手掃，回授用預設 ±12.5 解碼，限位零點寫進檔；`MotorConfig` 用 `DEFAULT_LIMITS` 驗證放行（`motor_model.py:159`）。 | 之後補 `mit_p_max`＝3.2，比例差 3.9 倍，Enable 仍通過。 | CONFIRMED（目前 slot 未受影響） |
| 🟡 | `hmi/calibrate.py:129` `_usable` | 校準頁跳過 `frame_active` 的關節；7 個 slot 已啟用框架。 | 全部校準時這 7 顆只能用手掃頁，除非先清 direction/zero。 | CONFIRMED |
| 🟢 | `config/motors.json.bak-*` ×6 | 未 ignore；同一秒套用兩次第二份備份覆蓋第一份。 | `git add config/` 會帶進備份。 | CONFIRMED |
| 🟢 | `docs/motor_can_params.md:31` | 仍寫「ID 11、12 沒有回應」，10-05 已讀 ID 12。 | — | CONFIRMED |

## 座標公式（各檔）
- `motor_model.py:189-207`：q＝d·(p−z)，p＝z＋d·q；限位存 raw；不檢查 z 在限位內或 ±p_max 內。
- `motor_runtime.py:389`、`:573`：命令 q→p 後驗證；回授 p→q；無 `mit_limits` 用 DEFAULT（顯示用，Enable 拒絕）。
- `panel_safety.py`：全部 raw。`motor_node.py:556`：`/motor_status` 用 q，回報 frame_active/d/z。
- `hmi/live.py`：frame_active 恆等；未啟用 p＝p_a＋(q−q_a)（隱含 d＝+1）；3° 與首命令夾限位在 q（`:214`、`:372`）。
- `hmi/pose.py:48-53`：frame_active 恆等；MOCK p＝z＋d·q。
- `hmi/sweep.py:40-48`、`:98`、`:114-116`：raw＝z＋d·q；z＝站姿平台平均 raw；d＝操作員＋；限位 raw 各內縮 0.01。
- `hmi/calibrate.py:80`、`:272`：z＝ref_p−d·ref_q；d＝往 URDF 正方向；STAND_DEG 全 0。
- `leg_candidate.py:132`：raw 限位＝排序後 z＋d·q_lim（防呆最完整）。
- `joint_frame_derivation.py`：q＝d·(p−z)；約定 calf q>0＝伸。
- `hmi/urdf_model.py:174-194`：p＝p_a＋(q−q_a)；URDF∩raw；只用在未標定單顆。
- calf 方向一致：ID 3 +1、ID 9/12 −1，都對應 q>0＝伸。實測 q vs URDF：RR_thigh −29.5..+119.8 vs −90..+45；calf RR −68.3..+2.8、RL −67.5..+6.6、FL 台架 −44.5..+30.5 vs ±62。

## slot 狀態（request_enable 是否通過）
1/2/3 RR：T/T/T 通過（hip/thigh 無擋塊、操作員選範圍；calf 擋塊，垂下在限位外 ~0.5°）。4：拒絕。5：ID null、mit null。**6 FR_calf：T/T/F 通過，只在台架量過。** 7/8/9 RL：通過（7 線損；9 曾過轉事故）。10：拒絕。11：通用名、mit null。**12 FL_calf：通過，台架值、零點目測、can1 無回應。**
所有已 Enable slot 的 max_velocity/max_torque/max_kp/max_kd 都是 slot 6 複製的 1.0/3.0/20/2，無實測。

## 沒問題
重複 motor_id 會被拒；`mit_*` 與 SDO 讀值一致；mit null 時 Enable/命令拒絕；多 bus bus null 直接失敗；GUI 與 driver 讀同一份 motors.json（symlink 確認）；`apply_slot` 檢查 ID 與 expect_old、tmp→驗證→`os.replace`、先備份；手掃相鄰 >π 拒絕、回授斷 >2 s 拒絕、站姿須在內縮限位內；限位只取 raw min/max 與方向無關；`/motor_status` 限位轉 q 後排序；所有 slot 零點在限位內；Set Zero 未對外。

## 測試缺口
無測試載入實際 motors.json 做一致性（零點在限位內、enabled 都 frame_active、calf d 對應 q>0＝伸、mit 與 motor_can_params 一致）；無 request_enable 對框架未啟用 slot 的測試；無回授在限位外 Enable 與 Kp×Δp 上限測試；無 mit null 手掃測試；無 set_mapping 覆蓋測試；無手掃＋對 URDF 軸測試；`tests/test_sweep_calib.py:89` 把弱行為固定成預期。

## 需上機確認
斷電後 raw p 是否不變（絕對/多圈）UNKNOWN（ID 9 事故後碼值跳半個範圍）；站姿零點重現性（RR 10-05 vs 10-06：hip 1.2°、thigh 1.7°、calf 2.0°）；±p_max 繞圈或飽和 UNKNOWN；Kp 2.9 能否拉開靠擋塊的 calf、內縮 0.6° 會不會撞擋塊；RL 手掃＋定義與 3D 方向；台架連桿 vs 整機 calf 行程（ID 12）。

---

## 附錄 E


無確認 🔴；6 個 🟠。

| # | 位置 | 問題 | 情境 | 判定 | 修法 |
|---|---|---|---|---|---|
| 6（優先） | `docs/checklists/ros_gate_b.sh:15`、`ros_gate_a.sh:11`；`HANDOFF.md:87,227` | 預設 `IFACE=can0`，但 10-06 起 can0＝SDK 台架、can1＝機器狗；HANDOFF 仍寫「先重設 can0 … `ros_gate_b.sh noload`」 | Gate B 是長期許可，照文件打 `ros_gate_b.sh noload` 會 `sudo -n ip link set can0 down`（SDK session 可能在用）再對 ID 1–15 送 FD；SDK 台架上出力中的馬達（ID 6）扭力被放掉 | 程式 CONFIRMED；後果 PLAUSIBLE | 拿掉預設值，必須明確傳介面；更新 HANDOFF:87/227 |
| 1 | `tests/conftest.py:21-27`、`test_m2_fd_only.py:16`、`test_m2_feedback_limits.py:36` | autouse fixture 用字串 monkeypatch `can_control.hmi.sim_source`（import PySide6）；`test_m2_*` 無 `importorskip` | 無 PySide6 時 `test_hmi*` 127 error，連純邏輯的 live/calibrate/oplog/pose/imu/urdf 測試一起錯（`--noconftest` 同批 185 passed）；不加排除的 `pytest tests` 因 2 個收集錯誤中斷 | CONFIRMED（stub 模擬） | fixture 開頭 `if importlib.util.find_spec("PySide6") is None: return`；兩檔加 `pytest.importorskip("PySide6")` |
| 2 | `tests/conftest.py:32` | `pytest.StashKey` 需 pytest ≥7 | apt pytest 6.2.5 時 conftest import 失敗，全套跑不了、stamp 寫不出、driver 拒 socketcan；`requirements.txt` 無 pytest | CONFIRMED | `requirements.txt`/IPC 文件寫 `pytest>=7` |
| 3 | `fence_stamp.py:20`、`motor_node.py:165` | `PROJECT_ROOT = parents[1]`；非 `--symlink-install` 指到 site-packages，讀不到 `tests/`、`ros2_ws/...` | IPC 一般 `colcon build` 時 socketcan 一律拒（`cannot hash the TX fence files`），擋下但訊息誤導；rsync 沒 `-a`/`-l` 則 `ros2_ws/src/can_control -> ../..` 失效 | PLAUSIBLE | 部署文件列 `colcon build --symlink-install` 與 `rsync -a` 必要 |
| 4 | `package.xml:15-16`、`setup.py:17` | `exec_depend python3-pyside6` jammy 可能無 rosdep 定義；`python3-can` 解析到 apt 3.3.2 ≠ `>=4.6` | IPC `rosdep install` 失敗或裝到太舊 python-can | PLAUSIBLE | driver 不需 PySide6（已驗證）；拿掉 pyside6 exec_depend 或文件 `--skip-keys "python3-pyside6 python3-can"`，python-can 用 pip |
| 5 | `bench_up.sh:67`、`:21` | 最後前景跑 `hmi_clean.sh`（`/usr/bin/python3 -m can_control.hmi.app`）；寫死 `ROS_LOCALHOST_ONLY=1` | IPC 無 PySide6，GUI 啟動即失敗，EXIT trap 馬上 SIGINT driver（起來幾秒就停）；GUI 在別台跑時 localhost-only 看不到 driver | CONFIRMED | 加 `--no-gui`（`wait $LP`）；`ROS_LOCALHOST_ONLY` 可覆寫 |

🟡
- 7 `ros_gate_a.sh:13-14`：證據資料夾只到分鐘 `%H%M`＋`mkdir -p`，且在 fence/driver 檢查前建；同分鐘第二次會覆寫 `candump_*.log`、`launch.log`（違反 append-only）；abort 留空資料夾。修：比照 gate_b `%H%M%S`、檢查後 `mkdir`。CONFIRMED。
- 8 `bench_up.sh:52-53`：candump 與腳本同 process group 且自裝 SIGINT handler；終端 Ctrl+C 先殺 candump，關機 FD 不在 capture（16:32 那次是關 GUI 結束，不是 Ctrl+C）。PLAUSIBLE。修：`timeout -s INT 86400 candump …` 或 `setsid`。
- 9 五支 `.sh` 都 `source /opt/ros/lyrical/setup.bash`，無 `set -e`；IPC 印錯誤後繼續（install/setup.bash 串接建置時 underlay 應能跑）。修：`${ROS_DISTRO:-lyrical}` 或拿掉。
- 10 `config/motors.urdf_limits_proposal.json:8`、`config/motors.derived_proposal.json:5`（寫入端 `urdf_limits.py:401`，讀取端 `tests/test_urdf_limits.py:94`）：`str(URDF_PATH)` 寫入台架絕對路徑；任何其他 checkout 失敗（IPC 的 1 個 fail）。CONFIRMED。修：相對 repo 根（`poses.py` 的 `_rel` 已這樣做），測試 `ROOT / path`；只改 path 欄位，sha 不變。
- 11 `bench_up.sh:36`、`ros_gate_b.sh:51` `mkdir "$D"` 無 `-p`：IPC rsync 排除 `docs/evidence` 時上層不存在，mkdir 失敗印「exists (evidence is append-only)」原因寫錯；IPC 那 3 個 FileNotFoundError 同因（rsync 程序要改）。CONFIRMED。
- 12 `sweep.py:166`、`.gitignore`：`motors.json.bak-*` 未 ignore。修：`.gitignore` 加 `config/motors.json.bak-*`。CONFIRMED。
- 13 `tests/test_hmi_pose_app.py:152`（`_window` :60-71）：放寬 `command_timeout_s`、`gui_stale_s` 但沒放寬回授新鮮度；負載下重現 `assert '參與・無回授' == '參與'`；`test_hmi_sweep_page` 404 s、`test_toolbar_and_panel_fit[size0]` 198 s。CONFIRMED。修：固定 sim 時鐘或放寬 stale 門檻。
- 14 `docs/evidence/` 已追蹤 63 MB、`.git` 49 MB，單一 candump 3–7 MB，每台架日 +10–20 MB。修：git-lfs 或新檔 xz。

🟢
- `bench_up.sh:35` 名稱＋policy 進資料夾名（`rl_motion_motion`）。
- `hmi/poses.py:17` `POSES_DIR`＝repo 內 `config/poses/` 未 ignore。
- `SHA256SUMS.txt` 24 個不符：已登記（P-5、CONTEXT_INDEX #9）。

## 沒問題
3.10 相容：`ast.parse(feature_version=(3,10))` 95 個 .py＋heredoc＋`-c` 全過；PEP 701 f-string 0；`tomllib`/`Self`/`StrEnum`/`ExceptionGroup`/PEP 695/`datetime.UTC`/`batched`/`TaskGroup`/`Path.walk` 0；`(str, Enum)` format 非 GUI 路徑未用於 f-string。driver 不需 GUI 套件（擋 PySide6/numpy/vtk/usb/gs_usb/yaml/rclpy 後 runtime、manager、socketcan、node6_cli、sdo_preflight、leg_candidate、hmi.sweep 都 import 成功；`urdf_limits` 需 numpy 但離線）。fence stamp 寫 `$XDG_STATE_HOME/dexmart/` repo 外、每機一份；部分執行/`--collect-only` 不寫；digest 只算內容，`root` 不檢查（設計如此）；`FENCE_FILES` 套件內 import 封閉。`__pycache__` 已 ignore；無金鑰；文件引用路徑都在；CLAUDE.md 與 zh-TW 同步；`setup.cfg` testpaths 避免 symlink 遞迴；launch `LaunchConfiguration` 當 default Humble 支援；IDL 原生。

## 需上機確認（IPC）
Humble 上 `colcon build --symlink-install`、`rosdep resolve python3-pyside6 python3-can`；mock `ros2 launch`；`test_ros_nodes_mock.py`（sourced＋`/usr/bin/python3`）；Humble rclpy SIGINT 丟 `KeyboardInterrupt` 或 `ExternalShutdownException`（`main` 只接前者，finally 仍送 FD）；`get_logger().warning` 在 Humble；pip python-can 4.6.1 `/usr/bin/python3` 看不看得到（bench_up 與 gate 腳本用它）。

---

## 附錄 F


## 任務 1：過期或矛盾的敘述

- 1.1 HANDOFF 標頭「最後更新 2026-10-04」，§6 已有 10-06 晚、10-07 條目（+28 行未 commit）。修：改標頭與 §1 L9，commit。
- 1.2（最嚴重）HANDOFF §4 L193「只有 slot 6 可 Enable、所有槽 direction/zero_offset null」；實際 config 槽 1、2、3、7、8、9、12 都 enabled、mapping_confirmed、有方向零點限位，只有槽 6 的 direction/zero null。同類過期：§5 L215、L217、L229、L208。修：§4 改成逐顆表格，§5 刪過期條。
- 1.3 「ID 6 會裝在第 12 顆」（§4 L192）與「ID 12 是第 12 顆」（§6 L282）並存；ID 6 與 ID 12 是否同一顆實體 `UNKNOWN`；若同一顆則 Node ID 改寫是 SDO 寫入（操作員專屬），無任何紀錄；`README.md` L141「No drive EEPROM write」無法稽核。修：§4 合併成一條標 UNKNOWN，問操作員；PROJECT_MEMORY §5 加列。
- 1.4 §6 的「未 commit」標記（L266–282）全部過期，對應 commit `bb62344`、`7fa1d43`、`9bf66ad`、`d4cb0a6`、`c07fdd7`、`1a13b4b`、`862c63b`、`7a1ce36`、`540793f`。`.bak-*` 有 6 個，HANDOFF 只提 3 個。
- 1.5 §3 L176 測試數字停在 10-05 01:33；10-06 569 passed／1 failed、IPC 291/4 都只在 §6。
- 1.6 硬體結果擁有者空缺：`docs/progress/` 最新仍是 2026-09-24，§9 寫「Motor ROS 2 hardware TX path：NOT_STARTED」；HANDOFF L3 自稱不維護硬體事實但 §3/§6 就是所在。修：新增 `docs/progress/2026-10-07_hardware_ros2_progress.md`。
- 1.7 `README.md` L9、L94（Enable 停輪詢，已於 10-06 改）、L133、L135、L139 過期，L96 與 L139 自相矛盾。
- 1.8 `docs/PROJECT_PLAN.md`（權威）過期：L20、L21（Lyrical/3.14）、L87、L119、L122、L129、L131（Motor 6 限位阻塞「須先解決」與大量 MOTION 並存無說明）。
- 1.9 `CLAUDE.md` L82／`CLAUDE_zh-TW.md` L84／`REPO_MAP.md`：「slots 11–12 generic」，槽 12 已是 FL_calf。
- 1.10 上層 `Dexmart/README.md`「ROS 2 對實體馬達控制尚未驗證」與 HANDOFF §3 矛盾；授權描述比 CLAUDE.md 嚴。
- 1.11 PROJECT_MEMORY §1 L11、L16–17、P-14、§3 L36 過期（git 根、remote 名、Joint NN）。
- 1.12 `docs/motor_can_params.md` 沒有 ID 12（`2026-10-05_preflight_node12_104959.jsonl` 存在，`09-19`=12）；ID 10 狀態未更新。
- 1.13 `docs/evidence/README.md` 停在 09-27，之後約 45 個檔案/目錄未索引。
- 1.14 HANDOVER_GUIDE（09-27）、`docs/acceptance/acceptance_checklist.md` §B「只驗 6 號」、B2 IPC 型號 UNKNOWN 過期。
- 1.15 CONTEXT_INDEX §3 路由指向 CLAUDE.md MUST（已不列阻塞）與 progress §10–11（09-24）；標頭 10-04。

## 任務 2：具名阻塞項

| 阻塞項 | 現況 | 問題 |
|---|---|---|
| `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK` | 未變，runtime 只支援 0x01–0x0F | 無 |
| `JOINT_LIMIT_SOURCE_UNRESOLVED` | 09-30 縮小後未再更新；10-01 連桿修好、10-06 calf 擋塊、大量 MOTION 都沒補列 | HANDOFF §4、CLAUDE.md MUST 都不列 |
| Gate C2「19 秒沒 FD」 | 根因 UNKNOWN；ID 12 三輪 0.020 s 未重現；「是否算前提達成」操作員待決定 | HANDOFF §4 清單沒列 |
| `NEAR_P_MAX`/`WRAP_SUSPECT`/`P_MAX_UNKNOWN`/`DIRECTION_NOT_MEASURED` | 驅動器在 ±p_max 繞回或飽和 UNKNOWN；ID 9 曾到 +2.94/3.2 且現在 enabled | 無 |

PROJECT_MEMORY §5 缺列：10-05「calf/hip 未做單顆 MOTION」更正；thigh direction −1→+1（HANDOFF L275 仍寫 −1，自相矛盾）；「各端是擋塊」(10-01) 被「hip/thigh 無擋塊」取代；「只驗 6 號」被 RR/RL/ID 12 取代；「只有槽 6 可 Enable」被取代；「ID 6＝FR_calf」被取代。A1 被取代有列（L141）但 §3 L52、HANDOFF §2.6/§4 L201、README L94 沒加指標。

## 任務 3：證據紀律

- 3.1 HANDOFF 引用的 evidence 路徑都存在且 tracked；`git log --diff-filter=MDR -- docs/evidence` 為空（append-only 成立）。
- 3.2 10-05/06 共 24 個證據資料夾，只有 `…rl_motion_motion_163215_logs` 有 `command.txt`。
- 3.3 `…rl_motion_155147_logs` candump 0 位元組、無 launch.log；`…rl_motion_155221_logs` 無 launch.log、名為 motion 但無 FC/MIT、665 個 `20000024` 錯誤幀、HANDOFF 未引用；`…leg123_fd_only_145715_logs` 空目錄未 tracked；`…163215` 只有 ID 10/12 回覆，HANDOFF L272「也回覆」易誤讀。
- 3.4（重要）`2026-10-06_ros_rr_leg_enable_motion_135440_logs/`：FC 送 ID 1/2/3 各一次（13:55:31），三顆同時 MIT 各約 14,335 幀、約 287 s，到 14:00:17；文件零引用；HANDOFF L266 反而寫「多顆同時出力做不到」、L267 寫整腿「未上實機」。第一次多顆同時出力硬體紀錄，無授權紀錄、無結果口述。
- 3.5 無證據路徑的硬體宣稱：L239（晚間 FD 探測）、L273（ID 6 200 FD）、L274（拆線探測）、L246–264（IPC）、L282(6)；手掃來源 `~/dexmart_hmi_logs/sweep_*.json` 與 oplog 在 repo 外，但 motors.json 的方向零點限位由它們寫入。修：複製進 evidence。
- 3.6 核對相符：L276 ID 1/2/3 MIT 幀數、L271 ID 4 1107/1395、L282 ID 12 三輪。
- 3.7 `…rl_motion_150006_logs` 內 ID 1/2/3 全程無回覆，HANDOFF L271 漏寫；各 run 的 can1 成員集合不同，沒有「匯流排成員矩陣」。

## 任務 4：逐馬達矩陣（摘要；全文見 agent 原報告）

- ID 1/2/3（RR）：enabled；方向＝手掃＋口述；限位＝手掃（hip/thigh 無擋塊，calf 擋塊）；零點＝站姿手擺 UNVERIFIED；單顆 MOTION 10-05（用重掃前的限位零點，重掃後無單顆紀錄）；多顆 10-06 13:55（未記錄）。
- ID 4：未啟用；can1 約 79% 回覆，原因 UNKNOWN。ID 5：無馬達。
- ID 6：enabled 但 direction/zero null；限位是連桿彎曲時量的，修好後重量未寫入；兩顆實體都叫 ID 6。
- ID 7/8/9（RL）：enabled；方向手掃套用、無口述確認；ID 7 回授斷續（線損）；ID 9 09-29 過轉事故「修復並重量零點後才列入」卻無修復紀錄即 enabled 並 MOTION。
- ID 10：未啟用，CAN 讀不到參數。ID 11：無馬達。
- ID 12：enabled；零點目測 UNVERIFIED；速度/力矩/Kp/Kd 沿用 slot 6；斷電後原始 p 是否不變 UNKNOWN（適用所有零點）。
- 全部：無龍門架、無 Gate 驗證；12 顆同匯流排、IMU 與馬達同時未做。

## 任務 5：Jira 對照

- DRT2-9：已完成；缺 IPC 專節、`test_urdf_limits` 絕對路徑 bug、NTP、Humble/Docker 決策、CLAUDE.md/PLAN 仍寫 Lyrical；IPC 是否 3 個 CAN 通道 UNKNOWN（只見 can0）。
- DRT2-10：IPC 上接線/介面/bitrate 零紀錄；ROS driver 對真 HI14 硬體證據未做（acceptance B5）；軸向 PROVISIONAL；yaw 範圍 UNKNOWN。
- DRT2-11：**沒有可設定的發佈頻率參數**（`mock_rate_hz` 只管 mock）。
- DRT2-12：修法未實作；量測工具未寫；定義與容許差待決；NTP。
- DRT2-13：repo 無 systemd；socketcan 啟動需 fence stamp（`~/.local/state/dexmart/fence_stamp.json`）；自啟只能 RX_ONLY/FD_ONLY。
- DRT2-14：repo 內無文件；交付前清理：`/etc/sudoers.d/aaeon`、nmcli `bench-link`、apt SOCKS proxy。
- DRT2-15：acceptance 範圍過期；D2 無人寫；馬達 commissioning/校準無 Jira issue。
- 矛盾：HANDOFF L241「IMU 只剩 timestamp」vs §3/§4/B5（IMU ROS driver 硬體驗證未做）。

## 任務 6：安全規則漂移

- 6.1 沒有文件指示 Claude 可跑 MOTION/FC/MIT。
- 6.2 `Dexmart/README.md`、`docs/README.md` L27、`docs/todolist.md` L5 比 CLAUDE.md 嚴（當次授權）。修：改成「依 CLAUDE.md」。
- 6.3 多顆同時致能：程式只檢查 config 欄位，不檢查「個別驗證過」；擴充接頭 UNKNOWN；10-06 13:55 RR 三顆同時 MOTION 用的是重掃前單顆測試＋重掃後限位，當次授權無紀錄。
- 6.4 `mapping_confirmed` 語意漂移：PLAN L90 說「已驗證」，實際是操作員 sed/GUI 寫入的斷言。
- 6.5 IPC 遠端操作（apt、nmcli bench-link、對時、sudoers）規則範圍未定義，HANDOFF 用被動語態未記授權。
- 6.6 L274 FD 探測只寫「未 Enable」沒寫「無承重」；L239 對未上電馬達送 FD 造成 ERROR-PASSIVE，與 P-26 同類。

## 一致可信的文件
CLAUDE.md/zh-TW 安全規則與 Gate 表（除 L82/L84）；HARNESS.md、WORKFLOW.md 規則；PROJECT_MEMORY §5 L111/133/134/139/141、P-26、P-32–36；09-24 progress 內部一致；10-01 evidence SUMMARY/ADDENDUM；CONTEXT_INDEX §5 #14；Monday 檢查表 §3–5、§7；evidence append-only 成立。

主要待修：HANDOFF（§4、§5、標頭、§6 標記）、PROJECT_PLAN（L20/21/87/119/122/129/131）、README（L9/94/133/135/139）、PROJECT_MEMORY（§1 L11、§3 L36、§5 補列）、motor_can_params（ID 12）、Dexmart/README、docs/README L27、todolist L5、acceptance §B、新增 progress 2026-10-07。
