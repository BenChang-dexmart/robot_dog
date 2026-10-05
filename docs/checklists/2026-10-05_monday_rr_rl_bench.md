# 週一台架：RR 腿（ID 1／2／3）依 GUI 指令動，接著 RL 腿（ID 7／8／9）

**性質：** 準備文件，不是證據；結果另存 `docs/evidence/` 新日期資料夾（只新增、不改既有檔）。**`MOTION`、Enable、任何 MIT 命令只由操作員在自己的終端機／GUI 執行**；FD_ONLY 與讀取由 Claude 或操作員做。這份準備不是授權，授權只在你當次下令時成立。
**備好日期：** 2026-10-04。全部軟體都是 mock／離線驗過，**沒有一項在實機上驗證**。
**順序決定（操作員 2026-10-04）：** 先單顆、再三顆；三顆姿勢模式要等第 4 部分（19 秒問題）通過。
**依據：** `docs/design/2026-10-04_urdf_sim_limits.md`、`docs/checklists/2026-10-02_bench_day_plan.md`、`2026-10-01_hmi_phase2_test.md`、`2026-10-01_leg123_fd_only_procedure.md`。

## 0. 每次開始前（共用）

- [ ] 腿懸空、不承重；實體急停在手邊，旁邊有人。
- [ ] 這一部分要用的馬達上電，其他斷電；沒有 DEXMART driver 在跑：`pgrep -fa 'dexmart_(motor|imu)_driver'` 應無輸出。
- [ ] 馬達全部上電**之後**再重設 `can0`（`PROJECT_MEMORY` P-26），確認 `ERROR-ACTIVE 1000000`：
  ```bash
  cd ~/桌面/Dexmart/robot_dog
  sudo ip link set can0 down && sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up
  ip -details link show can0 | grep -E "can state|bitrate"
  /usr/bin/python3 -c "from can_control import fence_stamp; print(fence_stamp.stamp_status())"   # 回傳 (bool, 說明)，第一個要 True
  ```
- [ ] driver 程式在 10-04 改過（`motor_runtime.py` 的 FD 補送）。fence stamp 若不是 True：`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/test_tx_policy_fence.py -q`。
- [ ] `ros2_ws/install` 要是 10-04 之後重建的：`/motor_status` 的 IDL 在 10-03 加了 `frame_active`／`direction`／`zero_offset`／`mapping_confirmed`，舊的 install 沒有這些欄位，GUI 與 driver 會對不上。檢查：`grep -Rl frame_active ros2_ws/install | head -1` 要有輸出（用 `-R`：`--symlink-install` 的檔案是符號連結，`-r` 會漏掉）；沒有就 `( cd ros2_ws && rm -rf build install log && source /opt/ros/lyrical/setup.bash && colcon build --symlink-install )`（離線、不碰 CAN；括號讓目前資料夾不變；10-04 18:41 已重建過，當時的 install 有新欄位）。

## 1. RR：FD_ONLY 量站立姿勢、方向、行程（馬達不出力）

1. 終端機 A 錄 CAN、終端機 B 起 `FD_ONLY` driver：照 `2026-10-01_leg123_fd_only_procedure.md` 第 3、4 節（`motor_tx_policy:=FD_ONLY`、`start_gui:=false`、`ROS_DOMAIN_ID=78`）。
2. 終端機 C：`docs/checklists/hmi_clean.sh 78 --ros`。診斷頁開「安全輪詢」，總表頁確認 slot 1、2、3 有回授。
3. 切到**校準**頁，選 RR。步驟卡第 1 步會寫出站立角度（URDF 關節角，來自提案檔 `stand_q_rad`，目前 hip 0°、thigh 0°、calf 0°，也就是 URDF 零位）。這個姿勢在模擬裡就是站立：腳掌在大腿關節軸正下方（8 mm 內）、低約 0.29 m、膝蓋彎約 90° 朝後；沒算重心與力矩，是否與實機站姿相同：`UNKNOWN`。把 RR 腿**用手**擺成這個姿勢，腿不承重；目前站立角度＝零位 0／0／0，所以姿勢頁按「重置」的 3D 目標窗是同一個姿勢，可以對照（站立角度改了就不是）。
4. 同一頁按「擷取站立姿勢」（零點偏移 `zero_offset` ＝ 站立 p − 方向 × 站立角度，要有方向才算得出來；站立角度是 0 時等於站立 p。站立角度不是 0 時，方向錯了 `zero_offset` 會偏兩倍的站立角度，要先實測方向再相信它）。
5. **方向：** 一次一個關節，往 URDF 正方向轉一點（hip＝腳往機身右側；thigh＝腳往後；calf＝膝蓋打開），按該列「量方向」。推算值是 hip −1、thigh +1、calf +1（`DERIVED_UNVERIFIED`），以實測為準；ID 3 與 ID 6 的方向有衝突，這次一起記下。
6. 打開「記錄行程」，一次一個關節慢慢掃過全行程、兩端都頂到機構擋塊，口述確認是擋塊；記下哪一端是哪個實體方向。
7. 「儲存」。校準頁會顯示儲存路徑與下一步指令。把 json／txt 路徑記下。
8. **判讀：** 看有效限位欄與旗標。`OBSERVED_TRAVEL_INSIDE_PROPOSAL` 代表機構擋塊比模擬限位更近（有效限位已取較小者）；`SHORT_TRAVEL`、`NO_*` 代表資料不足，補量；`OBSERVED_TRAVEL_OUTSIDE_URDF_LIMIT` 是**警告**：實測行程比 URDF 寬（RR_thigh 10-01 量到 155.7°、URDF 只有 135°，預期會出現），有效限位仍取模擬提案；但若超出量大到不合理（幾十度以上），先懷疑站立姿勢擺錯或方向量反，重擷取；`WRAP_SUSPECT` 代表原始位置跳超過 180°，按「清除行程」重掃並重量方向；`EFFECTIVE_LIMIT_EXCLUDES_REFERENCE` 代表掃出來的行程沒包到站立姿勢（先掃過站立點），補掃。
   - **零點的準確度＝手擺姿勢跟模擬站立角度的吻合度。** 校準頁假設你擺的就是步驟卡寫的站立角度；擺偏幾度，`zero_offset` 就偏幾度。每個關節用量角器或水平尺核對，擺不準的記下實際角度（照片或口述），交給 Claude 修正；這就是「模擬站立角度與實機的差」。

## 2. 產生候選設定、操作員核准

```bash
cd ~/桌面/Dexmart/robot_dog
CAL=$(ls -t ~/dexmart_hmi_logs/calibration_RR_*.json | head -1); echo "$CAL"   # GUI「儲存」的最新一份（預設 --log-dir）；不是這份就手動指定
python3 -m can_control.leg_candidate --leg RR --calibration "$CAL"
```

- 輸出 `config/motors.RR_candidate.json` 與 `.notes.json`；**不會寫 `config/motors.json`**。
- 重跑前先把舊的 candidate 與 `.notes.json` 檔移走：兩個檔只要有一個已存在，工具就拒絕覆寫。例：`T=scratch/old_candidates/$(date +%H%M%S) && mkdir -p "$T" && mv -n config/motors.RR_candidate*.json "$T/"`（`.notes.json` 也符合這個萬用字元；帶時間戳、`mv -n` 不覆蓋，`scratch/` 不在版本控制內）。
- 缺站立姿勢、方向或行程時工具會拒絕；`--allow-sim-only` 只用模擬提案（未掃行程），不建議上實機。
- `max_velocity／max_torque／max_kp／max_kd` 是從 slot 6 複製的**提案值**（1.0 rad/s、3.0 Nm、Kp 20、Kd 2）：hip 與 thigh 的馬達力矩範圍不同，**你決定**；notes 檔有標註。
- **你的實體確認（我不替你勾）：** 對應（1＝RR_hip、2＝RR_thigh、3＝RR_calf）、方向、限位。確認後重跑：`--mapping-confirmed` 對整條腿；`--enable` 要**逐關節點名**，一次只開你要測的那顆，例如第 3 部分先測 3 號：`--mapping-confirmed --enable RR_calf --confirm-copied-limits`。只要被點名的關節有任何一個欄位是從 slot 6 複製來的，就必須加 `--confirm-copied-limits`，那是你對「這顆馬達用這些速度／力矩／Kp／Kd」的確認；沒加會被拒絕。`--enable` 一定要同時給 `--mapping-confirmed`（沒給會被拒絕）；`--mapping-confirmed` 是整條腿，三顆都要在第 1 部分量完方向與行程，任何一顆有旗標（`NO_TRAVEL`、`DIRECTION_NOT_MEASURED` 等）就整條被拒，補量再重跑。換下一顆（RR_thigh、RR_hip）再重跑一次（先移走舊檔）。**不要手改候選檔的 `mapping_confirmed`、`enabled_in_config`：** driver 只看 `enabled_in_config`，單顆即時模式不讀 `mapping_confirmed`，手改等於把 `DIRECTION_NOT_MEASURED`、`LIMITS_FROM_SIMULATION_ONLY` 的值直接送上馬達。
- **候選檔的行為（10-04 深夜改，mock／離線）：** (1) 實測行程超出 URDF 限位（`OBSERVED_TRAVEL_OUTSIDE_URDF_LIMIT`）只是警告、記在 notes 的 `warnings`，不再擋；RR_thigh 10-01 量到 155.7°、URDF 只有 135°，擋的話整條腿永遠產生不出候選檔；有效限位仍是「模擬提案 ∩ 實測行程內縮 margin」。(2) 本腿以外的槽（含 slot 6）一律寫 `enabled_in_config`＝false，notes 的 `other_slots_disabled` 列出；slot 6 只當速度／力矩／Kp／Kd 的值來源。(3) `WRAP_SUSPECT`（相鄰兩筆原始 p 跳超過 π）與 `NEAR_P_MAX`（站立點或擋塊離 `mit_p_max` 0.3 rad 內）會擋 `--mapping-confirmed`／`--enable`：驅動器在 ±`mit_p_max` 是繞回還是飽和是 `UNKNOWN`，繞回會讓量方向量反、行程被撐成約 2×`mit_p_max`；ID 9（RL_calf）09-29 在 +2.94 rad、`mit_p_max` 3.2，最可能碰到，碰到就先量驅動器行為，不要繞過。(4) `--margin-deg` 只接受 0～45 的有限值。
- 審過的候選檔如何成為正式 `config/motors.json`，由你手動複製；那一步我不做。

## 3. RR 單顆出力（`MOTION`，操作員執行）

**先結束第 1 部分**：照 `2026-10-01_leg123_fd_only_procedure.md` §7（停安全輪詢、關 GUI、Ctrl-C driver、停 candump）；舊 driver 沒停，MOTION driver 會被 advisory lock 擋下，舊 GUI 也會留著。**ID 6（slot 6；設定檔裡 `enabled_in_config`＝true，但依 `PROJECT_MEMORY` 它在 Gate 驗證前不算 commissioned，而且 `max_position` 0.29 比連桿修好後重量的高端 0.2704 還高）要斷電**：每份候選檔都帶著 slot 6 的 `enabled_in_config`、`mapping_confirmed`＝true，它若在匯流排上，即時模式可以對它 Enable；「同時只有一顆出力」要靠它斷電。

**每一顆（calf、thigh、hip 各一輪）都開新的證據資料夾**：driver 參數只在啟動時讀一次，所以每顆都要重產候選檔（第 2 部分）並重啟 driver，`tee` 不得覆寫上一顆或第 1 部分 FD_ONLY 的 `launch.log`（證據只增不改）。資料夾名稱帶關節名。

終端機 A（錄 CAN；`J` 改成這一輪的關節）：

```bash
cd ~/桌面/Dexmart/robot_dog
LEG=rr; J=calf   # LEG：rr／rl；J：calf／thigh／hip
D=docs/evidence/$(date +%F)_ros_${LEG}_${J}_motion_$(date +%H%M%S)_logs && mkdir "$D" && echo "$D"
cp config/motors.${LEG^^}_candidate*.json "$D/"      # 實際載入的候選檔與 notes 留底（RR_ 或 RL_）
candump -L 'can0,0:0,#FFFFFFFF' | tee "$D/candump_can0.log" > /dev/null
```

終端機 B（driver）：`D` 要指到**這一輪**剛建的資料夾，不要沿用上一輪或第 1 部分的值；啟動前確認印出的名稱含 `_motion_`：

```bash
cd ~/桌面/Dexmart/robot_dog
LEG=rr   # 與終端機 A 相同
D=$(ls -dt docs/evidence/*_ros_${LEG}_*_motion_*_logs | head -1); echo "$D"
source /opt/ros/lyrical/setup.bash && source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=78 ROS_LOCALHOST_ONLY=1
ros2 launch dexmart_bringup system.launch.py motor_backend:=socketcan imu_backend:=mock \
  motor_can_interface:=can0 motor_tx_policy:=MOTION start_gui:=false \
  joint_config_path:=$PWD/config/motors.${LEG^^}_candidate.json 2>&1 | tee -a "$D/launch.log"
```

啟動後先確認 driver 載的是這一輪的候選檔（launch.log 不印 `joint_config_path`，週一是這個覆寫第一次在實機上用）：

```bash
ros2 param get /dexmart_motor_driver joint_config_path | tee -a "$D/launch_params.txt"   # 要是 $PWD/config/motors.${LEG^^}_candidate.json
```

**Enable 前看 `can0` 與 launch.log：** `ERROR-ACTIVE` 才開始；launch.log 出現 `unhealthy` 或 `Read-only CAN interface diagnostic failed` 就先不要出力（理由見 §4、§7）。`fault_latched` 沒有清除路徑：某顆回授的錯誤 nibble 出現一次，該顆到重啟 driver 前都不能 Enable；重啟要開新的證據資料夾。

GUI：`docs/checklists/hmi_clean.sh 78 --ros`（單顆即時模式；**不加** `--allow-pose-ros`）。

- 建議順序 3 號 calf → 2 號 thigh → 1 號 hip（建議值：calf 的機構最像 6 號；hip 最後）。
- 每顆照 `2026-10-01_hmi_phase2_test.md` 第 3 節：進即時、按住讓它出力 1 秒（第一個命令＝目前位置）、5° 以內小步拖、**每次離開都按 F12（全部放力）為主，Esc 為輔，不靠逾時**：10-05 起明確 Disable／Esc 每次都會送 FD（每 ID 最多 10 Hz，離線測試；硬體未驗證），但回覆若寫「FD 未送出」（bus 未就緒、重送中或 RX_ONLY）就代表這次沒送出，立刻按 F12／實體急停。
- 每顆確認：拖「正方向」時「實際」窗往同一邊動（方向對）；到限位前 GUI 會停（限位對）；位置與目標誤差合理。
- 一顆做完才換下一顆；同時只有一顆出力。

## 4. 19 秒問題重現（三顆姿勢模式的前提；操作員執行）

同一組 driver＋GUI，一顆出力、靜止保持。**第四個終端機**（A、B、C 被 candump、driver、GUI 佔著）先備好環境，否則下面的 `e_stop` 呼叫會打到別的 ROS domain 找不到服務：

```bash
cd ~/桌面/Dexmart/robot_dog && source /opt/ros/lyrical/setup.bash && source ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=78 ROS_LOCALHOST_ONLY=1
ros2 service list | grep -c /motor/e_stop     # 要印 1，才算接得到 driver
pkill -KILL -f 'python3 -m can_control.hmi.app'     # GUI 消失，沒有機會送 Disable
```

MOTION driver 佔著 `can0` 時，`/motor/*` 只由操作員呼叫；Claude 的 session 不碰。

- 不要按任何東西，等 30 秒；candump 看最後一個 MIT 之後多久出現該 ID 的 `FF…FD`。
- 通過：0.5 秒內有 FD，連續 3 次（每次重開 GUI、重新出力）。
- 失敗：超過 1 秒沒有 FD、腿仍在出力 → 實體急停優先。軟體做法：**先** `ros2 service call /motor/e_stop dexmart_msgs/srv/SetEStop "{stop: true}"`（E-stop 對所有已知 ID 送 FD，並擋住再次 Enable；GUI 被殺後命令 0.35 s 逾時、keep-alive 本來就停了，所以它不是為了停 keep-alive；讀碼推論，未實測），再 `cansend can0 00N#FFFFFFFFFFFFFFFD`（N＝該 ID）。ERROR-PASSIVE 時 FD 送不出，鎖仍有效；candump 與 launch.log 交給 Claude。
- **ERROR-WARNING 與 ERROR-PASSIVE 一樣會讓 driver 不送 FD（10-04 駕駛審查，讀碼；你選擇不改程式，用流程擋）：** driver 只要看到 can_state 不是 `ERROR-ACTIVE`（含 WARNING，REC≥96；硬體其實還能傳），或 `ip` 讀不到，就鎖 TX、清掉 enable、**不送 FD**，MIT 停送；E-stop、Disable、關機的 FD 都不送，要等回到 ERROR-ACTIVE 才補送。出力中發生 → 馬達停在最後一個命令，軟體 E-stop 無效，只剩實體急停或手動 `cansend`；驅動器停收 MIT 後怎麼動作是 `UNKNOWN`。所以每一輪開始前 `can0` 必須是 `ERROR-ACTIVE`，出力中 launch.log 一出現 `unhealthy` 就 F12＋實體急停（見 §7）。
- **開始前看 `can0` 狀態：** 若是 ERROR-PASSIVE（REC 卡在 255、匯流排安靜時不會降），driver 的傳送互鎖（需要 ERROR-ACTIVE）不送 FD，**關機 FD 也送不出**；這是原本就有的限制，「ERROR-PASSIVE 時放行 FD」是否要改由你決定（10-04 夜你選擇不改，只記在這裡）。這種狀態下這一部分的結果不能判讀，而且只有實體急停可靠；先重設 `can0` 回 ERROR-ACTIVE 再做。
- 10-04 離線已補一個可能的根因（狀態讀取先清掉 enable 旗標而不送 FD；`_armed` 補送，見 HANDOFF）。**這只是一個假設：mock 相位掃描 1240 組，修前漏送 66 組，修後 0 組，不代表實機已修好。** Gate C2 名稱保留，直到這一步在實機通過。

## 5. RR 三顆姿勢模式（第 4 部分通過、`reviewer` 審過才做）

```bash
docs/checklists/hmi_clean.sh 78 --ros --allow-pose-ros
```

- 前提：driver 為 `MOTION` 且 `tx_authorized`；slot 1、2、3 都 commissioned（候選設定 `mapping_confirmed`、`enabled_in_config` 為 true、有限位）。任何一項不符，GUI 會拒絕或不納入該關節。三顆一起啟用的候選檔：先移走舊檔，再 `python3 -m can_control.leg_candidate --leg RR --calibration "$CAL" --mapping-confirmed --enable RR_hip RR_thigh RR_calf --confirm-copied-limits`，且每顆都已在第 3 部分單獨驗過。
- 姿勢模式 Esc＝停住保持（凍結在最後命令），F12＝全部放力（會倒）。畫面固定標示。懸空腿放力不會倒，但要確認腿下沒有東西。
- 從 5° 以內的小姿勢開始（拖 3D 目標窗，確認後送出），同步限速到達；先看三顆同時到達、誤差、力矩。
- 離開前按 F12 或 Esc 後 Disable，不靠逾時。

## 6. RL 腿（ID 7／8／9）

RR 全部做完才做；流程相同（第 1→3 部分）。要改的地方：第 2 部分 `--leg RL`；第 3 部分兩個終端機都設 `LEG=rl`，它同時決定證據資料夾名（`ros_rl_`）、留底的 `motors.RL_candidate*.json` 與 `joint_config_path` 的 `motors.RL_candidate.json`；A、B 的 `LEG` 不一致會拿 RR 的候選檔驅動 RL，啟動前看 `echo "$D"` 與 launch.log 第一段印出的 `joint_config_path`。差異：

- RL 沒有推算方向，三顆都要用「量方向」實測。
- RL_calf（ID 9）的機構修復後零點要重量（`docs/HANDOFF.md` §1）；ID 9 的 07-23／24／25 與 ID 3、6 相同（±3.2 rad）。
- ID 7、8 的 MIT 範圍是 ±12.5 rad（CAN 讀值）。
- `config/motors.json` 的 slot 7–9 目前都未啟用。RL 另開候選檔 `config/motors.RL_candidate.json`，不要和 RR 疊在同一個檔；兩條腿同時載入、同時出力沒有備。

## 7. 中止條件（任何一項成立就 F12，必要時實體急停）

- 馬達在沒下命令時動，或動的方向、幅度與命令不符。
- 位置接近限位、力矩回授異常大、異音或頂住的感覺。
- `can0` 離開 ERROR-ACTIVE（**ERROR-WARNING、ERROR-PASSIVE、BUS-OFF 都算**），launch.log 出現 `unhealthy` 或 `Read-only CAN interface diagnostic failed`，或 candump 出現錯誤幀：driver 此時不送 FD，只有實體急停可靠。
- GUI 顯示 stale、offline、fault，或命令一直被拒。
- 任何你覺得不對的事。

## 8. 結束後交給 Claude

資料夾路徑（candump、launch.log）、GUI 截圖、操作日誌（`~/dexmart_hmi_logs/`）、校準 json／txt、候選檔與 notes。Claude 會分析、更新 HANDOFF，並把實測與模擬限位的差異整理成校準報告。
