# RR 腿（ID 1／2／3）FD-only 探測與手動掃描：從頭到尾（含 GUI）

**性質：** 準備文件，不是證據。**只送 FD（Exit Motor Mode）與接收；馬達不會運轉。** 不用 Enable、不下動作命令。1、2、3 號 slot 的 `enabled_in_config` 目前是 false、沒有限位，GUI 的 Enable 會是灰的，這是設計。FD 會釋放力矩，整條腿要先撐住。
**範圍：** 同一條 `can0`、1 Mbps、IMU mock。方向、零點、限位這次只「量」不「寫」進 `config/motors.json`。

## 1. 實體準備

- [ ] 整條 RR 腿用支架或吊具撐住，**腳離地，髖／大腿／小腿都不承重**，放開也不會撞到東西。
- [ ] 1、2、3 號上電；ID 6 若也在匯流排上，同樣不承重；其他馬達斷電。
- [ ] 實體急停放在手邊，旁邊有人。
- [ ] 沒有 DEXMART driver 在跑：`pgrep -fa 'dexmart_(motor|imu)_driver'` 應無輸出。

## 2. 重設 `can0`（確認 ERROR-ACTIVE）

```bash
cd ~/桌面/Dexmart/robot_dog
sudo ip link set can0 down && sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up
ip -details link show can0 | grep -E "can state|bitrate"      # 要 ERROR-ACTIVE、1000000
/usr/bin/python3 -c "from can_control import fence_stamp; print(fence_stamp.stamp_status())"   # 要 True
```

## 3. 終端機 A：錄 CAN（先開，含錯誤幀）

```bash
cd ~/桌面/Dexmart/robot_dog
D=docs/evidence/$(date +%F)_ros_leg123_fd_only_$(date +%H%M%S)_logs && mkdir "$D" && echo "$D"
candump -L 'can0,0:0,#FFFFFFFF' | tee "$D/candump_can0.log" > /dev/null
```

## 4. 終端機 B：啟動 driver（`FD_ONLY`，GUI 另開）

```bash
cd ~/桌面/Dexmart/robot_dog
D=$(ls -dt docs/evidence/*_ros_leg123_fd_only_*_logs | head -1); echo "$D"
source /opt/ros/lyrical/setup.bash && source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=78 ROS_LOCALHOST_ONLY=1
ros2 launch dexmart_bringup system.launch.py motor_backend:=socketcan imu_backend:=mock \
  motor_can_interface:=can0 motor_tx_policy:=FD_ONLY start_gui:=false 2>&1 | tee "$D/launch.log"
```

看到 `Motor driver ready` 與 `TX authorized (FD_ONLY)` 再繼續。（`start_gui:=false`：launch 帶的 GUI 在這台會因 snap 環境變數死掉，見 `PROJECT_MEMORY` P-22。）

## 5. 終端機 C：開 GUI

```bash
cd ~/桌面/Dexmart/robot_dog
docs/checklists/ros_gui_clean.sh
```

GUI 開起來後確認：右上標籤是 REAL CAN 與 `FD_ONLY`（不是 `MOTION`）；「ROS Graph」CONNECTED。若右上「E-stop」卡片是 LATCHED，按左下「Reset E-STOP（重置急停）」直到 CLEAR。

## 6. GUI 操作

1. 「Mapping / Commissioning」分頁 → 「**Discover Motors (FD only)**」，等訊息出現 discovery 成功。
2. 同一頁 → 「**Start Safe Poll (FD only)**」（5 Hz，只送 FD）。底部訊息應是 `Safe disabled polling active`。
3. 切到「**Motor Overview**」分頁：slot 1、2、3（`RR_hip`、`RR_thigh`、`RR_calf`）的 State 應變 **ONLINE**，Position (rad) 有數字、Feedback age 很小。**三顆各自有回授，就是多顆同匯流排的重複 ID 檢查通過**（Gate B 輸出也會列出）。
4. **一次只動一個關節**：用手慢慢轉它的全行程，眼睛看該列的 Position (rad)。記下：
   - 兩端的 Position（rad）值，以及你感覺是不是機構擋塊；
   - 腿往哪個實體方向動時，位置是增加還是減少（hip：腿往外展／thigh：腿往前擺／calf：伸；3 號口述是 p 增加＝伸，請確認）。
5. 一顆量完再換下一顆。位置沒有變化或 State 變 OFFLINE，先停手，把畫面截圖。

**不要碰：**
- 「Enable」（灰的就是灰的）。
- 「Assign / Save Mapping」：會改寫 `config/motors.json`（`PROJECT_MEMORY` P-23）；slot 1、2、3 已經有 ID，不需要指派。
- 軟體急停可以隨時按。

## 7. 結束

1. GUI：「Stop Safe Poll」→ 關閉視窗。
2. 終端機 B：Ctrl-C。
3. 終端機 A：多錄 5 秒後 Ctrl-C。
4. `D` 資料夾（`candump_can0.log`、`launch.log`）、GUI 截圖、你記下的兩端值與方向，全部交給 Claude。量到的數字放 `docs/evidence/` 新檔，不改舊檔。

## 8. 預期與判讀

- `candump`：只有 `…FD`（對 ID 1–4、6–10 輪詢；Discover 另對 1–15 各一次）與 ID 1、2、3 的回授（`0x11`、`0x12`、`0x13`；6 若在線也有 `0x16`）。不應出現 FC、MIT 或錯誤幀；`can0` 全程 `ERROR-ACTIVE`。
- 只有部分 ID 回覆：先查接線、供電、終端電阻，不要換 ID。
- 做完後 `config/motors.json` 不應有變化：`git diff --stat config/motors.json` 與開始前相同。
