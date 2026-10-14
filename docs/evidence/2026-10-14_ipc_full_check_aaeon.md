# 2026-10-14 AAEON IPC 全套檢查（唯讀）

- 對象：AAEON BOXER-8652AI-B1（`aaeon@192.168.11.56`），部署版本 = git `4cc6ae4`（12:35 部署）。
- 時間：2026-10-14 13:18–13:48 CST。六個檢查 agent 經 SSH 唯讀執行；沒有送任何 CAN 幀、沒有呼叫會送訊或改狀態的 ROS service、沒有重啟服務、沒有改 IPC 上的檔案。
- 類別：每一項標示 hardware（現場觀察）、offline（IPC 上跑的 mock／離線測試）、config、doc、system。離線測試不是硬體驗證。
- 當時狀態：`MOTOR_TX_POLICY=FD_ONLY`；IMU 線約 11:30 已拔掉；driver 12:35:53 重啟後沒有人安全輪詢，所以馬達沒有回授。
- 這份紀錄寫於修正部署之前；開機等網路、slot 6 停用、`robot.env` 註解在同日稍後部署（見 HANDOFF）。
- 統計：FAIL 4、INFO 39、PASS 60、UNKNOWN 8、WARN 26。

## 服務、安裝、開機

服務、安裝與開機：所有檢查都是 13:18–13:28 在 IPC 上即時觀察（system 類＝依任務定義算 hardware），md5 則和筆電 git HEAD 4cc6ae4 比對（config）。dexmart-can 和 dexmart-robot 都已 enabled 且 active；usb2can@0/@1 由 udev 啟動，也在 active；systemctl --failed 沒有項目。安裝的 unit、dexmart-can-setup、81 udev 規則和 IPC repo、HEAD 的 md5 全部一致。80 規則已移除，linger=yes。robot.env 設為 FD_ONLY、IMU 用 can0、馬達走四條 vcan，和執行中的 driver 一致。
FAIL：這次開機又出現「driver 比 Wi-Fi 先起來」。driver 在 15.7 s 啟動，等網路等到 47.4 s 放棄。Wi-Fi（mt76x2u，接在 USB hub 2-1.4 後面）到 132.5 s 才出現，147.2 s 才拿到 192.168.11.56。NetworkManager-wait-online 是 disabled，所以 30 s 的等待不夠。目前這個實例在 12:35:53 啟動，有拿到 wlan0，不受影響。
WARN：(1) dexmart-can 開機後以 'no gs_usb CAN adapter found' 失敗重啟 186 次，12:35:50 換上新版 setup script 後才成功。(2) 兩塊 USB2CAN 開機時都沒有列舉，replug 後 11:23 bridge 才啟動。(3) 開機時鐘回跳約 38 分鐘，到 162.9 s NTP 同步才校正。(4) robot.env 註解已過時。(5) 有 378 筆 DDS 'sequence size exceeds remaining buffer'，原因 UNKNOWN。
未驗證：12:35 的安裝（新 setup script、robot.env）還沒經過一次開機。Wi-Fi 修正部署後，需要操作員在關節沒有承重時重開機，再重跑這項檢查。

| 狀態 | 類別 | 項目 | 證據 | 建議 |
|---|---|---|---|---|
| INFO | system | IPC 連線與開機時間 | ssh aaeon@192.168.11.56 'hostname; uptime -s' → BOXER-8652AI-B1 / 2026-10-14 10:27:03（Ubuntu 22.04.5 LTS） |  |
| PASS | system | dexmart-can.service 目前狀態 | systemctl show dexmart-can → UnitFileState=enabled ActiveState=active SubState=exited Result=success ActiveEnterTimestamp=Wed 2026-10-14 12:35:51 NRestarts=0；journalctl: 'dexmart-can: can0 (on-board) already up at 500000, left untouched' / 'all wanted roles resolved, nothing left to set up' |  |
| WARN | system | dexmart-can 本次開機的失敗重啟迴圈 | journalctl -b -u dexmart-can → 186 次 'dexmart-can: no gs_usb CAN adapter found'（status=1/FAILURE）；12:35:39 'Scheduled restart job, restart counter is at 186'；12:35:50 換上 HEAD 版 /usr/local/sbin/dexmart-can-setup（舊版 = .bak-20261014）並手動重啟，12:35:51 Finished。NRestarts=0 是手動啟動後歸零的值 | 目前正常。新版 setup script 還沒經過開機，下次重開機時確認 dexmart-can 一次就 Finished、不再進入重啟迴圈 |
| PASS | system | dexmart-robot.service 目前狀態 | systemctl show dexmart-robot → enabled, active (running), MainPID=260423, ActiveEnterTimestamp=12:35:53, NRestarts=0；journalctl -b：'Scheduled restart job' 0 筆，[ERROR]/[FATAL]/process has died/Traceback 0 筆，-p warning '-- No entries --'；12:35:55 'Motor CAN bus FR healthy: vcan01 virtual CAN ... TX authorized (FD_ONLY)'（FL/RL/RR 相同），'HI14 driver ready: backend=socketcan, interface=can0, node_id=8 ... receive-only' |  |
| INFO | system | dexmart-robot 本次開機的外部重啟與 TX policy 歷程 | journalctl -b -u dexmart-robot：外部 stop/start 共 9 次（11:33:28 … 12:35:53），沒有 systemd 自動重啟。'TX authorized' 的時間：11:23:49（開機實例在 bridge 起來後重新連線）到 11:38:09 為 FD_ONLY，11:49:02 到 12:28:03 為 MOTION，12:35:55 起為 FD_ONLY。12:15:28/36 共 6 筆 [WARN] 'command stale: RL_hip/RL_thigh/RL_calf holding position'，發生在 MOTION 期間 |  |
| WARN | system | DDS 訊息 'sequence size exceeds remaining buffer' | journalctl -b -u dexmart-robot \| grep -c 'sequence size exceeds remaining buffer' → 378（motor 和 imu driver 都有），首筆 11:34:12、末筆 12:36:12，之後這個 unit 沒有任何輸出 | 原因 UNKNOWN（「和不同發行版或不同型別的 DDS peer 互通」只是假設）。交給 ROS graph 檢查項追查是哪個 topic |
| PASS | system | dexmart-usb2can@0 / @1 狀態 | systemctl → disabled（設計如此：由 udev SYSTEMD_WANTS 啟動，install.sh 不 enable）且 active (running)，since 11:23:45 / 11:23:49，NRestarts=0；-p warning '-- No entries --'；13:19:25 '@0 forwarded=82018 crc_errors=0 ... tx_forwarded=99507 tx_errors=0'、'@1 forwarded=129210 crc_errors=0 ... tx_forwarded=129224 tx_errors=0'（13:17–13:19 計數沒變，檢查時沒有流量） |  |
| PASS | config | 執行中的 bridge 是否為部署版程式碼 | bridge 行程在 11:23:44 / 11:23:49 啟動，早於 12:35 部署；md5 usb2can_bridge.py 257e8acc6d929637d7800f58d38c4a8d、usb2can_serial.py bcd53418c9d2a16b52710eeb4f676dcd：部署前備份 ~/robot_dog.bak-20261014-123512.tgz = 現行 ~/robot_dog = 筆電 git HEAD |  |
| PASS | system | systemctl --failed | systemctl --failed --no-legend --no-pager → 無輸出 |  |
| FAIL | system | 開機順序：driver 比 Wi-Fi 先起來的問題是否重現 | journalctl -o short-monotonic：network-online.target @14.17 s（NetworkManager-wait-online、systemd-networkd-wait-online 都是 disabled）；[15.73] 'Started DEXMART robot dog ROS 2 drivers'；[47.36] 'dexmart-robot: no network address after 30 s, starting anyway'；[48.70] nodes 啟動；[132.53] 'usb 2-1.4.4: new SuperSpeed USB device'（mt76x2u Wi-Fi）；[135.02] wlan0 出現；[147.18] 'dhcp4 (wlan0): state changed new lease, address=192.168.11.56' | 這次開機重現：nodes 比 wlan0 拿到位址早約 98 s，開機時的實例到 11:33:28 才被外部重啟。修正要能處理 wlan0 約 135 s 才出現、147 s 才有租約的情況，30 s 等待和 network-online.target 都擋不住。start_robot.sh 只認 state 為 UP 的介面；docker0 目前是 DOWN（172.17.0.1/16），不會誤判，但 docker0 若變成 UP 也會滿足等待條件（這是從腳本判斷式推得，沒有實際觀察到）。目前實例不受影響：12:35:53 'network address on wlan0 after 0 s'。修正部署後需要操作員重開機驗證 |
| WARN | hardware | USB2CAN 開機時的列舉與 bridge 自動啟動 | dmesg：開機時 USB 序列裝置只有 'ftdi_sio 1-3.3' [11.08]；第一個 'cdc_acm 1-2.4.2:1.0: ttyACM0' 在 [3402.71]、'cdc_acm 1-2.4.1:1.0: ttyACM1' 在 [3406.81]（replug 之後）；'Started DEXMART USB2CAN board 0 / board 1' 最早在 [3402.95]/[3407.08]（11:23:45/11:23:49）；hub 2-1.4 [132.20] 和 1-2.4 [132.31] 都是開機後約 132 s 才出現 | 這次開機兩塊 USB2CAN 都沒有在開機時出現，bridge 是 replug 之後才由 udev 啟動；開機當下轉接板有沒有接上是 UNKNOWN。Wi-Fi 網卡（2-1.4.4）和 USB2CAN（1-2.4.x）可能接在同一個 USB 3 hub 後面（假設，未驗證），所以只修網路等待，馬達匯流排開機時還是起不來，這要另外處理。可參考既有證據 docs/evidence/2026-10-13_usb_hub_usb2can_enumeration_aaeon_kernel.log、2026-10-14_usb_hub_port_sweep_aaeon_kernel.log、2026-10-14_usb_hub_port3_and_spare_board_id6_aaeon.log（這次沒讀）。最後一次冷開機時，確認 dexmart-usb2can@0/@1 不需 replug 就會自己啟動 |
| WARN | system | 開機時鐘跳動 | [11.52] systemd-timesyncd 'System clock time unset or jumped backwards, restoring from recorded timestamp: Wed 2026-10-14 09:48:54 CST'；[162.91] 'Initial synchronization to time server 82.64.171.216:123 (0.fr.pool.ntp.org)'；uptime -s 10:27:03 → 162.9 s 以前的 journal 牆鐘時間約早 38 分鐘（例如 rc-local ActiveEnterTimestamp 09:48:58）；現在 timedatectl 為 'System clock synchronized: yes' | 原因 UNKNOWN（「RTC 沒保存時間」只是假設）。如果交付現場連不到 NTP，開機後系統時間會停在上次記錄的時間點，log 和證據的時間戳都會錯，請操作員確認現場能連 NTP。判讀開機證據一律用 monotonic 時間 |
| INFO | system | systemd-analyze critical-chain dexmart-robot.service | 'dexmart-robot.service @2h 8min 42.499s' ← 'user-runtime-dir@1000.service @5.900s +1.485s' ← …；這反映的是 12:35 的手動啟動；network-online.target 不在鏈上 |  |
| INFO | config | rc-local.service 與 /etc/rc.local（是否動到 can0） | systemctl：rc-local enabled-runtime, active (exited)（mono 15.63 s）；sudo -n cat /etc/rc.local（root 0755、757 B、2026-02-06 廠商檔）：先 'sudo modprobe -r mttcan / can_raw / can' 再 modprobe can / can_raw / mttcan；'sudo ip link set up ${CAN_INTERFACE} type can bitrate 500000 dbitrate 2000000 berr-reporting on fd on restart-ms 100'（CAN_INTERFACE=can0）；'ethtool -s ether0/ether1 wol d' | 有動到 can0：重載模組、500 kbps、FD on（dbitrate 2M）、berr-reporting on、restart-ms 100，和 IMU 的 500 kbps 一致。dexmart-can 排在 rc-local 之後，對 can0 是 'left untouched'。不需動作 |
| PASS | config | 安裝檔 vs repo 檔（md5） | md5sum：dexmart-can.service 946b3a21…、dexmart-robot.service b61bf3ea…、dexmart-usb2can@.service 02da0526…、/usr/local/sbin/dexmart-can-setup = can_setup.sh 394b3c75…、81-dexmart-usb2can.rules 0635cfae… → 安裝版 = IPC repo = 筆電 git HEAD；robot.env 範本 99901fc5…、start_robot.sh 88be9e36…、install.sh fa7ab40b…：IPC repo = HEAD；4 個 unit 都是 NeedDaemonReload=no |  |
| INFO | config | 安裝方式（HEAD install.sh 是否完整執行） | md5sum /etc/udev/rules.d/81-dexmart-usb2can.rules.bundle → 'No such file or directory'（HEAD install.sh 每次都會寫這個檔）；stat：dexmart-can.service 和 dexmart-can-setup 是 10-14 12:35:50，dexmart-robot.service、dexmart-usb2can@.service、81 規則是 10-13 14:46:54 | HEAD 的 install.sh 沒有完整跑過，但安裝內容已經和 HEAD 相同，不需動作。之後再跑 install.sh 會補上 .bundle，規則相同所以會保留 |
| PASS | config | 舊檔殘留與 drop-in/override | test -e → 'ABSENT /etc/udev/rules.d/80-dexmart-can.rules'、'ABSENT /etc/systemd/system/dexmart-usb2can.service'；find /etc/systemd/system /run/systemd/system /etc/systemd/user /lib/systemd/system -iname '*dexmart*' → 只有 3 個 unit 檔加 multi-user.target.wants/{dexmart-can,dexmart-robot}.service；DropInPaths= 為空 |  |
| INFO | config | /usr/local/{bin,sbin} 其他 dexmart 檔 | ls -la /usr/local/bin \| grep -ci dexmart → 0；/usr/local/sbin → 'dexmart-can-setup'（8381 B）和 'dexmart-can-setup.bak-20261014'（root 0755、6425 B、Oct 14 12:35，md5 3acf0f9d… = 部署前備份樹裡的 deploy/ipc/can_setup.sh） | 這個備份檔沒有任何 unit 引用。收尾時由操作員決定保留（回復用）或刪除 |
| PASS | config | aaeon linger | loginctl show-user aaeon -p Linger → 'Linger=yes'、RuntimePath=/run/user/1000、State=active；/var/lib/systemd/linger/aaeon 存在 |  |
| PASS | config | /etc/dexmart/robot.env 內容 vs 範本 | cat /etc/dexmart/robot.env → MOTOR_CAN_INTERFACE=、IMU_CAN_INTERFACE=can0、MOTOR_CAN_BITRATE=1000000、IMU_CAN_BITRATE=500000、MOTOR_TX_POLICY=FD_ONLY、ROS_DOMAIN_ID=78、DEXMART_DISCOVERY_RANGE=SUBNET、DEXMART_ROOT=/home/aaeon/robot_dog、ROS_SETUP=/opt/ros/humble/setup.bash、MOTOR_CAN_INTERFACES=FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12；和範本的差異：can_motor→空、can_imu→can0、RX_ONLY→FD_ONLY、多了 MOTOR_CAN_INTERFACES | 差異都是現場設定，和執行中的 driver 一致。檔案 12:35:05 之後沒再改過，操作員沒有切換。交付時 MOTOR_TX_POLICY 的最終值由操作員確認（FD_ONLY 是給 GUI 安全輪詢用的，範本預設是 RX_ONLY） |
| WARN | doc | robot.env 註解過時 | cat /etc/dexmart/robot.env → '# Interface names: fixed by deploy/ipc/80-dexmart-can.rules from the adapter serials (2026-10-08); the IPC's on-board mttcan port stays can0 and is unused'、'# ... reaches the IPC over wired Ethernet' | 註解和現況矛盾：80 規則已移除、can0 接的是 IMU、IPC 走 Wi-Fi 192.168.11.56。install.sh 不會覆寫 robot.env，所以會照現在的樣子交付。收尾時照 HEAD 範本更新註解，數值不動 |
| INFO | config | robot.env 備份與舊部署樹 | ls /etc/dexmart → robot.env.bak-20261014-imu（10:05:42；和下一版只差 IMU_CAN_INTERFACE= 空→can0）、robot.env.bak-20261014-123505（和現行只差 MOTOR_TX_POLICY=MOTION→FD_ONLY）；find → ~/robot_dog.bak-20261013、~/robot_dog.prev-20261013-144629、~/robot_dog.stage-20261014 各有一份 deploy/ipc/robot.env，另有 ~/robot_dog.bak-20261014-123512.tgz（5.0 MB） | bak-20261014-123505 裡是 MOTION，有人還原這份就會回到 MOTION。收尾時由操作員決定保留或刪除這些備份和舊部署樹 |
| UNKNOWN | system | 12:35 安裝的開機行為 | 這次開機（10:27:03）早於安裝：dexmart-can.service 和 dexmart-can-setup 在 12:35:50 更新、robot.env 在 12:35:05 更新，之後只手動啟動過；USB2CAN 開機時沒有列舉 | 4cc6ae4 安裝的開機行為 UNVERIFIED。Wi-Fi 修正部署後，由操作員在關節沒有承重時重開機（關機時 driver 在 FD_ONLY 下會送 FD 釋放扭力），再重跑這項檢查 |

## CAN 與 USB（只聽）

CAN 和 USB 唯讀檢查（2026-10-14 13:18–13:21 在 IPC 上直接觀察，全程沒有送出任何 CAN frame）。can0 為 ERROR-ACTIVE、500 kbps、berr 0/0，沒有 LISTEN-ONLY；TX 從開機到現在都是 0，檢查期間也沒有增加。兩片 SOULDE USB2CAN 和 /dev/dexmart_usb2can0、/dev/dexmart_usb2can1 的對應正確；兩個 bridge 服務 NRestarts=0，開機以來所有錯誤計數都是 0。
在五個介面上同時監聽 4 秒，全部收到 0 個 frame。can0 RX 計數停在 1,505,647，和操作員約 11:30 拔掉 IMU 線的時間相符。四個 vcan 從 12:36:03 起就沒有任何收送，原因是沒有人在輪詢。
因此以下四項目前都是 UNKNOWN 或未驗證：vcan 上主機只送 FD、10 顆馬達的回覆、實體 1 Mbps 馬達匯流排的錯誤狀態、IMU TPDO 的頻率。要等操作員在 GUI 做 safe-poll 時，以及 IMU 接回之後，各重跑一次 4 秒 candump。
WARN：Genesys hub 第 3 埠一直有低速裝置因 error -32/-71 無法列舉（開機時和 11:23 各發生一次；09:11 換到另一個上游埠時也一樣），請操作員查看這個埠插了什麼。Wi-Fi 網卡和兩片 USB2CAN 接在同一顆 hub 上，而且開機約 2 分鐘後才出現；這和 wlan0 開機時序問題可能有關，但目前只是推測。
沒有 FAIL。

| 狀態 | 類別 | 項目 | 證據 | 建議 |
|---|---|---|---|---|
| PASS | hardware | can0 link state (on-board mttcan, IMU bus) | ip -details -statistics link show can0 -> 'can <BERR-REPORTING,FD> state ERROR-ACTIVE (berr-counter tx 0 rx 0) restart-ms 100', 'bitrate 500000 sample-point 0.870', re-started/bus-errors/arbit-lost/error-warn/error-pass/bus-off = 0 0 0 0 0 0, 'RX packets 1505647 errors 0 dropped 0 missed 0' |  |
| PASS | hardware | can0 LISTEN-ONLY absent (IPC must ACK HI14 frames) | ctrlmode flags '<BERR-REPORTING,FD>' (no LISTEN-ONLY); /etc/rc.local:14 'ip link set up ${CAN_INTERFACE} type can bitrate 500000 dbitrate 2000000 berr-reporting on fd on restart-ms 100' |  |
| PASS | hardware | can0 tx_packets unchanged across the check (RX only) | /sys/class/net/can0/statistics/tx_packets = 0 at 13:19:29.687 (before listen), 13:19:33.701 (after) and 13:21:16; 'TX packets 0' since boot |  |
| INFO | config | can0 CAN-FD mode set by vendor rc.local | ip -details link show can0 -> 'dbitrate 2000000 dsample-point 0.720'; rc.local:14 '... fd on ...' (comment 'Can-FD also support Can-2.0'). HI14 classical frames were received (RX 1505647); nothing transmits on can0 | None now. If anything ever transmits on can0, it must send classical frames only (HI14 is classical CAN). |
| INFO | hardware | HI14 IMU TPDOs 0x188/0x288/0x388/0x488 on can0 | timeout -s INT 4 candump -L can0 -> 0 frames; rx_packets 1505647 unchanged 13:18:37 -> 13:21:16 (kernel counter, independent of any reader). Consistent with the operator unplugging the IMU around 11:30; derived: 1,505,647 / ~400 fps = ~63 min after boot (~10:28) = ~11:30 | IMU rate UNVERIFIED now. After the IMU cable is plugged back in, re-run 'timeout -s INT 4 candump -L can0' and confirm 4 TPDOs at ~100 Hz each. |
| PASS | hardware | vcan01/vcan02/vcan11/vcan12 link state | ip -details -statistics link show vcanXX -> '<NOARP,UP,LOWER_UP> ... state UNKNOWN', errors 0 dropped 0; RX=TX packets 52351/129175/139350/119085, unchanged across the 4 s listen |  |
| UNKNOWN | hardware | vcan host TX (IDs 0x001-0x00F) payload is FD only | candump -L 4 s on all four vcans -> 0 frames (not exercised). Bridge tx_forwarded flat since 12:36:03 (@0 99507, @1 129224). Running launch (started 12:35:52) has 'motor_tx_policy:=FD_ONLY' (/proc/260423/cmdline); /etc/dexmart/robot.env:14 MOTOR_TX_POLICY=FD_ONLY | While the operator safe-polls from the GUI, re-run 'timeout -s INT 4 candump -L vcanXX' on the four vcans. Every 0x001-0x00F payload must be FFFFFFFFFFFFFFFD; any other payload is a FAIL. |
| UNKNOWN | hardware | Motor replies 0x011-0x01F on vcans (10 motors: IDs 1-4, 7-12) | candump -L 4 s -> 0 frames on vcan01/02/11/12; no polling since 12:36:03 (bridge 'forwarded' flat: @0 82018, @1 129210). A silent bus without polling is expected | Not re-observed in this session. Count reply IDs during the same safe-poll capture. |
| UNKNOWN | hardware | Physical 1 Mbps motor-bus CAN error state (behind the SOULDE boards) | vcan 'errors 0' and bridge 'crc_errors=0' cover only the virtual interface and the serial link. The bridge stats line ('forwarded= crc_errors= dropped_bytes= tx_forwarded= tx_dropped= tx_errors= tx_stale= tx_fd_pending=') has no bitrate, berr or bus-off field | Not observable read-only. Motor-bus health shows only indirectly through motor replies during polling. |
| PASS | hardware | USB2CAN boards and /dev/dexmart_usb2can* symlinks | ls -l /dev/dexmart_usb2can* -> 'dexmart_usb2can0 -> ttyACM0' (usb-SOULDE_Studio_USB2CAN_394F354B3035, usb-0:2.4.2), 'dexmart_usb2can1 -> ttyACM1' (397E354C3035, usb-0:2.4.1); lsusb '1483:1110 SOULDE Studio USB2CAN' x2, lsusb -t cdc_acm 12M; udev rules map the same serials |  |
| PASS | system | dexmart-usb2can@0/@1 services and journal | systemctl show -> both 'ActiveState=active SubState=running NRestarts=0' (start 11:23:45 PID 70751 / 11:23:49 PID 70965). journalctl -b shows only start-up lines ('TX enabled, ch1=vcan01 ch2=vcan02 crc=on' / 'ch1=vcan11 ch2=vcan12') plus 10 s stats. No stats line since boot has nonzero crc_errors/dropped_bytes/tx_dropped/tx_errors/tx_stale. Last line: '@0 forwarded=82018 crc_errors=0 dropped_bytes=0 tx_forwarded=99507 tx_dropped=0 tx_errors=0 tx_stale=0 tx_fd_pending=0' |  |
| WARN | hardware | Genesys hub port 3 (usb 1-2.4.3) enumeration failures | sudo -n dmesg -T -> 'usb 1-2.4.3: device descriptor read/64, error -32', 'device not accepting address 14, error -71', 'usb 1-2.4-port3: unable to enumerate USB device' at 10:29:17 and 11:23:44. 12 error -32/-71 lines since boot, all on 1-2.4.3; 0 'USB disconnect'. The same signature appears at 09:11 with the hub on upstream port 1-2.3 (usb 1-2.3.3, docs/evidence/2026-10-14_usb_hub_port3_and_spare_board_id6_aaeon.log), so it follows the hub's port 3, not the IPC root port | Operator: check what is physically plugged into Genesys hub port 3 (UNKNOWN: a low-speed device or a faulty port). Remove it or leave the port empty, and never put a USB2CAN board on port 3. The boards on ports 1 and 2 are unaffected (0 disconnects, NRestarts=0). |
| INFO | hardware | Wi-Fi dongle (wlan0) shares the Genesys hub with both USB2CAN boards | lsusb -t -> 'NetGear A6210 0846:9053' mt76x2u at 2-1.4.4 (SuperSpeed side of Genesys 05e3:0626). dmesg: first USB enumeration 10:27:04; 'usb 2-1.4: new' / 'usb 2-1.4.4: new SuperSpeed' at 10:29:14; 'usb 2-1.4.4: reset SuperSpeed USB device number 4' at 10:29:15 during the port-3 power cycle; 'registered new interface driver mt76x2u' at 10:29:17 | Input for the wlan0 boot-order fix: wlan0 appeared about 2 min after USB enumeration began. The link to the port-3 power cycle is a hypothesis. One hub carries both the motor boards and the laptop link. |
| INFO | system | vcan packet counters vs bridge counters | vcan01+vcan02 = 52351+129175 = 181526 vs @0 forwarded+tx_forwarded = 82018+99507 = 181525; vcan11+vcan12 = 139350+119085 = 258435 vs @1 129210+129224 = 258434 (within 1 frame per board, cause UNKNOWN) |  |
| INFO | config | USB2CAN bridge has no TX payload filter (FD-only fence is in the ROS driver only) | git show HEAD:can_control/usb2can_bridge.py -> drops only extended/RTR/error/ID>0x7FF/DLC!=8 ('tx_dropped = 0  # filtered out by from_can_frame'); FC/MIT 8-byte frames are forwarded. Unit Description on the IPC: 'TX ENABLED (vcan -> adapter; the TX policy fence is in the ROS driver, MOTOR_TX_POLICY in robot.env)' | None (by design). Acceptance notes should state that any process writing to vcan01-vcan12 on the IPC reaches the motors without the driver fence. |
| PASS | config | /etc/dexmart/robot.env effective CAN values vs running driver and hardware | cat -n /etc/dexmart/robot.env -> '7 MOTOR_CAN_INTERFACE=' (blank), '8 IMU_CAN_INTERFACE=can0', '10 IMU_CAN_BITRATE=500000' (= can0 'bitrate 500000'), '14 MOTOR_TX_POLICY=FD_ONLY', '23 MOTOR_CAN_INTERFACES=FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12'; matches the running launch cmdline |  |
| INFO | doc | /etc/dexmart/robot.env comment lines stale | line 5 'the IPC's on-board mttcan port stays can0 and is unused' vs line 8 IMU_CAN_INTERFACE=can0; line 16 'reaches the IPC over wired Ethernet' (the laptop link is Wi-Fi per known context). The site file differs from the HEAD deploy/ipc/robot.env template (expected for a site-edited file); its values follow HEAD's documented rules | When the operator next edits robot.env, refresh the comment block from HEAD's template. Not done here: this was a read-only check. |
| INFO | hardware | FTDI FT230X ttyUSB0 on internal hub 1-3.3 | lsusb '0403:6015 ... Bridge(I2C/SPI/UART/FIFO)'; /dev/serial/by-id 'usb-FTDI_FT230X_Basic_UART_DU0DA0T7-if00-port0 -> ../../ttyUSB0'; enumerated 10:27:05 | Purpose UNKNOWN; not part of the DEXMART CAN path. No action. |

## 軟體完整性與 IPC 上的離線測試

【IPC 現場觀察】~/robot_dog 的 181 個出貨檔案與 git HEAD 4cc6ae4 逐檔 md5 全部一致（0 個不同、0 個缺少）。出貨路徑內多出 7 個 config/motors.json.bak-*，是 GUI 校準存檔時自動產生的備份，沒有安裝進 share。stand_zero.json 與 sweep_20261005.csv 都已不存在。
【設定】IPC 的 config/motors.json 與 HEAD 相同（md5 3663bac8…），load_motor_configs 可載入 12 槽。slot 6 FR_calf 在 HEAD 依操作員 10-13 的決定保持啟用（direction／zero_offset 為 null，6 號馬達不在狗上）。筆電上停用 slot 6 的變更尚未 commit、未部署，要先由操作員確認是否推翻 10-13 的決定。
【IPC 現場觀察】symlink-install 正確指回 ~/robot_dog，10-14 12:35 的 colcon build 結束碼為 0。fence stamp 有效：digest bb31a8ad… 與 HEAD 的計算值相同。driver 在 12:35:53 啟動，晚於 stamp 寫入時間；本次開機的 journal 中「socketcan backend refused」為 0 筆。
【mock／離線，非硬體驗證】在 IPC 上跑完整套離線測試：未 source ROS 時 711 passed／18 skipped／0 failed；source Humble 後 741 passed／12 skipped／0 failed。skip 的原因：IPC 未裝 PySide6（9 個）、未 source 時缺 ROS 模組（6 個）、3 個標示「file not shipped in the customer bundle」。
測試時把 XDG_STATE_HOME 重導到 /tmp，也不寫 .pyc 和 cache；跑完後確認 ~/robot_dog 與真實 fence stamp 都沒有被改動。另外 INSTALL_REPORT.txt 仍是 10-13 安裝的 4c0a127 版本，這次部署沒有重產。

| 狀態 | 類別 | 項目 | 證據 | 建議 |
|---|---|---|---|---|
| PASS | hardware | 出貨檔案與 git HEAD 4cc6ae4 一致 | observed on IPC (deploy state): md5sum of shipped paths (prune ros2_ws/build\|install\|log) vs git archive HEAD on laptop: SAME 181, DIFFER 0, MISSING ON IPC 0 |  |
| WARN | hardware | 出貨路徑內的額外檔案 | observed on IPC: EXTRA ON IPC (7): config/motors.json.bak-20261014-{114806,115950,120248,121125,121831,122718}, config/motors.json.bak-20261014-before-reset (11:38-12:27); stand_zero.json and tests/fixtures/sweep_20261005.csv absent; install/can_control/share/can_control/config has only 4 *.json symlinks (root setup.py glob("config/*.json")) so .bak not installed | 由操作員決定交付前是否移走這 7 個 .bak 檔（can_control/hmi/sweep.py 每次存校準都會自動備份，不影響載入）；Claude 不刪除 |
| INFO | hardware | ros2_ws/src/can_control 符號連結 | observed on IPC and in HEAD archive: ./ros2_ws/src/can_control -> ../.. |  |
| PASS | config | config/motors.json 與 HEAD 相同且可載入 | IPC md5 3663bac89e8f4549afa8a97879d948bf = `git show HEAD:config/motors.json \| md5sum`; ipc$ python3 -c "from can_control.motor_model import load_motor_configs as l; print(len(l('config/motors.json')))" -> 12 |  |
| WARN | config | slot 6 FR_calf 設定（6 號馬達不在狗上） | IPC=HEAD: '6 \| FR_calf \| 6 \| FR \| True \| True \| None \| None \| -1.02 \| 0.29 \| 3.2' (file values only, not verification; HEAD HANDOFF: operator decided 2026-10-13 to keep slot 6 enabled); laptop working tree uncommitted diff: enabled_in_config/mapping_confirmed true->false, min/max_position -> null; NOT deployed | 先由操作員確認是否推翻 10-13「slot 6 保持啟用」的決定；確認後才 commit、部署到 IPC、重啟 driver |
| INFO | config | 右前腿 slot 4、5 未啟用 | '4 \| FR_hip \| 4 \| FR \| False \| False \| None \| None \| None \| None \| 12.5'; '5 \| FR_thigh \| None \| FR \| False \| False \| None \| None \| None \| None \| None' (HANDOFF 2026-10-13: right-front leg 4/5/6 left to ITRI) |  |
| PASS | hardware | colcon symlink-install 指回 ~/robot_dog | observed on IPC: readlink -f install/dexmart_bringup/share/dexmart_bringup/config/system.yaml -> /home/aaeon/robot_dog/ros2_ws/src/dexmart_bringup/config/system.yaml; install/can_control/share/can_control/config/motors.json -> /home/aaeon/robot_dog/config/motors.json; build/can_control/can_control -> /home/aaeon/robot_dog/can_control; ls install: can_control dexmart_bringup dexmart_msgs |  |
| PASS | hardware | colcon build 2026-10-14 12:35 | observed on IPC: log/latest_build -> build_2026-10-14_12-35-18; logger_all.log: "run_until_complete finished with '0'" (symlink_install=True) |  |
| PASS | hardware | TX fence stamp 與目前 TX 路徑程式一致 | observed on IPC: stamp_status() -> (True, 'fence tests passed 2026-10-14T12:35:43+0800 for the current TX-path code'); stamp digest bb31a8addd512ee4fc13107c8786915dc8769e8403b6a8adebd9ed77b7f884e5 = fence_digest(git archive HEAD) computed on laptop |  |
| PASS | hardware | driver 執行部署的程式碼且未被 fence 拒絕 | observed on IPC: ExecMainStartTimestamp 12:35:53 (after stamp 12:35:43, build ~12:35:40); sudo -n journalctl -u dexmart-robot \| grep -c 'socketcan backend refused' -> 0 (journal = current boot only, 10 driver starts); 12:35:55 'Motor driver ready: backend=socketcan, interface=FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12, slots=12, control_rate=50 Hz' |  |
| INFO | hardware | 開機時網路等待（不在本維度內，僅記錄觀察） | observed in IPC journal (monotonic): [47.36] 'dexmart-robot: no network address after 30 s, starting anyway'; first driver start stamped 09:48:58 before NTP sync at [162.9] (uptime -s 10:27:03); 12:35:53 restart: 'network address on wlan0 after 0 s' | 交由網路／開機檢查維度處理；修正尚未部署 |
| INFO | offline | 測試命令與指定命令不同的原因 | tests/conftest.py pytest_sessionfinish -> fence_stamp.write_stamp() would rewrite ~/.local/state/dexmart/fence_stamp.json; ran with XDG_STATE_HOME=/tmp/ipccheck/state{A,B}, PYTHONDONTWRITEBYTECODE=1, nice -n 19, -rfEs, detached; pre-checked: socketcan tests inject FakeTransport, test_ipc_* use fake ip/ros2/candump first on PATH, ROS refusal test uses can99 |  |
| PASS | offline | 離線測試（未 source ROS，即指定命令） | mock/offline on IPC: python3 -m pytest tests -q -p no:cacheprovider -rfEs -> '711 passed, 18 skipped in 29.08s', 0 failed, rc 0 |  |
| PASS | offline | 離線測試（source Humble＋workspace，與安裝程式相同） | mock/offline on IPC: ROS_DOMAIN_ID=191 ROS_LOCALHOST_ONLY=1 QT_QPA_PLATFORM=offscreen /usr/bin/python3 -m pytest tests ... -> '741 passed, 12 skipped in 32.05s', 0 failed, rc 0; test-written stamp (in /tmp) digest bb31a8ad... = deployed |  |
| INFO | offline | skip 原因 | 9x "could not import 'PySide6': No module named 'PySide6'"; 3x test_joint_frame_derivation.py "file not shipped in the customer bundle"; run A only: 6x rclpy/dexmart_msgs/sensor_msgs not importable (ROS not sourced) | IPC 沒有裝 PySide6，GUI 相關測試只有在 PC 上跑才算有覆蓋 |
| PASS | hardware | 測試執行沒有改動 IPC（唯讀證明） | observed on IPC: find ~/robot_dog -newermt '2026-10-14 13:30' -> none; real stamp md5 67322c537f2fdd0b494db26dd7b69690 mtime 12:35:43 unchanged; shipped-tree aggregate md5 f9aea6802c73ebaf8058f3e9d2e15794 before = after |  |
| INFO | system | Python／ROS／套件版本 | Python 3.10.12 (/usr/bin/python3); ROS_DISTRO unset in plain ssh, humble after sourcing; pip: numpy 1.21.5, pyserial 3.5, pytest 8.4.2, pytest-cov 3.0.0, python-can 4.6.1; import PySide6 -> ModuleNotFoundError |  |
| INFO | doc | INSTALL_REPORT.txt／INSTALL_TESTS.log 已過期 | observed on IPC: INSTALL_REPORT.txt 'version: 4c0a127-20261013   date: 2026-10-13 14:46:56', 'PASS (full: tests): 645 passed, 11 skipped'; the 10-14 deploy (git archive copy + colcon build) did not regenerate it | 交付時說明這兩個檔是 10-13 的安裝紀錄，或用安裝程式重新產生（由操作員決定） |
| INFO | hardware | 未出貨的快取目錄 | observed on IPC: __pycache__ in tests, can_control, can_control/ros2, can_control/hmi, docs/checklists; ~/robot_dog/.pytest_cache (2026-10-13 18:22) | 可選：交付前清理，不影響執行 |

## ROS 2 執行期

IPC ROS 2 執行期唯讀檢查（2026-10-14 13:35–13:48，在 IPC 上實機觀察）：兩個 node（motor、HI14 IMU）都在線，8 個 topic 和 6 個 /motor/* 服務都在。參數與 git HEAD 4cc6ae4 的 system.yaml 一致；TX policy 是 FD_ONLY，robot.env 也是 FD_ONLY；command_timeout_action 是 hold。
/motor_status 在 IPC 量到 49.995 Hz，筆電量到 49.995 Hz。E-stop 未鎖定，12 顆的 requested_enable 都是 false，沒有 fault。0/11 顆在線：driver 12:35:53 重啟後沒跑過 safe polling，rx_total 與 tx_total 都是 0，所以馬達錯誤碼和溫度是 UNKNOWN。
IMU 目前沒有資料：/imu/data 和 /imu/euler 都收不到，can0 的 rx 計數不動，hi14 診斷是 WARN。這與 11:30 拔掉 IMU 線一致，插回後要重測。
筆電經 Wi-Fi 收得到 topic，service 也能往返（ping 0% loss，平均 4.2 ms）。不過筆電的 Lyrical 用 ros2 node list 和 param get 看不到 IPC 的 Humble 節點；推測原因是兩版的 Gid 長度不同（24 與 16 bytes），尚未證實。GUI 只用 topic 和 service，不受影響。
還沒部署的有兩項：停用 slot 6 的 motors.json，以及開機網路等待的修正。這次開機時曾印出「no network address after 30 s」，部署後要冷開機重測一次。

| 狀態 | 類別 | 項目 | 證據 | 建議 |
|---|---|---|---|---|
| PASS | hardware | IPC ROS 2 node list | ssh ipc 'ros2 node list --no-daemon --spin-time 5' -> /dexmart_hi14_imu_driver, /dexmart_motor_driver |  |
| PASS | hardware | IPC topic list -t | ros2 topic list -t -> /diagnostics, /imu/data [sensor_msgs/msg/Imu], /imu/euler [geometry_msgs/msg/Vector3Stamped], /joint_states, /motor_commands [dexmart_msgs/msg/MotorCommandArray], /motor_status [dexmart_msgs/msg/MotorStatusArray], /parameter_events, /rosout |  |
| PASS | hardware | IPC service list | ros2 service list -t -> /motor/discover, /motor/e_stop, /motor/enable, /motor/safe_feedback_poll, /motor/set_command, /motor/set_mapping + 6 parameter services per node (none called) |  |
| PASS | config | Motor driver parameters (param dump) | ros2 param dump /dexmart_motor_driver -> backend: socketcan, bus_fault_policy: isolate, command_timeout_action: hold, command_timeout_sec: 0.35, control_rate_hz: 50.0, enable_keepalive_hz: 5.0, motor_can_bitrate: 1000000, motor_can_interfaces: FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12, feedback_timeout_sec: 0.35, max_position_step_rad: 0.1745, publish_rate_hz: 50.0; equals git 4cc6ae4 system.yaml + launch overrides |  |
| PASS | config | TX policy in effect | param dump: FD_ONLY; /motor_status tx_policy: FD_ONLY; launch cmdline motor_tx_policy:=FD_ONLY; /etc/dexmart/robot.env MOTOR_TX_POLICY=FD_ONLY (operator has not switched it) |  |
| PASS | config | IMU driver parameters (param dump) | ros2 param dump /dexmart_hi14_imu_driver -> imu_can_interface: can0, imu_can_bitrate: 500000, imu_node_id: 8, frame_id: imu_link, feedback_timeout_sec: 0.25, imu_publish_rate_hz: 50.0, diagnostic_rate_hz: 2.0 |  |
| UNKNOWN | hardware | Physical motor bus bitrate as seen from ROS | /motor_status bus_state: VIRTUAL, bitrate: 0; /diagnostics bus.FR..RR.bitrate: unknown (vcan bridges). 1000000 is only the parameter value. | Check the adapter-side rate in the USB2CAN/bridge dimension; ROS cannot see it. |
| PASS | hardware | /motor_status rate on IPC | ros2 topic hz /motor_status (alone, 10 s) -> average rate: 49.995 min: 0.018s max: 0.022s (parallel run with 5 CLIs: 47.900, one 0.355 s gap during CLI start-up) |  |
| PASS | hardware | /diagnostics rate | ros2 topic hz /diagnostics -> average rate: 3.061 (= motor 1 Hz + IMU 2 Hz diagnostic_rate_hz) |  |
| INFO | hardware | /joint_states rate | ros2 topic hz /joint_states -> no message in 9 s and 8 s. Expected: no fresh feedback; code at 4cc6ae4 motor_node.py: 'A cycle with no fresh joint publishes nothing rather than an empty message.' |  |
| WARN | hardware | /imu/data and /imu/euler rate | ros2 topic hz /imu/data, /imu/euler -> no message (9 s); topic info /imu/euler Publisher count: 1; IMU diag rx_packets 1505647 unchanged in all 7 msgs 13:36:59-13:37:02. Consistent with the IMU cable the operator unplugged around 11:30. | Plug the IMU cable back in, then confirm /imu/data is about 50 Hz and the dexmart/hi14_canopen diagnostic is level 0 before Friday's acceptance. |
| WARN | hardware | /diagnostics non-OK statuses | level 1 dexmart/hi14_canopen 'waiting for all TPDO1-4 / stale feedback' (can0 ERROR-ACTIVE, bitrate 500000, tpdo1..4_rate_hz 0.000, age unknown, all_tpdos_seen false). Only other status: level 0 dexmart/motor_can 'SocketCAN motor RX active; motion remains explicitly gated' (scheduler_faults 0, rejected_commands 0, armed_ids none, 4 buses UP VIRTUAL, transport_errors 0). | Re-check after the IMU is reconnected. |
| UNKNOWN | hardware | /imu/euler sample and /imu/data header frame_id | ros2 topic echo --once /imu/euler and /imu/data (8 s each) -> no message. frame_id imu_link is only the configured value (param and diagnostics), not seen in a header. | Read one sample after the IMU is reconnected. |
| PASS | hardware | /motor_status global state | echo --once /motor_status -> backend: SOCKETCAN, bus_interface: FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12, tx_policy: FD_ONLY, tx_authorized: true, estop_latched: false, scheduler_running: true, configured_count: 11, online_count: 0, fault_count: 0 |  |
| PASS | hardware | Per-motor driver-side state (requested_enable, fault_latched) | All 12 slots: requested_enable false, fault_latched false; diag armed_ids none, fd_pending_ids none |  |
| UNKNOWN | hardware | Per-motor feedback fields (error_code, temperatures, actual enable) | All 12: feedback_valid false, online false, actual_enable_known false. error_code 0 'Normal' and mos/motor_temp_raw 0 are defaults, not motor readings. | Start safe polling from the GUI (FD_ONLY; first make sure no joint is holding a load) during the acceptance check to read real error codes and temperatures. |
| INFO | hardware | Online joints / safe polling running | 0 of 11 configured online; rx_total: 0, tx_total: 0 since driver start 12:35:53, so no Discover or safe polling since the restart; Subscription count: 0 on /motor_status at 13:37 (no GUI attached). A silent bus without polling is expected. |  |
| WARN | config | Deployed motors.json vs git HEAD (runtime slots) | IPC sha256 829d702f.. == git 4cc6ae4 config/motors.json. Runtime slot 6 FR_calf id6: enabled_in_config true, mapping_confirmed true, direction 0 / zero_offset 0.0 (null at HEAD), frame_active false, motor absent. Slot 4 FR_hip id4: enabled_in_config false, not commissioned. Slot 5: unassigned. The FR leg has no usable joint. Laptop working tree 262fa5e5.. (slot 6 disabled) is not deployed. | After review, deploy the slot-6-disabled motors.json and confirm /motor_status slot 6 shows enabled_in_config false. |
| PASS | system | dexmart-robot.service runtime | systemctl show -> ActiveEnterTimestamp=Wed 2026-10-14 12:35:53 CST, NRestarts=0, Restart=always; journal since then: driver ready lines, no driver WARN/ERROR (the SIGINT warning at 12:35:53 is the previous instance stopping); usb2can bridges up since 11:23:44/11:23:49 |  |
| WARN | system | Boot-time network wait (start_robot.sh) | journalctl -b boot instance: '09:49:30 ... no network address after 30 s, starting anyway (other computers will not see the nodes until: sudo systemctl restart ...)'. The current 12:35:53 instance was a manual restart ('network address on wlan0 after 0 s'), not a boot test. IPC start_robot.sh sha256 c6e7dd4b.. == HEAD; working-tree fix 19b1b76f.. not deployed. | Deploy the fix, then do one cold boot: the laptop must receive /motor_status without restarting the service. |
| PASS | hardware | Laptop -> IPC ROS data path over Wi-Fi | Laptop (Lyrical): topic list shows all 8 topics; service list shows 6 /motor/* services; ros2 topic hz /motor_status -> average rate: 49.995 max 0.087s; echo --once OK (tx_policy: FD_ONLY); read-only get_parameters service round trip -> double_value=50.0, string_value='hold' |  |
| WARN | system | Laptop node-graph tools (node list, param get) | Laptop ros2 node list --no-daemon (8 s and 15 s spin) -> empty; ros2 param get /dexmart_motor_driver -> 'Node not found'. rmw_dds_common Gid.msg: humble 'char[24] data' vs lyrical 'char[16] data'; the IPC drivers log 'sequence size exceeds remaining buffer' when a laptop participant joins or leaves (count 79 -> 84 after one laptop ros2 topic list). Likely a Humble/Lyrical ros_discovery_info mismatch; the cause is not verified. The GUI at HEAD uses only topics and service_is_ready, with no node-graph API. | In the manual/HANDOFF, note that from the Lyrical laptop you check with topic and service tools (or ssh to the IPC), not node or param tools, and that the journal line is a cross-distro artifact. |
| PASS | system | Wi-Fi ping laptop -> IPC | ping -c 20 192.168.11.56 -> 20 received, 0% packet loss; rtt min/avg/max/mdev = 2.504/4.197/16.425/2.975 ms |  |
| INFO | system | Clock sync IPC vs laptop | IPC date 1791956850.904 inside the laptop window [..850.608, ..851.019]; NTPSynchronized=yes on both. Uptime puts boot at 10:27, but the journal shows the first robot start at 09:48:58, so the clock was about 38 min behind until NTP sync (inferred). | Optional: note in HANDOFF that ROS header stamps right after a cold boot can be off until Wi-Fi/NTP sync. |
| INFO | system | Driver process load | ps -> dexmart_motor_driver 20.3% CPU (average since start), dexmart_imu_driver 9.9%, usb2can bridges 0.4-0.6%; load average 0.47 |  |

## 系統健康與交付整潔

IPC（AAEON BOXER-8652AI，Ubuntu 22.04.5，kernel 5.15.148-tegra）目前狀態健康：load 1.21、記憶體可用 6.4Gi、磁碟只用 10%、溫度 42–49°C，CPU 不是瓶頸；耗 CPU 最多的是 motor driver（20%）和 IMU driver（10%）。（硬體，現在在 IPC 上觀察）
網路正常：wlan0 訊號 -61 dBm，tx 866.7 Mbit/s，ping 筆電 20/20 封包全收、平均 4.5 ms。所以「慢」應該不是頻寬或 CPU 造成的，主因較可能是 DDS 透過 Wi-Fi 做 discovery 本來就慢。另外 docker 是 enabled/active，docker0 雖然 DOWN 卻有 172.17.0.1，正好說明開機時 driver 的網路等待判斷為什麼會失效。
兩台 NTP 都已同步；單次 SSH 量到的時鐘差約 0.2 s，但 SSH 來回本身就有 0.5 s，這個差值在誤差範圍內。本次開機前系統時鐘慢了約 39 分鐘，10:29:45 才由 NTP 校正，所以 wtmp 記錄的開機時間是錯的。
交付前要處理：aaeon 擁有 NOPASSWD: ALL；sshd 的 passwordauthentication 是 yes；permitrootlogin 是 without-password；apt-daily 的兩個 timer 仍啟用（unattended-upgrades 沒有安裝）。
今天留下的雜物：staging 目錄（7.9M）、程式備份 tgz（5.0M）、7 份 motors.json.bak、2 份 robot.env.bak、1 份 dexmart-can-setup.bak、/tmp 底下 9 個檔，另有 /var/crash 裡 10/7 的 ros2 crash。全部只列出、沒有刪除。/etc/dexmart/robot.env 目前是 MOTOR_TX_POLICY=FD_ONLY。

| 狀態 | 類別 | 項目 | 證據 | 建議 |
|---|---|---|---|---|
| INFO | system | OS／kernel | uname -a: Linux BOXER-8652AI-B1 5.15.148-tegra aarch64; PRETTY_NAME="Ubuntu 22.04.5 LTS"（硬體） |  |
| PASS | system | Uptime／load | uptime: 13:37:04 up 3:10, load average: 1.21, 0.64, 0.46（硬體） |  |
| PASS | system | 記憶體 | free -h: Mem 7.4Gi total, 838Mi used, 6.4Gi available; Swap 0B used（硬體） |  |
| PASS | system | 磁碟 | df -h: /dev/nvme0n1p1 219G 21G used 189G avail 10%（/ 與 /home 在同一分割區）（硬體） |  |
| PASS | hardware | 溫度 | thermal_zone: cpu-thermal 47562, gpu-thermal 48687, tj-thermal 48312（m°C，約 42–49°C）（硬體） |  |
| INFO | system | CPU 用量前幾名 | ps --sort=-%cpu: dexmart_motor_driver 20.3% (PID 260443, start 12:35); dexmart_imu_driver 9.9% (PID 260445); usb2can_bridge vcan11/vcan12 0.6%（硬體） | CPU 有餘裕，速度瓶頸不在這裡。IMU driver 在沒有 IMU 線的情況下仍佔約 10% CPU，可能值得查原因（UNVERIFIED） |
| INFO | system | 記憶體用量前幾名 | ps --sort=-%mem: gnome-shell 1.6%, dockerd 1.1%, motor_driver 0.9%, imu_driver 0.8%, ros2-daemon 0.7%（硬體） | GDM 桌面與 dockerd 是無頭機器人不需要的常駐服務；要不要停用由操作員決定 |
| PASS | system | NTP 同步 | timedatectl（IPC 與筆電）: System clock synchronized: yes; NTP service: active（硬體） |  |
| PASS | system | IPC 與筆電時鐘差 | laptop_before=...230.173 ipc=...230.647 laptop_after=...230.684 -> offset≈0.219 s, ssh rtt 0.511 s：IPC 時間落在筆電前後兩次讀值之間（硬體） | 單次 SSH 量測的解析度只有 0.5 s 左右；需要毫秒級精度時改用 chronyc／ntpq 或多次取樣 |
| WARN | system | 開機前的時鐘偏差 | last: 'reboot system boot Wed Oct 14 09:48 still running'，但 uptime 3:10 @13:37 -> 實際約 10:27 開機；journal: 'Oct 14 10:29:45 systemd-resolved: Clock change detected'（硬體） | 開機初期時間錯誤約 39 分鐘，直到 NTP 同步為止；跨越這段時間的 log 與證據時間戳要小心解讀。hwclock 目前正確，原因 UNKNOWN |
| INFO | system | 網路介面 | ip -br addr: wlan0 UP 192.168.11.56/24; docker0 DOWN 172.17.0.1/16; can0 UP; vcan01/02/11/12 UNKNOWN; ether0/ether1 DOWN（硬體） |  |
| PASS | system | Wi-Fi 連線品質 | iw dev wlan0 link: SSID Dexmart, signal: -61 dBm, tx bitrate: 866.7 MBit/s VHT-MCS 9（硬體） |  |
| PASS | system | ping 筆電 | ping -c 20 192.168.11.120: 20 received, 0% packet loss; rtt min/avg/max 2.697/4.474/14.868 ms（硬體） | 頻寬與延遲都不是慢的原因；ROS 慢主要來自 DDS discovery 經過 Wi-Fi |
| WARN | config | Docker／docker0 | systemctl is-active docker: active; is-enabled: enabled; docker0 <NO-CARRIER,BROADCAST,MULTICAST,UP> 但有 172.17.0.1/16（硬體） | driver 的網路等待邏輯要明確檢查 wlan0（或排除 docker0），否則開機時 docker0 先有位址就會誤判網路已就緒（修正已在準備，尚未部署）。如果機器人用不到 docker，可由操作員決定是否停用 |
| INFO | system | 目前登入者 | who: （空）; last -n 10: 只有 aaeon 從 192.168.11.120 登入（硬體） |  |
| WARN | system | passwordless sudo 範圍 | sudo -n -l: (ALL) NOPASSWD: ALL（硬體） | 交付前決定要保留，還是限縮到需要的指令 |
| INFO | system | authorized_keys | wc -l ~/.ssh/authorized_keys: 1（硬體） | 交付前確認這把 key 是否要留給 ITRI，或改換成對方的 key |
| WARN | system | sshd 密碼登入 | sshd -T: passwordauthentication yes; permitrootlogin without-password（硬體） | 交付前決定是否關閉密碼登入 |
| WARN | system | 自動更新 | unattended-upgrades 未安裝（dpkg 'un'）; apt-daily.timer enabled active（上次 10:48）; apt-daily-upgrade.timer enabled active（上次 10:57）（硬體） | 不會自動升級套件，但 apt-daily 會在背景跑 apt update，期間佔用網路與 dpkg lock。建議操作員考慮 disable 這兩個 timer |
| PASS | system | journald 用量 | journalctl --disk-usage: 24.0M（硬體） |  |
| INFO | system | Core dump／crash | coredumpctl: command not found; /var/crash/_opt_ros_humble_bin_ros2.1000.crash 67172 bytes Oct 7 16:33（硬體） | 10/7 留下的舊 ros2 CLI crash 檔，交付前可以清掉 |
| WARN | doc | 雜物：staging 目錄 | du -sh ~/robot_dog.stage-20261014: 7.9M（硬體） | 建議交付前刪除（本次未刪） |
| INFO | doc | 雜物：程式備份 tgz | ~/robot_dog.bak-20261014-123512.tgz 5049854 bytes（硬體） | rollback 用；部署確認後再決定是否刪除 |
| WARN | config | 雜物：motors.json.bak-* | ~/robot_dog/config/ 底下 7 份: bak-20261014-114806/115950/120248/121125/121831/122718/before-reset（約 5 KB 各）（硬體） | 留在 config/ 容易被誤用；建議移出或刪除（本次未動） |
| INFO | config | 雜物：/etc 與 /usr/local/sbin 備份 | /etc/dexmart/robot.env.bak-20261014-123505, robot.env.bak-20261014-imu; /usr/local/sbin/dexmart-can-setup.bak-20261014（硬體） | 建議交付前清理（本次未刪） |
| INFO | system | 雜物：/tmp | /tmp/motors.json.new (5003 B, 12:27); /tmp/scan_vcan0{1,2}/vcan1{1,2}.log, /tmp/scan2_vcan*.log（共 8 個，720–864 B）（硬體） | 重開機會清掉；不需要額外處理 |
| INFO | config | robot.env TX policy | grep /etc/dexmart/robot.env: MOTOR_TX_POLICY=FD_ONLY（硬體） |  |

## 說明書對照 IPC

這是唯讀檢查：已拿三份交付手冊和 IPC 現況逐項比對，沒有送任何 CAN 訊框、沒有呼叫 service、沒有改任何檔案。
吻合的部分（現場硬體讀值）：系統版本、kernel、L4T、Python、ROS Humble、帳號與路徑、udev 序號、vcan 名稱、服務與 can0 設定。IPC 上的 motors.json 和三份手冊都與 git HEAD 完全相同。
不一致的有四項：
1. TX 模式：手冊寫交付值是 RX_ONLY，IPC 上實際是 FD_ONLY。
2. 開機等網路：手冊（HEAD 版和工作樹版）寫最多等 120 秒、docker0 不算，但 IPC 上部署的 start_robot.sh 只等 30 秒，也沒排除 docker0。今天 09:48 開機時 log 確實出現 no network address after 30 s。
3. Wi-Fi 轉接器：手冊寫 TP-Link，實際插的是 NetGear A6210（mt76x2u）。
4. 套件版本：ros-base、pytest、tomli 等多項版本和手冊表格不同。
已過時、需要改寫的段落：MOTOR_5_6 寫 slot 6 已啟用（還沒部署的 motors.json 改動會把它停用），gs_usb／IMU 轉接頭相關段落，以及 Esc／釋放的說明。三點校準與「零位填 URDF 角度」這部分，MOTOR_5_6 已經是新寫法。
IMU：can0 狀態 UP、500k、ERROR-ACTIVE，送出 0 筆；2 秒內收到 0 筆，和 11:30 拔掉 IMU 線的情況一致。

| 狀態 | 類別 | 項目 | 證據 | 建議 |
|---|---|---|---|---|
| PASS | doc | OS/kernel/L4T/Python/model (ENV:13,109-112; UM:52) | hardware: /proc/product=BOXER-8652AI-B1_J6.2.1_A00_1.0.0_20260205; Ubuntu 22.04.5 LTS; 5.15.148-tegra aarch64; R36 REVISION 4.4; Python 3.10.12 |  |
| PASS | doc | ROS distro and count (ENV:14,113,115) | hardware: /opt/ros=humble; dpkg -l ros-humble-* count = 191 |  |
| UNKNOWN | doc | RMW claim Fast DDS (ENV:113) | hardware: no RMW_IMPLEMENTATION in robot.env/start_robot.sh -> Humble default rmw_fastrtps_cpp likely; not checked with ros2 doctor |  |
| WARN | doc | ros-humble-ros-base version (UM:474) | doc 0.10.0-1jammy.20260910.003535; IPC dpkg-query: 0.10.0-1jammy.20260916.125240 | UM:474 改成 20260916.125240，或注明是安裝包內版本 |
| WARN | doc | pip package table (UM:485-496 vs IPC) | IPC: pytest 8.4.2 (doc 9.1.1), tomli 2.4.1 (doc 2.5.0), wrapt 1.13.3 / iniconfig 1.1.1 / Pygments 2.11.2 are system pkgs not user pip (doc 1.17.3/2.3.1/2.21.0) | UM 11.1 表改成 IPC 實際版本或明說是安裝包 4c0a127 以後的新版本；ENV §6 為準 |
| WARN | doc | ENV §6 pip table completeness (ENV:119-127) | pip list --user also has gs-usb 0.3.1, pyusb 1.3.1 (missing from ENV table); other 7 match | ENV:119-127 補 gs-usb 0.3.1、pyusb 1.3.1 |
| PASS | doc | apt requested packages (ENV:115; UM:475-479) | dpkg-query: build-essential 12.9ubuntu3, can-utils 2020.11.0-1, cmake 3.22.1-1ubuntu1.22.04.2, colcon 0.3.0-100, python3-pip 22.0.2+dfsg-1ubuntu0.7 |  |
| FAIL | config | MOTOR_TX_POLICY delivered value (ENV:29; UM:184,255) | hardware: /etc/dexmart/robot.env MOTOR_TX_POLICY=FD_ONLY (mtime 2026-10-14 12:35:05); doc says 交付時 RX_ONLY / 5.1 '預設是只收不送（RX_ONLY）' | 交付前由操作員決定：改回 RX_ONLY，或把 ENV:29、UM:255 改寫為 FD_ONLY |
| PASS | config | robot.env other values (ENV:26-33; UM:192-194) | hardware: MOTOR_CAN_INTERFACE= ; MOTOR_CAN_INTERFACES=FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12; IMU_CAN_INTERFACE=can0; ROS_DOMAIN_ID=78; SUBNET; DEXMART_ROOT=/home/aaeon/robot_dog; ROS_SETUP humble | ENV 表可補 MOTOR_CAN_BITRATE=1000000、IMU_CAN_BITRATE=500000 兩行（IPC 上有） |
| INFO | config | robot.env header comments on IPC stale | hardware: comment says names fixed by 80-dexmart-can.rules and 'on-board mttcan port stays can0 and is unused'; IMU now on can0 | 下次部署時更新 robot.env 註解（非手冊） |
| FAIL | doc | start_robot.sh net wait (ENV:145; UM:241,413 working tree) | deployed (== HEAD): net_wait_s=${DEXMART_NET_WAIT_S:-30}; awk picks any UP iface with IPv4 except lo (docker0 not excluded, no DEXMART_NET_IF). journal -b: 'Oct 14 09:49:30 ... no network address after 30 s, starting anyway' | 手冊工作樹版描述的是未部署的修正（120 s、排除 docker0/l4tbr0、DEXMART_NET_IF）；部署 fix 前不要交付這段，或同步部署 |
| FAIL | doc | Wi-Fi adapter model (ENV:20,61; UM:56,461) | hardware: lsusb 0846:9053 NetGear A6210; /sys/class/net/wlan0 driver mt76x2u; doc ENV:20/UM:56 'TP-Link TL-WN823N（只支援 2.4 GHz）' | ENV:20、UM:56 改 NetGear A6210（mt76x2u，2.4/5 GHz）；ENV:61 同頻段說明改寫；UM:461 驗證列注明是 TP-Link 那顆 |
| PASS | doc | IP address / user / hostname | hardware: wlan0 192.168.11.56/24 (SSID Dexmart); whoami=aaeon; docker0 172.17.0.1/16 DOWN |  |
| PASS | doc | kernel modules (ENV:129) | hardware: /lib/modules/5.15.148-tegra/updates: gs_usb.ko, rtl8xxxu.ko, mt76/ (mt76x2u.ko ...) |  |
| PASS | doc | udev rule + serials (ENV:19,41-42,147; UM:149-152) | hardware: 81-dexmart-usb2can.rules serial 394F354B3035 -> dexmart_usb2can0, 397E354C3035 -> dexmart_usb2can1; /dev/dexmart_usb2can0->ttyACM0, 1->ttyACM1 |  |
| PASS | doc | systemd services (ENV:18,87,144-149) | hardware: is-active dexmart-robot/usb2can@0/@1/can = active x4; robot,can enabled; unit User=aaeon, ExecStart start_robot.sh, Restart=always RestartSec=3 | ENV:18 把 dexmart-can 的作用從『gs_usb 轉接頭用』改成『確認 IMU can0／gs_usb』 |
| PASS | hardware | vcan interfaces (UM:150,437) | hardware: vcan01/02/11/12 UP; usb2can@ ExecStart ... usb2can_bridge --tx |  |
| PASS | hardware | IMU can0 wiring/bitrate (ENV:176-182; UM:175) | hardware: can0 UP ERROR-ACTIVE bitrate 500000 dbitrate 2000000 (rc.local sets fd on), TX packets 0; RX delta over 2 s = 0 (IMU cable unplugged ~11:30, consistent) | ENV:177 可補 rc.local 實際把 can0 設成 CAN-FD（dbitrate 2000000） |
| WARN | doc | INSTALL_REPORT vs UM:451 '交付的 IPC 是用複製檔案加手動建置' | hardware: INSTALL_REPORT version 4c0a127-20261013 date 2026-10-13 14:46:56 host BOXER-8652AI-B1 RESULT: PASS (645 passed, 11 skipped); robot_dog.prev-20261013-144629 exists | UM:451 改成：安裝包 4c0a127 於 10-13 在這台 IPC RESULT: PASS，之後程式以 git archive 複製 4cc6ae4 並手動建置 |
| PASS | config | command_timeout_action hold (UM:401-403) | hardware: system.yaml command_timeout_sec: 0.35, command_timeout_action: hold |  |
| PASS | config | deployed motors.json and docs vs HEAD | md5 IPC motors.json 3663bac8... == HEAD; IPC docs md5 == HEAD (working tree ENV/UM differ: uncommitted) |  |
| WARN | doc | Slot 6 status (MOTOR_5_6:12,110,130) | IPC motors.json slot6 motor_id 6 enabled True (=HEAD); doc MOTOR_5_6:12 '已啟用'; decision: slot 6 to be disabled | 部署 slot 6 停用後改 MOTOR_5_6:12 為未啟用，110/130 對應調整 |
| WARN | doc | gs_usb/IMU adapter outdated text (UM:94,422; ENV:192) | UM:94 '安裝 gs_usb 驅動（給 IMU 轉接頭用）'; UM:422 troubleshooting 'IMU 轉接頭（gs_usb）'; ENV:192 預設值給 gs_usb | UM:422 改成 can0 ERROR-PASSIVE/BUS-OFF；UM:94 注明交付 IPC 不用 gs_usb |
| PASS | doc | Calibration three-capture / 零位 = URDF angle | MOTOR_5_6:99-108 already: ＋端、−端、零位各自擷取; 填 3D 模型上的關節角度; 不用傾角儀. UM:337 '用手推動關節，量出方向、零點、限位' generic, ok | UM:337 可補一句三次擷取，連到 MOTOR_5_6 第 5 節 |
| INFO | doc | Esc/release/F12 statements to update when GUI stop behaviour changes | UM:279 上方『釋放 Esc』『軟體急停 F12』; UM:300 『按 Esc（放掉全部）或放這顆』; UM:305 『重新連上後按 Esc』; UM:311 『Esc 或「釋放」放掉所有出力』; UM:312 F12; UM:400 『按 Esc…會放掉力矩』; UM:401 『重新連上 GUI 後按 Esc』; MOTOR_5_6:150,153,169 Esc 放掉 | 新行為（停止＝慢回 URDF 0 並保持；『按住 1 秒：放掉力矩』；F12 放掉）上線後由協調者改這些行 |

## 原始指令輸出（各檢查 agent 的 raw_log，節錄）

### 服務、安裝、開機

```
IPC services/install/boot check 2026-10-14 13:18-13:28 CST, read-only, observed live on IPC (hardware); md5 vs laptop `git show HEAD:<f>` (4cc6ae4) = config.
$ ssh aaeon@192.168.11.56 'hostname; uptime -s' -> BOXER-8652AI-B1, boot 2026-10-14 10:27:03
$ systemctl is-enabled/is-active; show -p ActiveEnterTimestamp,NRestarts,Result,NeedDaemonReload,DropInPaths
dexmart-can        enabled  active(exited)  12:35:51 NRestarts=0 Result=success
dexmart-robot      enabled  active(running) 12:35:53 NRestarts=0 MainPID=260423
dexmart-usb2can@0  disabled active(running) 11:23:45 NRestarts=0 (udev SYSTEMD_WANTS, by design)
dexmart-usb2can@1  disabled active(running) 11:23:49 NRestarts=0
rc-local           enabled-runtime active(exited) 09:48:58 (pre-NTP wall time = mono 15.63 s)
NeedDaemonReload=no x4; DropInPaths= empty
$ systemctl --failed -> (empty)
$ journalctl -b -u dexmart-can
186x "dexmart-can: no gs_usb CAN adapter found" status=1/FAILURE; 12:35:39 "restart counter is at 186"
12:35:50 killed TERM (manual restart) -> 12:35:51 "can0 (on-board) already up at 500000, left untouched" / "all wanted roles resolved, nothing left to set up" / Finished
$ journalctl -b -u dexmart-robot (-p warning: -- No entries --)
"Scheduled restart job"=0; [ERROR]|[FATAL]|process has died|Traceback = 0
external stop/start: 11:33:28 11:38:07 11:49:00 11:49:14 12:03:24 12:14:36 12:19:27 12:28:01 12:35:53
net wait: boot start "no network address after 30 s, starting anyway"; all 9 later starts "network address on wlan0 after 0 s" (last 12:35:53)
"TX authorized" per driver connect: 11:23:49 (boot instance reconnect), 11:33:30, 11:38:09 FD_ONLY; 11:49:02..12:28:03 MOTION; 12:35:55 FD_ONLY
12:35:55 "Motor CAN bus FR healthy: vcan01 ... TX authorized (FD_ONLY)" (FL vcan02, RL vcan11, RR vcan12 same)
12:35:55 "HI14 driver ready: backend=socketcan, interface=can0, node_id=8, frame_id=imu_link; receive-only"
[WARN] x6 12:15:28/36 "command stale: RL_hip/RL_thigh/RL_calf holding position" (MOTION window)
378x "sequence size exceeds remaining buffer" (motor+imu) 11:34:12..12:36:12; no unit output after 12:36:12
$ journalctl -b -u dexmart-usb2can@0/@1 (-p warning: -- No entries --; error lines 0)
@0 13:19:25 forwarded=82018 crc_errors=0 tx_forwarded=99507 tx_errors=0 (unchanged 13:17-13:19)
@1 13:19:25 forwarded=129210 crc_errors=0 tx_forwarded=129224 tx_errors=0 (unchanged)
bridge procs started 11:23:44/11:23:49 (--tx); usb2can_bridge.py 257e8acc, usb2can_serial.py bcd53418 = pre-deploy tgz = deployed = HEAD
## Boot order (journalctl -o short-monotonic, dmesg; s since boot)
[11.52] timesyncd "System clock time unset or jumped backwards, restoring from recorded timestamp: Wed 2026-10-14 09:48:54 CST"
[162.91] timesyncd "Initial synchronization to time server 82.64.171.216:123 (0.fr.pool.ntp.org)" => earlier wall times ~38 min early
NetworkManager-wait-online + systemd-networkd-wait-online disabled; network-online.target active @14.17
[15.73] Started DEXMART robot dog ROS 2 drivers
[47.36] start_robot.sh "dexmart-robot: no network address after 30 s, starting anyway (other computers will not see the nodes until: sudo systemctl restart dexmart-robot)"
[48.70] motor + imu driver processes started; [49.61] "waiting for CAN interface vcan01, vcan02, vcan11, vcan12"
[132.20] usb 2-1.4 hub (SuperSpeed), [132.31] usb 1-2.4 (high-speed); [132.53] usb 2-1.4.4 -> mt76x2u; [135.02] wlan0 appears
[147.18] NM "dhcp4 (wlan0): state changed new lease, address=192.168.11.56"
boot USB serial: only ftdi_sio 1-3.3 [11.08]; first cdc_acm ttyACM0 1-2.4.2 [3402.71], ttyACM1 1-2.4.1 [3406.81]
[3402.95]/[3407.08] Started DEXMART USB2CAN board 0 / board 1
$ ip -br -4 addr -> docker0 DOWN 172.17.0.1/16; wlan0 UP 192.168.11.56/24
$ systemd-analyze critical-chain dexmart-robot.service
dexmart-robot.service @2h 8min 42.499s <- user-runtime-dir@1000.service @5.900s +1.485s <- ... (network-online.target not on chain)
## rc.local ($ sudo -n cat /etc/rc.local; root 0755 757 B 2026-02-06)
modprobe -r mttcan / can_raw / can; modprobe can / can_raw / mttcan
ip link set up can0 type can bitrate 500000 dbitrate 2000000 berr-reporting on fd on restart-ms 100
ethtool -s ether0 wol d; ethtool -s ether1 wol d
## md5: installed = IPC repo = laptop HEAD
946b3a21 dexmart-can.service (installed 10-14 12:35:50)
b61bf3ea dexmart-robot.service (10-13 14:46:54)
02da0526 dexmart-usb2can@.service (10-13 14:46:54)
394b3c75 /usr/local/sbin/dexmart-can-setup = can_setup.sh (10-14 12:35:50)
0635cfae 81-dexmart-usb2can.rules (10-13 14:46:54)
99901fc5 robot.env, 88be9e36 start_robot.sh, fa7ab40b install.sh: IPC repo = HEAD
81-dexmart-usb2can.rules.bundle: No such file (HEAD install.sh always writes it)
ABSENT 80-dexmart-can.rules; ABSENT /etc/systemd/system/dexmart-usb2can.service
/usr/local/sbin: dexmart-can-setup, dexmart-can-setup.bak-20261014 (6425 B, md5 3acf0f9d = pre-deploy can_setup.sh); /usr/local/bin: none
/etc/systemd/system: 3 unit files + multi-user.target.wants/{dexmart-can,dexmart-robot}.service; no drop-ins
$ loginctl show-user aaeon -> Linger=yes RuntimePath=/run/user/1000 State=active
## /etc/dexmart/robot.env (root 0644, 10-14 12:35:05)
MOTOR_CAN_INTERFACE= | IMU_CAN_INTERFACE=can0 | MOTOR_CAN_BITRATE=1000000 | IMU_CAN_BITRATE=500000 | MOTOR_TX_POLICY=FD_ONLY | ROS_DOMAIN_ID=78 | DEXMART_DISCOVERY_RANGE=SUBNET | DEXMART_ROOT=/home/aaeon/robot_dog | ROS_SETUP=/opt/ros/humble/setup.bash | MOTOR_CAN_INTERFACES=FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12
stale comments: "fixed by deploy/ipc/80-dexmart-can.rules", "on-board mttcan port stays can0 and is unused", "over wired Ethernet"
diff vs template: can_motor->blank, can_imu->can0, RX_ONLY->FD_ONLY, +MOTOR_CAN_INTERFACES
backups: robot.env.bak-20261014-imu (10:05:42, IMU_CAN_INTERFACE= blank); robot.env.bak-20261014-123505 (MOTOR_TX_POLICY=MOTION, only diff)
other copies: ~/robot_dog.bak-20261013, ~/robot_dog.prev-20261013-144629, ~/robot_dog.stage-20261014, ~/robot_dog.bak-20261014-123512.tgz
```

### CAN 與 USB（只聽）

```
# 2026-10-14 13:18-13:21 CST, hardware (observed on the IPC now), read-only, no frame sent.
# laptop -> aaeon@192.168.11.56 (BOXER-8652AI-B1, "up 2:51" at 13:18:37). Dimension: CAN interfaces + USB.
$ ip -details -statistics link show can0
can <BERR-REPORTING,FD> state ERROR-ACTIVE (berr-counter tx 0 rx 0) restart-ms 100
bitrate 500000 sample-point 0.870 | dbitrate 2000000 dsample-point 0.720 | clock 50000000
re-started 0 bus-errors 0 arbit-lost 0 error-warn 0 error-pass 0 bus-off 0
RX packets 1505647 errors 0 dropped 0 missed 0 | TX packets 0 errors 0 dropped 0
$ ip -details -statistics link show vcan01|vcan02|vcan11|vcan12
all <NOARP,UP,LOWER_UP> state UNKNOWN, errors/dropped 0, RX=TX packets:
vcan01 52351 | vcan02 129175 | vcan11 139350 | vcan12 119085
$ sudo -n grep -n "ip link" /etc/rc.local   (vendor can0 setup)
14:sudo ip link set up ${CAN_INTERFACE} type can bitrate 500000 dbitrate 2000000 berr-reporting on fd on restart-ms 100
$ for i in can0 vcan01 vcan02 vcan11 vcan12; do timeout -s INT 4 candump -L $i >/tmp/ipccheck_$i.log 2>/tmp/ipccheck_$i.err & done; wait
before 13:19:29.687 can0 tx=0 rx=1505647 | vcan01/02/11/12 tx=52351/129175/139350/119085
after  13:19:33.701 can0 tx=0 rx=1505647 | vcan counters unchanged
wc -l: 0 frames on all five interfaces; stderr empty
re-read 13:21:16: can0 tx=0 rx=1505647
$ ls -l /dev/dexmart_usb2can* /dev/serial/by-id /dev/serial/by-path
/dev/dexmart_usb2can0 -> ttyACM0 = usb-SOULDE_Studio_USB2CAN_394F354B3035 (usb-0:2.4.2)
/dev/dexmart_usb2can1 -> ttyACM1 = usb-SOULDE_Studio_USB2CAN_397E354C3035 (usb-0:2.4.1)
ttyUSB0 = usb-FTDI_FT230X_Basic_UART_DU0DA0T7 (usb-0:3.3)
(udev rules map serial 394F354B3035 -> dexmart_usb2can0, 397E354C3035 -> dexmart_usb2can1)
$ lsusb ; lsusb -t   (trimmed)
Bus01 root P2 Realtek 0bda:5489 hub > P4 Genesys 05e3:0610 hub > P1 Dev15 cdc_acm 12M (ttyACM1), P2 Dev10 cdc_acm 12M (ttyACM0)
Bus01 root P3 Microchip 0424:2514 hub > P3 Dev4 0403:6015 ftdi_sio 12M
Bus02 root P1 Realtek 0bda:0489 hub > P4 Genesys 05e3:0626 hub > P4 Dev4 NetGear A6210 0846:9053 mt76x2u 5000M
$ sudo -n dmesg -T | grep -E "usb .*: new|USB disconnect|unable to enumerate|cdc_acm|error -(32|71)"
10:27:04-05 usb 1-2, 2-1, 1-3, 1-3.3 new (root-side hubs, FTDI)
10:29:14 usb 2-1.4, 1-2.4 new (Genesys hub); usb 2-1.4.4 new SuperSpeed (Wi-Fi)
10:29:14-17 usb 1-2.4.3 low-speed #6-#9: device descriptor read/64, error -32; device not accepting address N, error -71
10:29:15 usb 1-2.4-port3: attempt power cycle; usb 2-1.4.4: reset SuperSpeed USB device number 4
10:29:17 usb 1-2.4-port3: unable to enumerate USB device; usbcore: registered new interface driver mt76x2u
11:23:41 usb 1-2.4.2 new full-speed #10 -> 11:23:44 cdc_acm 1-2.4.2:1.0: ttyACM0
11:23:42-44 usb 1-2.4.3 low-speed #11-#14 same error -32/-71 -> usb 1-2.4-port3: unable to enumerate USB device
11:23:48 usb 1-2.4.1 new full-speed #15 -> cdc_acm 1-2.4.1:1.0: ttyACM1
count "error -(32|71)" since boot = 12 (all 1-2.4.3); count "disconnect" = 0
# same signature at 09:11 today with the hub on upstream port 1-2.3 (usb 1-2.3.3, docs/evidence/2026-10-14_usb_hub_port3_and_spare_board_id6_aaeon.log):
# the failure follows the Genesys hub port 3 (or what is plugged in it), not the IPC root port.
# Wi-Fi A6210 (wlan0) is on the same Genesys hub (SuperSpeed side 2-1.4.4) as both USB2CAN boards.
$ systemctl show dexmart-usb2can@0/@1 ; journalctl -u <unit> -b
@0 active/running NRestarts=0 start 11:23:45 PID 70751 "TX enabled, ch1=vcan01 ch2=vcan02 crc=on"
@1 active/running NRestarts=0 start 11:23:49 PID 70965 "TX enabled, ch1=vcan11 ch2=vcan12 crc=on"
since boot: no line besides start-up and 10 s stats; no stats line with nonzero crc_errors/dropped_bytes/tx_dropped/tx_errors/tx_stale
last 20 lines (13:16:14-13:19:25), constant:
@0 forwarded=82018 crc_errors=0 dropped_bytes=0 tx_forwarded=99507 tx_dropped=0 tx_errors=0 tx_stale=0 tx_fd_pending=0
@1 forwarded=129210 crc_errors=0 dropped_bytes=0 tx_forwarded=129224 tx_dropped=0 tx_errors=0 tx_stale=0 tx_fd_pending=0
last change of forwarded and tx_forwarded on both: 12:36:03 (bus silent since)
cross-check: vcan01+vcan02=181526 vs @0 82018+99507=181525; vcan11+vcan12=258435 vs @1 129210+129224=258434 (within 1 frame each, unexplained)
$ ps -o lstart -p 260423,260443 ; cat /proc/260423/cmdline
started 12:35:52/12:35:53: ros2 launch dexmart_bringup system.launch.py motor_backend:=socketcan
  motor_can_interfaces:=FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12 imu_backend:=socketcan imu_can_interface:=can0
  motor_tx_policy:=FD_ONLY start_gui:=false
$ cat -n /etc/dexmart/robot.env  (effective lines)
7 MOTOR_CAN_INTERFACE= | 8 IMU_CAN_INTERFACE=can0 | 10 IMU_CAN_BITRATE=500000 | 14 MOTOR_TX_POLICY=FD_ONLY
23 MOTOR_CAN_INTERFACES=FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12
5 (comment) "the IPC's on-board mttcan port stays can0 and is unused"  <- stale vs line 8
16 (comment) "reaches the IPC over wired Ethernet"  <- stale per known context (laptop link is Wi-Fi)
# config/doc (laptop, git HEAD 4cc6ae4): git show HEAD:can_control/usb2can_bridge.py -> drops only extended/RTR/
# error/ID>0x7FF/DLC!=8 (tx_dropped); any other 8-byte frame incl. FC/MIT is forwarded; the FD-only fence is the driver's.
# Temp files left on the IPC: /tmp/ipccheck_{can0,vcan01,vcan02,vcan11,vcan12}.{log,err} (all empty).
# Laptop copy of this log: /tmp/claude-1294801159/ipccheck/can_usb_raw.log
```

### 軟體完整性與 IPC 上的離線測試

```
# IPC software integrity + offline tests | 2026-10-14 13:28-13:41 CST | aaeon@192.168.11.56 BOXER-8652AI-B1 | read-only
# [HW]=observed on the IPC now (deploy state, not motor verification) [OFF]=mock/offline test [CFG]=config file content

## 1 [HW] shipped files vs git HEAD 4cc6ae4
laptop$ git archive HEAD <shipped paths> | tar -x -C /tmp/claude-1294801159/ipccheck/head; find . -type f | md5sum -> 181 files; symlink ros2_ws/src/can_control -> ../..
ipc$ cd ~/robot_dog; find <same paths> docs (prune ros2_ws/{build,install,log} __pycache__ .pytest_cache) -type f | md5sum -> 188 files; symlink ros2_ws/src/can_control -> ../..
LC_ALL=C join/comm: SAME 181 | DIFFER 0 | MISSING ON IPC 0
EXTRA ON IPC (7): config/motors.json.bak-20261014-{114806,115950,120248,121125,121831,122718}, config/motors.json.bak-20261014-before-reset (11:38-12:27; backup naming of can_control/hmi/sweep.py)
stand_zero.json, tests/fixtures/sweep_20261005.csv: absent
install/can_control/share/can_control/config: 4 *.json symlinks only (setup.py glob("config/*.json")) -> .bak not installed
not shipped: __pycache__ (tests, can_control{,/ros2,/hmi}, docs/checklists), .pytest_cache (10-13 18:22), INSTALL_REPORT.txt "version: 4c0a127-20261013" + INSTALL_TESTS.log "645 passed, 11 skipped" (10-13)

## 2 [CFG] config/motors.json
ipc md5 3663bac89e8f4549afa8a97879d948bf = laptop `git show HEAD:config/motors.json | md5sum`
slot|joint|id|bus|enabled|mapping|dir|zero|min|max|mit_p_max   (file values only, not verification)
1|RR_hip|1|RR|T|T|-1|-0.0982|-1.6321|1.5063|12.5
2|RR_thigh|2|RR|T|T|1|-0.6201|-2.6724|-0.0734|12.5
3|RR_calf|3|RR|T|T|1|-2.1786|-2.9|-1.8166|3.2
4|FR_hip|4|FR|F|F|null|null|null|null|12.5
5|FR_thigh|null|FR|F|F|null|null|null|null|null
6|FR_calf|6|FR|T|T|null|null|-1.02|0.29|3.2
7|RL_hip|7|RL|T|T|-1|0.7284|-0.8871|2.2875|12.5
8|RL_thigh|8|RL|T|T|-1|0.5713|0.0372|2.9265|12.5
9|RL_calf|9|RL|T|T|-1|0.0328|-0.3183|0.9756|3.2
10|FL_hip|10|FL|T|T|1|-0.7841|-2.4119|0.7017|12.5
11|FL_thigh|11|FL|T|T|-1|-1.5398|-2.0806|0.2627|3.2
12|FL_calf|12|FL|T|T|-1|2.3868|2.0176|2.9|3.2
ipc$ python3 -c "...load_motor_configs('config/motors.json')" -> 12
slot 6: HEAD = operator decision 2026-10-13 (keep enabled); laptop working tree (uncommitted, NOT deployed): enabled/mapping -> false, min/max -> null

## 3 [HW] install tree
ls install -> can_control dexmart_bringup dexmart_msgs
readlink -f .../dexmart_bringup/config/system.yaml -> /home/aaeon/robot_dog/ros2_ws/src/dexmart_bringup/config/system.yaml
readlink -f .../can_control/config/motors.json -> /home/aaeon/robot_dog/config/motors.json
readlink -f build/can_control/can_control -> /home/aaeon/robot_dog/can_control
log/latest_build -> build_2026-10-14_12-35-18: "run_until_complete finished with '0'"

## 4 [HW] fence stamp, driver journal
~/.local/state/dexmart/fence_stamp.json (12:35:43): digest bb31a8addd512ee4fc13107c8786915dc8769e8403b6a8adebd9ed77b7f884e5 root /home/aaeon/robot_dog
ipc$ python3 -c "...fence_stamp.stamp_status()" -> (True, 'fence tests passed 2026-10-14T12:35:43+0800 for the current TX-path code')
laptop: fence_digest(HEAD archive) -> bb31a8ad...f884e5 (same)
systemctl show dexmart-robot: User=aaeon active/running ExecMainStartTimestamp=12:35:53 NRestarts=0
journalctl -u dexmart-robot | grep -c 'socketcan backend refused' -> 0 (current boot only; boot 10:27:03; 10 driver starts)
12:35:55 "Motor driver ready: backend=socketcan, interface=FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12, slots=12, control_rate=50 Hz"
12:35:55 "HI14 driver ready: backend=socketcan, interface=can0, node_id=8, frame_id=imu_link; receive-only"
(out of scope) [47.36s] "no network address after 30 s, starting anyway"; 1st start stamped 09:48:58 before NTP sync [162.9s]; 12:35:53 "network address on wlan0 after 0 s"

## 5 [OFF] offline suite on the IPC (mock/offline, NOT hardware verification)
Deviation: conftest.py rewrites ~/.local/state/dexmart/fence_stamp.json after a full fence pass -> XDG_STATE_HOME=/tmp/ipccheck/state{A,B} PYTHONDONTWRITEBYTECODE=1 nice -n 19 -rfEs, detached, polled.
Pre-check: socketcan tests inject FakeTransport (socket opened only in start()); test_ipc_* fake ip/ros2/candump first on PATH; ROS refusal test uses can99.
A$ cd ~/robot_dog && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 timeout 1200 python3 -m pytest tests -q -p no:cacheprovider -rfEs
  -> 711 passed, 18 skipped in 29.08s (rc 0)
B$ same + source humble + install/setup.bash, ROS_DOMAIN_ID=191 ROS_LOCALHOST_ONLY=1 QT_QPA_PLATFORM=offscreen, /usr/bin/python3
  -> 741 passed, 12 skipped in 32.05s (rc 0)
failures 0; no exception/warning lines
skips: 9x "could not import 'PySide6'"; 3x test_joint_frame_derivation.py "file not shipped in the customer bundle"; A only: 6x rclpy/dexmart_msgs/sensor_msgs
test stamps /tmp/ipccheck/state{A,B}: digest bb31a8ad... (= deployed)
read-only proof: find ~/robot_dog -newermt "2026-10-14 13:30" -> none; real stamp md5 67322c537f2fdd0b494db26dd7b69690 mtime 12:35:43 unchanged; tree md5 f9aea6802c73ebaf8058f3e9d2e15794 before = after

## 6 [system] environment
Python 3.10.12 (/usr/bin/python3); ROS_DISTRO unset in plain ssh, humble after sourcing
pip: numpy 1.21.5, pyserial 3.5, pytest 8.4.2, pytest-cov 3.0.0, python-can 4.6.1; PySide6: ModuleNotFoundError
```

### ROS 2 執行期

```
# IPC ROS 2 runtime check (read-only) 2026-10-14 13:35-13:48 CST. IPC aaeon@192.168.11.56 BOXER-8652AI-B1 (Humble), laptop (Lyrical). No CAN frame sent, no /motor/* service called, nothing restarted or edited.
$ ssh ipc 'ros2 node list --no-daemon --spin-time 5'
/dexmart_hi14_imu_driver
/dexmart_motor_driver
$ ssh ipc 'ros2 topic list -t'
/diagnostics [diagnostic_msgs/msg/DiagnosticArray]  /imu/data [sensor_msgs/msg/Imu]  /imu/euler [geometry_msgs/msg/Vector3Stamped]  /joint_states [sensor_msgs/msg/JointState]  /motor_commands [dexmart_msgs/msg/MotorCommandArray]  /motor_status [dexmart_msgs/msg/MotorStatusArray]  /parameter_events  /rosout
$ ssh ipc 'ros2 service list -t'
/motor/{discover,e_stop,enable,safe_feedback_poll,set_command,set_mapping} + 6 parameter services per node
$ ssh ipc 'ros2 param dump /dexmart_motor_driver'
backend: socketcan  bus_fault_policy: isolate  command_timeout_action: hold  command_timeout_sec: 0.35  control_rate_hz: 50.0  enable_keepalive_hz: 5.0  feedback_timeout_sec: 0.35  max_position_step_rad: 0.1745  motor_can_bitrate: 1000000  motor_can_interfaces: FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12  <tx policy>: FD_ONLY  publish_rate_hz: 50.0  diagnostic_rate_hz: 1.0
$ ssh ipc 'ros2 param dump /dexmart_hi14_imu_driver'
backend: socketcan  imu_can_interface: can0  imu_can_bitrate: 500000  imu_node_id: 8  frame_id: imu_link  feedback_timeout_sec: 0.25  imu_publish_rate_hz: 50.0  diagnostic_rate_hz: 2.0
(values == git 4cc6ae4 system.yaml + launch overrides)
$ ssh ipc 'ros2 topic hz' (5 topics in parallel, 9 s)
/motor_status average rate: 47.900 max 0.355s (parallel CLI start-up); alone 10 s: average rate: 49.995 min 0.018s max 0.022s
/diagnostics average rate: 3.061
/joint_states: no message (alone 8 s: none)  /imu/data: no message  /imu/euler: no message (Publisher count: 1)
$ ssh ipc 'ros2 topic echo --once /motor_status'
backend: SOCKETCAN  bus_interface: FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12  tx_policy: FD_ONLY  tx_authorized: true  estop_latched: false  scheduler_running: true  configured_count: 11  online_count: 0  fault_count: 0  rx_total: 0  tx_total: 0  bus_state: VIRTUAL
slots 1-3 RR id1-3, 7-9 RL id7-9, 10-12 FL id10-12: enabled_in_config true, mapping_confirmed true, state OFFLINE, feedback_valid false
slot 4 FR_hip id4: enabled_in_config false, mapping_confirmed false, safety_limits_configured false, OFFLINE
slot 5 FR_thigh: motor_id 0, assigned false, 'UNASSIGNED / NOT PRESENT'
slot 6 FR_calf id6: enabled_in_config true, mapping_confirmed true, direction 0, zero_offset 0.0, frame_active false, OFFLINE
all 12 (driver side): requested_enable false, fault_latched false; actual_enable_known false; feedback_valid false -> error_code 0 'Normal' and temp_raw 0 are defaults, not readings (UNKNOWN)
$ ssh ipc 'ros2 topic echo /diagnostics' (5 s, 11 msgs, 13:36:59-13:37:02)
level 1 dexmart/hi14_canopen 'waiting for all TPDO1-4 / stale feedback' can0 can_state ERROR-ACTIVE bitrate 500000 tpdo1..4_rate_hz 0.000 age unknown all_tpdos_seen false rx_packets 1505647 (unchanged in all 7 msgs)
level 0 dexmart/motor_can 'SocketCAN motor RX active; motion remains explicitly gated' online_motors 0 fd_pending_ids none armed_ids none scheduler_faults 0 rejected_commands 0; FR/FL/RL/RR UP VIRTUAL transport_errors 0
$ ssh ipc 'ros2 topic info -v' -> Subscription count: 0 on /motor_status /joint_states /imu/data /imu/euler (13:37)
$ ssh ipc 'ps; systemctl show dexmart-robot.service; cat /etc/dexmart/robot.env'
launch 12:35:52 'system.launch.py motor_backend:=socketcan motor_can_interfaces:=FR=vcan01,... imu_can_interface:=can0 motor_tx_policy:=FD_ONLY start_gui:=false'; drivers pid 260443/260445 since 12:35:53; usb2can bridges since 11:23:44/11:23:49
ActiveEnterTimestamp=Wed 2026-10-14 12:35:53 CST  NRestarts=0  Restart=always
robot.env: MOTOR_TX_POLICY=FD_ONLY  ROS_DOMAIN_ID=78  DEXMART_DISCOVERY_RANGE=SUBNET
driver env: ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_LOCALHOST_ONLY=0 (RMW default)
journal since 12:35:53 (manual restart, not a boot): 'network address on wlan0 after 0 s'; driver ready lines; no driver WARN/ERROR; 'sequence size exceeds remaining buffer' x79 (12:36:11-12, 13:38-13:39)
$ ssh ipc 'journalctl -u dexmart-robot.service -b | grep network' -> boot instance: '09:49:30 ... no network address after 30 s, starting anyway (other computers will not see the nodes until: sudo systemctl restart ...)'; restarts 11:33-12:35 all 'wlan0 after 0 s'
sha256 IPC start_robot.sh c6e7dd4b == HEAD; motors.json 829d702f == HEAD (laptop working tree 19b1b76f / 262fa5e5 differ: not deployed)
ps: motor_driver 20.3% CPU, imu_driver 9.9%, bridges 0.4-0.6%; load 0.47
clock: IPC 1791956850.904 within laptop [..850.608, ..851.019]; NTPSynchronized=yes both; uptime 12028 s at 13:47:30 -> boot 10:27 while journal shows first start 09:48:58 (clock ~38 min behind before NTP sync, inferred)
# Laptop (Lyrical, ROS_DOMAIN_ID=78, SUBNET)
$ ping -c 20 -i 0.5 192.168.11.56 -> 20 received, 0% packet loss; rtt min/avg/max/mdev = 2.504/4.197/16.425/2.975 ms
$ ros2 node list --no-daemon --spin-time 8 (and 15) -> (empty)
$ ros2 topic list -> all 8 topics; ros2 service list -> 6 /motor/* + parameter services
$ ros2 topic hz /motor_status (12 s) -> average rate: 49.995 max 0.087s
$ ros2 topic echo --once /motor_status -> tx_policy: FD_ONLY online_count: 0 estop_latched: false
$ ros2 param get /dexmart_motor_driver control_rate_hz -> Node not found
$ ros2 service call /dexmart_motor_driver/get_parameters (read-only) -> double_value=50.0, string_value='hold'
$ rmw_dds_common Gid.msg: lyrical 'char[16] data' vs humble 'char[24] data'
$ journal 'sequence size' count 79 (13:41:18) -> 84 (13:41:23) after one laptop 'ros2 topic list'; new lines at 13:41:19 and 13:41:23
(saved: /tmp/claude-1294801159/ipccheck/raw_log_ros2_runtime.txt; IPC temp files only under /tmp/ipccheck_hz)
```

### 系統健康與交付整潔

```
## 2026-10-14 13:37 CST, IPC aaeon@192.168.11.56, read-only (hardware observation)
$ uname -a; grep PRETTY /etc/os-release; uptime; free -h; df -h / /home
Linux BOXER-8652AI-B1 5.15.148-tegra #3 SMP PREEMPT Wed Feb 11 19:05:56 CST 2026 aarch64
PRETTY_NAME="Ubuntu 22.04.5 LTS"
13:37:04 up 3:10, 0 users, load average: 1.21, 0.64, 0.46
Mem: 7.4Gi total 838Mi used 6.4Gi avail; Swap 3.7Gi 0B used
/dev/nvme0n1p1 219G 21G 189G 10% / (and /home)
$ thermal_zone*/type,temp
cpu 47562 gpu 48687 cv0 43468 cv1 44937 cv2 42437 soc0 45500 soc1 46375 soc2 44000 tj 48312
$ ps aux --sort=-%cpu | head
260443 20.3% dexmart_motor_driver (start 12:35)
260445  9.9% dexmart_imu_driver (start 12:35)
70965   0.6% can_control.usb2can_bridge --tty /dev/dexmart_usb2can1 --ch1 vcan11 --ch2 vcan12
$ ps aux --sort=-%mem | head
gdm gnome-shell 1.6%; dockerd 1.1%; motor_driver 0.9%; imu_driver 0.8%; ros2-daemon 0.7%
$ laptop date; ssh date; laptop date
laptop_before=1791956230.173 ipc=1791956230.647 laptop_after=1791956230.684 -> offset~0.219 s (ssh rtt 0.511 s, within resolution)
$ timedatectl (both)
System clock synchronized: yes / NTP service: active
$ ip -br addr
can0 UP; docker0 DOWN 172.17.0.1/16; wlan0 UP 192.168.11.56/24; vcan01/02/11/12 UNKNOWN; ether0/1 DOWN
$ iw dev wlan0 link
SSID: Dexmart; signal: -61 dBm; rx 325.0 MBit/s VHT-MCS 7; tx bitrate: 866.7 MBit/s VHT-MCS 9
$ ping -c 20 -i 0.3 192.168.11.120
20 packets transmitted, 20 received, 0% packet loss
rtt min/avg/max/mdev = 2.697/4.474/14.868/3.100 ms
$ systemctl is-active docker; is-enabled docker; ip -br link show docker0
active / enabled / docker0 DOWN <NO-CARRIER,BROADCAST,MULTICAST,UP>
$ who; last -n 10
(who empty) aaeon pts/0 192.168.11.120 sessions 09:15-12:28; reboot 09:17, reboot 09:48 still running
$ journalctl -b | grep 'Clock change'
Oct 14 10:29:45 systemd-resolved[588]: Clock change detected. Flushing caches.  (uptime implies boot ~10:27; wtmp 09:48 = pre-NTP clock ~39 min behind)
$ sudo -n -l
(ALL : ALL) ALL; (ALL) NOPASSWD: ALL
$ wc -l ~/.ssh/authorized_keys
1
$ sudo -n sshd -T | grep -iE 'passwordauth|permitroot|pubkeyauth'
permitrootlogin without-password; pubkeyauthentication yes; passwordauthentication yes
$ systemctl is-enabled/is-active
apt-daily.timer enabled active (last 10:48); apt-daily-upgrade.timer enabled active (last 10:57)
unattended-upgrades.service: No such file or directory; dpkg: 'un unattended-upgrades'
$ journalctl --disk-usage
Archived and active journals take up 24.0M
$ coredumpctl list -> command not found; ls /var/crash
_opt_ros_humble_bin_ros2.1000.crash 67172 Oct 7 16:33
$ clutter (listed only, nothing deleted)
7.9M ~/robot_dog.stage-20261014
5049854 ~/robot_dog.bak-20261014-123512.tgz
~/robot_dog/config/motors.json.bak-20261014-{114806,115950,120248,121125,121831,122718,before-reset} (7 files, ~5 KB)
/etc/dexmart/robot.env.bak-20261014-123505 (1107), robot.env.bak-20261014-imu (1103)
/usr/local/sbin/dexmart-can-setup.bak-20261014 (6425)
/tmp/motors.json.new (5003); /tmp/scan_vcan{01,02,11,12}.log (720); /tmp/scan2_vcan{01,02,11,12}.log (768-864)
$ grep ^MOTOR_TX_POLICY /etc/dexmart/robot.env
MOTOR_TX_POLICY=FD_ONLY
No CAN frames sent, no services called, nothing restarted/edited/deleted.
```

### 說明書對照 IPC

```
ssh aaeon@192.168.11.56 (read-only), 2026-10-14 ~12:50
cat /proc/product -> BOXER-8652AI-B1_J6.2.1_A00_1.0.0_20260205
lsb_release -ds; uname -rm -> Ubuntu 22.04.5 LTS; 5.15.148-tegra aarch64
/etc/nv_tegra_release -> R36 (release), REVISION: 4.4
python3 --version -> Python 3.10.12 ; whoami aaeon ; HOME /home/aaeon
ls /opt/ros -> humble ; dpkg -l|grep -c '^ii  ros-humble-' -> 191
dpkg-query -W: ros-humble-ros-base 0.10.0-1jammy.20260916.125240; build-essential 12.9ubuntu3; can-utils 2020.11.0-1; cmake 3.22.1-1ubuntu1.22.04.2; colcon 0.3.0-100; python3-pip 22.0.2+dfsg-1ubuntu0.7
pip list --user: exceptiongroup 1.3.1, gs-usb 0.3.1, packaging 26.3, pluggy 1.6.0, pytest 8.4.2, python-can 4.6.1, pyusb 1.3.1, tomli 2.4.1, typing_extensions 4.16.0
pip list (system): iniconfig 1.1.1, Pygments 2.11.2, wrapt 1.13.3
sudo -n cat /etc/dexmart/robot.env (mtime 2026-10-14 12:35:05):
  MOTOR_CAN_INTERFACE= ; IMU_CAN_INTERFACE=can0 ; MOTOR_CAN_BITRATE=1000000 ; IMU_CAN_BITRATE=500000
  MOTOR_TX_POLICY=FD_ONLY ; ROS_DOMAIN_ID=78 ; DEXMART_DISCOVERY_RANGE=SUBNET
  DEXMART_ROOT=/home/aaeon/robot_dog ; ROS_SETUP=/opt/ros/humble/setup.bash
  MOTOR_CAN_INTERFACES=FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12
  (header comment stale: '80-dexmart-can.rules', 'on-board can0 ... unused')
systemctl is-active dexmart-robot dexmart-usb2can@0 dexmart-usb2can@1 dexmart-can -> active x4; is-enabled robot,can -> enabled
dexmart-robot.service: User=aaeon ExecStart=/home/aaeon/robot_dog/deploy/ipc/start_robot.sh Restart=always RestartSec=3 RestartPreventExitStatus=2
81-dexmart-usb2can.rules: 394F354B3035 -> dexmart_usb2can0 (@0); 397E354C3035 -> dexmart_usb2can1 (@1)
ls -l /dev/dexmart_usb2can* -> usb2can0->ttyACM0, usb2can1->ttyACM1
ip -br addr: wlan0 UP 192.168.11.56/24; docker0 DOWN 172.17.0.1/16; can0 UP; vcan01/02/11/12 UNKNOWN(UP)
nmcli: wlan0:wifi:connected:Dexmart
lsusb: 0846:9053 NetGear, Inc. A6210 ; wlan0 driver mt76x2u
/lib/modules/5.15.148-tegra/updates: gs_usb.ko mt76/ rtl8xxxu.ko ...
ip -details -s link show can0: state ERROR-ACTIVE (berr tx 0 rx 0) restart-ms 100 bitrate 500000 dbitrate 2000000; RX 1505647 pkts; TX 0 pkts
can0 rx_packets delta over 2 s -> 0   (IMU cable unplugged ~11:30)
/etc/rc.local: ip link set up can0 type can bitrate 500000 dbitrate 2000000 berr-reporting on fd on restart-ms 100
start_robot.sh (IPC == git HEAD): net_wait_s="${DEXMART_NET_WAIT_S:-30}"; awk '$1 != "lo" && $2 == "UP" && NF >= 3' (no docker0/bridge exclusion, no DEXMART_NET_IF)
journalctl -u dexmart-robot -b | grep network:
  Oct 14 09:49:30 start_robot.sh[1293]: dexmart-robot: no network address after 30 s, starting anyway
  Oct 14 11:33:29 ... network address on wlan0 after 0 s (later restarts 12:03..12:35 all 'after 0 s')
system.yaml: command_timeout_sec: 0.35 ; command_timeout_action: hold
INSTALL_REPORT.txt: version 4c0a127-20261013 date 2026-10-13 14:46:56 host BOXER-8652AI-B1; PASS (full: tests): 645 passed, 11 skipped; RESULT: PASS
ls -d ~/robot_dog.prev-* -> /home/aaeon/robot_dog.prev-20261013-144629
md5 IPC config/motors.json 3663bac89e8f... == git show HEAD:config/motors.json
IPC motors.json slots (motor_id, enabled): 1T 2T 3T 4F None/F 6T 7T 8T 9T 10T 11T 12T
md5 IPC docs/manual/*.md == git HEAD (working tree ENV/UM have uncommitted edits: 120 s net wait, NetGear table)
laptop: git diff HEAD -- docs/manual -> ENV:145 '最多 30 秒' -> '最多 120 秒…docker0 不算'; UM 4.5 adds NetGear A6210 row
No CAN frames sent; no ROS services called; no files changed.
```

