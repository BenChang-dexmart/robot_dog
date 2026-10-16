# 2026-10-15 SOULDE 前腿板：CiA402 模式的 PDO 造成 SDO 掉包（硬體）

**類別：** 硬體量測。所有送出封包的步驟由操作員在自己的終端機執行（筆電 Ubuntu＋SOULDE USB2CAN；mit_hmi SDK 腳本）；Claude 只分析檔案。只送 SDO 讀取、NMT Enter Pre-operational，以及最後一項桌上馬達的 CiA402 PP 小移動（操作員執行）。

## 條件

- 前腿 USB2CAN 板 `394F354B3035`（筆電 `/dev/serial/by-id/usb-SOULDE_Studio_USB2CAN_394F354B3035-if00`），經 Genesys 集線器。通道 1 只接 node 4（FR，在狗上）；通道 2 有 node 10、11、12（FL）。
- 馬達 4、10、11、12 的 `01-11` 已由操作員改成 5（CIA402_CAN），RAM 與 EEP 皆是（見下）。改動的工具與時間：操作員口述「我改的」，細節 `UNKNOWN`。
- 症狀：HMI 狀態列間歇出現 `node 4: no SDO reply in 1.0s`。硬體（接線、終端電阻）操作員表示不能改。

## 結果

| 步驟 | 證據 | 結果 |
|---|---|---|
| 17:47 掉包率（Operational） | `2026-10-15_soulde_node4_rate_operational.json` | 延遲量測 2000 次掉 28；負載 50/100/200/250 Hz 掉 11/9/9/10（1.3–2.2 %）。逾時後清空讀到 25912 個其他封包。有回覆者 p50 約 1.0–1.4 ms |
| 17:55 只收 5 s（`usb2can_bridge` 不加 `--tx`＋`candump`） | `2026-10-15_front_board_rx_cia402_pdo_1755.candump.log` | `0x184`（ch1）與 `0x18A`、`0x18B`、`0x18C`（ch2）各約 100 Hz；沒有其他 ID |
| 18:01 SDO 讀設定 | `2026-10-15_front_board_pdo_config_sdo_read.json` | 四顆相同：`01-11` RAM/EEP＝5；`09-26`＝0；`09-27`＝4368（0x1110，與手冊列的 0、9–15 對不上，意義 `UNKNOWN`）；`09-28`＝0；`09-29`＝0；`1800h:02`＝`FEh`；`1800h:05`＝10 ms；`1017h`＝0 |
| 操作員送 NMT Enter Pre-operational（node 4 於 ch1；10、11、12 於 ch2） | — | — |
| 18:03 只收 5 s | `2026-10-15_front_board_rx_after_preop_1803.candump.log` | 0 幀 |
| 18:04 掉包率（Pre-operational） | `2026-10-15_soulde_node4_rate_preop.json` | 延遲量測 2000 次掉 0，清空 0；四個負載階段都掉 0（95 % 上限 ≤ 0.6 %）；p99 1.5–2.0 ms |
| 四顆斷電再上電，18:07 只收 5 s（HMI 關閉，筆電未送任何幀） | `2026-10-15_front_board_rx_after_powercycle_1807.candump.log` | `0x184`、`0x18A`–`0x18C` 又出現，各約 80–100 Hz；錄到的範圍內沒有 NMT（`000#`）與 boot-up（`70x#`）幀 |

18:06 另有一次 0 幀的收錄，當時馬達尚未上電，**不是**「上電後停在 Pre-operational」的證據，未保存。

## 結論（以這些條件為限）

1. `01-11`＝5 的 PJI106 上電後自行進入 Operational，TPDO1 以 10 ms 週期送出（沒有主機送 NMT Start）。
2. SOULDE 轉接板在兩幀近乎同時到達時丟其中一幀，跨通道也會（mit_hmi `soulde_serial.py` 2026-10-12 量測）。前腿板上約 400 幀/秒的 TPDO 與 SDO 回覆碰撞，造成約 1.5 % 的 SDO 逾時。
3. NMT Enter Pre-operational 之後 TPDO 停止，掉包降到 0（4291 次）。NMT 狀態不保存，每次上電都要再送。

## 桌上 node 6：Pre-operational 下 CiA402 PP 經 SDO（操作員執行）

另一塊板 `397E35543035`、桌上 node 6（`01-11`＝5、無負載），腳本先對兩通道廣播 NMT Pre-operational（node 0），再以 mit_hmi SDK：`prepare` → 狀態 `switch_on_disabled`、模式 0、位置 54053；因數 `608Fh`＝20000/1、`6091h`＝1/1、`6092h`＝20000/1、`6096h`＝1/1；`6081h`＝620000、`6083h`／`6084h`＝500000；`6075h`＝15000；`607Dh`＝0/0（軟體限位停用）。接著 `set_mode(1)`、`set_profile(1000, 2000, 2000)`、`enable_operation`、`move_to(54253, relative=False)`：set-point 確認，位置 54053 → 54244（191 inc），5 s 內 target reached 位元未設，結束時 SDK 送 Disable Voltage。操作員觀察：轉動「看不出來」（人工觀察）。20000 inc 對應馬達軸或輸出軸一圈 `UNKNOWN`。原始輸出只在操作員終端，未存檔；數值抄自其貼上的輸出。
