# 2026-10-16 mit_hmi CiA402 頁：狗上 node 4（FR_hip）單顆移動（操作員執行）

**類別：** 硬體操作（數值抄自 HMI 截圖）＋人工觀察（方向）。所有出力按鈕由操作員在 HMI 上按；Claude 只讀截圖與口述。HMI 沒有記錄檔。

## 條件

- 筆電 Ubuntu＋SOULDE 前腿板 `394F354B3035`（`/dev/ttyACM1`），`mit_hmi` 原始碼（未 commit 的 CiA402 頁版本），`--backend soulde_serial …@1+2 --node 4`。
- node 4 在狗上（FR_hip），`01-11`＝5；韌體 `OMS2MD1V100b 2026070210T11`。腿由操作員撐住（口述指示）。只動 node 4；10、11、12 未 Enable。
- vmax 1000 inc/s、加減速 2000 inc/s²；Enable 時記錄中心 100095 inc。

## 結果

| 時間 | 截圖 | 動作 | 結果 |
|---|---|---|---|
| 07:33 | `2026-10-16_hmi_cia402_dog_node4_0733.png` | N＝500，目標 500（誤填絕對值） | 被 HMI 安全窗口擋下：「目標 500 inc 超出安全窗口（中心 100095 ± 500 inc），未送出」。位置 100094 |
| 07:36 | `…_0736.png` | 目標 100595（＋500） | 位置 100595，target reached＝是，statusword `0737h`，`operation_enabled`。操作員：「看不出來」 |
| 07:40 | `…_0740.png` | N＝5000，目標 105095（＋5000） | 位置 105095，target reached＝是，`0737h`，最後 EMCY 無。操作員：「順時鐘」（觀看方向 `UNKNOWN`） |

連線全程狀態列「連線正常」。

## 結論（以這些條件為限）

- 狗上 node 4 經 SOULDE 以 CiA402 PP（SDO，NMT Pre-operational）可做小角度絕對移動，到位誤差 0 inc、target reached 會設。
- 依 2026-10-16 桌上 node 6 的目測換算（45000 inc ≈ 90°），+5000 inc ≈ 10°；node 4 本身未獨立量角度。

## 未驗證

- 觀看方向；腿的實際擺向（前／後、內／外）。
- 帶負載時 Disable Voltage 後的落下行為（未記錄）。
- 大角度、反向、速度上限以上的行為；10、11、12。
