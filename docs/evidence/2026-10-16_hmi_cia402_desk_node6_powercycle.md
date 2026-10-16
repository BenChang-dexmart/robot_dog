# 2026-10-16 mit_hmi CiA402：桌上 node 6 斷電重開（操作員執行，人工觀察）

條件同 `2026-10-16_hmi_cia402_desk_node6.md`。操作員按 Disable Voltage，HMI 保持連線（`@1+2`），node 6 斷電約 5 s 再上電，等約 10 s 後按 Prepare。

結果（操作員口述「正常」）：狀態列沒有出現 `no SDO reply`，Prepare 後狀態 `switch_on_disabled`。

限制：HMI 沒有記錄檔、沒有匯流排紀錄，所以「上電後 TPDO 出現並被自動 NMT Pre-operational 壓下」沒有直接證據，`UNVERIFIED`；只能說重開後讀取恢復、沒有錯誤提示。
