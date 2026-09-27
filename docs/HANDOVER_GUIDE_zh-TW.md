# 機器狗 ROS 2 控制軟體交付導引

**文件狀態：交付準備稿，尚非正式驗收文件**  
**盤點日期：2026-09-24**  
**套件版本：0.2.0**（`package.xml`／`setup.py`）

本文件整理目前程式範圍、證據界線、建置方式及正式交付前待完成事項。尚未指定政府機關的契約、資安或驗收格式；本文件不宣稱已符合特定機關規範。

## 交付內容

| 路徑 | 內容 |
|---|---|
| `can_control/` | Raw MIT、SocketCAN、HI14 解碼、ROS 2 nodes 與 GUI 原始碼 |
| `ros2_ws/src/dexmart_msgs/` | ROS 2 messages/services |
| `ros2_ws/src/dexmart_bringup/` | launch、參數和 bringup package |
| `config/` | 馬達設定與 development example |
| `docs/PROJECT_PLAN.md` | 架構、硬體 gate 和 commissioning 前置條件 |
| `docs/progress/` | 日期化實作、硬體結果和未完成事項 |
| `docs/evidence/` | 原始 CAN／參數紀錄和 GUI／硬體截圖；保留原檔，不要改寫 |
| `docs/archive/` | 歷史研究與舊 checklist；不是目前操作程序 |
| `Robot dog tech file/` | 供規格回查的原廠／供應商 PDF；再散布權利待確認 |

`ros2_ws/build/`、`ros2_ws/install/`、`ros2_ws/log/` 和封存的 colcon 建置日誌均不包含在此工作副本中。測試程式已依工作區整理要求移除；2026-09-24 的 144 項離線測試通過結果保留在進度報告，不能在本副本重跑。

## 功能與驗證狀態

| 項目 | 現有紀錄 | 範圍限制 |
|---|---|---|
| ROS 2 motor／HI14 nodes、GUI、mock bringup | 已實作；測試程式已移除 | 本資料夾清理後尚未重新建置或執行測試 |
| 離線單元測試 | 2026-09-24 進度報告記錄先前 144 項通過 | 測試原始輸出未完整附存；本副本已無測試程式可重跑 |
| HI14 Gate A | `can0`、500 kbps、馬達斷開時的獨立 RX-only 測試記錄為通過 | 不代表雙 bus 或最終配置已驗收 |
| Motor ID 6 Raw MIT | 人工 bench 通訊及特定位置的運動曾被觀察 | 不是 ROS 2 driver 驅動的實機驗收，也不是安全速度／行程認證 |
| 12 軸機器人 | 12 顆模組有設備清單回報 | 擴充接頭、ID、joint mapping、方向、zero、limits 及同步運轉仍未完成 commissioning |
| LiDAR／D435f | LiDAR 為 CANopen 的回報、3 台 D435f 的設備回報 | 型號級整合和 ROS 2 驗收尚未開始；LiDAR mapping 未知 |

目前 `config/motors.json` 將 slot 停用且安全限制保留為空值，不能當成已 commission 的機器人設定。`config/motors.development.example.json` 是開發範例，不得當成正式硬體設定直接套用。

## 從來源重新建置與離線驗證

開發紀錄環境為 ROS 2 Lyrical、Python 3.14。收件端需先確認 ROS 2 發行版、Ubuntu／kernel、架構及套件相依性；以下命令是來源建置流程，不代表本次已在收件環境驗證。

在專案根目錄執行：

```bash
source /opt/ros/lyrical/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

目前 bringup 預設為 `backend:=mock`、`motor_tx_policy:=RX_ONLY`。正式交付前仍須重新建立受控測試套件，記錄主機／套件版本、輸出、結果、日期和簽核；不得將 mock 結果描述為硬體通過。

## 正式交付前待補

1. **版本來源**：本資料夾沒有 Git 歷史。建立經核准的 release revision／標籤並記錄來源版本；目前 `SHA256SUMS.txt` 僅對應本次整理快照，最後交付前須按正式交付檔案重新產生。
2. **收件環境建置**：在交付用乾淨副本與目標 ROS 2 主機重新建置，執行 mock bringup；離線測試程式需另行建立後才能重跑。
3. **硬體驗收**：逐顆完成 ID、joint、方向、reference、限制、bus 拓樸和安全程序的核准；ROS 2 實機 motor path 尚未驗收。所有新硬體測試需有該次明確授權及簽核。
4. **法務與文件權利**：`setup.py`／`package.xml` 標示 `Proprietary`；確認政府機關的使用、修改、維護及再散布權。供應商 PDF 的提供權也需確認。
5. **交付聯絡資訊**：目前 maintainer email 使用 `@dexmart.local`，須換成收件方可聯絡的正式窗口；不得以此本機位址作為正式支援資訊。
6. **驗收文件**：依機關／契約補齊需求追溯、資安與相依套件盤點、驗收程序、測試輸出、已知限制、交接／訓練紀錄及雙方簽章。

## 檔案完整性與封裝

根目錄 `SHA256SUMS.txt` 列出本次整理快照的普通檔案雜湊，不含清單本身或已移除的建置產物。從專案根目錄可用下列命令驗證：

```bash
sha256sum -c SHA256SUMS.txt
```

`ros2_ws/src/can_control` 是指向專案根目錄的 symlink。封裝與解壓縮時需保留 symlink；變更交付內容後，必須重新產生 checksum 清單。

本文件只描述目前檔案可支持的範圍。任何尚未有直接證據的硬體項目應保持 `UNKNOWN`、`UNVERIFIED` 或 `NOT_STARTED`，不要從範例設定、歷史命令或文獻推定為已驗收。
