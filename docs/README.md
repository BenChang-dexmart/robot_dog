# Can_control 文件導覽

此目錄分為目前有效的工程摘要、離線實作記錄、原始硬體證據和歷史研究。硬體事實以證據範圍為限；mock/build/test 不代表實機通過。

## 目前有效的文件

1. [`HANDOVER_GUIDE_zh-TW.md`](HANDOVER_GUIDE_zh-TW.md) — 交付準備狀態、功能／驗證範圍與正式交付待辦。
2. [`../README.md`](../README.md) — 專案用途、ROS 2 架構、介面和安全邊界。
3. [`PROJECT_PLAN.md`](PROJECT_PLAN.md) — 當前架構、ROS contract、hardware gates、commissioning 前置條件。
4. [`progress/2026-09-24_hardware_ros2_progress.md`](progress/2026-09-24_hardware_ros2_progress.md) — 日期化硬體實測、ROS 2 離線驗證、已知問題和未完成項目。
5. [`M2_CAN_BACKEND.md`](M2_CAN_BACKEND.md) — M2 SocketCAN backend 的離線實作及 fake transport 證據；不代表 M2 已在實機驗收。
6. [`evidence/README.md`](evidence/README.md) — 原始 capture、參數匯出和 GUI 截圖的狀態索引。

## 狀態解讀

- **Hardware verified**：只表示該條件、裝置和介面下的明確 bench 結果；不外推為 12 軸、ROS 2 runtime 或最終部署驗收。
- **Offline implemented**：mock、單元測試或 workspace build 結果，不代表真實 CAN 硬體。
- **Operator reported / observed**：使用者回報或可見現象；沒有相應 raw capture 時不稱為量測報告。
- **Unknown / unresolved**：維持未知，不從 slot、舊圖面或控制反應推定。

## 歷史文件

已被上述目前文件取代的 bench 筆記和長期任務清單會整理到 [`archive/`](archive/README.md)，只供追溯，不能當作操作程序或當前狀態。未核准的 T020 mode-switch 草案已依要求移至系統垃圾桶；不得照舊草案直接進行硬體操作。

## 硬體安全

現有 manual CAN 命令只作歷史證據，不是可重跑測試。任何真實 CAN TX、馬達 enable/movement、Set Zero 或 drive parameter write 都必須有新的明確硬體授權。軟體 E-stop 不等於實體急停。
