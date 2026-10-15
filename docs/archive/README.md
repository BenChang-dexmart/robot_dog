# 四足專案歷史文件封存區

本目錄只保留被目前工程文件取代的舊研究、bench checklist 和長期 backlog，供追溯日期與決策脈絡。這些內容不是目前狀態、操作程序或硬體授權；引用任何舊讀值時，請回到 `../evidence/` 的原始資料並檢查適用裝置／日期。

清理前的本機 colcon 建置日誌已於 2026-09-25 移除；歷史建置結果仍記錄於 `../progress/2026-09-24_hardware_ros2_progress.md`，不代表此交付副本已重新建置或驗收。

目前狀態只看：

- [`../PROJECT_PLAN.md`](../PROJECT_PLAN.md) — 架構和 gate。
- [`../progress/2026-09-24_hardware_ros2_progress.md`](../progress/2026-09-24_hardware_ros2_progress.md) — 硬體結果、範圍與 unresolved issues。
- [`../evidence/README.md`](../evidence/README.md) — 原始證據索引。

## 封存文件

| 文件 | 封存原因 |
|---|---|
| `BRINGUP_CHECKLIST.md` | 2026-09-23 單顆 bench 歷史檢查表；不是目前可照做的操作程序。 |
| `2026-09-23_mit_gsusb_bringup_research.md` | 初期 MIT/gs_usb research 快照，後續 manual bench evidence 和 ROS 2 offline status 已另行記錄。 |
| `SINGLE_MOTOR_MIT_BRINGUP.md` | 實機 movement 前的 protocol audit，已由後續 implementation 與 hardware progress 取代。 |
| `T016-T021_DESK_FINDINGS.md` | 日期限定的桌面查證快照；後來實機測試更新了其中部分狀態。 |
| `task_list.md` | 詳細但未逐項驗收的歷史 backlog；當前架構以 `../PROJECT_PLAN.md` 為準。 |
| `HANDOFF_2026-09-29_to_2026-10-15.md` | 2026-10-15 整理前的 `../HANDOFF.md` 原文（600 行逐日紀錄）；目前狀態只看 `../HANDOFF.md`。 |

未核准的 `T020_node6_mode_switch_test_draft.md` 已依操作者要求移至系統垃圾桶。它不再是本專案可用的操作文件；mode-switch 寫入程序仍須以原廠核准程序和新 evidence 確認。
