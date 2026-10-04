# DESIGN.md — DEXMART 四足機器人操作介面（PySide6 HMI）

給做畫面的 agent 與人讀：新畫面、新控件、改版前先讀這份。格式參考 [awesome-design-md](https://github.com/voltagent/awesome-design-md) 的概念（一份純文字設計系統文件放在專案根目錄），但內容是**這個專案自己的**：工業 HMI，不是消費性網站。

**這份文件是摘要，不是來源。** 數值以 `can_control/hmi/theme.py` 為準，行為與理由以 `docs/design/` 為準：

| 要查什麼 | 去哪裡 |
|---|---|
| 色彩、字級、間距、圓角、QSS、晶片、圖示（程式） | `can_control/hmi/theme.py` |
| 設計理由、狀態表、互動、座標規則 | `docs/design/2026-10-01_hmi_design_note.md`（第一階段）、`docs/design/2026-10-01_hmi_phase2_note.md`（第二階段、姿勢模式 §18） |
| 操作員決定（姿勢模式方向） | `docs/design/2026-10-02_pose_mode_decisions.md` |
| ISA-101 規則 | `hmi-design-full` skill；Qt 版面 `qt-ui-design` skill |
| 3D 模型與資料邊界 | `can_control/hmi/model.py`、`urdf_model.py`、`robot_view.py` |

文件與程式不一致時，以程式為準，並在這裡修正（或在 `docs/CONTEXT_INDEX.md` 登記衝突）。

---

## 1. 這個介面是做什麼的

- 操作員在**筆電**上用它操作 ROS 2 driver（經 SSH 隧道）：看真實回授與資料新鮮度，拖 3D 模型設定目標，讓馬達限速跟上；出事時釋放或急停。
- **GUI 是 ROS 2 client，永遠不開 CAN socket**；TX policy 只讀 driver 回報的原文，GUI 不設。
- 操作員任務依頻率：看狀態與姿勢 → 選關節 → 拖／輸入目標（預覽）→ 確認後出力 → 出事時 Esc／F12。
- 安全優先於好看：任何會讓馬達出力或放力的畫面，寧可多一步確認，也不要一鍵直達。

## 2. 設計原則

1. **狀態不能只靠顏色。** 紅／橙／黃永遠搭配文字，警示再加圖示（見 §7 晶片）。
2. **沒有資料就不顯示舊值。** 離線、回授中斷時畫成灰色虛線＋計時（「無資料 3.2 秒」），不留上一次的數字。
3. **driver 的話原文顯示。** service 回覆的 `message` 原樣顯示（可選取複製），並標明來源是「driver 原文」還是「GUI」。GUI 不自己改寫、不把拒絕說成成功。
4. **未驗證就寫出來。** 未標定、暫定姿態、MOCK 資料、未驗證的對應，都要在畫面上有黃色（caution）標示；不要讓模擬資料看起來像真機。
5. **預覽與出力分開。** 預設永遠是預覽（不送命令）；換頁、重開、斷線都回到預覽。進入出力要明確動作（按住 1 秒），而且畫面一眼看得出現在是預覽、單顆即時還是姿勢模式。
6. **Esc 與 F12 的意義固定、畫面固定標示。** 見 §9。這兩個鍵是全程式快捷鍵，對話框或輸入框開著也有效。
7. **一個畫面只用少數幾級字。** 說明／內文／標題／數值（姿勢頁的 display 只給「實際／目標」那一對數字）。
8. **每個控件自己指定前景與背景。** 不依賴桌面調色盤（見 §10 檢查）。

## 3. 色彩（`theme.T`，淺色）

角色而非色票：程式裡永遠用 `T["role"]`，不寫十六進位。

| 角色 | 值 | 用途 |
|---|---|---|
| `canvas` | `#F3F5F8` | App 背景 |
| `surface` / `surface_sunken` / `surface_hover` / `surface_tint` | `#FFFFFF` / `#EDF0F4` / `#F6F8FB` / `#F2F5F9` | 卡片與面板／輸入框與軌道／滑過／面板內的安靜區塊（只表層級，不表狀態） |
| `border` / `border_strong` | `#D5DBE3` / `#848FA0` | 裝飾細線／輸入框外框（白底上 ≥ 3:1） |
| `text` / `text_secondary` / `text_tertiary` / `text_disabled` | `#1A2230` / `#475266` / `#5F6B7D` / `#8A94A3` | 白底對比約 16 / 7.9 / 5.4 / — |
| `accent`（`_hover` `_pressed` `_subtle`） | `#1F57B5`（`#1A4C9E` `#163F84` `#E8EFFB`） | **互動與選取**，穩定的藍；不用來表示狀態 |
| `danger`（`_subtle` `_text`） | `#C0262D`（`#FDEDED` `#A11D23`） | 急停鎖住、命令被拒 |
| `warning`（`_subtle` `_text`） | `#B04E00`（`#FFF0E0` `#9A4A00`） | 出力中／即時模式、已到極限 |
| `caution`（`_subtle` `_text`） | `#A67C00`（`#FFF6D1` `#6E5200`） | 未標定、暫定、未驗證 |
| `stale` | `#6B7380` | 無資料（灰＋虛線＋計時） |
| `on_accent` / `on_solid` | `#FFFFFF` | 實心底上的字 |

規則：
- **紅橙黃只留給警示**，絕不當裝飾或品牌色。藍只表互動與選取。
- 3D 場景（`scene_*`、`model_*`）是著色用，不是文字色；目標窗略偏藍以和實際窗區分。
- IMU 軸 `axis_x/y/z`：x 的紅刻意不同於急停紅（`danger`）；曲線同時用線型區分，不只靠顏色。
- 新增顏色先加到 `T` 並標對比值，再用；不要在控件裡寫死十六進位。

## 4. 字型與字級

- 字型堆疊 `theme.FONT_FAMILIES`：Noto Sans CJK TC → Noto Sans TC → Microsoft JhengHei(UI) → PingFang TC → Heiti TC → WenQuanYi Micro Hei。筆電實際字型 `UNKNOWN`。
- 字級（`theme.FS`，小三度 1.2、基準 15 px）：caption 13／body 15／title 18／value 26／display 32（display 只給姿勢頁的實際／目標數字）。
- 數字用 `theme.number_font`（等寬數字 `tnum`），避免跳動。
- 全域 QSS **不要設 `font-size`**，否則會蓋掉每個 `setFont`。
- 角度以度（°）為主、rad 為小字；負號用真正的減號「−」。
- 內文 15 px 是 1280×720 右側面板約 340 px 的取捨（`qt-ui-design` 建議 ≥ 16）；要改只改 `FS["body"]`，由操作員看實機決定。

## 5. 間距、圓角、深度

- 4 px 格：`SP` = xs 4／s 8／m 12／l 16／xl 24／xxl 32。
- 圓角 `RADIUS`：控件 6、卡片 12；晶片是膠囊（高 `CHIP_H` 26，半徑 = 高／2）。
- 卡片：白底、1 px `border`；第一階段版面 A 的陰影由父元件畫成點陣圖再貼上，**不用 `QGraphicsEffect`**（會拖慢 3D 窗重畫）。
- 版面最小尺寸 1280×720 要能用；先確認 1280 寬沒有溢出再加東西。

## 6. 版面

- 固定結構：頂部狀態列（永遠看得到：軟體急停、釋放、急停狀態、模式、連線與資料新鮮度、TX policy 原文）→ 左側導覽（姿勢｜總表｜診斷｜校準｜IMU｜進階｜日誌）→ 內容 → 底部回覆列（driver 最近一次回覆原文）。
- 內容優先序：層級 1（永遠看得到）＝急停／釋放／模式／連線／新鮮度、姿勢與選中關節；層級 2＝選中關節的實際、目標、差距、範圍；層級 3＝IMU 數字、無回授清單、快速視角。
- 姿勢頁：右側面板放選中關節與出力區；3D 只有目標窗（「實際」窗已拿掉，2026-10-02）。
- 說明文字長的，放 `info_tip` 的 (i) 提示，不佔畫面。

## 7. 元件

**按鈕**（`QPushButton[kind=…]`）
- 預設：底 `surface`、字 `text`、框 `border_strong`；焦點 2 px `accent` 框；停用 `surface_sunken`＋`text_disabled`。
- `primary`：底 `accent`、白字。一個畫面最多一個。
- `danger`：底 `danger`、白字、粗體——**只給急停相關動作**（軟體急停、重設急停）。
- `ghost`：透明，滑過 `surface_sunken`。
- 會讓馬達出力的動作用**按住 1 秒**（hold-to-confirm），不是單擊。

**晶片 Chip**（`widgets.Chip`、`theme.CHIP`）：膠囊狀狀態標籤，種類 `neutral`／`accent`／`caution`／`warning`／`danger`／`stale`。顏色一定搭配文字；警示類再加圖示；`stale` 是虛線框。晶片用 `Chip.set()` 更新，內容沒變就不重畫（20 Hz 刷新）。

**橫幅**
- 單顆即時：橙色（`warning`）橫幅「拖移會送命令…Esc 釋放 F12 急停」。
- 姿勢模式：深色橫幅（`text` 底、`on_solid` 字）＋固定按鍵標示＋「結束姿勢模式（放力）」；刻意和橙色即時橫幅不同。
- ROS 且操作員用 `--allow-pose-ros` 開啟時，姿勢列固定加警語：Gate C2 未解除、F12／Disable 可能不會立即放力、以實體急停為準。
- 急停鎖住：頂部紅色晶片＋鎖頭，下方紅色橫幅，且必須註明「軟體急停，不是實體急停」。

**輸入**：`QLineEdit`／`QSpinBox`／`QComboBox` 底 `surface`、框 `border_strong`、焦點 `accent`；目標值雙擊可輸入（度），預設值永遠是目前值；NaN／inf 拒絕並提示「請輸入數字（度）」。

**圖示**：`theme.icon`／`icon_pixmap`，24 px 格的描邊線條圖示（stroke 1.8）；自繪、不讀調色盤。

**自繪元件**（晶片、拉桿、按住鈕、3D 疊圖）直接用 token 畫。

## 8. 狀態詞彙（要顯示的都在這裡）

完整表在設計筆記 §4 與第二階段 §5。新增狀態時，照這個格式補：何時判斷、畫面、顏色種類。

| 狀態 | 顏色種類 | 重點 |
|---|---|---|
| 離線／回授中斷／IMU 無資料 | `stale` | 灰＋虛線＋計時，不顯示舊值 |
| 需重新對齊 | `caution` | 中斷後錨點作廢，只有操作員動作才重新對齊 |
| 急停鎖住 | `danger` | 紅晶片＋橫幅，註明非實體急停 |
| 命令被拒 | `danger` | 回覆列紅色「被拒」＋✕，driver 原文，關節改回只預覽 |
| 預覽 | `accent` | 「預覽：不送命令」＋為何不能即時 |
| 即時／出力中／已到極限 | `warning` | 橙框／橙橫幅；到極限標「⚠ … 已到極限」 |
| 未標定／暫定姿態 PROVISIONAL／對應未驗證／MOCK | `caution` | 不可省略；MOCK 截圖都標 MOCK |
| 無對應／無馬達 | 淡化 | 「無回授：FR_thigh（無馬達）」，目標仍可預覽 |
| 3D 無法使用／ROS 無法啟動 | `danger` 或 `caution` | 顯示例外類型＋錯誤原文，其餘介面照常 |
| 日誌寫入失敗 | `warning` | 頂部橫幅，GUI 繼續運作 |

## 9. 安全相關互動（不可更動，要改須經操作員決定）

- **Esc**：單顆即時＝釋放（停止保持、送 Disable、放力矩，承重的腿會掉）；**姿勢模式＝停住**（凍結在最後送出的命令位置、繼續保持）。兩者在畫面上標清楚，不可混用同一個說法。
- **F12**：軟體急停＋對每顆送 Disable＝放力（會倒）。它**不是**實體急停；在 ROS 且 Gate C2 未解時可能不會立即放力。
- 預設不送命令；進入出力要按住 1 秒；一次只有一個單顆關節出力，姿勢模式與單顆互斥。
- 狀態中斷（`/motor_status` 超過 0.5 s、回授中斷、保持被拒、GUI 超過 1 s 沒重畫）＝全部放力（懸空階段的做法）。
- 姿勢模式只開放 MOCK；ROS 需操作員用 `--ros --allow-pose-ros` 明確開啟，且要 driver 回報出力模式與 `tx_authorized`（見 `docs/HANDOFF.md`；Gate C2「19 秒沒有 FD」是未解除的阻塞項，不得刪除）。
- 座標：`MotorStatus.frame_active` 為真時，位置／限位／目標已是 joint 座標，GUI 不再轉換；沒有標定時只用相對變化量（錨點）並標「原始座標，未標定」。

## 10. 新增或修改畫面的流程

1. 先看 §3–§8 有沒有現成的角色、晶片種類、狀態可用；沒有再新增，且新增要同步改 `theme.py` 與這份文件。
2. 控件一定在 `theme.qss()` 指定前景與背景；自繪的用 token。
3. 用強制深色調色盤檢查（`theme.forced_dark_palette`；`python -m can_control.hmi.prototype --dark --shot <檔>`）確認沒有桌面調色盤洩漏。
4. 在 `QT_QPA_PLATFORM=offscreen` 下截圖，確認 1280×720 不溢出；中文長字串用最長的案例測。
5. 寫或更新 `tests/test_hmi_*.py`（離線）；改完程式交 `reviewer`。
6. 畫面文字的語言：介面用繁體中文，技術詞（TX policy、service 名稱、驗證狀態詞）保留原文。
7. 結果標明是 mock／離線；沒有真機驗證不要寫成已驗證。

## 11. 不要做

- 不要用紅／橙／黃做裝飾，或把藍色拿去表示狀態。
- 不要只靠顏色傳達狀態。
- 不要在沒有資料時顯示上一次的值，也不要用內插把中斷的曲線連起來。
- 不要改寫 driver 的回覆文字，或把「被拒」顯示成成功。
- 不要讓 Esc 在不同模式有未標示的不同意義；不要把急停寫成實體急停。
- 不要加「一鍵」讓馬達出力。
- 不要用 `QGraphicsEffect` 蓋在 3D 窗上；不要在全域 QSS 設 `font-size`。
- 不要為了畫面好看移動或隱藏安全資訊（急停、模式、TX policy、新鮮度）。
- 不要引入消費性網站風格（大圓角、漸層、品牌色）；風格參考 awesome-design-md 時只借「寫法」，不借配色。

## 12. 尚未決定或未驗證

- 筆電實際字型：`UNKNOWN`；內文是否改 16 px：待操作員看實機。
- 實機（真 CAN、真筆電螢幕）上的外觀與操作：全部**未驗證**；目前的截圖與測試都是 mock／離線。
- 單選鈕指示圈沒有 QSS（目前沒用到，用之前要先補，見設計筆記 §3.4）。
- 12 顆同時出力後的姿勢頁版面，等多顆 commissioning 之後再看。
