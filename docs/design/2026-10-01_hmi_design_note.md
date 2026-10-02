# 姿勢控制頁（3D）設計筆記 — 第一階段

**日期：** 2026-10-01　|　**性質：** 設計稿＋可執行原型。原型只用 mock 資料，沒有連 ROS、沒有連 driver、沒有送任何 CAN；所有截圖與量測都是 **mock／離線**，不是硬體證據。
**輸入（權威）：** `docs/design/ui_inputs.md`（需求、限制、URDF 事實）；本筆記不修改它，發現的不一致寫在 §10。
**原型：** `can_control/hmi/`（見 §11）　**截圖：** `docs/design/screens/`　**測試：** `tests/test_hmi_urdf.py`

---

## 0. 摘要

- **版面：** 照操作員定的結構（左側窄導覽列、3D 區左右兩窗「實際／目標」、右側選中關節面板、頂部狀態列、底部命令回覆列）做了兩種淺色版面 **A（卡片式）**、**B（一體式）**，截圖在 1280×720、1366×768、1920×1080，另有強制深色調色盤檢查、狀態總表、彈出元件表、關節掃動表（§2、§3.6、§4、§9）。
- **推薦 B**：在 1280 與 1366 寬度，3D 區佔內容寬 70–71%（A 只有 65%），符合已定的「約 70%」。代價：留白與卡片陰影較少，比較像工具軟體、比較不像儀表板。若更看重「大留白、柔和陰影」，選 A（1920 以上 A 也有 74%）。由操作員挑。
- **3D 技術（已量測後決定）：** VTK 離屏渲染（預設 EGL，不需要 X）→ 讀回像素 → 由一般 `QWidget` 畫成圖片；滑鼠、點選、拖轉都自己處理。理由與數字在 §5。
- **初步驗收流程（只設計，未實作）**：在目標窗拖 FR 腿 → slot 6 `FR_calf` 跟著轉；用「原始座標＋拖曳變化量」，**方向（`direction`）沒有套用**，所以模型和真實腿**可能轉相反方向**（§8、問題 Q1）。
- **發現：** URDF 零位不是「腿拉直」，是膝蓋約彎 90°（§9、§10-1）；slot 11／12 的 `joint_name` 是 `Joint 11`／`Joint 12`，所以 `FL_thigh`、`FL_calf` 沒有 slot（§10-2）；E-stop 鎖住時 `/motor/set_command` 回的原文是 `mock E-stop is latched`（在允許動作的 TX policy 下真 CAN 也是這句，§10-5）。

---

## 1. 目的、操作員任務、內容優先序

**目的：** 讓操作員用拖移 3D 模型的方式，讓真實機器狗做出一樣的「姿勢」（`ui_inputs.md` §1 第三、四輪），同時清楚看到真實回授、資料新鮮度、driver 的接受或拒絕。

**操作員任務（依頻率）：**
1. 看實際姿勢與狀態（連線、TX policy、急停、IMU、哪些關節沒有資料）。
2. 選一個關節（點模型，或用右側清單）。
3. 在目標窗拖轉關節或用拉桿／輸入數字設定目標（預覽）。
4. 確認後切到即時模式，讓馬達以限速跟上（第二階段）。
5. 出事時：Esc 釋放、F12 軟體急停（＋手邊的實體急停）。

**內容優先序：**
| 層級 | 內容 | 位置 |
|---|---|---|
| 1（永遠看得到） | 軟體急停按鈕（標「非實體急停」）、釋放、急停狀態、模式（預覽／即時）、連線與資料新鮮度、driver 回報的 TX policy 原文 | 頂部狀態列 |
| 1 | 實際姿勢與目標姿勢、選中關節、沒有資料的關節 | 3D 兩窗 |
| 2 | 選中關節的實際值、目標值、差距、預覽範圍與可送範圍、硬度 | 右側面板 |
| 2 | driver 最近一次回覆（原文） | 底部回覆列 |
| 3 | IMU 數字、無回授清單、快速視角、目標姿勢預設 | 3D 窗角落、工具列 |

---

## 2. 版面

### 2.1 固定結構（兩種版面相同）

```
┌──┬───────────────────────────────────────────────────────────────┐
│導│ 頂部狀態列：標題｜連線｜TX policy｜急停｜模式｜IMU｜…｜釋放 Esc｜軟體急停 F12 非實體 │
│覽├───────────────────────────────────────────────┬───────────────┤
│列│ 工具列：快速視角×4｜連動｜…｜目標姿勢｜預覽/即時｜… │ 選中關節面板   │
│  ├───────────────────────┬───────────────────────┤ （清單＝標題、 │
│姿│ 實際（只能看）          │ 目標（可拖轉，淡藍底）   │  實際/目標、   │
│勢│ 未標定／PROVISIONAL     │ 預覽：不送命令           │  拉桿、硬度）  │
│探│ 無回授清單   IMU 角落   │                          │               │
│測├───────────────────────┴───────────────────────┴───────────────┤
│… │ 命令回覆：[已接受/被拒] 時間 service joint driver 原文 …… MOCK │
└──┴───────────────────────────────────────────────────────────────┘
```

- 左側導覽列：姿勢（主頁）、探測、輪詢、診斷、對應、日誌；下方語言（繁中／English，未實作）。次要分頁第一階段沒有做，只有提示文字。
- 3D 兩窗等寬；目標窗背景帶極淡的藍（`scene_target_*`），一眼分得出「計畫」與「現實」。
- 右側面板只放**選中關節**（`ui_inputs.md` §1 第四輪）；關節清單本身就是面板標題（18 px），節省高度。
- 模式（預覽／即時）與「目標姿勢」預設放在 3D 工具列右側（它們作用在目標窗）；**釋放**和**軟體急停**是全域安全動作，放在頂部狀態列右側，任何時候都看得到。

### 2.2 A 與 B 的差異

| | A 卡片式 | B 一體式 |
|---|---|---|
| 3D 兩窗 | 各自是白色圓角卡（半徑 12）＋柔和陰影，間距 16 px | 一片無間距畫面，中間 1 px 分隔線 |
| 右側面板 | 圓角卡＋陰影，寬 320–400 | 貼右邊，左側細線，寬 320–380，無陰影 |
| 導覽列／頂部列 | 76 px／52 px | 64 px／48 px |
| 工具列 | 在畫布上，卡片之上 | 白色條，與 3D 畫面相連 |
| 給人的感覺 | 儀表板、留白多、柔和 | 工具軟體、畫面大、俐落 |

### 2.3 各解析度實測（offscreen，DPR 1；數字是單一 3D 窗的寬×高與 3D 佔內容寬比例）

| 視窗 | A：3D 窗 | A：面板 | A：3D 佔比 | B：3D 窗 | B：面板 | B：3D 佔比 |
|---|---|---|---|---|---|---|
| 1280×720（最小） | 392×547 | 347 | 65% | 425×578 | 365 | 70% |
| 1366×768 | 422×595 | 373 | 65% | 460×626 | 380 | 71% |
| 1920×1080 | 686×907 | 400 | 74% | 737×938 | 380 | 79% |
| 2560×1440 | 1006×1267 | 400 | 81% | 1057×1298 | 380 | 85% |

- 視窗最小 1280×720（`setMinimumSize`）。字級不隨視窗放大；筆電若是 HiDPI，由 Qt 的 DPR 放大（筆電 DPR `UNKNOWN`）。
- 1280×720 時右側面板內容剛好放得下（A 的面板曾經需要捲動，第 3 輪改成「清單＝標題」後消失）；面板仍包在捲動區，字放大或翻譯變長時可捲動，不會截斷。
- **大螢幕（≥1920，設計、未實作）：** 面板下半部空白，建議放「全部關節」簡表（12 列：關節、實際、目標、資料年齡、最後回覆），不用切頁就能總覽。待操作員同意。

---

## 3. 淺色視覺系統

實作：`can_control/hmi/theme.py`（色彩 token `T`、字級 `FS`、間距 `SP`、圓角 `RADIUS`、整份 QSS、圖示）。

### 3.1 色彩角色（WCAG 對比以白底計算）

| 角色 | Token | 值 | 用途 | 對比 |
|---|---|---|---|---|
| 畫布 | `canvas` | `#F3F5F8` | 視窗底色 | — |
| 表面 | `surface` | `#FFFFFF` | 卡片、列、面板、輸入框 | — |
| 凹面 | `surface_sunken` | `#EDF0F4` | 軌道、未選分段、停用 | — |
| 分隔線 | `border` | `#D5DBE3` | 裝飾細線 | 1.4:1（裝飾） |
| 控件外框 | `border_strong` | `#848FA0` | 按鈕與輸入框外框 | 3.3:1（≥3:1） |
| 主要文字 | `text` | `#1A2230` | 內文、數值 | 16:1 |
| 次要文字 | `text_secondary` | `#475266` | 說明 | 7.9:1 |
| 第三層文字 | `text_tertiary` | `#5F6B7D` | 標籤、單位 | 5.4:1（凹面上 4.7:1） |
| 停用文字 | `text_disabled` | `#8A94A3` | 停用控件 | 3.1:1（停用不受限） |
| **強調（穩重藍）** | `accent` | `#1F57B5` | 可互動、選取、主要按鈕 | 6.8:1（白字在藍上同） |
| 強調淡底 | `accent_subtle` | `#E8EFFB` | 選取底、預覽標籤 | 藍字 5.9:1 |
| **紅（只給警示）** | `danger`／`danger_text`／`danger_subtle` | `#C0262D`／`#A11D23`／`#FDEDED` | 急停鎖住、命令被拒、急停按鈕 | 5.9:1／6.8:1 |
| **橙（只給警示）** | `warning`／`warning_text`／`warning_subtle` | `#B04E00`／`#9A4A00`／`#FFF0E0` | 即時模式、已到極限 | 白字 5.3:1／5.6:1 |
| **黃（只給警示）** | `caution`／`caution_text`／`caution_subtle` | `#A67C00`／`#6E5200`／`#FFF6D1` | 未標定、PROVISIONAL、未驗證 | 圖示 3.8:1／字 6.7:1 |
| 無資料 | `stale` | `#6B7380` | 灰＋虛線＋計時 | 4.8:1 |

規則：
- 紅、橙、黃**只用在警示**；一般「正常」狀態用中性灰或藍，不用綠色（正常＝安靜）。
- **顏色從不單獨表意**：每個警示晶片都有圖示＋文字；無資料用虛線（形狀）＋「無資料 3.2 秒」（文字）；已到極限用橙色＋⚠＋「已到極限」。
- 藍色只給可互動與選取；裝飾不用藍。

### 3.2 字型與字級

- 字型堆疊：`Noto Sans CJK TC` → `Noto Sans TC` → `Microsoft JhengHei UI` → `Microsoft JhengHei` → `PingFang TC` → `Heiti TC` → `WenQuanYi Micro Hei`（`theme.FONT_FAMILIES`；筆電字型 `UNKNOWN`，這份清單涵蓋 Linux／Windows／macOS 常見繁中字型）。數值要等寬，數字跳動時才不會左右晃：Noto Sans CJK TC 的數字本來就等寬（量過 `1111`／`0000`／`8888` 同寬）；程式另外開 OpenType `tnum`，給筆電上可能換成的其他字型用（其他字型是否支援 `UNKNOWN`）。
- 字級（minor third 1.2，基準 15 px）：說明 13／內文 15／標題 18／數值 26 px；每個畫面最多這四級。
- **與 `qt-ui-design` 的差異：** 該 skill 建議內文 ≥16 px。這裡用 15 px，因為 1280×720 時右側面板只有約 340 px 寬；繁中 15 px 在約 60 cm 仍清楚。改成 16 px 只要改 `FS["body"]` 一個值（待操作員看實機決定，問題 Q9）。
- 角度一律用度（°）為主、rad 小字；負號用真正的減號「−」。

### 3.3 間距、圓角、陰影

- 間距以 4 px 為格：4／8／12／16／24／32（`SP`）。
- 圓角：控件 6、晶片 13（膠囊）、卡片 12。
- 陰影（只有 A）：由**父元件**（`prototype.Canvas`）畫在卡片後面，每種卡片尺寸畫一次存成點陣圖再貼上；**不用 `QGraphicsEffect`**（會讓 3D 窗每次重畫都經過一層離屏 pixmap）。3D 窗設 `WA_OpaquePaintEvent`，重畫 3D 時不必重畫後面的陰影。

### 3.4 每種控件都自己指定前景與背景

以下全部寫在 `theme.qss()`，不依賴桌面調色盤：

| 控件 | 一般 | 滑過／按下 | 焦點 | 停用 |
|---|---|---|---|---|
| `QWidget`／`QLabel` | 字 `text`、底透明 | — | — | 字 `text_disabled` |
| 主視窗、`QDialog`、`QMessageBox` | 底 `canvas`／`surface` | — | — | — |
| `QPushButton`、`QToolButton` | 底 `surface`、字 `text`、框 `border_strong` | `surface_hover`／`surface_sunken` | 2 px `accent` 框 | 底 `surface_sunken`、字 `text_disabled` |
| 主要按鈕 `kind=primary` | 底 `accent`、白字 | `accent_hover`／`accent_pressed` | 同上 | 同上 |
| 急停按鈕 `kind=danger` | 底 `danger`、白字、粗體 | `danger_text` | 同上 | — |
| 分段控件 `seg=true` | 底 `surface_sunken`、字 `text_secondary` | — | — | 字 `text_disabled` |
| 分段（選中） | 底 `surface`、字與框 `accent`、粗體 | — | — | — |
| 導覽按鈕 `nav=true` | 底透明、字 `text_secondary` | 底 `surface_sunken` | — | — |
| 導覽（選中） | 底 `accent_subtle`、字 `accent` | — | — | — |
| `QLineEdit`／`QSpinBox`／`QComboBox` | 底 `surface`、字 `text`、框 `border_strong`、選取 `accent`／白 | — | 2 px `accent` 框 | 底 `surface_sunken`、字 `text_disabled` |
| 下拉箭頭、數字框上下箭頭 | 自己畫的圖（`hmiimg:chevron.png`、`chevron_up.png`）；數字框按鈕底 `surface_sunken` | — | — | 數字框箭頭隱藏 |
| 下拉清單（彈出） | 底 `surface`、字 `text`、框 `border`；選中列 `accent`／白字 | — | — | 字 `text_disabled` |
| `QCheckBox` 指示框 | 底 `surface`、框 `border_strong`；勾選 `accent`＋白勾圖 | — | — | 框底 `surface_sunken`；勾選時 `text_disabled` 底；字 `text_disabled` |
| `QRadioButton` | 文字色有設；**指示圈沒有設**（目前畫面沒用到單選鈕，要用之前先補） | — | — | 字 `text_disabled` |
| `QMenu` | 底 `surface`、字 `text`、框 `border`；選中 `accent_subtle` | — | — | 字 `text_disabled` |
| `QToolTip` | 底 `text`（深）、字 `surface`（白）、13 px | — | — | — |
| 捲軸 | 軌 `canvas`、把手 `border_strong`、無箭頭 | — | — | — |
| `QProgressBar` | 軌 `surface_sunken`、進度 `accent` | — | — | — |
| 自繪元件（晶片、拉桿、按住鈕、3D 疊圖） | 直接用 token 畫，不讀調色盤 | — | 拉桿焦點：`accent` 環 | — |

注意（踩過的坑）：
- 全域 QSS 不設 `font-size`，否則每個 `setFont` 都被蓋掉（第 1 輪數值字變小就是這個原因）。
- `QComboBox` 預設的清單視圖會沿用欄位字型；關節清單改用一般 `QListView`，彈出清單才是內文字級。

### 3.5 3D 場景

- 背景：上 `#F7F9FB` → 下 `#E3E8EE` 的淡漸層（目標窗偏藍 `#F5F8FD` → `#DEE6F2`）；地面細格線、腳下柔和陰影貼圖。
- 材質：機身 `#98A3B0`、腿 `#D2D8DF`、腳掌 `#4E5866`；**不用 URDF 的材質色**（hip 是紅色，紅色保留給警示）。
- 選中關節（其子連桿與固定的腳掌）：`#2F6FDB`；已到極限：橙 `#E07B1A`；無資料／無對應：灰 `#A9B0BA`、透明度 0.28（淡化成幽靈），**選中色不會套在無資料的關節上**；離線時整隻淡化。

### 3.6 強制深色調色盤檢查

做法：同一畫面渲染兩次，一次用淺色調色盤、一次用模擬深色桌面的調色盤（`theme.forced_dark_palette()`，`--dark`），逐像素比對。**通過條件：差異範圍是空的。**

| 項目 | 結果（mock／離線） |
|---|---|
| A 1366×768 主視窗 | 差異 `None`（逐像素相同） |
| B 1366×768 主視窗 | 差異 `None` |
| 下拉清單、選單、提示、進入即時對話框，以及「其他控件」樣本：數字框（一般／停用）、文字框、一般／主要／停用按鈕、核取方塊（勾／未勾／停用）、停用下拉、雙擊後的輸入框、強制顯示的捲軸（`popups_dark.png`；主視窗截圖抓不到這些） | 差異 `None` |

第一次檢查時「其他控件」雖然深淺相同，但發現兩個與調色盤無關的缺陷：數字框上下箭頭沒畫出來、停用的已勾選核取方塊仍是藍色；已補上圖與停用樣式後重畫。兩張 `*_dark.png` 與對應的淺色截圖逐像素相同（這正是通過條件），所以檔案內容一樣。

---

## 4. 狀態

資料來源是 `/motor_status`（`MotorStatusArray`）、`/imu/*` 與服務回覆；第一階段由 `mock_source.py` 模擬，截圖都標 MOCK。總表：`screens/A_states.png`。

| 狀態 | 何時（設計上的判斷） | 畫面 | 原型 |
|---|---|---|---|
| **離線** | GUI 自己計時：超過 0.5 s（待確認）沒收到 `/motor_status` | 頂部「離線・無 /motor_status 3.2 秒」、「TX 未知」、「急停狀態未知」（灰、虛線；沒有資料就不顯示上一次的值）；實際窗整窗虛線框、模型淡化、中央「實際姿勢未知」；面板實際值「—」 | 有（`--state offline`） |
| **回授中斷（單一關節）** | `feedback_stale`、`online=false` 或 `feedback_age_sec` > 0.35 s；**同時**用 GUI 端計時，因為 topic 斷掉時 driver 的年齡值會停住 | 實際窗該關節淡化＋虛線框；左下「RR_calf 無資料 3.2 秒」；面板實際值變灰並顯示計時；不得顯示成有效值；該關節的錨點作廢（§7） | 有（`--state stale`：MOCK，socketcan、FD_ONLY 安全輪詢中，ID 3 不再回覆） |
| **需重新對齊** | 中斷後回授又恢復，但錨點已作廢（§7） | 實際窗該關節淡化；左下黃色「需重新對齊：RR_calf（按「目標＝實際」）」；面板實際值「—」＋同樣提示 | 有程式，截圖沒有這個狀態 |
| **急停鎖住** | `estop_latched=true` | 頂部紅色晶片＋鎖頭；狀態列下方紅色橫幅「軟體急停已鎖住（不是實體急停）…」＋「重設急停…」（重設要另一個確認，設計中）；回覆列是 `/motor/e_stop` 的回覆原文（依 backend／policy 不同，`mock_source.estop_reply`） | 有（`--state estop`：MOCK，backend mock） |
| **命令被拒** | 服務回 `success=false` | 回覆列紅色「被拒」＋✕、時間、service、joint、**driver 原文**（可選取複製）；目標窗該關節標籤變紅「被拒」；該關節之後只做預覽，即時模式本身不關 | 有（`--state rejected`：MOCK，即時模式中第一次拖 FR_thigh → `/motor/enable` → `FR_thigh is UNASSIGNED / NOT PRESENT`；這句與 backend、TX policy 無關） |
| **預覽** | 預設；換頁、重開、斷線都回到預覽 | 工具列「預覽」選中；目標窗藍色「預覽：不送命令」＋為何不能即時；回覆列「尚無命令回覆（預覽不送命令）」 | 有 |
| **即時** | 只有操作員確認後（§8） | 狀態列下橙色橫幅「即時模式：拖移會送命令…Esc 釋放 F12 急停」＋「回到預覽」；目標窗橙色外框與「即時：拖移會送命令」；頂部模式晶片變橙 | 只有畫面（`--state live`：MOCK，socketcan、TX `FD_ONLY`，driver 回 `motor Enable is blocked by FD_ONLY TX policy`），不送命令 |
| **原始座標，未標定** | 該 slot 沒有 `direction`／`zero_offset`（目前全部） | 實際窗黃色晶片；面板黃色晶片；面板顯示原始 p | 有 |
| **暫定姿態 PROVISIONAL／對應未驗證** | 實際姿勢來自原始回授 | 實際窗黃色「暫定姿態 PROVISIONAL」 | 有 |
| **無對應／無馬達** | slot 沒有 `motor_id`（FR_thigh），或 URDF 關節沒有 slot（FL_thigh、FL_calf） | 實際窗淡化；左下「無回授：FR_thigh（無馬達）」「無回授：FL_thigh、FL_calf（無 slot）」；目標窗照常可拖（預覽） | 有 |
| **IMU 無資料** | `/imu/*` 超過 0.5 s（待確認）沒更新 | 頂部「IMU 無資料 4.7 秒」（灰虛線）；實際窗機身回正，右下角「IMU 無資料 4.7 秒・機身回正」 | 有（`--state imu_none`） |
| **已到極限** | 目標碰到預覽範圍（URDF 限位）邊界 | 目標窗該連桿橙色、標籤「⚠ … 已到極限」；拉桿點變橙 | 有 |
| **載入中** | 3D 模型還沒好 | 3D 窗淡灰底「載入 3D 模型中…」（實測約 1–2 s） | 有（`--state loading`） |

**注意：** MotorStatus 沒有 `direction`、`zero_offset`、`mapping_confirmed` 欄位；GUI 經 ROS 拿不到「是否已標定」。在 driver 提供之前，GUI 一律當成**未標定**（安全預設，問題 Q7）。

---

## 5. 3D 呈現技術（量測後決定）

**決定：方式 (b)：VTK 離屏渲染 → 讀回像素 → `QImage` 由一般 `QWidget` 畫出**（`can_control/hmi/robot_view.py`）。

| | (a) `QVTKRenderWindowInteractor` | (b) 離屏 VTK → QImage（採用） |
|---|---|---|
| 視窗 | 原生子視窗，自己的 GL context；此 Wayland 桌面要 `QT_QPA_PLATFORM=xcb` | 一般 QWidget；Qt 完全不碰 GL |
| 截圖／自動檢查 | `grab()`／offscreen 抓不到原生 GL 內容（主 session 的事實，本次未重驗） | `QT_QPA_PLATFORM=offscreen` 與 `grab()` 都可用（本筆記所有截圖都是這樣產生） |
| GL | GLX | **EGL（預設，不需要 X）**；`DEXMART_HMI_GL=glx` 改用 GLX（需要 DISPLAY） |
| 成本 | 不必讀回 | 每幀每窗多一次讀回（下表） |
| 本次是否量測 | **沒開真實視窗**（避免在操作員桌面開窗）；只量「同一 context 只渲染、不讀回」當代理值 | 有 |

其他做法：只在姿勢或視角改變時才渲染，滑鼠移動以 16 ms 計時器合併；兩窗共用同一個 `vtkCamera` 物件就是「視角連動」，解除時各自複製一份。
EGL→GLX 不能在同一個行程切換（試過，X `BadAccess` 直接結束），所以每個行程啟動時選一次。

### 5.1 量測（mock／離線，本機，`QT_QPA_PLATFORM=offscreen`，DPR 1，EGL，MSAA 4）

條件：這台台架機（4 核、Intel HD 620、Mesa、VTK 9.5.2、PySide6 6.10.2、Python 3.14.4），`python -m can_control.hmi.prototype --measure`。**測量時機器上有其他程式（Chrome、VS Code、另一個 Claude）**，負載平均值記在每一輪；數字會隨負載浮動。

**減面（`build_assets`）：** 原始 17 個 STL 共 530,757 個三角形 → 65,003 個（`vtkQuadricDecimation`，保體積）；網格副本 3.25 MB；全部 8.9 s（進程 11.9 s、最大 RSS 355 MB）。各檔外框誤差 ≤0.23 mm。原始網格本身就有開放邊（base 325 條）與非流形邊（CAD 匯出），減面後變少，不是減面造成的洞（`assets/cra373/PROVENANCE.md`）。機身頂面的小點是螺絲頭（原始網格也有），看過原始對照圖。

**載入（行程內，從模組開頭計時；不含直譯器啟動；作業系統檔案快取沒辦法清，所以「冷」＝新行程、快取未清）：**

| 輪次（負載） | import | QApplication | 讀網格＋法向量 | 視窗＋兩窗第一幀 | 合計到第一幀 |
|---|---|---|---|---|---|
| 1（15:33，負載 0.9–1.5） | 1.05 s | 0.07 s | 0.31 s | 1.07 s | **2.5 s** |
| 2（15:47，負載 6.4–6.7） | 1.6–1.8 s | 0.12 s | 0.41–0.52 s | 1.5–2.1 s | 3.8–4.3 s |
| 3（16:08，負載 7.2–9.2） | 1.9 s | 0.14–0.15 s | 0.47–0.61 s | 2.0–2.1 s | 4.7 s |

**熱載入（同一行程內再開一個主視窗到兩窗第一幀；Qt、VTK、網格都已載入；第 3 輪，負載 7.2–9.2）：** A 1366 1.17 s、A 1920 1.39 s、B 1366 1.04 s、B 1920 1.38 s。主要是兩個 EGL context、上傳網格到 GPU、第一次編譯 shader 與 Qt 版面配置（推論，未逐項量）。

**每幀（每一個 3D 窗；繞視角 120 幀；中位數／p95，ms）：**

| 輪次 | 視窗 | 3D 窗尺寸 | 渲染 | 讀回 | 渲染＋讀回 | 兩窗畫圖＋疊圖 | 只渲染（(a) 代理） |
|---|---|---|---|---|---|---|---|
| 1 | A 1366×768 | 422×595 | 9.4／10.5 | 6.5／8.1 | 16.0／18.5 | 9.5／14.2 | 9.5／11.6 |
| 1 | B 1366×768 | 460×626 | 10.1／12.2 | 4.5／5.8 | 14.6／17.5 | 9.6／14.6 | 10.1／12.4 |
| 1 | A 1920×1080 | 686×907 | 12.0／16.0 | 7.3／8.9 | 19.5／24.5 | 11.1／17.4 | 12.3／16.5 |
| 1 | B 1920×1080 | 737×938 | 12.0／16.5 | 7.8／10.9 | 20.0／28.4 | 10.2／15.4 | 12.3／17.3 |
| 2 | A 1366×768 | 422×595 | 11.7／17.8 | 8.1／13.9 | 19.7／30.9 | 5.9／11.8 | 15.7／26.8 |
| 2 | B 1366×768 | 460×626 | 12.3／15.6 | 5.2／8.2 | 17.4／21.6 | 4.9／9.4 | 12.5／20.9 |
| 2 | A 1920×1080 | 686×907 | 18.1／30.7 | 9.6／22.4 | 27.6／50.5 | 7.8／20.1 | 18.6／28.5 |
| 2 | B 1920×1080 | 737×938 | 19.7／27.6 | 11.8／23.1 | 32.2／47.8 | 6.8／13.3 | 17.3／27.7 |

**拖轉一步（目標窗：角度計算＋FK＋渲染＋讀回＋重畫；中位數／p95，ms）：**

| 輪次 | A 1366 | B 1366 | A 1920 | B 1920 |
|---|---|---|---|---|
| 1 | 42.1／49.1 | 30.1／35.5 | 53.1／62.7 | 37.6／44.3 |
| 2（已做重畫最佳化，但負載高） | 44.3／74.2 | 33.8／73.5 | 50.7／88.9 | 63.8／122.8 |
| 3（負載 7.2–9.2） | 54.2／74.6 | 44.1／68.6 | 72.1／104.9 | 62.0／87.9 |

第 3 輪目標窗每幀（渲染＋讀回，中位數／p95）：A 1366 27.2／43.7、B 1366 22.0／29.2、A 1920 32.8／44.6、B 1920 33.8／51.0 ms。

點選（`vtkCellPicker`，點在 FR_calf 網格上）：3–14 ms。

**主 session 的獨立重測（2026-10-01 約 16:20，負載 8.6–10，Chrome 約 115% CPU、VS Code 忙；B，EGL；修正前的程式）：** 冷載入到第一幀 6.5 s（import 3.2 s、QApplication 0.18 s、網格 0.72 s、視窗＋第一幀 2.4 s）；熱載入 1.9 s；1366：每窗渲染＋讀回中位數 29.9 ms／p95 約 60 ms（渲染約 20、讀回約 9.5），兩窗畫圖 12.6 ms，拖轉一步中位數 48.6 ms／p95 89.9 ms；1920：每窗 46–54 ms，拖轉一步 82.5／123 ms；最大 RSS 321 MB。

**第 4 輪（修正 6 之後，16:35，負載 7.3–10.2，Chrome 142% CPU；B）：** 冷 8.6 s（import 3.0 s、QApplication 0.16 s、網格 0.88 s、視窗＋第一幀 4.5 s）；熱 1.45 s（1366）、1.29 s（1920）；1366：每窗 27.3–27.8／50.8–60.3 ms，兩窗畫圖 10.7 ms，拖轉一步 51.9／95.9 ms；1920：每窗 33.4–40.6 ms，拖轉一步 47.4／63.1 ms；最大 RSS 323 MB。`--measure` 的迴圈是直接呼叫渲染，看不到修正 6 的效果；另用合成滑鼠事件數渲染次數（20 次移動，每次之間讓計時器跑）：拖轉 23 → 20 次、連動繞視角 22＋20 → 18＋17 次（修正前用替身模擬，mock／離線）。

**結論：** `ui_inputs.md` 期望拖移約 30 fps（每步 ≤33 ms）。**這台機器在負載下達不到**（拖轉一步中位數 44–83 ms），低負載時也只是勉強（30–42 ms）。第二階段的選項（只是建議，現在不做）：拖移中關掉 MSAA 或降低渲染解析度，放開滑鼠再補一張全品質；若筆電允許，改用方式 (a) 原生視窗省掉讀回；筆電上實測後再決定。

**解讀：**
- 讀回約佔每窗成本的 30–40%；(a) 省下的就是這段，以及把圖片貼到畫面的時間。單窗 15–20 ms，連動繞視角要畫兩窗，約 30–45 ms／幀（約 22–33 fps）；拖轉只畫目標窗，低負載時約 30–42 ms／步（約 24–33 fps）。
- 第 1、2 輪之間做了三項重畫最佳化（3D 窗不透明、陰影快取、圖示與晶片快取）：用 cProfile 量同一個拖轉步驟（A 1366），43 → 33 ms（當時負載中等）；之後負載升高時同一腳本又量到 47–50 ms，第 2 輪表上的數字也因此較大。**低負載下、最佳化後的整套量測沒有做到**（`未驗證`）。表中渲染／讀回欄是目標窗的值（實際窗相近）。
- 筆電的 OS、GPU、VTK、EGL 是否可用都是 `UNKNOWN`；筆電若是 HiDPI（DPR 1.5–2），像素數變 2.25–4 倍，渲染與讀回成本預估跟著增加（未量）。備案：互動中用較低解析度或關掉 MSAA，放開滑鼠再補一幀（設計，未實作）。

---

## 6. 互動

| 動作 | 實際窗 | 目標窗 |
|---|---|---|
| 左鍵點連桿（移動 <4 px） | 選取該關節（腳掌→小腿關節；機身→取消選取） | 同左 |
| 左鍵點空白 | 取消選取 | 同左 |
| 左鍵在連桿上拖 | 繞視角 | **拖轉該關節**（同時選取它） |
| 左鍵在空白拖 | 繞視角 | 繞視角 |
| 右鍵／中鍵拖 | 平移 | 平移 |
| 滾輪 | 縮放 | 縮放 |

- 拖轉算法：抓取點隨連桿轉動；以「抓取點每轉 1 rad 在螢幕上移動的方向與距離」為準，滑鼠沿這個方向移動多少就轉多少（`urdf_model.drag_step`）。軸幾乎正對側面時加下限，避免小移動造成大跳動。結果一律夾在預覽範圍（URDF 限位）內（§7）。
- 快速視角：斜前方（預設，從右前上方，FR 腿最清楚）、正側面（從右側）、正前方、上方俯視（車頭朝上）。視窗大小改變時，若操作員還沒自己轉過視角，會重新取景。
- 視角連動：預設連動；按「連動」解除後兩窗各自轉動；再按恢復連動（跟隨實際窗）。
- 鍵盤：Esc＝釋放、F12＝軟體急停，設成**整個程式的快捷鍵**，對話框或輸入框開著時也有效。**Esc 永遠是釋放**（停止保持並送 Disable → 放力矩，承重的腿會掉下來），不是任何對話框的「取消」：進入即時的對話框按鈕只寫「取消」，不綁 Esc；輸入框的取消用點別處或 Tab。對話框開著時 Esc 要不要暫時不作用，問題 Q14。拉桿可用方向鍵每次 1°。
- 精確輸入：面板的目標值雙擊可輸入（度）；預設值永遠是目前值，不會出現離實際很遠的 0。
- 原型實測（offscreen 合成滑鼠事件，mock）：點實際窗小腿→選到 `FR_calf_joint`；點空白→取消；目標窗往右拖 90 px→`FR_calf` 0°→−17.1°；用設定目標的同一條路徑給 −2.0 rad（−114.6°）→夾到 URDF 下限 −62.0° 並顯示「已到極限」；單步 3000 px 的拖曳也夾在 ±62.0°（預覽範圍＝URDF，藍帶只是資訊，§7）；輸入框打 `nan`、`inf`、`abc` → 目標不變並顯示「請輸入數字（度）」；回授中斷→錨點作廢、藍帶消失；恢復後顯示「需重新對齊」，按「目標＝實際」後實際＝目標；連動時拖目標窗會轉實際窗、解除後不會。沿直線一直拖不會一直轉：被抓的點沿圓弧走，滑鼠方向和圓弧切線垂直後就停（直覺上是「抓著連桿轉」）。

---

## 7. 原始座標＋拖曳變化量（標定前的座標規則）

`config/motors.json` 所有 slot 的 `direction`、`zero_offset` 都是 null，模型角度不能換算成馬達位置。標定完成前只用**相對變化量**：

- **錨點：** 進入頁面時，目標＝URDF 零位（q = 0）；每個關節第一次有新鮮回授時自動記一次錨點 `q_anchor = 0`、`p_anchor = 當下原始 p`（`prototype.MainWindow.actual_angle`）。
- **實際窗顯示：** `q_actual = q_anchor + (p − p_anchor)` → 實際窗顯示的是「進頁之後的變化量」，**不是絕對姿勢**，所以標「原始座標，未標定」與「暫定姿態 PROVISIONAL」。
- **送出目標（第二階段）：** `p_target = p_anchor + (q − q_anchor)`。
- **這等於默認 `direction = +1`。** 如果馬達方向與 URDF 相反，模型和真實腿會往相反方向轉（§8、Q1）。
- **預覽範圍與可送範圍分開：**
  - 預覽：**每個關節**都能在 URDF 限位內拖（操作員決定；FR_hip、FR_thigh 不加「不可送」標示）。目標的每一次寫入（拖、拉桿、輸入、預設）都經過 `urdf_model.clamp`，NaN／inf 會被拒絕，輸入框顯示「請輸入數字（度）」。
  - 可送範圍（藍帶）＝ URDF 限位 ∩（driver 回報的原始限位平移到錨點座標）。沒有新鮮回授或沒有錨點、driver 沒有原始限位、或兩者沒有交集時是「無」，藍帶就不畫，也不加其他字。例：slot 6 原始限位 −1.02／0.29 rad、`p_anchor` −0.402（MOCK）→ −35.4° ～ +39.6°（URDF 是 ±62°）。程式：`urdf_model.raw_delta_range`（無 → `None`）、`raw_target`、`display_angle`；測試在 `tests/test_hmi_urdf.py`。
- **錨點作廢與重新對齊：** 關節回授中斷或整個離線時，該關節的錨點立刻作廢（中間的變化量已不可信）。回授恢復後**不自動**重新記錨點，顯示「需重新對齊」，只有操作員的明確動作才重新對齊：按「目標＝實際」（有錨點時把目標設成實際；沒有錨點時以目前目標當錨點，讓實際＝目標），或進入即時模式（第二階段）。重新進頁時重新開始。馬達重新上電後 p 可能跳動，GUI 無從得知（問題 Q8）。

---

## 8. 初步驗收流程（設計，第二階段才實作；本階段沒有送任何命令）

**目標（操作員 2026-10-01）：** 在目標窗拖右前腳（FR），slot 6 `FR_calf`（ID 6，唯一 `enabled_in_config`）跟著轉。

**前提（操作員負責）：** 腿懸空、沒有承重；實體急停在手邊；driver 由操作員在自己的終端機以會動的 TX policy 啟動（指令與中止條件照 `docs/checklists/2026-10-01_gate_c_slot6_procedure.md`，本筆記不複製）；操作員自己錄 CAN 紀錄（含錯誤幀）。GUI 不設定 TX policy，只顯示 driver 回報的原文。

**步驟：**
1. **連線：** 頂部顯示已連線、TX policy 原文、急停未鎖。`FR_calf` 需要新鮮回授（閒置驅動器不主動回授，HANDOFF §3）：在「輪詢」頁開安全輪詢（`/motor/safe_feedback_poll`，FD-only），回到姿勢頁。
2. **進頁：** 目標＝URDF 零位；記錨點（§7）。實際窗顯示 FR_calf 變化量；FR_thigh、FL_thigh、FL_calf 顯示無回授。
3. **預覽：** 點 FR 小腿或從清單選 `FR_calf`；在目標窗拖或用拉桿；看可送範圍（藍帶）與差距。
4. **進入即時：** 工具列按「即時」→ 對話框（`screens/popups_dark.png` 右側）列出：會送命令的關節（實際→目標）、**差距處理**（「目標＝實際（不動）」**預設**／「限速走過去」）、硬度（數值待定）、座標規則（原始＋變化量、方向未套用）、跟隨速度、「確認腳懸空、沒有承重，實體急停在手邊」。**按住「進入即時」1 秒**才生效，中途放開取消；另有「取消」按鈕（不綁 Esc，Esc 是釋放）。
   - 啟用條件（不滿足就停用並寫出原因）：driver 已連線且資料新鮮、急停未鎖、硬度數值已定、選中關節有 slot。
   - GUI **不依 TX policy 字串擋即時模式**（GUI 只顯示、不判斷；driver 才是權威）：policy 不允許動作時，進入即時只會得到 driver 的拒絕原文（例如 `motor Enable is blocked by FD_ONLY TX policy`），這也是 `--state live` 截圖的情境。
5. **Enable：** 確認後 GUI 呼叫 `/motor/enable`（`joint_name=FR_calf`，`enable=true`），回覆原文顯示在回覆列。driver 會在鎖內停掉安全輪詢再送 FC（A1，HANDOFF §2.6）。
6. **保持與跟隨：** 用 `can_control/ros2/command_hold.py` 以 20 Hz 重送 `/motor/set_command`（`mode=POSITION`，`position=p_cmd`，`velocity`＝斜坡速度，`kp/kd`＝硬度檔，`torque_ff=0`）。GUI 端斜坡：`p_cmd` 每 50 ms 最多前進 0.75°（15°/s），且不超過 driver 回報的 `max_velocity`（slot 6 是 1.0 rad/s）。「目標＝實際」時第一個命令就是目前位置，不會跳。
7. **拖移：** 操作員拖目標窗的 FR 小腿 → `p_target` 更新 → 馬達以 ≤15°/s 跟上；實際窗以變化量顯示。放開滑鼠：停在當下目標並繼續出力。
8. **FR_hip、FR_thigh 照常可拖**（不特別標示「不可送」）：第一次在即時模式拖它們時，GUI 先呼叫 `/motor/enable`，driver 拒絕，回覆列顯示原文；目標窗該關節標「被拒」，之後這個關節只做預覽。預期原文（讀碼，見下表）：FR_hip 沒有新鮮回授時是 `motor is offline; fresh feedback is required`（或 `motor feedback is stale`；FR_calf Enable 時 driver 會停掉安全輪詢，ID 4 之後就沒有新回授），有新鮮回授時是 `motor slot is disabled in config`；FR_thigh 是 `FR_thigh is UNASSIGNED / NOT PRESENT`。實際會是哪一句由 driver 當下狀態決定，GUI 照原文顯示。
9. **離開：** Esc＝釋放：停止 20 Hz 重送，**並且對每個保持中的關節明確送 Disable**（`/motor/enable false` → driver 送 FD）。理由：Gate C2 曾在放開保持後 19 秒沒有 FD（HANDOFF §3，根因 `UNKNOWN`），不能只靠 0.35 s 逾時。FD 會放力矩，所以前提是腿懸空。F12＝`/motor/e_stop stop=true`，同時停所有保持。換頁、關窗、斷線、急停 → 全部停止並回到預覽。**被拒** → 只有那個關節停止保持（`CommandHold` 本身就會停）、標「被拒」並改為只預覽；即時模式本身不關（第 8 步的 FR_hip、FR_thigh 就是這樣）。
10. **一次一個動作：** 即時模式只對正在拖的那個關節送命令；預設姿勢（站立、趴下）在即時模式停用，要等每顆都驗證完。
    - **第二階段規則（reviewer）：** `set_target`、`reset_target`、輸入框、預設姿勢**只會改預覽**；送命令只走一條專用的提交路徑，條件是：即時模式、急停未鎖、一次一個關節、有明確的觸發（拖移中或按鍵），不從預覽路徑順手送出。
    - 第 8 步代表「即時模式中第一次拖一個還沒 Enable 的關節」會直接呼叫 `/motor/enable`，沒有另外確認。這樣可以接受，還是每個關節第一次 Enable 前都要自己的「按住確認」？問題 Q15。
11. **紀錄（操作日誌，位置與格式待定 Q4）：** 每筆含時間（毫秒）、事件（enable／disable／即時開關／送出目標／回覆／被拒原文／急停／釋放）、關節、q 目標（°）、p_target（rad）、錨點、Kp／Kd、service、success、message 原文。
12. **證據：** 驗收要記錄：拖的關節與方向、CAN 紀錄（含錯誤幀）、操作日誌、GUI 截圖（設計：「⋯」選單「截圖存證據」，存到日誌資料夾）。GUI **不直接寫** `docs/evidence/`（只能新增、不能改），由操作員整理後新增。

**driver 回覆原文（讀碼；第一階段 mock 只拿來當樣本，標 MOCK）：**

| 情況 | 呼叫 | 原文 | 來源 |
|---|---|---|---|
| 接受 | `/motor/set_command` | `Command validated and staged for the cyclic scheduler.` | `motor_node._set_command` |
| FR_hip（slot 4，未啟用）Enable，回授新鮮時 | `/motor/enable` | `motor slot is disabled in config` | `MotorManager.request_enable`（經 `MitMotorRuntime.enable_motor`） |
| FR_hip（slot 4，未啟用）下命令 | `/motor/set_command` | `motor slot is disabled in config` | `panel_safety.validate_motor_command`（經 `MitMotorRuntime.apply_command`） |
| FR_thigh（無馬達） | 兩者 | `FR_thigh is UNASSIGNED / NOT PRESENT` | `MitMotorRuntime._record_by_joint` |
| FL_thigh／FL_calf（無 slot） | 兩者 | `unknown or ambiguous joint_name 'FL_thigh'` | `MitMotorRuntime._record_by_joint` |
| Enable 時沒有新鮮回授 | `/motor/enable` | `motor is offline; fresh feedback is required`；回授過舊時 `motor feedback is stale` | `MitMotorRuntime._check_fresh_feedback`（在 slot 檢查與「discovery 進行中」檢查之後、其他檢查之前） |
| Enable 時急停鎖住（回授新鮮） | `/motor/enable` | `software E-stop is latched` | `MitMotorRuntime.enable_motor` |
| 下命令時急停鎖住 | `/motor/set_command` | `mock E-stop is latched`（在允許動作的 TX policy 下，真 CAN 也是這句，§10-5；不允許動作的 policy 會先回下一列那句） | `panel_safety.validate_motor_command` |
| 下命令但 TX policy 不允許動作 | `/motor/set_command` | `movement is blocked by RX_ONLY TX policy`（policy 名稱依 driver；socketcan 才有，且在新鮮度檢查之前） | `MitMotorRuntime.apply_command` |
| Enable 但 TX policy 不允許動作（回授新鮮，例如 FD_ONLY 安全輪詢中） | `/motor/enable` | `motor Enable is blocked by FD_ONLY TX policy` | `MitMotorRuntime.enable_motor`（socketcan；在新鮮度與急停檢查之後） |
| 軟體急停（成功） | `/motor/e_stop` | mock：`Mock software E-stop latched and targets cleared; no physical CAN frame was sent.`；RX_ONLY：`Software E-stop latched and targets cleared; RX_ONLY policy blocked all CAN TX, so no FD disable was sent. Use the physical E-stop if hardware must stop.`；其他：`Software E-stop latched, targets cleared, best-effort FD disable requested.` | `motor_node._set_estop` |

`apply_command` 的檢查順序：`_record_by_joint` → `DISABLED` 直接返回 → socketcan 的 TX policy → 匯流排可送 → `validate_motor_command`（急停 → `enabled_in_config` → … → 新鮮度 → 故障 → `Enable is not requested` → 數值範圍）。`enable_motor`：`_record_by_joint` → discovery 進行中 → 新鮮度 → 目前有目標 → 急停 → socketcan 的 TX policy → 匯流排可送 → `request_enable`。mock 的每個回覆樣本都在 `mock_source.REPLY_SAMPLES` 註明成立的 backend／policy／回授前提。
| 已 Enable 前下命令 | `/motor/set_command` | `Enable is not requested` | `panel_safety.validate_motor_command` |
| 超出原始限位 | `/motor/set_command` | `position safety limit exceeded` | `panel_safety.validate_motor_command` |

`/motor/set_command` 與 `/motor/enable` 都回 `success`＋`message`，node 把例外的 `str(exc)` 放進 `message`（`motor_node._set_command`、`_set_enable`）。

---

## 9. 關節掃動（`screens/joint_sweep.png`；每個 revolute 關節在下限／0／上限）

視角：前腳 hip 用前視（畫面左＝機器狗右）、後腳 hip 用後視；thigh／calf 用該腳那一側的側視，讓被掃的腳最靠近鏡頭。

**看到的（render）：**
- 四個 hip 軸都是 `(0, 1, 0)`：**正角度讓腳往機器狗的右邊（−X）擺**，右腳（FR、RR）是往外，左腳（FL、RL）是往內。也就是左右兩邊用同一個角度不會對稱。
- thigh 軸 `(1, 0, 0)`：正角度腳往後擺、負角度往前，左右相同。
- calf 軸 `(1, 0, 0)`：正角度膝蓋打開（伸），負角度折起，左右相同。
- **URDF 零位膝蓋約彎 90°**：大腿往後下、小腿往前下，腳大約在 hip 正下方，**不是腿拉直**。
- 車頭（感測器圓頂）在 −Y；右側是 −X（與關節名一致）。左側網格是另外的鏡像檔，不是負縮放。

**計算／推論的（未在實機確認；numpy 對 repo 內網格，mock／離線）：**
- 零位時大腿（thigh 關節→膝）約後下 47.7°（由 URDF 原點算出）。
- 小腿方向**不是**由 URDF 原點來的：膝→`FR_foot` frame 原點在 base 座標是 (0, +0.1542, 0)，也就是水平朝**後**、離垂直 90°。看得到的小腿要用網格：小腿網格離膝最遠的點在 calf frame 是 (−0.019, −0.159, −0.146)，約前下 47°；腳掌網格在自己的 frame 裡帶了約 (−0.014, −0.295, −0.148) m 的偏移，所以看得到的腳在小腿末端，而 `*_foot` frame 原點離它約 0.33 m。膝蓋內角約 85–90°（依取哪個網格點而定）。
- **發現：** 畫面是對的，但之後的「拖足端（IK）」模式、腳的位置、站高等計算**不能**把 URDF 的 `*_foot` frame 當成腳點；要用腳掌網格（或另外定義的接觸點）。
- `tests/test_hmi_urdf.py` 驗證：右腳 hip=+a 與左腳 hip=−a 對 x=0 鏡像（thigh、calf 同號）。
- `ui_inputs.md` §2b(4) 的「左右腿看起來不對稱」：那次四隻腳都用 hip 0.15，依上面的軸約定本來就不對稱（**推論**；那次用的是另一份 URDF，我沒有渲染它）。
- FR_calf：URDF 的 +q 是伸；台架手動觀察 ID 6「收＝p 增加」（HANDOFF §3，單次、原始回授）。所以用原始座標＋變化量時，**在模型上把小腿往伸的方向拖，馬達 p 會增加，真實腿可能是收**（推論，`UNVERIFIED`，問題 Q1）。

---

## 10. 與 `ui_inputs.md`／程式的不一致（`ui_inputs.md` 未修改）

1. `ui_inputs.md` §1 第四輪「進入頁面時，模型的目標姿勢從 **URDF 零位（腿拉直）** 開始」：這份 URDF 的零位是膝蓋約彎 90°，不是腿拉直（§9，看到＋計算）。原型照「從 URDF 零位開始」做；起始姿勢要不要改，問題 Q2。
2. `ui_inputs.md` §3「關節名…與 `config/motors.json` 的 `joint_name`（`RR_hip` 等）對得上」：slot 11、12 的 `joint_name` 是 `Joint 11`、`Joint 12`，所以 URDF 的 `FL_thigh`、`FL_calf` 沒有 slot；GUI 顯示「無 slot」，沒有自行補對應。
3. `ui_inputs.md` §3 網格三角形「合計 267453」是另一份 URDF 的 5 個共用網格；isaacsim 版有 17 個檔、合計 530,757 個三角形。
4. `ui_inputs.md` §2b「減面在機身頂面留下小凹洞」：20k 三角形版本看不到洞；頂面的小點是螺絲頭（原始網格也有）；原始網格本身就有開放邊與非流形邊。當時的洞推論是 8000 三角形預算太低（未重現那次的檔案）。
5. 程式：E-stop 鎖住時 `/motor/set_command` 回 `mock E-stop is latched`，在 socketcan backend 也是這句（`panel_safety.validate_motor_command`）。文字裡的「mock」對操作員會造成誤解；**未修改**，交主 session／操作員決定是否改 driver 文字。
6. 程式：`MotorStatus` 沒有 `direction`、`zero_offset`、`mapping_confirmed`，GUI 無法經 ROS 知道標定狀態（§4 注意）。
7. `ui_inputs.md` 第四輪說跟隨速度「操作員沒有選…標成待確認」，第五～七輪寫「每秒最多 15°」。本設計用 15°/s 並仍標「待確認」。
8. URDF：`*_foot` frame 原點不是腳點（離看得到的腳約 0.33 m，膝→foot frame 是水平朝後），因為腳掌網格帶了偏移（§9）。顯示正確；IK 與任何腳位置計算不能用這個 frame。

---

## 11. 原型檔案與怎麼跑

| 檔案 | 內容 |
|---|---|
| `can_control/hmi/urdf_model.py` | URDF 解析、正向運動學、拖轉與限位計算（只用 numpy） |
| `can_control/hmi/build_assets.py` | 離線減面：唯讀讀原始 URDF／STL，寫 `assets/cra373/`（URDF 逐 byte 複製＋SHA-256 檢查、`PROVENANCE.md`） |
| `can_control/hmi/assets/cra373/` | `cra373.urdf`（與原檔相同）、`meshes/*.stl`（減面）、`PROVENANCE.md` |
| `can_control/hmi/robot_view.py` | 3D 窗（VTK 離屏→QImage、點選、拖轉、視角、疊圖） |
| `can_control/hmi/theme.py` | 色彩 token、字級、QSS、圖示、晶片 |
| `can_control/hmi/mock_source.py` | mock 資料（slot 事實唯讀讀 `config/motors.json`；回授全是 MOCK；回覆原文附來源） |
| `can_control/hmi/prototype.py` | 主視窗（A／B）、狀態、截圖、量測、掃動表 |
| `tests/test_hmi_urdf.py` | 離線測試：解析、FK、鏡像、限位夾住、原始＋變化量範圍 |

```bash
cd 中研院機器狗
# 減面（只需做一次；讀 repo 外的原始檔，唯讀）
/usr/bin/python3 -m can_control.hmi.build_assets
# 測試
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest tests/test_hmi_*.py -q
# 截圖（離屏；這台機器要先清掉 snap 環境變數，見 docs/checklists/ros_gui_clean.sh）
env -u GTK_PATH -u GTK_EXE_PREFIX -u GIO_MODULE_DIR -u LOCPATH -u GTK_IM_MODULE_FILE -u GSETTINGS_SCHEMA_DIR \
    -u XDG_DATA_DIRS -u GTK_MODULES QT_QPA_PLATFORM=offscreen /usr/bin/python3 -m can_control.hmi.prototype \
    --variant B --size 1366x768 --target FR_calf_joint=20 --shot /tmp/b.png
# 其他：--state stale|offline|estop|rejected|live|imu_none|loading、--dark、--popups P、--states-sheet P、--sweep P、--measure
```

注意：
- `setup.py` 不會安裝 `hmi/assets`（沒有 package data），目前只能從原始碼目錄執行；筆電端的安裝方式未定（不改 `setup.py`，問題 Q10）。
- QSS 用到的三個小圖（下拉箭頭、數字框上箭頭、勾）每次啟動畫到這個行程自己的暫存資料夾（`tempfile.TemporaryDirectory`，名稱 `dexmart_hmi_qss_*`，權限 0700，程式結束時刪除）。執行後 `can_control/hmi/__pycache__/`、`tests/__pycache__/` 會出現，不要 commit。
- 少了 `assets/cra373/` 的任何檔案：`RobotAssets` 一開始就報錯並提示執行 `python3 -m can_control.hmi.build_assets`；`tests/test_hmi_urdf.py` 會**失敗**（不是略過）。URDF 解析遇到非零的 `<visual><origin>`、非 1 的 mesh `scale` 或一個 link 有多個 `<visual>` 會報錯，避免畫錯而不自知。
- **第二階段要求（本階段沒做）：** 建不出 3D 窗時（沒有 EGL／GL、VTK 匯入失敗），主視窗仍要開得起來，狀態列與軟體急停按鈕照常可用，3D 區顯示「3D 無法使用」與錯誤原文。現在 3D 窗在主視窗的十幾個地方被直接使用、VTK 在模組載入時就匯入，改成可降級不是幾行的事，所以留到第二階段。
- TX fence stamp 用明確的檔案清單（`can_control/fence_stamp.py` 的 `FENCE_FILES`），不包含 `can_control/hmi/`；新增這個套件不會讓 stamp 失效（讀 `stamp_status()`：有效）。

截圖（`docs/design/screens/`，PNG 用 libimagequant 量化到 256 色以壓在 5 MB 內，共約 2.8 MB）：`A_1280x720`、`A_1366x768`、`A_1920x1080`、`B_*` 同、`A_1366x768_dark`、`B_1366x768_dark`、`A_states`、`popups_dark`、`joint_sweep`。

---

## 12. 待操作員決定

**操作員回覆（2026-10-01 第八輪；權威紀錄在 `ui_inputs.md` §1 第八輪）：** Q1 → 見下段；Q2 → 從實際姿勢開始；Q3 → **B**；Q4 → 每天一個 JSON Lines，`~/dexmart_hmi_logs/`；Q5 → 軟＝Kp 2.9／Kd 1，中／硬 `TBD`；Q6、Q8、Q9、Q11 → 沒有再問（維持本稿預設）；Q7 → 要，driver 回報（另開任務）；Q10 → Ubuntu 與這台同版，解析度 `UNKNOWN`；Q12 → 要，另開小改動；Q13 → REP-103（x 前、y 左、z 上）；Q14 → 照常釋放；Q15 → 再按住 1 秒確認那一顆。另定：五參數保留、放「進階」分頁；回授顯示加上速度、力矩、溫度原始值、錯誤碼與 12 關節總表；研究用加即時曲線、時序與匯流排診斷、命令回顯與追蹤誤差；關節角 q 的定義跟 URDF 一致。

**Q1 與 §9 方向推論已被取代：** 操作員口述「前後腳裝法一樣、不鏡像；6 號 p 增加＝腳往後、p 減少＝腳往前」。URDF 小腿正＝腳往後（§9），所以推論 6 號方向＝+1，「原始座標＋變化量」不需反號，模型與真腿同向（推論，`UNVERIFIED`；與舊紀錄「6 號收＝p 增加」、提案檔方向 −1 衝突，驗收時目視確認）。

以下是第一階段提出時的原始問題，保留供追溯：

- **Q1（方向）：** 標定前用「原始座標＋變化量」時方向沒有套用，FR_calf 的模型與真實腿可能反向（§9 推論）。第一次驗收要：(a) 接受可能反向，只看「有跟著動」；(b) GUI 對 FR_calf 暫用提案檔的方向（`config/motors.derived_proposal.json`，ID 6 −1，`DERIVED_UNVERIFIED`）；(c) 先做方向量測再驗收？（我沒有選。）
- **Q2（起始姿勢）：** URDF 零位是膝蓋彎約 90°，不是腿拉直。進頁的目標要維持 URDF 零位，還是改成別的姿勢？
- **Q3（版面）：** A 還是 B（推薦 B，理由見 §0）？
- **Q4（操作日誌）：** 檔案位置與格式（例如每日一個 JSON Lines 檔放在使用者資料夾，或放在專案外的固定資料夾）— 待定。
- **Q5（硬度）：** 軟／中／硬的 Kp／Kd 數值（不超過 driver 回報的 `max_kp`／`max_kd`，slot 6 為 20／2）。在決定前即時模式不開放。
- **Q6（跟隨速度）：** 15°/s 是否就是最終值。
- **Q7（標定狀態來源）：** driver 是否要在 `/motor_status` 加 `direction`／`zero_offset`（或「已標定」旗標）？在那之前 GUI 一律顯示未標定。
- **Q8（錨點）：** 馬達重新上電後原始 p 可能跳動；要不要偵測到上電（boot-up 或回授中斷超過 N 秒）就強制重新對齊並提示？
- **Q9（字級）：** 內文 15 px 還是 16 px（看實際筆電後決定）。
- **Q10（筆電安裝）：** 筆電的 OS、Python、PySide6、VTK、EGL `UNKNOWN`；`hmi/assets` 的安裝方式。
- **Q11（物理模擬）：** 不建議做（只做運動學顯示），維持不做？
- **Q12（E-stop 原文）：** `mock E-stop is latched` 在真 CAN 也會出現，要不要請 driver 改字（§10-5）？
- **Q13（IMU 安裝方向）：** 機身傾斜目前假設 IMU 軸與 REP-103（x 前、y 左、z 上）一致，HI14 實際安裝方向 `UNKNOWN`，所以傾斜方向也是暫定。
- **Q14（Esc 與對話框）：** Esc 永遠是釋放（放力矩，承重的腿會掉）。有對話框（例如進入即時的確認）開著時，Esc 要照常釋放，還是暫時不作用？
- **Q15（第一次 Enable）：** 即時模式中第一次拖一個還沒 Enable 的關節，會直接呼叫 `/motor/enable`、沒有另外確認（§8 第 8 步）。可以接受，還是每個關節第一次 Enable 前都要自己的「按住 1 秒」確認？

## 13. 沒做／未驗證

- 第二階段才做：即時模式、ROS 橋接、20 Hz 保持、Enable／Disable／急停呼叫、操作日誌、截圖存證據、次要分頁、語言切換、大螢幕全關節簡表、IK 拖足端。
- 沒有開過真實視窗（方式 (a) 沒有量）；筆電上的效能、字型、DPR 都 `UNKNOWN`。
- 量測受其他程式影響（第 2–4 輪負載 6–10，Chrome 接近或超過 100% CPU）；低負載下、最佳化後的完整量測沒有做到。拖移 30 fps 的期望在這台機器負載下沒有達到（§5.1）。
- 3D 無法建立時的降級畫面（第二階段要求，§11）。
- 所有畫面與互動只在 offscreen＋mock 下看過；沒有連 driver，沒有硬體驗證。
