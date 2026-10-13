# 新 GUI 設計輸入（給 `ui-designer`；2026-10-01 整理）

**性質：** 設計用的事實清單，不是設計本身，也不是硬體證據。每一項註明來源；來源沒有的寫 `UNKNOWN`。要用哪個值之前請先對來源重驗，不要複製貼上當事實。

## 1. 已定的需求（操作員，2026-10-01 對話）

- 新檔案、新 GUI；現有 `can_control/ros2/gui.py`、`can_control/mit_panel.py` 都不沿用（操作員：太醜、沒驗證過）。操作員對外觀很挑剔、很重視。
- 初版：選一顆馬達 → Raw MIT 五參數（位置、速度、Kp、Kd、τ_ff）＋Enable／Disable＋軟體急停；畫面同時顯示 IMU 姿態與馬達回授數值。
- 仍是 ROS 2 客戶端，不開 CAN socket；之後在筆電上經 SSH 隧道連 IPC（`rmw_zenoh` 未裝、未測；筆電端的 Python／PySide6 環境 `UNKNOWN`）。
- **新想法（操作員，2026-10-01）：** 把「馬達狀態」頁面做成**可拖移調整馬達動作的 3D 機器狗模型**（用現成 URDF）。參考的舊資料夾 `../tech file/機器狗/中狗/02_URDF_模擬/`：`view_urdf_slider.py`（MuJoCo 視窗＋Tk 滑桿）、`view_urdf_physics.py`（MuJoCo 姿態與動畫）、`cra373_control.py`（MuJoCo 數位孿生＋Tk 滑桿，且**直接發 MIT 幀到 CAN**）。只當畫面行為參考：它繞過 ROS driver 的安全檢查，方向係數全是 1.0 占位值，位置範圍用預設 ±12.5 rad、沒有每顆驅動器的實際範圍（ID 3／6／9 是 ±3.2 rad），不沿用其 CAN 程式碼。ID↔關節對應（RR 1–3、FR 4–6、RL 7–9、FL 10–12）與 `config/motors.json` 一致。
- **拖移行為（已定）：預覽與即時兩種都要，用開關切換。** 預設是預覽（拖出半透明目標姿態、與實際姿態同時顯示，確認後才動）；切到即時模式要有明顯警示、一次一個動作，並且重開頁面或切換頁面就自動回到預覽。硬上限（步長、速度、限位）與一鍵放開兩種模式都要有。
- **拖法（已定）：逐關節拖轉與拖足端（IK）兩種都要。** IK 需要驗證過的幾何、零點、方向，這三樣目前都沒有（`direction`／`zero_offset` 全 null）：IK 模式在驗證完成前只能做預覽，不得即時送命令，畫面要說明原因。
- **可拖範圍（已定）：** 模型是整隻機器狗，每個關節都能拖來預覽姿態；只有已 commissioned 的關節（目前只有 ID 6）能在即時模式送命令，其他關節標示「尚未驗證，不可送」，驗證完成後自動解鎖（解鎖條件來自 `config/motors.json` 與 driver 的實際狀態，不是 GUI 自己判斷）。（**2026-10-01 修正：** 不加「尚未驗證，不可送」的特別標示；改為照常可拖、由 driver 拒絕並顯示原文。見下方初步驗收標準。）
- **視覺風格（已定）：淺色、乾淨的產品儀表板風**（大留白、柔和陰影、少數強調色，類似 Apple／Linear 的淺色介面）。警示色保留給警示，顏色不是唯一的訊號。所有控件前景與背景都要自己指定（這台深色桌面主題會讓沒設色的控件深底深字），並用強制深色調色盤的離屏截圖驗證不會壞。操作員沒有提供參考圖，需要時再問。
- **已定（2026-10-01 第二輪）：** `CRA_373` 就是這台機器狗（操作員口述；URDF 的數值仍是 CAD 值，未經硬體標定）。模型來源用 `CRA373_isaacsim/cra373.urdf`（網格完整、自帶；減面後的副本放進 repo，原檔不動）。版面：3D 大畫面（約 70%）＋右側選中關節面板，頂部固定狀態列（連線、TX policy、急停），底部一行命令回覆，點模型上的關節＝選取。IMU：3D 機身跟著 roll/pitch 傾斜，角落有數字，IMU 失聯時機身回正並標「IMU 無資料」。
- **已定（2026-10-01 第三輪）：**
  - 即時模式的目的：**拖移讓真實機器狗做出和模型一樣的姿勢**，不要跳躍式動作（操作員原話：「目前沒有要讓他跳，是想要拖移讓他做出一樣的姿勢」）。設計解讀（待確認）：馬達以有上限的速度平順追上模型姿勢，畫面同時顯示「模型目標」與「馬達實際」。
  - 放開滑鼠：停在當下位置，繼續出力撐住；另有明顯的「釋放」鈕與快捷鍵讓馬達放鬆；急停永遠在畫面上。
  - 硬度（Kp／Kd）：「軟／中／硬」三檔，預設「軟」；各檔數值可展開查看，不超過 `motors.json` 上限；數值待定。
  - 精確輸入：每個關節一條**橫向拉桿**，**雙擊數值可輸入**數字；預設值永遠是目前位置。
- **已定（2026-10-01 第四輪）：**
  - 即時模式再釐清（操作員原話）：「更像是拖移 3D 圖讓現實機器狗做出一樣的『姿勢』」。重點是**姿勢一致**，不是逐點追手。跟隨速度上限操作員沒有選，設計時給一個保守預設，並標成「待確認」。
  - 拉桿：右側面板只放**選中關節**的拉桿（含目前角度、限位區間，雙擊可輸入）。
  - 進入頁面時，模型的目標姿勢從 **URDF 零位（腿拉直）** 開始。
  - 預設姿勢按鈕（站立、趴下、重置）要有，但**只套到目標預覽**；確認後才由馬達以限速走過去。多顆同時動，要等每顆都驗證完才開放。
- **已定（2026-10-01 第五～七輪）：**
  - 單位：度（°）為主，rad 小字；driver 內部仍是 rad。語言：繁體中文為主，可切英文；關節名稱與錯誤原文保留英文。
  - 螢幕：筆電解析度 `UNKNOWN`。以 1366×768 到 2560×1440 都可用為目標，最小視窗 1280×720。
  - 頁面結構：3D 頁是主頁；探測、安全輪詢、診斷、對應改用同樣風格重做，放在左側窄導覽列的次要分頁。
  - 雙姿勢呈現：**左右兩個小視窗**，左＝實際（只能看），右＝目標（只能在這裡拖）。兩窗視角連動，可按鈕解除。這兩窗合起來佔 3D 區（約 70%），右側仍是選中關節面板。（取代「實際／目標重疊在同一個視窗」的想法。）
  - 快速視角按鈕：斜前方（預設）、正側面、正前方、上方俯視。
  - 切到即時模式：彈窗列出會動的關節、目標與實際的差距、硬度檔、「腳懸空」提醒，**按住「進入即時」1 秒**才生效。
  - 跟隨速度：每秒最多 15°（約 0.26 rad/s），可調但不超過 `max_velocity`。
  - 拖足端遇到伸不到的位置：腳尖停在最遠伸得到的地方，卡住的關節變橙色並以文字標示「已到極限」。
  - 回授中斷：實際視窗中該關節變灰、加虛線框，顯示「無資料 3.2 秒」計時；不得顯示成仍有效。
  - 快捷鍵：Esc＝釋放，F12＝軟體急停；其他操作不加快捷鍵。
  - 強調色：穩重藍；紅、橙、黃保留給警示。
  - 操作日誌：自動寫本機檔（Enable、切換即時、送出的目標、被拒原文、急停，含時間），供整理證據；檔案位置與格式待設計。
- **初步驗收標準（操作員，2026-10-01）：** 在 3D「目標」視窗拖移**右前腳（FR）**時，接在 6 號的馬達（slot 6 `FR_calf`，唯一已啟用的槽）會跟著轉動回應。其餘關節的驗收等剩餘馬達與 CAN 擴充接頭到貨。驗收要同時記錄：拖移的關節與方向、`candump`（含錯誤幀）、操作日誌、GUI 截圖，並由操作員在自己的終端機以 `MOTION` 啟動 driver。只有 FR_calf 會動。**操作員 2026-10-01 決定：不要在畫面上特別標示 FR_hip（ID 4）、FR_thigh（ID 5 不存在）「不可送」**，它們照常顯示、照常可拖；送出時由 driver 拒絕（這兩槽 `enabled_in_config` 為 false），GUI 照例在命令回覆列顯示 driver 的拒絕原文。目標只是讓 6 號的反應測試能運作。
- **這些決定帶來的硬前提（設計必須處理，不得略過）：**
  - 「真實機器狗做出一樣的姿勢」需要每個關節的 `zero_offset` 與 `direction`（URDF 關節角 ↔ 馬達原始位置）。目前 `config/motors.json` 這兩欄全部是 null，所以**模型角度還不能換算成馬達目標**。在標定完成前，即時模式只能在「原始馬達座標」下運作，畫面必須清楚標示；不然會出現「模型拉直、真實腿卻轉到別的角度」。
  - 目標從 URDF 零位開始，但馬達實際姿勢不同：切到即時模式前，必須先顯示「目標與實際差距」並要求操作員選「同步目標到實際」或「確認走過去（限速）」；不能直接送命令。
- **仍待操作員決定（設計稿出來後再問）：** 硬度三檔的實際 Kp／Kd 數值；是否要 MuJoCo 式物理模擬（目前不建議：只做運動學顯示）。開始設計前**先問完，不要自己決定**。（**2026-10-01 第八輪：** 「軟」已定，中／硬仍 `TBD`；物理模擬沒有再問，維持不做。）
- **已定（2026-10-01 第八輪，操作員看過第一階段設計稿與截圖後；設計稿 `docs/design/2026-10-01_hmi_design_note.md`）：**
  - 版面選 **B**（一體式：兩個 3D 窗相連、右側面板貼邊，3D 約佔 70%）。
  - 筆電：Ubuntu，與這台同版（操作員口述；Python／PySide6／VTK 套件與顯示卡未查）。螢幕解析度 `UNKNOWN`：維持 1280×720～1920×1080 可用，2560×1440 的 DPI 縮放未檢查。
  - Raw MIT 五參數（位置、速度、Kp、Kd、τ_ff）＋Enable／Disable **保留**，放次要分頁「進階」，同樣經 driver 驗證。
  - 回授顯示加：速度、力矩、溫度原始值（換算 `UNKNOWN`）、錯誤碼，以及 12 關節總表。給研究人員（操作員：中研院研究人員要求很高）：即時曲線（選中關節的位置／速度／力矩對目標，含 IMU）、時序與匯流排診斷（每顆回授頻率、回授年齡、命令往返延遲、時間戳、CAN 狀態與錯誤計數）、命令回顯與追蹤誤差（實際送出的五參數、目標與實際的差、是否被限速）。錄製與匯出這次沒有選。
  - 進頁時目標姿勢＝**實際姿勢**（差距 0、不跳）。取代第四輪「從 URDF 零位（腿拉直）開始」：這份 URDF 的零位是膝蓋彎約 85–90°（設計稿 §9，計算值）。
  - 即時模式中第一次拖一個還沒 Enable 的關節：**要再按住 1 秒確認那一顆**才 Enable。
  - Esc **永遠**是釋放，對話框開著時也一樣；對話框的「取消」不綁 Esc。
  - 關節角 q 的定義**跟 URDF 一致**：零位＝URDF 零位；小腿正＝伸（腳往後）；大腿正＝往後；髖正＝往機器狗右側（左右用同一角度不對稱）。取代 2026-09-30「零點姿勢＝腿接近拉直」（`docs/PROJECT_MEMORY.md` §5）。標定時如何量出對應 URDF 零位的原始值：`TBD`。
  - 硬度「軟」＝Kp 2.9／Kd 1（2026-10-01 Gate C2 用過的值，當時停在離目標約 0.2 rad）；中、硬 `TBD`。
  - 標定狀態：請 driver 在 `/motor_status` 回報 `direction`／`zero_offset`／是否已標定（另開任務：IDL＋driver＋測試，經 reviewer）；在那之前 GUI 一律顯示未標定。
  - 操作日誌：每天一個 JSON Lines 檔，放 `~/dexmart_hmi_logs/`，不進 git。
  - HI14 安裝方向：x 朝前、y 朝左、z 朝上（REP-103；操作員口述，未驗證）。
  - driver 文字：另開小改動，把真實 CAN 下也會出現的 `mock E-stop is latched` 拿掉「mock」（只改字串與對應測試，經 reviewer；不在 GUI 工作內）。
  - **腿的裝法與 6 號方向（操作員口述，未驗證）：** 前後腳裝法一樣、不鏡像（取代「對角腿方向相同」的假設，見 `docs/PROJECT_MEMORY.md` §5）；6 號 p 增加＝腳往後、p 減少＝腳往前。推論（URDF 小腿正＝腳往後，設計稿 §9）：6 號方向＝+1，「原始座標＋拖曳變化量」不需反號。**與舊紀錄衝突：** `docs/HANDOFF.md` §3「ID 6 收＝p 增加」（兩次手動）與 `config/motors.derived_proposal.json` 的 ID 6 方向 −1；第一次驗收時要目視確認方向。
- **2026-10-01 修正本檔（第一階段原型實測，mock／離線；設計稿 §10）：** 第四輪「URDF 零位（腿拉直）」不成立（見上）；§3「關節名與 `config/motors.json` 的 `joint_name` 對得上」只對 slot 1–10，slot 11／12 的 `joint_name` 是 `Joint 11`／`Joint 12`，所以 URDF 的 `FL_thigh`／`FL_calf` 沒有 slot；URDF 的 `*_foot` frame 不在腳掌上（在膝關節正後方水平 0.154 m，看得到的腳掌網格離它約 0.33 m），拖足端（IK）與腳的位置計算不能用它。

## 2. 這台機器的限制（2026-10-01 實測）

- 系統 Python（ROS Lyrical 用的 `/usr/bin/python3` 3.14.4）的 PySide6 是 Ubuntu 的拆分套件 6.10.2，只有 `QtCore`、`QtGui`、`QtSvg`、`QtWidgets`。**沒有** `QtQuick`／QML、`QtQuick3D`、`Qt3D`、`QtOpenGLWidgets`、`QtWebEngine`、`QtCharts`；`apt-cache` 也查不到 `python3-pyside6.qtopenglwidgets`／`qtquick3d`／`qtcharts`／`python3-opengl`。所以目前只能做 Widgets＋QSS，QML 路線需要操作員決定另裝（例如 venv 內 pip 完整 PySide6，與 ROS 的 `rclpy` 並存要另驗）。
- 可用：`numpy` 2.3.5、`vtk`（`python3-vtk9` 9.5.2）。沒有：`trimesh`、`yourdfpy`、`pyqtgraph`、`pyrender`、`urdf_parser_py`。
- 這台跑 GUI 必須用 `docs/checklists/ros_gui_clean.sh`（桌面 session 的 snap 環境變數會讓 `QApplication` 閃退，`docs/PROJECT_MEMORY.md` P-22）。
- 深色桌面主題下，沒設背景色的下拉選單與數字框會變成深底深字（今天已在 `gui.py` 的 `THEME` 補白底）。新 GUI 要自己指定所有控件的前景與背景，並用強制深色調色盤的離屏截圖驗證。
- 驗證做法（今天用過）：`QT_QPA_PLATFORM=offscreen` 開窗、`window.grab().save(png)`、再把 PNG 讀回來看；不需要顯示器。要連真 driver 時只能訂閱與呼叫既有 service，不得送任何會讓馬達運轉的訊號。

## 2b. 3D 渲染可行性量測（2026-10-01，丟棄式，離屏；結果是量測，不是成品）

- 做法：解析 `cra373_full_new.urdf`，用運動學把 17 個 link 擺成同一個示範姿態（四條腿 hip 0.15、thigh −0.5、calf 0.9 rad，皆在 URDF 限位內），每種網格用 VTK `vtkQuadricDecimation` 減面（base 8000、hip／thigh 3000、calf 2000、foot 300 個三角形），共 41199 個三角形（原始約 267k）。程式只放在暫存目錄，沒有留在 repo。
- **VTK（`/usr/bin/python3` 已裝 9.5.2，離屏 GL）：** 載入加減面 8.3 秒（可離線預先算好存檔），首次渲染含建 actor 361 ms，之後每幀中位數 **18.4 ms（約 54 fps）**，p95 22.3 ms。
- **純 Python 的 numpy＋QPainter 畫家演算法（排序後逐個三角形 `drawPolygon`）：** 10395 個三角形每幀 639 ms（1.6 fps）、41199 個每幀 2771 ms（0.4 fps）。**不可行**：拖移需要至少約 30 fps，除非另寫 z-buffer 光柵化，成本高。
- 結論（量測支持）：在這台機器，3D 視圖用 VTK；QPainter 軟體投影不可行。**筆電端有沒有 VTK／GL 是 `UNKNOWN`**（`pip install vtk` 通常可行但沒驗）。VTK 嵌進 PySide6 視窗與滑鼠點選關節（`vtkCellPicker`）還沒量，需要真實視窗，是下一個原型。
- 看渲染圖發現（要處理）：(1) 示範的相機取景把模型切掉；(2) 二次誤差減面在機身頂面留下小凹洞，需要更高預算或保留特徵邊的減面；(3) 沒有地面與陰影，質感還不到「好看」；(4) 示範姿態的左右腿看起來不對稱，**未確認**是姿態還是 URDF 軸方向／鏡射（負縮放）問題，要在原型中逐關節掃動確認。
- **URDF 路徑問題：** `02_URDF_模擬/cra373_full_new.urdf` 引用 `meshes_new/*.stl`，但這個資料夾底下沒有 `meshes_new`，檔案實際在 `../01_機構設計/meshes_new/`；`CRA373_isaacsim/cra373.urdf` 的 `meshes/`（17 個 STL）在自己的資料夾內是完整的。用哪一份作為 GUI 的模型來源要決定（`UNKNOWN`：兩份的網格座標系不同，isaacsim 版是已轉到各 link 座標系的網格）。

## 3. 現成的 3D 模型（URDF）

- 檔案（唯讀，在 repo 外）：`../tech file/機器狗/中狗/02_URDF_模擬/cra373_full_new.urdf`（`robot name="CRA_373"`，17 links、16 joints）；另有 `CRA373_isaacsim/cra373.urdf`（同樣 17 links，meshes 資料夾各 link 一檔，共 17 個）。網格：`../tech file/機器狗/中狗/01_機構設計/meshes_new/`（`base_link.stl`、`RR_hip.stl`、`RR_thigh.stl`、`RR_calf.stl`、`RR_foot.stl`；`cra373_full_new.urdf` 只引用這 5 個檔，其他三條腿參照同樣的檔）。來源腳本在同資料夾（`build_isaacsim_urdf.py`、`view_urdf_slider.py`、`view_urdf_physics.py`）。
- 關節名：`{RR,FR,RL,FL}_{hip,thigh,calf}_joint`（revolute，base_link→hip→thigh→calf），足端 `*_foot_fixed`（fixed）。與 `config/motors.json` 的 `joint_name`（`RR_hip` 等）對得上。
- URDF 內的軸與限位：hip 軸 `0 1 0`，限位 ±1.5708；thigh 軸 `1 0 0`，−1.5708～0.7854；calf 軸 `1 0 0`，±1.0821；effort 60、velocity 209.44。hip 原點：RR (−0.081, −0.005, 0)、FR (−0.081, −0.404, 0)、RL (0.081, −0.005, 0)、FL (0.081, −0.404, 0)（所以車頭朝 −Y，是這份 URDF 自己的座標約定）。
- 網格大小：`base_link.stl` 179685 個三角形（8.7 MB）、`RR_thigh` 42592、`RR_hip` 36196、`RR_calf` 8228、`RR_foot` 752；合計 267453。軟體繪圖前要先減面（建議離線一次做好，結果存另一個資料夾，不改原檔）。
- 還有 STEP 機構圖（`01_機構設計/CRA-373搭配機器狗結構配置_1150715.STEP`，約 140 MB）：**不要複製進 repo**。

**這份 URDF 不能直接當硬體事實：**
- 它是 CAD／模擬用的模型。`CRA_373` 是否就是本專案這台 12 顆 PJI106 的機器狗：`UNKNOWN`，請操作員確認。
- URDF 的限位、軸方向、零位是 CAD／模擬值，**不是**硬體標定值。`config/motors.json` 的 `direction`、`zero_offset` 全部是 null；馬達原始回授 p 與 URDF 關節角的對應 `UNKNOWN`。
- 2026-10-01 手動觀察（FD-only、單次，原始回授、非校準值）：ID 1 往外＝p 減少；ID 2 往前＝p 減少；ID 3 伸＝p 增加；ID 6 收＝p 增加。這些與 URDF 軸符號是否一致 `UNVERIFIED`。
- 所以 3D 畫面若用 `/joint_states` 驅動模型，必須標明「**暫定姿態（PROVISIONAL）**」，沒有對應的關節要顯示為未知，不得自行補值。設計稿要有「對應未驗證」的視覺狀態。

## 4. ROS 介面與行為（新 GUI 要遵守，來源：`docs/PROJECT_PLAN.md`、`can_control/ros2/`）

- Topics：`/joint_states`（只有新鮮回授的已指派關節）、`/motor_status`、`/imu/data`、`/imu/euler`、`/diagnostics`。Services：`/motor/enable`、`/motor/set_command`、`/motor/e_stop`、`/motor/discover`、`/motor/safe_feedback_poll`、`/motor/set_mapping`。命令模式 `DISABLED`／`POSITION`／`VELOCITY`／`RAW_MIT`。
- 命令超過 0.35 秒沒更新：預設（`command_timeout_action=hold`，2026-10-13 起）driver 保持最後位置、不放力；`release` 才失能。見 `docs/PROJECT_PLAN.md`。GUI 要自己以 20 Hz 重送（`can_control/ros2/command_hold.py`）。「Apply」只是一次性命令。
- 每個命令都由 driver 驗證（限位、Kp／Kd／速度／力矩上限、回授新鮮度）；被拒時 service 回覆文字就是原因，GUI 必須原文顯示。`max_torque` 只檢查 τ_ff，Kp×位置誤差不受它限制。
- Enable 之前需要馬達 online（有新鮮回授）：閒置驅動器不主動回授，要先做安全輪詢。急停鎖住時 Enable 一定被擋。
- 2026-10-01 實測踩到的坑（新 GUI 要避免）：`Assign / Save Mapping` 預設值是「取消指派」，誤按會改寫 `config/motors.json`（P-23）；Apply 與 Hold 的差異讓人以為「按了沒動作」（P-24）；Enable 灰掉卻不說原因；Raw MIT 目標欄預設 0.000 離目前位置很遠。
- 安全：軟體急停不是實體急停（要持續標示）；`MOTION` 與 Enable、動作命令只有操作員在自己的終端機／GUI 動作；GUI 不得寫驅動器參數、EEPROM、Set Zero、NMT／SYNC／PDO。

## 5. 還沒有的

- 版面、視覺風格、色彩與字型（操作員的新想法待聽）、3D 呈現技術（VTK／QPainter 投影／另裝 Qt 3D）的選擇與原型、筆電端環境、`gui` 的自動化測試。
