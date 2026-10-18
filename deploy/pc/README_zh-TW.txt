DEXMART 操作介面：Linux 電腦安裝（Ubuntu）
==========================================

這個資料夾裡有：
  dexmart-pc-<版本>.run        離線安裝包（套件都在裡面）
  dexmart-pc-<版本>.run.sha256 檔案檢查碼（選用）：
                               sha256sum -c dexmart-pc-*.run.sha256
  README_zh-TW.txt             本說明

需求
  - Ubuntu 22.04：離線安裝，不需要網路。
  - Ubuntu 24.04、26.04：同一個安裝包，但需要網路；若還沒有 ROS 2 的套件來源，
    安裝程式會先問，才會新增它。
  - x86_64（一般 PC）；磁碟 5 GB 以上（複製安裝包之前的可用空間）。
  - 其他版本：安裝程式會停止並說明原因，不會改動系統。

步驟
  一、整個資料夾複製到電腦上（例如 ~/下載）。
  二、在這個資料夾開啟終端機，執行：
          bash dexmart-pc-*.run
      安裝程式會先要求輸入你的登入密碼（輸入時不顯示字元），
      再問是否安裝系統套件（輸入 y 繼續）。
      最後看到 RESULT: PASS 才算成功。

啟動
  - 應用程式選單（搜尋 Dexmart）與桌面會出現兩個啟動圖示：
      中文介面顯示「Dexmart 操作介面」「Dexmart 操作介面（模擬）」
      英文介面顯示 "Dexmart GUI" / "Dexmart GUI (mock)"
      「Dexmart 操作介面」          連到 IPC 上的 driver
      「Dexmart 操作介面（模擬）」  模擬機器狗，不需要 IPC，不會送出任何 CAN 訊號
      找不到桌面資料夾時，只會建立應用程式選單的項目。
  - 第一次在 GNOME 點圖示時，可能要在圖示上按右鍵 →「允許啟動」。
  - 或在終端機執行（軟體安裝在 ~/robot_dog）：
          ~/robot_dog/deploy/pc/dexmart_gui.sh
      要模擬時加上 --mock：
          ~/robot_dog/deploy/pc/dexmart_gui.sh --mock

常見狀況
  - 操作介面開了但沒有資料：IPC 是否開機、電腦和 IPC 是否在同一個網路、
    兩邊的 ROS_DOMAIN_ID 是否相同（預設 78）。詳見說明書第 9 節。
  - 說明書：交付資料夾的 1_四足控制軟體/manual/USER_MANUAL_zh-TW.md；
    用這個安裝包安裝後，~/robot_dog/docs/manual/ 內的是同一份。
  - 2026-10-18 之前安裝的 IPC（包括交付時的 IPC）上，~/robot_dog/docs/manual/
    是舊版說明書：其中送訊模式的敘述（交付時為 FD_ONLY）不正確，交付的 IPC
    是 MOTION（可以送出力命令）。以交付資料夾的說明書為準。
