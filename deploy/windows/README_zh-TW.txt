DEXMART 操作介面：Windows 11 安裝（透過 WSL2）
================================================

這個資料夾裡有：
  1_setup.bat              第一次安裝用，只要執行一次
  2_start_gui.bat          啟動操作介面（連到 IPC 上的 driver）
  3_start_gui_mock.bat     啟動操作介面（模擬機器狗，不需要 IPC）
  setup_windows.ps1        1_setup.bat 實際執行的內容
  dexmart-pc-<版本>.run    離線安裝包（套件都在裡面）
  dexmart-pc-<版本>.run.sha256
                           檔案檢查碼（選用；在 Ubuntu 裡執行
                           sha256sum -c dexmart-pc-*.run.sha256）
  1_setup.bat 執行後會在這個資料夾多一個 distro.txt（記錄使用的 Ubuntu 名稱，
  2_start_gui.bat 會讀它），不要刪。

需求
  - Windows 11 22H2 以上
  - 磁碟 5 GB 以上

步驟
  一、（只有第一次，需要網路）安裝 WSL 與 Ubuntu 22.04。
      用「系統管理員身分」開 PowerShell，執行：
          wsl --install -d Ubuntu-22.04
      依指示重新開機。開機後 Ubuntu 視窗會要你設定帳號和密碼，
      這組密碼之後安裝時會用到。設定完把視窗關掉。

  二、整個資料夾複製到電腦上，例如 C:\dexmart（不要直接在隨身碟上執行，
      也不要放在 OneDrive 同步的資料夾），
      點兩下 1_setup.bat。它會：
        1. 檢查 Windows 版本、WSL、Ubuntu 22.04，並更新 WSL（有網路時）
        2. 在 WSL 設定檔 %USERPROFILE%\.wslconfig 寫入 networkingMode=mirrored
           （讓 Ubuntu 和 Windows 共用區網位址；原有的檔案會先備份）
        3. 重新啟動 WSL（會關掉所有開著的 Ubuntu 視窗）
        4. 在 Ubuntu 裡執行離線安裝包。過程會先問 Ubuntu 密碼
           （輸入時不顯示字元），再問是否繼續（輸入 y）。這一步不需要網路。
      最後看到 RESULT: PASS 和 DONE 才算成功。

  三、點兩下 3_start_gui_mock.bat，確認操作介面視窗會出現。
      要連 IPC 時用 2_start_gui.bat：電腦和 IPC 要在同一個網路。

常見狀況
  - 視窗沒出現，工作列多一個企鵝圖示：點一下企鵝，再按 Win + ↑。
  - 工作列的企鵝是 WSL 的預設圖示，不是錯誤。
  - 2_start_gui.bat 開了但畫面沒有資料：IPC 是否開機、是否同一個網路、
    兩邊的 ROS_DOMAIN_ID 是否相同（預設 78）。詳見說明書第 9 節。
  - 要還原 WSL 設定：刪掉 .wslconfig 裡的 networkingMode 那一行（或用 .bak-<時間> 的備份蓋回去），
    再執行 wsl --shutdown。

操作方式見交付資料夾的 1_四足控制軟體/manual/USER_MANUAL_zh-TW.md；用這個安裝包
安裝後，Ubuntu 裡的 ~/robot_dog/docs/manual/ 內是同一份。
2026-10-18 之前安裝的 IPC（包括交付時的 IPC）上，~/robot_dog/docs/manual/ 是舊版
說明書：其中送訊模式的敘述（交付時為 FD_ONLY）不正確，交付的 IPC 是 MOTION（可以
送出力命令）。以交付資料夾的說明書為準。
