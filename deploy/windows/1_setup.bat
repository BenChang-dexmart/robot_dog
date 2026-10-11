@echo off
rem Dexmart GUI on Windows 11: one-time setup (WSL settings + offline install). See README_zh-TW.txt.
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0setup_windows.ps1" %*
pause
