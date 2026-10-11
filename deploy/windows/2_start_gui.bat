@echo off
rem Start the Dexmart GUI inside WSL as a client of the driver on the IPC. Extra arguments go to dexmart_gui.sh.
set DISTRO=Ubuntu-22.04
if exist "%~dp0distro.txt" set /p DISTRO=<"%~dp0distro.txt"
wsl.exe -d %DISTRO% -- bash -lc "exec ~/robot_dog/deploy/pc/dexmart_gui.sh %*"
if errorlevel 1 pause
