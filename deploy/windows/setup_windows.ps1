# Dexmart GUI on Windows 11: prepare WSL2, then install the PC bundle (dexmart-pc-*.run) that sits next to this file.
# Start it with 1_setup.bat. On the Windows side it changes only %USERPROFILE%\.wslconfig
# (an existing file is copied to .wslconfig.bak-<time> first), runs "wsl --update" (uses the internet when there is one) and writes distro.txt next to this file.
# ASCII only: Windows PowerShell 5.1 reads a file without BOM as ANSI.
param([string]$Distro = "", [switch]$SkipInstall)
$env:WSL_UTF8 = "1"   # wsl.exe prints UTF-16 otherwise
$stamp = Get-Date -Format "yyyyMMdd-HHmmss"
$needWsl = "WSL is not installed. Open PowerShell as Administrator and run:  wsl --install --no-distribution   Restart Windows, then start 1_setup.bat again. (Needs internet.)"

function Fail($m) { Write-Host "ERROR: $m" -ForegroundColor Red; exit 1 }
function Step($m) { Write-Host ""; Write-Host "== $m" -ForegroundColor Cyan }

# Set key=value inside [section] of an ini file; other lines stay as they are.
function Set-IniValue($path, $section, $key, $value) {
    $lines = @()
    if (Test-Path -LiteralPath $path) {
        Copy-Item -LiteralPath $path "$path.bak-$stamp" -ErrorAction Stop   # no backup, no rewrite
        $lines = @([IO.File]::ReadAllLines($path))   # UTF-8 (BOM-aware); Get-Content would read ANSI
    }
    $out = New-Object System.Collections.Generic.List[string]
    $inSection = $false; $done = $false
    foreach ($l in $lines) {
        if ($l -match '^\s*\[(.+)\]\s*$') {
            if ($inSection -and -not $done) { $out.Add("$key=$value"); $done = $true }
            $inSection = ($Matches[1].Trim() -ieq $section)
        } elseif ($inSection -and $l -match ('^\s*' + [regex]::Escape($key) + '\s*=')) {
            if (-not $done) { $out.Add("$key=$value"); $done = $true }
            continue
        }
        $out.Add($l)
    }
    if (-not $done) { if (-not $inSection) { $out.Add("[$section]") }; $out.Add("$key=$value") }
    [IO.File]::WriteAllLines($path, $out, (New-Object Text.UTF8Encoding($false)))
    Write-Host "$path : [$section] $key=$value"
}

Step "1/6 Windows version"
$build = [Environment]::OSVersion.Version.Build
if ($build -lt 22621) { Fail "Windows 11 22H2 or newer is needed (build 22621 or higher). This PC is build $build." }
Write-Host "build $build"
$run = Get-ChildItem -LiteralPath $PSScriptRoot -Filter "dexmart-pc-*.run" | Sort-Object LastWriteTime | Select-Object -Last 1
if (-not $run -and -not $SkipInstall) { Fail "No dexmart-pc-*.run file next to this script. Put it in $PSScriptRoot and start 1_setup.bat again." }

Step "2/6 WSL"
if (-not (Get-Command wsl.exe -ErrorAction SilentlyContinue)) { Fail $needWsl }
cmd.exe /c "wsl.exe --status >nul 2>&1"
if ($LASTEXITCODE -ne 0) { Fail $needWsl }
wsl.exe --update
if ($LASTEXITCODE -ne 0) { Write-Host "WARNING: 'wsl --update' failed (no internet?). Going on with the installed WSL version." -ForegroundColor Yellow }

Step "3/6 Ubuntu 22.04"
if (-not $Distro) {
    $names = @(wsl.exe -l -q) | ForEach-Object { "$_".Trim() } | Where-Object { $_ -match '^[A-Za-z0-9._-]+$' }
    foreach ($n in $names) {
        $hits = cmd.exe /c "wsl.exe -d $n -- grep -c 22.04 /etc/os-release 2>nul"
        if ("$hits".Trim() -match '^[1-9]') { $Distro = $n; break }
    }
}
if (-not $Distro) { Fail "No Ubuntu 22.04 found in WSL. In PowerShell run:  wsl --install -d Ubuntu-22.04   (needs internet). Create the user name and password it asks for, close that window, then start 1_setup.bat again." }
$uid = wsl.exe -d $Distro -- id -u
if ("$uid".Trim() -eq "0") { Fail "The default user of '$Distro' is root. Create a normal user in it first (adduser <name>; usermod -aG sudo <name>; then  ubuntu2204 config --default-user <name>)." }
Write-Host "using WSL distribution: $Distro"

Step "4/6 WSL settings"
Set-IniValue (Join-Path $env:USERPROFILE ".wslconfig")  "wsl2" "networkingMode" "mirrored"          # same LAN address as Windows: the GUI finds the IPC

Step "5/6 restart WSL"
Write-Host "All open WSL / Ubuntu windows will close."
Read-Host "Press Enter to go on"
wsl.exe --shutdown
Start-Sleep -Seconds 3
$mode = wsl.exe -d $Distro -- wslinfo --networking-mode
if ("$mode".Trim() -ne "mirrored") { Fail "WSL networking mode is '$mode', not 'mirrored': this WSL version is too old or .wslconfig was not applied. Connect to the internet, run  wsl --update  in PowerShell, then start 1_setup.bat again." }
Write-Host "networking mode: mirrored"

Step "6/6 install the Dexmart PC bundle inside $Distro"
Set-Content -LiteralPath (Join-Path $PSScriptRoot "distro.txt") -Value $Distro -Encoding ASCII
if ($SkipInstall) { Write-Host "skipped (-SkipInstall)" }
else {
    Write-Host "running $($run.Name): it asks for the Ubuntu (sudo) password first, then whether to continue (y). No internet is used."
    wsl.exe -d $Distro --cd "$PSScriptRoot" -- bash "./$($run.Name)"
    if ($LASTEXITCODE -ne 0) { Fail "The installer ended with code $LASTEXITCODE. Read the lines above; the report is ~/robot_dog/INSTALL_REPORT.txt inside Ubuntu." }
}

Write-Host ""
Write-Host "DONE. Start the GUI with 2_start_gui.bat (needs the IPC on the same network) or 3_start_gui_mock.bat (simulated robot)." -ForegroundColor Green
Write-Host "If no window shows but a penguin icon appears in the taskbar: click the penguin, then press Win + Up."
