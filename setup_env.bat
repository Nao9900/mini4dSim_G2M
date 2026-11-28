@echo off
setlocal
cd /d "%~dp0"

where uv >nul 2>&1
if errorlevel 1 (
    echo [ERROR] uv is not installed or not on PATH.
    echo Please run the following command in PowerShell first:
    echo   powershell -ExecutionPolicy ByPass -c "irm https://astral.sh/uv/install.ps1 | iex"
    echo Then restart your terminal and run setup_env.bat again.
    echo For manual installation without this script, see README.md.
    if not "%MINI4DSIM_NO_PAUSE%"=="1" pause
    exit /b 1
)

set "TARGET=%~1"
if "%TARGET%"=="" goto :autodetect
if /i "%TARGET%"=="cpu" goto :sync
if /i "%TARGET%"=="cu126" goto :sync
if /i "%TARGET%"=="cu128" goto :sync
echo [ERROR] Invalid target "%TARGET%". Expected: cpu, cu126, or cu128.
if not "%MINI4DSIM_NO_PAUSE%"=="1" pause
exit /b 1

:autodetect
set "TARGET=cpu"
for /f "usebackq tokens=1,2 delims=|" %%a in (`powershell -NoProfile -Command "$out = & nvidia-smi --query-gpu=name,driver_version --format=csv,noheader 2>$null; if (-not $out) { 'cpu|No NVIDIA GPU detected' } else { $p = (($out | Select-Object -First 1).Trim()) -split ','; $name = $p[0].Trim(); $drv = $p[1].Trim(); $maj = 0; if ($drv -match '^(\d+)') { $maj = [int]$Matches[1] }; if ($name -match 'RTX\s*50' -or $maj -ge 570) { 'cu128|' + $name + ' (Driver ' + $drv + ')' } elseif ($maj -ge 560) { 'cu126|' + $name + ' (Driver ' + $drv + ')' } else { 'cpu|' + $name + ' (Driver ' + $drv + ' - older than 560, using CPU)' } }"`) do (
    set "TARGET=%%a"
    echo [mini4dSim] Detected GPU: %%b
)

:sync
echo [mini4dSim] Installing Python 3.12 + Genesis with PyTorch profile: %TARGET%
uv sync --extra %TARGET%
if errorlevel 1 (
    echo [ERROR] uv sync --extra %TARGET% failed.
    echo Please check README.md for manual installation steps.
    if not "%MINI4DSIM_NO_PAUSE%"=="1" pause
    exit /b 1
)

echo [mini4dSim] Setup complete! (profile: %TARGET%)
if not "%MINI4DSIM_NO_PAUSE%"=="1" pause
