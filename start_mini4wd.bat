@echo off
setlocal
cd /d "%~dp0"

if not exist ".venv\Scripts\python.exe" (
    echo [ERROR] .venv\Scripts\python.exe not found.
    echo Please run setup_env.bat (or follow manual setup in README.md) first.
    pause
    exit /b 1
)

echo [mini4dSim] Starting Genesis Mini 4WD server (3D Viewer on 127.0.0.1:5556)...
.venv\Scripts\python.exe scripts\run_mini4wd_server.py --viewer --port 5556 %*
pause
