@echo off
setlocal
cd /d "%~dp0"
set "PYTHONUTF8=1"
set "PYTHONIOENCODING=utf-8"
echo ========================================================
echo  Starting Serial Monitor (115200 baud) - Ctrl+C to Exit
echo ========================================================
if exist "%~dp0.venv\Scripts\platformio.exe" (
    "%~dp0.venv\Scripts\platformio.exe" device monitor -b 115200
) else (
    python -m platformio device monitor -b 115200
)
