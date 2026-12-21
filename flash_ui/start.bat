@echo off
setlocal
cd /d "%~dp0.."
set "PORT=%~1"
if "%PORT%"=="" set "PORT=8082"

python -c "import serial" >nul 2>nul
if errorlevel 1 (
    echo 缺少 pyserial，请先执行: python -m pip install -r flash_ui\requirements.txt
    pause
    exit /b 1
)

python flash_ui\flash_server.py --port %PORT%
endlocal
