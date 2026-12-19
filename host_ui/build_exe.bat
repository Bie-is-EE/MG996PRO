@echo off
setlocal EnableExtensions
cd /d "%~dp0"

echo ============================================================
echo  Build Windows EXE
echo ============================================================

where py >nul 2>nul
if not errorlevel 1 (
    set "PY=py -3"
) else (
    set "PY=python"
)

%PY% --version >nul 2>nul
if errorlevel 1 (
    echo [ERROR] Python 3 not found in PATH.
    echo Install Python 3.9+ from https://www.python.org/downloads/ and enable "Add python.exe to PATH".
    pause
    exit /b 1
)

if not exist ".venv-build\Scripts\python.exe" (
    echo [1/3] Creating build virtual environment...
    %PY% -m venv .venv-build
    if errorlevel 1 (
        echo [ERROR] Failed to create virtual environment.
        pause
        exit /b 1
    )
)

set "VPY=.venv-build\Scripts\python.exe"
echo [2/3] Installing pyserial and PyInstaller...
"%VPY%" -m pip install --upgrade pip
"%VPY%" -m pip install -r requirements-build.txt
if errorlevel 1 (
    echo [ERROR] Dependency installation failed.
    echo If your network is slow, configure a mirror:
    echo   "%VPY%" -m pip config set global.index-url https://pypi.tuna.tsinghua.edu.cn/simple
    pause
    exit /b 1
)

echo [3/3] Building Windows executable...
set "SPEC="
for %%f in (*.spec) do set "SPEC=%%f"
if not defined SPEC (
    echo [ERROR] PyInstaller spec file not found.
    pause
    exit /b 1
)
"%VPY%" -m PyInstaller --noconfirm --clean --distpath dist --workpath build "%SPEC%"
if errorlevel 1 (
    echo [ERROR] PyInstaller build failed.
    pause
    exit /b 1
)

echo.
echo Build finished. Output:
for %%f in (dist\*.exe) do echo   %%~ff
echo Copy this single exe to any Windows machine; no Python installation is required.
if /I not "%CI%"=="1" pause
endlocal
