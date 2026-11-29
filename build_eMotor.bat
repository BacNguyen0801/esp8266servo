@echo off
setlocal
cd /d "%~dp0"

set "APP_NAME=eMotor"
set "EXE_PATH=dist\%APP_NAME%.exe"

echo Building %APP_NAME%...
set "PYTHON_CMD="
where py.exe >nul 2>nul
if not errorlevel 1 (
    py -3 -c "import sys" >nul 2>nul
    if not errorlevel 1 set "PYTHON_CMD=py -3"
)
if not defined PYTHON_CMD (
    where python.exe >nul 2>nul
    if not errorlevel 1 set "PYTHON_CMD=python"
)
if not defined PYTHON_CMD (
    echo ERROR: Python not found. Install Python and enable "Add Python to PATH".
    exit /b 1
)

%PYTHON_CMD% -c "import PyInstaller, PyQt5.QtWidgets, PyQt5.QtSerialPort, serial" >nul 2>nul
if errorlevel 1 (
    echo ERROR: Required build packages are missing from the selected Python.
    echo Install them with:
    echo %PYTHON_CMD% -m pip install pyinstaller PyQt5 pyserial
    exit /b 1
)

if exist "%EXE_PATH%" del /f /q "%EXE_PATH%"

%PYTHON_CMD% -m PyInstaller ^
    --onefile ^
    --noupx ^
    --clean ^
    --collect-all PyQt5 ^
    --collect-all serial ^
    --hidden-import PyQt5.QtSerialPort ^
    --exclude-module tkinter ^
    --exclude-module numpy ^
    --name %APP_NAME% ^
    tools\pyUI.py
if errorlevel 1 (
    echo.
    echo Build failed. Review the PyInstaller errors above.
    exit /b 1
)
if not exist "%EXE_PATH%" (
    echo.
    echo Build failed: expected output "%EXE_PATH%" was not created.
    exit /b 1
)
