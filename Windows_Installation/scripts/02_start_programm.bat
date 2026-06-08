@echo off
setlocal

cd /d "%~dp0..\.."

if not exist ".venv_windows\Scripts\python.exe" (
    echo Die Umgebung .venv_windows fehlt.
    echo Bitte zuerst Windows_Installation\scripts\01_setup_env.bat ausfuehren.
    pause
    exit /b 1
)

set "PYTHONPATH=%CD%\programm;%CD%\3D-Scan\gui;%PYTHONPATH%"
call ".venv_windows\Scripts\python.exe" "programm\GUI_Fusion_PolygonFirst.py"

if not %errorlevel%==0 (
    echo.
    echo Das Programm wurde mit Fehlercode %errorlevel% beendet.
    pause
)
