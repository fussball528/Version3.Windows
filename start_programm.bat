@echo off
setlocal

cd /d "%~dp0"

set "PYTHON_EXE=D:\pipe\Windows_Projektordner_20260517 2\Windows_Projektordner_20260517\.venv_windows\Scripts\python.exe"
set "PYTHONPATH=%CD%\programm;%CD%\3D-Scan\gui;%PYTHONPATH%"
set "POLYGONFIRST_OUTPUT_ROOT=%CD%\GUI\GUI_Fusion_PolygonFirst"
set "TMP=%CD%\tmp"
set "TEMP=%CD%\tmp"

if not exist "%PYTHON_EXE%" (
    echo FEHLER: Die funktionierende Python-Umgebung wurde nicht gefunden:
    echo %PYTHON_EXE%
    pause
    exit /b 1
)

if not exist "%TMP%" mkdir "%TMP%"
if not exist "%POLYGONFIRST_OUTPUT_ROOT%" mkdir "%POLYGONFIRST_OUTPUT_ROOT%"

echo Starte Version 3 Fusion...
echo Projekt:  %CD%
echo Ausgabe:  %POLYGONFIRST_OUTPUT_ROOT%
echo Python:   %PYTHON_EXE%
echo.

"%PYTHON_EXE%" "programm\GUI_Fusion_PolygonFirst.py"

if not %errorlevel%==0 (
    echo.
    echo Programm wurde mit Fehlercode %errorlevel% beendet.
    pause
)
