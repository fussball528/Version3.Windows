@echo off
setlocal

cd /d "%~dp0..\.."

echo [1/4] Pruefe Python...
py -3.11 --version >nul 2>&1
if %errorlevel%==0 (
    set "PYTHON_CMD=py -3.11"
) else (
    python --version >nul 2>&1
    if not %errorlevel%==0 (
        echo Python wurde nicht gefunden. Bitte Python 3.11 installieren und PATH aktivieren.
        pause
        exit /b 1
    )
    set "PYTHON_CMD=python"
)

echo [2/4] Erstelle virtuelle Umgebung .venv_windows...
%PYTHON_CMD% -m venv .venv_windows
if not %errorlevel%==0 (
    echo Virtuelle Umgebung konnte nicht erstellt werden.
    pause
    exit /b 1
)

echo [3/4] Aktualisiere pip...
call ".venv_windows\Scripts\python.exe" -m pip install --upgrade pip setuptools wheel
if not %errorlevel%==0 (
    echo pip konnte nicht aktualisiert werden.
    pause
    exit /b 1
)

echo [4/4] Installiere Anforderungen...
call ".venv_windows\Scripts\python.exe" -m pip install -r "Windows_Installation\requirements_windows.txt"
if not %errorlevel%==0 (
    echo Installation fehlgeschlagen. Pruefe die Fehlermeldung oben.
    pause
    exit /b 1
)

echo.
echo Fertig. Starten mit: Windows_Installation\scripts\02_start_programm.bat
pause
