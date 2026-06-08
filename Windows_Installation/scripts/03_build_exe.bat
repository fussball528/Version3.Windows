@echo off
setlocal

cd /d "%~dp0..\.."

if not exist ".venv_windows\Scripts\python.exe" (
    echo Die Umgebung .venv_windows fehlt.
    echo Bitte zuerst Windows_Installation\scripts\01_setup_env.bat ausfuehren.
    pause
    exit /b 1
)

echo Baue EXE mit PyInstaller...
call ".venv_windows\Scripts\python.exe" -m PyInstaller --clean --noconfirm "Windows_Installation\pyinstaller\GUI_Fusion_PolygonFirst.spec"

if not %errorlevel%==0 (
    echo.
    echo EXE-Build fehlgeschlagen. Pruefe die Fehlermeldung oben.
    pause
    exit /b 1
)

echo.
echo Fertig:
echo dist\GUI_Fusion_PolygonFirst\GUI_Fusion_PolygonFirst.exe
pause
