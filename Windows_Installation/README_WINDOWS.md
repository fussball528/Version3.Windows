# Windows-Installation

Dieser Ordner enthaelt die Dateien, um `programm/GUI_Fusion_PolygonFirst.py` auf Windows einzurichten.

## Ordnerstruktur

- `scripts/01_setup_env.bat`: erstellt eine Python-Umgebung und installiert die Pakete.
- `scripts/02_start_programm.bat`: startet das Programm aus der Python-Umgebung.
- `scripts/03_build_exe.bat`: baut optional eine Windows-EXE mit PyInstaller.
- `pyinstaller/GUI_Fusion_PolygonFirst.spec`: Build-Konfiguration fuer PyInstaller.
- `requirements_windows.txt`: Python-Pakete fuer Windows.

## Vorbereitung auf Windows

1. Den kompletten Projektordner auf den Windows-PC kopieren.
2. Python 3.11 installieren und beim Installer `Add python.exe to PATH` aktivieren.
3. Optional fuer FEM-Berechnung: CalculiX installieren, sodass `ccx.exe` im PATH liegt oder unter `C:\CalculiX\bin\ccx.exe`.

## Installation

Im Explorer diesen Ordner oeffnen:

```bat
Windows_Installation\scripts\01_setup_env.bat
```

Das Skript erstellt im Projektordner den Unterordner `.venv_windows`.

## Start

Danach starten mit:

```bat
Windows_Installation\scripts\02_start_programm.bat
```

## EXE bauen

Wenn das Programm vorher ueber `02_start_programm.bat` funktioniert, kann eine EXE gebaut werden:

```bat
Windows_Installation\scripts\03_build_exe.bat
```

Die EXE liegt danach in:

```text
dist\GUI_Fusion_PolygonFirst\GUI_Fusion_PolygonFirst.exe
```

Hinweis: Der EXE-Build ist groesser, weil Pakete wie `cadquery`, `matplotlib`, `gmsh` und `meshio` viele Dateien mitbringen.
