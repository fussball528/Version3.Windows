# GUI Fusion PolygonFirst – Kattfix Schloss-Pipeline

Tkinter-GUI für die Polygon-First-Pipeline zur Erzeugung offener Schloss-Konturen für Kattfix-Rahmen. Die GUI lädt ein Rahmen-DXF, erstellt daraus ein offenes Polygon-Schloss (Achse/Seite wählbar), ruft optional FEM/CalculiX zum Biegenachweis auf und zeigt eine PNG-Vorschau.

## Dateien im programm/-Ordner

| Datei | Funktion |
|---|---|
| `GUI_Fusion_PolygonFirst.py` | Haupt-GUI, Einstiegspunkt |
| `rahmenpolygon.py` | Erstellt das offene Polygon-Schloss aus dem Rahmen-DXF |
| `Rahmen_offen_geschlossen.py` | Erzeugt offene/geschlossene DXF-Konturen |
| `Fertigungsdatei_erstellen.py` | Erstellt Fertigungsdateien (PDF, TXT) |
| `rahmenvergleich.py` | Vergleicht Schloss mit Referenzrahmen |
| `rahmenvergleich_schloss_top5.py` | Top-5-Rahmenvergleich für Schlossauswahl |
| `tests/femtest.py` | FEM-Berechnungsmodul (CalculiX-Wrapper) |
| `tests/beam_close_model.py` | Balken-Schließmodell |

## Installation auf Windows

### 1. Python 3.11 installieren
Von [python.org](https://www.python.org/downloads/) herunterladen.
**Wichtig:** "Add python.exe to PATH" beim Installer anhaken.

### 2. Setup-Skript ausführen
Im Explorer den Projektordner öffnen und doppelklicken:
```
Windows_Installation\scripts\01_setup_env.bat
```
Das Skript erstellt `.venv_windows` und installiert alle Pakete aus `Windows_Installation\requirements_windows.txt`.

### 3. Programm starten
```
Windows_Installation\scripts\02_start_programm.bat
```
Das Skript setzt automatisch `PYTHONPATH` auf `programm/` und `3D-Scan/gui/` und startet die GUI.

### Optional: CalculiX für FEM installieren
Für die Biege-Simulation wird CalculiX (ccx) benötigt.
- Download: [calculix.de](http://www.calculix.de) oder CalculiX-Win-Binaries suchen
- `ccx.exe` entweder in `C:\CalculiX\bin\ccx.exe` ablegen **oder** den Ordner mit `ccx.exe` zu PATH hinzufügen
- Alternativ Umgebungsvariable setzen: `CCX_PATH=C:\pfad\zu\ccx.exe`
- Ohne CalculiX läuft die GUI trotzdem, nur die FEM-Vorschau ist nicht verfügbar

## Python-Abhängigkeiten

```
numpy, matplotlib, pillow, ezdxf, shapely, cadquery, meshio, customtkinter, CTkMessagebox, opencv-python, scipy
```

Alle in `Windows_Installation\requirements_windows.txt` eingetragen.

## Wichtig: PYTHONPATH

Das Programm importiert lokale Module (`rahmenpolygon`, `Rahmen_offen_geschlossen`, etc.) direkt ohne Paketpfad. Der `programm/`-Ordner muss im `PYTHONPATH` sein. Das `02_start_programm.bat` erledigt das automatisch.

Manuell starten (aus dem Projektordner-Root):
```bat
set PYTHONPATH=%CD%\programm;%CD%\3D-Scan\gui
.venv_windows\Scripts\python.exe programm\GUI_Fusion_PolygonFirst.py
```

## Ausgabe-Ordner

Alle Ergebnisse landen in `GUI/GUI_Fusion_PolygonFirst/` (relativ zum Projektordner-Root):
- `DXF/open/` – offene Schloss-DXF
- `DXF/closed/` – geschlossene Kontur
- `PNG/` – Vorschau-Bilder
- `Fertigung/` – Fertigungsdateien (PDF, TXT)
- `FEM/` – CalculiX-Ergebnisse

## Häufige Probleme

- **ModuleNotFoundError beim Start:** PYTHONPATH fehlt → `02_start_programm.bat` verwenden, nicht direkt `python GUI_Fusion_PolygonFirst.py`
- **cadquery lässt sich nicht installieren:** `pip install cadquery` separat versuchen; cadquery braucht manchmal `conda` statt pip
- **CalculiX nicht gefunden:** `ccx.exe` in `C:\CalculiX\bin\` ablegen oder `CCX_PATH` Umgebungsvariable setzen
- **Fehler-Screenshots:** Im Ordner `errors/screenshots/` nachschauen
