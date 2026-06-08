# KIRI Engine – E-Mail-Download-Automation

Dieses Programm überwacht automatisch das web.de-Postfach auf Mails von KIRI Engine (3D-Scans), klickt den Download-Link heraus und speichert die ZIP-Dateien lokal. Außerdem werden die Downloads in eine Excel-Tabelle eingetragen.

## Projektstruktur

```
email_download_automation/
├── main.py                  # Einstiegspunkt, Hauptschleife
├── config.yaml              # Alle Einstellungen (Passwort, Pfade, etc.)
├── requirements.txt         # Python-Abhängigkeiten
├── modules/
│   ├── mail_reader.py       # IMAP-Verbindung, Mails lesen
│   ├── link_extractor.py    # "Get your 3D file"-Link aus Mail extrahieren
│   ├── browser_downloader.py# Playwright: Download-Button auf kiriengine.app klicken
│   ├── file_manager.py      # Datei umbenennen, verschieben (downloads/processed/)
│   ├── excel_sync.py        # Excel-Tabelle aktualisieren
│   └── logger.py            # SQLite-DB: verarbeitete Mail-UIDs tracken
├── data/
│   └── automation.db        # SQLite-Datenbank (wird automatisch erstellt)
├── downloads/
│   ├── raw/                 # Temporärer Download-Ordner
│   └── processed/           # Fertige ZIP-Dateien landen hier
└── errors/
    └── screenshots/         # Screenshots bei Fehlern (Playwright)
```

## Installation (Windows)

### 1. Python installieren
Python 3.11 oder neuer von [python.org](https://www.python.org/downloads/) herunterladen und installieren.
**Wichtig:** Bei der Installation "Add Python to PATH" anhaken.

### 2. Abhängigkeiten installieren
Ins Projektverzeichnis navigieren und ausführen:
```
pip install -r requirements.txt
```

### 3. Playwright-Browser installieren
```
playwright install chromium
```

### 4. config.yaml anpassen
Die Datei `config.yaml` öffnen und folgendes eintragen:

- `email.username` – web.de-Adresse (jonah.hoeke@web.de)
- `email.password` – web.de-Passwort
- `excel.path` – **Windows-Pfad** zur Excel-Datei, z.B.:
  ```
  C:\Users\Jonah\Desktop\kattfix-test\ÜbersichtTest.xlsx
  ```
  (Achtung: auf Mac war das ein `/Users/...`-Pfad, auf Windows muss das angepasst werden)

## Programm starten

```
python main.py
```

Das Programm läuft in einer Endlosschleife und prüft alle 2 Stunden die Mails.
Mit `Strg+C` beenden.

## Wie es funktioniert

1. Verbindet sich per IMAP mit imap.web.de (Port 993)
2. Sucht Mails von `do-not-reply@kiriengine.app` der letzten 2 Tage
3. Prüft anhand der SQLite-DB ob die Mail schon verarbeitet wurde
4. Extrahiert den "Get your 3D file"-Link aus der Mail
5. Öffnet den Link mit Playwright (headless Chromium)
6. Klickt den "Download"-Button auf kiriengine.app
7. Speichert die ZIP als `{counter}_{Projektname}_{Datum}.zip` in `downloads/processed/`
8. Trägt den Download in die Excel-Tabelle ein
9. Markiert die Mail-UID in der SQLite-DB als erledigt

## Häufige Probleme

- **Playwright-Fehler beim Start:** `playwright install chromium` nochmal ausführen
- **Excel-Datei nicht gefunden:** Pfad in `config.yaml` unter `excel.path` prüfen (Windows-Pfad mit `\` oder `/`)
- **IMAP-Fehler:** Passwort in `config.yaml` prüfen; bei web.de ggf. IMAP in den Mail-Einstellungen aktivieren
- **Fehler-Screenshots:** Im Ordner `errors/screenshots/` nachschauen was schiefgelaufen ist
