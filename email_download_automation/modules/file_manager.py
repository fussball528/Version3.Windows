import re
import shutil
from datetime import datetime
from pathlib import Path


class FileManager:
    def __init__(self, processed_folder: str):
        self.processed_folder = Path(processed_folder)
        self.processed_folder.mkdir(parents=True, exist_ok=True)

    def _sanitize(self, name: str) -> str:
        """Entfernt Zeichen, die in Dateinamen nicht erlaubt sind."""
        clean = re.sub(r'[^\w\-]', '_', name)
        return clean.strip('_') or "Projekt"

    def rename_and_move(self, source_path: str, counter: int, project_name: str) -> str:
        """
        Benennt die Datei nach Schema {counter}_{Projektname}_{Datum}.zip um
        und verschiebt sie in den processed-Ordner.
        Gibt den finalen Dateipfad zurück.
        """
        date_str = datetime.now().strftime("%Y-%m-%d")
        safe_name = self._sanitize(project_name)
        new_name = f"{counter}_{safe_name}_{date_str}.zip"
        dest = self.processed_folder / new_name

        # Falls eine Datei mit dem Namen bereits existiert, Suffix anhängen
        if dest.exists():
            stem = dest.stem
            dest = self.processed_folder / f"{stem}_1.zip"

        shutil.move(source_path, str(dest))
        return str(dest)
