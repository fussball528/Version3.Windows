import sqlite3
from datetime import datetime
from pathlib import Path


class Logger:
    def __init__(self, db_path: str, screenshot_folder: str, start_counter: int = 250):
        self.db_path = db_path
        self.screenshot_folder = Path(screenshot_folder)
        self.screenshot_folder.mkdir(parents=True, exist_ok=True)
        Path(db_path).parent.mkdir(parents=True, exist_ok=True)
        self._init_db(start_counter)

    def _init_db(self, start_counter: int):
        with sqlite3.connect(self.db_path) as conn:
            conn.execute("""
                CREATE TABLE IF NOT EXISTS processed_mails (
                    id            INTEGER PRIMARY KEY AUTOINCREMENT,
                    mail_uid      TEXT UNIQUE NOT NULL,
                    number        INTEGER,
                    project_name  TEXT,
                    filename      TEXT,
                    download_url  TEXT,
                    status        TEXT,
                    excel_synced  INTEGER NOT NULL DEFAULT 0,
                    processed_at  TEXT,
                    error_message TEXT
                )
            """)
            conn.execute("""
                CREATE TABLE IF NOT EXISTS counter (
                    id    INTEGER PRIMARY KEY,
                    value INTEGER NOT NULL
                )
            """)
            # Zähler nur beim ersten Start initialisieren
            conn.execute(
                "INSERT OR IGNORE INTO counter (id, value) VALUES (1, ?)",
                (start_counter,)
            )
            self._ensure_column(conn, "processed_mails", "number", "INTEGER")
            self._ensure_column(conn, "processed_mails", "excel_synced", "INTEGER NOT NULL DEFAULT 0")
            conn.commit()

    def _ensure_column(self, conn, table_name: str, column_name: str, column_def: str) -> None:
        columns = {
            row[1]
            for row in conn.execute(f"PRAGMA table_info({table_name})").fetchall()
        }
        if column_name not in columns:
            conn.execute(f"ALTER TABLE {table_name} ADD COLUMN {column_name} {column_def}")

    def is_processed(self, mail_uid: str) -> bool:
        """Gibt True zurück nur wenn der Download erfolgreich war (nicht bei Fehlern)."""
        with sqlite3.connect(self.db_path) as conn:
            row = conn.execute(
                "SELECT id FROM processed_mails WHERE mail_uid = ? AND status = 'success'",
                (mail_uid,)
            ).fetchone()
        return row is not None

    def reserve_next_counter(self, excel_next_number: int | None = None) -> int:
        """
        Reserviert die naechste Nummer atomar in SQLite.
        Wenn Excel weiter ist, wird der lokale Zaehler vor der Reservierung nachgezogen.
        """
        with sqlite3.connect(self.db_path) as conn:
            conn.execute("BEGIN IMMEDIATE")
            value = conn.execute("SELECT value FROM counter WHERE id = 1").fetchone()[0]
            if excel_next_number is not None:
                value = max(value, excel_next_number)

            conn.execute("UPDATE counter SET value = ? WHERE id = 1", (value + 1,))
            conn.commit()
        return value

    def get_next_counter(self) -> int:
        return self.reserve_next_counter()

    def log_success(
        self,
        mail_uid: str,
        project_name: str,
        filename: str,
        download_url: str,
        number: int | None = None,
        excel_synced: bool = False,
    ):
        with sqlite3.connect(self.db_path) as conn:
            conn.execute("""
                INSERT OR REPLACE INTO processed_mails
                    (mail_uid, number, project_name, filename, download_url, status, excel_synced, processed_at)
                VALUES (?, ?, ?, ?, ?, 'success', ?, ?)
            """, (
                mail_uid,
                number,
                project_name,
                filename,
                download_url,
                1 if excel_synced else 0,
                datetime.now().isoformat(),
            ))
            conn.commit()
        print(f"[OK]    {filename} erfolgreich gespeichert.")

    def mark_excel_synced(self, mail_uid: str) -> None:
        with sqlite3.connect(self.db_path) as conn:
            conn.execute(
                "UPDATE processed_mails SET excel_synced = 1 WHERE mail_uid = ?",
                (mail_uid,),
            )
            conn.commit()

    def get_unsynced_successes(self) -> list[dict]:
        with sqlite3.connect(self.db_path) as conn:
            conn.row_factory = sqlite3.Row
            rows = conn.execute("""
                SELECT mail_uid, number, project_name, filename, download_url, processed_at
                FROM processed_mails
                WHERE status = 'success' AND excel_synced = 0
                ORDER BY id
            """).fetchall()
        return [dict(row) for row in rows]

    def get_successes(self) -> list[dict]:
        with sqlite3.connect(self.db_path) as conn:
            conn.row_factory = sqlite3.Row
            rows = conn.execute("""
                SELECT mail_uid, number, project_name, filename, download_url, processed_at
                FROM processed_mails
                WHERE status = 'success'
                ORDER BY id
            """).fetchall()
        return [dict(row) for row in rows]

    def log_error(self, mail_uid: str, project_name: str, error_message: str, page=None):
        screenshot_path = None
        if page is not None:
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            screenshot_path = str(self.screenshot_folder / f"error_{ts}.png")
            try:
                page.screenshot(path=screenshot_path)
                print(f"[INFO]  Screenshot gespeichert: {screenshot_path}")
            except Exception:
                pass

        with sqlite3.connect(self.db_path) as conn:
            conn.execute("""
                INSERT OR REPLACE INTO processed_mails
                    (mail_uid, project_name, status, processed_at, error_message)
                VALUES (?, ?, 'error', ?, ?)
            """, (mail_uid, project_name, datetime.now().isoformat(), error_message))
            conn.commit()
        print(f"[FEHLER] {error_message}")
