from datetime import datetime
from pathlib import Path
from typing import Any

from openpyxl import load_workbook


class ExcelSync:
    def __init__(
        self,
        path: str,
        source_sheet: str = "Übersicht",
        log_sheet: str = "AutomationDownloads",
        article_header: str = "Artikelnummer",
    ):
        self.path = Path(path)
        self.source_sheet = source_sheet
        self.log_sheet = log_sheet
        self.article_header = article_header

    def get_next_number_from_excel(self) -> int | None:
        if not self.path.exists():
            print(f"[WARN]  Excel-Datei nicht gefunden: {self.path}")
            return None

        try:
            wb = load_workbook(self.path, read_only=True, data_only=True)
            ws = wb[self.source_sheet] if self.source_sheet in wb.sheetnames else wb.active
            last_number = self._last_article_number(ws)
            wb.close()
        except Exception as exc:
            print(f"[WARN]  Excel-Abgleich fehlgeschlagen: {exc}")
            return None

        if last_number is None:
            return None
        return last_number + 1

    def append_download(self, entry: dict[str, Any]) -> None:
        if not self.path.exists():
            raise FileNotFoundError(f"Excel-Datei nicht gefunden: {self.path}")

        wb = load_workbook(self.path)
        source_ws = wb[self.source_sheet] if self.source_sheet in wb.sheetnames else wb.active
        self._append_article_number(source_ws, entry.get("number"))

        ws = wb[self.log_sheet] if self.log_sheet in wb.sheetnames else wb.create_sheet(self.log_sheet)
        self._ensure_header(ws)
        if entry.get("mail_uid") in self._existing_mail_uids(ws):
            wb.save(self.path)
            wb.close()
            return

        ws.append([
            entry.get("number"),
            entry.get("project_name"),
            entry.get("filename"),
            entry.get("mail_uid"),
            entry.get("download_url"),
            entry.get("processed_at") or datetime.now().isoformat(timespec="seconds"),
        ])
        wb.save(self.path)
        wb.close()

    def sync_pending(self, logger) -> None:
        entries = logger.get_successes()
        existing_uids = self._existing_excel_uids()
        for entry in entries:
            if entry.get("mail_uid") in existing_uids:
                logger.mark_excel_synced(entry["mail_uid"])

        missing = [entry for entry in entries if entry.get("mail_uid") not in existing_uids]
        if not missing:
            return

        print(f"[INFO]  Synchronisiere {len(missing)} Excel-Einträge ...")
        for entry in missing:
            self.append_download(entry)
            logger.mark_excel_synced(entry["mail_uid"])

    def _ensure_header(self, ws) -> None:
        headers = ["Nummer", "Projektname", "Dateiname", "Mail UID", "Download URL", "Verarbeitet am"]
        current = [ws.cell(row=1, column=idx).value for idx in range(1, len(headers) + 1)]
        if current == headers:
            return

        if any(value is not None for value in current):
            ws.insert_rows(1)

        for idx, header in enumerate(headers, start=1):
            ws.cell(row=1, column=idx, value=header)

    def _existing_excel_uids(self) -> set[str]:
        if not self.path.exists():
            raise FileNotFoundError(f"Excel-Datei nicht gefunden: {self.path}")

        wb = load_workbook(self.path, read_only=True, data_only=True)
        if self.log_sheet not in wb.sheetnames:
            wb.close()
            return set()

        existing_uids = self._existing_mail_uids(wb[self.log_sheet])
        wb.close()
        return existing_uids

    def _existing_mail_uids(self, ws) -> set[str]:
        existing = set()
        for row in ws.iter_rows(min_row=2, values_only=True):
            if len(row) >= 4 and row[3] not in (None, ""):
                existing.add(str(row[3]))
        return existing

    def _append_article_number(self, ws, number: int | None) -> None:
        if number is None:
            return

        article_col = self._find_header_column(ws, self.article_header)
        if article_col is None:
            print(f"[WARN]  Spalte '{self.article_header}' wurde nicht gefunden.")
            return

        number_text = str(number)
        for row_idx in range(1, ws.max_row + 1):
            value = ws.cell(row=row_idx, column=article_col).value
            if value is not None and str(value).strip() == number_text:
                return

        next_row = self._last_used_row(ws) + 1
        ws.cell(row=next_row, column=article_col, value=number_text)

    def _last_article_number(self, ws) -> int | None:
        article_col = self._find_header_column(ws, self.article_header)
        if article_col is None:
            print(f"[WARN]  Spalte '{self.article_header}' wurde nicht gefunden.")
            return None

        for row_idx in range(ws.max_row, 0, -1):
            value = ws.cell(row=row_idx, column=article_col).value
            if value in (None, ""):
                continue

            text = str(value).strip()
            if text.isdigit():
                return int(text)

        return None

    def _find_header_column(self, ws, header: str) -> int | None:
        wanted = header.strip().lower()
        for row in ws.iter_rows(min_row=1, max_row=min(ws.max_row, 10)):
            for cell in row:
                if str(cell.value).strip().lower() == wanted:
                    return cell.column
        return None

    def _last_used_row(self, ws) -> int:
        for row_idx in range(ws.max_row, 0, -1):
            for cell in ws[row_idx]:
                if cell.value not in (None, ""):
                    return row_idx
        return 0
