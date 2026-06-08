import time
from pathlib import Path

import yaml

from modules.browser_downloader import BrowserDownloader
from modules.excel_sync import ExcelSync
from modules.file_manager import FileManager
from modules.link_extractor import LinkExtractor
from modules.logger import Logger
from modules.mail_reader import MailReader


def load_config(path: str = "config.yaml") -> dict:
    with open(path, "r") as f:
        return yaml.safe_load(f)


def run_once(config: dict, logger: Logger) -> None:
    mail_cfg = config["email"]
    filter_cfg = config["filter"]
    dl_cfg = config["download"]
    browser_cfg = config["browser"]
    log_cfg = config["logging"]
    excel_cfg = config.get("excel", {})

    reader = MailReader(
        imap_server=mail_cfg["imap_server"],
        port=mail_cfg["imap_port"],
        username=mail_cfg["username"],
        password=mail_cfg["password"],
    )
    extractor = LinkExtractor(button_text=filter_cfg["button_text"])
    downloader = BrowserDownloader(
        download_button_text=browser_cfg["download_button_text"],
        raw_folder=dl_cfg["raw_folder"],
        screenshot_folder=log_cfg["screenshot_folder"],
        headless=browser_cfg.get("headless", True),
        timeout_ms=browser_cfg.get("timeout_ms", 30000),
    )
    file_manager = FileManager(processed_folder=dl_cfg["processed_folder"])
    excel_sync = None
    if excel_cfg.get("enabled", False):
        excel_sync = ExcelSync(
            path=excel_cfg["path"],
            source_sheet=excel_cfg.get("source_sheet", "Übersicht"),
            log_sheet=excel_cfg.get("log_sheet", "AutomationDownloads"),
            article_header=excel_cfg.get("article_header", "Artikelnummer"),
        )
        try:
            excel_sync.sync_pending(logger)
        except Exception as exc:
            print(f"[WARN]  Offene Excel-Einträge konnten nicht synchronisiert werden: {exc}")

    print(f"\n[INFO]  Prüfe E-Mails ({mail_cfg['username']}) ...")
    mails = reader.fetch_matching_mails(
        sender_filter=filter_cfg["sender"],
        search_days=mail_cfg.get("search_days", 30),
    )

    if not mails:
        print("[INFO]  Keine neuen passenden Mails gefunden.")
        return

    for uid, subject, html_body in mails:
        if logger.is_processed(uid):
            print(f"[SKIP]  Mail {uid} bereits verarbeitet.")
            continue

        print(f"[INFO]  Verarbeite: \"{subject}\"")

        # Schritt 1: Link aus Mail extrahieren
        link = extractor.extract_link(html_body)
        if not link:
            logger.log_error(uid, subject, "Kein passender Link in der Mail gefunden.")
            continue

        project_name = extractor.extract_project_name(html_body)
        print(f"[INFO]  Projektname: {project_name}  |  URL: {link[:60]}...")

        # Schritt 2: Webseite öffnen und Datei herunterladen
        raw_path, error = downloader.download(url=link)
        if error:
            logger.log_error(uid, project_name, f"Download fehlgeschlagen: {error}")
            continue

        # Schritt 3: Datei umbenennen und verschieben
        excel_next_number = None
        if excel_sync is not None:
            excel_next_number = excel_sync.get_next_number_from_excel()

        counter = logger.reserve_next_counter(excel_next_number)
        final_path = file_manager.rename_and_move(raw_path, counter, project_name)

        logger.log_success(uid, project_name, Path(final_path).name, link, number=counter)

        if excel_sync is not None:
            try:
                excel_sync.append_download({
                    "number": counter,
                    "project_name": project_name,
                    "filename": Path(final_path).name,
                    "mail_uid": uid,
                    "download_url": link,
                })
                logger.mark_excel_synced(uid)
            except Exception as exc:
                print(f"[WARN]  Excel konnte nicht aktualisiert werden. Wird später nachgetragen: {exc}")


def main() -> None:
    config = load_config()
    log_cfg = config["logging"]
    dl_cfg = config["download"]

    logger = Logger(
        db_path=log_cfg["db_file"],
        screenshot_folder=log_cfg["screenshot_folder"],
        start_counter=config["download"].get("start_counter", 250),
    )

    interval_h = config["schedule"]["interval_hours"]
    interval_s = interval_h * 3600

    print("=" * 55)
    print("  E-Mail-Download-Automation – KIRI Engine")
    print(f"  Intervall: alle {interval_h} Stunden")
    print(f"  Downloads: {dl_cfg['processed_folder']}")
    print("=" * 55)

    while True:
        try:
            run_once(config, logger)
        except Exception as exc:
            print(f"[KRITISCH] Unerwarteter Fehler in run_once: {exc}")

        print(f"\n[INFO]  Nächster Check in {interval_h} Stunden. Warte ...")
        time.sleep(interval_s)


if __name__ == "__main__":
    main()
