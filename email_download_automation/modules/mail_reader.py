import imaplib
import email
import email.message
import email.utils
from datetime import datetime, timedelta, timezone
from email.header import decode_header
from typing import List, Tuple


class MailReader:
    def __init__(self, imap_server: str, port: int, username: str, password: str):
        self.imap_server = imap_server
        self.port = port
        self.username = username
        self.password = password

    def _connect(self) -> imaplib.IMAP4_SSL:
        conn = imaplib.IMAP4_SSL(self.imap_server, self.port)
        conn.login(self.username, self.password)
        return conn

    def _decode_subject(self, raw_subject: str) -> str:
        parts = decode_header(raw_subject or "")
        subject = ""
        for part, charset in parts:
            if isinstance(part, bytes):
                subject += part.decode(charset or "utf-8", errors="replace")
            else:
                subject += part
        return subject.strip()

    def _is_within_24h(self, msg: email.message.Message) -> bool:
        date_str = msg.get("Date", "")
        if not date_str:
            return True  # Kein Datum → lieber verarbeiten
        try:
            parsed = email.utils.parsedate_to_datetime(date_str)
            # In UTC umrechnen für korrekten Vergleich
            now_utc = datetime.now(timezone.utc)
            return (now_utc - parsed.astimezone(timezone.utc)) <= timedelta(hours=24)
        except Exception:
            return True

    def _extract_html_body(self, msg: email.message.Message) -> str | None:
        if msg.is_multipart():
            for part in msg.walk():
                if part.get_content_type() == "text/html":
                    return part.get_payload(decode=True).decode("utf-8", errors="replace")
        elif msg.get_content_type() == "text/html":
            return msg.get_payload(decode=True).decode("utf-8", errors="replace")
        return None

    def fetch_matching_mails(
        self, sender_filter: str, search_days: int = 30
    ) -> List[Tuple[str, str, str]]:
        """
        Gibt eine Liste von (uid, betreff, html_body) für alle Mails
        des angegebenen Absenders der letzten `search_days` Tage zurück.
        """
        results: List[Tuple[str, str, str]] = []
        conn = self._connect()

        try:
            conn.select("INBOX")

            # Datumsgrenze für die Suche berechnen
            since_date = (datetime.now() - timedelta(days=search_days)).strftime("%d-%b-%Y")
            status, data = conn.uid(
                "SEARCH", None,
                f'FROM "{sender_filter}" SINCE {since_date}'
            )

            if status != "OK" or not data[0]:
                print(f"[INFO]  Keine Mails von {sender_filter} in den letzten {search_days} Tagen.")
                return results

            uids = data[0].split()
            print(f"[INFO]  {len(uids)} Mail(s) von {sender_filter} gefunden.")

            for uid in uids:
                uid_str = uid.decode()
                status, msg_data = conn.uid("FETCH", uid, "(RFC822)")
                if status != "OK" or not msg_data or not msg_data[0]:
                    continue

                raw = msg_data[0][1]
                msg = email.message_from_bytes(raw)

                if not self._is_within_24h(msg):
                    print(f"[SKIP]  Mail {uid_str} ist älter als 24h – übersprungen.")
                    continue

                subject = self._decode_subject(msg.get("Subject", ""))
                html_body = self._extract_html_body(msg)

                if html_body:
                    results.append((uid_str, subject, html_body))
                else:
                    print(f"[WARN]  Mail {uid_str} enthält keinen HTML-Body – übersprungen.")

        finally:
            conn.logout()

        return results
