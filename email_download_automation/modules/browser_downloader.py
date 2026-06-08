import re
import requests
from datetime import datetime
from pathlib import Path
from typing import Optional, Tuple

from playwright.sync_api import sync_playwright


class BrowserDownloader:
    def __init__(
        self,
        download_button_text: str,
        raw_folder: str,
        screenshot_folder: str,
        headless: bool = True,
        timeout_ms: int = 30000,
    ):
        self.download_button_text = download_button_text
        self.raw_folder = Path(raw_folder)
        self.screenshot_folder = Path(screenshot_folder)
        self.headless = headless
        self.timeout_ms = timeout_ms
        self.raw_folder.mkdir(parents=True, exist_ok=True)

    def _is_file_response(self, url: str, content_type: str, content_disposition: str) -> bool:
        ct = content_type.lower()
        cd = content_disposition.lower()
        u = url.lower().split("?")[0]
        return (
            "zip" in ct
            or "octet-stream" in ct
            or "attachment" in cd
            or u.endswith(".zip")
        )

    def _extract_url_from_page(self, page) -> Optional[str]:
        """
        Sucht in der geladenen Seite nach einer direkten Download-URL,
        ohne den Button zu klicken.
        Liest Next.js-Daten, Script-Tags und bekannte JSON-Properties.
        """
        try:
            html = page.content()
        except Exception:
            return None

        # In Next.js __NEXT_DATA__ nach .zip-URL suchen
        next_match = re.search(r'id="__NEXT_DATA__"[^>]*>(.*?)</script>', html, re.DOTALL)
        if next_match:
            json_str = next_match.group(1)
            url_match = re.search(r'https://[^"\'\\]+\.zip(?:[^"\'\\]*)?', json_str)
            if url_match:
                return url_match.group(0).replace("\\u0026", "&")

        # In Script-Tags nach .zip-URLs suchen
        for match in re.finditer(r'https://[^\s"\'\\]+\.zip(?:\?[^\s"\'\\]*)?', html):
            return match.group(0).replace("\\u0026", "&")

        # Per JavaScript: bekannte Muster in window-Variablen prüfen
        try:
            result = page.evaluate("""() => {
                const data = document.getElementById('__NEXT_DATA__');
                if (data) {
                    const str = data.textContent;
                    const m = str.match(/https:[^"\\\\]+\\.zip(?:[^"\\\\]*)?/);
                    if (m) return m[0].replace(/\\\\u0026/g, '&');
                }
                return null;
            }""")
            if result:
                return result
        except Exception:
            pass

        return None

    def _filename_from_response(self, resp: requests.Response, fallback_url: str) -> str:
        cd = resp.headers.get("content-disposition", "")
        match = re.search(r'filename[^;=\n]*=([^;\n]*)', cd)
        if match:
            name = match.group(1).strip('" \'')
            if name:
                return name
        name = fallback_url.split("/")[-1].split("?")[0]
        return name if (name and "." in name) else "download.zip"

    def _save_from_url(self, file_url: str) -> str:
        print(f"[INFO]  Direkter Download: {file_url[:70]}...")
        resp = requests.get(file_url, stream=True, timeout=120)
        resp.raise_for_status()
        filename = self._filename_from_response(resp, file_url)
        save_path = str(self.raw_folder / filename)
        with open(save_path, "wb") as f:
            for chunk in resp.iter_content(chunk_size=65536):
                f.write(chunk)
        return save_path

    def download(self, url: str) -> Tuple[Optional[str], Optional[str]]:
        """
        Öffnet die URL und lädt die Datei herunter.

        Strategie 1: URL direkt aus der Seitenquelle extrahieren (kein Klick nötig)
        Strategie 2: Download-Event-Listener + Response-Interceptor nach Button-Klick
        Strategie 3: Direkter href-Link am Button
        """
        playwright = sync_playwright().start()
        browser = playwright.chromium.launch(headless=self.headless)
        context = browser.new_context(accept_downloads=True)
        page = context.new_page()

        captured_file_urls: list[str] = []
        captured_downloads: list = []

        def on_response(response):
            try:
                ct = response.headers.get("content-type", "")
                cd = response.headers.get("content-disposition", "")
                if response.status == 200 and self._is_file_response(response.url, ct, cd):
                    captured_file_urls.append(response.url)
            except Exception:
                pass

        def on_download(download):
            captured_downloads.append(download)

        page.on("response", on_response)
        page.on("download", on_download)

        try:
            page.goto(url, timeout=self.timeout_ms)
            page.wait_for_load_state("networkidle", timeout=self.timeout_ms)

            # Strategie 1: URL aus Page-Source
            direct_url = self._extract_url_from_page(page)
            if direct_url:
                print(f"[INFO]  URL aus Seitenquelle gefunden.")
                browser.close()
                playwright.stop()
                return self._save_from_url(direct_url), None

            # Button finden und klicken
            btn = page.get_by_text(self.download_button_text, exact=False).first
            btn.wait_for(state="visible", timeout=self.timeout_ms)
            btn.click()
            print(f"[INFO]  Button geklickt, warte auf Download ...")

            # Strategie 2: 30 Sekunden auf Download-Event oder Datei-URL warten
            for _ in range(30):
                if captured_downloads or captured_file_urls:
                    break
                page.wait_for_timeout(1000)

            if captured_downloads:
                dl = captured_downloads[0]
                filename = dl.suggested_filename or "download.zip"
                save_path = str(self.raw_folder / filename)
                dl.save_as(save_path)
                browser.close()
                playwright.stop()
                return save_path, None

            if captured_file_urls:
                file_url = captured_file_urls[0]
                browser.close()
                playwright.stop()
                return self._save_from_url(file_url), None

            # Strategie 3: href direkt am Button
            href = btn.get_attribute("href")
            if href and href.startswith("http"):
                browser.close()
                playwright.stop()
                return self._save_from_url(href), None

            raise Exception("Kein Download ausgelöst nach 30 Sekunden Wartezeit.")

        except Exception as exc:
            try:
                ts = datetime.now().strftime("%Y%m%d_%H%M%S")
                screenshot_path = str(self.screenshot_folder / f"error_{ts}.png")
                page.screenshot(path=screenshot_path)
                print(f"[INFO]  Fehler-Screenshot: {screenshot_path}")
            except Exception:
                pass
            try:
                browser.close()
                playwright.stop()
            except Exception:
                pass
            return None, str(exc)
