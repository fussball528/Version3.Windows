from bs4 import BeautifulSoup
from typing import Optional


class LinkExtractor:
    def __init__(self, button_text: str):
        self.button_text = button_text.lower().strip()

    def extract_link(self, html_body: str) -> Optional[str]:
        """
        Sucht in der HTML-Mail nach einem <a>-Tag, dessen sichtbarer Text
        den konfigurierten Button-Text enthält, und gibt dessen href zurück.
        """
        soup = BeautifulSoup(html_body, "html.parser")

        for tag in soup.find_all("a", href=True):
            visible_text = tag.get_text(strip=True).lower()
            if self.button_text in visible_text:
                return tag["href"]

        return None

    def extract_project_name(self, html_body: str) -> str:
        """
        Extrahiert den Projektnamen aus der KIRI-Engine-Mail.
        Strategie 1: Erster <h1>/<h2>/<h3> der nicht 'KIRI Engine' heißt.
        Strategie 2: Wert hinter 'Project Name:' in der Info-Tabelle.
        """
        soup = BeautifulSoup(html_body, "html.parser")

        # Strategie 1: Überschriften durchsuchen
        skip_words = {"kiri engine", "3d model info"}
        for tag in soup.find_all(["h1", "h2", "h3"]):
            text = tag.get_text(strip=True)
            if text and text.lower() not in skip_words:
                return text

        # Strategie 2: Tabellenzeile mit "Project Name"
        for tag in soup.find_all(["td", "th", "span", "p"]):
            text = tag.get_text(strip=True)
            if "project name" in text.lower():
                # Nächstes Geschwisterelement oder nächsten Tag lesen
                sibling = tag.find_next_sibling()
                if sibling:
                    name = sibling.get_text(strip=True)
                    if name:
                        return name

        return "UnknownProject"
