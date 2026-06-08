import argparse
from collections import Counter, defaultdict
from pathlib import Path

import ezdxf
from ezdxf import recover
import tkinter as tk
from tkinter import filedialog


def choose_dxf_path() -> Path | None:
    root = tk.Tk()
    root.withdraw()
    path = filedialog.askopenfilename(
        title="DXF Datei auswaehlen",
        filetypes=[("DXF Dateien", "*.dxf"), ("Alle Dateien", "*.*")],
    )
    root.destroy()
    if not path:
        return None
    return Path(path)


def describe_entity(entity) -> str:
    entity_type = entity.dxftype()
    layer = getattr(entity.dxf, "layer", "0")
    handle = getattr(entity.dxf, "handle", "?")

    try:
        if entity_type == "LINE":
            p0 = entity.dxf.start
            p1 = entity.dxf.end
            return (
                f"{entity_type} | layer={layer} | handle={handle} | "
                f"start=({p0.x:.3f}, {p0.y:.3f}) -> end=({p1.x:.3f}, {p1.y:.3f})"
            )

        if entity_type == "LWPOLYLINE":
            points = list(entity.get_points("xy"))
            return (
                f"{entity_type} | layer={layer} | handle={handle} | "
                f"punkte={len(points)} | closed={bool(entity.closed)}"
            )

        if entity_type == "POLYLINE":
            points = list(entity.vertices())
            return (
                f"{entity_type} | layer={layer} | handle={handle} | "
                f"punkte={len(points)} | closed={bool(entity.is_closed)}"
            )

        if entity_type == "CIRCLE":
            center = entity.dxf.center
            return (
                f"{entity_type} | layer={layer} | handle={handle} | "
                f"center=({center.x:.3f}, {center.y:.3f}) | radius={float(entity.dxf.radius):.3f}"
            )

        if entity_type == "ARC":
            center = entity.dxf.center
            return (
                f"{entity_type} | layer={layer} | handle={handle} | "
                f"center=({center.x:.3f}, {center.y:.3f}) | radius={float(entity.dxf.radius):.3f} | "
                f"start_angle={float(entity.dxf.start_angle):.2f} | end_angle={float(entity.dxf.end_angle):.2f}"
            )
    except Exception as exc:
        return f"{entity_type} | layer={layer} | handle={handle} | detail_fehler={exc}"

    return f"{entity_type} | layer={layer} | handle={handle}"


def build_report(
    doc,
    dxf_path: Path,
    sample_limit: int = 30,
    load_note: str | None = None,
    recover_error_count: int | None = None,
) -> str:
    msp = doc.modelspace()
    total_entities = 0
    type_counter = Counter()
    layer_counter = Counter()
    per_layer_type = defaultdict(Counter)
    sample_entities = []

    for entity in msp:
        total_entities += 1
        entity_type = entity.dxftype()
        layer = getattr(entity.dxf, "layer", "0")

        type_counter[entity_type] += 1
        layer_counter[layer] += 1
        per_layer_type[layer][entity_type] += 1

        if len(sample_entities) < sample_limit:
            sample_entities.append(describe_entity(entity))

    lines = []
    lines.append("DXF INHALTSBERICHT")
    lines.append("=" * 64)
    lines.append(f"Datei: {dxf_path}")
    lines.append(f"DXF Version: {doc.dxfversion}")
    lines.append(f"Gesamtzahl Entitaeten im Modelspace: {total_entities}")
    if load_note:
        lines.append(f"Ladehinweis: {load_note}")
    if recover_error_count is not None:
        lines.append(f"Recover-Fehler (laut Auditor): {recover_error_count}")
    lines.append("")

    lines.append("Entitaeten nach Typ:")
    for entity_type, count in sorted(type_counter.items(), key=lambda x: (-x[1], x[0])):
        lines.append(f"- {entity_type}: {count}")
    if not type_counter:
        lines.append("- keine")
    lines.append("")

    lines.append("Entitaeten nach Layer:")
    for layer, count in sorted(layer_counter.items(), key=lambda x: (-x[1], x[0])):
        lines.append(f"- {layer}: {count}")
    if not layer_counter:
        lines.append("- keine")
    lines.append("")

    lines.append("Layer-Details (Typen je Layer):")
    for layer in sorted(per_layer_type.keys()):
        type_info = ", ".join(
            f"{entity_type}={count}"
            for entity_type, count in sorted(
                per_layer_type[layer].items(), key=lambda x: (-x[1], x[0])
            )
        )
        lines.append(f"- {layer}: {type_info}")
    if not per_layer_type:
        lines.append("- keine")
    lines.append("")

    lines.append(f"Beispiel-Elemente (max {sample_limit}):")
    for sample in sample_entities:
        lines.append(f"- {sample}")
    if not sample_entities:
        lines.append("- keine")

    return "\n".join(lines) + "\n"


def build_report_from_raw_dxf(
    dxf_path: Path, sample_limit: int = 30, load_note: str | None = None
) -> str:
    text = dxf_path.read_text(encoding="utf-8", errors="ignore")
    raw_lines = text.splitlines()
    if len(raw_lines) < 2:
        raise ValueError("Datei hat zu wenig Inhalt fuer eine DXF-Auswertung.")

    pair_count = len(raw_lines) // 2
    pairs = [
        (raw_lines[i * 2].strip(), raw_lines[i * 2 + 1].strip()) for i in range(pair_count)
    ]

    total_entities = 0
    type_counter = Counter()
    layer_counter = Counter()
    per_layer_type = defaultdict(Counter)
    sample_entities = []
    section_name = ""
    i = 0

    while i < len(pairs):
        code, value = pairs[i]

        if code == "0" and value == "SECTION":
            if i + 1 < len(pairs) and pairs[i + 1][0] == "2":
                section_name = pairs[i + 1][1]
                i += 2
                continue

        if code == "0" and value == "ENDSEC":
            section_name = ""
            i += 1
            continue

        if section_name == "ENTITIES" and code == "0":
            entity_type = value
            layer = "0"
            j = i + 1
            while j < len(pairs):
                next_code, next_value = pairs[j]
                if next_code == "0":
                    break
                if next_code == "8":
                    layer = next_value or "0"
                j += 1

            total_entities += 1
            type_counter[entity_type] += 1
            layer_counter[layer] += 1
            per_layer_type[layer][entity_type] += 1
            if len(sample_entities) < sample_limit:
                sample_entities.append(f"{entity_type} | layer={layer}")

            i = j
            continue

        i += 1

    lines = []
    lines.append("DXF INHALTSBERICHT (ROHTEXT-FALLBACK)")
    lines.append("=" * 64)
    lines.append(f"Datei: {dxf_path}")
    lines.append("DXF Version: unbekannt (Rohtext-Analyse)")
    lines.append(f"Gesamtzahl Entitaeten im ENTITIES-Abschnitt: {total_entities}")
    if load_note:
        lines.append(f"Ladehinweis: {load_note}")
    lines.append("")

    lines.append("Entitaeten nach Typ:")
    for entity_type, count in sorted(type_counter.items(), key=lambda x: (-x[1], x[0])):
        lines.append(f"- {entity_type}: {count}")
    if not type_counter:
        lines.append("- keine")
    lines.append("")

    lines.append("Entitaeten nach Layer:")
    for layer, count in sorted(layer_counter.items(), key=lambda x: (-x[1], x[0])):
        lines.append(f"- {layer}: {count}")
    if not layer_counter:
        lines.append("- keine")
    lines.append("")

    lines.append("Layer-Details (Typen je Layer):")
    for layer in sorted(per_layer_type.keys()):
        type_info = ", ".join(
            f"{entity_type}={count}"
            for entity_type, count in sorted(
                per_layer_type[layer].items(), key=lambda x: (-x[1], x[0])
            )
        )
        lines.append(f"- {layer}: {type_info}")
    if not per_layer_type:
        lines.append("- keine")
    lines.append("")

    lines.append(f"Beispiel-Elemente (max {sample_limit}):")
    for sample in sample_entities:
        lines.append(f"- {sample}")
    if not sample_entities:
        lines.append("- keine")

    return "\n".join(lines) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Liest eine DXF Datei und erstellt einen Inhaltsbericht als TXT."
    )
    parser.add_argument(
        "dxf_path",
        nargs="?",
        help="Optionaler Pfad zur DXF. Ohne Angabe wird ein Datei-Dialog geoeffnet.",
    )
    args = parser.parse_args()

    path = Path(args.dxf_path) if args.dxf_path else choose_dxf_path()
    if path is None:
        print("Keine DXF Datei ausgewaehlt.")
        return 1
    if not path.exists():
        print(f"Datei nicht gefunden: {path}")
        return 1

    report = None
    try:
        doc = ezdxf.readfile(str(path))
        report = build_report(doc, path)
    except Exception as primary_exc:
        try:
            doc, auditor = recover.readfile(str(path))
            note = (
                f"Normales Laden fehlgeschlagen ({primary_exc}); "
                "Datei per recover.readfile geladen."
            )
            report = build_report(
                doc,
                path,
                load_note=note,
                recover_error_count=len(auditor.errors),
            )
        except Exception as recover_exc:
            try:
                note = (
                    f"Normales Laden fehlgeschlagen ({primary_exc}); "
                    f"recover fehlgeschlagen ({recover_exc}); Rohtext-Analyse genutzt."
                )
                report = build_report_from_raw_dxf(path, load_note=note)
            except Exception as raw_exc:
                print(
                    "Fehler beim Lesen/Auswerten der DXF: "
                    f"normal={primary_exc} | recover={recover_exc} | raw={raw_exc}"
                )
                return 1

    out_path = path.with_name(f"{path.stem}_inhalt.txt")
    out_path.write_text(report, encoding="utf-8")
    print(f"Inhaltsbericht gespeichert: {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
