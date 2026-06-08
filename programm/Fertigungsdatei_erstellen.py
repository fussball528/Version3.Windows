import os
import math
import re
import ezdxf
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# =========================
# KONFIGURATION
# =========================

# Trainingsdaten: offene DXF + passende TXT-Fertigungsdateien
TRAIN_DXF_DIR = "/Users/jonahhoke/Desktop/praxisprojekt2/neu/Daten_fertig/Output_DXF_Offen_Clean"  
TRAIN_TXT_DIR = "/Users/jonahhoke/Desktop/praxisprojekt2/neu/Daten_fertig/fertigungsdateien"  

OUTPUT_ROOT = "/Users/jonahhoke/Desktop/praxisprojekt2/GUI"

# Neue offenen Schlösser (nur DXF)
NEW_DXF_DIR = os.path.join(OUTPUT_ROOT, "Einzel_Offen_mit_Rahmen")

# Output: generierte Fertigungsdateien
OUTPUT_TXT_DIR = os.path.join(OUTPUT_ROOT, "Einzel_Offen_mit_Rahmen_Fertigungsdateien")
OUTPUT_PDF_DIR = OUTPUT_TXT_DIR

os.makedirs(OUTPUT_TXT_DIR, exist_ok=True)
os.makedirs(OUTPUT_PDF_DIR, exist_ok=True)

MIN_MAIN_SEG_LEN = 1.0      # "längere Segmente" für Hauptbiegungen (mm)
MIN_BEND_ANGLE_DEG = 2.0    # Biegung nur zählen, wenn Winkel >= 2°

# Fester Längenskalierungsfaktor (TXT-Abwicklung / offene Abwicklung)
LENGTH_SCALE_FACTOR = 0.997

# Abwicklung-PDF
PDF_PAGE_MM = (210.0, 297.0)  # A4
PDF_SCALE = 0.5               # Maßstab 1:2
STRIP_WIDTH_MM = 100.0        # 10 cm fix


# =========================
# DXF / GEOMETRIE
# =========================

def get_longest_polyline(doc):
    """
    Nimmt ein ezdxf-Dokument und gibt die längste POLYLINE/LWPOLYLINE
    als Nx2-Numpy-Array zurück.
    """
    msp = doc.modelspace()
    polylines = []

    for e in msp:
        if e.dxftype() in ("LWPOLYLINE", "POLYLINE"):
            pts = []
            if e.dxftype() == "LWPOLYLINE":
                for x, y, *_ in e:
                    pts.append((x, y))
            else:  # 3D-POLYLINE etc.
                for v in e.vertices:
                    pts.append((v.dxf.location.x, v.dxf.location.y))

            if len(pts) >= 2:
                polylines.append(np.array(pts, dtype=float))

    if not polylines:
        raise ValueError("Keine POLYLINE/LWPOLYLINE im DXF gefunden.")

    lengths = [polyline_length(p) for p in polylines]
    idx = int(np.argmax(lengths))
    return polylines[idx]


def polyline_length(points):
    diffs = np.diff(points, axis=0)
    seg_lengths = np.linalg.norm(diffs, axis=1)
    return float(seg_lengths.sum())


def cumulative_lengths(points):
    """
    Kumulative Länge an jedem Punkt (gleiche Länge wie points).
    cumlen[i] = Strecke von Punkt 0 bis Punkt i.
    """
    diffs = np.diff(points, axis=0)
    seg_lengths = np.linalg.norm(diffs, axis=1)
    cum = np.concatenate(([0.0], np.cumsum(seg_lengths)))
    return cum


def detect_main_bends_from_long_segments(points,
                                         min_seg_len=MIN_MAIN_SEG_LEN,
                                         min_angle_deg=MIN_BEND_ANGLE_DEG):
    """
    Idee:
    - Wir betrachten alle Segment-Vektoren.
    - Hauptsegmente = Segmente mit Länge >= min_seg_len.
    - Zwischen zwei Hauptsegmenten können viele kleine Segmente (Bogen) sein.
    - Biegewinkel = Winkel zwischen den Richtungen dieser zwei Hauptsegmente.
    - Biegeposition = Mitte der Bogen-Strecke dazwischen.
    """
    pts = np.asarray(points)
    vecs = np.diff(pts, axis=0)          # Segment-Vektoren
    seg_lengths = np.linalg.norm(vecs, axis=1)
    cumlen = cumulative_lengths(pts)     # Länge an Punkten

    # Indizes der "langen" Segmente
    main_idx = [i for i, L in enumerate(seg_lengths) if L >= min_seg_len]

    bend_positions = []
    bend_angles = []

    for k in range(len(main_idx) - 1):
        i = main_idx[k]
        j = main_idx[k + 1]

        v1 = vecs[i]
        v2 = vecs[j]
        if np.linalg.norm(v1) == 0 or np.linalg.norm(v2) == 0:
            continue

        v1n = v1 / np.linalg.norm(v1)
        v2n = v2 / np.linalg.norm(v2)

        cross = v1n[0] * v2n[1] - v1n[1] * v2n[0]
        dot = v1n[0] * v2n[0] + v1n[1] * v2n[1]
        angle_rad = math.atan2(cross, dot)
        angle_deg = abs(math.degrees(angle_rad))

        if angle_deg < min_angle_deg:
            continue

        # Position: Mitte zwischen Ende von Segment i und Anfang von Segment j
        s1 = cumlen[i + 1]   # Ende von Segment i
        s2 = cumlen[j]       # Anfang von Segment j
        s_mid = 0.5 * (s1 + s2)

        bend_positions.append(s_mid)
        bend_angles.append(angle_deg)

    return np.array(bend_positions), np.array(bend_angles)


def is_roughly_symmetric(points, tol=1.0):
    """
    Sehr grobe Symmetrie-Prüfung um eine vertikale Achse.
    """
    pts = np.asarray(points)
    x_min = pts[:, 0].min()
    x_max = pts[:, 0].max()
    mid = 0.5 * (x_min + x_max)

    mirrored = pts.copy()
    mirrored[:, 0] = 2 * mid - mirrored[:, 0]

    max_min_dist = 0.0
    for p in mirrored:
        dists = np.linalg.norm(pts - p, axis=1)
        max_min_dist = max(max_min_dist, dists.min())

    return max_min_dist <= tol


# =========================
# TXT PARSEN / SCHREIBEN
# =========================

def parse_float(line):
    line = line.strip().replace(",", ".")
    return float(line)


def read_fertigungs_txt(path):
    """
    Liest deine Fertigungs-TXT wie 12.txt ein.
    Gibt dict mit Listen/Feldern zurück.
    """
    laser = []
    laengen = []
    winkel = []
    montageart = None
    alternative = None
    symmetrie = None

    mode = None

    def norm_key(s: str) -> str:
        return (
            s.lower()
            .replace("ä", "ae")
            .replace("ö", "oe")
            .replace("ü", "ue")
            .replace("ß", "ss")
        )

    with open(path, "r", encoding="utf-8") as f:
        for raw in f:
            line = raw.strip()
            if not line:
                continue

            if line.endswith(":"):
                key = norm_key(line[:-1])
                if key.startswith("laser-laengen"):
                    mode = "laser"
                elif key.startswith("laengen"):
                    mode = "laengen"
                elif key.startswith("winkel"):
                    mode = "winkel"
                elif key.startswith("montageart"):
                    mode = "montage"
                elif key.startswith("alternative montageart"):
                    mode = "alt"
                elif key.startswith("symmetrie"):
                    mode = "sym"
                else:
                    mode = None
                continue

            if line == "Ende":
                break

            if mode == "laser":
                laser.append(parse_float(line))
            elif mode == "laengen":
                laengen.append(parse_float(line))
            elif mode == "winkel":
                winkel.append(parse_float(line))
            elif mode == "montage":
                montageart = line
            elif mode == "alt":
                alternative = line
            elif mode == "sym":
                symmetrie = line

    return {
        "laser": laser,
        "laengen": laengen,
        "winkel": winkel,
        "montageart": montageart,
        "alternative": alternative,
        "symmetrie": symmetrie,
    }


def write_fertigungs_txt(path,
                         laser_laengen,
                         laengen,
                         winkel,
                         montageart="2",
                         alternative="nein",
                         symmetrie="nein"):
    with open(path, "w", encoding="utf-8") as f:
        f.write("Laser-Laengen:\n")
        for v in laser_laengen:
            f.write(f"{v:.2f}\n")

        f.write("Laengen:\n")
        for v in laengen:
            f.write(f"{v:.2f}\n")

        f.write("Winkel:\n")
        for w in winkel:
            f.write(f"{w:.2f}\n")

        f.write("Montageart:\n")
        f.write(f"{montageart}\n")
        f.write("alternative Montageart:\n")
        f.write(f"{alternative}\n")
        f.write("Symmetrie:\n")
        f.write(f"{symmetrie}\n")
        f.write("Ende\n")


def generate_abwicklung_pdf_from_txt(txt_path,
                                     out_pdf_path,
                                     strip_width_mm=STRIP_WIDTH_MM,
                                     scale=PDF_SCALE,
                                     page_mm=PDF_PAGE_MM,
                                     model_name=None):
    data = read_fertigungs_txt(txt_path)
    laengen = data.get("laengen", [])
    winkel = data.get("winkel", [])
    laser = data.get("laser", [])

    if not laengen:
        raise ValueError("Keine Laengen in der Fertigungs-TXT gefunden.")

    total_len = float(laengen[-1])
    strip_w = float(strip_width_mm) * float(scale)
    strip_h = float(total_len) * float(scale)

    page_w, page_h = float(page_mm[0]), float(page_mm[1])

    # Mittig platzieren (vertikal orientiert)
    origin_x = 0.5 * (page_w - strip_w)
    origin_y = 0.5 * (page_h - strip_h)

    # Falls es knapp wird, minimalen Rand sichern
    min_margin = 5.0
    if origin_x < min_margin:
        origin_x = min_margin
    if origin_y < min_margin:
        origin_y = min_margin

    fig = plt.figure(figsize=(page_w / 25.4, page_h / 25.4), dpi=300)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, page_w)
    ax.set_ylim(0, page_h)
    ax.set_aspect("equal")
    ax.axis("off")

    display_name = (str(model_name).strip() if model_name is not None else "")
    if not display_name:
        try:
            stem = os.path.splitext(os.path.basename(str(out_pdf_path)))[0]
            display_name = stem[:-11] if stem.endswith("_Abwicklung") else stem
        except Exception:
            display_name = ""
    if display_name:
        ax.text(
            4.0,
            page_h - 4.0,
            f"Name: {display_name}",
            fontsize=7,
            va="top",
            ha="left",
            color="black",
        )

    # Streifen (Frontsicht, abgewickelt)
    rect = plt.Rectangle(
        (origin_x, origin_y),
        strip_w,
        strip_h,
        fill=False,
        linewidth=0.8,
        color="black",
    )
    ax.add_patch(rect)

    # Biegungen markieren und Winkel + Längen beschriften
    bend_positions = [float(v) * float(scale) for v in laengen[:-1]]
    n_labels = min(len(bend_positions), len(winkel))
    len_label_x = max(origin_x - 2.0, 2.0)
    angle_label_x = min(origin_x + strip_w + 2.0, page_w - 5.0)
    for i, pos in enumerate(bend_positions):
        y = origin_y + pos
        ax.plot(
            [origin_x, origin_x + strip_w],
            [y, y],
            color="black",
            linewidth=0.6,
        )
        # Länge (kumuliert aus TXT)
        try:
            len_val = float(laengen[i])
            ax.text(
                len_label_x,
                y,
                f"{len_val:.1f}",
                fontsize=7,
                va="center",
                ha="right",
                color="black",
            )
        except Exception:
            pass
        # Winkel
        if i < n_labels:
            angle = float(winkel[i])
            ax.text(
                angle_label_x,
                y,
                f"{angle:.1f}°",
                fontsize=7,
                va="center",
                ha="left",
                color="black",
            )

    # Laserlängen markieren (Ticks + Textblock)
    laser_vals = [float(v) for v in laser] if laser else [total_len]
    laser_vals = [v for v in laser_vals if v >= 0.0]
    laser_vals = sorted(set(laser_vals))

    # Gesamt-Laserlänge als Maßlinie (letzter Wert) - bewusst weiter rechts,
    # damit die Winkel-Texte nicht von der Maßlinie geschnitten werden.
    laser_total = float(laser_vals[-1]) if laser_vals else total_len
    laser_h = laser_total * float(scale)
    x_dim = min(origin_x + strip_w + 16.0, page_w - 10.0)
    ax.annotate(
        "",
        xy=(x_dim, origin_y),
        xytext=(x_dim, origin_y + laser_h),
        arrowprops=dict(arrowstyle="<->", linewidth=0.6, color="black"),
    )
    ax.text(
        x_dim + 2.0,
        origin_y + 0.5 * laser_h,
        f"Laser {laser_total:.1f} mm",
        fontsize=7,
        rotation=90,
        va="center",
        ha="left",
        color="black",
    )

    # Einzelne Laserpunkte als kurze Ticks am Streifenrand
    tick_len = min(6.0, strip_w * 0.3)
    for v in laser_vals:
        y = origin_y + v * float(scale)
        if y < origin_y - 0.5 or y > origin_y + strip_h + 0.5:
            continue
        ax.plot(
            [origin_x + strip_w - tick_len, origin_x + strip_w],
            [y, y],
            color="black",
            linewidth=0.7,
        )

    # Zusätzliche Einzel-Labels aller Laserlängen (rechts neben der Maßlinie)
    # Die Gesamtlänge wird bereits über die Maßlinie beschriftet.
    laser_partial = [v for v in laser_vals if abs(v - laser_total) > 1e-9]
    if laser_partial:
        laser_label_min_gap = 2.4  # mm auf der Seite
        label_points = []
        for v in sorted(laser_partial):
            y = origin_y + v * float(scale)
            if y < origin_y - 0.5 or y > origin_y + strip_h + 0.5:
                continue
            label_points.append((v, y))

        # Labels minimal entzerren, damit sie lesbar bleiben.
        adjusted = []
        prev_y = None
        for v, y in label_points:
            y_adj = y if prev_y is None else max(y, prev_y + laser_label_min_gap)
            adjusted.append((v, y, y_adj))
            prev_y = y_adj

        if adjusted:
            overflow = adjusted[-1][2] - (origin_y + strip_h)
            if overflow > 0.0:
                adjusted = [(v, y, y_adj - overflow) for (v, y, y_adj) in adjusted]

        for v, y, y_adj in adjusted:
            # Führungsstrich vom Streifen zur Maßlinie
            ax.plot(
                [origin_x + strip_w, x_dim - 0.8],
                [y, y_adj],
                color="#555555",
                linewidth=0.5,
                linestyle=":",
            )
            ax.text(
                x_dim + 2.0,
                y_adj,
                f"{v:.1f} mm",
                fontsize=6.5,
                va="center",
                ha="left",
                color="black",
            )

    # Textblock mit Laser-Längen
    laser_text = " / ".join(f"{v:.1f}" for v in laser_vals)
    ax.text(
        origin_x,
        origin_y + strip_h + 10.0,
        f"Laser-Längen [mm]: {laser_text}",
        fontsize=7,
        va="bottom",
        ha="left",
        color="black",
    )

    # Header für Längen
    ax.text(
        len_label_x,
        origin_y + strip_h + 3.0,
        "Längen [mm]",
        fontsize=7,
        va="bottom",
        ha="right",
        color="black",
    )

    # Maßstab-Hinweis
    ax.text(
        origin_x,
        origin_y - 3.0,
        "Maßstab 1:2",
        fontsize=7,
        va="top",
        ha="left",
        color="black",
    )

    fig.savefig(out_pdf_path, format="pdf")
    plt.close(fig)


# =========================
# LERN-PHASE aus Paaren
# =========================

def common_basenames(dir1, ext1, dir2, ext2):
    """
    Sucht gemeinsame Paare, indem die letzte Ziffernfolge im Dateinamen
    als Schlüssel genommen wird.

    Beispiel:
      DXF: "kattfix_1124_kattfix_86 - Part 1_offen_single.dxf" -> Key "86"
      TXT: "86.txt" -> Key "86"

    Es wird eine Dreierliste zurückgegeben:
      (keys, dxf_map, txt_map)
    wobei
      keys   = sortierte Liste gemeinsamer Keys (z.B. ["81", "86", ...])
      dxf_map[key] = Dateiname der passenden DXF
      txt_map[key] = Dateiname der passenden TXT
    """
    def key_from_name(fname: str) -> str:
        name = os.path.splitext(fname)[0]
        # Alle Ziffernfolgen im Namen suchen, wir nehmen die letzte
        nums = re.findall(r"(\d+)", name)
        if not nums:
            return name
        return nums[-1]

    dxf_map = {
        key_from_name(f): f
        for f in os.listdir(dir1)
        if f.lower().endswith(ext1)
    }
    txt_map = {
        key_from_name(f): f
        for f in os.listdir(dir2)
        if f.lower().endswith(ext2)
    }

    keys = sorted(dxf_map.keys() & txt_map.keys())
    return keys, dxf_map, txt_map


def learn_parameters_from_pairs():
    """
    Lernt global:
      - Längenskalierung: Abwicklung außen → TXT-Abwicklung
      - Laser-Offset-Muster: erste beiden Laser-Laengen ≈ d, L_total - d

    Die Zuordnung DXF ↔ TXT erfolgt über die letzte Zahl im Dateinamen.
    """
    keys, dxf_map, txt_map = common_basenames(
        TRAIN_DXF_DIR, ".dxf",
        TRAIN_TXT_DIR, ".txt"
    )
    if not keys:
        raise RuntimeError("Keine gemeinsamen DXF/TXT-Paare im Training gefunden.")

    scales = []
    laser_fracs = []

    for key in keys:
        dxf_filename = dxf_map[key]
        txt_filename = txt_map[key]
        dxf_path = os.path.join(TRAIN_DXF_DIR, dxf_filename)
        txt_path = os.path.join(TRAIN_TXT_DIR, txt_filename)

        try:
            doc = ezdxf.readfile(dxf_path)
            poly = get_longest_polyline(doc)

            # evtl. geschlossene Polyline öffnen
            if np.allclose(poly[0], poly[-1]):
                poly = poly[:-1]

            geom_total = polyline_length(poly)

            txt = read_fertigungs_txt(txt_path)
            laengen = txt["laengen"]
            laser = txt["laser"]

            if not laengen:
                continue

            txt_total = laengen[-1]

            # Skalierung
            scale = txt_total / geom_total
            scales.append(scale)

            # Debug-Output: welche Paare und Längen werden verwendet?
            print(
                f"Train-Paar Key={key}: "
                f"geom_total={geom_total:.3f} | txt_total={txt_total:.3f} | scale={scale:.6f}"
            )

            # Laser-Muster: d, L_total - d, L_total ?
            if len(laser) >= 3:
                L_total_laser = laser[-1]
                d = laser[0]
                # prüfen, ob 2. Laser ungefähr spiegelnd ist:
                if abs((L_total_laser - laser[1]) - d) < 3.0:
                    frac = d / txt_total  # relative Position
                    laser_fracs.append(frac)

        except Exception as e:
            print(f"⚠️ Fehler im Training bei {key}: {e}")

    if not scales:
        raise RuntimeError("Konnte keine Skalenfaktoren aus Training bestimmen.")

    mean_scale = float(np.mean(scales))

    mean_frac = None
    if laser_fracs:
        mean_frac = float(np.mean(laser_fracs))

    print("\n=== GELERNTE PARAMETER (aus Training) ===")
    print(
        f"⟹ mittlere Längenskalierung (nur Analyse, verwendet wird "
        f"LENGTH_SCALE_FACTOR={LENGTH_SCALE_FACTOR}): {mean_scale:.6f}"
    )
    if mean_frac is not None:
        print(f"⟹ mittlere Laser-Fraktion (d / L_total): {mean_frac:.6f}")
    else:
        print("⟹ kein klares Laser-Muster gefunden, Laser-Laengen werden später trivial gesetzt.")

    return mean_scale, mean_frac


# =========================
# ANWENDUNG auf NEUE DXF
# =========================

def generate_fertigungs_txt_for_open(dxf_path, length_scale, laser_frac, output_name=None):
    display_name = (output_name or "").strip()
    name = display_name
    if name:
        name = re.sub(r"[^A-Za-z0-9_-]+", "_", name)
        name = re.sub(r"_+", "_", name).strip("_")
    if not name:
        name = os.path.splitext(os.path.basename(dxf_path))[0]
    if not display_name:
        display_name = name
    print(f"\nNeues offenes Schloss: {name}")

    doc = ezdxf.readfile(dxf_path)
    poly = get_longest_polyline(doc)

    if np.allclose(poly[0], poly[-1]):
        poly = poly[:-1]

    cumlen = cumulative_lengths(poly)
    geom_total = float(cumlen[-1])

    # Hauptbiegungen über lange Segmente
    bend_pos_geom, bend_angles = detect_main_bends_from_long_segments(poly)

    if bend_pos_geom.size <= 2:
        # zu wenig Biegungen, um "innere" Biegungen zu haben
        print("⚠️ Zu wenige Biegungen gefunden – es wird nur eine Gesamtlaenge ausgegeben.")
        laengen = [geom_total * length_scale]
        winkel = []
    else:
        # innere Biegungen: erste und letzte werden ignoriert
        inner_pos = bend_pos_geom[1:-1]
        inner_angles = bend_angles[1:-1]

        # Skalierung auf TXT-Abwicklung
        laengen = list(inner_pos * length_scale)
        total_len_txt = geom_total * length_scale
        laengen.append(total_len_txt)
        winkel = list(inner_angles)

    # Laser-Laengen aus gelerntem Muster
    total_len_txt = laengen[-1]
    if laser_frac is not None:
        d_new = laser_frac * total_len_txt
        laser_laengen = [d_new, total_len_txt - d_new, total_len_txt]
    else:
        # fallback: nur Gesamt als Laser-Laenge
        laser_laengen = [total_len_txt]

    # Symmetrie grob erkennen
    sym = "ja" if is_roughly_symmetric(poly) else "nein"

    out_path = os.path.join(OUTPUT_TXT_DIR, name + ".txt")
    write_fertigungs_txt(
        out_path,
        laser_laengen=laser_laengen,
        laengen=laengen,
        winkel=winkel,
        montageart="2",
        alternative="nein",
        symmetrie=sym,
    )
    print(f"✅ Fertigungs-TXT geschrieben: {out_path}")

    pdf_path = os.path.join(OUTPUT_PDF_DIR, name + "_Abwicklung.pdf")
    pdf_ok = False
    try:
        generate_abwicklung_pdf_from_txt(out_path, pdf_path, model_name=display_name)
        print(f"✅ Abwicklung-PDF geschrieben: {pdf_path}")
        pdf_ok = True
    except Exception as e:
        print(f"⚠️ Abwicklung-PDF konnte nicht erstellt werden: {e}")

    return out_path, (pdf_path if pdf_ok else None)


def main():
    # 1) LERNEN aus vorhandenen Paaren (nur für Laser-Muster / Debug der Skalen)
    _, laser_frac = learn_parameters_from_pairs()

    # 2) Feste Längenskalierung verwenden
    length_scale = LENGTH_SCALE_FACTOR

    # 3) Auf neue offene DXF anwenden
    new_dxf_files = [f for f in os.listdir(NEW_DXF_DIR)
                     if f.lower().endswith(".dxf")]
    if not new_dxf_files:
        print("Keine neuen DXF im NEW_DXF_DIR gefunden.")
        return

    for f in new_dxf_files:
        dxf_path = os.path.join(NEW_DXF_DIR, f)
        try:
            generate_fertigungs_txt_for_open(dxf_path, length_scale, laser_frac)
        except Exception as e:
            print(f"⚠️ Fehler bei {f}: {e}")


if __name__ == "__main__":
    main()
