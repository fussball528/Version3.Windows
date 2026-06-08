#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Batch-Cleaner fuer offene Schloss-DXF.

Verhalten:
- liest DXF-Dateien aus einem Input-Ordner
- waehlt die laengste relevante Kontur
- falls Kontur geschlossen ist und 2 Bruecken-Segmente mit Blechdicke erkannt
  werden, wird wie im "Offen_Clean"-Workflow in eine offene Linie gesplittet
- schreibt pro Datei genau eine offene LWPOLYLINE in den Output-Ordner
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
import itertools
from pathlib import Path

import ezdxf

DEFAULT_INPUT_DIR = "/Users/jonahhoke/Desktop/praxisprojekt2/neu/Output_DXF_Offen_SingleLine"
DEFAULT_OUTPUT_DIR = "/Users/jonahhoke/Desktop/praxisprojekt2/neu/Daten_fertig/Output_DXF_Offen_Clean"
DEFAULT_SCALE = 1000.0


def _pick_directory(title: str, initial_dir: str | None = None) -> Path | None:
    try:
        import tkinter as tk
        from tkinter import filedialog
    except Exception:
        return None

    root = tk.Tk()
    root.withdraw()
    try:
        selected = filedialog.askdirectory(
            title=title,
            initialdir=initial_dir if initial_dir else None,
            mustexist=True,
        )
    finally:
        root.destroy()
    if not selected:
        return None
    return Path(selected)


def polyline_length(points: list[tuple[float, float]], closed: bool = False) -> float:
    if len(points) < 2:
        return 0.0
    total = 0.0
    for i in range(len(points) - 1):
        x0, y0 = points[i]
        x1, y1 = points[i + 1]
        total += math.hypot(x1 - x0, y1 - y0)
    if closed:
        x0, y0 = points[-1]
        x1, y1 = points[0]
        total += math.hypot(x1 - x0, y1 - y0)
    return total


def strip_closed_tail(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    if len(points) > 1 and points[0] == points[-1]:
        return points[:-1]
    return points


def dedupe_consecutive(points: list[tuple[float, float]], eps: float = 1e-9) -> list[tuple[float, float]]:
    if not points:
        return []
    out = [points[0]]
    for p in points[1:]:
        q = out[-1]
        if abs(p[0] - q[0]) > eps or abs(p[1] - q[1]) > eps:
            out.append(p)
    return out


def scale_points(points: list[tuple[float, float]], factor: float) -> list[tuple[float, float]]:
    if factor == 1.0:
        return points
    return [(float(x) * factor, float(y) * factor) for x, y in points]


def _close_xy(a: tuple[float, float], b: tuple[float, float], tol: float) -> bool:
    return abs(a[0] - b[0]) <= tol and abs(a[1] - b[1]) <= tol


def _build_chain_from_lines(
    line_segments: list[tuple[tuple[float, float], tuple[float, float]]],
    tol: float = 1e-3,
) -> list[tuple[float, float]] | None:
    """Verbindet LINE-Segmente zu einer moeglichst langen Kette."""
    if not line_segments:
        return None

    segs = list(line_segments)
    p0, p1 = segs[0]
    chain = [p0, p1]
    used = [False] * len(segs)
    used[0] = True

    # Vorwaerts erweitern
    grown = True
    while grown:
        grown = False
        for i, (a, b) in enumerate(segs):
            if used[i]:
                continue
            if _close_xy(chain[-1], a, tol):
                chain.append(b)
                used[i] = True
                grown = True
                break
            if _close_xy(chain[-1], b, tol):
                chain.append(a)
                used[i] = True
                grown = True
                break

    # Rueckwaerts erweitern
    grown = True
    while grown:
        grown = False
        for i, (a, b) in enumerate(segs):
            if used[i]:
                continue
            if _close_xy(chain[0], a, tol):
                chain.insert(0, b)
                used[i] = True
                grown = True
                break
            if _close_xy(chain[0], b, tol):
                chain.insert(0, a)
                used[i] = True
                grown = True
                break

    if len(chain) < 2:
        return None
    return dedupe_consecutive(chain)


def _build_all_chains_from_lines(
    line_segments: list[tuple[tuple[float, float], tuple[float, float]]],
    tol: float = 1e-3,
) -> list[list[tuple[float, float]]]:
    """Baut mehrere Ketten aus LINE-Segmenten (nicht nur die erste)."""
    if not line_segments:
        return []

    segs = list(line_segments)
    n = len(segs)
    used = [False] * n
    chains: list[list[tuple[float, float]]] = []

    for start_idx in range(n):
        if used[start_idx]:
            continue
        p0, p1 = segs[start_idx]
        chain = [p0, p1]
        used[start_idx] = True

        grown = True
        while grown:
            grown = False
            for i, (a, b) in enumerate(segs):
                if used[i]:
                    continue
                if _close_xy(chain[-1], a, tol):
                    chain.append(b)
                    used[i] = True
                    grown = True
                    break
                if _close_xy(chain[-1], b, tol):
                    chain.append(a)
                    used[i] = True
                    grown = True
                    break

        grown = True
        while grown:
            grown = False
            for i, (a, b) in enumerate(segs):
                if used[i]:
                    continue
                if _close_xy(chain[0], a, tol):
                    chain.insert(0, b)
                    used[i] = True
                    grown = True
                    break
                if _close_xy(chain[0], b, tol):
                    chain.insert(0, a)
                    used[i] = True
                    grown = True
                    break

        chain = dedupe_consecutive(chain)
        if len(chain) >= 2:
            chains.append(chain)

    return chains


def _resample_polyline(points: list[tuple[float, float]], n: int) -> list[tuple[float, float]]:
    pts = dedupe_consecutive(points)
    if len(pts) < 2:
        return pts[:]
    if n <= 2:
        return [pts[0], pts[-1]]

    seg_lens = []
    cum = [0.0]
    for i in range(len(pts) - 1):
        l = math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        seg_lens.append(l)
        cum.append(cum[-1] + l)
    total = cum[-1]
    if total <= 1e-12:
        return [pts[0] for _ in range(n)]

    def point_at_s(s: float) -> tuple[float, float]:
        if s <= 0.0:
            return pts[0]
        if s >= total:
            return pts[-1]
        for i in range(len(seg_lens)):
            s0 = cum[i]
            s1 = cum[i + 1]
            if s <= s1 or i == len(seg_lens) - 1:
                if s1 <= s0 + 1e-12:
                    return pts[i]
                t = (s - s0) / (s1 - s0)
                x = pts[i][0] + t * (pts[i + 1][0] - pts[i][0])
                y = pts[i][1] + t * (pts[i + 1][1] - pts[i][1])
                return (x, y)
        return pts[-1]

    out: list[tuple[float, float]] = []
    for k in range(n):
        s = total * (k / (n - 1))
        out.append(point_at_s(s))
    return out


def _orient_pair(
    a: list[tuple[float, float]],
    b: list[tuple[float, float]],
) -> tuple[list[tuple[float, float]], list[tuple[float, float]]]:
    if len(a) < 2 or len(b) < 2:
        return a, b
    d_same = math.hypot(a[0][0] - b[0][0], a[0][1] - b[0][1]) + math.hypot(
        a[-1][0] - b[-1][0], a[-1][1] - b[-1][1]
    )
    d_flip = math.hypot(a[0][0] - b[-1][0], a[0][1] - b[-1][1]) + math.hypot(
        a[-1][0] - b[0][0], a[-1][1] - b[0][1]
    )
    if d_flip < d_same:
        return a, list(reversed(b))
    return a, b


def _try_build_centerline_from_open_pair(
    cands: list[dict],
    thickness_mm: float,
) -> tuple[list[tuple[float, float]] | None, str]:
    """
    Erkennt 2 parallele offene Linien (Blechdicke) und bildet eine Mittellinie.
    """
    opens = [c for c in cands if not c.get("closed") and len(c.get("points", [])) >= 2]
    if len(opens) < 2:
        return None, "not_enough_open_candidates"

    opens = sorted(opens, key=lambda c: polyline_length(c["points"], closed=False), reverse=True)
    a = opens[0]["points"]
    b = opens[1]["points"]

    la = polyline_length(a, closed=False)
    lb = polyline_length(b, closed=False)
    if la <= 1e-9 or lb <= 1e-9:
        return None, "degenerate_open_lengths"
    ratio = max(la, lb) / max(min(la, lb), 1e-9)
    if ratio > 1.35:
        return None, f"open_length_ratio_too_large({ratio:.3f})"

    a, b = _orient_pair(a, b)

    va = (a[-1][0] - a[0][0], a[-1][1] - a[0][1])
    vb = (b[-1][0] - b[0][0], b[-1][1] - b[0][1])
    na = math.hypot(va[0], va[1])
    nb = math.hypot(vb[0], vb[1])
    if na > 1e-9 and nb > 1e-9:
        dot = (va[0] * vb[0] + va[1] * vb[1]) / (na * nb)
        dot = max(-1.0, min(1.0, dot))
        ang = abs(math.degrees(math.acos(dot)))
        if ang > 35.0:
            return None, f"open_angle_too_large({ang:.2f}deg)"

    n = int(max(80, min(600, max(len(a), len(b)) * 3)))
    ra = _resample_polyline(a, n)
    rb = _resample_polyline(b, n)

    dists = [math.hypot(pa[0] - pb[0], pa[1] - pb[1]) for pa, pb in zip(ra, rb)]
    if not dists:
        return None, "no_sample_distances"
    d_mean = sum(dists) / len(dists)
    # Abstand sollte in der Groessenordnung der Dicke liegen (breit toleriert)
    if thickness_mm > 1e-9 and (d_mean < 0.15 * thickness_mm or d_mean > 8.0 * thickness_mm):
        return None, f"open_pair_distance_out_of_range({d_mean:.4f})"

    center = [((pa[0] + pb[0]) * 0.5, (pa[1] + pb[1]) * 0.5) for pa, pb in zip(ra, rb)]
    center = dedupe_consecutive(center, eps=1e-8)
    if len(center) < 2:
        return None, "centerline_too_short"

    return center, f"centerline_from_open_pair(d_mean={d_mean:.4f},n={n})"


def collect_polyline_candidates(dxf_path: Path) -> list[dict]:
    doc = ezdxf.readfile(dxf_path)
    msp = doc.modelspace()
    cands: list[dict] = []

    for e in msp.query("LWPOLYLINE"):
        pts = [(float(x), float(y)) for x, y, *_ in e.get_points()]
        if len(pts) >= 2:
            cands.append(
                {
                    "points": dedupe_consecutive(pts),
                    "closed": bool(getattr(e, "closed", False)),
                    "src": "LWPOLYLINE",
                }
            )

    for e in msp.query("POLYLINE"):
        try:
            pts = [(float(v.dxf.location.x), float(v.dxf.location.y)) for v in e.vertices]
        except Exception:
            continue
        if len(pts) >= 2:
            cands.append(
                {
                    "points": dedupe_consecutive(pts),
                    "closed": bool(getattr(e, "is_closed", False)),
                    "src": "POLYLINE",
                }
            )

    # Fallback: LINE-Segmente zu einer Kette verbinden
    line_segments: list[tuple[tuple[float, float], tuple[float, float]]] = []
    for e in msp.query("LINE"):
        try:
            s = e.dxf.start
            t = e.dxf.end
            p0 = (float(s[0]), float(s[1]))
            p1 = (float(t[0]), float(t[1]))
            if p0 != p1:
                line_segments.append((p0, p1))
        except Exception:
            continue

    if line_segments:
        for chain in _build_all_chains_from_lines(line_segments, tol=1e-3):
            closed = _close_xy(chain[0], chain[-1], 1e-3)
            cands.append(
                {
                    "points": chain,
                    "closed": closed,
                    "src": "LINE_CHAIN",
                }
            )

    return cands


def split_closed_by_thickness(
    points: list[tuple[float, float]],
    thickness_mm: float,
    tol_mm: float,
    prefer: str = "shorter",
) -> tuple[list[tuple[float, float]], dict]:
    pts = strip_closed_tail(points)
    n = len(pts)
    if n < 4:
        raise ValueError("Zu wenige Punkte fuer Split.")

    seg_lengths = []
    for i in range(n):
        j = (i + 1) % n
        seg_lengths.append(math.hypot(pts[j][0] - pts[i][0], pts[j][1] - pts[i][1]))

    lo = thickness_mm - tol_mm
    hi = thickness_mm + tol_mm
    cands = [i for i, L in enumerate(seg_lengths) if lo <= L <= hi]
    if len(cands) < 2:
        raise ValueError(f"Bruecken-Segmente erwartet>=2, gefunden={len(cands)}")

    def arc(start_idx: int, end_idx: int) -> list[tuple[float, float]]:
        idx = start_idx
        out = [pts[idx]]
        while idx != end_idx:
            idx = (idx + 1) % n
            out.append(pts[idx])
        return out

    # Bei >2 Kandidaten: bestes Brueckenpaar waehlen.
    # Heuristik: die zwei resultierenden Loops sollen "plausibel" sein
    # (nicht winzig) und moeglichst aehnliche Groessenordnung haben.
    best_pair = None
    best_loop_a = None
    best_loop_b = None
    best_len_a = 0.0
    best_len_b = 0.0
    best_score = float("inf")
    min_loop_len = max(5.0 * max(thickness_mm, 1e-9), 1e-6)

    for i1, i2 in itertools.combinations(sorted(cands), 2):
        loop_a = arc((i1 + 1) % n, i2)
        loop_b = arc((i2 + 1) % n, i1)
        len_a = polyline_length(loop_a, closed=False)
        len_b = polyline_length(loop_b, closed=False)

        if len_a < min_loop_len or len_b < min_loop_len:
            continue
        rel_diff = abs(len_a - len_b) / max(max(len_a, len_b), 1e-9)
        score = rel_diff
        if score < best_score:
            best_score = score
            best_pair = [i1, i2]
            best_loop_a = loop_a
            best_loop_b = loop_b
            best_len_a = len_a
            best_len_b = len_b

    if best_pair is None:
        raise ValueError(f"Kein gueltiges Brueckenpaar aus {len(cands)} Kandidaten gefunden")

    loop_a = best_loop_a
    loop_b = best_loop_b
    len_a = best_len_a
    len_b = best_len_b

    if prefer == "longer":
        chosen = loop_a if len_a >= len_b else loop_b
        which = "longer"
    else:
        chosen = loop_a if len_a <= len_b else loop_b
        which = "shorter"

    chosen = dedupe_consecutive(chosen)
    if len(chosen) < 2:
        raise ValueError("Split ergab ungueltige offene Linie.")

    return chosen, {
        "bridge_indices": cands,
        "selected_bridge_pair": best_pair,
        "len_a": len_a,
        "len_b": len_b,
        "selected": which,
    }


def pick_best_candidate(cands: list[dict]) -> dict:
    open_cands = [c for c in cands if not c["closed"]]
    if open_cands:
        return max(open_cands, key=lambda c: polyline_length(c["points"], closed=False))
    return max(cands, key=lambda c: polyline_length(c["points"], closed=True))


def write_open_dxf(out_path: Path, points: list[tuple[float, float]], layer: str = "SCHLOSS_OFFEN_CLEAN") -> None:
    out_doc = ezdxf.new("R2010")
    out_msp = out_doc.modelspace()
    out_msp.add_lwpolyline(points, format="xy", close=False, dxfattribs={"layer": layer})
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_doc.saveas(out_path)


def process_one(
    in_path: Path,
    out_path: Path,
    thickness_mm: float,
    tol_mm: float,
    prefer: str,
    layer: str,
    scale: float,
) -> dict:
    info = {
        "file": in_path.name,
        "status": "ok",
        "source_type": "",
        "input_closed": "",
        "mode": "",
        "points_out": 0,
        "message": "",
    }
    try:
        cands = collect_polyline_candidates(in_path)
        if not cands:
            raise ValueError("Keine LWPOLYLINE/POLYLINE/LINE-Kette gefunden.")

        # Alle Kandidaten einheitlich skalieren (wichtig fuer Dicke/Toleranz).
        cands_scaled = []
        for c in cands:
            cands_scaled.append(
                {
                    "points": dedupe_consecutive(scale_points(c["points"], scale)),
                    "closed": bool(c["closed"]),
                    "src": c["src"],
                }
            )

        # Dicke/Toleranz an die Geometrie-Skalierung koppeln.
        eff_thickness = thickness_mm * scale
        eff_tol = tol_mm * scale

        centerline, centerline_msg = _try_build_centerline_from_open_pair(
            cands_scaled, thickness_mm=eff_thickness
        )
        if centerline is not None:
            out_pts = centerline
            info["source_type"] = "OPEN_PAIR_CENTERLINE"
            info["input_closed"] = "False"
            info["mode"] = "centerline_from_open_pair"
            info["message"] = centerline_msg
            closed = False
        else:
            best = pick_best_candidate(cands_scaled)
            pts = dedupe_consecutive(best["points"])
            closed = bool(best["closed"])

            info["source_type"] = best["src"]
            info["input_closed"] = str(closed)

            if closed:
                try:
                    out_pts, dbg = split_closed_by_thickness(
                        pts, thickness_mm=eff_thickness, tol_mm=eff_tol, prefer=prefer
                    )
                    info["mode"] = f"split_{dbg['selected']}"
                    info["message"] = (
                        f"bridges={dbg['bridge_indices']}, selected_pair={dbg.get('selected_bridge_pair')}"
                    )
                except Exception as e:
                    # Fallback: Kontur als offene Linie ohne letzten Punkt
                    out_pts = strip_closed_tail(pts)
                    info["mode"] = "fallback_open_from_closed"
                    info["message"] = str(e)
            else:
                out_pts = strip_closed_tail(pts)
                info["mode"] = "keep_open"

        out_pts = dedupe_consecutive(out_pts)
        if len(out_pts) < 2:
            raise ValueError("Ausgabe hat < 2 Punkte.")

        write_open_dxf(out_path, out_pts, layer=layer)
        info["points_out"] = len(out_pts)
        return info
    except Exception as e:
        info["status"] = "error"
        info["message"] = str(e)
        return info


def main() -> None:
    ap = argparse.ArgumentParser(description="Bereinigt offene Schloss-DXF im Batch.")
    ap.add_argument(
        "--input-dir",
        default=DEFAULT_INPUT_DIR,
        help=f"Ordner mit Eingabe-DXF (Default: {DEFAULT_INPUT_DIR})",
    )
    ap.add_argument(
        "--output-dir",
        default=DEFAULT_OUTPUT_DIR,
        help=f"Ordner fuer bereinigte Ausgabe-DXF (Default: {DEFAULT_OUTPUT_DIR})",
    )
    ap.add_argument("--pattern", default="*.dxf", help="Dateimuster (Default: *.dxf)")
    ap.add_argument("--recursive", action="store_true", help="Input rekursiv durchsuchen")
    ap.add_argument("--thickness", type=float, default=0.5, help="Blechdicke in mm (Default: 0.5)")
    ap.add_argument("--tol", type=float, default=0.01, help="Toleranz in mm (Default: 0.01)")
    ap.add_argument(
        "--prefer",
        choices=("shorter", "longer"),
        default="shorter",
        help="Bei Split kuerzere oder laengere Linie nehmen (Default: shorter)",
    )
    ap.add_argument("--suffix", default="", help="Optionales Suffix fuer Ausgabedatei")
    ap.add_argument("--layer", default="SCHLOSS_OFFEN_CLEAN", help="Layername der Ausgabelinie")
    ap.add_argument(
        "--scale",
        type=float,
        default=DEFAULT_SCALE,
        help=f"Koordinatenskalierung fuer Input->Output (Default: {DEFAULT_SCALE})",
    )
    ap.add_argument(
        "--choose-folders",
        action="store_true",
        help="Input/Output-Ordner per Dialog waehlen",
    )
    ap.add_argument(
        "--report-csv",
        default="clean_report.csv",
        help="CSV-Reportname im Output-Ordner (Default: clean_report.csv)",
    )
    args = ap.parse_args()

    # Komfort: ohne CLI-Parameter automatisch Ordnerdialog anbieten.
    use_picker = args.choose_folders or len(sys.argv) == 1
    if use_picker:
        picked_in = _pick_directory("Input-Ordner mit DXF waehlen", initial_dir=args.input_dir)
        if picked_in is None:
            raise SystemExit("Abgebrochen: Kein Input-Ordner gewaehlt.")
        picked_out = _pick_directory("Output-Ordner waehlen", initial_dir=args.output_dir)
        if picked_out is None:
            raise SystemExit("Abgebrochen: Kein Output-Ordner gewaehlt.")
        in_dir = picked_in
        out_dir = picked_out
    else:
        in_dir = Path(args.input_dir)
        out_dir = Path(args.output_dir)

    out_dir.mkdir(parents=True, exist_ok=True)

    if not in_dir.exists():
        raise SystemExit(f"Eingabeordner existiert nicht: {in_dir}")

    files = sorted(in_dir.rglob(args.pattern) if args.recursive else in_dir.glob(args.pattern))
    if not files:
        raise SystemExit(f"Keine Dateien gefunden in {in_dir} mit Pattern {args.pattern}")

    report_rows: list[dict] = []
    for in_path in files:
        out_name = f"{in_path.stem}{args.suffix}{in_path.suffix}"
        out_path = out_dir / out_name
        row = process_one(
            in_path=in_path,
            out_path=out_path,
            thickness_mm=args.thickness,
            tol_mm=args.tol,
            prefer=args.prefer,
            layer=args.layer,
            scale=args.scale,
        )
        report_rows.append(row)
        if row["status"] == "ok":
            print(f"✅ {in_path.name} -> {out_name} ({row['mode']})")
        else:
            print(f"❌ {in_path.name}: {row['message']}")

    report_path = out_dir / args.report_csv
    with report_path.open("w", newline="", encoding="utf-8") as f:
        wr = csv.DictWriter(
            f,
            fieldnames=["file", "status", "source_type", "input_closed", "mode", "points_out", "message"],
        )
        wr.writeheader()
        wr.writerows(report_rows)

    ok = sum(1 for r in report_rows if r["status"] == "ok")
    err = len(report_rows) - ok
    print(f"\nFertig. OK={ok}, Fehler={err}")
    print(f"Report: {report_path}")


if __name__ == "__main__":
    main()
