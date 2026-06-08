#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
rahmen_offen_geschlossen_einzel.py

Pipeline:
1. Du wählst EINEN Rahmen-DXF per Dialog.
2. Skript:
   - lädt 'paar_analyse_rahmen_offen.csv',
   - sucht das beste Template-Paar (Rahmen ↔ offenes Schloss),
   - lädt das Template-Schloss-DXF,
   - skaliert die Schloss-Kontur auf den neuen Rahmen (B/H-Verhältnis),
   - richtet das Schloss am Rahmen aus (Symmetrieachse + 1,5 mm Abstand),
   - speichert:
       * neues offenes Schloss (DXF),
       * Overlay-PNG (Rahmen + Schloss).
3. Danach wird automatisch dein Blechbiegungs-Skript
   'offen_zu2.py' aufgerufen, um ein GESCHLOSSENES Schloss
   aus dem neuen offenen Schloss + Rahmen zu erzeugen.
"""

from pathlib import Path
import math
import csv
import subprocess
import json
from bisect import bisect_right

import ezdxf
import matplotlib.pyplot as plt
import importlib.util

# Optional GUI für Dateiauswahl
try:
    import tkinter as tk
    from tkinter import filedialog
    HAS_TK = True
except Exception:
    HAS_TK = False

# --- Pfade an dein Projekt angepasst ---
BASE_DIR = Path("/Users/jonahhoke/Desktop/praxisprojekt2/neu/Daten_fertig")
PAIR_CSV = BASE_DIR / "paar_analyse_rahmen_offen.csv"

SEARCH_ROOT = Path("/Users/jonahhoke/Desktop/praxisprojekt2/neu")

OUTPUT_ROOT = Path("/Users/jonahhoke/Desktop/praxisprojekt2/GUI")
OUT_DIR = OUTPUT_ROOT / "Einzel_Offen_mit_Rahmen"
OUT_DIR.mkdir(parents=True, exist_ok=True)

# Pfad zu deinem Blechbiegungs-Skript, das aus offen → geschlossen macht
OFFEN_ZU_SCRIPT = Path(
    "/Users/jonahhoke/Desktop/praxisprojekt2/ki_Training/Programme_Blechbiegung/offen_zu2.py"
)

# Python aus deinem venv
PYTHON_BIN = Path("/Users/jonahhoke/Desktop/praxisprojekt2/env/bin/python")

GAP_MM = 1.5  # Abstand zwischen Rahmen und Schloss
MAIN_BEND_ANGLE_DEG = 5.0  # Schwellwert für Hauptbiegung (Grad)
MAIN_BEND_MIN_GAP = 3  # Mindestabstand in Punkten zwischen Hauptbiegungen
ENABLE_MAIN_EDIT = True  # GUI-Tabelle für Hauptsegmente/Hauptbiegungen
EXTRA_MID_BEND = False  # zusätzliche Hauptbiegung auf dem mittleren Hauptsegment
MAIN_EDIT_HOST = None  # optionales Tk-Frame für eingebetteten Editor
MAIN_EDIT_ON_APPLY = None  # Callback nach Übernehmen
MAIN_EDIT_ON_RESET = None  # Optionaler Reset-Callback
MAIN_EDIT_APPLY = False
MAIN_EDIT_VALUES = None
MAIN_EDIT_MODEL = None
MAIN_EDIT_BASE_POINTS = None

# Optional: gleiche Hauptbiegungs-Logik wie in 9_12_real.py (0,5-mm-Cluster)
PAIRANALYSE_PATH = Path("/Users/jonahhoke/Desktop/praxisprojekt2/ki_Training/Programme_Blechbiegung/paaranalyse.py")
PAIR_ANALYSE_AVAILABLE = False
extract_bend_features_open = None
BEND_SEG_MAX_LEN_MM = 0.5
try:
    if PAIRANALYSE_PATH.exists():
        spec = importlib.util.spec_from_file_location("paaranalyse", PAIRANALYSE_PATH)
        if spec and spec.loader:
            _pa = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(_pa)
            if hasattr(_pa, "extract_bend_features_open"):
                extract_bend_features_open = _pa.extract_bend_features_open
                BEND_SEG_MAX_LEN_MM = float(getattr(_pa, "BEND_SEG_MAX_LEN_MM", BEND_SEG_MAX_LEN_MM))
                PAIR_ANALYSE_AVAILABLE = True
except Exception:
    PAIR_ANALYSE_AVAILABLE = False


# ---------------- Hilfsfunktionen ----------------

def _scale_meta_path(png_path: Path) -> Path:
    return png_path.with_suffix(".scale.json")


def _compute_mm_per_px_from_axes(ax, fig) -> float | None:
    try:
        fig.canvas.draw()
        bbox = ax.get_window_extent()
        w_px = max(1.0, float(bbox.width))
        h_px = max(1.0, float(bbox.height))
        x0, x1 = ax.get_xlim()
        y0, y1 = ax.get_ylim()
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        if dx <= 1e-9 or dy <= 1e-9:
            return None
        mm_per_px_x = dx / w_px
        mm_per_px_y = dy / h_px
        # Korrektur: bisher war der Maßstab ~2x zu groß
        return (mm_per_px_x + mm_per_px_y) * 0.25
    except Exception:
        return None


def _write_png_scale_meta(png_path: Path, mm_per_px: float, source: str | None = None):
    try:
        meta = {"mm_per_px": float(mm_per_px), "source": source or "axes", "scale_version": 2}
        _scale_meta_path(png_path).write_text(json.dumps(meta, indent=2), encoding="utf-8")
    except Exception:
        pass


def _save_fig_supersampled(fig, ax, out_png: Path, dpi: int = 200, scale: int = 2, source: str | None = None):
    """Speichert eine Matplotlib-Figur supersampled und schreibt mm/px-Meta."""
    mm_per_px = _compute_mm_per_px_from_axes(ax, fig)
    try:
        from PIL import Image
        pil_available = True
    except Exception:
        pil_available = False

    if not pil_available:
        fig.savefig(out_png, dpi=max(1, int(dpi * scale)))
        if mm_per_px is not None:
            _write_png_scale_meta(out_png, mm_per_px / max(1, scale), source=source or "supersample")
        return

    try:
        tmp_path = out_png.with_name(out_png.stem + "_hires.png")
        fig.savefig(tmp_path, dpi=max(1, int(dpi * scale)))
        img = Image.open(tmp_path)
        target_w = max(1, int(img.width / max(1, scale)))
        target_h = max(1, int(img.height / max(1, scale)))
        img = img.resize((target_w, target_h), Image.LANCZOS)
        img.save(out_png)
        try:
            tmp_path.unlink()
        except Exception:
            pass
        if mm_per_px is not None:
            _write_png_scale_meta(out_png, mm_per_px, source=source or "supersample")
    except Exception:
        fig.savefig(out_png, dpi=dpi)
        if mm_per_px is not None:
            _write_png_scale_meta(out_png, mm_per_px, source=source or "supersample_fallback")


def collect_points_for_bbox(path: Path):
    """Sammelt Punkte aus LWPOLYLINE, LINE und SPLINE für Bounding-Box-Bestimmung."""
    try:
        doc = ezdxf.readfile(path)
    except Exception as e:
        print(f"❌ Fehler beim Lesen DXF {path.name}: {e}")
        return []

    msp = doc.modelspace()
    pts = []

    for e in msp:
        t = e.dxftype()
        if t == "LWPOLYLINE":
            for v in e.get_points("xy"):
                pts.append((float(v[0]), float(v[1])))
        elif t == "LINE":
            try:
                s = e.dxf.start
                en = e.dxf.end
            except Exception:
                continue
            pts.append((float(s[0]), float(s[1])))
            pts.append((float(en[0]), float(en[1])))
        elif t == "SPLINE":
            try:
                spline = e
                approx = spline.approximate(segments=64)
                for p in approx:
                    pts.append((float(p[0]), float(p[1])))
            except Exception:
                try:
                    for p in spline.fit_points:
                        pts.append((float(p[0]), float(p[1])))
                except Exception:
                    continue

    return pts


def bbox_width_height(points):
    if not points:
        return 0.0, 0.0
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    return max(xs) - min(xs), max(ys) - min(ys)


def polyline_length(points, closed=False):
    if len(points) < 2:
        return 0.0
    L = 0.0
    for i in range(len(points) - 1):
        x0, y0 = points[i]
        x1, y1 = points[i + 1]
        L += math.hypot(x1 - x0, y1 - y0)
    if closed and points[0] != points[-1]:
        x0, y0 = points[-1]
        x1, y1 = points[0]
        L += math.hypot(x1 - x0, y1 - y0)
    return L


def cumulative_lengths(points):
    if len(points) < 2:
        return [0.0], 0.0
    cum = [0.0]
    total = 0.0
    for i in range(len(points) - 1):
        x1, y1 = points[i]
        x2, y2 = points[i + 1]
        total += math.hypot(x2 - x1, y2 - y1)
        cum.append(total)
    return cum, total


def _vec(a, b):
    return (b[0] - a[0], b[1] - a[1])


def _norm(v):
    return math.hypot(v[0], v[1])


def _unit(v):
    n = _norm(v)
    if n <= 1e-9:
        return (0.0, 0.0)
    return (v[0] / n, v[1] / n)


def _angle_signed(v1, v2):
    n1 = _norm(v1)
    n2 = _norm(v2)
    if n1 <= 1e-9 or n2 <= 1e-9:
        return 0.0
    cross = v1[0] * v2[1] - v1[1] * v2[0]
    dot = v1[0] * v2[0] + v1[1] * v2[1]
    return math.atan2(cross, dot)


def _rotate(v, ang_rad):
    ca = math.cos(ang_rad)
    sa = math.sin(ang_rad)
    return (v[0] * ca - v[1] * sa, v[0] * sa + v[1] * ca)


def _smallest_angle_deg(angle_rad: float) -> float:
    deg = abs(math.degrees(angle_rad))
    deg = deg % 360.0
    if deg > 180.0:
        deg = 360.0 - deg
    if deg > 90.0:
        deg = 180.0 - deg
    return deg


def _rotate_points_in_place(points, idx_start, idx_end, pivot, ang_rad):
    if idx_start > idx_end:
        return
    for k in range(idx_start, idx_end + 1):
        dx = points[k][0] - pivot[0]
        dy = points[k][1] - pivot[1]
        rx, ry = _rotate((dx, dy), ang_rad)
        points[k] = (pivot[0] + rx, pivot[1] + ry)


def _translate_points_in_place(points, idx_start, idx_end, vec):
    if idx_start > idx_end:
        return
    vx, vy = vec
    for k in range(idx_start, idx_end + 1):
        points[k] = (points[k][0] + vx, points[k][1] + vy)


def _segment_center(a, b):
    return (0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]))


def _reanchor_polyline_by_segment(points, seg_a_idx, seg_b_idx, target_center, target_dir):
    if not points or len(points) < 2:
        return
    if seg_a_idx < 0 or seg_b_idx >= len(points) or seg_a_idx >= seg_b_idx:
        return

    pa = points[seg_a_idx]
    pb = points[seg_b_idx]
    cur_center = _segment_center(pa, pb)
    cur_dir = _unit(_vec(pa, pb))
    tgt_dir = _unit(target_dir)

    # Erst Richtung des Segments wieder auf Soll ausrichten (starre Rotation).
    if _norm(cur_dir) > 1e-9 and _norm(tgt_dir) > 1e-9:
        ang = _angle_signed(cur_dir, tgt_dir)
        if abs(ang) > 1e-12:
            _rotate_points_in_place(points, 0, len(points) - 1, cur_center, ang)

    # Dann Segmentzentrum exakt auf Sollzentrum legen (starre Translation).
    pa2 = points[seg_a_idx]
    pb2 = points[seg_b_idx]
    cur_center2 = _segment_center(pa2, pb2)
    shift = (target_center[0] - cur_center2[0], target_center[1] - cur_center2[1])
    if abs(shift[0]) > 1e-12 or abs(shift[1]) > 1e-12:
        _translate_points_in_place(points, 0, len(points) - 1, shift)


def _find_fix_idx(points, axis_x):
    if not points:
        return 0
    best_idx = 0
    best_score = None
    for i, (x, y) in enumerate(points):
        score = (y, abs(x - axis_x))
        if best_score is None or score < best_score:
            best_score = score
            best_idx = i
    return best_idx


def _nearest_point_on_segment(p, a, b):
    ax, ay = a
    bx, by = b
    px, py = p
    vx = bx - ax
    vy = by - ay
    denom = vx * vx + vy * vy
    if denom <= 1e-18:
        return (ax, ay)
    t = ((px - ax) * vx + (py - ay) * vy) / denom
    t = max(0.0, min(1.0, t))
    return (ax + t * vx, ay + t * vy)


def _find_fix_segment_idx(points, axis_x, anchor_y):
    if not points or len(points) < 2:
        return 0
    target = (float(axis_x), float(anchor_y))
    best_idx = 0
    best_d2 = None
    for i in range(len(points) - 1):
        qx, qy = _nearest_point_on_segment(target, points[i], points[i + 1])
        d2 = (target[0] - qx) ** 2 + (target[1] - qy) ** 2
        if best_d2 is None or d2 < best_d2:
            best_d2 = d2
            best_idx = i
    return int(best_idx)


def _point_at_s(points, s):
    if not points:
        return None
    cum, total = cumulative_lengths(points)
    if total <= 1e-9:
        return points[0]
    if s <= 0.0:
        return points[0]
    if s >= total:
        return points[-1]
    idx = max(0, min(len(points) - 2, int(bisect_right(cum, s) - 1)))
    s0 = cum[idx]
    s1 = cum[idx + 1]
    t = (s - s0) / max(1e-9, (s1 - s0))
    x0, y0 = points[idx]
    x1, y1 = points[idx + 1]
    return (x0 + t * (x1 - x0), y0 + t * (y1 - y0))


def _insert_mid_bend_point(points, axis_x):
    if len(points) < 2:
        return points, None

    cum, total = cumulative_lengths(points)
    s_mid = 0.5 * total

    best_idx = None
    best_t = None
    best_score = None

    for i in range(len(points) - 1):
        x0, y0 = points[i]
        x1, y1 = points[i + 1]
        dx = x1 - x0
        if abs(dx) > 1e-9:
            t = (axis_x - x0) / dx
        else:
            t = 0.5
        if t < 0.0 or t > 1.0:
            continue
        s = cum[i] + t * (cum[i + 1] - cum[i])
        score = abs(s - s_mid)
        if best_score is None or score < best_score:
            best_score = score
            best_idx = i
            best_t = t

    if best_idx is None:
        # Fallback: nimm Segment mit minimalem Abstand zur Achse
        best_dist = None
        for i in range(len(points) - 1):
            x0, y0 = points[i]
            x1, y1 = points[i + 1]
            if abs(x1 - x0) <= 1e-9:
                t = 0.5
            else:
                t = (axis_x - x0) / (x1 - x0)
                t = max(0.0, min(1.0, t))
            x = x0 + t * (x1 - x0)
            dist = abs(x - axis_x)
            if best_dist is None or dist < best_dist:
                best_dist = dist
                best_idx = i
                best_t = t

    if best_idx is None:
        return points, None

    i = best_idx
    t = best_t if best_t is not None else 0.5
    x0, y0 = points[i]
    x1, y1 = points[i + 1]
    new_pt = (x0 + t * (x1 - x0), y0 + t * (y1 - y0))

    # Falls Punkt schon existiert, Index zurückgeben
    for k in range(1, len(points) - 1):
        if math.hypot(points[k][0] - new_pt[0], points[k][1] - new_pt[1]) < 1e-6:
            return points, k

    new_points = points[: i + 1] + [new_pt] + points[i + 1 :]
    return new_points, i + 1


def detect_main_bends(points, angle_thresh_deg=5.0, min_gap=3, forced_bends=None):
    if len(points) < 3:
        return []

    forced = forced_bends or []

    if PAIR_ANALYSE_AVAILABLE and extract_bend_features_open is not None:
        feats = extract_bend_features_open(points, bend_seg_max_len=BEND_SEG_MAX_LEN_MM)
        bend_centers = feats.get("bend_centers_s", []) or []
        bend_angles = feats.get("bend_angles_open_deg", []) or []
        if bend_centers:
            cum, _ = cumulative_lengths(points)
            bends = []
            for k, s_center in enumerate(bend_centers):
                idx = int(bisect_right(cum, s_center) - 1)
                idx = max(1, min(idx, len(points) - 2))
                ang_deg = bend_angles[k] if k < len(bend_angles) else angle_thresh_deg
                if abs(ang_deg) < angle_thresh_deg:
                    continue
                bends.append(idx)
            if bends or forced:
                return sorted(set(bends + forced))

    cands = []
    for i in range(1, len(points) - 1):
        v1 = _vec(points[i], points[i - 1])
        v2 = _vec(points[i], points[i + 1])
        ang = _angle_signed(v1, v2)
        deg = abs(math.degrees(ang))
        if deg >= angle_thresh_deg:
            cands.append((i, deg))

    if not cands:
        return []

    cands.sort(key=lambda t: t[0])
    grouped = []
    group = [cands[0]]
    for item in cands[1:]:
        if item[0] - group[-1][0] <= min_gap:
            group.append(item)
        else:
            grouped.append(group)
            group = [item]
    grouped.append(group)

    bends = []
    for g in grouped:
        best = max(g, key=lambda t: t[1])
        bends.append(best[0])
    return sorted(set(bends + forced))


def _segment_transform(points, old_start, old_end, new_start, new_end):
    old_vec = _vec(old_start, old_end)
    new_vec = _vec(new_start, new_end)
    old_len = _norm(old_vec)
    new_len = _norm(new_vec)

    if old_len <= 1e-9:
        return [new_start for _ in points]

    scale = new_len / old_len
    ang = _angle_signed(old_vec, new_vec)

    out = []
    for p in points:
        r = (p[0] - old_start[0], p[1] - old_start[1])
        r = _rotate(r, ang)
        r = (r[0] * scale, r[1] * scale)
        out.append((new_start[0] + r[0], new_start[1] + r[1]))
    return out


def _build_main_edit_model(points, forced_bends=None, mid_bend_idx=None):
    bends = detect_main_bends(points, MAIN_BEND_ANGLE_DEG, MAIN_BEND_MIN_GAP, forced_bends=forced_bends)
    if len(bends) < 1:
        return None

    kp_indices = [0] + bends + [len(points) - 1]
    kp_indices = sorted(set(kp_indices))
    if len(kp_indices) < 2:
        return None

    keypoints = [points[i] for i in kp_indices]
    seg_dirs = []
    seg_lens = []
    for i in range(len(keypoints) - 1):
        v = _vec(keypoints[i], keypoints[i + 1])
        seg_dirs.append(_unit(v))
        seg_lens.append(_norm(v))

    bend_signed = []
    bend_indices = []
    for i in range(1, len(seg_dirs)):
        ang = _angle_signed(seg_dirs[i - 1], seg_dirs[i])
        bend_signed.append(ang)
        bend_indices.append(kp_indices[i])

    mid_bend_pos = None
    if mid_bend_idx is not None:
        try:
            mid_bend_pos = bend_indices.index(mid_bend_idx)
        except ValueError:
            mid_bend_pos = None

    return {
        "kp_indices": kp_indices,
        "keypoints": keypoints,
        "seg_dirs": seg_dirs,
        "seg_lens": seg_lens,
        "bend_signed": bend_signed,
        "bend_indices": bend_indices,
        "mid_bend_idx": mid_bend_idx,
        "mid_bend_pos": mid_bend_pos,
    }


def _build_main_edit_model_from_kp(points, kp_indices, mid_bend_idx=None):
    if not kp_indices or len(kp_indices) < 2:
        return None
    if max(kp_indices) >= len(points):
        return None
    keypoints = [points[i] for i in kp_indices]
    seg_dirs = []
    seg_lens = []
    for i in range(len(keypoints) - 1):
        v = _vec(keypoints[i], keypoints[i + 1])
        seg_dirs.append(_unit(v))
        seg_lens.append(_norm(v))

    bend_signed = []
    bend_indices = []
    for i in range(1, len(seg_dirs)):
        ang = _angle_signed(seg_dirs[i - 1], seg_dirs[i])
        bend_signed.append(ang)
        bend_indices.append(kp_indices[i])

    mid_bend_pos = None
    if mid_bend_idx is not None:
        try:
            mid_bend_pos = bend_indices.index(mid_bend_idx)
        except ValueError:
            mid_bend_pos = None

    return {
        "kp_indices": kp_indices,
        "keypoints": keypoints,
        "seg_dirs": seg_dirs,
        "seg_lens": seg_lens,
        "bend_signed": bend_signed,
        "bend_indices": bend_indices,
        "mid_bend_idx": mid_bend_idx,
        "mid_bend_pos": mid_bend_pos,
    }


def _apply_main_edits(points, model, delta_len, delta_ang):
    kp_indices = model["kp_indices"]
    seg_dirs = model["seg_dirs"]
    bend_signed = model["bend_signed"]
    bend_indices = model["bend_indices"]
    mid_bend_idx = model.get("mid_bend_idx")

    pts = list(points)
    axis_x = estimate_vertical_symmetry_axis_x(pts)
    fix_idx = _find_fix_idx(pts, axis_x)
    fix_point = pts[fix_idx]
    fix_seg_idx = _find_fix_segment_idx(pts, axis_x, fix_point[1])
    fix_seg_a = max(0, min(len(pts) - 2, int(fix_seg_idx)))
    fix_seg_b = fix_seg_a + 1
    fix_seg_target_a = points[fix_seg_a]
    fix_seg_target_b = points[fix_seg_b]
    fix_seg_target_center = _segment_center(fix_seg_target_a, fix_seg_target_b)
    fix_seg_target_dir = _unit(_vec(fix_seg_target_a, fix_seg_target_b))

    def _resample_segment(pts_list, a_idx, b_idx, new_a, new_b, orig_seg):
        if a_idx >= b_idx:
            return
        cum, total = cumulative_lengths(orig_seg)
        if total <= 1e-9:
            # Degeneriert: setze alle Punkte auf lineare Interp.
            for i in range(a_idx, b_idx + 1):
                t = 0.0 if b_idx == a_idx else (i - a_idx) / (b_idx - a_idx)
                pts_list[i] = (
                    new_a[0] + t * (new_b[0] - new_a[0]),
                    new_a[1] + t * (new_b[1] - new_a[1]),
                )
            return
        for i in range(a_idx, b_idx + 1):
            t = cum[i - a_idx] / total
            pts_list[i] = (
                new_a[0] + t * (new_b[0] - new_a[0]),
                new_a[1] + t * (new_b[1] - new_a[1]),
            )

    # Länge: segmentbasiert um das Fix-Segment.
    # Das Segment, das den Pivot/Fix-Bereich enthält, wird immer symmetrisch
    # an beiden Enden verändert, damit es sich nicht seitlich verschiebt.
    for i, base_dir in enumerate(seg_dirs):
        d = delta_len[i] if i < len(delta_len) else 0.0
        if abs(d) <= 1e-9:
            continue
        a = kp_indices[i]
        b = kp_indices[i + 1]
        # Originalsegment sichern
        orig_seg = pts[a : b + 1]
        p_a = orig_seg[0]
        p_b = orig_seg[-1]
        old_len = _norm(_vec(p_a, p_b))
        if old_len <= 1e-9:
            continue
        dir_vec = _unit(_vec(p_a, p_b))
        target_len = max(old_len + d, old_len * 0.05)
        d_eff = target_len - old_len
        contains_fix_segment = (a <= fix_seg_a and b >= fix_seg_b)
        if contains_fix_segment:
            # Fix-Segment: symmetrisch an beiden Enden kürzen/verlängern.
            shift = d_eff / 2.0
            new_a = (p_a[0] - dir_vec[0] * shift, p_a[1] - dir_vec[1] * shift)
            new_b = (p_b[0] + dir_vec[0] * shift, p_b[1] + dir_vec[1] * shift)
            delta_a = (new_a[0] - p_a[0], new_a[1] - p_a[1])
            delta_b = (new_b[0] - p_b[0], new_b[1] - p_b[1])
            if a > 0:
                _translate_points_in_place(pts, 0, a - 1, delta_a)
            if b + 1 <= len(pts) - 1:
                _translate_points_in_place(pts, b + 1, len(pts) - 1, delta_b)
            _resample_segment(pts, a, b, new_a, new_b, orig_seg)
        elif b <= fix_seg_a:
            # linke Seite: nahe Ende (b) bleibt, äußeres Ende (a) wandert
            delta_vec = (-dir_vec[0] * d_eff, -dir_vec[1] * d_eff)
            if a > 0:
                _translate_points_in_place(pts, 0, a - 1, delta_vec)
            new_a = (p_a[0] + delta_vec[0], p_a[1] + delta_vec[1])
            new_b = p_b
            _resample_segment(pts, a, b, new_a, new_b, orig_seg)
        elif a >= fix_seg_b:
            # rechte Seite: nahe Ende (a) bleibt, äußeres Ende (b) wandert
            delta_vec = (dir_vec[0] * d_eff, dir_vec[1] * d_eff)
            if b + 1 <= len(pts) - 1:
                _translate_points_in_place(pts, b + 1, len(pts) - 1, delta_vec)
            new_a = p_a
            new_b = (p_b[0] + delta_vec[0], p_b[1] + delta_vec[1])
            _resample_segment(pts, a, b, new_a, new_b, orig_seg)

    # Winkel: rotiere nur den jeweiligen Arm ab der Biegung
    left_items = []
    right_items = []
    mid_delta = None
    for i, idx in enumerate(bend_indices):
        d = delta_ang[i] if i < len(delta_ang) else 0.0
        if abs(d) <= 1e-9:
            continue
        if mid_bend_idx is not None and idx == mid_bend_idx:
            mid_delta = d
            continue
        if idx <= fix_seg_a:
            ang = math.radians(d)
            if abs(ang) > 1e-12:
                left_items.append((idx, ang))
        elif idx >= fix_seg_b:
            ang = -math.radians(d)
            if abs(ang) > 1e-12:
                right_items.append((idx, ang))

    left = sorted(left_items, key=lambda t: t[0], reverse=True)
    right = sorted(right_items, key=lambda t: t[0])

    for idx, ang in left:
        pivot = pts[idx]
        _rotate_points_in_place(pts, 0, idx, pivot, ang)

    for idx, ang in right:
        pivot = pts[idx]
        _rotate_points_in_place(pts, idx, len(pts) - 1, pivot, ang)

    if mid_delta is not None and mid_bend_idx is not None:
        pivot = pts[mid_bend_idx]
        ang = math.radians(mid_delta)
        _rotate_points_in_place(pts, 0, mid_bend_idx, pivot, ang)
        _rotate_points_in_place(pts, mid_bend_idx, len(pts) - 1, pivot, -ang)

    # Pivot-Segment hart auf Soll-Lage zurücklegen (starr, ohne Verformung):
    # Zentrum + Richtung wie vor der Edit-Operation, Länge bleibt die neue Länge.
    _reanchor_polyline_by_segment(
        pts,
        fix_seg_a,
        fix_seg_b,
        fix_seg_target_center,
        fix_seg_target_dir,
    )

    return pts


def edit_main_segments_and_bends(points):
    if not HAS_TK or not ENABLE_MAIN_EDIT:
        return points

    global MAIN_EDIT_MODEL, MAIN_EDIT_BASE_POINTS

    model = None
    use_locked = (
        MAIN_EDIT_MODEL is not None
        and MAIN_EDIT_BASE_POINTS is not None
        and not (EXTRA_MID_BEND and MAIN_EDIT_MODEL.get("mid_bend_idx") is None)
    )
    if use_locked:
        locked = _build_main_edit_model_from_kp(
            MAIN_EDIT_BASE_POINTS,
            MAIN_EDIT_MODEL["kp_indices"],
            MAIN_EDIT_MODEL.get("mid_bend_idx"),
        )
        if locked is not None:
            points = list(MAIN_EDIT_BASE_POINTS)
            model = locked
        else:
            MAIN_EDIT_MODEL = None
            MAIN_EDIT_BASE_POINTS = None

    if model is None:
        forced = []
        mid_idx = None
        if EXTRA_MID_BEND:
            axis_x = estimate_vertical_symmetry_axis_x(points)
            points, mid_idx = _insert_mid_bend_point(points, axis_x)
            if mid_idx is not None:
                forced.append(mid_idx)

        # Wenn ein Modell existiert, immer die gleichen KP-Indizes verwenden
        # (keine neuen Hauptbiegungen/Hauptsegmente durch Re-Detection erzeugen),
        # außer wenn eine zusätzliche Mittelbiegung neu eingefügt werden soll.
        if MAIN_EDIT_MODEL is not None and not (EXTRA_MID_BEND and MAIN_EDIT_MODEL.get("mid_bend_idx") is None):
            model = _build_main_edit_model_from_kp(
                points,
                MAIN_EDIT_MODEL["kp_indices"],
                MAIN_EDIT_MODEL.get("mid_bend_idx"),
            )
        else:
            model = _build_main_edit_model(points, forced_bends=forced, mid_bend_idx=mid_idx)
    if model is None:
        print("ℹ️ Keine Hauptbiegungen gefunden – keine Tabelle angezeigt.")
        return points

    # Wenn sich die Segment-/Biegungsanzahl geändert hat (z.B. durch Mittelbiegung),
    # Modell/Basispunkte neu setzen, damit die neuen Segmente editierbar sind.
    if (
        MAIN_EDIT_MODEL is None
        or len(model["seg_lens"]) != len(MAIN_EDIT_MODEL.get("seg_lens", []))
        or len(model["bend_signed"]) != len(MAIN_EDIT_MODEL.get("bend_signed", []))
        or (EXTRA_MID_BEND and MAIN_EDIT_MODEL.get("mid_bend_idx") is None)
    ):
        MAIN_EDIT_MODEL = model
        MAIN_EDIT_BASE_POINTS = list(points)

    applied_points = None
    if MAIN_EDIT_APPLY and MAIN_EDIT_VALUES:
        if MAIN_EDIT_MODEL is None or MAIN_EDIT_BASE_POINTS is None:
            MAIN_EDIT_MODEL = model
            MAIN_EDIT_BASE_POINTS = list(points)
        elif EXTRA_MID_BEND and MAIN_EDIT_MODEL.get("mid_bend_idx") is None:
            MAIN_EDIT_MODEL = model
            MAIN_EDIT_BASE_POINTS = list(points)

        applied_points = _apply_main_edits(
            MAIN_EDIT_BASE_POINTS,
            MAIN_EDIT_MODEL,
            MAIN_EDIT_VALUES["delta_len"],
            MAIN_EDIT_VALUES["delta_ang"],
        )
        MAIN_EDIT_BASE_POINTS = list(applied_points)
        MAIN_EDIT_MODEL = _build_main_edit_model_from_kp(
            MAIN_EDIT_BASE_POINTS,
            MAIN_EDIT_MODEL["kp_indices"],
            MAIN_EDIT_MODEL.get("mid_bend_idx"),
        )
        if MAIN_EDIT_MODEL is None:
            return applied_points
        points = applied_points
        model = MAIN_EDIT_MODEL
    else:
        if MAIN_EDIT_MODEL is None:
            MAIN_EDIT_BASE_POINTS = list(points)
            MAIN_EDIT_MODEL = model

    seg_lens = model["seg_lens"]
    bend_signed = model["bend_signed"]
    mid_bend_pos = model.get("mid_bend_pos")
    seg_count = len(seg_lens)
    bend_count = len(bend_signed)

    def _build_ui(parent):
        for child in parent.winfo_children():
            child.destroy()

        small_font = ("Helvetica", 8)
        info = (
            "Symmetrisch gekoppelt: gegenüberliegende Segmente/Biegungen werden automatisch mitgeändert.\n"
            "Delta-Werte sind in mm bzw. Grad (positiv = mehr, negativ = weniger)."
        )
        tk.Label(parent, text=info, justify="left", font=small_font).grid(
            row=1, column=0, columnspan=6, sticky="w", padx=4, pady=(2, 4)
        )

        seg_frame = tk.LabelFrame(parent, text="Hauptsegmente", font=small_font)
        seg_frame.grid(row=2, column=0, padx=4, pady=4, sticky="nsew")
        bend_frame = tk.LabelFrame(parent, text="Hauptbiegungen", font=small_font)
        bend_frame.grid(row=2, column=1, padx=4, pady=4, sticky="nsew")
        parent.grid_columnconfigure(0, weight=1)
        parent.grid_columnconfigure(1, weight=1)
        parent.grid_rowconfigure(2, weight=1)

        tk.Label(seg_frame, text="Segment", font=small_font).grid(row=0, column=0, sticky="w", padx=2)
        tk.Label(seg_frame, text="Länge (mm)", font=small_font).grid(row=0, column=1, sticky="w", padx=2)
        tk.Label(seg_frame, text="Δ Länge (mm)", font=small_font).grid(row=0, column=2, sticky="w", padx=2)

        seg_vars = []
        for i, base in enumerate(seg_lens):
            tk.Label(seg_frame, text=f"S{i + 1}", font=small_font).grid(row=i + 1, column=0, sticky="w", padx=2)
            tk.Label(seg_frame, text=f"{base:.3f}", font=small_font).grid(row=i + 1, column=1, sticky="w", padx=2)
            v = tk.StringVar(value="0.0")
            tk.Entry(seg_frame, textvariable=v, width=6, font=small_font).grid(row=i + 1, column=2, sticky="w", padx=2)
            seg_vars.append(v)

        tk.Label(bend_frame, text="Biegung", font=small_font).grid(row=0, column=0, sticky="w", padx=2)
        tk.Label(bend_frame, text="Winkel (deg)", font=small_font).grid(row=0, column=1, sticky="w", padx=2)
        tk.Label(bend_frame, text="Δ Winkel (deg)", font=small_font).grid(row=0, column=2, sticky="w", padx=2)

        bend_vars = []
        for i, ang in enumerate(bend_signed):
            base_deg = _smallest_angle_deg(ang)
            if mid_bend_pos is not None and i == mid_bend_pos:
                bend_label = "Bmid"
            else:
                bend_label = f"B{i + 1}"
            tk.Label(bend_frame, text=bend_label, font=small_font).grid(row=i + 1, column=0, sticky="w", padx=2)
            tk.Label(bend_frame, text=f"{base_deg:.3f}", font=small_font).grid(row=i + 1, column=1, sticky="w", padx=2)
            v = tk.StringVar(value="0.0")
            tk.Entry(bend_frame, textvariable=v, width=6, font=small_font).grid(row=i + 1, column=2, sticky="w", padx=2)
            bend_vars.append(v)

        updating = {"flag": False}

        def _mirror_trace(var_list, idx, pair_idx):
            if pair_idx == idx:
                return

            def _sync(*_):
                if updating["flag"]:
                    return
                updating["flag"] = True
                try:
                    var_list[pair_idx].set(var_list[idx].get())
                finally:
                    updating["flag"] = False

            var_list[idx].trace_add("write", _sync)

        for i in range(seg_count):
            _mirror_trace(seg_vars, i, seg_count - 1 - i)
        for i in range(bend_count):
            _mirror_trace(bend_vars, i, bend_count - 1 - i)

        def _parse_vars(vars_list):
            out = []
            for v in vars_list:
                try:
                    out.append(float(v.get().replace(",", ".")))
                except Exception:
                    out.append(0.0)
            return out

        def on_apply():
            global MAIN_EDIT_VALUES
            MAIN_EDIT_VALUES = {
                "delta_len": _parse_vars(seg_vars),
                "delta_ang": _parse_vars(bend_vars),
            }
            if MAIN_EDIT_ON_APPLY:
                MAIN_EDIT_ON_APPLY()

        def _add_mid_and_apply():
            global EXTRA_MID_BEND
            EXTRA_MID_BEND = True
            on_apply()

        btn_frame = tk.Frame(parent)
        btn_frame.grid(row=0, column=0, columnspan=2, padx=4, pady=(4, 2), sticky="w")
        tk.Button(btn_frame, text="Hauptbiegung Mitte", command=_add_mid_and_apply).grid(row=0, column=0, padx=2)
        tk.Button(btn_frame, text="Aktualisieren", command=on_apply).grid(row=0, column=1, padx=2)
        if MAIN_EDIT_ON_RESET is not None:
            tk.Button(btn_frame, text="Reset", command=MAIN_EDIT_ON_RESET).grid(row=0, column=2, padx=2)

    if MAIN_EDIT_HOST is not None:
        _build_ui(MAIN_EDIT_HOST)
        return points

    if tk._default_root is not None:
        root = tk.Toplevel(tk._default_root)
    else:
        root = tk.Tk()
    root.title("Hauptsegmente & Hauptbiegungen bearbeiten")
    _build_ui(root)

    if tk._default_root is not None:
        root.grab_set()
        root.wait_window()
    else:
        root.mainloop()

    if MAIN_EDIT_VALUES is None:
        return points
    if applied_points is not None:
        return points

    if MAIN_EDIT_MODEL is None:
        MAIN_EDIT_MODEL = model
        MAIN_EDIT_BASE_POINTS = list(points)

    applied_points = _apply_main_edits(
        MAIN_EDIT_BASE_POINTS,
        MAIN_EDIT_MODEL,
        MAIN_EDIT_VALUES["delta_len"],
        MAIN_EDIT_VALUES["delta_ang"],
    )
    MAIN_EDIT_BASE_POINTS = list(applied_points)
    MAIN_EDIT_MODEL = _build_main_edit_model_from_kp(
        MAIN_EDIT_BASE_POINTS,
        MAIN_EDIT_MODEL["kp_indices"],
        MAIN_EDIT_MODEL.get("mid_bend_idx"),
    )
    return applied_points


def estimate_vertical_symmetry_axis_x(points, num_slices=50):
    """Vertikale Symmetrieachse (x) für annähernd symmetrische Kontur."""
    if not points:
        return 0.0

    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    dy = max_y - min_y

    if dy <= 1e-9:
        return 0.5 * (min_x + max_x)

    slice_min = [float("inf")] * num_slices
    slice_max = [float("-inf")] * num_slices

    for x, y in points:
        t = (y - min_y) / dy
        t = max(0.0, min(1.0, t))
        idx = int(round(t * (num_slices - 1)))
        if x < slice_min[idx]:
            slice_min[idx] = x
        if x > slice_max[idx]:
            slice_max[idx] = x

    centers = []
    for i in range(num_slices):
        if slice_min[i] < float("inf") and slice_max[i] > float("-inf"):
            centers.append(0.5 * (slice_min[i] + slice_max[i]))

    if not centers:
        return 0.5 * (min_x + max_x)

    return sum(centers) / len(centers)


def estimate_horizontal_symmetry_axis_y(points, num_slices=50):
    """Horizontale Symmetrieachse (y) für annähernd symmetrische Kontur."""
    if not points:
        return 0.0

    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    dx = max_x - min_x

    if dx <= 1e-9:
        return 0.5 * (min_y + max_y)

    slice_min = [float("inf")] * num_slices
    slice_max = [float("-inf")] * num_slices

    for x, y in points:
        t = (x - min_x) / dx
        t = max(0.0, min(1.0, t))
        idx = int(round(t * (num_slices - 1)))
        if y < slice_min[idx]:
            slice_min[idx] = y
        if y > slice_max[idx]:
            slice_max[idx] = y

    centers = []
    for i in range(num_slices):
        if slice_min[i] < float("inf") and slice_max[i] > float("-inf"):
            centers.append(0.5 * (slice_min[i] + slice_max[i]))

    if not centers:
        return 0.5 * (min_y + max_y)

    return sum(centers) / len(centers)


def polygon_area(pts):
    """Berechnet die (signed) Fläche eines Polygons."""
    if len(pts) < 3:
        return 0.0
    area = 0.0
    for i in range(len(pts) - 1):
        x1, y1 = pts[i]
        x2, y2 = pts[i + 1]
        area += x1 * y2 - x2 * y1
    x1, y1 = pts[-1]
    x2, y2 = pts[0]
    area += x1 * y2 - x2 * y1
    return 0.5 * area


def build_loops_from_lines(line_segments, tol=1e-3):
    """Loop-Rekonstruktion aus LINE-Segmenten."""
    loops = []
    n = len(line_segments)
    used = [False] * n

    for i in range(n):
        if used[i]:
            continue
        (p0, p1) = line_segments[i]
        loop = [p0, p1]
        used[i] = True
        curr = p1

        while True:
            found = False
            for j in range(n):
                if used[j]:
                    continue
                a, b = line_segments[j]
                if math.hypot(curr[0] - a[0], curr[1] - a[1]) < tol:
                    loop.append(b)
                    curr = b
                    used[j] = True
                    found = True
                    break
                elif math.hypot(curr[0] - b[0], curr[1] - b[1]) < tol:
                    loop.append(a)
                    curr = a
                    used[j] = True
                    found = True
                    break
            if not found:
                if math.hypot(curr[0] - loop[0][0], curr[1] - loop[0][1]) < tol and len(loop) >= 4:
                    loops.append(loop)
                break

    return loops


def load_frame_main_polyline(path: Path):
    """Hauptkontur des Rahmens (äußere Kontur) laden."""
    try:
        doc = ezdxf.readfile(path)
    except Exception as e:
        print(f"❌ Fehler beim Lesen Rahmen-DXF {path.name}: {e}")
        return None

    msp = doc.modelspace()

    # 1) LWPOLYLINE bevorzugt
    pls = [e for e in msp if e.dxftype() == "LWPOLYLINE"]
    if pls:
        best_pts = None
        best_metric = -1.0
        for pl in pls:
            pts = [(float(v[0]), float(v[1])) for v in pl.get_points("xy")]
            n_pts = len(pts)
            closed = bool(pl.closed or (n_pts > 1 and pts[0] == pts[-1]))
            L = polyline_length(pts, closed=closed)
            metric = n_pts * 1e6 + L
            if metric > best_metric:
                best_metric = metric
                best_pts = pts
        if best_pts is not None:
            if best_pts[0] != best_pts[-1]:
                best_pts = best_pts + [best_pts[0]]
            return best_pts

    # 2) SPLINE direkt
    best_spline_pts = None
    best_spline_area = 0.0
    tol_close = 1e-2
    for e in msp:
        if e.dxftype() == "SPLINE":
            try:
                spline = e
                approx = spline.approximate(segments=256)
                pts = [(float(p[0]), float(p[1])) for p in approx]
            except Exception:
                try:
                    pts = [(float(p[0]), float(p[1])) for p in e.fit_points]
                except Exception:
                    continue
            if len(pts) < 3:
                continue
            if math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) > tol_close:
                pts_closed = pts + [pts[0]]
            else:
                pts_closed = pts
            area = abs(polygon_area(pts_closed))
            if area > best_spline_area:
                best_spline_area = area
                best_spline_pts = pts_closed
    if best_spline_pts is not None:
        return best_spline_pts

    # 3) Loops aus LINE/SPLINE-Approx
    line_segments = []
    for e in msp:
        t = e.dxftype()
        if t == "LINE":
            try:
                s = e.dxf.start
                en = e.dxf.end
            except Exception:
                continue
            p_start = (float(s[0]), float(s[1]))
            p_end = (float(en[0]), float(en[1]))
            line_segments.append((p_start, p_end))
        elif t == "SPLINE":
            try:
                spline = e
                approx = spline.approximate(segments=64)
                approx_pts = [(float(p[0]), float(p[1])) for p in approx]
                for a, b in zip(approx_pts[:-1], approx_pts[1:]):
                    line_segments.append((a, b))
            except Exception:
                try:
                    fpts = [(float(p[0]), float(p[1])) for p in e.fit_points]
                    for a, b in zip(fpts[:-1], fpts[1:]):
                        line_segments.append((a, b))
                except Exception:
                    continue

    if line_segments:
        loops = build_loops_from_lines(line_segments, tol=1e-3)
        if loops:
            best_loop = None
            best_area = 0.0
            for loop in loops:
                pts = loop
                if pts[0] != pts[-1]:
                    pts = pts + [pts[0]]
                area = abs(polygon_area(pts))
                if area > best_area:
                    best_area = area
                    best_loop = pts
            if best_loop is not None:
                return best_loop

    # 4) Fallback: Bounding-Box-Rechteck
    pts_all = collect_points_for_bbox(path)
    if not pts_all:
        return None
    xs = [p[0] for p in pts_all]
    ys = [p[1] for p in pts_all]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    rect = [
        (min_x, min_y),
        (max_x, min_y),
        (max_x, max_y),
        (min_x, max_y),
        (min_x, min_y),
    ]
    return rect


def load_open_polyline_points(path: Path):
    """Lädt längste LWPOLYLINE/SPLINE als offene Linie."""
    try:
        doc = ezdxf.readfile(path)
    except Exception as e:
        print(f"❌ Fehler beim Lesen Schloss-DXF {path.name}: {e}")
        return None

    msp = doc.modelspace()

    best_pts = None
    best_len = -1.0

    for e in msp:
        t = e.dxftype()
        pts = None
        if t == "LWPOLYLINE":
            try:
                pts_bulge = list(e.get_points("xyb"))
            except Exception:
                pts_bulge = []
            has_bulge = any(len(p) >= 3 and abs(float(p[2])) > 1e-9 for p in pts_bulge)
            if has_bulge and hasattr(e, "flattening"):
                try:
                    pts = [(float(p[0]), float(p[1])) for p in e.flattening(distance=BEND_SEG_MAX_LEN_MM)]
                except Exception:
                    pts = None
            if pts is None:
                try:
                    pts = [(float(v[0]), float(v[1])) for v in e.get_points("xy")]
                except Exception:
                    pts = None
        elif t == "SPLINE":
            try:
                spline = e
                approx = spline.approximate(segments=128)
                pts = [(float(p[0]), float(p[1])) for p in approx]
            except Exception:
                try:
                    pts = [(float(p[0]), float(p[1])) for p in e.fit_points]
                except Exception:
                    pts = None
        if pts is None or len(pts) < 2:
            continue
        L = polyline_length(pts, closed=False)
        if L > best_len:
            best_len = L
            best_pts = pts

    if best_pts is None:
        print(f"⚠️ Keine geeignete Kontur in {path.name}")
        return None
    return best_pts


def _annotate_main_segments(points, axis_x=None):
    if not points or len(points) < 2:
        return
    kp_indices = None
    if MAIN_EDIT_MODEL is not None:
        kps = MAIN_EDIT_MODEL.get("kp_indices")
        if kps and max(kps) < len(points):
            kp_indices = list(kps)

    if kp_indices is None:
        forced = []
        if EXTRA_MID_BEND and axis_x is not None:
            _, mid_idx = _insert_mid_bend_point(points, axis_x)
            if mid_idx is not None:
                forced.append(mid_idx)
        bends = detect_main_bends(points, MAIN_BEND_ANGLE_DEG, MAIN_BEND_MIN_GAP, forced_bends=forced)
        kp_indices = [0] + bends + [len(points) - 1]
        kp_indices = sorted(set(kp_indices))
    if len(kp_indices) < 2:
        return

    for seg_i in range(len(kp_indices) - 1):
        a = kp_indices[seg_i]
        b = kp_indices[seg_i + 1]
        seg_pts = points[a:b + 1]
        if len(seg_pts) < 2:
            continue
        cum, total = cumulative_lengths(seg_pts)
        mid = _point_at_s(seg_pts, 0.5 * total)
        if mid is None:
            continue
        plt.text(mid[0], mid[1], str(seg_i + 1), fontsize=8, color="black")


def _annotate_main_bends(points, axis_x=None):
    if not points or len(points) < 3:
        return
    bends = None
    pts = points
    if MAIN_EDIT_MODEL is not None:
        bidx = MAIN_EDIT_MODEL.get("bend_indices")
        if bidx and max(bidx) < len(points):
            bends = list(bidx)
    if bends is None:
        forced = []
        if EXTRA_MID_BEND and axis_x is not None:
            pts, mid_idx = _insert_mid_bend_point(points, axis_x)
            if mid_idx is not None:
                forced.append(mid_idx)
        bends = detect_main_bends(pts, MAIN_BEND_ANGLE_DEG, MAIN_BEND_MIN_GAP, forced_bends=forced)
    if not bends:
        return
    for i, idx in enumerate(bends, start=1):
        if idx <= 0 or idx >= len(pts) - 1:
            continue
        p = pts[idx]
        v1 = _vec(p, pts[idx - 1])
        v2 = _vec(p, pts[idx + 1])
        ang = _smallest_angle_deg(_angle_signed(v1, v2))
        plt.text(p[0], p[1], f"B{i} {ang:.1f}deg", fontsize=7, color="purple")


def save_symmetry_preview(frame_poly,
                          vert_axis_x: float,
                          horiz_axis_y: float,
                          out_path: Path,
                          lock_side_point=None):
    """PNG: Rahmen + vertikale/horizontale Achse, Schnittpunkte mit 1/2 markiert."""
    if not frame_poly:
        print("⚠️ Keine Rahmenkontur für Vorschau.")
        return

    xs = [p[0] for p in frame_poly]
    ys = [p[1] for p in frame_poly]
    x_min, x_max = min(xs), max(xs)
    y_min, y_max = min(ys), max(ys)

    plt.figure()
    plt.plot(xs, ys, label="Rahmen", linewidth=0.0533, antialiased=False)

    plt.plot([vert_axis_x, vert_axis_x], [y_min, y_max],
             linestyle="--", linewidth=0.0467,
             label=f"vert. Achse (x≈{vert_axis_x:.3f})")

    plt.plot([x_min, x_max], [horiz_axis_y, horiz_axis_y],
             linestyle=":", linewidth=0.0467,
             label=f"horiz. Achse (y≈{horiz_axis_y:.3f})")

    # Schnittpunkte der Achsen mit dem Rahmen markieren:
    # vertikal: 1 = unten, 2 = oben
    plt.scatter([vert_axis_x, vert_axis_x], [y_min, y_max], c="red", s=0.4)
    plt.text(vert_axis_x, y_min, "1", ha="center", va="top", color="red")
    plt.text(vert_axis_x, y_max, "2", ha="center", va="bottom", color="red")
    # horizontal: 1 = links, 2 = rechts
    plt.scatter([x_min, x_max], [horiz_axis_y, horiz_axis_y], c="blue", s=0.4)
    plt.text(x_min, horiz_axis_y, "1", ha="right", va="center", color="blue")
    plt.text(x_max, horiz_axis_y, "2", ha="left", va="center", color="blue")

    if lock_side_point is not None and len(lock_side_point) >= 2:
        try:
            lx = float(lock_side_point[0])
            ly = float(lock_side_point[1])
            plt.scatter([lx], [ly], c="#e377c2", s=10.0, marker="*", edgecolors="black", linewidths=0.25)
            plt.text(lx, ly, "K", ha="left", va="top", color="#8c2d6b")
        except Exception:
            pass

    plt.axis("equal")
    plt.grid(True)
    plt.legend()
    plt.title("Symmetrieachsen Rahmen")
    plt.tight_layout()
    fig = plt.gcf()
    ax = plt.gca()
    _save_fig_supersampled(fig, ax, out_path, dpi=200, scale=3, source="symmetry_preview")
    plt.close()
    print(f"🖼 Symmetrie-Vorschau gespeichert: {out_path}")


def write_open_dxf(points, out_path: Path):
    """Schreibt offene LWPOLYLINE als DXF."""
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()
    msp.add_lwpolyline(points, format="xy", close=False,
                       dxfattribs={"layer": "SCHLOSS_OFFEN_FROM_TEMPLATE"})
    doc.saveas(out_path)
    print(f"💾 Schloss-DXF (offen) gespeichert: {out_path}")


def write_frame_dxf(points, out_path: Path):
    """Schreibt Rahmenkontur als geschlossene LWPOLYLINE."""
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()
    msp.add_lwpolyline(points, format="xy", close=True,
                       dxfattribs={"layer": "RAHMEN_AUSSEN"})
    out_path.parent.mkdir(parents=True, exist_ok=True)
    doc.saveas(out_path)
    print(f"💾 Rahmen-DXF (ausgerichtet) gespeichert: {out_path}")


def choose_axis_and_side(preview_png: Path,
                         vert_axis_x: float,
                         horiz_axis_y: float,
                         default_axis: str | None = None):
    """
    Öffnet die Symmetrie-PNG und fragt im Terminal:
      - Achse: vertikal/horizontal (optional automatisch gewählt)
      - Seite: Schloss an Schnittpunkt 1 oder 2 (unten/oben bzw. links/rechts).
    """
    try:
        import platform, os
        system = platform.system()
        if system == "Darwin":
            subprocess.Popen(["open", str(preview_png)])
        elif system == "Windows":
            os.startfile(str(preview_png))  # type: ignore[attr-defined]
        else:
            subprocess.Popen(["xdg-open", str(preview_png)])
        print(f"\n🖼 Symmetrie-PNG geöffnet: {preview_png}")
    except Exception as e:
        print(f"\n⚠️ Konnte PNG nicht automatisch öffnen ({e}). Bitte manuell öffnen: {preview_png}")

    axis_choice = None
    if default_axis in ("vertical", "horizontal"):
        axis_choice = default_axis
        print(
            f"\n✅ Achse automatisch gewählt: "
            f"{'1 (vertikal)' if default_axis == 'vertical' else '2 (horizontal)'}"
        )
    else:
        print("\nIn der PNG sind die Achsen so markiert:")
        print("  1 = vertikale Achse")
        print("  2 = horizontale Achse")
        while True:
            a = input("Welche Variante soll verwendet werden? (1/2): ").strip()
            if a in ("1", "2"):
                break
            print("Bitte '1' oder '2' eingeben.")
        axis_choice = "vertical" if a == "1" else "horizontal"

    print("\nWo soll das Schloss liegen?")
    print("  1 = Schnittpunkt 'unten' (bei vertikaler Achse) / 'links' (bei horizontaler Achse)")
    print("  2 = Schnittpunkt 'oben'  (bei vertikaler Achse) / 'rechts' (bei horizontaler Achse)")
    while True:
        s = input("Seite (1/2): ").strip().lower()
        if s in ("1", "2"):
            break
        print("Bitte '1' oder '2' eingeben.")

    # Intern weiter wie bisher: '2' bedeutet Schloss auf die obere Seite legen
    side_flag = "o" if s == "2" else "u"

    return axis_choice, side_flag


def load_pairs():
    pairs = []
    if not PAIR_CSV.exists():
        print(f"❌ Paar-CSV nicht gefunden: {PAIR_CSV}")
        return pairs

    with PAIR_CSV.open("r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                pairs.append({
                    "pair_key": row["pair_key"],
                    "frame_file": row["frame_file"],
                    "open_file": row["open_file"],
                    "B_frame": float(row["B_frame_mm"]),
                    "H_frame": float(row["H_frame_mm"]),
                    "B_open": float(row["B_open_mm"]),
                    "H_open": float(row["H_open_mm"]),
                })
            except Exception:
                continue

    print(f"📄 {len(pairs)} Paar-Einträge aus CSV geladen.")
    return pairs


def choose_best_template(pairs, B_frame_new, H_frame_new):
    """Template mit ähnlichster Rahmen-Breite/Höhe wählen."""
    best = None
    best_score = float("inf")
    for p in pairs:
        dB = abs(B_frame_new - p["B_frame"])
        dH = abs(H_frame_new - p["H_frame"])
        score = dB + dH
        if score < best_score:
            best_score = score
            best = p
    return best


def choose_frame_dxf():
    """Rahmen-DXF über Dialog auswählen."""
    if HAS_TK:
        root = tk.Tk()
        root.withdraw()
        initialdir = str(BASE_DIR) if BASE_DIR.exists() else str(Path.home())
        file = filedialog.askopenfilename(
            title="Rahmen-DXF auswählen",
            initialdir=initialdir,
            filetypes=[("DXF-Dateien", "*.dxf"), ("Alle Dateien", "*.*")]
        )
        root.destroy()
        if not file:
            return None
        return Path(file)
    else:
        frame_input = input(f"Pfad zum Rahmen-DXF eingeben (z.B. {BASE_DIR}/*.dxf): ").strip()
        p = Path(frame_input)
        return p if p.exists() else None


# ---------------- Hauptlogik ----------------

def main():
    # 1) Paare laden
    pairs = load_pairs()
    if not pairs:
        return

    # 2) DXF indexieren
    all_dxf_by_name = {}
    for p in SEARCH_ROOT.rglob("*.dxf"):
        all_dxf_by_name[p.name] = p
    print(f"   🔍 DXF-Dateien insgesamt (für Template-Suche): {len(all_dxf_by_name)}")

    # 3) Rahmen auswählen
    frame_path = choose_frame_dxf()
    if frame_path is None or not frame_path.exists():
        print("❌ Kein gültiger Rahmen gewählt.")
        return

    print(f"\n📂 Rahmen: {frame_path}")

    # 4) Rahmen-BBox
    frame_bbox_pts = collect_points_for_bbox(frame_path)
    if not frame_bbox_pts:
        print("   ⚠️ Keine Punkte für Bounding Box im Rahmen.")
        return
    B_new, H_new = bbox_width_height(frame_bbox_pts)
    print(f"   B_frame_new = {B_new:.3f} mm, H_frame_new = {H_new:.3f} mm")

    # 5) Template aus CSV wählen
    tmpl = choose_best_template(pairs, B_new, H_new)
    if tmpl is None:
        print("   ❌ Kein Template gefunden.")
        return

    print(f"   → Template: Rahmen {tmpl['frame_file']} | Offen {tmpl['open_file']}")
    kB = tmpl["B_open"] / tmpl["B_frame"] if tmpl["B_frame"] > 0 else 1.0
    kH = tmpl["H_open"] / tmpl["H_frame"] if tmpl["H_frame"] > 0 else 1.0
    B_target_open = kB * B_new
    H_target_open = kH * H_new
    print(f"   kB = {kB:.3f}, kH = {kH:.3f}")
    print(f"   Ziel B_open = {B_target_open:.3f} mm, H_open = {H_target_open:.3f} mm")

    # 6) Template-Schloss finden
    open_name = tmpl["open_file"]
    open_path_template = all_dxf_by_name.get(open_name)
    if open_path_template is None or not open_path_template.exists():
        print(f"   ❌ Template-Schloss-DXF '{open_name}' unter {SEARCH_ROOT} nicht gefunden.")
        return
    print(f"   ✅ Template-Schloss-DXF gefunden: {open_path_template}")

    # 7) Template-Kontur laden
    tmpl_pts = load_open_polyline_points(open_path_template)
    if tmpl_pts is None or len(tmpl_pts) < 2:
        print("   ❌ Konnte Template-Punkte nicht laden.")
        return

    # 8) Template-Bounding-Box & Skalierung
    B_tmpl, H_tmpl = bbox_width_height(tmpl_pts)
    if B_tmpl <= 0 or H_tmpl <= 0:
        print("   ⚠️ Ungültige Template-Bounding-Box.")
        return

    sx = B_target_open / B_tmpl
    sy = H_target_open / H_tmpl
    print(f"   Skalierung: sx = {sx:.3f}, sy = {sy:.3f}")

    xs_t = [p[0] for p in tmpl_pts]
    ys_t = [p[1] for p in tmpl_pts]
    min_x_t, min_y_t = min(xs_t), min(ys_t)

    scaled_pts = []
    for (x, y) in tmpl_pts:
        nx = (x - min_x_t) * sx
        ny = (y - min_y_t) * sy
        scaled_pts.append((nx, ny))

    if ENABLE_MAIN_EDIT:
        scaled_pts = edit_main_segments_and_bends(scaled_pts)

    # 9) Rahmen-Hauptkontur für Symmetrieachsen
    frame_poly = load_frame_main_polyline(frame_path)
    if not frame_poly:
        print("❌ Konnte Rahmenkontur nicht bestimmen.")
        return

    xs_f = [p[0] for p in frame_poly]
    ys_f = [p[1] for p in frame_poly]
    frame_min_x, frame_max_x = min(xs_f), max(xs_f)
    frame_min_y, frame_max_y = min(ys_f), max(ys_f)

    frame_axis_vertical = estimate_vertical_symmetry_axis_x(frame_poly)
    frame_axis_horizontal = estimate_horizontal_symmetry_axis_y(frame_poly)

    # Achse automatisch wählen, falls eine Achse nahe 0 liegt
    axis_auto = None
    eps_axis = 1.0  # Toleranz in mm
    if abs(frame_axis_vertical) < eps_axis and abs(frame_axis_horizontal) >= eps_axis:
        axis_auto = "vertical"
    elif abs(frame_axis_horizontal) < eps_axis and abs(frame_axis_vertical) >= eps_axis:
        axis_auto = "horizontal"

    preview_path = OUT_DIR / (frame_path.stem + "_symmetrieachsen.png")
    save_symmetry_preview(frame_poly, frame_axis_vertical, frame_axis_horizontal, preview_path)

    # 10) Achse + Seite wählen
    axis_choice, choice_side = choose_axis_and_side(
        preview_path,
        frame_axis_vertical,
        frame_axis_horizontal,
        axis_auto,
    )
    print(f"→ Gewählte Achsenart: {axis_choice}  | Seite: {choice_side}")

    # 11) Rahmen ggf. drehen
    if axis_choice == "vertical":
        frame_axis_x = frame_axis_vertical
    else:
        # Rahmen um 90° drehen, damit horizontale Achse zu vertikaler wird
        frame_poly = [(-y, x) for (x, y) in frame_poly]
        xs_f = [p[0] for p in frame_poly]
        ys_f = [p[1] for p in frame_poly]
        frame_min_x, frame_max_x = min(xs_f), max(xs_f)
        frame_min_y, frame_max_y = min(ys_f), max(ys_f)
        frame_axis_x = estimate_vertical_symmetry_axis_x(frame_poly)
        print("   ↻ Rahmen für Ausrichtung um 90° gedreht (horizontale Achse verwendet).")

    if choice_side == "o":
        frame_cx = frame_axis_x
        frame_cy = 0.5 * (frame_min_y + frame_max_y)
        frame_poly = [
            (2 * frame_cx - x, 2 * frame_cy - y)
            for (x, y) in frame_poly
        ]
        xs_f = [p[0] for p in frame_poly]
        ys_f = [p[1] for p in frame_poly]
        frame_min_x, frame_max_x = min(xs_f), max(xs_f)
        frame_min_y, frame_max_y = min(ys_f), max(ys_f)
        print("   ↻ Rahmen um 180° gedreht (oben gewählt).")

    # 12) Schloss-Ausgerichtet am Rahmen
    sch_pts = scaled_pts
    sch_xs = [p[0] for p in sch_pts]
    sch_ys = [p[1] for p in sch_pts]
    sch_min_x, sch_max_x = min(sch_xs), max(sch_xs)
    sch_min_y, sch_max_y = min(sch_ys), max(sch_ys)
    sch_axis_x = estimate_vertical_symmetry_axis_x(sch_pts)

    dx = frame_axis_x - sch_axis_x
    dy = (frame_min_y - GAP_MM) - sch_min_y

    print(f"\nBerechnete Verschiebung: dx={dx:.3f}, dy={dy:.3f}")

    placed_pts = [(x + dx, y + dy) for (x, y) in sch_pts]

    # 13) Overlay-PNG (Rahmen + offenes Schloss)
    shift_x = -frame_axis_x
    frame_poly_plot = [(x + shift_x, y) for (x, y) in frame_poly]
    placed_pts_plot = [(x + shift_x, y) for (x, y) in placed_pts]

    all_x = [p[0] for p in frame_poly_plot] + [p[0] for p in placed_pts_plot]
    all_y = [p[1] for p in frame_poly_plot] + [p[1] for p in placed_pts_plot]
    x_min_plot, x_max_plot = min(all_x), max(all_x)
    y_min_plot, y_max_plot = min(all_y), max(all_y)

    plt.figure()
    fx = [p[0] for p in frame_poly_plot]
    fy = [p[1] for p in frame_poly_plot]
    plt.plot(fx, fy, label="Rahmen", linewidth=0.0533, antialiased=False)

    sx_p = [p[0] for p in placed_pts_plot]
    sy_p = [p[1] for p in placed_pts_plot]
    plt.plot(sx_p, sy_p, label="Schloss offen", linewidth=0.0533, antialiased=False)
    _annotate_main_segments(placed_pts_plot, axis_x=0.0)
    _annotate_main_bends(placed_pts_plot, axis_x=0.0)

    plt.plot([0, 0], [y_min_plot, y_max_plot],
             linestyle="--", linewidth=0.08, color="red", label="gewählte Achse")

    pad_x = 0.1 * max(1e-6, (x_max_plot - x_min_plot))
    pad_y = 0.1 * max(1e-6, (y_max_plot - y_min_plot))
    plt.xlim(x_min_plot - pad_x, x_max_plot + pad_x)
    plt.ylim(y_min_plot - pad_y, y_max_plot + pad_y)
    plt.axis("equal")
    plt.grid(True, linewidth=0.1333)
    plt.legend()
    plt.title(f"Rahmen + offenes Schloss (GAP={GAP_MM} mm)")
    plt.tight_layout()
    overlay_png = OUT_DIR / (frame_path.stem + "_overlay_offen.png")
    fig = plt.gcf()
    ax = plt.gca()
    _save_fig_supersampled(fig, ax, overlay_png, dpi=200, scale=3, source="overlay_offen")
    plt.close()
    print(f"🖼 Overlay-PNG (offen) gespeichert: {overlay_png}")

    # Rahmen-DXF in der transformierten Lage für die nächste Stufe speichern
    frame_out_path = OUT_DIR / (frame_path.stem + "_rahmen_aligned.dxf")
    write_frame_dxf(frame_poly, frame_out_path)

    # 14) Offenes Schloss-DXF schreiben
    out_dxf = OUT_DIR / (frame_path.stem + "_offen_from_template_aligned.dxf")
    write_open_dxf(placed_pts, out_dxf)

    print("\n✅ Fertig: offenes Schloss generiert und am Rahmen angelegt.")

    # 15) Geschlossenes Schloss via offen_zu2.py erzeugen (deaktiviert)
    print("\nℹ️ offen_zu2.py ist deaktiviert und wird nicht mehr gestartet.")



if __name__ == "__main__":
    main()
