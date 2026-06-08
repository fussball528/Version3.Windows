# rahmenvergleich_schloss_top5.py
# - Vergleicht einen neuen Rahmen gegen einen Pool an Rahmen
# - Nimmt die Top-5 Rahmen und legt die zugehörigen geschlossenen Schlösser auf den neuen Rahmen
# - Bewertet Schloss-Fit über 4 Messpunkte (oben/unten/links/rechts) mit Zielabstand
# - Kleine Überlappung ist toleriert
#
# Ausgabe:
# - Overlay-PNGs (Top-5)
# - CSV/JSON mit Scores und Messwerten
# - Ausgerichtete Schloss-DXF (Außenkontur)

import os
import re
import json
import csv
import numpy as np
import matplotlib

matplotlib.use("Agg")  # kein GUI-Backend
import matplotlib.pyplot as plt
import ezdxf
from ezdxf import disassemble

try:
    from shapely.geometry import Polygon
except Exception:
    Polygon = None

# ================== Konfiguration ==================
# Datei-Dialoge verwenden
USE_FILE_DIALOG = True
# Beim Start immer Konfiguration (Ordner/CSV) neu abfragen
FORCE_CONFIG_DIALOG = False

# Konfigurationsdatei (wird automatisch geschrieben)
CONFIG_PATH = os.path.join(os.path.dirname(__file__), "rahmenvergleich_schloss_top5_config.json")

# Neuer Rahmen (Referenz)
NEW_RAHMEN_PATH = ""

# Pool aus Rahmen + zugehörige geschlossene Schlösser
POOL_RAHMEN_DIR = "/Users/jonahhoke/Desktop/praxisprojekt2/neu/Daten_fertig/rahmen"
POOL_SCHLOSS_DIR = "/Users/jonahhoke/Desktop/praxisprojekt2/GUI/GUI_Fusion_Closed/closed_dxf"
# CSV, die Paare (Rahmen ↔ geschlossenes Schloss) enthält
PAIRS_CSV = "/Users/jonahhoke/Desktop/praxisprojekt2/neu/Daten_fertig/paar_analyse_rahmen_offen.csv"

# Ausgabe
OUTDIR = "vergleich_out_schloss_top5"
TOP_N = 5

# Zielabstand (mm) an 4 Messpunkten + erlaubte kleine Kollision
TARGET_GAP_MM = 2.0
OVERLAP_TOL_MM = 1.0  # kleine Überlappung erlaubt

# DXF-Approximation
SPLINE_STEPS = 200

# ===================================================


# ---------- Hilfsfunktionen ----------
def polygon_area(pts: np.ndarray) -> float:
    x, y = pts[:, 0], pts[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


def is_closed(points, tol=1e-6):
    if len(points) < 3:
        return False
    return np.linalg.norm(points[0] - points[-1]) <= tol


def convex_hull(points: np.ndarray) -> np.ndarray | None:
    pts = np.unique(points, axis=0)
    if len(pts) < 3:
        return None
    pts = pts[np.lexsort((pts[:, 1], pts[:, 0]))]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(tuple(p))
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(tuple(p))
    hull = np.array(lower[:-1] + upper[:-1], dtype=float)
    return np.vstack([hull, hull[0]])


def load_outer_contour(path: str) -> np.ndarray:
    doc = ezdxf.readfile(path)
    msp = doc.modelspace()
    candidates = []

    for e in msp.query("LWPOLYLINE"):
        pts = np.array([(vx, vy) for vx, vy, *_ in e.get_points()], dtype=float)
        if len(pts) >= 3 and (e.closed or is_closed(pts)):
            candidates.append(pts)

    for e in msp.query("POLYLINE"):
        if e.is_2d_polyline:
            pts = np.array([(v.dxf.location.x, v.dxf.location.y) for v in e.vertices], dtype=float)
            if len(pts) >= 3 and (e.is_closed or is_closed(pts)):
                candidates.append(pts)

    for e in msp.query("SPLINE"):
        try:
            pts = np.array([(p[0], p[1]) for p in e.approximate(SPLINE_STEPS)], dtype=float)
            if len(pts) >= 3:
                if not is_closed(pts, tol=1e-2) and np.linalg.norm(pts[0] - pts[-1]) < 1.0:
                    pts = np.vstack([pts, pts[0]])
                if is_closed(pts):
                    candidates.append(pts)
        except Exception:
            pass

    if not candidates:
        ents = list(disassemble.recursive_decompose(msp))
        prim = list(disassemble.to_primitives(ents))
        verts = list(disassemble.to_vertices(prim))
        if verts:
            pts = np.array([(v.x, v.y) for v in verts], dtype=float)
            hull = convex_hull(pts)
            if hull is not None:
                candidates.append(hull)

    if not candidates:
        raise ValueError("Keine geschlossene Kontur gefunden.")

    areas = [abs(polygon_area(c)) for c in candidates]
    outer = candidates[int(np.argmax(areas))]
    if not is_closed(outer):
        outer = np.vstack([outer, outer[0]])
    return outer


def bbox_metrics(pts):
    x_min, y_min = pts.min(axis=0)
    x_max, y_max = pts.max(axis=0)
    return x_max - x_min, y_max - y_min, (x_min, y_min, x_max, y_max)


def center_points(P):
    return P - P.mean(axis=0)


def rotate_points(pts: np.ndarray, angle_rad: float) -> np.ndarray:
    c, s = np.cos(angle_rad), np.sin(angle_rad)
    R = np.array([[c, -s], [s, c]])
    return pts @ R.T


def rotate_points_180(pts: np.ndarray) -> np.ndarray:
    return -pts


def rotate_points_180_about_bbox_center(pts: np.ndarray) -> np.ndarray:
    x_min, y_min = pts.min(axis=0)
    x_max, y_max = pts.max(axis=0)
    c = np.array([(x_min + x_max) / 2.0, (y_min + y_max) / 2.0], dtype=float)
    return 2 * c - pts


def reflect_along_axis(pts: np.ndarray, center: np.ndarray, axis_unit: np.ndarray) -> np.ndarray:
    axis_unit = axis_unit / (np.linalg.norm(axis_unit) + 1e-9)
    P = pts - center
    proj = np.outer(P @ axis_unit, axis_unit)
    refl = 2 * proj - P
    return refl + center


def detect_symmetry_axis(pts: np.ndarray):
    c = pts.mean(axis=0)
    mirror_v = pts.copy()
    mirror_v[:, 0] = 2 * c[0] - mirror_v[:, 0]
    mirror_h = pts.copy()
    mirror_h[:, 1] = 2 * c[1] - mirror_h[:, 1]

    err_v = hausdorff_np(pts, mirror_v)
    err_h = hausdorff_np(pts, mirror_h)
    if err_v <= err_h:
        axis_type = "v"
        axis_center = c[0]
        err = err_v
    else:
        axis_type = "h"
        axis_center = c[1]
        err = err_h
    return axis_type, axis_center, c, err, (err_v, err_h)


def axis_center_value(pts: np.ndarray, axis_type: str) -> float:
    if axis_type == "v":
        return (pts[:, 0].min() + pts[:, 0].max()) / 2.0
    return (pts[:, 1].min() + pts[:, 1].max()) / 2.0


def align_axis_center(ref_center: float, cmp_pts: np.ndarray, axis_type: str) -> np.ndarray:
    cmp_center = axis_center_value(cmp_pts, axis_type)
    shift = ref_center - cmp_center
    if axis_type == "v":
        return cmp_pts + np.array([shift, 0.0])
    return cmp_pts + np.array([0.0, shift])


def canonicalize_by_choice(pts: np.ndarray, axis_choice: str | None, side_flag: str | None) -> np.ndarray:
    out = pts.copy()
    if axis_choice == "horizontal":
        out = rotate_points(out, np.pi / 2)
    if side_flag == "o":
        out = rotate_points_180_about_bbox_center(out)
    return out


def _estimate_axis_x(pts_list: list[tuple[float, float]]) -> float:
    try:
        import Rahmen_offen_geschlossen as roc  # type: ignore

        return float(roc.estimate_vertical_symmetry_axis_x(pts_list))
    except Exception:
        xs = [p[0] for p in pts_list]
        return 0.5 * (min(xs) + max(xs))


def _gap_mm_default() -> float:
    try:
        import Rahmen_offen_geschlossen as roc  # type: ignore

        return float(getattr(roc, "GAP_MM", 1.5))
    except Exception:
        return 1.5


def align_lock_standard(frame_pts_np: np.ndarray,
                        lock_pts_np: np.ndarray,
                        axis_choice: str,
                        side_flag: str | None,
                        gap_mm: float | None = None):
    # Rahmen-Punkte als Liste
    frame_pts = [(float(x), float(y)) for x, y in frame_pts_np]

    # Achse/Seite wie im GUI
    if axis_choice == "horizontal":
        frame_pts = [(-y, x) for (x, y) in frame_pts]

    frame_axis_x = _estimate_axis_x(frame_pts)
    ys_f = [p[1] for p in frame_pts]
    frame_min_y, frame_max_y = min(ys_f), max(ys_f)

    if side_flag == "o":
        frame_cx = frame_axis_x
        frame_cy = 0.5 * (frame_min_y + frame_max_y)
        frame_pts = [
            (2 * frame_cx - x, 2 * frame_cy - y)
            for (x, y) in frame_pts
        ]
        ys_f = [p[1] for p in frame_pts]
        frame_min_y, frame_max_y = min(ys_f), max(ys_f)

    # Schloss-Punkte (nicht rotieren)
    lock_pts = [(float(x), float(y)) for x, y in lock_pts_np]
    lock_axis_x = _estimate_axis_x(lock_pts)
    lock_min_y = min(p[1] for p in lock_pts)

    gap = _gap_mm_default() if gap_mm is None else float(gap_mm)
    dx = frame_axis_x - lock_axis_x
    dy = (frame_min_y - gap) - lock_min_y

    lock_aligned = [(x + dx, y + dy) for (x, y) in lock_pts]

    return np.array(frame_pts, dtype=float), np.array(lock_aligned, dtype=float)


def hausdorff_np(A, B):
    def cdist_min_per_row(X, Y, chunk=4096):
        mins = np.empty(len(X), dtype=float)
        for i in range(0, len(X), chunk):
            Xi = X[i : i + chunk]
            d2 = ((Xi[:, None, :] - Y[None, :, :]) ** 2).sum(axis=2)
            mins[i : i + chunk] = np.sqrt(d2.min(axis=1))
        return mins

    d1 = cdist_min_per_row(A, B).max()
    d2 = cdist_min_per_row(B, A).max()
    return max(d1, d2)


def _bbox_center(c):
    try:
        x_min, y_min, x_max, y_max = c
        return np.array([(x_min + x_max) / 2.0, (y_min + y_max) / 2.0], dtype=float)
    except Exception:
        return np.array([0.0, 0.0], dtype=float)


def score_with_flip(ref_pts, cmp_pts, ref_w, ref_h, ref_c):
    w, h, c = bbox_metrics(cmp_pts)
    s_w = max(0.0, 100.0 - abs(ref_w - w) * 2.0)
    s_h = max(0.0, 100.0 - abs(ref_h - h) * 2.0)
    s_mass = (s_w + s_h) / 2.0

    A = center_points(ref_pts)
    B = center_points(cmp_pts)
    hd1 = hausdorff_np(A, B)
    hd2 = hausdorff_np(A, -B)
    flip180 = False
    if hd2 < hd1:
        cmp_pts = -cmp_pts
        hd = hd2
        flip180 = True
    else:
        hd = hd1

    s_shape = max(0.0, 100.0 - hd * 2.0)
    ref_center = _bbox_center(ref_c)
    cmp_center = _bbox_center(c)
    center_dist = float(np.linalg.norm(ref_center - cmp_center))
    s_corner = max(0.0, 100.0 - center_dist * 3.0)
    total = s_mass * 0.4 + s_shape * 0.4 + s_corner * 0.2
    return total, (w, h, c), cmp_pts, flip180


def normalize_to_reference_with_params(ref_pts, cmp_pts):
    rw, rh, _ = bbox_metrics(ref_pts)
    cw, ch, _ = bbox_metrics(cmp_pts)

    sx, sy = rw / cw if cw > 0 else 1, rh / ch if ch > 0 else 1
    s = (sx + sy) / 2.0
    cmp_scaled = cmp_pts * s

    ref_xmin, ref_ymin, ref_xmax, ref_ymax = (*ref_pts.min(axis=0), *ref_pts.max(axis=0))
    cmp_xmin, cmp_ymin, cmp_xmax, cmp_ymax = (*cmp_scaled.min(axis=0), *cmp_scaled.max(axis=0))

    ref_center_x = (ref_xmin + ref_xmax) / 2
    cmp_center_x = (cmp_xmin + cmp_xmax) / 2
    dx = ref_center_x - cmp_center_x
    dy = ref_ymax - cmp_ymax

    cmp_aligned = cmp_scaled + np.array([dx, dy])
    return cmp_aligned, s, dx, dy


def best_match_transform(ref_pts, ref_axis_center, cmp_pts):
    base = align_axis_center(ref_axis_center, cmp_pts.copy(), axis_type="v")
    axis_unit = np.array([0.0, 1.0])
    ref_center = ref_pts.mean(axis=0)

    variants = [
        ("sym", base, []),
        ("sym_mirror", reflect_along_axis(base, ref_center, axis_unit), ["mirror_v"]),
        ("sym_180", rotate_points_180(base), ["rot180"]),
        ("sym_mirror_180", reflect_along_axis(rotate_points_180(base), ref_center, axis_unit), ["rot180", "mirror_v"]),
    ]

    ref_w, ref_h, ref_c = bbox_metrics(ref_pts)
    best = None
    shift_x = ref_axis_center - axis_center_value(cmp_pts, "v")

    for name, pts_var, ops in variants:
        sc, _, pts_scored, flip180 = score_with_flip(ref_pts, pts_var, ref_w, ref_h, ref_c)
        if flip180:
            ops = ops + ["rot180"]
        aligned, s, dx, dy = normalize_to_reference_with_params(ref_pts, pts_scored)
        cand = {
            "score": sc,
            "aligned": aligned,
            "ops": ops,
            "scale": s,
            "dx": dx,
            "dy": dy,
            "shift_x": shift_x,
            "variant": name,
        }
        if best is None or sc > best["score"]:
            best = cand
    return best


def apply_transform(pts, ref_pts, transform):
    # 1) Achse ausrichten
    pts_t = pts + np.array([transform["shift_x"], 0.0])

    # 2) Varianten-Operationen
    axis_unit = np.array([0.0, 1.0])
    ref_center = ref_pts.mean(axis=0)
    for op in transform["ops"]:
        if op == "mirror_v":
            pts_t = reflect_along_axis(pts_t, ref_center, axis_unit)
        elif op == "rot180":
            pts_t = rotate_points_180(pts_t)

    # 3) Skalieren + 4) Verschieben
    pts_t = pts_t * transform["scale"]
    pts_t = pts_t + np.array([transform["dx"], transform["dy"]])
    return pts_t


def extract_key(name: str) -> str | None:
    m = re.search(r"(\d+_\d+)", name)
    return m.group(1) if m else None


def _norm_key(name: str) -> str:
    return re.sub(r"[^a-z0-9]+", "", (name or "").lower())


def _index_dxf_files(folder: str):
    by_name: dict[str, str] = {}
    by_stem: dict[str, str] = {}
    by_norm: dict[str, str] = {}
    if not folder or not os.path.isdir(folder):
        return by_name, by_stem, by_norm
    for root, _dirs, files in os.walk(folder):
        for fname in files:
            if not fname.lower().endswith(".dxf"):
                continue
            fpath = os.path.join(root, fname)
            name_key = fname.lower()
            stem_key = os.path.splitext(fname)[0].lower()
            if name_key not in by_name:
                by_name[name_key] = fpath
            if stem_key not in by_stem:
                by_stem[stem_key] = fpath
            norm_name = _norm_key(fname)
            norm_stem = _norm_key(os.path.splitext(fname)[0])
            if norm_name and norm_name not in by_norm:
                by_norm[norm_name] = fpath
            if norm_stem and norm_stem not in by_norm:
                by_norm[norm_stem] = fpath
    return by_name, by_stem, by_norm


def _resolve_dxf_path(raw_value: str,
                      by_name: dict[str, str],
                      by_stem: dict[str, str],
                      by_norm: dict[str, str]) -> str | None:
    if raw_value is None:
        return None
    raw = str(raw_value).strip().strip('"').strip("'")
    if not raw:
        return None
    base = os.path.basename(raw)
    key = base.lower()
    if key in by_name:
        return by_name[key]
    stem_key = os.path.splitext(base)[0].lower()
    if stem_key in by_stem:
        return by_stem[stem_key]
    norm_name = _norm_key(base)
    norm_stem = _norm_key(os.path.splitext(base)[0])
    if norm_name in by_norm:
        return by_norm[norm_name]
    return by_norm.get(norm_stem)


def _detect_pair_columns(fieldnames: list[str]):
    def norm(s: str) -> str:
        return re.sub(r"[^a-z0-9]+", "", (s or "").lower())

    norm_map = {norm(h): h for h in fieldnames if h}

    def find(keys: list[str]) -> str | None:
        for n, orig in norm_map.items():
            for k in keys:
                if k in n:
                    return orig
        return None

    frame_col = find(["rahmen", "frame"])
    closed_col = find(["geschlossen", "closed", "lock", "schloss"])
    return frame_col, closed_col


def _load_pairs_csv_map(csv_path: str,
                        frame_dir: str,
                        lock_dir: str) -> dict[str, str]:
    if not csv_path or not os.path.isfile(csv_path):
        return {}

    by_name_frame, by_stem_frame, by_norm_frame = _index_dxf_files(frame_dir)
    by_name_lock, by_stem_lock, by_norm_lock = _index_dxf_files(lock_dir)

    try:
        import csv as _csv
        with open(csv_path, "r", encoding="utf-8", errors="ignore", newline="") as f:
            sample = f.read(4096)
            f.seek(0)
            try:
                dialect = _csv.Sniffer().sniff(sample)
            except Exception:
                dialect = _csv.get_dialect("excel")
            reader = _csv.DictReader(f, dialect=dialect)
            if not reader.fieldnames:
                return {}

            frame_col, closed_col = _detect_pair_columns(reader.fieldnames)
            if frame_col is None or closed_col is None:
                return {}

            mapping: dict[str, str] = {}
            for row in reader:
                frame_raw = row.get(frame_col, "")
                closed_raw = row.get(closed_col, "")
                frame_path = _resolve_dxf_path(frame_raw, by_name_frame, by_stem_frame, by_norm_frame)
                lock_path = _resolve_dxf_path(closed_raw, by_name_lock, by_stem_lock, by_norm_lock)
                if not frame_path or not lock_path:
                    continue
                key = _norm_key(os.path.basename(frame_path))
                mapping[key] = lock_path
            return mapping
    except Exception:
        return {}


def _load_config() -> dict:
    if not os.path.isfile(CONFIG_PATH):
        return {}
    try:
        with open(CONFIG_PATH, "r", encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return {}


def _save_config(data: dict):
    try:
        with open(CONFIG_PATH, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)
    except Exception:
        pass


def run_top5_for_frame(frame_path: str,
                       axis_choice: str | None = None,
                       side_flag: str | None = None,
                       pool_rahmen_dir: str | None = None,
                       pool_schloss_dir: str | None = None,
                       pairs_csv: str | None = None,
                       out_dir: str | None = None,
                       use_dialog_for_config: bool = True,
                       force_config_dialog: bool = False):
    global POOL_RAHMEN_DIR, POOL_SCHLOSS_DIR, PAIRS_CSV

    if not frame_path:
        return None

    if pool_rahmen_dir:
        POOL_RAHMEN_DIR = pool_rahmen_dir
    if pool_schloss_dir:
        POOL_SCHLOSS_DIR = pool_schloss_dir
    if pairs_csv is not None:
        PAIRS_CSV = pairs_csv

    if not ensure_config(force=force_config_dialog, use_dialog=use_dialog_for_config):
        print("❌ Pool-Ordner fehlen. Abbruch.")
        return None

    if not POOL_RAHMEN_DIR or not POOL_SCHLOSS_DIR:
        print("❌ Pool-Ordner fehlen. Abbruch.")
        return None

    out_base = out_dir or OUTDIR
    os.makedirs(out_base, exist_ok=True)

    print("==== Rahmenvergleich + Schloss-Top5 ====")
    print(f"Neuer Rahmen: {frame_path}")
    print(f"Pool Rahmen:  {POOL_RAHMEN_DIR}")
    print(f"Pool Schloss: {POOL_SCHLOSS_DIR}")
    if PAIRS_CSV:
        print(f"Pairs CSV:    {PAIRS_CSV}")

    # CSV-Mapping (Frame -> Closed) wenn vorhanden
    pair_map = _load_pairs_csv_map(PAIRS_CSV, POOL_RAHMEN_DIR, POOL_SCHLOSS_DIR)

    # Fallback: Schlüssel-Mapping (z.B. 123_456 aus Dateiname)
    schloss_map = {}
    for fname in os.listdir(POOL_SCHLOSS_DIR):
        if not fname.lower().endswith(".dxf"):
            continue
        key = extract_key(fname)
        if key and key not in schloss_map:
            schloss_map[key] = os.path.join(POOL_SCHLOSS_DIR, fname)

    # --- Neues Rahmen-Ref ---
    ref_raw = load_outer_contour(frame_path)
    if axis_choice in ("vertical", "horizontal"):
        ref_canon = canonicalize_by_choice(ref_raw, axis_choice, side_flag)
        ref_rot = 0.0
    else:
        ref_axis_type, _, _, _, _ = detect_symmetry_axis(ref_raw)
        if ref_axis_type == "v":
            ref_canon = ref_raw
            ref_rot = 0.0
        else:
            ref_canon = rotate_points(ref_raw, np.pi / 2)
            ref_rot = np.pi / 2

    ref_axis_center = axis_center_value(ref_canon, "v")

    # --- Pool Rahmen laden + vergleichen ---
    candidates = []
    for fname in sorted(os.listdir(POOL_RAHMEN_DIR)):
        if not fname.lower().endswith(".dxf"):
            continue
        fpath = os.path.join(POOL_RAHMEN_DIR, fname)
        try:
            cmp_raw = load_outer_contour(fpath)
            if axis_choice in ("vertical", "horizontal"):
                cmp_canon = canonicalize_by_choice(cmp_raw, axis_choice, side_flag)
                cmp_rot = 0.0
            else:
                cmp_axis_type, _, _, _, _ = detect_symmetry_axis(cmp_raw)
                if cmp_axis_type == "v":
                    cmp_canon = cmp_raw
                    cmp_rot = 0.0
                else:
                    cmp_canon = rotate_points(cmp_raw, np.pi / 2)
                    cmp_rot = np.pi / 2

            transform = best_match_transform(ref_canon, ref_axis_center, cmp_canon)
            key = extract_key(fname)
            candidates.append(
                {
                    "frame_name": fname,
                    "frame_path": fpath,
                    "key": key,
                    "transform": transform,
                    "cmp_rot": cmp_rot,
                    "score": transform["score"],
                }
            )
        except Exception as e:
            print(f"❌ Fehler bei {fname}: {e}")

    if not candidates:
        print("Keine Rahmen im Pool gefunden.")
        return None

    candidates.sort(key=lambda x: x["score"], reverse=True)
    top = candidates[:TOP_N]

    results = []
    fig, axes = plt.subplots(1, len(top), figsize=(4 * len(top), 4), squeeze=False)

    frame_stem = os.path.splitext(os.path.basename(frame_path))[0]
    run_outdir = os.path.join(out_base, frame_stem)
    os.makedirs(run_outdir, exist_ok=True)

    for i, item in enumerate(top):
        lock_path = None
        norm_frame_key = _norm_key(item["frame_name"])
        if norm_frame_key in pair_map:
            lock_path = pair_map[norm_frame_key]
        else:
            key = item["key"]
            lock_path = schloss_map.get(key)

        if not lock_path:
            print(f"⚠️ Kein Schloss für {item['frame_name']}")
            continue

        lock_raw = load_outer_contour(lock_path)
        if axis_choice in ("vertical", "horizontal"):
            ref_plot, lock_plot = align_lock_standard(ref_raw, lock_raw, axis_choice, side_flag, gap_mm=None)
        else:
            lock_canon = rotate_points(lock_raw, item["cmp_rot"]) if item["cmp_rot"] != 0.0 else lock_raw
            lock_aligned = apply_transform(lock_canon, ref_canon, item["transform"])
            if ref_rot != 0.0:
                ref_plot = rotate_points(ref_canon, -ref_rot)
                lock_plot = rotate_points(lock_aligned, -ref_rot)
            else:
                ref_plot = ref_canon
                lock_plot = lock_aligned

        gaps = compute_gap_metrics(ref_plot, lock_plot)
        gscore, gerr = gap_score(gaps, TARGET_GAP_MM)
        collides, coll_mode = collision_check(ref_plot, lock_plot, OVERLAP_TOL_MM)

        out_lock = os.path.join(run_outdir, f"lock_aligned_{i+1}.dxf")
        save_lock_dxf(out_lock, lock_plot)

        out_png = os.path.join(run_outdir, f"overlay_{i+1}.png")
        plt.figure(figsize=(5, 5))
        plot_overlay(
            plt.gca(),
            ref_plot,
            lock_plot,
            gaps,
            title=f"{item['frame_name']}\nFrame {item['score']:.1f} | Gap {gscore:.1f}\nCollision {collides}",
        )
        plt.tight_layout()
        plt.savefig(out_png, dpi=200, bbox_inches="tight")
        plt.close()

        plot_overlay(
            axes[0, i],
            ref_plot,
            lock_plot,
            gaps,
            title=f"#{i+1} {item['frame_name']}\nFrame {item['score']:.1f} | Gap {gscore:.1f}",
        )

        results.append(
            {
                "rank": i + 1,
                "frame_name": item["frame_name"],
                "frame_score": item["score"],
                "gap_score": gscore,
                "gap_error_sum": gerr,
                "gap_top": gaps["top"],
                "gap_bottom": gaps["bottom"],
                "gap_left": gaps["left"],
                "gap_right": gaps["right"],
                "collision": collides,
                "collision_mode": coll_mode,
                "lock_path": lock_path,
                "overlay_png": out_png,
                "lock_aligned_dxf": out_lock,
            }
        )

    # Top-5 Übersicht
    fig.suptitle("Top-5: neuer Rahmen + zugehöriges Schloss (geschlossen)", fontsize=10)
    out_overview = os.path.join(run_outdir, "top5_overlays.png")
    plt.tight_layout()
    plt.savefig(out_overview, dpi=200, bbox_inches="tight")
    plt.close(fig)

    # CSV + JSON
    out_csv = os.path.join(run_outdir, "results_top5.csv")
    out_json = os.path.join(run_outdir, "results_top5.json")
    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        if results:
            w = csv.DictWriter(f, fieldnames=list(results[0].keys()))
            w.writeheader()
            w.writerows(results)

    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(results, f, ensure_ascii=False, indent=2)

    print(f"✅ Fertig. Ausgabe in: {run_outdir}")
    print(f"- {out_overview}")
    print(f"- {out_csv}")
    print(f"- {out_json}")

    return {
        "out_dir": run_outdir,
        "overview_png": out_overview,
        "results": results,
        "csv": out_csv,
        "json": out_json,
    }


def ensure_config(force: bool = False, use_dialog: bool = True) -> bool:
    global POOL_RAHMEN_DIR, POOL_SCHLOSS_DIR, PAIRS_CSV

    cfg = _load_config()
    if cfg and not force:
        POOL_RAHMEN_DIR = cfg.get("pool_rahmen_dir", POOL_RAHMEN_DIR)
        POOL_SCHLOSS_DIR = cfg.get("pool_schloss_dir", POOL_SCHLOSS_DIR)
        PAIRS_CSV = cfg.get("pairs_csv", PAIRS_CSV)

    if POOL_RAHMEN_DIR and POOL_SCHLOSS_DIR and not force:
        return True

    if not use_dialog:
        return False

    try:
        import tkinter as tk
        from tkinter import filedialog

        root = tk.Tk()
        root.withdraw()
        pool_frames = filedialog.askdirectory(title="Pool: Rahmen-Ordner wählen")
        if not pool_frames:
            return False
        pool_locks = filedialog.askdirectory(title="Pool: Geschlossene Schlösser-Ordner wählen")
        if not pool_locks:
            return False
        csv_path = filedialog.askopenfilename(
            title="CSV mit Paaren wählen (optional)",
            filetypes=[("CSV", "*.csv"), ("Alle Dateien", "*.*")],
        )
        POOL_RAHMEN_DIR = pool_frames
        POOL_SCHLOSS_DIR = pool_locks
        PAIRS_CSV = csv_path or ""
        _save_config(
            {
                "pool_rahmen_dir": POOL_RAHMEN_DIR,
                "pool_schloss_dir": POOL_SCHLOSS_DIR,
                "pairs_csv": PAIRS_CSV,
            }
        )
        return True
    except Exception:
        return False


def compute_gap_metrics(ref_pts, lock_pts):
    ref_xmin, ref_ymin = ref_pts.min(axis=0)
    ref_xmax, ref_ymax = ref_pts.max(axis=0)
    lock_xmin, lock_ymin = lock_pts.min(axis=0)
    lock_xmax, lock_ymax = lock_pts.max(axis=0)

    gap_left = ref_xmin - lock_xmin
    gap_right = lock_xmax - ref_xmax
    gap_top = lock_ymax - ref_ymax
    gap_bottom = ref_ymin - lock_ymin

    return {
        "left": float(gap_left),
        "right": float(gap_right),
        "top": float(gap_top),
        "bottom": float(gap_bottom),
    }


def gap_score(gaps: dict, target: float):
    err = sum(abs(gaps[k] - target) for k in ("top", "bottom", "left", "right"))
    score = max(0.0, 100.0 - err * 10.0)
    return score, err


def collision_check(ref_pts, lock_pts, tol_mm: float):
    if Polygon is None:
        # Fallback: bbox-based
        gaps = compute_gap_metrics(ref_pts, lock_pts)
        min_gap = min(gaps.values())
        return min_gap < -tol_mm, "bbox"

    try:
        ref_poly = Polygon(ref_pts).buffer(0)
        lock_poly = Polygon(lock_pts).buffer(0)
        if ref_poly.is_empty or lock_poly.is_empty:
            return False, "shapely_empty"
        ref_shrunk = ref_poly.buffer(-tol_mm)
        if ref_shrunk.is_empty:
            # zu klein zum schrumpfen -> harte Schnittprüfung
            return ref_poly.intersects(lock_poly), "shapely_hard"
        return ref_shrunk.intersects(lock_poly), "shapely_shrunk"
    except Exception:
        gaps = compute_gap_metrics(ref_pts, lock_pts)
        min_gap = min(gaps.values())
        return min_gap < -tol_mm, "bbox"


def save_lock_dxf(out_path: str, pts: np.ndarray):
    doc = ezdxf.new()
    msp = doc.modelspace()
    msp.add_lwpolyline(pts.tolist(), close=True)
    doc.saveas(out_path)


def plot_overlay(ax, ref_pts, lock_pts, gaps, title):
    ax.plot(ref_pts[:, 0], ref_pts[:, 1], "b-", linewidth=0.65, label="Rahmen (neu)")
    ax.plot(lock_pts[:, 0], lock_pts[:, 1], "r-", linewidth=0.5, label="Schloss (geschlossen)")

    # Messlinien (bbox-basiert)
    ref_xmin, ref_ymin = ref_pts.min(axis=0)
    ref_xmax, ref_ymax = ref_pts.max(axis=0)
    lock_xmin, lock_ymin = lock_pts.min(axis=0)
    lock_xmax, lock_ymax = lock_pts.max(axis=0)

    # oben
    x_mid = (ref_xmin + ref_xmax) / 2
    ax.plot([x_mid, x_mid], [ref_ymax, lock_ymax], "k--", linewidth=0.4)
    ax.text(x_mid, (ref_ymax + lock_ymax) / 2, f"top {gaps['top']:.1f}mm", fontsize=7, ha="center")
    # unten
    ax.plot([x_mid, x_mid], [lock_ymin, ref_ymin], "k--", linewidth=0.4)
    ax.text(x_mid, (lock_ymin + ref_ymin) / 2, f"bot {gaps['bottom']:.1f}mm", fontsize=7, ha="center")
    # links
    y_mid = (ref_ymin + ref_ymax) / 2
    ax.plot([lock_xmin, ref_xmin], [y_mid, y_mid], "k--", linewidth=0.4)
    ax.text((lock_xmin + ref_xmin) / 2, y_mid, f"L {gaps['left']:.1f}mm", fontsize=7, ha="center", va="bottom")
    # rechts
    ax.plot([ref_xmax, lock_xmax], [y_mid, y_mid], "k--", linewidth=0.4)
    ax.text((ref_xmax + lock_xmax) / 2, y_mid, f"R {gaps['right']:.1f}mm", fontsize=7, ha="center", va="bottom")

    ax.set_title(title, fontsize=8)
    ax.set_aspect("equal", adjustable="box")
    ax.legend(fontsize=7, loc="lower center", frameon=True)


def main():
    if not ensure_config(force=FORCE_CONFIG_DIALOG, use_dialog=USE_FILE_DIALOG):
        print("❌ Pool-Ordner fehlen. Abbruch.")
        return

    # Loop: immer wieder neuen Rahmen wählen
    if USE_FILE_DIALOG:
        try:
            import tkinter as tk
            from tkinter import filedialog

            root = tk.Tk()
            root.withdraw()
            while True:
                path = filedialog.askopenfilename(
                    title="Neuen Rahmen wählen (DXF)",
                    filetypes=[("DXF", "*.dxf")],
                )
                if not path:
                    print("⏹ Kein Rahmen gewählt. Ende.")
                    break
                run_top5_for_frame(path)
        except Exception as e:
            print(f"⚠️ Datei-Dialog nicht verfügbar: {e}")
    else:
        if not NEW_RAHMEN_PATH:
            print("❌ Kein neuer Rahmen gewählt. Abbruch.")
            return
        run_top5_for_frame(NEW_RAHMEN_PATH)


if __name__ == "__main__":
    main()
