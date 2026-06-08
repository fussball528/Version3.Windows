# rahmenvergleich_final_v6.py
# DXF-Vergleich mit richtungsabhängigen Abweichungen (unten, links, rechts)
# - Orthogonale Maßlinien (links/rechts horizontal, unten vertikal)
# - Umfangsvergleich (Δ Umfang in mm)
# - Obenbündige & mittige Ausrichtung, maßhaltig, Toleranzbewertung
# - Kompatibel mit macOS 15.7 und Python 3.9+
# - Testet Referenz auch um 180° gedreht

import matplotlib
matplotlib.use("Agg")  # kein GUI-Backend -> stabil auf macOS

import os
import ezdxf
import numpy as np
import matplotlib.pyplot as plt
from ezdxf import disassemble

# ================= Einstellungen =================
TOLERANZ_MM = 5.0
SPLINE_STEPS = 200
OUTDIR = "vergleich_out"

# <<< Pfade hier anpassen >>>
ref_file = "/Users/jonahhoke/Desktop/praxisprojekt2/neu/Daten_fertig/rahmen/kattfix_81_1136_ - Part 3.dxf"
cmp_dir = "/Users/jonahhoke/Desktop/praxisprojekt2/neu/Daten_fertig/rahmen"
# =================================================


# ---------- Hilfsfunktionen ----------
def polygon_area(pts: np.ndarray) -> float:
    x, y = pts[:, 0], pts[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


def is_closed(points, tol=1e-6):
    if len(points) < 3:
        return False
    return np.linalg.norm(points[0] - points[-1]) <= tol


def perimeter(pts: np.ndarray) -> float:
    """Berechnet die Gesamtlänge der Kontur (Umfang)."""
    if len(pts) < 2:
        return 0.0
    if not is_closed(pts):
        pts = np.vstack([pts, pts[0]])
    return float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))


def load_outer_contour(path: str) -> np.ndarray:
    """Liest die größte geschlossene Kontur (Außenlinie)."""
    doc = ezdxf.readfile(path)
    msp = doc.modelspace()
    candidates = []

    # LWPOLYLINE
    for e in msp.query("LWPOLYLINE"):
        pts = np.array([(vx, vy) for vx, vy, *_ in e.get_points()], dtype=float)
        if len(pts) >= 3 and (e.closed or is_closed(pts)):
            candidates.append(pts)

    # 2D POLYLINE
    for e in msp.query("POLYLINE"):
        if e.is_2d_polyline:
            pts = np.array([(v.dxf.location.x, v.dxf.location.y) for v in e.vertices], dtype=float)
            if len(pts) >= 3 and (e.is_closed or is_closed(pts)):
                candidates.append(pts)

    # SPLINE
    for e in msp.query("SPLINE"):
        try:
            pts = np.array([(p[0], p[1]) for p in e.approximate(SPLINE_STEPS)], dtype=float)
            if len(pts) >= 3:
                if not is_closed(pts, tol=1e-2):
                    if np.linalg.norm(pts[0] - pts[-1]) < 1.0:
                        pts = np.vstack([pts, pts[0]])
                if is_closed(pts):
                    candidates.append(pts)
        except Exception:
            pass

    # Fallback: konvexe Hülle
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


def convex_hull(points: np.ndarray) -> np.ndarray:
    pts = np.unique(points, axis=0)
    if len(pts) < 3:
        return None
    pts = pts[np.lexsort((pts[:, 1], pts[:, 0]))]

    def cross(o, a, b): return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])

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


def bbox_metrics(pts):
    x_min, y_min = pts.min(axis=0)
    x_max, y_max = pts.max(axis=0)
    return (x_max - x_min), (y_max - y_min), len(pts)


def estimate_vertical_symmetry_axis_x(points, num_slices=50):
    """Vertikale Symmetrieachse (x) für annähernd symmetrische Kontur."""
    if points is None or len(points) == 0:
        return 0.0

    xs = points[:, 0]
    ys = points[:, 1]
    min_x, max_x = float(xs.min()), float(xs.max())
    min_y, max_y = float(ys.min()), float(ys.max())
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


def orient_points_for_selection(points, axis_choice: str | None, side_flag: str | None):
    """Richtet Punkte wie in der Pipeline aus (Achse/Seite)."""
    if points is None or len(points) == 0:
        return points

    pts = points.copy()

    if axis_choice == "horizontal":
        pts = np.column_stack([-pts[:, 1], pts[:, 0]])

    axis_x = estimate_vertical_symmetry_axis_x(pts)

    if side_flag == "o":
        min_y, max_y = float(pts[:, 1].min()), float(pts[:, 1].max())
        cx = axis_x
        cy = 0.5 * (min_y + max_y)
        pts = np.column_stack([2 * cx - pts[:, 0], 2 * cy - pts[:, 1]])

    return pts


def center_points(P):
    return P - P.mean(axis=0)


def rotate_points_180(pts: np.ndarray) -> np.ndarray:
    """Dreht alle Punkte um 180° um den Schwerpunkt der Kontur."""
    center = pts.mean(axis=0)
    return (center * 2.0) - pts


def hausdorff_np(A, B):
    def cdist_min_per_row(X, Y, chunk=4096):
        mins = np.empty(len(X), dtype=float)
        for i in range(0, len(X), chunk):
            Xi = X[i:i+chunk]
            d2 = ((Xi[:, None, :] - Y[None, :, :]) ** 2).sum(axis=2)
            mins[i:i+chunk] = np.sqrt(d2.min(axis=1))
        return mins
    d1 = cdist_min_per_row(A, B).max()
    d2 = cdist_min_per_row(B, A).max()
    return max(d1, d2)


def score(ref_pts, cmp_pts, ref_w, ref_h, ref_c):
    w, h, c = bbox_metrics(cmp_pts)
    mw = abs(ref_w - w)
    mh = abs(ref_h - h)
    s_mass = 100 - (mw + mh) / (2 * TOLERANZ_MM) * 100
    s_mass = float(np.clip(s_mass, 0, 100))

    A = center_points(ref_pts)
    B = center_points(cmp_pts)
    hd1 = hausdorff_np(A, B)
    hd2 = hausdorff_np(A, -B)
    if hd2 < hd1:
        cmp_pts = -cmp_pts
        hd = hd2
    else:
        hd = hd1

    s_shape = max(0.0, 100.0 - hd * 2.0)
    s_corner = max(0.0, 100.0 - abs(ref_c - c) * 3.0)
    total = s_mass * 0.4 + s_shape * 0.4 + s_corner * 0.2
    return total, (w, h, c), cmp_pts


# ---------- Ausrichtung ----------
def normalize_to_reference(ref_pts, cmp_pts):
    """Richtet Vergleichs-Kontur obenbündig und mittig zur Referenz aus."""
    rw, rh, _ = bbox_metrics(ref_pts)
    cw, ch, _ = bbox_metrics(cmp_pts)

    sx, sy = rw / cw if cw > 0 else 1, rh / ch if ch > 0 else 1
    s = (sx + sy) / 2.0
    cmp_scaled = cmp_pts * s

    ref_xmin, ref_ymin = ref_pts.min(axis=0)
    ref_xmax, ref_ymax = ref_pts.max(axis=0)
    cmp_xmin, cmp_ymin = cmp_scaled.min(axis=0)
    cmp_xmax, cmp_ymax = cmp_scaled.max(axis=0)

    ref_center_x = (ref_xmin + ref_xmax) / 2
    cmp_center_x = (cmp_xmin + cmp_xmax) / 2
    dx = ref_center_x - cmp_center_x
    dy = ref_ymax - cmp_ymax

    cmp_aligned = cmp_scaled + np.array([dx, dy])
    return cmp_aligned, s


# ---------- Richtungsabweichungen orthogonal ----------
def directional_deviations_axis_aligned(ref_pts, cmp_pts):
    """Berechnet senkrechte (unten) und waagerechte (links/rechts) Abweichungen."""
    i_ref_bot, i_cmp_bot = np.argmin(ref_pts[:, 1]), np.argmin(cmp_pts[:, 1])
    ref_bot, cmp_bot = ref_pts[i_ref_bot], cmp_pts[i_cmp_bot]
    dy = abs(ref_bot[1] - cmp_bot[1])

    i_ref_l, i_cmp_l = np.argmin(ref_pts[:, 0]), np.argmin(cmp_pts[:, 0])
    ref_l, cmp_l = ref_pts[i_ref_l], cmp_pts[i_cmp_l]
    dx_l = abs(ref_l[0] - cmp_l[0])

    i_ref_r, i_cmp_r = np.argmax(ref_pts[:, 0]), np.argmax(cmp_pts[:, 0])
    ref_r, cmp_r = ref_pts[i_ref_r], cmp_pts[i_cmp_r]
    dx_r = abs(ref_r[0] - cmp_r[0])

    return [
        ("unten", dy, ref_bot, cmp_bot, "v"),
        ("links", dx_l, ref_l, cmp_l, "h"),
        ("rechts", dx_r, ref_r, cmp_r, "h"),
    ]


# ---------- Plotfunktionen ----------
def overlay_pair(ref_pts, cmp_pts, out_path, title, w=None, h=None):
    devs = directional_deviations_axis_aligned(ref_pts, cmp_pts)
    ref_per, cmp_per = perimeter(ref_pts), perimeter(cmp_pts)
    d_per = abs(ref_per - cmp_per)

    plt.figure(figsize=(6, 6))
    plt.plot(ref_pts[:, 0], ref_pts[:, 1], "r-", label="Referenz", linewidth=0.65)
    plt.plot(cmp_pts[:, 0], cmp_pts[:, 1], "b-", label="Vergleich", linewidth=0.5)

    for name, dist, ref_p, cmp_p, orient in devs:
        if orient == "h":
            y = (ref_p[1] + cmp_p[1]) / 2
            plt.plot([ref_p[0], cmp_p[0]], [y, y], "k--", linewidth=0.4)
            plt.text((ref_p[0] + cmp_p[0]) / 2, y, f"{name}: Δ={dist:.1f}mm",
                     fontsize=8, ha="center", va="bottom",
                     bbox=dict(facecolor="white", alpha=0.6, edgecolor="none", pad=1))
        else:
            x = (ref_p[0] + cmp_p[0]) / 2
            plt.plot([x, x], [ref_p[1], cmp_p[1]], "k--", linewidth=0.4)
            plt.text(x, (ref_p[1] + cmp_p[1]) / 2, f"{name}: Δ={dist:.1f}mm",
                     fontsize=8, ha="center", va="bottom",
                     bbox=dict(facecolor="white", alpha=0.6, edgecolor="none", pad=1))

    plt.axis("equal")
    plt.legend(fontsize=8, loc="lower center", frameon=True)

    parts = [f"{n}:{d:.1f}mm" for n, d, *_ in devs]
    info = f" | {w:.1f}×{h:.1f}mm | " + " | ".join(parts) + \
           f" | ΔUmfang={d_per:.1f}mm (Ref {ref_per:.1f}, Vergl {cmp_per:.1f})"
    plt.title(f"{title}{info}", fontsize=9, pad=8)
    plt.tight_layout()
    plt.savefig(out_path, dpi=300)
    plt.close()


def overlay_topN_side_by_side(items, out_path, N=5):
    cols = min(N, len(items))
    fig, axes = plt.subplots(1, cols, figsize=(5.7 * cols, 5.3), constrained_layout=True)
    if cols == 1:
        axes = [axes]

    for ax, (name, sc, w, h, cmp_pts, ref_label, ref_pts_item) in zip(axes, items):
        devs = directional_deviations_axis_aligned(ref_pts_item, cmp_pts)
        ref_per, cmp_per = perimeter(ref_pts_item), perimeter(cmp_pts)
        d_per = abs(ref_per - cmp_per)

        ax.plot(ref_pts_item[:, 0], ref_pts_item[:, 1], "r-", linewidth=0.65, label="Referenz")
        ax.plot(cmp_pts[:, 0], cmp_pts[:, 1], "b-", linewidth=0.5, label="Vergleich")

        for n, dist, ref_p, cmp_p, orient in devs:
            if orient == "h":
                y = (ref_p[1] + cmp_p[1]) / 2
                ax.plot([ref_p[0], cmp_p[0]], [y, y], "k--", linewidth=0.35)
                ax.text((ref_p[0] + cmp_p[0]) / 2, y, f"{n}:{dist:.1f}mm",
                        fontsize=7, ha="center", va="bottom",
                        bbox=dict(facecolor="white", alpha=0.6, edgecolor="none", pad=0.8))
            else:
                x = (ref_p[0] + cmp_p[0]) / 2
                ax.plot([x, x], [ref_p[1], cmp_p[1]], "k--", linewidth=0.35)
                ax.text(x, (ref_p[1] + cmp_p[1]) / 2, f"{n}:{dist:.1f}mm",
                        fontsize=7, ha="center", va="bottom",
                        bbox=dict(facecolor="white", alpha=0.6, edgecolor="none", pad=0.8))

        ax.set_aspect("equal", adjustable="box")
        ax.legend(fontsize=7, loc="lower center", frameon=True)
        short_name = os.path.splitext(name)[0]
        parts = [f"{n}:{d:.1f}mm" for n, d, *_ in devs]
        ax.set_title(f"{short_name}\nScore {sc:.1f}% ({ref_label}) | {w:.1f}×{h:.1f}mm\n"
                     + " | ".join(parts)
                     + f"\nΔU={d_per:.1f}mm (R{ref_per:.1f}/V{cmp_per:.1f})",
                     fontsize=8, pad=6)

    fig.suptitle("Top-5 Überlagerungen (obenbündig + mittig, Δ unten/links/rechts, Umfang)",
                 fontsize=10, y=1.04)
    plt.savefig(out_path, dpi=300, bbox_inches="tight")
    plt.close()


def best_match_against_refs(ref_variants, cmp_pts):
    """Vergleicht die Kontur mit allen Referenzvarianten und liefert das beste Ergebnis."""
    best = None
    for ref_label, ref_pts, ref_w, ref_h, ref_c in ref_variants:
        sc, (w, h, _), cmp_oriented = score(ref_pts, cmp_pts.copy(), ref_w, ref_h, ref_c)
        cmp_aligned, _ = normalize_to_reference(ref_pts, cmp_oriented)
        candidate = (sc, w, h, cmp_aligned, ref_label, ref_pts)
        if best is None or sc > best[0]:
            best = candidate
    return best


def run_comparison(ref_path: str,
                   cmp_dir_path: str,
                   outdir: str | None = None,
                   skip_ref: bool = True,
                   axis_choice: str | None = None,
                   side_flag: str | None = None):
    """Vergleicht alle DXF in cmp_dir_path gegen ref_path und erzeugt Overlay-PNGs."""
    if not ref_path:
        raise ValueError("ref_path fehlt.")
    if not cmp_dir_path:
        raise ValueError("cmp_dir_path fehlt.")
    if outdir is None:
        outdir = OUTDIR
    os.makedirs(outdir, exist_ok=True)

    ref_abs = os.path.abspath(ref_path)

    ref_pts = load_outer_contour(ref_path)
    if axis_choice in ("vertical", "horizontal") or side_flag in ("u", "o"):
        ref_pts = orient_points_for_selection(ref_pts, axis_choice, side_flag)
        ref_w, ref_h, ref_c = bbox_metrics(ref_pts)
        ref_variants = [("gewählt", ref_pts, ref_w, ref_h, ref_c)]
    else:
        ref_w, ref_h, ref_c = bbox_metrics(ref_pts)
        ref_pts_rot = rotate_points_180(ref_pts)
        ref_w_rot, ref_h_rot, ref_c_rot = bbox_metrics(ref_pts_rot)
        ref_variants = [
            ("normal", ref_pts, ref_w, ref_h, ref_c),
            ("rot180", ref_pts_rot, ref_w_rot, ref_h_rot, ref_c_rot),
        ]

    results = []
    items = []

    for fname in sorted(os.listdir(cmp_dir_path)):
        if not fname.lower().endswith(".dxf"):
            continue
        fpath = os.path.join(cmp_dir_path, fname)
        if skip_ref and os.path.abspath(fpath) == ref_abs:
            continue
        cmp_pts = load_outer_contour(fpath)
        if axis_choice in ("vertical", "horizontal") or side_flag in ("u", "o"):
            cmp_pts = orient_points_for_selection(cmp_pts, axis_choice, side_flag)
        best = best_match_against_refs(ref_variants, cmp_pts)
        sc, w, h, cmp_aligned, ref_label, ref_pts_used = best
        out_png = os.path.join(outdir, f"overlay_{os.path.splitext(fname)[0]}.png")
        overlay_pair(ref_pts_used, cmp_aligned, out_png,
                     f"{fname} | Score {sc:.1f}% | Ref:{ref_label}", w, h)
        results.append({
            "name": fname,
            "score": sc,
            "width": w,
            "height": h,
            "ref_label": ref_label,
            "overlay_png": out_png,
        })
        items.append((fname, sc, w, h, cmp_aligned, ref_label, ref_pts_used))

    results.sort(key=lambda r: r["score"], reverse=True)
    items.sort(key=lambda t: t[1], reverse=True)

    top5_path = None
    best_overlay = None
    if results:
        best_overlay = results[0]["overlay_png"]
        out_top5 = os.path.join(outdir, "top5_side_by_side.png")
        overlay_topN_side_by_side(items[:5], out_top5, N=5)
        top5_path = out_top5

    return results, top5_path, best_overlay


# ================ Hauptprogramm ================
def main():
    os.makedirs(OUTDIR, exist_ok=True)
    print(f"\n📂 Referenz: {ref_file}")
    print(f"📁 Vergleichsordner: {cmp_dir}\n")

    ref_pts = load_outer_contour(ref_file)
    ref_w, ref_h, ref_c = bbox_metrics(ref_pts)
    ref_pts_rot = rotate_points_180(ref_pts)
    ref_w_rot, ref_h_rot, ref_c_rot = bbox_metrics(ref_pts_rot)
    ref_variants = [
        ("normal", ref_pts, ref_w, ref_h, ref_c),
        ("rot180", ref_pts_rot, ref_w_rot, ref_h_rot, ref_c_rot),
    ]

    results = []
    for fname in sorted(os.listdir(cmp_dir)):
        if not fname.lower().endswith(".dxf"):
            continue
        fpath = os.path.join(cmp_dir, fname)
        print(f"🔍 {fname} …")
        try:
            cmp_pts = load_outer_contour(fpath)
            best = best_match_against_refs(ref_variants, cmp_pts)
            sc, w, h, cmp_aligned, ref_label, ref_pts_used = best
            results.append((fname, sc, w, h, cmp_aligned, ref_label, ref_pts_used))
            out_png = os.path.join(OUTDIR, f"overlay_{os.path.splitext(fname)[0]}.png")
            overlay_pair(ref_pts_used, cmp_aligned, out_png,
                         f"{fname} | Score {sc:.1f}% | Ref:{ref_label}", w, h)
            print(f"   ✅ Score: {sc:.1f}% ({ref_label}) → {out_png}")
        except Exception as e:
            print(f"   ❌ Fehler: {e}")

    if not results:
        print("Keine auswertbaren Dateien gefunden.")
        return

    results.sort(key=lambda t: t[1], reverse=True)
    print("\n=== Ergebnisse (sortiert) ===")
    print(f"{'Datei':40} {'B(mm)':>8} {'H(mm)':>8} {'Score(%)':>9} {'Ref':>8}")
    for fname, sc, w, h, _, ref_label, _ in results:
        print(f"{fname:40} {w:8.1f} {h:8.1f} {sc:9.1f} {ref_label:>8}")

    if len(results) >= 5:
        top5 = results[:5]
        out_top5 = os.path.join(OUTDIR, "top5_side_by_side.png")
        overlay_topN_side_by_side(top5, out_top5, N=5)
        print(f"\n🏆 Top-5 nebeneinander: {out_top5}")
    else:
        print("\n(<5 Dateien → kein Top-5-Bild erstellt.)")


if __name__ == "__main__":
    main()
