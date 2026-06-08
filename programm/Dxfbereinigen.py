import os
import math
import ezdxf
import tkinter as tk
from tkinter import filedialog

from shapely.geometry import LineString
from shapely.ops import polygonize, unary_union

import numpy as np

# =========================
# Einstellungen
# =========================
GAP_TOL = 2.0  # mm: Endpunkte, die näher als GAP_TOL sind, werden zusammen "gesnappt"
DEBUG_SAVE_SNAPPED_SEGMENTS = True  # speichert zusätzlich *_snapped_segments.dxf


# =========================
# Helpers
# =========================
def _iter_segments_from_polyline(entity):
    """
    Liefert Segmente (p0, p1) aus (LW)POLYLINE/POLYLINE.
    Bulge wird hier ignoriert -> wird als Gerade angenähert.
    Für Querschnitt-Konturen ist das meistens ok.
    """
    pts = [(float(x), float(y)) for x, y, *_ in entity.get_points()]
    if len(pts) < 2:
        return
    closed = bool(getattr(entity, "closed", False))
    for i in range(len(pts) - 1):
        yield pts[i], pts[i + 1]
    if closed:
        yield pts[-1], pts[0]


def _collect_segments(msp):
    segs = []

    # LINE
    for e in msp.query("LINE"):
        p0 = (float(e.dxf.start.x), float(e.dxf.start.y))
        p1 = (float(e.dxf.end.x), float(e.dxf.end.y))
        segs.append((p0, p1))

    # LWPOLYLINE
    for e in msp.query("LWPOLYLINE"):
        for p0, p1 in _iter_segments_from_polyline(e):
            segs.append((p0, p1))

    # POLYLINE (2D/3D)
    for e in msp.query("POLYLINE"):
        try:
            pts = [(float(v.dxf.location.x), float(v.dxf.location.y)) for v in e.vertices()]
            if len(pts) >= 2:
                for i in range(len(pts) - 1):
                    segs.append((pts[i], pts[i + 1]))
                if e.is_closed:
                    segs.append((pts[-1], pts[0]))
        except Exception:
            # falls eine exotische Polyline kommt, einfach skippen
            pass

    return segs


class _KDNode:
    pass


def _build_kdtree(points, depth=0):
    # simple recursive KD-tree (2D)
    if len(points) == 0:
        return None
    axis = depth % 2
    points = points[points[:, axis].argsort()]
    median = len(points) // 2
    node = _KDNode()
    node.axis = axis
    node.point = points[median]
    node.left = _build_kdtree(points[:median], depth + 1)
    node.right = _build_kdtree(points[median + 1 :], depth + 1)
    return node


def _kdtree_radius_search(node, target, r2, out):
    if node is None:
        return
    p = node.point
    dx = p[0] - target[0]
    dy = p[1] - target[1]
    d2 = dx * dx + dy * dy
    if d2 <= r2:
        out.append(p)
    axis = node.axis
    diff = target[axis] - p[axis]
    if diff < 0:
        _kdtree_radius_search(node.left, target, r2, out)
        if diff * diff <= r2:
            _kdtree_radius_search(node.right, target, r2, out)
    else:
        _kdtree_radius_search(node.right, target, r2, out)
        if diff * diff <= r2:
            _kdtree_radius_search(node.left, target, r2, out)


def _snap_endpoints(segments, tol):
    """
    Snapt Endpunkte innerhalb tol zusammen.
    Vorgehen:
      - alle Endpunkte sammeln
      - per Radius-Suche Nachbarn finden
      - Cluster bilden (Union-Find light)
      - Cluster-Mittelpunkt als snapped Punkt
    """
    endpoints = []
    for p0, p1 in segments:
        endpoints.append(p0)
        endpoints.append(p1)

    P = np.array(endpoints, dtype=float)
    if len(P) == 0:
        return segments

    # KD-tree
    tree = _build_kdtree(P.copy(), 0)
    r2 = float(tol * tol)

    # Union-Find
    n = len(P)
    parent = np.arange(n, dtype=int)

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[rb] = ra

    # Nachbarn suchen und unionen
    for i in range(n):
        neigh = []
        _kdtree_radius_search(tree, P[i], r2, neigh)
        # neigh enthält Koordinaten; wir brauchen Indizes -> Map über Hash (gerundet)
        # robuste Map:
    # Map coords->indices (bucketed)
    buckets = {}
    scale = max(1.0, tol)  # Bucketgröße
    for idx, (x, y) in enumerate(P):
        key = (int(math.floor(x / scale)), int(math.floor(y / scale)))
        buckets.setdefault(key, []).append(idx)

    def candidates_for_point(x, y):
        bx, by = int(math.floor(x / scale)), int(math.floor(y / scale))
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for idx in buckets.get((bx + dx, by + dy), []):
                    yield idx

    for i in range(n):
        x, y = P[i]
        for j in candidates_for_point(x, y):
            if j <= i:
                continue
            dx = P[j, 0] - x
            dy = P[j, 1] - y
            if dx * dx + dy * dy <= r2:
                union(i, j)

    # Cluster-Mittelpunkte berechnen
    clusters = {}
    for i in range(n):
        r = find(i)
        clusters.setdefault(r, []).append(i)

    snapped = np.zeros_like(P)
    for root, idxs in clusters.items():
        cx = float(np.mean(P[idxs, 0]))
        cy = float(np.mean(P[idxs, 1]))
        snapped[idxs, 0] = cx
        snapped[idxs, 1] = cy

    # Segmente ersetzen
    snapped_segments = []
    k = 0
    for p0, p1 in segments:
        sp0 = (float(snapped[k, 0]), float(snapped[k, 1]))
        sp1 = (float(snapped[k + 1, 0]), float(snapped[k + 1, 1]))
        k += 2
        # ignoriere Null-Segmente
        if (sp0[0] == sp1[0]) and (sp0[1] == sp1[1]):
            continue
        snapped_segments.append((sp0, sp1))

    return snapped_segments


def _save_debug_segments_dxf(path, segments):
    doc = ezdxf.new(setup=True)
    msp = doc.modelspace()
    for p0, p1 in segments:
        msp.add_line(p0, p1)
    doc.saveas(path)


# =========================
# Main
# =========================
root = tk.Tk()
root.withdraw()

input_path = filedialog.askopenfilename(
    title="DXF-Querschnitt auswählen",
    filetypes=[("DXF Dateien", "*.dxf")],
)

if not input_path:
    raise SystemExit("Keine Datei ausgewählt.")

doc = ezdxf.readfile(input_path)
msp = doc.modelspace()

segments = _collect_segments(msp)
if not segments:
    raise ValueError(
        "Keine passenden Elemente gefunden. Erwartet: LINE / LWPOLYLINE / POLYLINE."
    )

# 1) Snappen / Lücken schließen
segments_snapped = _snap_endpoints(segments, GAP_TOL)

if DEBUG_SAVE_SNAPPED_SEGMENTS:
    base, _ = os.path.splitext(input_path)
    debug_path = base + f"_snapped_segments_tol{GAP_TOL:.2f}.dxf"
    _save_debug_segments_dxf(debug_path, segments_snapped)
    print(f"Debug: Snapped-Segmente gespeichert: {debug_path}")

# 2) Shapely: polygonize
lines = [LineString([p0, p1]) for p0, p1 in segments_snapped]
merged = unary_union(lines)
polys = list(polygonize(merged))

if not polys:
    raise ValueError(
        f"Keine geschlossene Kontur erzeugt. "
        f"Versuch: GAP_TOL erhöhen (aktuell {GAP_TOL} mm) oder prüfe den Debug-DXF (*_snapped_segments*)."
    )

# größte Fläche = Rahmen (Außenkontur)
frame = max(polys, key=lambda p: p.area)

# 3) Export als saubere geschlossene Polyline
out = ezdxf.new(setup=True)
msp_out = out.modelspace()

coords = [(float(x), float(y)) for x, y, *_ in frame.exterior.coords]
msp_out.add_lwpolyline(coords, close=True)

base, _ = os.path.splitext(input_path)
output_path = base + "_rahmen_sauber.dxf"
out.saveas(output_path)

print(f"Fertig! Gespeichert unter:\n{output_path}")