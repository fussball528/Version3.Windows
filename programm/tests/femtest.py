#!/usr/bin/env python3
# fem_bend_2d_ccx.py
#
# 2D FEM (CalculiX/Abaqus .inp) für: Rahmen-Kontur (rigid segments) + Schloss-Abwicklung (plane stress mesh)
# - richtet Schloss über Rahmen-Symmetrieachse aus
# - Ankerpunkt: Schnitt Rahmenkontur mit Symmetrieachse (unterster Schnittpunkt)
# - 1.5 mm Offset (standard: nach außen/unten) entlang Normal-Approx
# - Kontakt: node-to-surface (Schloss-Boundary-Nodes -> Rahmen-Segments)
#
# Usage:
#   python fem_bend_2d_ccx.py --frame rahmen.dxf --lock schloss_offen.dxf --out job.inp --run
#
# Notes:
# - DXF: erwartet je Datei eine geschlossene LWPOLYLINE als Außenkontur
# - Einheit: mm (wichtig: E in MPa => N/mm^2)

from __future__ import annotations
import argparse
import json
import math
import os
import subprocess
import importlib.util
from pathlib import Path
from dataclasses import dataclass

import numpy as np
import ezdxf
import gmsh
import meshio
from shapely.geometry import LineString, Polygon, Point
from shapely.ops import nearest_points
import tkinter as tk
from tkinter import filedialog, messagebox
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.pyplot as plt

# -----------------------------
# Optional: GUI-Logik laden (für identische Hauptbiegungen)
# -----------------------------
_ROC_GUI = None
try:
    _roc_path = Path(__file__).resolve().parents[1] / "Rahmen_offen_geschlossen.py"
    if _roc_path.exists():
        _spec = importlib.util.spec_from_file_location("roc_gui", _roc_path)
        if _spec and _spec.loader:
            _ROC_GUI = importlib.util.module_from_spec(_spec)
            _spec.loader.exec_module(_ROC_GUI)
except Exception:
    _ROC_GUI = None

# -----------------------------
# Bend detection (for target nodes)
# -----------------------------
MAIN_BEND_ANGLE_DEG = 5.0  # Schwellwert Hauptbiegung
MAIN_BEND_MIN_GAP_PTS = 3  # Mindestabstand in Punkten zwischen Hauptbiegungen

# -----------------------------
# DXF reading
# -----------------------------
def _close_if_needed(pts: list[tuple[float, float]]) -> list[tuple[float, float]]:
    if not pts:
        return pts
    if pts[0] != pts[-1]:
        pts = pts + [pts[0]]
    return pts


def _build_loop_from_lines(line_segments: list[tuple[tuple[float, float], tuple[float, float]]], tol: float = 1e-3):
    if not line_segments:
        return None
    # start with the segment whose start has smallest x (stable)
    start_idx = min(range(len(line_segments)), key=lambda i: line_segments[i][0][0])
    a0, a1 = line_segments.pop(start_idx)
    chain = [a0, a1]
    while line_segments:
        last = chain[-1]
        best_i = None
        best_rev = False
        best_d = float("inf")
        for i, (p0, p1) in enumerate(line_segments):
            d0 = math.hypot(p0[0] - last[0], p0[1] - last[1])
            d1 = math.hypot(p1[0] - last[0], p1[1] - last[1])
            if d0 < best_d:
                best_d = d0
                best_i = i
                best_rev = False
            if d1 < best_d:
                best_d = d1
                best_i = i
                best_rev = True
        if best_i is None:
            break
        p0, p1 = line_segments.pop(best_i)
        if best_rev:
            p0, p1 = p1, p0
        # wenn kein Anschluss, beende
        if best_d > tol:
            break
        chain.append(p1)
    if len(chain) < 3:
        return None
    return _close_if_needed(chain)


def _build_chain_from_lines(line_segments: list[tuple[tuple[float, float], tuple[float, float]]], tol: float = 1e-3):
    """Verbinde Linien zu einer offenen Kette (ohne Zwangsschluss)."""
    if not line_segments:
        return None
    # start with the first segment
    p0, p1 = line_segments[0]
    chain = [p0, p1]
    used = [False] * len(line_segments)
    used[0] = True

    def close(a, b):
        return (abs(a[0] - b[0]) <= tol) and (abs(a[1] - b[1]) <= tol)

    # extend forward
    extended = True
    while extended:
        extended = False
        for i, (a, b) in enumerate(line_segments):
            if used[i]:
                continue
            if close(chain[-1], a):
                chain.append(b)
                used[i] = True
                extended = True
                break
            if close(chain[-1], b):
                chain.append(a)
                used[i] = True
                extended = True
                break

    # extend backward
    extended = True
    while extended:
        extended = False
        for i, (a, b) in enumerate(line_segments):
            if used[i]:
                continue
            if close(chain[0], a):
                chain.insert(0, b)
                used[i] = True
                extended = True
                break
            if close(chain[0], b):
                chain.insert(0, a)
                used[i] = True
                extended = True
                break

    if len(chain) < 2:
        return None
    return chain


def _read_polyline_raw(dxf_path: str) -> tuple[list[tuple[float, float]] | None, bool]:
    doc = ezdxf.readfile(dxf_path)
    msp = doc.modelspace()

    candidates: list[tuple[list[tuple[float, float]], bool]] = []

    # 1) LWPOLYLINE
    for e in msp.query("LWPOLYLINE"):
        pts = [(float(p[0]), float(p[1])) for p in e.get_points()]
        if len(pts) >= 2:
            candidates.append((pts, bool(e.closed)))

    # 2) POLYLINE
    for e in msp.query("POLYLINE"):
        pts = [(float(v.dxf.location.x), float(v.dxf.location.y)) for v in e.vertices]
        if len(pts) >= 2:
            candidates.append((pts, bool(getattr(e, "is_closed", False))))

    # 3) SPLINE (approx)
    for e in msp.query("SPLINE"):
        try:
            approx = e.approximate(segments=256)
            pts = [(float(p[0]), float(p[1])) for p in approx]
            if len(pts) >= 2:
                candidates.append((pts, bool(getattr(e, "closed", False))))
        except Exception:
            continue

    # 4) LINE: versuche eine offene Kette
    lines = []
    for e in msp.query("LINE"):
        s = e.dxf.start
        en = e.dxf.end
        lines.append(((float(s[0]), float(s[1])), (float(en[0]), float(en[1]))))
    if lines:
        chain = _build_chain_from_lines(lines, tol=1e-3)
        if chain and len(chain) >= 2:
            closed = (abs(chain[0][0] - chain[-1][0]) <= 1e-3 and abs(chain[0][1] - chain[-1][1]) <= 1e-3)
            candidates.append((chain, closed))

    if not candidates:
        return None, False

    # pick the longest polyline by length
    def poly_len(pts):
        return sum(math.hypot(pts[i+1][0] - pts[i][0], pts[i+1][1] - pts[i][1]) for i in range(len(pts)-1))

    pts, closed = max(candidates, key=lambda t: poly_len(t[0]))
    return pts, closed


def read_lwpolyline_points(dxf_path: str) -> list[tuple[float, float]]:
    pts, closed = _read_polyline_raw(dxf_path)
    if not pts:
        raise ValueError(f"Keine (LW)POLYLINE, POLYLINE, SPLINE oder LINE in {dxf_path} gefunden.")
    return _close_if_needed(pts) if not closed else _close_if_needed(pts)


def read_midline_points(dxf_path: str) -> list[tuple[float, float]]:
    pts, closed = _read_polyline_raw(dxf_path)
    if not pts:
        raise ValueError(f"Keine (LW)POLYLINE, POLYLINE, SPLINE oder LINE in {dxf_path} gefunden.")
    # Mittellinie: offen lassen, falls nicht geschlossen
    return pts if not closed else _close_if_needed(pts)

def poly_from_dxf(dxf_path: str, line_width_mm: float = 0.5) -> Polygon:
    pts, closed = _read_polyline_raw(dxf_path)
    if not pts:
        raise ValueError(f"Keine (LW)POLYLINE, POLYLINE, SPLINE oder LINE in {dxf_path} gefunden.")
    if closed or (len(pts) >= 3 and pts[0] == pts[-1]):
        poly = Polygon(_close_if_needed(pts))
    else:
        # Mittellinie → Blechstreifen erzeugen
        line = LineString(pts)
        poly = line.buffer(line_width_mm / 2.0, cap_style=2, join_style=2)
    if not poly.is_valid:
        poly = poly.buffer(0)
    if not poly.is_valid:
        raise ValueError(f"Polygon aus {dxf_path} ist ungültig.")
    return poly


def _polyline_length(pts: list[tuple[float, float]]) -> float:
    if len(pts) < 2:
        return 0.0
    return sum(math.hypot(pts[i+1][0] - pts[i][0], pts[i+1][1] - pts[i][1]) for i in range(len(pts) - 1))

def _cumulative_lengths(pts: list[tuple[float, float]]) -> list[float]:
    if len(pts) < 2:
        return [0.0 for _ in pts]
    cum = [0.0]
    for i in range(len(pts) - 1):
        cum.append(cum[-1] + math.hypot(pts[i+1][0] - pts[i][0], pts[i+1][1] - pts[i][1]))
    return cum

def _strip_closed_tail(pts: list[tuple[float, float]]) -> list[tuple[float, float]]:
    if len(pts) > 1 and pts[0] == pts[-1]:
        return pts[:-1]
    return pts

def _turn_angle_deg(v1: tuple[float, float], v2: tuple[float, float]) -> float:
    dot = v1[0] * v2[0] + v1[1] * v2[1]
    cross = v1[0] * v2[1] - v1[1] * v2[0]
    if abs(dot) < 1e-12 and abs(cross) < 1e-12:
        return 0.0
    return abs(math.degrees(math.atan2(cross, dot)))

def _detect_main_bends_fallback(points: list[tuple[float, float]],
                                angle_thresh_deg: float = MAIN_BEND_ANGLE_DEG,
                                min_gap_pts: int = MAIN_BEND_MIN_GAP_PTS) -> list[int]:
    if len(points) < 3:
        return []
    cands: list[tuple[int, float]] = []
    for i in range(1, len(points) - 1):
        v1 = (points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1])
        v2 = (points[i + 1][0] - points[i][0], points[i + 1][1] - points[i][1])
        if (v1[0] == 0 and v1[1] == 0) or (v2[0] == 0 and v2[1] == 0):
            continue
        deg = _turn_angle_deg(v1, v2)
        if deg >= angle_thresh_deg:
            cands.append((i, deg))
    if not cands:
        return []
    cands.sort(key=lambda t: t[0])
    grouped: list[list[tuple[int, float]]] = []
    group = [cands[0]]
    for item in cands[1:]:
        if item[0] - group[-1][0] <= min_gap_pts:
            group.append(item)
        else:
            grouped.append(group)
            group = [item]
    grouped.append(group)
    bends = []
    for g in grouped:
        best = max(g, key=lambda t: t[1])
        bends.append(best[0])
    return sorted(set(bends))


def _detect_main_bends(points: list[tuple[float, float]]) -> tuple[list[int], str]:
    """Versucht, die GUI-Logik zu nutzen; fällt sonst auf lokale Logik zurück."""
    if _ROC_GUI is not None and hasattr(_ROC_GUI, "detect_main_bends"):
        try:
            angle = getattr(_ROC_GUI, "MAIN_BEND_ANGLE_DEG", MAIN_BEND_ANGLE_DEG)
            gap = getattr(_ROC_GUI, "MAIN_BEND_MIN_GAP", MAIN_BEND_MIN_GAP_PTS)
            bends = _ROC_GUI.detect_main_bends(points, angle_thresh_deg=angle, min_gap=gap, forced_bends=None)
            if isinstance(bends, list):
                return bends, "gui"
        except Exception:
            pass
    return _detect_main_bends_fallback(points), "fallback"

def _pick_targets_from_bends(
    midline: list[tuple[float, float]],
    window_min: float = 13.0,
    window_max: float = 16.0,
    fallback_s: float = 14.0,
):
    pts = _strip_closed_tail(midline)
    if len(pts) < 2:
        return (pts[0], pts[-1], "fallback") if pts else ((0.0, 0.0), (0.0, 0.0), "fallback")
    total_len_forced = _polyline_length(pts)
    if total_len_forced > 1e-9:
        s_forced = min(max(0.0, float(fallback_s)), total_len_forced * 0.5)
        return (
            _point_at_s(pts, s_forced),
            _point_at_s(pts, max(total_len_forced - s_forced, 0.0)),
            "forced_14mm_from_ends",
        )
    bends, bend_src = _detect_main_bends(pts)
    total_len = _polyline_length(pts)
    if len(bends) >= 2 and total_len > 1e-9:
        cum = _cumulative_lengths(pts)
        tol = 0.5  # kleine Toleranz für Fenstergrenzen
        min_w = window_min - tol
        max_w = window_max + tol
        # Biegungen nahe am Start (13..16 mm)
        start_cands = [idx for idx in bends if min_w <= cum[idx] <= max_w]
        if start_cands:
            idx_start = min(start_cands, key=lambda i: cum[i])  # früheste im Fenster
        else:
            idx_start = bends[0]
        # Biegungen nahe am Ende (13..16 mm von Ende)
        end_cands = [idx for idx in bends if min_w <= (total_len - cum[idx]) <= max_w]
        if end_cands:
            idx_end = max(end_cands, key=lambda i: cum[i])  # späteste im Fenster
        else:
            idx_end = bends[-1]
        if idx_start == idx_end and len(bends) >= 2:
            idx_end = bends[-1] if idx_start != bends[-1] else bends[0]
        print(
            f"ℹ️ Biegepunkte: start_s={cum[idx_start]:.2f}mm, "
            f"end_s={total_len - cum[idx_end]:.2f}mm "
            f"(Fenster {window_min}-{window_max}mm, tol={tol}, src={bend_src})"
        )
        return pts[idx_start], pts[idx_end], "bends_window"
    # Fallback: 14 mm von Anfang/Ende
    total_len = _polyline_length(pts)
    s = fallback_s
    if total_len < 2 * s:
        s = total_len * 0.1
    return _point_at_s(pts, s), _point_at_s(pts, max(total_len - s, 0.0)), "fallback"


def _point_at_s(pts: list[tuple[float, float]], s: float) -> tuple[float, float]:
    if not pts:
        return (0.0, 0.0)
    if s <= 0:
        return pts[0]
    total = _polyline_length(pts)
    if s >= total:
        return pts[-1]
    acc = 0.0
    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        seg = math.hypot(x1 - x0, y1 - y0)
        if acc + seg >= s and seg > 0:
            t = (s - acc) / seg
            return (x0 + t * (x1 - x0), y0 + t * (y1 - y0))
        acc += seg
    return pts[-1]


def _lowest_point_on_axis(pts: list[tuple[float, float]], x_axis: float) -> tuple[float, float]:
    # find intersections with vertical line x=x_axis
    hits: list[tuple[float, float]] = []
    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        if (x0 - x_axis) == 0 and (x1 - x_axis) == 0:
            hits.append((x0, min(y0, y1)))
            continue
        if (x0 - x_axis) * (x1 - x_axis) <= 0 and x0 != x1:
            t = (x_axis - x0) / (x1 - x0)
            if 0.0 <= t <= 1.0:
                y = y0 + t * (y1 - y0)
                hits.append((x_axis, y))
    if hits:
        return min(hits, key=lambda p: p[1])
    # fallback: closest to axis, then lowest y
    return min(pts, key=lambda p: (abs(p[0] - x_axis), p[1]))

# -----------------------------
# Geometry helpers
# -----------------------------
def symmetry_axis_x(frame_poly: Polygon) -> float:
    # robust enough for your "Rahmen symmetrisch": bbox-center x
    minx, miny, maxx, maxy = frame_poly.bounds
    return 0.5 * (minx + maxx)

def symmetry_axis_x_points(pts: list[tuple[float, float]]) -> float:
    """Vertikale Symmetrieachse einer offenen Schloss-Mittellinie."""
    if not pts:
        return 0.0
    xs = [float(p[0]) for p in pts]
    return 0.5 * (min(xs) + max(xs))

def contact_frame_segments(frame_poly: Polygon, fallback_pts: list[tuple[float, float]], clearance_mm: float):
    """Erzeugt eine nach innen versetzte Rahmenkontur für Kontakt (toleriert Kollisionsspiel)."""
    if clearance_mm <= 0:
        return fallback_pts
    try:
        shrunk = frame_poly.buffer(-clearance_mm)
        if shrunk.is_empty:
            return fallback_pts
        if shrunk.geom_type == "MultiPolygon":
            shrunk = max(shrunk.geoms, key=lambda g: g.area)
        shrunk = orient(shrunk, sign=1.0)
        pts = list(shrunk.exterior.coords)
        if len(pts) >= 3:
            return pts
    except Exception:
        pass
    return fallback_pts

def frame_anchor_point(frame_poly: Polygon, x_axis: float) -> tuple[float, float]:
    # intersect boundary with vertical line x=x_axis, choose lowest y intersection
    minx, miny, maxx, maxy = frame_poly.bounds
    vline = LineString([(x_axis, miny - 1e6), (x_axis, maxy + 1e6)])
    inter = frame_poly.boundary.intersection(vline)

    pts = []
    if inter.is_empty:
        # fallback: nearest point from axis line to boundary
        p = nearest_points(frame_poly.boundary, vline)[0]
        return (p.x, p.y)

    if inter.geom_type == "MultiPoint":
        pts = [(p.x, p.y) for p in inter.geoms]
    elif inter.geom_type == "Point":
        pts = [(inter.x, inter.y)]
    elif inter.geom_type in ("MultiLineString", "LineString"):
        # if it overlaps: sample endpoints
        if inter.geom_type == "LineString":
            coords = list(inter.coords)
            pts = [coords[0], coords[-1]]
        else:
            for ls in inter.geoms:
                coords = list(ls.coords)
                pts.extend([coords[0], coords[-1]])
    else:
        # generic fallback
        p = nearest_points(frame_poly.boundary, vline)[0]
        return (p.x, p.y)

    # choose lowest y
    pts.sort(key=lambda t: t[1])
    return pts[0]

def approx_outward_offset(frame_poly: Polygon, p: tuple[float, float], offset_mm: float) -> tuple[float, float]:
    # approximate normal by taking nearest boundary segment direction
    # then choose the normal that points outside (not inside polygon)
    x, y = p
    # find closest point on boundary and local tangent approx:
    boundary = frame_poly.boundary
    proj = boundary.project(Point(x, y))
    eps = max(1e-3, 0.5)  # 0.5mm sampling
    p1 = boundary.interpolate(max(0.0, proj - eps))
    p2 = boundary.interpolate(min(boundary.length, proj + eps))
    tx, ty = (p2.x - p1.x), (p2.y - p1.y)
    norm = math.hypot(tx, ty)
    if norm < 1e-9:
        # fallback: downwards
        return (x, y - offset_mm)
    tx, ty = tx / norm, ty / norm

    # normals:
    nx1, ny1 = -ty, tx
    nx2, ny2 = ty, -tx

    cand1 = (x + nx1 * offset_mm, y + ny1 * offset_mm)
    cand2 = (x + nx2 * offset_mm, y + ny2 * offset_mm)

    # choose the one outside polygon (or "more outside")
    inside1 = frame_poly.contains(Point(*cand1))
    inside2 = frame_poly.contains(Point(*cand2))
    if inside1 and not inside2:
        return cand2
    if inside2 and not inside1:
        return cand1

    # if both inside or both outside: prefer more downward (typical "unten am Rahmen")
    return cand1 if cand1[1] < cand2[1] else cand2

def lock_mid_bottom_point(lock_poly: Polygon, x_axis_hint: float | None = None) -> tuple[float, float]:
    # pick lowest point of lock boundary.
    # If you want "middle bottom": prefer points near x-axis hint if available.
    coords = list(lock_poly.exterior.coords)
    if x_axis_hint is None:
        return min(coords, key=lambda t: t[1])

    # take lowest among those close to axis
    xs = np.array([c[0] for c in coords])
    tol = max(0.5, 0.01 * (xs.max() - xs.min()))  # mm
    near = [c for c in coords if abs(c[0] - x_axis_hint) <= tol]
    if near:
        return min(near, key=lambda t: t[1])
    return min(coords, key=lambda t: t[1])

def translate_polygon(poly: Polygon, dx: float, dy: float) -> Polygon:
    # shapely affinity translate without importing extra
    x, y = poly.exterior.xy
    coords = [(xi + dx, yi + dy) for xi, yi in zip(x, y)]
    return Polygon(coords)

# -----------------------------
# Meshing (gmsh) for lock only
# -----------------------------
@dataclass
class MeshData:
    points: np.ndarray          # (N, 3)
    elements: np.ndarray        # (M, 3|4) node indices (1-based for inp writer later)
    element_type: str           # CPS3 oder S4R
    boundary_node_ids: np.ndarray  # 1-based node ids on lock boundary
    aux_elements: np.ndarray | None = None   # optionale Zusatz-Elemente (z.B. S3)
    aux_element_type: str | None = None

def mesh_lock_polygon(
    lock_poly: Polygon,
    h: float,
    forced_points: list[tuple[float, float]] | None = None,
    element_type: str = "CPS3",
) -> MeshData:
    # Polygon sanity: make valid, ensure single polygon, CCW orientation
    try:
        if not lock_poly.is_valid:
            lock_poly = lock_poly.buffer(0)
    except Exception:
        pass
    if lock_poly.geom_type == "MultiPolygon":
        lock_poly = max(lock_poly.geoms, key=lambda g: g.area)
    try:
        from shapely.geometry.polygon import orient
        lock_poly = orient(lock_poly, sign=1.0)
    except Exception:
        pass

    gmsh.initialize()
    gmsh.model.add("lock")

    coords = list(lock_poly.exterior.coords)
    # create points
    ptags = []
    for (x, y) in coords[:-1]:
        ptags.append(gmsh.model.geo.addPoint(float(x), float(y), 0.0, h))
    # close loop with lines
    ltags = []
    for i in range(len(ptags)):
        a = ptags[i]
        b = ptags[(i + 1) % len(ptags)]
        ltags.append(gmsh.model.geo.addLine(a, b))

    cl = gmsh.model.geo.addCurveLoop(ltags)
    ps = gmsh.model.geo.addPlaneSurface([cl])
    forced_ptags = []
    for p in forced_points or []:
        try:
            forced_ptags.append(gmsh.model.geo.addPoint(float(p[0]), float(p[1]), 0.0, h))
        except Exception:
            pass

    gmsh.model.geo.synchronize()
    if forced_ptags:
        try:
            gmsh.model.mesh.embed(0, forced_ptags, 2, ps)
        except Exception:
            pass

    # mesh
    use_quads = str(element_type).strip().upper() == "S4R"
    gmsh.option.setNumber("Mesh.Algorithm", 6)  # Frontal-Delaunay
    gmsh.option.setNumber("Mesh.Optimize", 1)
    gmsh.option.setNumber("Mesh.OptimizeNetgen", 1)
    if use_quads:
        gmsh.option.setNumber("Mesh.RecombineAll", 1)
        gmsh.option.setNumber("Mesh.RecombinationAlgorithm", 1)
        gmsh.model.mesh.setRecombine(2, ps)
    gmsh.model.mesh.generate(2)

    # get nodes (all)
    node_tags, node_coords, _ = gmsh.model.mesh.getNodes()
    pts_all = np.array(node_coords, dtype=float).reshape(-1, 3)

    # get triangles
    elem_types, elem_tags, elem_node_tags = gmsh.model.mesh.getElements(2)
    elem_nodes = None
    aux_elem_nodes = None
    picked_type = None
    for et, nodes in zip(elem_types, elem_node_tags):
        name, dim, order, nnode, *_ = gmsh.model.mesh.getElementProperties(et)
        if use_quads and dim == 2 and nnode == 4:
            elem_nodes = np.array(nodes, dtype=int).reshape(-1, 4)
            picked_type = "S4R"
        elif use_quads and dim == 2 and nnode == 3:
            aux_elem_nodes = np.array(nodes, dtype=int).reshape(-1, 3)
        if (not use_quads) and dim == 2 and nnode == 3:
            elem_nodes = np.array(nodes, dtype=int).reshape(-1, 3)
            picked_type = "CPS3"
            break
    if elem_nodes is None and use_quads:
        for et, nodes in zip(elem_types, elem_node_tags):
            name, dim, order, nnode, *_ = gmsh.model.mesh.getElementProperties(et)
            if dim == 2 and nnode == 4:
                elem_nodes = np.array(nodes, dtype=int).reshape(-1, 4)
                picked_type = "S4R"
                break
    if elem_nodes is None:
        gmsh.finalize()
        raise RuntimeError("Keine passenden 2D-Elemente im Mesh gefunden.")

    # boundary nodes: nodes on 1D elements
    bnd = set()
    elem_types_1d, _, elem_node_tags_1d = gmsh.model.mesh.getElements(1)
    for et, nodes in zip(elem_types_1d, elem_node_tags_1d):
        name, dim, order, nnode, *_ = gmsh.model.mesh.getElementProperties(et)
        if dim == 1:
            arr = np.array(nodes, dtype=int).reshape(-1, nnode)
            for row in arr:
                for nid in row:
                    bnd.add(int(nid))

    gmsh.finalize()

    # Filter nodes to those actually used by triangles (avoid free nodes -> singular)
    used_set = {int(t) for t in elem_nodes.flatten().tolist()}
    if aux_elem_nodes is not None and aux_elem_nodes.size:
        used_set.update(int(t) for t in aux_elem_nodes.flatten().tolist())
    used = sorted(used_set)
    tag_to_coord = {int(tag): pts_all[i] for i, tag in enumerate(node_tags)}
    pts_new = np.array([tag_to_coord[t] for t in used], dtype=float)

    # Remap node ids to 1..N
    tag_to_new = {int(tag): i + 1 for i, tag in enumerate(used)}
    elem_new = np.vectorize(lambda t: tag_to_new[int(t)])(elem_nodes)
    aux_elem_new = None
    if aux_elem_nodes is not None and aux_elem_nodes.size:
        aux_elem_new = np.vectorize(lambda t: tag_to_new[int(t)])(aux_elem_nodes)
    # Ensure positive orientation (CCW) for 2D elements
    pts2 = pts_new[:, :2]
    for i in range(elem_new.shape[0]):
        row = elem_new[i] - 1
        x1, y1 = pts2[row[0]]
        x2, y2 = pts2[row[1]]
        x3, y3 = pts2[row[2]]
        area2 = (x2 - x1) * (y3 - y1) - (x3 - x1) * (y2 - y1)
        if area2 < 0:
            if elem_new.shape[1] == 3:
                elem_new[i, 1], elem_new[i, 2] = elem_new[i, 2], elem_new[i, 1]
            else:
                elem_new[i, 1], elem_new[i, 3] = elem_new[i, 3], elem_new[i, 1]
    bnd_new = np.array([tag_to_new[int(t)] for t in sorted(bnd) if int(t) in tag_to_new], dtype=int)

    return MeshData(
        points=pts_new,
        elements=elem_new,
        element_type=(picked_type or str(element_type).upper()),
        aux_elements=aux_elem_new,
        aux_element_type=("S3" if use_quads and aux_elem_new is not None and aux_elem_new.size else None),
        boundary_node_ids=bnd_new,
    )

# -----------------------------
# Write CalculiX/Abaqus inp
# -----------------------------
def write_inp(
    out_inp: str,
    mesh: MeshData,
    frame_segments: list[tuple[float, float]],
    anchor_xy: tuple[float, float],
    x_axis: float,
    left_target: tuple[float, float],
    right_target: tuple[float, float],
    axis_left_target: tuple[float, float],
    axis_right_target: tuple[float, float],
    thickness_mm: float = 0.5,
    E_MPa: float = 70000.0,
    nu: float = 0.3,
    # "bending" target: you can tune this
    uy_end: float = 10.0,          # mm upward displacement
    ux_end: float = 5.0,           # mm outward displacement (sym)
    clearance_tol: float = 0.01,
    enable_contact: bool = False,
    fem_element_type: str = "CPS3",
):
    pts2 = mesh.points[:, :2]

    # Node sets:
    def closest_node_id(target):
        tx, ty = target
        d = np.hypot(pts2[:, 0] - tx, pts2[:, 1] - ty)
        return int(np.argmin(d)) + 1

    # Anchor node at anchor_xy (after translation lock, anchor should be close to this)
    anchor_nid = closest_node_id(anchor_xy)

    # Boundary nodes are still used for contact; arm nodes may be embedded
    # interior mesh nodes at the prescribed 14 mm abwicklung positions.
    bnd = mesh.boundary_node_ids
    bxy = pts2[bnd - 1]

    def closest_bnd_node_id(target, exclude: set[int] | None = None, side_sign: int | None = None):
        tx, ty = target
        d = np.hypot(bxy[:, 0] - tx, bxy[:, 1] - ty)
        order = np.argsort(d)
        exclude = exclude or set()
        side_tol = 1e-6
        for idx in order:
            nid = int(bnd[int(idx)])
            if nid not in exclude:
                if side_sign is not None:
                    x_val = float(bxy[int(idx), 0])
                    if side_sign < 0 and x_val > (x_axis + side_tol):
                        continue
                    if side_sign > 0 and x_val < (x_axis - side_tol):
                        continue
                return nid
        return int(bnd[int(np.argmin(d))])

    def closest_arm_node_id(target, exclude: set[int] | None = None):
        tx, ty = target
        d = np.hypot(pts2[:, 0] - tx, pts2[:, 1] - ty)
        order = np.argsort(d)
        exclude = exclude or set()
        for idx in order:
            nid = int(idx) + 1
            if nid not in exclude:
                return nid
        return int(np.argmin(d)) + 1

    left_end = closest_arm_node_id(left_target, exclude={anchor_nid})
    right_end = closest_arm_node_id(right_target, exclude={anchor_nid, left_end})

    # Der Achsanker fixiert die globale Lage der Schloss-FEM. Ohne X-Fixierung
    # kann das Bauteil bei manchen Geometrien trotz symmetrischer X-Ziele als
    # Ganzes seitlich wegdriften bzw. kippen.
    fix2_nid = None
    left_node_xy = (float(pts2[left_end - 1, 0]), float(pts2[left_end - 1, 1]))
    right_node_xy = (float(pts2[right_end - 1, 0]), float(pts2[right_end - 1, 1]))
    # Displacement targets: only X is prescribed to the axis targets (±1.5 mm).
    # Y stays free so CalculiX can find the resulting vertical position.
    disp_scale = 1.0
    left_disp = (
        float(axis_left_target[0] - left_node_xy[0]) * disp_scale,
        None,
    )
    right_disp = (
        float(axis_right_target[0] - right_node_xy[0]) * disp_scale,
        None,
    )

    # Slave nodes for contact: all boundary nodes
    slave_nodes = bnd

    # Frame nodes/elements for node-to-surface contact
    seg_pts = frame_segments or []
    if seg_pts and seg_pts[0] == seg_pts[-1]:
        seg_pts = seg_pts[:-1]
    frame_node_ids = list(range(mesh.points.shape[0] + 1, mesh.points.shape[0] + 1 + len(seg_pts)))

    fem_element_type = str(fem_element_type or getattr(mesh, "element_type", "CPS3")).strip().upper()
    use_shell = fem_element_type == "S4R"

    with open(out_inp, "w", encoding="utf-8") as f:
        f.write("*HEADING\n")
        f.write(f"** 2D bending with contact: lock ({fem_element_type}) vs rigid frame segments\n")
        f.write("** Units: mm, N, MPa (N/mm^2)\n")
        f.write("**\n")
        # *PREPRINT wird von CalculiX teilweise nicht erkannt → weglassen

        # Nodes (mesh)
        f.write("*NODE\n")
        for i, (x, y, z) in enumerate(mesh.points, start=1):
            f.write(f"{i}, {x:.6f}, {y:.6f}, {z:.6f}\n")
        # Nodes (frame)
        for nid, (x, y) in zip(frame_node_ids, seg_pts):
            f.write(f"{nid}, {x:.6f}, {y:.6f}, 0.000000\n")

        # Elements
        f.write(f"*ELEMENT, TYPE={fem_element_type}, ELSET=ELOCK\n")
        for eid, row in enumerate(mesh.elements, start=1):
            f.write(f"{eid}, " + ", ".join(str(int(v)) for v in row) + "\n")
        next_eid = mesh.elements.shape[0] + 1
        if mesh.aux_elements is not None and getattr(mesh.aux_elements, "size", 0):
            f.write(f"*ELEMENT, TYPE={mesh.aux_element_type or 'S3'}, ELSET=ELOCK_AUX\n")
            for row in mesh.aux_elements:
                f.write(f"{next_eid}, " + ", ".join(str(int(v)) for v in row) + "\n")
                next_eid += 1
        # Frame elements (2-node truss) for contact surface
        frame_elem_ids = []
        if len(frame_node_ids) >= 2:
            f.write(f"*ELEMENT, TYPE={'T3D2' if use_shell else 'T2D2'}, ELSET=EFRAME\n")
            feid = next_eid
            for a, b in zip(frame_node_ids, frame_node_ids[1:] + frame_node_ids[:1]):
                f.write(f"{feid}, {a}, {b}\n")
                frame_elem_ids.append(feid)
                feid += 1

        # Material + section
        f.write("*MATERIAL, NAME=STEEL\n")
        f.write("*ELASTIC\n")
        f.write(f"{E_MPa:.3f}, {nu:.6f}\n")
        if use_shell:
            f.write("*SHELL SECTION, ELSET=ELOCK, MATERIAL=STEEL\n")
            f.write(f"{thickness_mm:.6f}\n")
            if mesh.aux_elements is not None and getattr(mesh.aux_elements, "size", 0):
                f.write("*SHELL SECTION, ELSET=ELOCK_AUX, MATERIAL=STEEL\n")
                f.write(f"{thickness_mm:.6f}\n")
        else:
            f.write("*SOLID SECTION, ELSET=ELOCK, MATERIAL=STEEL\n")
            f.write(f"{thickness_mm:.6f}\n")
        if len(frame_node_ids) >= 2:
            # Truss section: cross-sectional area (mm^2)
            f.write("*SOLID SECTION, ELSET=EFRAME, MATERIAL=STEEL\n")
            f.write("1.0\n")

        # Node sets
        f.write(f"*NSET, NSET=ANCHOR\n{anchor_nid}\n")
        f.write(f"*NSET, NSET=LEFT_END\n{left_end}\n")
        f.write(f"*NSET, NSET=RIGHT_END\n{right_end}\n")
        f.write("*NSET, NSET=LOCK_NODES\n")
        all_lock_nodes = list(range(1, mesh.points.shape[0] + 1))
        for i in range(0, len(all_lock_nodes), 16):
            line = ", ".join(str(int(n)) for n in all_lock_nodes[i:i+16])
            f.write(line + "\n")
        if frame_node_ids:
            f.write("*NSET, NSET=FRAME_NODES\n")
            for i in range(0, len(frame_node_ids), 16):
                line = ", ".join(str(int(n)) for n in frame_node_ids[i:i+16])
                f.write(line + "\n")

        # Slave surface as node-based
        f.write("*NSET, NSET=SLAVE_NODES\n")
        # write in chunks
        chunk = 16
        for i in range(0, len(slave_nodes), chunk):
            line = ", ".join(str(int(n)) for n in slave_nodes[i:i+chunk])
            f.write(line + "\n")
        f.write("*SURFACE, NAME=SLAVE, TYPE=NODE\n")
        f.write("SLAVE_NODES,\n")

        # Master surface from frame segments (node pairs)
        if enable_contact and frame_elem_ids:
            f.write("*SURFACE, NAME=MASTER, TYPE=ELEMENT\n")
            for eid in frame_elem_ids:
                f.write(f"{eid}, S1\n")
            f.write("*SURFACE INTERACTION, NAME=INT1\n")
            f.write("*FRICTION\n")
            f.write("0.30\n")
            f.write("*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=HARD\n")
            f.write("*CONTACT PAIR, INTERACTION=INT1, TYPE=NODE TO SURFACE\n")
            f.write("SLAVE, MASTER\n")

        # Step: nonlinear static with prescribed displacements
        f.write("**\n*STEP, NLGEOM=YES, INC=1000\n")
        f.write("*STATIC\n")
        f.write("1e-5, 1.0, 1e-09, 0.01\n")
        f.write("*AMPLITUDE, NAME=RAMP\n")
        f.write("0.0, 0.0, 1.0, 1.0\n")

        # Boundary: anchor fixed + frame nodes fixed
        f.write("*BOUNDARY, AMPLITUDE=RAMP\n")
        if use_shell:
            f.write("LOCK_NODES, 3, 5, 0.0\n")
            f.write("ANCHOR, 1, 1, 0.0\n")
            f.write("ANCHOR, 2, 2, 0.0\n")
            f.write("ANCHOR, 6, 6, 0.0\n")
        else:
            f.write("LOCK_NODES, 3, 3, 0.0\n")
            f.write("ANCHOR, 1, 1, 0.0\n")
            f.write("ANCHOR, 2, 2, 0.0\n")
        if frame_node_ids:
            if use_shell:
                f.write("FRAME_NODES, 1, 6, 0.0\n")
            else:
                f.write("FRAME_NODES, 1, 2, 0.0\n")

        # Symmetric bending via prescribed X end displacements; Y is intentionally free.
        f.write(f"LEFT_END, 1, 1, {left_disp[0]:.6f}\n")
        f.write(f"RIGHT_END, 1, 1, {right_disp[0]:.6f}\n")

        # Output (CalculiX)
        f.write("*NODE FILE\nU\n")
        f.write("*EL FILE\nS, E\n")
        f.write("*NODE PRINT, NSET=ANCHOR\nU, RF\n")
        f.write("*NODE PRINT, NSET=LEFT_END\nU, RF\n")
        f.write("*NODE PRINT, NSET=RIGHT_END\nU, RF\n")

        f.write("*END STEP\n")

    return {
        "left_node_xy": left_node_xy,
        "right_node_xy": right_node_xy,
        "left_disp": left_disp,
        "right_disp": right_disp,
        "disp_scale": disp_scale,
        "y_displacement_constrained": False,
        "anchor_xy": (float(pts2[anchor_nid - 1, 0]), float(pts2[anchor_nid - 1, 1])),
        "anchor_x_constrained": True,
        "fix2_node_xy": None,
    }

# -----------------------------
# Main pipeline
# -----------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frame", required=True, help="Rahmen DXF (closed LWPOLYLINE)")
    ap.add_argument("--lock", required=True, help="Schloss offen DXF (closed LWPOLYLINE)")
    ap.add_argument("--out", default="job.inp", help="Output .inp")
    ap.add_argument("--mesh", type=float, default=0.5, help="Mesh size h in mm")
    ap.add_argument("--offset", type=float, default=1.5, help="Offset am Rahmen in mm")
    ap.add_argument("--y-target-offset", type=float, default=2.0, help="Y-Zielpunkt-Offset über höchstem Rahmenpunkt in mm")
    ap.add_argument("--thickness", type=float, default=100.0, help="Plane-Stress-Tiefe aus der 2D-Ebene in mm")
    ap.add_argument("--e-mpa", type=float, default=210000.0, help="Elastizitaetsmodul in MPa")
    ap.add_argument("--element-type", default="CPS3", choices=["CPS3", "S4R", "cps3", "s4r"], help="FEM-Elementtyp")
    ap.add_argument("--uy", type=float, default=10.0, help="End displacement uy (mm)")
    ap.add_argument("--ux", type=float, default=5.0, help="End displacement ux (mm, sym)")
    ap.add_argument("--contact", action="store_true", help="Kontakt zwischen Schloss und Rahmen aktivieren")
    ap.add_argument("--run", action="store_true", help="Run ccx on the generated inp")
    args = ap.parse_args()

    frame_poly = poly_from_dxf(args.frame)
    lock_poly = poly_from_dxf(args.lock)
    lock_midline = read_midline_points(args.lock)

    frame_x_axis = symmetry_axis_x(frame_poly)

    # anchor on frame at symmetry axis
    p_on_frame = frame_anchor_point(frame_poly, frame_x_axis)
    anchor = approx_outward_offset(frame_poly, p_on_frame, args.offset)

    # choose lock "mid bottom" and translate lock to anchor
    lock_mid = lock_mid_bottom_point(lock_poly, x_axis_hint=frame_x_axis)
    dx = anchor[0] - lock_mid[0]
    dy = anchor[1] - lock_mid[1]
    lock_pos = translate_polygon(lock_poly, dx, dy)
    lock_midline_pos = [(float(x) + dx, float(y) + dy) for x, y in lock_midline]
    x_axis = symmetry_axis_x_points(lock_midline_pos)

    # write inp (frame segments, ohne Kontakt-Offset)
    frame_pts = read_lwpolyline_points(args.frame)
    frame_contact_pts = frame_pts
    # Ziel-X an der Schlossachse (+/-1.5 mm). Y bleibt in write_inp frei und
    # ist deshalb nur Meta-/Debug-Wert.
    max_y_lock = max(p[1] for p in lock_midline_pos) if lock_midline_pos else float("nan")
    axis_left_target = (x_axis - 1.5, max_y_lock + args.y_target_offset)
    axis_right_target = (x_axis + 1.5, max_y_lock + args.y_target_offset)

    # Arm-Zielpunkte: 14 mm ab Start bzw. 14 mm vor Ende der Abwicklung.
    p_start, p_end, src = _pick_targets_from_bends(lock_midline, fallback_s=14.0)
    p_start_mesh = (float(p_start[0]) + dx, float(p_start[1]) + dy)
    p_end_mesh = (float(p_end[0]) + dx, float(p_end[1]) + dy)
    if src == "forced_14mm_from_ends":
        print("ℹ️ Zielknoten bei 14 mm und Abwicklung-14 mm erzwungen.")
    elif src == "bends_window":
        print("ℹ️ Zielknoten aus Hauptbiegungen (Fenster 13–16 mm von Enden) gewählt.")
    else:
        print("ℹ️ Zielknoten aus 14mm-Fallback gewählt.")

    # mesh lock, with embedded points at the prescribed arm positions
    mesh = mesh_lock_polygon(lock_pos, h=args.mesh, forced_points=[p_start_mesh, p_end_mesh], element_type=str(args.element_type).upper())

    info = write_inp(
        out_inp=args.out,
        mesh=mesh,
        frame_segments=frame_contact_pts,
        anchor_xy=anchor,
        x_axis=x_axis,
        left_target=p_start_mesh,
        right_target=p_end_mesh,
        axis_left_target=axis_left_target,
        axis_right_target=axis_right_target,
        thickness_mm=args.thickness,
        E_MPa=args.e_mpa,
        uy_end=args.uy,
        ux_end=args.ux,
        enable_contact=bool(args.contact),
        fem_element_type=str(args.element_type).upper(),
    )

    # write placement info for your pipeline/debug
    meta = {
        "x_axis": x_axis,
        "frame_x_axis": frame_x_axis,
        "frame_point_on_axis": p_on_frame,
        "anchor_point": anchor,
        "lock_mid_bottom_original": lock_mid,
        "lock_translation": [dx, dy],
        "mesh_h": args.mesh,
        "y_target_offset_mm": args.y_target_offset,
        "thickness": args.thickness,
        "E_MPa": args.e_mpa,
        "enable_contact": bool(args.contact),
        "fem_element_type": str(args.element_type).upper(),
        "end_disp": {"ux": args.ux, "uy": args.uy},
        "out_inp": os.path.abspath(args.out),
        "left_node_xy": (info or {}).get("left_node_xy"),
        "right_node_xy": (info or {}).get("right_node_xy"),
        "left_disp": (info or {}).get("left_disp"),
        "right_disp": (info or {}).get("right_disp"),
        "disp_scale": (info or {}).get("disp_scale"),
        "y_displacement_constrained": (info or {}).get("y_displacement_constrained"),
        "axis_left_target": axis_left_target,
        "axis_right_target": axis_right_target,
    }
    with open(os.path.splitext(args.out)[0] + "_meta.json", "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2)

    print("✔ .inp erstellt:", args.out)
    print("✔ meta:", os.path.splitext(args.out)[0] + "_meta.json")

    if args.run:
        out_dir = os.path.dirname(os.path.abspath(args.out)) or "."
        jobname = os.path.splitext(os.path.basename(args.out))[0]
        ccx_exe = os.environ.get("CCX_PATH") or "ccx"
        print("▶ Starte CalculiX:", ccx_exe, jobname)
        subprocess.run([ccx_exe, jobname], check=False, cwd=out_dir)

def run_pipeline(
    frame_path: str,
    lock_path: str,
    out_inp: str,
    mesh_h: float = 0.5,
    offset: float = 1.5,
    y_target_offset_mm: float = 2.0,
    thickness: float = 100.0,
    e_mpa: float = 210000.0,
    uy_end: float = 10.0,
    ux_end: float = 5.0,
    enable_contact: bool = False,
    run_ccx: bool = False,
    fem_element_type: str = "CPS3",
):
    # Mittellinie lesen (offen)
    lock_midline = read_midline_points(lock_path)
    lock_poly = poly_from_dxf(lock_path, line_width_mm=0.5)

    # Die Schliess-FEM darf nicht vom Rahmen abhaengen: die X-Ziele kommen
    # aus der vertikalen Symmetrieachse des offenen Schlosses.
    x_axis = symmetry_axis_x_points(lock_midline)

    # Fixpunkt: tiefster Punkt der Schloss-Mittellinie auf der Schloss-Symmetrieachse
    anchor = _lowest_point_on_axis(lock_midline, x_axis)

    # Arm-Zielpunkte: 14 mm ab Start bzw. 14 mm vor Ende der Abwicklung.
    p_start, p_end, src = _pick_targets_from_bends(lock_midline, fallback_s=14.0)
    if src == "forced_14mm_from_ends":
        print("ℹ️ Zielknoten bei 14 mm und Abwicklung-14 mm erzwungen.")
    elif src == "bends_window":
        print("ℹ️ Zielknoten aus Hauptbiegungen (Fenster 13–16 mm von Enden) gewählt.")
    else:
        print("ℹ️ Zielknoten aus 14mm-Fallback gewählt.")
    # Links/Rechts nach Achse
    if p_start[0] <= p_end[0]:
        left_target, right_target = p_start, p_end
    else:
        left_target, right_target = p_end, p_start
    # Ziel-X an der Schlossachse (+/-1.5 mm). Y bleibt in write_inp frei und
    # ist deshalb nur Meta-/Debug-Wert.
    max_y_ref = max(p[1] for p in lock_midline) if lock_midline else float("nan")
    y_target = max_y_ref + float(y_target_offset_mm)
    axis_left_target = (x_axis - 1.5, y_target)
    axis_right_target = (x_axis + 1.5, y_target)

    mesh = mesh_lock_polygon(lock_poly, h=mesh_h, forced_points=[left_target, right_target], element_type=str(fem_element_type).upper())

    # Rahmen bleibt fuer diese Schliess-FEM komplett draussen. Er wird nur im
    # aufrufenden GUI fuer Ausrichtung, Export und Vergleich benutzt.
    frame_contact_pts = []
    info = write_inp(
        out_inp=out_inp,
        mesh=mesh,
        frame_segments=frame_contact_pts,
        anchor_xy=anchor,
        x_axis=x_axis,
        left_target=left_target,
        right_target=right_target,
        axis_left_target=axis_left_target,
        axis_right_target=axis_right_target,
        thickness_mm=thickness,
        E_MPa=e_mpa,
        uy_end=uy_end,
        ux_end=ux_end,
        enable_contact=bool(enable_contact),
        fem_element_type=str(fem_element_type).upper(),
    )

    meta = {
        "x_axis": x_axis,
        "anchor_point": anchor,
        "left_target": left_target,
        "right_target": right_target,
        "axis_left_target": axis_left_target,
        "axis_right_target": axis_right_target,
        "left_node_xy": (info or {}).get("left_node_xy"),
        "right_node_xy": (info or {}).get("right_node_xy"),
        "fix2_node_xy": (info or {}).get("fix2_node_xy"),
        "left_disp": (info or {}).get("left_disp"),
        "right_disp": (info or {}).get("right_disp"),
        "y_displacement_constrained": (info or {}).get("y_displacement_constrained"),
        "mesh_h": mesh_h,
        "y_target_offset_mm": float(y_target_offset_mm),
        "thickness": thickness,
        "E_MPa": e_mpa,
        "enable_contact": bool(enable_contact),
        "fem_element_type": str(fem_element_type).upper(),
        "end_disp": {"ux": ux_end, "uy": uy_end},
        "out_inp": os.path.abspath(out_inp),
    }
    with open(os.path.splitext(out_inp)[0] + "_meta.json", "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2)

    if run_ccx:
        out_dir = os.path.dirname(os.path.abspath(out_inp)) or "."
        jobname = os.path.splitext(os.path.basename(out_inp))[0]
        ccx_exe = os.environ.get("CCX_PATH") or "ccx"
        subprocess.run([ccx_exe, jobname], check=False, cwd=out_dir)


def _plot_preview(ax, frame_path: str | None, lock_path: str | None):
    ax.clear()
    if frame_path and os.path.exists(frame_path):
        frame_poly = poly_from_dxf(frame_path)
        x, y = frame_poly.exterior.xy
        ax.plot(x, y, "k", label="Rahmen")
    if lock_path and os.path.exists(lock_path):
        lock_poly = poly_from_dxf(lock_path)
        x, y = lock_poly.exterior.xy
        ax.plot(x, y, "--", label="Schloss offen")
    ax.axis("equal")
    ax.grid(True, linestyle=":")
    ax.legend()


def build_gui():
    root = tk.Tk()
    root.title("FEM Biegung 2D (CalculiX) – GUI")

    frame_var = tk.StringVar()
    lock_var = tk.StringVar()
    out_var = tk.StringVar(value="job.inp")
    mesh_var = tk.StringVar(value="0.5")
    offset_var = tk.StringVar(value="1.5")
    thickness_var = tk.StringVar(value="100.0")
    e_mpa_var = tk.StringVar(value="210000.0")
    contact_var = tk.BooleanVar(value=False)
    uy_var = tk.StringVar(value="10.0")
    ux_var = tk.StringVar(value="5.0")
    run_var = tk.BooleanVar(value=False)

    def pick_frame():
        path = filedialog.askopenfilename(title="Rahmen-DXF wählen", filetypes=[("DXF", "*.dxf"), ("Alle Dateien", "*.*")])
        if path:
            frame_var.set(path)
            _plot_preview(ax, frame_var.get(), lock_var.get())
            canvas.draw()

    def pick_lock():
        path = filedialog.askopenfilename(title="Schloss-DXF wählen", filetypes=[("DXF", "*.dxf"), ("Alle Dateien", "*.*")])
        if path:
            lock_var.set(path)
            _plot_preview(ax, frame_var.get(), lock_var.get())
            canvas.draw()

    def pick_out():
        path = filedialog.asksaveasfilename(title="Ausgabe .inp speichern", defaultextension=".inp", filetypes=[("Abaqus/CalculiX", "*.inp")])
        if path:
            out_var.set(path)

    def run_job():
        if not frame_var.get() or not lock_var.get():
            messagebox.showerror("Fehler", "Bitte Rahmen- und Schloss-DXF auswählen.")
            return
        try:
            run_pipeline(
                frame_path=frame_var.get(),
                lock_path=lock_var.get(),
                out_inp=out_var.get(),
                mesh_h=float(mesh_var.get()),
                offset=float(offset_var.get()),
                thickness=float(thickness_var.get()),
                e_mpa=float(e_mpa_var.get()),
                uy_end=float(uy_var.get()),
                ux_end=float(ux_var.get()),
                enable_contact=bool(contact_var.get()),
                run_ccx=run_var.get(),
            )
            messagebox.showinfo("Fertig", f"INP erzeugt: {out_var.get()}")
        except Exception as e:
            messagebox.showerror("Fehler", str(e))

    # Layout
    row = tk.Frame(root)
    row.pack(fill="x", padx=10, pady=5)
    tk.Label(row, text="Rahmen-DXF").pack(side="left")
    tk.Entry(row, textvariable=frame_var, width=60).pack(side="left", padx=5)
    tk.Button(row, text="Auswählen", command=pick_frame).pack(side="left")

    row = tk.Frame(root)
    row.pack(fill="x", padx=10, pady=5)
    tk.Label(row, text="Schloss-DXF").pack(side="left")
    tk.Entry(row, textvariable=lock_var, width=60).pack(side="left", padx=5)
    tk.Button(row, text="Auswählen", command=pick_lock).pack(side="left")

    row = tk.Frame(root)
    row.pack(fill="x", padx=10, pady=5)
    tk.Label(row, text="Output .inp").pack(side="left")
    tk.Entry(row, textvariable=out_var, width=60).pack(side="left", padx=5)
    tk.Button(row, text="Speichern", command=pick_out).pack(side="left")

    opts = tk.Frame(root)
    opts.pack(fill="x", padx=10, pady=5)
    tk.Label(opts, text="Mesh h").pack(side="left")
    tk.Entry(opts, textvariable=mesh_var, width=6).pack(side="left", padx=3)
    tk.Label(opts, text="Offset").pack(side="left")
    tk.Entry(opts, textvariable=offset_var, width=6).pack(side="left", padx=3)
    tk.Label(opts, text="Tiefe").pack(side="left")
    tk.Entry(opts, textvariable=thickness_var, width=6).pack(side="left", padx=3)
    tk.Label(opts, text="E").pack(side="left")
    tk.Entry(opts, textvariable=e_mpa_var, width=8).pack(side="left", padx=3)
    tk.Label(opts, text="uy").pack(side="left")
    tk.Entry(opts, textvariable=uy_var, width=6).pack(side="left", padx=3)
    tk.Label(opts, text="ux").pack(side="left")
    tk.Entry(opts, textvariable=ux_var, width=6).pack(side="left", padx=3)
    tk.Checkbutton(opts, text="Kontakt", variable=contact_var).pack(side="left", padx=5)
    tk.Checkbutton(opts, text="CalculiX starten", variable=run_var).pack(side="left", padx=5)

    btns = tk.Frame(root)
    btns.pack(fill="x", padx=10, pady=10)
    tk.Button(btns, text="INP erzeugen", command=run_job).pack(side="left")

    # Preview
    fig, ax = plt.subplots(figsize=(5, 4))
    _plot_preview(ax, None, None)
    canvas = FigureCanvasTkAgg(fig, master=root)
    canvas.get_tk_widget().pack(fill="both", expand=True, padx=10, pady=10)
    canvas.draw()

    root.mainloop()


if __name__ == "__main__":
    # Wenn CLI-Args vorhanden sind, CLI verwenden; sonst GUI
    if len(os.sys.argv) > 1:
        main()
    else:
        build_gui()
