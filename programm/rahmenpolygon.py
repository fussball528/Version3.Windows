#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
polygonize_querschnitt.py

DXF-Querschnitt (geschlossen) -> symmetrisches Polygon mit Segmentziel,
Mindest-Kantenlänge, Mindest-Winkel, Achsenlänge konstant, max Breite ~ konstant.

Requirements:
  pip install ezdxf shapely numpy matplotlib

Usage:
  python polygonize_querschnitt.py input.dxf output.dxf --segments 10
  python polygonize_querschnitt.py input.dxf output.dxf --auto
"""

import argparse
import heapq
import os
from pathlib import Path
import math
from dataclasses import dataclass
from typing import List, Tuple, Optional, Any

import numpy as np
import ezdxf
from shapely.geometry import Polygon
import matplotlib.pyplot as plt

try:
    import Rahmen_offen_geschlossen as roc
except Exception:
    roc = None

DEFAULT_INPUT_DIR = Path("/Users/jonahhoke/Desktop/praxisprojekt2/neu/Daten_fertig/rahmen")
# Auto GUI mode: show axis/side window for each frame with defaults preselected.
AUTO_GUI_WITH_DEFAULTS = True


# -----------------------------
# Data structures
# -----------------------------

@dataclass
class Axis:
    p0: np.ndarray  # shape (2,)
    p1: np.ndarray  # shape (2,)

    @property
    def dir(self) -> np.ndarray:
        v = self.p1 - self.p0
        n = np.linalg.norm(v)
        if n < 1e-9:
            raise ValueError("Axis has zero length.")
        return v / n

    @property
    def length(self) -> float:
        return float(np.linalg.norm(self.p1 - self.p0))


# -----------------------------
# DXF I/O
# -----------------------------

def load_closed_polyline_from_dxf(path: str) -> np.ndarray:
    """
    Loads the first closed polyline (LWPOLYLINE or POLYLINE) from modelspace.
    Returns Nx2 array of vertices (without duplicate last==first).
    """
    # Prefer the same contour logic as in Guifusiontests (Rahmen_offen_geschlossen)
    if roc is not None and hasattr(roc, "load_frame_main_polyline"):
        try:
            pts = roc.load_frame_main_polyline(Path(path))
            if pts and len(pts) >= 3:
                # remove duplicate last point if present
                if np.linalg.norm(np.array(pts[0]) - np.array(pts[-1])) < 1e-9:
                    pts = pts[:-1]
                return np.array(pts, dtype=float)
        except Exception:
            pass

    doc = ezdxf.readfile(path)
    msp = doc.modelspace()

    candidates = []
    for e in msp:
        if e.dxftype() == "LWPOLYLINE":
            pts = np.array([(p[0], p[1]) for p in e.get_points()], dtype=float)
            closed = bool(e.closed)
            if closed and len(pts) >= 3:
                candidates.append(pts)
        elif e.dxftype() == "POLYLINE":
            if e.is_closed:
                pts = np.array([(v.dxf.location.x, v.dxf.location.y) for v in e.vertices()], dtype=float)
                if len(pts) >= 3:
                    candidates.append(pts)

    if not candidates:
        raise ValueError("No closed (LW)POLYLINE found in DXF.")

    pts = candidates[0]
    # remove duplicate last point if present
    if np.linalg.norm(pts[0] - pts[-1]) < 1e-9:
        pts = pts[:-1]
    return pts


def save_polygon_to_dxf(
    path: str,
    pts: np.ndarray,
    layer: str = "POLYGON",
    lock_segments: Optional[List[np.ndarray]] = None,
    close: bool = True,
) -> None:
    """
    Writes closed polyline to DXF.
    pts: Nx2, assumed closed implicitly (will close)
    """
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()
    msp.add_lwpolyline([(float(x), float(y)) for x, y in pts], close=bool(close), dxfattribs={"layer": layer})
    if lock_segments:
        for seg in lock_segments:
            if seg is None or len(seg) != 2:
                continue
            p0 = seg[0]
            p1 = seg[1]
            msp.add_line(
                (float(p0[0]), float(p0[1])),
                (float(p1[0]), float(p1[1])),
                dxfattribs={"layer": "LOCK_FEATURE"},
            )
    doc.saveas(path)


# -----------------------------
# Symmetry axis hook
# -----------------------------

def get_symmetry_axis(points: np.ndarray, axis_choice: Optional[str] = None) -> Axis:
    """
    Hook for YOUR symmetry-axis logic.
    Default: PCA major axis through centroid, endpoints from min/max projection.
    Replace this with your existing axis script if you want.
    """
    # Prefer the same axis logic as in Rahmen_offen_geschlossen (used by GUI)
    if roc is not None and hasattr(roc, "estimate_vertical_symmetry_axis_x"):
        try:
            pts = np.array(points, dtype=float)
            if axis_choice == "horizontal" and hasattr(roc, "estimate_horizontal_symmetry_axis_y"):
                axis_y = float(roc.estimate_horizontal_symmetry_axis_y([(float(x), float(y)) for x, y in pts]))
                x_min = float(np.min(pts[:, 0]))
                x_max = float(np.max(pts[:, 0]))
                return Axis(p0=np.array([x_min, axis_y]), p1=np.array([x_max, axis_y]))
            axis_x = float(roc.estimate_vertical_symmetry_axis_x([(float(x), float(y)) for x, y in pts]))
            y_min = float(np.min(pts[:, 1]))
            y_max = float(np.max(pts[:, 1]))
            return Axis(p0=np.array([axis_x, y_min]), p1=np.array([axis_x, y_max]))
        except Exception:
            pass

    c = points.mean(axis=0)
    X = points - c
    cov = X.T @ X / max(len(points) - 1, 1)
    eigvals, eigvecs = np.linalg.eigh(cov)
    d = eigvecs[:, np.argmax(eigvals)]
    d = d / np.linalg.norm(d)

    proj = (points - c) @ d
    p0 = c + d * proj.min()
    p1 = c + d * proj.max()
    return Axis(p0=p0, p1=p1)


# -----------------------------
# Geometry helpers
# -----------------------------

def to_axis_frame(points: np.ndarray, axis: Axis) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Transform points into axis-aligned frame:
      x along axis, y perpendicular.
    Returns (pts_xy, origin, R) where:
      pts_xy = Nx2 in axis frame
      origin = axis.p0
      R = 2x2 rotation matrix mapping world->axisframe
    """
    d = axis.dir
    n = np.array([-d[1], d[0]], dtype=float)  # left normal
    R = np.stack([d, n], axis=0)              # rows: d^T, n^T
    origin = axis.p0.copy()
    pts_local = (points - origin) @ R.T
    return pts_local, origin, R


def from_axis_frame(points_local: np.ndarray, origin: np.ndarray, R: np.ndarray) -> np.ndarray:
    """
    Inverse transform axis frame -> world.
    world = origin + local @ R
    """
    return origin + points_local @ R


def poly_from_points(points: np.ndarray) -> Polygon:
    if np.linalg.norm(points[0] - points[-1]) > 1e-9:
        ring = np.vstack([points, points[0]])
    else:
        ring = points
    poly = Polygon(ring)
    if not poly.is_valid:
        poly = poly.buffer(0)  # fix minor self-intersections
    if poly.is_empty or not poly.is_valid:
        raise ValueError("Input polygon invalid after fix.")
    return poly


def outside_deficit_area(original_pts: np.ndarray, candidate_pts: np.ndarray) -> float:
    """
    Area of original polygon that lies outside candidate polygon.
    0.0 means candidate fully contains original.
    """
    orig = poly_from_points(original_pts)
    cand = poly_from_points(candidate_pts)
    try:
        return float(orig.difference(cand).area)
    except Exception:
        return float("inf")


def ordered_ring(points: np.ndarray) -> np.ndarray:
    """
    Ensure a clean ordered ring for shapely polygon exterior.
    """
    poly = poly_from_points(points)
    ext = np.array(poly.exterior.coords, dtype=float)
    # remove duplicate closing point
    if np.linalg.norm(ext[0] - ext[-1]) < 1e-9:
        ext = ext[:-1]
    return ext


def split_ring_into_two_paths_by_x(ring_local: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """
    Given a closed ring in axis frame, build two paths between xmin and xmax along ring order.
    Returns (pathA, pathB) both inclusive endpoints [xmin..xmax].
    """
    x = ring_local[:, 0]
    i_min = int(np.argmin(x))
    i_max = int(np.argmax(x))
    n = len(ring_local)

    def walk(i0, i1, step):
        pts = []
        i = i0
        while True:
            pts.append(ring_local[i])
            if i == i1:
                break
            i = (i + step) % n
        return np.array(pts, dtype=float)

    path1 = walk(i_min, i_max, +1)
    path2 = walk(i_min, i_max, -1)
    return path1, path2


def choose_upper_path(path1: np.ndarray, path2: np.ndarray) -> np.ndarray:
    """
    Choose the path whose average y is higher (upper half).
    """
    y1 = float(np.mean(path1[:, 1]))
    y2 = float(np.mean(path2[:, 1]))
    return path1 if y1 >= y2 else path2


def arclength_resample(polyline: np.ndarray, num_points: int) -> np.ndarray:
    """
    Resample a polyline (M x 2) to num_points along arclength, including endpoints.
    """
    if num_points < 2:
        raise ValueError("num_points must be >= 2")
    seg = np.diff(polyline, axis=0)
    seglen = np.linalg.norm(seg, axis=1)
    s = np.concatenate([[0.0], np.cumsum(seglen)])
    total = s[-1]
    if total < 1e-9:
        raise ValueError("Polyline length is ~0")

    t = np.linspace(0.0, total, num_points)
    out = np.zeros((num_points, 2), dtype=float)

    j = 0
    for i, ti in enumerate(t):
        while j < len(s) - 2 and ti > s[j + 1]:
            j += 1
        # interpolate between j and j+1
        if s[j + 1] - s[j] < 1e-12:
            out[i] = polyline[j]
        else:
            a = (ti - s[j]) / (s[j + 1] - s[j])
            out[i] = (1 - a) * polyline[j] + a * polyline[j + 1]
    return out


def segment_count(pts: np.ndarray, closed: bool = True) -> int:
    if closed:
        return len(pts)
    return max(len(pts) - 1, 0)


def enforce_min_edge_length(pts: np.ndarray, min_len: float, closed: bool = False) -> np.ndarray:
    """
    Remove vertices that create edges shorter than min_len.
    For open polyline (closed=False): keeps endpoints.
    """
    if len(pts) <= 2:
        return pts.copy()

    keep = [0]
    for i in range(1, len(pts) - 1):
        if np.linalg.norm(pts[i] - pts[keep[-1]]) >= min_len:
            keep.append(i)
    keep.append(len(pts) - 1)

    out = pts[keep]
    # if still any short segments due to last checks, do one more pass
    changed = True
    while changed and len(out) > 2:
        changed = False
        new = [out[0]]
        for i in range(1, len(out) - 1):
            if np.linalg.norm(out[i] - new[-1]) < min_len:
                changed = True
                continue
            new.append(out[i])
        new.append(out[-1])
        out = np.array(new, dtype=float)
    return out


def angle_deg(a: np.ndarray, b: np.ndarray, c: np.ndarray) -> float:
    """
    Angle at point b formed by a-b-c (in degrees), [0..180]
    """
    v1 = a - b
    v2 = c - b
    n1 = np.linalg.norm(v1)
    n2 = np.linalg.norm(v2)
    if n1 < 1e-9 or n2 < 1e-9:
        return 0.0
    cosang = np.clip((v1 @ v2) / (n1 * n2), -1.0, 1.0)
    return float(np.degrees(np.arccos(cosang)))


def enforce_min_turn_angle(pts: np.ndarray, min_angle_deg: float) -> np.ndarray:
    """
    Remove vertices with too small bend angle for open polyline, keeps endpoints.
    Bend angle definition:
      0 deg  -> no kink (straight line)
      >0 deg -> kink
    Internally: bend = 180 - interior_angle(a-b-c)
    """
    if len(pts) <= 2:
        return pts.copy()

    pts = pts.copy()
    changed = True
    while changed and len(pts) > 2:
        changed = False
        mask = np.ones(len(pts), dtype=bool)
        mask[0] = True
        mask[-1] = True
        for i in range(1, len(pts) - 1):
            interior = angle_deg(pts[i - 1], pts[i], pts[i + 1])
            bend = 180.0 - interior
            if bend < min_angle_deg:
                mask[i] = False
                changed = True
        pts = pts[mask]
    return pts


def enforce_same_turn_direction(
    pts: np.ndarray, desired_sign: Optional[int] = None, eps: float = 1e-9
) -> np.ndarray:
    """
    Remove interior points so that all turns have the same sign (convex, no counter-bends).
    Keeps endpoints.
    """
    if len(pts) <= 2:
        return pts.copy()

    pts = pts.copy()
    while len(pts) > 2:
        crosses = []
        idxs = []
        for i in range(1, len(pts) - 1):
            v1 = pts[i] - pts[i - 1]
            v2 = pts[i + 1] - pts[i]
            cross = v1[0] * v2[1] - v1[1] * v2[0]
            if abs(cross) <= eps:
                sign = 0
            else:
                sign = 1 if cross > 0 else -1
            crosses.append(sign)
            idxs.append(i)

        if not crosses:
            break

        if desired_sign is None:
            s = sum(c for c in crosses if c != 0)
            desired_sign = 1 if s >= 0 else -1

        remove = [idxs[i] for i, s in enumerate(crosses) if s != 0 and s != desired_sign]
        if not remove:
            break
        mask = np.ones(len(pts), dtype=bool)
        for i in remove:
            mask[i] = False
        pts = pts[mask]

    return pts


def _is_monotonic_increasing(x: np.ndarray, eps: float = 1e-9) -> bool:
    return np.all(np.diff(x) >= -eps)


def _segment_above_ref(p0: np.ndarray, p1: np.ndarray, ref: np.ndarray, eps: float = 1e-6) -> bool:
    x0, y0 = float(p0[0]), float(p0[1])
    x1, y1 = float(p1[0]), float(p1[1])
    if abs(x1 - x0) < 1e-9:
        # vertical segment: require it to be above all ref points at that x
        mask = np.abs(ref[:, 0] - x0) <= eps
        if not np.any(mask):
            return True
        y_max = max(y0, y1)
        return bool(np.all(y_max + eps >= ref[mask, 1]))

    x_min = min(x0, x1) - eps
    x_max = max(x0, x1) + eps
    mask = (ref[:, 0] >= x_min) & (ref[:, 0] <= x_max)
    if not np.any(mask):
        return True
    xs = ref[mask, 0]
    t = (xs - x0) / (x1 - x0)
    ys = y0 + t * (y1 - y0)
    return bool(np.all(ys + eps >= ref[mask, 1]))


def simplify_upper_outside(
    upper_ref: np.ndarray,
    max_points: int,
    min_edge_len: float,
    ref_points: Optional[np.ndarray] = None,
) -> np.ndarray:
    """
    Simplify upper path while ensuring it stays outside (never below) the reference.
    Returns simplified upper with <= max_points.
    """
    if len(upper_ref) <= max_points:
        return enforce_min_edge_length(upper_ref, min_edge_len, closed=False)

    upper = upper_ref.copy()
    # ensure monotonic x
    if not _is_monotonic_increasing(upper[:, 0]):
        order = np.argsort(upper[:, 0])
        upper = upper[order]

    if ref_points is None:
        ref = upper.copy()
    else:
        ref = ref_points.copy()
        if not _is_monotonic_increasing(ref[:, 0]):
            ref = ref[np.argsort(ref[:, 0])]

    n = len(upper)
    prev_idx = np.arange(n, dtype=int) - 1
    next_idx = np.arange(n, dtype=int) + 1
    next_idx[-1] = -1
    active = np.ones(n, dtype=bool)
    versions = np.zeros(n, dtype=int)
    heap: List[Tuple[float, int, int]] = []

    def _queue_candidate(i: int) -> None:
        if i <= 0 or i >= n - 1 or not active[i]:
            return
        left = int(prev_idx[i])
        right = int(next_idx[i])
        if left < 0 or right < 0:
            return
        p0 = upper[left]
        p1 = upper[right]
        if np.linalg.norm(p1 - p0) < min_edge_len:
            return
        if not _segment_above_ref(p0, p1, ref):
            return
        v1 = upper[i] - p0
        v2 = p1 - upper[i]
        err = abs(float(v1[0] * v2[1] - v1[1] * v2[0]))
        versions[i] += 1
        heapq.heappush(heap, (err, i, int(versions[i])))

    for i in range(1, n - 1):
        _queue_candidate(i)

    active_count = n
    while active_count > max_points and heap:
        _err, i, version = heapq.heappop(heap)
        if not active[i] or version != versions[i]:
            continue
        left = int(prev_idx[i])
        right = int(next_idx[i])
        if left < 0 or right < 0:
            continue

        active[i] = False
        active_count -= 1
        next_idx[left] = right
        prev_idx[right] = left

        for neighbor in (left, right):
            if 0 < neighbor < n - 1 and active[neighbor]:
                versions[neighbor] += 1
                _queue_candidate(neighbor)

    upper = upper[active]

    upper = enforce_min_edge_length(upper, min_edge_len, closed=False)
    return upper


def tighten_upper_to_ref(
    upper: np.ndarray,
    ref_points: np.ndarray,
    min_edge_len: float,
    margin: float = 0.2,
    iterations: int = 2,
) -> np.ndarray:
    """
    Pull interior vertices down toward the outer reference envelope to reduce gap area,
    while keeping all segments outside.
    """
    if len(upper) < 3:
        return upper
    out = upper.copy()
    for _ in range(max(1, iterations)):
        changed = False
        for i in range(1, len(out) - 1):
            y_env = float(np.interp(out[i, 0], ref_points[:, 0], ref_points[:, 1]))
            low = y_env + float(margin)
            high = float(out[i, 1])
            if high <= low + 1e-6:
                continue

            best = high
            lo, hi = low, high
            for _bs in range(16):
                mid = 0.5 * (lo + hi)
                cand = out.copy()
                cand[i, 1] = mid
                if np.linalg.norm(cand[i] - cand[i - 1]) < min_edge_len:
                    lo = mid
                    continue
                if np.linalg.norm(cand[i + 1] - cand[i]) < min_edge_len:
                    lo = mid
                    continue
                if not _segment_above_ref(cand[i - 1], cand[i], ref_points):
                    lo = mid
                    continue
                if not _segment_above_ref(cand[i], cand[i + 1], ref_points):
                    lo = mid
                    continue
                best = mid
                hi = mid

            if best < high - 1e-6:
                out[i, 1] = best
                changed = True
        if not changed:
            break
    return out


def rotate_polygon_start(pts: np.ndarray, start_idx: int) -> np.ndarray:
    if start_idx <= 0:
        return pts
    start_idx = start_idx % len(pts)
    return np.vstack([pts[start_idx:], pts[:start_idx]])


def build_upper_envelope_samples(
    ring_local: np.ndarray, num_samples: int = 1600, num_bins: int = 400
) -> np.ndarray:
    """
    Build a symmetric outer-envelope reference from the ring by dense sampling and x-binning.
    Returns monotonic points (x increasing) of max |y| per bin.
    This makes the mirrored polygon stay outside on both sides while remaining symmetric.
    """
    if len(ring_local) < 3:
        raise ValueError("Ring too small for envelope.")
    ring = np.vstack([ring_local, ring_local[0]])
    samp = arclength_resample(ring, max(num_samples, 200))
    x_min = float(np.min(samp[:, 0]))
    x_max = float(np.max(samp[:, 0]))
    if (x_max - x_min) < 1e-9:
        raise ValueError("Envelope x-range too small.")
    bins = np.linspace(x_min, x_max, max(num_bins, 50))
    max_abs_y = np.full(len(bins) - 1, -1e18, dtype=float)
    idx = np.digitize(samp[:, 0], bins) - 1
    idx = np.clip(idx, 0, len(max_abs_y) - 1)
    for i, y in zip(idx, samp[:, 1]):
        ay = abs(float(y))
        if ay > max_abs_y[i]:
            max_abs_y[i] = ay
    # fill empty bins by nearest neighbor
    for i in range(len(max_abs_y)):
        if max_abs_y[i] <= -1e17:
            # look left
            j = i - 1
            while j >= 0 and max_abs_y[j] <= -1e17:
                j -= 1
            k = i + 1
            while k < len(max_abs_y) and max_abs_y[k] <= -1e17:
                k += 1
            if j >= 0 and k < len(max_abs_y):
                max_abs_y[i] = 0.5 * (max_abs_y[j] + max_abs_y[k])
            elif j >= 0:
                max_abs_y[i] = max_abs_y[j]
            elif k < len(max_abs_y):
                max_abs_y[i] = max_abs_y[k]
            else:
                max_abs_y[i] = 0.0
    x_centers = 0.5 * (bins[:-1] + bins[1:])
    return np.column_stack([x_centers, max_abs_y])


def mirror_upper_to_full(upper: np.ndarray, side_flag: Optional[str] = None) -> np.ndarray:
    """
    Build a strictly symmetric full polygon from upper points (left->right).
    All mirrored pairs are kept (no dropped endpoints).
    The returned order starts at the selected lock side so the 60mm edge is first.
    """
    if len(upper) < 2:
        return upper.copy()

    lower = upper.copy()
    lower[:, 1] *= -1.0

    # side_flag "o" -> lock at x=0 (left), otherwise lock at x=L (right)
    if side_flag == "o":
        # first edge: left lock segment (lower-left -> upper-left)
        return np.vstack([lower[0:1], upper, lower[:0:-1]])

    # first edge: right lock segment (upper-right -> lower-right)
    return np.vstack([upper[-1:], lower[-1::-1], upper[:-1]])


def apply_fixed_perpendicular_segment(
    upper: np.ndarray, x_target: float, length_mm: float, at_left: bool
) -> Tuple[np.ndarray, bool, bool]:
    """
    Enforce a straight segment perpendicular to the symmetry axis at x_target.
    This is done by setting the nearest endpoint of the upper path to y=+length/2.
    The mirrored lower path will create the full 60mm segment.
    """
    if upper is None or len(upper) < 2:
        return upper, False, False
    half = 0.5 * float(length_mm)
    idx = 0 if at_left else -1
    upper[idx, 0] = float(x_target)
    upper[idx, 1] = float(half)
    bridge_left = at_left
    bridge_right = not at_left
    return upper, bridge_left, bridge_right


def compute_symmetry_axes(points: np.ndarray) -> Tuple[float, float]:
    pts = np.array(points, dtype=float)
    if roc is not None and hasattr(roc, "estimate_vertical_symmetry_axis_x"):
        try:
            axis_x = float(roc.estimate_vertical_symmetry_axis_x([(float(x), float(y)) for x, y in pts]))
        except Exception:
            axis_x = float(0.5 * (np.min(pts[:, 0]) + np.max(pts[:, 0])))
    else:
        axis_x = float(0.5 * (np.min(pts[:, 0]) + np.max(pts[:, 0])))

    if roc is not None and hasattr(roc, "estimate_horizontal_symmetry_axis_y"):
        try:
            axis_y = float(roc.estimate_horizontal_symmetry_axis_y([(float(x), float(y)) for x, y in pts]))
        except Exception:
            axis_y = float(0.5 * (np.min(pts[:, 1]) + np.max(pts[:, 1])))
    else:
        axis_y = float(0.5 * (np.min(pts[:, 1]) + np.max(pts[:, 1])))

    return axis_x, axis_y


def save_symmetry_preview(points: np.ndarray, axis_x: float, axis_y: float, out_png: Path) -> None:
    try:
        if roc is not None and hasattr(roc, "save_symmetry_preview"):
            roc.save_symmetry_preview([(float(x), float(y)) for x, y in points], axis_x, axis_y, out_png)
            return
    except Exception:
        pass

    plt.figure()
    ring = np.vstack([points, points[0]])
    plt.plot(ring[:, 0], ring[:, 1], color="#1f77b4", linewidth=0.8, label="Rahmen")
    plt.axvline(axis_x, color="black", linestyle="--", linewidth=0.8, label="Achse vertikal")
    plt.axhline(axis_y, color="black", linestyle=":", linewidth=0.8, label="Achse horizontal")
    plt.axis("equal")
    plt.legend()
    plt.title("Symmetrieachsen")
    plt.tight_layout()
    plt.savefig(out_png, dpi=200)
    plt.close()


class AxisSideSelector:
    def __init__(self):
        import tkinter as tk

        self.tk = tk
        self.root = tk.Tk()
        self.root.title("Achse und Seite wählen")
        self.root.geometry("900x700")
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

        self._closed = False
        self._cancelled = False
        self._done_var: Any = None
        self._img = None
        self._use_pil = False

        self.filename_label = tk.Label(self.root, text="", justify="left")
        self.filename_label.pack(padx=10, pady=5, anchor="w")

        self.image_label = tk.Label(self.root)
        self.image_label.pack(padx=10, pady=5)

        info = (
            "Achsen-Bedeutung:\n"
            "  • vertikal: Schloss sitzt unten/oben\n"
            "  • horizontal: Schloss sitzt links/rechts\n\n"
            "Seiten-Bedeutung:\n"
            "  • unten = Schloss unten (oder links)\n"
            "  • oben  = Schloss oben (oder rechts)"
        )
        tk.Label(self.root, text=info, justify="left").pack(padx=10, pady=5, anchor="w")

        axis_frame = tk.LabelFrame(self.root, text="Achse")
        axis_frame.pack(fill="x", padx=10, pady=5)
        self.axis_var = tk.StringVar(value="vertical")
        rb_axis_v = tk.Radiobutton(axis_frame, text="vertikal", value="vertical", variable=self.axis_var)
        rb_axis_h = tk.Radiobutton(axis_frame, text="horizontal", value="horizontal", variable=self.axis_var)
        rb_axis_v.pack(anchor="w", padx=5, pady=2)
        rb_axis_h.pack(anchor="w", padx=5, pady=2)

        side_frame = tk.LabelFrame(self.root, text="Seite")
        side_frame.pack(fill="x", padx=10, pady=5)
        self.side_var = tk.StringVar(value="u")
        rb_side_u = tk.Radiobutton(side_frame, text="unten (bzw. links)", value="u", variable=self.side_var)
        rb_side_o = tk.Radiobutton(side_frame, text="oben (bzw. rechts)", value="o", variable=self.side_var)
        rb_side_u.pack(anchor="w", padx=5, pady=2)
        rb_side_o.pack(anchor="w", padx=5, pady=2)

        self._choice_widgets = [rb_axis_v, rb_axis_h, rb_side_u, rb_side_o]

        btn_frame = tk.Frame(self.root)
        btn_frame.pack(fill="x", padx=10, pady=10)
        self.next_btn = tk.Button(btn_frame, text="Weiter", command=self._on_next)
        self.next_btn.pack(side="right")
        tk.Button(btn_frame, text="Abbrechen", command=self._on_cancel).pack(side="right", padx=5)

    def _on_close(self):
        self._closed = True
        self._cancelled = True
        try:
            if self._done_var is not None:
                self._done_var.set(True)
        except Exception:
            pass
        try:
            self.root.destroy()
        except Exception:
            pass

    def _on_cancel(self):
        self._cancelled = True
        try:
            if self._done_var is not None:
                self._done_var.set(True)
        except Exception:
            pass

    def _on_next(self):
        try:
            if self._done_var is not None:
                self._done_var.set(True)
        except Exception:
            pass

    def _set_image(self, path: Path):
        if not path.exists():
            self.image_label.config(image="", text=f"Vorschau fehlt:\n{path}")
            return

        try:
            if not self._use_pil:
                from PIL import Image, ImageTk  # type: ignore

                self._use_pil = True
                self._pil = (Image, ImageTk)
        except Exception:
            self._use_pil = False

        if self._use_pil:
            Image, ImageTk = self._pil
            img = Image.open(path)
            max_w, max_h = 820, 420
            scale = min(max_w / img.width, max_h / img.height, 1.0)
            if scale < 1.0:
                img = img.resize((int(img.width * scale), int(img.height * scale)), Image.LANCZOS)
            self._img = ImageTk.PhotoImage(img)
            self.image_label.config(image=self._img, text="")
        else:
            try:
                self._img = self.tk.PhotoImage(file=str(path))
                self.image_label.config(image=self._img, text="")
            except Exception:
                self.image_label.config(image="", text=f"Vorschau konnte nicht geladen werden:\n{path}")

    def _set_choice_enabled(self, enabled: bool) -> None:
        state = "normal" if enabled else "disabled"
        for w in self._choice_widgets:
            try:
                w.configure(state=state)
            except Exception:
                pass

    def choose(self, preview_png: Path, default_axis: str, default_side: str) -> Optional[Tuple[str, str]]:
        if self._closed:
            return None

        axis_choice = default_axis if default_axis in ("vertical", "horizontal") else "vertical"
        side_choice = default_side if default_side in ("u", "o") else "u"
        self.axis_var.set(axis_choice)
        self.side_var.set(side_choice)
        self._cancelled = False

        self.filename_label.config(text=f"Vorschau: {preview_png}")
        self._set_image(preview_png)
        self._set_choice_enabled(True)
        self.next_btn.configure(text="Weiter")

        self._done_var = self.tk.BooleanVar(value=False)
        try:
            self.root.deiconify()
            self.root.wait_variable(self._done_var)
        except Exception:
            self._closed = True
            self._cancelled = True
            return None

        if self._cancelled or self._closed:
            return None

        axis_choice = self.axis_var.get() or axis_choice
        side_choice = self.side_var.get() or side_choice
        print(f"→ Gewählte Achse: {axis_choice}, Seite: {side_choice}")
        return axis_choice, side_choice

    def preview_and_wait(self, preview_png: Path) -> bool:
        if self._closed:
            return False
        self.filename_label.config(text=f"Ergebnis-Vorschau: {preview_png}")
        self._set_image(preview_png)
        self._set_choice_enabled(False)
        self.next_btn.configure(text="Nächstes Schloss")
        self._done_var = self.tk.BooleanVar(value=False)
        try:
            self.root.deiconify()
            self.root.wait_variable(self._done_var)
        except Exception:
            self._closed = True
            self._cancelled = True
            return False
        return not self._cancelled and not self._closed

    def close(self):
        self._closed = True
        try:
            self.root.destroy()
        except Exception:
            pass


def resolve_axis_and_side(
    points: np.ndarray,
    out_dir: Path,
    stem: str,
    axis_arg: Optional[str],
    side_arg: Optional[str],
    ask_axis: bool,
    selector: Optional[AxisSideSelector] = None,
) -> Tuple[str, str]:
    axis_choice = axis_arg if axis_arg in ("vertical", "horizontal") else None
    side_flag = side_arg if side_arg in ("u", "o") else None

    if not ask_axis and axis_choice and side_flag:
        return axis_choice, side_flag

    if not ask_axis and (axis_choice is None or side_flag is None):
        return axis_choice or "vertical", side_flag or "u"

    out_dir.mkdir(parents=True, exist_ok=True)
    axis_x, axis_y = compute_symmetry_axes(points)
    if axis_choice is None:
        axis_choice = "vertical" if abs(axis_x) <= abs(axis_y) else "horizontal"
    preview_path = out_dir / f"{stem}_symmetrieachsen.png"
    save_symmetry_preview(points, axis_x, axis_y, preview_path)

    if selector is not None:
        try:
            result = selector.choose(preview_path, axis_choice or "vertical", side_flag or "u")
        except Exception:
            return (axis_choice or "vertical"), (side_flag or "u")
        if result is None:
            return "vertical", "u"
        return result

    # fallback: temporary window
    try:
        sel = AxisSideSelector()
    except Exception:
        print("⚠️ Tkinter nicht verfügbar – nutze Standard-Achse/Seite.")
        return (axis_choice or "vertical"), (side_flag or "u")
    try:
        result = sel.choose(preview_path, axis_choice or "vertical", side_flag or "u")
        if result is None:
            return "vertical", "u"
        return result
    finally:
        sel.close()


def _rotate_points_about_center(points: np.ndarray, angle_deg: float) -> np.ndarray:
    if abs(angle_deg) < 1e-12:
        return np.array(points, dtype=float)
    pts = np.array(points, dtype=float)
    c = np.mean(pts, axis=0)
    a = math.radians(float(angle_deg))
    ca, sa = math.cos(a), math.sin(a)
    R = np.array([[ca, -sa], [sa, ca]], dtype=float)
    return (pts - c) @ R.T + c


def normalize_to_vertical_axis(
    ring: np.ndarray, axis_choice: str, side_flag: str
) -> Tuple[np.ndarray, str, str]:
    """
    Keep processing in a canonical orientation:
      - symmetry axis is vertical
      - side semantics stay consistent (u remains 'bottom/left', o remains 'top/right')
    """
    if axis_choice == "horizontal":
        # horizontal -> vertical by +90° CCW:
        # left (u) maps to bottom (u), right (o) maps to top (o)
        ring = _rotate_points_about_center(ring, 90.0)
        axis_choice = "vertical"
    return ring, axis_choice, side_flag


# -----------------------------
# Main polygonization logic
# -----------------------------

def polygonize(
    ring_world: np.ndarray,
    segments_target: Optional[int],
    auto: bool,
    seg_min: int = 9,
    seg_max: int = 13,
    min_edge_len: float = 10.0,
    min_angle: float = 10.0,
    axis_choice: Optional[str] = None,
    side_flag: Optional[str] = None,
    fixed_seg_len: float = 60.0,
    outside_clearance: float = 2.0,
    outside_clearance_top_half: Optional[float] = None,
    outside_clearance_bottom_half: Optional[float] = None,
    outside_clearance_profile: Optional[List[Tuple[float, float]]] = None,
    hard_outside_clearance: bool = False,
    max_inside_cut_area_mm2: Optional[float] = None,
) -> Tuple[np.ndarray, Axis]:
    """
    Returns (polygon_world_pts, axis_world).
    polygon_world_pts is Nx2 (closed implicitly).
    """
    ring_world = ordered_ring(ring_world)
    axis = get_symmetry_axis(ring_world, axis_choice=axis_choice)

    # axis endpoints determined by projection extremes -> axis length "fixed" by definition
    pts_local, origin, R = to_axis_frame(ring_world, axis)

    # ensure endpoints are exactly xmin/xmax (numerical)
    xmin = float(np.min(pts_local[:, 0]))
    xmax = float(np.max(pts_local[:, 0]))
    L = xmax - xmin
    if L < 1e-6:
        raise ValueError("Axis-aligned length is too small.")

    # shift x so that xmin->0 (keeps axis length)
    pts_local[:, 0] -= xmin
    xmax = L

    max_segments = int(segments_target) if segments_target else int(seg_max)
    max_segments = max(3, min(max_segments, 13))
    max_upper = max(3, int(math.floor(max_segments / 2)))

    # Build a dense outer envelope once; then retry with increasing outward clearance
    # until the candidate contains the original (or best effort).
    env_raw = build_upper_envelope_samples(pts_local, num_samples=2400, num_bins=800)
    x_raw = np.clip(env_raw[:, 0], 0.0, L)
    y_raw = env_raw[:, 1].copy()
    order = np.argsort(x_raw)
    x_raw = x_raw[order]
    y_raw = y_raw[order]
    x_unique, idx = np.unique(x_raw, return_index=True)
    y_unique = y_raw[idx]
    if len(x_unique) < 2:
        raise RuntimeError("Envelope x-range too small.")

    clearance_profile_local: Optional[Tuple[np.ndarray, np.ndarray]] = None
    if outside_clearance_profile:
        raw_pairs: list[tuple[float, float]] = []
        for pair in outside_clearance_profile:
            if pair is None or len(pair) < 2:
                continue
            try:
                frac = float(pair[0])
                clr = float(pair[1])
            except Exception:
                continue
            if not (math.isfinite(frac) and math.isfinite(clr)):
                continue
            raw_pairs.append((max(0.0, min(1.0, frac)), max(0.0, clr)))
        if raw_pairs:
            raw_pairs.sort(key=lambda p: p[0])
            xs: list[float] = []
            cs: list[float] = []
            for f, c in raw_pairs:
                if xs and abs(f - xs[-1]) <= 1e-12:
                    cs[-1] = c
                else:
                    xs.append(f)
                    cs.append(c)
            xk = np.array(xs, dtype=float) * float(L)
            ck = np.array(cs, dtype=float)
            if xk[0] > 1e-12:
                xk = np.insert(xk, 0, 0.0)
                ck = np.insert(ck, 0, float(ck[0]))
            if xk[-1] < float(L) - 1e-12:
                xk = np.append(xk, float(L))
                ck = np.append(ck, float(ck[-1]))
            clearance_profile_local = (xk, ck)

    def _build_for_clearance(clearance_mm: float) -> Tuple[np.ndarray, int]:
        x_grid = np.linspace(0.0, L, 500)
        y_grid = np.interp(x_grid, x_unique, y_unique)
        if clearance_profile_local is not None:
            xk, ck = clearance_profile_local
            y_grid = y_grid + np.interp(x_grid, xk, ck)
        elif outside_clearance_top_half is None and outside_clearance_bottom_half is None:
            y_grid = y_grid + max(0.0, float(clearance_mm))
        else:
            c_top = max(
                0.0,
                float(
                    outside_clearance_top_half
                    if outside_clearance_top_half is not None
                    else clearance_mm
                ),
            )
            c_bot = max(
                0.0,
                float(
                    outside_clearance_bottom_half
                    if outside_clearance_bottom_half is not None
                    else clearance_mm
                ),
            )
            x_mid = 0.5 * L
            clr = np.where(x_grid >= x_mid, c_top, c_bot)
            y_grid = y_grid + clr
        ref_env = np.column_stack([x_grid, y_grid])

        # simplify upper boundary so it stays outside and close
        upper_simple = simplify_upper_outside(ref_env, max_upper, min_edge_len, ref_points=ref_env)
        if len(upper_simple) < 3:
            raise RuntimeError("Upper path collapsed; try relaxing min_edge_len.")

        # enforce fixed perpendicular lock segment exactly at frame edge (x=0 or x=L)
        if side_flag in ("u", "o"):
            x_target = 0.0 if side_flag == "o" else L
            at_left = side_flag == "o"
            if at_left:
                upper_simple[0, 0] = x_target
                upper_simple[0, 1] = 0.5 * fixed_seg_len
            else:
                upper_simple[-1, 0] = x_target
                upper_simple[-1, 1] = 0.5 * fixed_seg_len
            upper_simple, _, _ = apply_fixed_perpendicular_segment(
                upper_simple, x_target, fixed_seg_len, at_left
            )

        upper_simple = enforce_min_edge_length(upper_simple, min_edge_len, closed=False)
        if len(upper_simple) < 3:
            raise RuntimeError("Upper path too short after min-edge enforcement.")

        upper_simple = tighten_upper_to_ref(
            upper_simple,
            ref_points=ref_env,
            min_edge_len=min_edge_len,
            margin=max(0.2, 0.25 * max(0.0, float(clearance_mm))),
            iterations=2,
        )
        upper_simple = enforce_same_turn_direction(upper_simple, desired_sign=-1)
        upper_simple = enforce_min_turn_angle(upper_simple, min_angle)
        upper_simple = enforce_min_edge_length(upper_simple, min_edge_len, closed=False)
        if len(upper_simple) < 3:
            raise RuntimeError("Upper path too short after bend-direction enforcement.")

        full_local = mirror_upper_to_full(upper_simple, side_flag=side_flag)
        segs = segment_count(full_local, closed=True)

        while segs > max_segments and len(upper_simple) > 3:
            prev_len = len(upper_simple)
            upper_simple = simplify_upper_outside(
                upper_simple,
                max_points=max(3, len(upper_simple) - 1),
                min_edge_len=min_edge_len,
                ref_points=ref_env,
            )
            upper_simple = enforce_same_turn_direction(upper_simple, desired_sign=-1)
            upper_simple = enforce_min_turn_angle(upper_simple, min_angle)
            upper_simple = enforce_min_edge_length(upper_simple, min_edge_len, closed=False)
            if len(upper_simple) >= prev_len:
                break
            full_local = mirror_upper_to_full(upper_simple, side_flag=side_flag)
            segs = segment_count(full_local, closed=True)

        return full_local, segs

    base_clearance = max(0.0, float(outside_clearance))
    if hard_outside_clearance:
        trial_clearances = [base_clearance]
    else:
        trial_clearances = [base_clearance + 0.8 * i for i in range(8)]
    best_full: Optional[np.ndarray] = None
    best_segs = 0
    best_deficit = float("inf")
    best_clearance = base_clearance

    for c_try in trial_clearances:
        try:
            cand_full, cand_segs = _build_for_clearance(c_try)
        except Exception:
            continue
        deficit = outside_deficit_area(pts_local, cand_full)
        if deficit < best_deficit:
            best_full = cand_full
            best_segs = cand_segs
            best_deficit = deficit
            best_clearance = c_try
        if deficit <= 1e-3:
            break

    if best_full is None:
        raise RuntimeError("Polygon konnte nicht stabil außerhalb erzeugt werden.")

    full_local = best_full
    segs = best_segs
    if best_deficit > 1e-3:
        print(f"⚠️ Rest-Innenschnitt: {best_deficit:.2f} mm² (Clearance {best_clearance:.1f} mm).")
    if max_inside_cut_area_mm2 is not None and best_deficit > float(max_inside_cut_area_mm2):
        raise RuntimeError(
            f"Rest-Innenschnitt {best_deficit:.2f} mm² > Grenzwert {float(max_inside_cut_area_mm2):.2f} mm²."
        )
    if segs > max_segments:
        print(f"⚠️ Segmentzahl {segs} über Ziel {max_segments}.")

    # transform back to world (undo xmin shift via origin/R already, axis definition stays)
    best_world = from_axis_frame(full_local, origin, R)
    return best_world, axis


def _build_signed_envelope_samples(
    ring_local: np.ndarray,
    sign: float,
    num_samples: int = 1600,
    num_bins: int = 400,
) -> np.ndarray:
    if len(ring_local) < 3:
        raise ValueError("Ring too small for envelope.")
    ring = np.vstack([ring_local, ring_local[0]])
    samp = arclength_resample(ring, max(num_samples, 200))
    x_min = float(np.min(samp[:, 0]))
    x_max = float(np.max(samp[:, 0]))
    if (x_max - x_min) < 1e-9:
        raise ValueError("Envelope x-range too small.")
    bins = np.linspace(x_min, x_max, max(num_bins, 50))
    max_y = np.full(len(bins) - 1, -1e18, dtype=float)
    idx = np.digitize(samp[:, 0], bins) - 1
    idx = np.clip(idx, 0, len(max_y) - 1)
    for i, y in zip(idx, samp[:, 1]):
        sy = float(sign) * float(y)
        if sy > max_y[i]:
            max_y[i] = sy
    for i in range(len(max_y)):
        if max_y[i] <= -1e17:
            j = i - 1
            while j >= 0 and max_y[j] <= -1e17:
                j -= 1
            k = i + 1
            while k < len(max_y) and max_y[k] <= -1e17:
                k += 1
            if j >= 0 and k < len(max_y):
                max_y[i] = 0.5 * (max_y[j] + max_y[k])
            elif j >= 0:
                max_y[i] = max_y[j]
            elif k < len(max_y):
                max_y[i] = max_y[k]
            else:
                max_y[i] = 0.0
    x_centers = 0.5 * (bins[:-1] + bins[1:])
    return np.column_stack([x_centers, np.maximum(max_y, 0.0)])


def polygonize_unsymmetric(
    ring_world: np.ndarray,
    segments_target: Optional[int],
    auto: bool,
    seg_min: int = 9,
    seg_max: int = 13,
    min_edge_len: float = 10.0,
    min_angle: float = 10.0,
    axis_choice: Optional[str] = None,
    side_flag: Optional[str] = None,
    fixed_seg_len: float = 60.0,
    outside_clearance: float = 2.0,
    outside_clearance_profile: Optional[List[Tuple[float, float]]] = None,
    hard_outside_clearance: bool = False,
    max_inside_cut_area_mm2: Optional[float] = None,
) -> Tuple[np.ndarray, Axis]:
    """
    Unsymmetric polygonizer using the same simplification rules as polygonize(),
    but applying them independently to both sides of the reference axis.
    """
    ring_world = ordered_ring(ring_world)
    axis = get_symmetry_axis(ring_world, axis_choice=axis_choice)
    pts_local, origin, R = to_axis_frame(ring_world, axis)

    xmin = float(np.min(pts_local[:, 0]))
    xmax = float(np.max(pts_local[:, 0]))
    L = xmax - xmin
    if L < 1e-6:
        raise ValueError("Axis-aligned length is too small.")
    pts_local[:, 0] -= xmin

    max_segments = int(segments_target) if segments_target else int(seg_max)
    max_segments = max(6, min(max_segments, 13))
    max_side = max(3, int(math.ceil(max_segments / 2.0)) + 1)

    clearance_profile_local: Optional[Tuple[np.ndarray, np.ndarray]] = None
    if outside_clearance_profile:
        raw_pairs: List[Tuple[float, float]] = []
        for pair in outside_clearance_profile:
            if pair is None or len(pair) < 2:
                continue
            try:
                frac = float(pair[0])
                clr = float(pair[1])
            except Exception:
                continue
            if math.isfinite(frac) and math.isfinite(clr):
                raw_pairs.append((max(0.0, min(1.0, frac)), max(0.0, clr)))
        if raw_pairs:
            raw_pairs.sort(key=lambda p: p[0])
            xs: List[float] = []
            cs: List[float] = []
            for f, c in raw_pairs:
                if xs and abs(f - xs[-1]) <= 1e-12:
                    cs[-1] = c
                else:
                    xs.append(f)
                    cs.append(c)
            xk = np.array(xs, dtype=float) * float(L)
            ck = np.array(cs, dtype=float)
            if xk[0] > 1e-12:
                xk = np.insert(xk, 0, 0.0)
                ck = np.insert(ck, 0, float(ck[0]))
            if xk[-1] < float(L) - 1e-12:
                xk = np.append(xk, float(L))
                ck = np.append(ck, float(ck[-1]))
            clearance_profile_local = (xk, ck)

    env_top_raw = _build_signed_envelope_samples(pts_local, +1.0, num_samples=2400, num_bins=800)
    env_bot_raw = _build_signed_envelope_samples(pts_local, -1.0, num_samples=2400, num_bins=800)

    def _prepare_env(env_raw: np.ndarray, clearance_mm: float) -> np.ndarray:
        x_raw = np.clip(env_raw[:, 0], 0.0, L)
        y_raw = env_raw[:, 1].copy()
        order = np.argsort(x_raw)
        x_raw = x_raw[order]
        y_raw = y_raw[order]
        x_unique, idx = np.unique(x_raw, return_index=True)
        y_unique = y_raw[idx]
        if len(x_unique) < 2:
            raise RuntimeError("Envelope x-range too small.")
        x_grid = np.linspace(0.0, L, 500)
        y_grid = np.interp(x_grid, x_unique, y_unique)
        if clearance_profile_local is not None:
            xk, ck = clearance_profile_local
            y_grid = y_grid + np.interp(x_grid, xk, ck)
        else:
            y_grid = y_grid + max(0.0, float(clearance_mm))
        return np.column_stack([x_grid, y_grid])

    def _simplify_side(ref_env: np.ndarray) -> np.ndarray:
        side = simplify_upper_outside(ref_env, max_side, min_edge_len, ref_points=ref_env)
        if len(side) < 3:
            raise RuntimeError("Side path collapsed; try relaxing min_edge_len.")

        if side_flag in ("u", "o"):
            x_target = 0.0 if side_flag == "o" else L
            at_left = side_flag == "o"
            idx = 0 if at_left else -1
            side[idx, 0] = x_target
            side[idx, 1] = 0.5 * float(fixed_seg_len)
            side, _, _ = apply_fixed_perpendicular_segment(side, x_target, fixed_seg_len, at_left)

        side = enforce_min_edge_length(side, min_edge_len, closed=False)
        side = tighten_upper_to_ref(
            side,
            ref_points=ref_env,
            min_edge_len=min_edge_len,
            margin=max(0.2, 0.25 * max(0.0, float(outside_clearance))),
            iterations=2,
        )
        side = enforce_same_turn_direction(side, desired_sign=-1)
        side = enforce_min_turn_angle(side, min_angle)
        side = enforce_min_edge_length(side, min_edge_len, closed=False)
        if len(side) < 3:
            raise RuntimeError("Side path too short after enforcement.")
        return side

    def _compose(top: np.ndarray, bot_abs: np.ndarray) -> np.ndarray:
        bot = bot_abs.copy()
        bot[:, 1] *= -1.0
        if side_flag == "o":
            return np.vstack([bot[0:1], top, bot[:0:-1]])
        return np.vstack([top[-1:], bot[-1:], bot[-2::-1], top[:-1]])

    def _build_for_clearance(clearance_mm: float) -> Tuple[np.ndarray, int]:
        top = _simplify_side(_prepare_env(env_top_raw, clearance_mm))
        bot = _simplify_side(_prepare_env(env_bot_raw, clearance_mm))
        full = _compose(top, bot)

        while len(full) > max_segments and (len(top) > 3 or len(bot) > 3):
            top_len_before = len(top)
            bot_len_before = len(bot)
            if len(top) >= len(bot) and len(top) > 3:
                top = simplify_upper_outside(top, max(3, len(top) - 1), min_edge_len, ref_points=top)
                top = enforce_same_turn_direction(top, desired_sign=-1)
                top = enforce_min_turn_angle(top, min_angle)
                top = enforce_min_edge_length(top, min_edge_len, closed=False)
            elif len(bot) > 3:
                bot = simplify_upper_outside(bot, max(3, len(bot) - 1), min_edge_len, ref_points=bot)
                bot = enforce_same_turn_direction(bot, desired_sign=-1)
                bot = enforce_min_turn_angle(bot, min_angle)
                bot = enforce_min_edge_length(bot, min_edge_len, closed=False)
            full = _compose(top, bot)
            if len(top) >= top_len_before and len(bot) >= bot_len_before:
                break
        return full, segment_count(full, closed=True)

    base_clearance = max(0.0, float(outside_clearance))
    trial_clearances = [base_clearance] if hard_outside_clearance else [base_clearance + 0.8 * i for i in range(8)]
    best_full: Optional[np.ndarray] = None
    best_segs = 0
    best_deficit = float("inf")
    best_clearance = base_clearance
    for c_try in trial_clearances:
        try:
            cand_full, cand_segs = _build_for_clearance(c_try)
        except Exception:
            continue
        deficit = outside_deficit_area(pts_local, cand_full)
        if deficit < best_deficit:
            best_full = cand_full
            best_segs = cand_segs
            best_deficit = deficit
            best_clearance = c_try
        if deficit <= 1e-3:
            break

    if best_full is None:
        raise RuntimeError("Unsymmetrisches Polygon konnte nicht stabil außerhalb erzeugt werden.")
    if best_deficit > 1e-3:
        print(f"⚠️ Unsym. Rest-Innenschnitt: {best_deficit:.2f} mm² (Clearance {best_clearance:.1f} mm).")
    if max_inside_cut_area_mm2 is not None and best_deficit > float(max_inside_cut_area_mm2):
        raise RuntimeError(
            f"Unsym. Rest-Innenschnitt {best_deficit:.2f} mm² > Grenzwert {float(max_inside_cut_area_mm2):.2f} mm²."
        )
    if best_segs > max_segments:
        print(f"⚠️ Unsym. Segmentzahl {best_segs} über Ziel {max_segments}.")

    return from_axis_frame(best_full, origin, R), axis


def polygonize_unsymmetric_with_fallback(
    ring_world: np.ndarray,
    segments_target: Optional[int],
    auto: bool,
    seg_min: int = 9,
    seg_max: int = 13,
    min_edge_len: float = 10.0,
    min_angle: float = 10.0,
    axis_choice: Optional[str] = None,
    side_flag: Optional[str] = None,
    fixed_seg_len: float = 60.0,
    outside_clearance: float = 2.0,
    outside_clearance_profile: Optional[List[Tuple[float, float]]] = None,
    hard_outside_clearance: bool = False,
    max_inside_cut_area_mm2: Optional[float] = None,
) -> Tuple[np.ndarray, Axis]:
    start_seg = int(segments_target) if segments_target is not None else int(seg_max)
    start_seg = max(6, min(start_seg, 13))
    last_err: Optional[Exception] = None
    for seg_try in range(start_seg, 14):
        try:
            poly, axis = polygonize_unsymmetric(
                ring_world=ring_world,
                segments_target=seg_try,
                auto=auto,
                seg_min=seg_min,
                seg_max=13,
                min_edge_len=min_edge_len,
                min_angle=min_angle,
                axis_choice=axis_choice,
                side_flag=side_flag,
                fixed_seg_len=fixed_seg_len,
                outside_clearance=outside_clearance,
                outside_clearance_profile=outside_clearance_profile,
                hard_outside_clearance=hard_outside_clearance,
                max_inside_cut_area_mm2=max_inside_cut_area_mm2,
            )
            if seg_try != start_seg:
                print(f"↪ Unsym. Fallback aktiv: Segmentzahl von {start_seg} auf {seg_try} erhöht.")
            return poly, axis
        except Exception as e:
            last_err = e
            continue
    if last_err is not None:
        raise last_err
    raise RuntimeError("Unsymmetrisches Polygon konnte nicht erzeugt werden.")


def polygonize_with_fallback(
    ring_world: np.ndarray,
    segments_target: Optional[int],
    auto: bool,
    seg_min: int = 9,
    seg_max: int = 13,
    min_edge_len: float = 10.0,
    min_angle: float = 10.0,
    axis_choice: Optional[str] = None,
    side_flag: Optional[str] = None,
    fixed_seg_len: float = 60.0,
    outside_clearance: float = 2.0,
    outside_clearance_top_half: Optional[float] = None,
    outside_clearance_bottom_half: Optional[float] = None,
    outside_clearance_profile: Optional[List[Tuple[float, float]]] = None,
    hard_outside_clearance: bool = False,
    max_inside_cut_area_mm2: Optional[float] = None,
) -> Tuple[np.ndarray, Axis]:
    """
    Try requested segment count first; if it fails, increase stepwise up to 13.
    """
    start_seg = int(segments_target) if segments_target is not None else int(seg_max)
    start_seg = max(3, min(start_seg, 13))
    last_err: Optional[Exception] = None

    for seg_try in range(start_seg, 14):
        try:
            poly, axis = polygonize(
                ring_world=ring_world,
                segments_target=seg_try,
                auto=auto,
                seg_min=seg_min,
                seg_max=13,
                min_edge_len=min_edge_len,
                min_angle=min_angle,
                axis_choice=axis_choice,
                side_flag=side_flag,
                fixed_seg_len=fixed_seg_len,
                outside_clearance=outside_clearance,
                outside_clearance_top_half=outside_clearance_top_half,
                outside_clearance_bottom_half=outside_clearance_bottom_half,
                outside_clearance_profile=outside_clearance_profile,
                hard_outside_clearance=hard_outside_clearance,
                max_inside_cut_area_mm2=max_inside_cut_area_mm2,
            )
            if seg_try != start_seg:
                print(f"↪ Fallback aktiv: Segmentzahl von {start_seg} auf {seg_try} erhöht.")
            return poly, axis
        except Exception as e:
            last_err = e
            continue

    if last_err is not None:
        raise last_err
    raise RuntimeError("Polygon konnte nicht erzeugt werden.")


def plot_debug(original: np.ndarray, polygon: np.ndarray, axis: Axis, out_png: Optional[str] = None):
    plt.figure()
    # original
    o = np.vstack([original, original[0]])
    p = np.vstack([polygon, polygon[0]])
    plt.plot(o[:, 0], o[:, 1])
    plt.plot(p[:, 0], p[:, 1])
    # axis
    ax = np.vstack([axis.p0, axis.p1])
    plt.plot(ax[:, 0], ax[:, 1])
    plt.axis("equal")
    plt.title("Original vs Polygon + Symmetry Axis")
    if out_png:
        plt.savefig(out_png, dpi=200)
    else:
        plt.show()
    plt.close()


def _rotate_point_2d(p: np.ndarray, pivot: np.ndarray, angle_deg: float) -> np.ndarray:
    a = math.radians(float(angle_deg))
    c = math.cos(a)
    s = math.sin(a)
    v = p - pivot
    return np.array([pivot[0] + c * v[0] - s * v[1], pivot[1] + s * v[0] + c * v[1]], dtype=float)


def collapse_small_open_bends(points: np.ndarray, min_bend_deg: float = 5.0) -> np.ndarray:
    """
    Open polyline cleanup:
    if bend-angle magnitude is smaller than threshold, remove the vertex
    (equivalent to setting bend to 0° and merging the adjacent segments).
    Endpoints are kept.
    """
    pts = np.array(points, dtype=float)
    if len(pts) <= 2:
        return pts
    thr = max(0.0, float(min_bend_deg))
    changed = True
    while changed and len(pts) > 2:
        changed = False
        for i in range(1, len(pts) - 1):
            a, b, c = pts[i - 1], pts[i], pts[i + 1]
            if np.linalg.norm(b - a) < 1e-9 or np.linalg.norm(c - b) < 1e-9:
                pts = np.delete(pts, i, axis=0)
                changed = True
                break
            ang = angle_deg(a, b, c)  # interior angle [0..180]
            bend = abs(180.0 - ang)    # 0 = straight
            if bend < thr:
                pts = np.delete(pts, i, axis=0)
                changed = True
                break
    return pts


def _lock_feature_local_geometry(
    polygon_world: np.ndarray,
    axis: Axis,
    side_flag: Optional[str],
    total_len_mm: float,
    center_gap_mm: float,
    inner_wing_mm: float,
):
    if side_flag not in ("u", "o"):
        return None

    pts_local, origin, R = to_axis_frame(polygon_world, axis)
    x_left = float(np.min(pts_local[:, 0]))
    x_right = float(np.max(pts_local[:, 0]))
    x_lock = x_left if side_flag == "o" else x_right
    away_sign = -1.0 if side_flag == "o" else 1.0
    half_total = 0.5 * float(total_len_mm)
    half_gap = 0.5 * float(center_gap_mm)
    x_free = x_lock + away_sign * float(inner_wing_mm)

    # Allow the two 28.5mm lock support legs to be extended if needed.
    # We estimate frame extent at x_lock and grow half_total accordingly.
    try:
        ys: List[float] = []
        ring = np.array(pts_local, dtype=float)
        n = len(ring)
        eps = 1e-9
        tol = 0.5  # mm window for nearly-vertical boundary at x_lock
        for i in range(n):
            p0 = ring[i]
            p1 = ring[(i + 1) % n]
            x0, y0 = float(p0[0]), float(p0[1])
            x1, y1 = float(p1[0]), float(p1[1])
            dx = x1 - x0
            if abs(dx) < eps:
                if abs(x_lock - x0) <= tol:
                    ys.extend([y0, y1])
                continue
            t = (x_lock - x0) / dx
            if 0.0 <= t <= 1.0:
                ys.append(y0 + t * (y1 - y0))
        if ys:
            half_total = max(half_total, float(np.max(np.abs(np.array(ys, dtype=float)))))
    except Exception:
        pass

    top_outer = np.array([x_lock, half_total], dtype=float)
    top_inner = np.array([x_lock, half_gap], dtype=float)
    top_free = np.array([x_free, half_gap], dtype=float)
    bot_outer = np.array([x_lock, -half_total], dtype=float)
    bot_inner = np.array([x_lock, -half_gap], dtype=float)
    bot_free = np.array([x_free, -half_gap], dtype=float)
    pivot = np.array([x_free, 0.0], dtype=float)  # midpoint on opposite 3mm line

    return {
        "pts_local": pts_local,
        "origin": origin,
        "R": R,
        "x_left": x_left,
        "x_right": x_right,
        "x_lock": x_lock,
        "away_sign": away_sign,
        "pivot": pivot,
        "top_chain": np.array([top_free, top_inner, top_outer], dtype=float),
        "bot_chain": np.array([bot_free, bot_inner, bot_outer], dtype=float),
    }


def _chain_to_segments(chain: np.ndarray) -> List[np.ndarray]:
    if chain is None or len(chain) < 2:
        return []
    return [np.array([chain[i], chain[i + 1]], dtype=float) for i in range(len(chain) - 1)]


def _append_unique_point(arr: List[np.ndarray], p: np.ndarray, eps: float = 1e-9) -> None:
    if not arr:
        arr.append(np.array(p, dtype=float))
        return
    if np.linalg.norm(arr[-1] - p) > eps:
        arr.append(np.array(p, dtype=float))


def _replace_lock_edge_with_chain(pts_local: np.ndarray, chain_local: np.ndarray, side_flag: str) -> np.ndarray:
    """
    Replace the lock-side edge in closed polygon points with a chain (spike/feature),
    so the lock feature belongs to the polygon contour.
    """
    if pts_local is None or len(pts_local) < 3:
        return pts_local
    pts = np.array(pts_local, dtype=float)
    x_lock = float(np.min(pts[:, 0])) if side_flag == "o" else float(np.max(pts[:, 0]))
    tol = 1e-6
    cand = np.where(np.abs(pts[:, 0] - x_lock) <= tol)[0]
    if len(cand) < 2:
        # fallback: two closest points to lock side
        order = np.argsort(np.abs(pts[:, 0] - x_lock))
        cand = np.array(sorted(order[:2].tolist()), dtype=int)
    i_top = int(cand[np.argmax(pts[cand, 1])])
    i_bot = int(cand[np.argmin(pts[cand, 1])])

    n = len(pts)
    if (i_top + 1) % n == i_bot:
        i_rep = i_top
        chain = chain_local
    elif (i_bot + 1) % n == i_top:
        i_rep = i_bot
        chain = chain_local[::-1]
    else:
        # lock edge not adjacent -> don't alter
        return pts

    skip_idx = (i_rep + 1) % n
    out: List[np.ndarray] = []
    for step in range(n):
        i = (i_rep + step) % n
        if step == 0:
            for p in chain:
                _append_unique_point(out, p)
            continue
        if i == skip_idx:
            continue
        _append_unique_point(out, pts[i])

    return np.array(out, dtype=float)


def _ring_walk(points: np.ndarray, i_start: int, i_end: int, step: int) -> np.ndarray:
    n = len(points)
    out = []
    i = i_start
    while True:
        out.append(points[i])
        if i == i_end:
            break
        i = (i + step) % n
    return np.array(out, dtype=float)


def _polyline_len(pts: np.ndarray) -> float:
    if pts is None or len(pts) < 2:
        return 0.0
    return float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))


def build_polygon_with_lock_feature_world(
    polygon_world: np.ndarray,
    axis: Axis,
    side_flag: Optional[str],
    bend_info: Optional[dict] = None,
    total_len_mm: float = 60.0,
    center_gap_mm: float = 3.0,
    inner_wing_mm: float = 14.0,
) -> np.ndarray:
    """
    Build an OPEN contour from start of one 14mm line to end of the other 14mm line.
    The 3mm connector between both inner points is removed.
    """
    if side_flag not in ("u", "o"):
        return polygon_world
    geo = _lock_feature_local_geometry(
        polygon_world,
        axis,
        side_flag,
        total_len_mm=total_len_mm,
        center_gap_mm=center_gap_mm,
        inner_wing_mm=inner_wing_mm,
    )
    if geo is None:
        return polygon_world

    pts_local, origin, R = to_axis_frame(polygon_world, axis)
    if bend_info is not None and "full_contour_local" in bend_info:
        return from_axis_frame(np.array(bend_info["full_contour_local"], dtype=float), origin, R)

    if bend_info is not None and "top_chain_local" in bend_info and "bot_chain_local" in bend_info:
        top_chain = np.array(bend_info["top_chain_local"], dtype=float)
        bot_chain = np.array(bend_info["bot_chain_local"], dtype=float)
    else:
        top_chain = np.array(geo["top_chain"], dtype=float)
        bot_chain = np.array(geo["bot_chain"], dtype=float)

    x_lock = float(np.min(pts_local[:, 0])) if side_flag == "o" else float(np.max(pts_local[:, 0]))
    tol = 1e-6
    cand = np.where(np.abs(pts_local[:, 0] - x_lock) <= tol)[0]
    if len(cand) < 2:
        order = np.argsort(np.abs(pts_local[:, 0] - x_lock))
        cand = np.array(sorted(order[:2].tolist()), dtype=int)
    i_top = int(cand[np.argmax(pts_local[cand, 1])])
    i_bot = int(cand[np.argmin(pts_local[cand, 1])])

    # Use the longer ring path to go around the frame body (not through lock side).
    path_p = _ring_walk(pts_local, i_top, i_bot, +1)
    path_m = _ring_walk(pts_local, i_top, i_bot, -1)
    body_path = path_p if _polyline_len(path_p) >= _polyline_len(path_m) else path_m

    out: List[np.ndarray] = []
    # start at free end of first 14mm line
    _append_unique_point(out, top_chain[0])
    _append_unique_point(out, top_chain[1])
    _append_unique_point(out, top_chain[2])
    # around frame body (open contour)
    for p in body_path[1:-1]:
        _append_unique_point(out, p)
    _append_unique_point(out, bot_chain[2])
    _append_unique_point(out, bot_chain[1])
    # end at free end of other 14mm line (no 3mm connector between inner points)
    _append_unique_point(out, bot_chain[0])

    with_lock_local = np.array(out, dtype=float)
    return from_axis_frame(with_lock_local, origin, R)


def compute_lock_feature_segments_world(
    polygon_world: np.ndarray,
    axis: Axis,
    side_flag: Optional[str],
    total_len_mm: float = 60.0,
    center_gap_mm: float = 3.0,
    inner_wing_mm: float = 14.0,
) -> List[np.ndarray]:
    geo = _lock_feature_local_geometry(
        polygon_world,
        axis,
        side_flag,
        total_len_mm=total_len_mm,
        center_gap_mm=center_gap_mm,
        inner_wing_mm=inner_wing_mm,
    )
    if geo is None:
        return []
    segs_local = _chain_to_segments(geo["top_chain"]) + _chain_to_segments(geo["bot_chain"])
    return [from_axis_frame(seg, geo["origin"], geo["R"]) for seg in segs_local]


def _compute_bent_lock_feature_segments_world_impl(
    polygon_world: np.ndarray,
    axis: Axis,
    side_flag: Optional[str],
    total_len_mm: float = 60.0,
    center_gap_mm: float = 3.0,
    inner_wing_mm: float = 14.0,
    target_mode: str = "frame_width",
    axis_target_offset_mm: float = 1.5,
) -> Tuple[List[np.ndarray], dict]:
    """
    Two-arm bending from fixed pivot (no fixed +5° logic).
    Targets:
      - left control point (after first 14mm) shifted left by half frame width
      - right control point (before last 14mm) shifted right by half frame width
    Y is unconstrained.
    """
    geo = _lock_feature_local_geometry(
        polygon_world,
        axis,
        side_flag,
        total_len_mm=total_len_mm,
        center_gap_mm=center_gap_mm,
        inner_wing_mm=inner_wing_mm,
    )
    if geo is None:
        return [], {}

    # Base open contour (with 14mm starts/ends, without 3mm connector).
    base_world = build_polygon_with_lock_feature_world(
        polygon_world,
        axis,
        side_flag,
        bend_info=None,
        total_len_mm=total_len_mm,
        center_gap_mm=center_gap_mm,
        inner_wing_mm=inner_wing_mm,
    )
    base_local, origin, R = to_axis_frame(base_world, axis)
    if len(base_local) < 6:
        return [], {}

    # Keep pivot fixed (opposite lock side, y=0 in axis-frame).
    x_opp = float(geo["x_left"] if side_flag != "o" else geo["x_right"])
    pivot = np.array([x_opp, 0.0], dtype=float)

    # Control points on open contour:
    # left  = after first 14mm (index 1)
    # right = before last 14mm (index n-2)
    i_left = 1
    i_right = len(base_local) - 2
    p_left = base_local[i_left].copy()
    p_right = base_local[i_right].copy()

    if target_mode == "axis_only":
        target_abs = abs(float(axis_target_offset_mm))
        t_left = float(target_abs)
        t_right = float(-target_abs)
    else:
        # Max frame width in left-right direction (axis-frame y-span)
        frame_pts_local, _, _ = to_axis_frame(polygon_world, axis)
        y_min = float(np.min(frame_pts_local[:, 1]))
        y_max = float(np.max(frame_pts_local[:, 1]))
        half_w = 0.5 * (y_max - y_min)
        # Targets are intentionally swapped (left <-> right), as requested.
        t_left = float(p_left[1] + half_w)
        t_right = float(p_right[1] - half_w)

    # Keep the contour segment on which the pivot lies fixed.
    # We find the closest segment to pivot via projection distance.
    i_seg = 0
    best_d = float("inf")
    for i in range(len(base_local) - 1):
        a = base_local[i]
        b = base_local[i + 1]
        ab = b - a
        denom = float(np.dot(ab, ab))
        if denom <= 1e-12:
            dseg = float(np.linalg.norm(pivot - a))
        else:
            t = float(np.dot(pivot - a, ab) / denom)
            t = max(0.0, min(1.0, t))
            q = a + t * ab
            dseg = float(np.linalg.norm(pivot - q))
        if dseg < best_d:
            best_d = dseg
            i_seg = i

    # Build two arms around the fixed segment and change only bend angles.
    # Segment count and segment lengths stay unchanged by construction.
    left_arm_base = base_local[i_seg::-1].copy()      # anchor -> outward
    right_arm_base = base_local[i_seg + 1 :].copy()   # anchor -> outward
    if len(left_arm_base) < 2 or len(right_arm_base) < 2:
        return [], {}

    def _apply_arm_bends(points: np.ndarray, delta_deg: float) -> np.ndarray:
        out = points.copy()
        seg_count = len(out) - 1
        if seg_count <= 0:
            return out
        for j in range(seg_count):
            # stronger bend near anchor, softer towards the free end
            t_rel = (j / max(1, seg_count - 1))
            weight = 1.0 - 0.7 * t_rel
            beta = delta_deg * weight
            if abs(beta) < 1e-12:
                continue
            pj = out[j]
            for k in range(j + 1, seg_count + 1):
                out[k] = _rotate_point_2d(out[k], pj, beta)
        return out

    def _build_bent(delta_deg: float) -> np.ndarray:
        la = _apply_arm_bends(left_arm_base, delta_deg)
        ra = _apply_arm_bends(right_arm_base, -delta_deg)
        b = base_local.copy()
        b[: i_seg + 1] = la[::-1]
        b[i_seg + 1 :] = ra
        return b

    # Keep contour on selected side of pivot-half-plane (avoid "flip" to other side).
    if len(base_local) > 6:
        core_idx = np.arange(2, len(base_local) - 2, dtype=int)
    else:
        core_idx = np.arange(0, len(base_local), dtype=int)
    base_side_vals = base_local[core_idx, 0] - pivot[0]
    med = float(np.median(base_side_vals)) if len(base_side_vals) else 0.0
    if abs(med) > 1e-9:
        side_sign = -1.0 if med < 0.0 else 1.0
    else:
        # Fallback by selected side semantics.
        side_sign = -1.0 if side_flag != "o" else 1.0
    side_tol_mm = 0.2

    def _side_violation_mm(trial: np.ndarray) -> float:
        vals = trial[core_idx, 0] - pivot[0]
        if side_sign < 0.0:
            return max(0.0, float(np.max(vals)) - side_tol_mm)
        return max(0.0, float(np.max(-vals)) - side_tol_mm)

    best_theta = 0.0
    best_err = float("inf")
    best_bent = base_local.copy()
    for theta in np.linspace(-60.0, 60.0, 481):  # 0.25° steps
        trial = _build_bent(float(theta))
        viol = _side_violation_mm(trial)
        if viol > 0.0:
            continue
        pl = trial[i_left]
        pr = trial[i_right]
        err = abs(pl[1] - t_left) + abs(pr[1] - t_right)
        if err < best_err:
            best_err = err
            best_theta = float(theta)
            best_bent = trial

    # Fallback if every candidate violated the side rule.
    if not np.isfinite(best_err):
        best_theta = 0.0
        best_err = 0.0
        best_bent = base_local.copy()

    bent = best_bent

    # Lock feature segments for overlay (4 segments on both ends).
    n = len(bent)
    segs_local = [
        np.array([bent[0], bent[1]], dtype=float),
        np.array([bent[1], bent[2]], dtype=float),
        np.array([bent[n - 3], bent[n - 2]], dtype=float),
        np.array([bent[n - 2], bent[n - 1]], dtype=float),
    ]
    segs_world = [from_axis_frame(seg, origin, R) for seg in segs_local]

    info = {
        "top_angle_deg": float(best_theta),
        "bot_angle_deg": float(-best_theta),
        "x_error_mm": float(best_err),
        "target_top_x": float(t_left),
        "target_bot_x": float(t_right),
        "target_top_x_eff": float(t_left),
        "target_bot_x_eff": float(t_right),
        "target_mode": str(target_mode),
        "pivot_local_x": float(pivot[0]),
        "pivot_local_y": float(pivot[1]),
        "pivot_side_sign": float(side_sign),
        "pivot_fixed_segment_index": int(i_seg),
        "full_contour_local": bent.tolist(),
    }
    p_world = from_axis_frame(np.array([[pivot[0], pivot[1]]], dtype=float), origin, R)[0]
    info["pivot_world_x"] = float(p_world[0])
    info["pivot_world_y"] = float(p_world[1])
    return segs_world, info


def compute_bent_lock_feature_segments_world(
    polygon_world: np.ndarray,
    axis: Axis,
    side_flag: Optional[str],
    total_len_mm: float = 60.0,
    center_gap_mm: float = 3.0,
    inner_wing_mm: float = 14.0,
) -> Tuple[List[np.ndarray], dict]:
    return _compute_bent_lock_feature_segments_world_impl(
        polygon_world,
        axis,
        side_flag,
        total_len_mm=total_len_mm,
        center_gap_mm=center_gap_mm,
        inner_wing_mm=inner_wing_mm,
        target_mode="frame_width",
        axis_target_offset_mm=0.5 * float(center_gap_mm),
    )


def compute_bent_lock_feature_segments_world_axis_only(
    polygon_world: np.ndarray,
    axis: Axis,
    side_flag: Optional[str],
    total_len_mm: float = 60.0,
    center_gap_mm: float = 3.0,
    inner_wing_mm: float = 14.0,
    axis_target_offset_mm: float = 1.5,
) -> Tuple[List[np.ndarray], dict]:
    return _compute_bent_lock_feature_segments_world_impl(
        polygon_world,
        axis,
        side_flag,
        total_len_mm=total_len_mm,
        center_gap_mm=center_gap_mm,
        inner_wing_mm=inner_wing_mm,
        target_mode="axis_only",
        axis_target_offset_mm=axis_target_offset_mm,
    )


def plot_overlay_preview(
    original: np.ndarray,
    polygon: np.ndarray,
    out_png: str,
    axis: Optional[Axis] = None,
    bent_polygon: Optional[np.ndarray] = None,
    bent_polygon_alt: Optional[np.ndarray] = None,
    highlight_bent_segment_index: Optional[int] = None,
    bent_rectangles: Optional[List[np.ndarray]] = None,
    lock_segments: Optional[List[np.ndarray]] = None,
    bent_lock_segments: Optional[List[np.ndarray]] = None,
    bend_info: Optional[dict] = None,
    bend_info_alt: Optional[dict] = None,
    contour_closed: bool = True,
    bent_contour_closed: bool = True,
) -> None:
    plt.figure()
    o = np.vstack([original, original[0]])
    p = np.vstack([polygon, polygon[0]]) if contour_closed else polygon
    plt.plot(o[:, 0], o[:, 1], color="#1f77b4", linewidth=0.8, label="Original")
    plt.plot(p[:, 0], p[:, 1], color="#d62728", linewidth=0.8, label="Polygon")
    if bent_polygon is not None and len(bent_polygon) >= 3:
        bp = np.vstack([bent_polygon, bent_polygon[0]]) if bent_contour_closed else bent_polygon
        plt.plot(bp[:, 0], bp[:, 1], color="#2ca02c", linewidth=0.9, label="Polygon gebogen")
        if highlight_bent_segment_index is not None and 1 <= int(highlight_bent_segment_index) < len(bent_polygon):
            n_seg = len(bent_polygon) - 1
            idx0 = int(highlight_bent_segment_index) - 1
            mirror_idx0 = n_seg - 1 - idx0
            seg_indices = [idx0] + ([mirror_idx0] if mirror_idx0 != idx0 else [])
            for seg_idx0 in seg_indices:
                if seg_idx0 < 0 or seg_idx0 + 1 >= len(bent_polygon):
                    continue
                pa = bent_polygon[seg_idx0]
                pb = bent_polygon[seg_idx0 + 1]
                mid = 0.5 * (pa + pb)
                dx = pb[0] - pa[0]
                dy = pb[1] - pa[1]
                seg_len = float(np.hypot(dx, dy))
                if seg_len <= 1e-9:
                    nx, ny = 0.0, 1.0
                else:
                    nx, ny = -dy / seg_len, dx / seg_len
                tick_len = max(1.2, min(3.0, seg_len * 0.12))
                ta = (mid[0] - nx * tick_len * 0.5, mid[1] - ny * tick_len * 0.5)
                tb = (mid[0] + nx * tick_len * 0.5, mid[1] + ny * tick_len * 0.5)
                plt.plot(
                    [ta[0], tb[0]],
                    [ta[1], tb[1]],
                    color="#f2c200",
                    linewidth=1.0,
                    alpha=0.95,
                    solid_capstyle="round",
                )
                plt.scatter([mid[0]], [mid[1]], color="#f2c200", s=10, zorder=6)
                plt.text(mid[0], mid[1], "L", fontsize=6, color="#b58900", ha="center", va="bottom")
    if bent_polygon_alt is not None and len(bent_polygon_alt) >= 3:
        bp_alt = np.vstack([bent_polygon_alt, bent_polygon_alt[0]]) if bent_contour_closed else bent_polygon_alt
        plt.plot(
            bp_alt[:, 0],
            bp_alt[:, 1],
            color="#9467bd",
            linewidth=0.9,
            linestyle="--",
            label="Polygon gebogen (1.5mm Achse)",
        )
    if bent_rectangles:
        first_rect = True
        for rect in bent_rectangles:
            if rect is None or len(rect) < 4:
                continue
            r = np.asarray(rect, dtype=float)
            if r.ndim != 2 or r.shape[1] < 2:
                continue
            if not np.allclose(r[0, :2], r[-1, :2]):
                r = np.vstack([r[:, :2], r[0, :2]])
            else:
                r = r[:, :2]
            plt.plot(
                r[:, 0],
                r[:, 1],
                color="#1565c0",
                linewidth=0.6,
                label="Klebegummi" if first_rect else None,
                zorder=7,
            )
            try:
                plt.fill(r[:, 0], r[:, 1], color="#1565c0", alpha=0.15, zorder=6)
            except Exception:
                pass
            first_rect = False
    if lock_segments:
        first = True
        for seg in lock_segments:
            if seg is None or len(seg) != 2:
                continue
            plt.plot(
                seg[:, 0],
                seg[:, 1],
                color="#ff7f0e",
                linewidth=2.0,
                label="Schlossauflage (2x28.5 + 3 + 2x14)" if first else None,
            )
            first = False
        # Marker on the center gap midpoint for orientation
        if len(lock_segments) >= 2:
            p_top = lock_segments[0][-1]
            p_bot = lock_segments[1][0]
            mid = 0.5 * (p_top + p_bot)
            plt.scatter([mid[0]], [mid[1]], color="#ff7f0e", s=20, zorder=5)
            plt.text(mid[0], mid[1], "Schloss", fontsize=8, color="#ff7f0e")
    if bent_lock_segments:
        first_b = True
        for seg in bent_lock_segments:
            if seg is None or len(seg) != 2:
                continue
            plt.plot(
                seg[:, 0],
                seg[:, 1],
                color="#2ca02c",
                linewidth=1.8,
                label="Schloss gebogen" if first_b else None,
            )
            first_b = False
        if bend_info:
            try:
                txt = (
                    f"top={bend_info.get('top_angle_deg', 0.0):.1f}°, "
                    f"bot={bend_info.get('bot_angle_deg', 0.0):.1f}°, "
                    f"x-err={bend_info.get('x_error_mm', 0.0):.2f}mm"
                )
                plt.gca().text(0.01, 0.02, txt, transform=plt.gca().transAxes, fontsize=8, color="#2ca02c")
                if "pivot_world_x" in bend_info and "pivot_world_y" in bend_info:
                    px = float(bend_info["pivot_world_x"])
                    py = float(bend_info["pivot_world_y"])
                    plt.scatter([px], [py], color="#2ca02c", s=25, marker="x", zorder=6)
            except Exception:
                pass
    if bend_info_alt:
        try:
            txt_alt = (
                f"Achse1.5: top={bend_info_alt.get('top_angle_deg', 0.0):.1f}°, "
                f"bot={bend_info_alt.get('bot_angle_deg', 0.0):.1f}°"
            )
            plt.gca().text(0.01, 0.06, txt_alt, transform=plt.gca().transAxes, fontsize=8, color="#9467bd")
        except Exception:
            pass
    if axis is not None:
        ax = np.vstack([axis.p0, axis.p1])
        plt.plot(ax[:, 0], ax[:, 1], color="black", linestyle="--", linewidth=0.8, label="Symmetrieachse")
    plt.axis("equal")
    plt.legend(
        fontsize=6,
        framealpha=0.65,
        borderpad=0.22,
        labelspacing=0.2,
        handlelength=1.2,
        handletextpad=0.35,
        loc="best",
    )
    plt.title("Original vs Polygon (Overlay)")
    plt.tight_layout()
    plt.savefig(out_png, dpi=200)
    plt.close()


# -----------------------------
# CLI
# -----------------------------

def _pick_directory(title: str) -> Optional[Path]:
    try:
        import tkinter as tk
        from tkinter import filedialog

        root = tk.Tk()
        root.withdraw()
        folder = filedialog.askdirectory(title=title)
        root.destroy()
        if not folder:
            return None
        return Path(folder)
    except Exception:
        return None


def _iter_dxf_files(folder: Path, recursive: bool):
    if recursive:
        yield from folder.rglob("*.dxf")
    else:
        yield from folder.glob("*.dxf")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("input_dxf", nargs="?", type=str)
    ap.add_argument("output_dxf", nargs="?", type=str)
    ap.add_argument(
        "--input-dir",
        type=str,
        default=str(DEFAULT_INPUT_DIR),
        help=f"Process all .dxf in folder (default: {DEFAULT_INPUT_DIR})",
    )
    ap.add_argument("--output-dir", type=str, default=None, help="Output folder for batch mode")
    ap.add_argument("--recursive", action="store_true", help="Recurse into subfolders in batch mode")
    ap.add_argument("--suffix", type=str, default="_polygon", help="Suffix for output file names in batch mode")
    ap.add_argument("--pick-dir", action="store_true", help="Open folder picker for batch mode")
    ap.add_argument("--segments", type=int, default=None, help="Target segment count (9-13); on failure automatic fallback up to 13.")
    ap.add_argument("--auto", action="store_true", help="Search best polygon with segment range 9-12.")
    ap.add_argument("--seg-min", type=int, default=9)
    ap.add_argument("--seg-max", type=int, default=13)
    ap.add_argument("--min-edge", type=float, default=10.0)
    ap.add_argument(
        "--outside-clearance",
        type=float,
        default=2.0,
        help="Zusatzabstand nach außen in mm (groesser = weiter außerhalb).",
    )
    ap.add_argument(
        "--min-angle",
        type=float,
        default=10.0,
        help="Minimaler Knickwinkel in Grad (0=gerade, z.B. 10).",
    )
    ap.add_argument("--debug-png", type=str, default=None, help="Save debug plot (png).")
    ap.add_argument("--axis", type=str, choices=["vertical", "horizontal"], default=None, help="Symmetrieachse festlegen")
    ap.add_argument("--side", type=str, choices=["u", "o"], default=None, help="Seite (u=unten/links, o=oben/rechts)")
    ap.add_argument("--ask-axis", action="store_true", help="Achse/Seite per GUI-Auswahl setzen")
    args = ap.parse_args()
    ask_axis = args.ask_axis or (args.axis is None or args.side is None)

    if AUTO_GUI_WITH_DEFAULTS:
        # Keep GUI enabled; axis default is auto-picked by |axis value| near 0.
        if args.side is None:
            # In this local axis convention "u" maps to lock support on top.
            args.side = "u"
        ask_axis = True
        print("ℹ️ GUI aktiv: Achse wird vorgewählt (|x| vs |y| nahe 0), Schlossauflage=oben.")

    # Batch mode (folder input): default folder only when no single-file input was given.
    if args.pick_dir or not args.input_dxf:
        input_dir = Path(args.input_dir) if args.input_dir else DEFAULT_INPUT_DIR
        if args.pick_dir or input_dir is None:
            input_dir = _pick_directory("Select input folder with DXF files")
        if input_dir is None or not input_dir.exists():
            print("No input folder selected.")
            return

        output_dir = Path(args.output_dir) if args.output_dir else (input_dir / "polygonized")
        output_dir.mkdir(parents=True, exist_ok=True)

        debug_dir = None
        if args.debug_png:
            p = Path(args.debug_png)
            debug_dir = p if p.is_dir() else output_dir
            debug_dir.mkdir(parents=True, exist_ok=True)

        files = list(_iter_dxf_files(input_dir, args.recursive))
        if not files:
            print(f"No .dxf files found in: {input_dir}")
            return

        selector = None
        if ask_axis:
            try:
                selector = AxisSideSelector()
            except Exception:
                selector = None
                print("⚠️ GUI-Auswahl nicht verfügbar – nutze Standardwerte.")

        for fpath in files:
            try:
                ring = load_closed_polyline_from_dxf(str(fpath))
                axis_choice, side_flag = resolve_axis_and_side(
                    ring,
                    output_dir,
                    fpath.stem,
                    args.axis,
                    args.side,
                    ask_axis,
                    selector=selector,
                )
                ring, axis_choice, side_flag = normalize_to_vertical_axis(ring, axis_choice, side_flag)
                poly_pts, axis = polygonize_with_fallback(
                    ring_world=ring,
                    segments_target=args.segments,
                    auto=args.auto or (args.segments is None),
                    seg_min=args.seg_min,
                    seg_max=args.seg_max,
                    min_edge_len=args.min_edge,
                    min_angle=args.min_angle,
                    axis_choice=axis_choice,
                    side_flag=side_flag,
                    outside_clearance=args.outside_clearance,
                )
                out_path = output_dir / f"{fpath.stem}{args.suffix}.dxf"
                poly_with_lock = build_polygon_with_lock_feature_world(
                    poly_pts,
                    axis,
                    side_flag,
                    total_len_mm=60.0,
                    center_gap_mm=3.0,
                    inner_wing_mm=14.0,
                )
                save_polygon_to_dxf(str(out_path), poly_with_lock, close=False)
                bent_lock_segments, bend_info = compute_bent_lock_feature_segments_world(
                    poly_pts,
                    axis,
                    side_flag,
                    total_len_mm=60.0,
                    center_gap_mm=3.0,
                    inner_wing_mm=14.0,
                )
                bent_poly_with_lock = build_polygon_with_lock_feature_world(
                    poly_pts,
                    axis,
                    side_flag,
                    bend_info=bend_info,
                    total_len_mm=60.0,
                    center_gap_mm=3.0,
                    inner_wing_mm=14.0,
                )
                bent_out_path = output_dir / f"{fpath.stem}{args.suffix}_bentlock.dxf"
                save_polygon_to_dxf(str(bent_out_path), bent_poly_with_lock, close=False)
                try:
                    overlay_path = output_dir / f"{fpath.stem}{args.suffix}_overlay.png"
                    plot_overlay_preview(
                        ring,
                        poly_with_lock,
                        str(overlay_path),
                        axis=axis,
                        bent_polygon=bent_poly_with_lock,
                        bent_lock_segments=bent_lock_segments,
                        bend_info=bend_info,
                        contour_closed=False,
                        bent_contour_closed=False,
                    )
                except Exception:
                    pass
                if selector is not None:
                    try:
                        selector.preview_and_wait(overlay_path)
                    except Exception:
                        pass
                if debug_dir is not None:
                    dbg_path = debug_dir / f"{fpath.stem}_debug.png"
                    plot_debug(ring, poly_with_lock, axis, out_png=str(dbg_path))
                segs = segment_count(poly_with_lock, closed=False)
                if bend_info:
                    print(
                        f"Saved: {out_path} | Segments: {segs} | "
                        f"Bend(top={bend_info.get('top_angle_deg', 0.0):.1f}°, "
                        f"bot={bend_info.get('bot_angle_deg', 0.0):.1f}°, "
                        f"xerr={bend_info.get('x_error_mm', 0.0):.2f}mm, "
                        f"tx_eff=({bend_info.get('target_top_x_eff', 0.0):.1f},"
                        f"{bend_info.get('target_bot_x_eff', 0.0):.1f}))"
                    )
                else:
                    print(f"Saved: {out_path} | Segments: {segs}")
                print(f"Saved bent lock: {bent_out_path}")
            except Exception as e:
                print(f"Failed: {fpath} ({e})")
            if selector is not None and selector._cancelled:
                print("⏹ Abgebrochen durch Benutzer.")
                break

        if selector is not None:
            selector.close()
        return

    if not args.output_dxf:
        print("Output DXF required when using single-file mode.")
        return

    try:
        ring = load_closed_polyline_from_dxf(args.input_dxf)

        axis_choice, side_flag = resolve_axis_and_side(
            ring,
            Path(args.output_dxf).parent,
            Path(args.input_dxf).stem,
            args.axis,
            args.side,
            ask_axis,
        )
        ring, axis_choice, side_flag = normalize_to_vertical_axis(ring, axis_choice, side_flag)

        poly_pts, axis = polygonize_with_fallback(
            ring_world=ring,
            segments_target=args.segments,
            auto=args.auto or (args.segments is None),
            seg_min=args.seg_min,
            seg_max=args.seg_max,
            min_edge_len=args.min_edge,
            min_angle=args.min_angle,
            axis_choice=axis_choice,
            side_flag=side_flag,
            outside_clearance=args.outside_clearance,
        )

        poly_with_lock = build_polygon_with_lock_feature_world(
            poly_pts,
            axis,
            side_flag,
            total_len_mm=60.0,
            center_gap_mm=3.0,
            inner_wing_mm=14.0,
        )
        save_polygon_to_dxf(args.output_dxf, poly_with_lock, close=False)
        bent_lock_segments, bend_info = compute_bent_lock_feature_segments_world(
            poly_pts,
            axis,
            side_flag,
            total_len_mm=60.0,
            center_gap_mm=3.0,
            inner_wing_mm=14.0,
        )
        bent_poly_with_lock = build_polygon_with_lock_feature_world(
            poly_pts,
            axis,
            side_flag,
            bend_info=bend_info,
            total_len_mm=60.0,
            center_gap_mm=3.0,
            inner_wing_mm=14.0,
        )
        bent_out = str(Path(args.output_dxf).with_suffix("").as_posix()) + "_bentlock.dxf"
        save_polygon_to_dxf(bent_out, bent_poly_with_lock, close=False)

        if args.debug_png:
            plot_debug(ring, poly_with_lock, axis, out_png=args.debug_png)
        try:
            out_overlay = str(Path(args.output_dxf).with_suffix("").as_posix()) + "_overlay.png"
            plot_overlay_preview(
                ring,
                poly_with_lock,
                out_overlay,
                axis=axis,
                bent_polygon=bent_poly_with_lock,
                bent_lock_segments=bent_lock_segments,
                bend_info=bend_info,
                contour_closed=False,
                bent_contour_closed=False,
            )
        except Exception:
            pass

        segs = segment_count(poly_with_lock, closed=False)
        print(f"Saved: {args.output_dxf}")
        print(f"Saved bent lock: {bent_out}")
        print(f"Segments: {segs}")
        if bend_info:
            print(
                "Bend info: "
                f"top={bend_info.get('top_angle_deg', 0.0):.1f}°, "
                f"bot={bend_info.get('bot_angle_deg', 0.0):.1f}°, "
                f"xerr={bend_info.get('x_error_mm', 0.0):.2f}mm, "
                f"tx_eff=({bend_info.get('target_top_x_eff', 0.0):.1f},"
                f"{bend_info.get('target_bot_x_eff', 0.0):.1f}), "
                f"mode={bend_info.get('target_mode', '-')}"
            )
        print(f"Axis length (world): {axis.length:.2f} mm")
    except Exception as e:
        print(f"Failed: {args.input_dxf} ({e})")
        return


if __name__ == "__main__":
    main()
