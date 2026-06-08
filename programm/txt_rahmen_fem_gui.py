#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
GUI: Fertigungs-TXT + Rahmen-DXF -> offenes Schloss am Rahmen -> FEM geschlossen.

Die Fertigungs-TXT enthaelt nur Laengen/Winkel, aber keine eindeutigen XY-Punkte.
Dieses Skript rekonstruiert daraus eine symmetrische offene Mittellinie, legt sie
an den gewaehlten Rahmen und schliesst sie mit der normalen FEM/CalculiX-Pipeline.
"""

from __future__ import annotations

import importlib.util
import csv
import json
import math
import os
import re
import shutil
import subprocess
import sys
import threading
import traceback
from pathlib import Path
from tkinter import BOTH, END, LEFT, RIGHT, X, BooleanVar, StringVar, Tk, filedialog, messagebox, ttk

import ezdxf
import matplotlib

matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg


SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent
DEFAULT_OUT_ROOT = PROJECT_ROOT / "GUI" / "TXT_Rahmen_FEM"
DEFAULT_EXPORT_ROOT = PROJECT_ROOT / "GUI" / "TXT_Rahmen_FEM_Export"
DEFAULT_TXT_DIR = PROJECT_ROOT / "Modelle"
DEFAULT_FRAME_DIR = PROJECT_ROOT / "Rahmen" / "rahmen1"
FEMTEST_PATH = SCRIPT_DIR / "tests" / "femtest.py"


def _import_module(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Modul kann nicht geladen werden: {path}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


sys.path.insert(0, str(SCRIPT_DIR))
import Fertigungsdatei_erstellen as fertig  # noqa: E402
import Rahmen_offen_geschlossen as roc  # noqa: E402


def extract_txt_key(path: Path) -> str | None:
    stem = path.stem.strip()
    m = re.fullmatch(r"0*(\d+)", stem)
    return str(int(m.group(1))) if m else None


def extract_frame_key(path: Path) -> str | None:
    name = path.stem
    m = re.search(r"kattfix_\d+_kattfix_(\d+)\s*$", name, flags=re.IGNORECASE)
    if m:
        return str(int(m.group(1)))
    m = re.search(r"kattfix_\d+_(\d+)\s*-\s*Part\d+\s*$", name, flags=re.IGNORECASE)
    if not m:
        m = re.search(r"kattfix_\d+_(\d+)-Part\d+\s*$", name, flags=re.IGNORECASE)
    if m:
        return str(int(m.group(1)))
    # Fallback fuer leichte Namensvarianten: Zahl direkt vor "-Part".
    m = re.search(r"_(\d+)\s*-\s*Part\d+\s*$", name, flags=re.IGNORECASE)
    if not m:
        m = re.search(r"_(\d+)-Part\d+\s*$", name, flags=re.IGNORECASE)
    return str(int(m.group(1))) if m else None


def iter_files_with_suffix(folder: Path, suffix: str) -> list[Path]:
    suffix = suffix.lower()
    try:
        return sorted(p for p in folder.iterdir() if p.is_file() and p.suffix.lower() == suffix)
    except FileNotFoundError:
        return []


def find_matching_pairs(txt_dir: Path, frame_dir: Path) -> tuple[list[dict], list[str]]:
    txt_files: dict[str, Path] = {}
    warnings: list[str] = []
    for txt in iter_files_with_suffix(txt_dir, ".txt"):
        key = extract_txt_key(txt)
        if key is None:
            continue
        if key in txt_files:
            warnings.append(f"TXT doppelt fuer {key}: {txt_files[key].name} / {txt.name}")
            continue
        txt_files[key] = txt

    pairs: list[dict] = []
    for frame in iter_files_with_suffix(frame_dir, ".dxf"):
        key = extract_frame_key(frame)
        if key is None:
            continue
        txt = txt_files.get(key)
        if txt is None:
            warnings.append(f"Kein TXT fuer Rahmen {frame.name} (Key {key})")
            continue
        pairs.append(
            {
                "key": key,
                "txt": txt,
                "frame": frame,
                "status": "offen",
                "rotation_deg": 0,
                "result": None,
            }
        )
    pairs.sort(key=lambda p: (int(p["key"]), str(p["frame"].name)))
    return pairs, warnings


def safe_stem(text: str) -> str:
    stem = re.sub(r"[^A-Za-z0-9_.-]+", "_", text.strip())
    stem = re.sub(r"_+", "_", stem).strip("._-")
    return stem or "txt_rahmen_fem"


def polyline_length(points: list[tuple[float, float]], closed: bool = False) -> float:
    if len(points) < 2:
        return 0.0
    total = 0.0
    for a, b in zip(points[:-1], points[1:]):
        total += math.hypot(b[0] - a[0], b[1] - a[1])
    if closed and points[0] != points[-1]:
        total += math.hypot(points[0][0] - points[-1][0], points[0][1] - points[-1][1])
    return total


def ensure_open(points: list[tuple[float, float]]) -> list[tuple[float, float]]:
    if len(points) > 1 and math.hypot(points[0][0] - points[-1][0], points[0][1] - points[-1][1]) < 1e-6:
        return points[:-1]
    return points


def rotate_points_quarter_turns(
    points: list[tuple[float, float]],
    quarter_turns: int,
) -> list[tuple[float, float]]:
    """Dreht Punkte um den Bounding-Box-Mittelpunkt in 90-Grad-Schritten."""
    if not points:
        return []
    turns = int(quarter_turns) % 4
    if turns == 0:
        return [(float(x), float(y)) for x, y in points]
    xs = [float(p[0]) for p in points]
    ys = [float(p[1]) for p in points]
    cx = 0.5 * (min(xs) + max(xs))
    cy = 0.5 * (min(ys) + max(ys))
    out: list[tuple[float, float]] = []
    for x, y in points:
        dx = float(x) - cx
        dy = float(y) - cy
        if turns == 1:
            rx, ry = -dy, dx
        elif turns == 2:
            rx, ry = -dx, -dy
        else:
            rx, ry = dy, -dx
        out.append((cx + rx, cy + ry))
    return out


def normalize_turn_deg(angle_deg: float) -> float:
    """Normalisiert Richtungswechsel auf [-180, 180). 271 Grad wird so zu -89 Grad."""
    return ((float(angle_deg) + 180.0) % 360.0) - 180.0


def build_open_polyline_from_txt(
    txt_path: Path,
    angle_sign: int = 1,
    edge_bend_offset_mm: float = 14.0,
    edge_bend_angle_deg: float = -89.0,
) -> list[tuple[float, float]]:
    data = fertig.read_fertigungs_txt(str(txt_path))
    laengen = [float(v) for v in data.get("laengen", [])]
    winkel = [float(v) for v in data.get("winkel", [])]
    if not laengen:
        raise ValueError("TXT enthaelt keine Laengen.")
    if any(v <= 0 for v in laengen):
        raise ValueError("TXT-Laengen muessen positiv und kumulativ sein.")
    if any(b <= a for a, b in zip(laengen[:-1], laengen[1:])):
        raise ValueError("TXT-Laengen muessen kumulativ aufsteigend sein.")

    total_len = float(laengen[-1])
    edge_bend_offset_mm = float(edge_bend_offset_mm)
    edge_bend_angle_deg = normalize_turn_deg(edge_bend_angle_deg)
    if edge_bend_offset_mm <= 0.0:
        raise ValueError("Randbiege-Abstand muss > 0 sein.")
    if total_len <= 2.0 * edge_bend_offset_mm:
        raise ValueError("Gesamtlaenge ist zu kurz fuer zwei Randbiegungen.")

    original_bends = laengen[:-1]
    original_turns = [float(w) for w in winkel[: len(original_bends)]]
    edge_left = edge_bend_offset_mm
    edge_right = total_len - edge_bend_offset_mm

    bend_map: dict[float, float] = {}

    def add_bend(pos: float, angle: float):
        key = round(float(pos), 6)
        if key <= 0.0 or key >= total_len:
            return
        if key in bend_map:
            # Falls eine TXT-Biegung exakt auf der Randposition liegt, addieren
            # wir den fehlenden Randwinkel auf dieselbe Biegeposition.
            bend_map[key] = normalize_turn_deg(bend_map[key] + float(angle))
        else:
            bend_map[key] = normalize_turn_deg(angle)

    add_bend(edge_left, edge_bend_angle_deg)
    for pos, angle in zip(original_bends, original_turns):
        add_bend(pos, angle)
    add_bend(edge_right, edge_bend_angle_deg)

    bend_positions = sorted(bend_map)
    all_positions = [0.0] + bend_positions + [total_len]
    seg_lengths = [b - a for a, b in zip(all_positions[:-1], all_positions[1:])]
    # Die Kattfix-Fertigungswinkel beschreiben in den vorhandenen Daten die
    # fortlaufenden kleinen Richtungswechsel der offenen Abwicklung. Alternierende
    # Vorzeichen erzeugen eine Zickzack-Linie; gleiches Vorzeichen ergibt die
    # rahmenartige U-/Bogenform.
    turns = [angle_sign * bend_map[pos] for pos in bend_positions]
    start_angle = -0.5 * sum(turns)

    pts = [(0.0, 0.0)]
    heading = math.radians(start_angle)
    for i, length in enumerate(seg_lengths):
        x, y = pts[-1]
        pts.append((x + length * math.cos(heading), y + length * math.sin(heading)))
        if i < len(turns):
            heading += math.radians(turns[i])

    pts = ensure_open(pts)

    # Stabilisieren: laengste Ausdehnung horizontal, niedrigster Bereich nach unten.
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    if (max(ys) - min(ys)) > (max(xs) - min(xs)):
        pts = [(y, -x) for x, y in pts]
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]

    cx = 0.5 * (min(xs) + max(xs))
    min_y = min(ys)
    pts = [(x - cx, y - min_y) for x, y in pts]
    return pts


def align_open_to_frame(
    open_pts: list[tuple[float, float]],
    frame_pts: list[tuple[float, float]],
    gap_mm: float,
) -> list[tuple[float, float]]:
    frame_axis_x = float(roc.estimate_vertical_symmetry_axis_x(frame_pts))
    try:
        sch_axis_x = float(roc.estimate_vertical_symmetry_axis_x(open_pts))
    except Exception:
        xs = [p[0] for p in open_pts]
        sch_axis_x = 0.5 * (min(xs) + max(xs))

    frame_min_y = min(p[1] for p in frame_pts)
    sch_min_y = min(p[1] for p in open_pts)
    dx = frame_axis_x - sch_axis_x
    dy = (frame_min_y - float(gap_mm)) - sch_min_y
    return [(x + dx, y + dy) for x, y in open_pts]


def translate_points(
    points: list[tuple[float, float]],
    dx: float,
    dy: float,
) -> list[tuple[float, float]]:
    return [(float(x) + float(dx), float(y) + float(dy)) for x, y in points]


def write_open_dxf(points: list[tuple[float, float]], out_path: Path) -> Path:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()
    if "SCHLOSS_OFFEN" not in doc.layers:
        doc.layers.new("SCHLOSS_OFFEN", dxfattribs={"color": 1})
    msp.add_lwpolyline(points, format="xy", close=False, dxfattribs={"layer": "SCHLOSS_OFFEN"})
    doc.saveas(out_path)
    return out_path


def write_frame_dxf(points: list[tuple[float, float]], out_path: Path) -> Path:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    pts = list(points)
    if pts and pts[0] != pts[-1]:
        pts.append(pts[0])
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()
    if "RAHMEN" not in doc.layers:
        doc.layers.new("RAHMEN", dxfattribs={"color": 7})
    msp.add_lwpolyline(pts, format="xy", close=True, dxfattribs={"layer": "RAHMEN"})
    doc.saveas(out_path)
    return out_path


def write_closed_dxf(points: list[tuple[float, float]], out_path: Path) -> Path:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    pts = list(points)
    if pts and pts[0] != pts[-1]:
        pts.append(pts[0])
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()
    if "SCHLOSS_GESCHLOSSEN_FEM" not in doc.layers:
        doc.layers.new("SCHLOSS_GESCHLOSSEN_FEM", dxfattribs={"color": 3})
    msp.add_lwpolyline(pts, format="xy", close=True, dxfattribs={"layer": "SCHLOSS_GESCHLOSSEN_FEM"})
    doc.saveas(out_path)
    return out_path


def read_main_polyline_from_dxf(path: Path) -> tuple[list[tuple[float, float]], bool]:
    doc = ezdxf.readfile(path)
    candidates: list[tuple[list[tuple[float, float]], bool]] = []
    for e in doc.modelspace().query("LWPOLYLINE"):
        pts = [(float(p[0]), float(p[1])) for p in e.get_points()]
        if len(pts) >= 2:
            candidates.append((pts, bool(e.closed)))
    for e in doc.modelspace().query("POLYLINE"):
        pts = [(float(v.dxf.location.x), float(v.dxf.location.y)) for v in e.vertices]
        if len(pts) >= 2:
            candidates.append((pts, bool(getattr(e, "is_closed", False))))
    if not candidates:
        raise ValueError(f"Keine Polyline in DXF gefunden: {path}")

    def plen(item):
        pts, closed = item
        total = polyline_length(pts, closed=closed)
        return total

    return max(candidates, key=plen)


def write_combined_pair_dxf(frame_dxf: Path, open_dxf: Path, closed_dxf: Path, out_path: Path) -> Path:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()
    layers = {
        "RAHMEN": 7,
        "SCHLOSS_OFFEN": 1,
        "SCHLOSS_GESCHLOSSEN_FEM": 3,
    }
    for name, color in layers.items():
        if name not in doc.layers:
            doc.layers.new(name, dxfattribs={"color": color})

    frame_pts, frame_closed = read_main_polyline_from_dxf(frame_dxf)
    open_pts, open_closed = read_main_polyline_from_dxf(open_dxf)
    closed_pts, closed_closed = read_main_polyline_from_dxf(closed_dxf)
    msp.add_lwpolyline(frame_pts, format="xy", close=frame_closed, dxfattribs={"layer": "RAHMEN"})
    msp.add_lwpolyline(open_pts, format="xy", close=open_closed, dxfattribs={"layer": "SCHLOSS_OFFEN"})
    msp.add_lwpolyline(closed_pts, format="xy", close=closed_closed, dxfattribs={"layer": "SCHLOSS_GESCHLOSSEN_FEM"})
    doc.saveas(out_path)
    return out_path


def polygon_area(points: list[tuple[float, float]]) -> float:
    if len(points) < 3:
        return 0.0
    area = 0.0
    for a, b in zip(points[:-1], points[1:]):
        area += a[0] * b[1] - b[0] * a[1]
    return 0.5 * area


def read_frd_displacements(frd_path: Path) -> dict[int, tuple[float, float, float]]:
    disp: dict[int, tuple[float, float, float]] = {}
    in_disp = False
    try:
        with open(frd_path, "r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                s = line.strip()
                if not s:
                    continue
                if s.startswith("-4") and ("DISP" in s or "DISPLAC" in s or "U " in s):
                    disp = {}
                    in_disp = True
                    continue
                if in_disp and s.startswith("-3"):
                    in_disp = False
                    continue
                if in_disp and s.startswith("-1"):
                    try:
                        if len(line) >= 49:
                            nid = int(line[3:13])
                            ux = float(line[13:25])
                            uy = float(line[25:37])
                            uz = float(line[37:49])
                        else:
                            parts = s.split()
                            nid = int(parts[1])
                            ux = float(parts[2])
                            uy = float(parts[3])
                            uz = float(parts[4]) if len(parts) >= 5 else 0.0
                        disp[nid] = (ux, uy, uz)
                    except Exception:
                        continue
    except Exception:
        return {}
    return disp


def extract_surface_tris(mesh) -> np.ndarray | None:
    tris: list[np.ndarray] = []
    for cell in getattr(mesh, "cells", []):
        ctype = str(getattr(cell, "type", "")).lower()
        data = np.asarray(getattr(cell, "data", []), dtype=int)
        if data.ndim != 2 or data.shape[0] == 0:
            continue
        if ctype in ("triangle", "tri") and data.shape[1] >= 3:
            tris.append(data[:, :3])
        elif ctype in ("quad", "quadrilateral") and data.shape[1] >= 4:
            q = data[:, :4]
            tris.append(np.column_stack([q[:, 0], q[:, 1], q[:, 2]]))
            tris.append(np.column_stack([q[:, 0], q[:, 2], q[:, 3]]))
    return np.vstack(tris).astype(int, copy=False) if tris else None


def read_lock_mesh_from_inp(inp_path: Path) -> tuple[np.ndarray, np.ndarray] | None:
    nodes: dict[int, tuple[float, float]] = {}
    elems: list[list[int]] = []
    mode = None
    in_lock_elements = False
    try:
        lines = inp_path.read_text(encoding="utf-8", errors="ignore").splitlines()
    except Exception:
        return None
    for raw in lines:
        line = raw.strip()
        if not line or line.startswith("**"):
            continue
        if line.startswith("*"):
            upper = line.upper()
            mode = None
            in_lock_elements = False
            if upper.startswith("*NODE"):
                mode = "node"
            elif upper.startswith("*ELEMENT") and "ELSET=ELOCK" in upper and "ELOCK_AUX" not in upper:
                mode = "element"
                in_lock_elements = True
            continue
        parts = [p.strip() for p in line.split(",") if p.strip()]
        if mode == "node" and len(parts) >= 3:
            try:
                nodes[int(parts[0])] = (float(parts[1]), float(parts[2]))
            except Exception:
                continue
        elif mode == "element" and in_lock_elements and len(parts) >= 4:
            try:
                conn = [int(p) for p in parts[1:]]
            except Exception:
                continue
            if len(conn) == 3:
                elems.append(conn)
            elif len(conn) >= 4:
                elems.append([conn[0], conn[1], conn[2]])
                elems.append([conn[0], conn[2], conn[3]])
    if not nodes or not elems:
        return None
    max_nid = max(nodes)
    pts = np.zeros((max_nid, 2), dtype=float)
    for nid, xy in nodes.items():
        if nid >= 1:
            pts[nid - 1, :] = xy
    tri = np.asarray([[nid - 1 for nid in row] for row in elems], dtype=int)
    return pts, tri


def ordered_boundary_from_tris(pts: np.ndarray, tri: np.ndarray) -> list[tuple[float, float]] | None:
    edge_counts: dict[tuple[int, int], int] = {}
    for a, b, c in tri:
        for u, v in ((int(a), int(b)), (int(b), int(c)), (int(c), int(a))):
            if u > v:
                u, v = v, u
            edge_counts[(u, v)] = edge_counts.get((u, v), 0) + 1
    boundary_edges = [e for e, count in edge_counts.items() if count == 1]
    if not boundary_edges:
        return None

    adj: dict[int, list[int]] = {}
    for u, v in boundary_edges:
        adj.setdefault(u, []).append(v)
        adj.setdefault(v, []).append(u)

    unused = {tuple(sorted(e)) for e in boundary_edges}
    loops: list[list[int]] = []
    for start in sorted(adj):
        if not any(start in e for e in unused):
            continue
        loop = [start]
        prev = None
        cur = start
        for _ in range(len(boundary_edges) + 5):
            candidates: list[int] = []
            for nbr in adj.get(cur, []):
                edge = tuple(sorted((cur, nbr)))
                if edge in unused and nbr != prev:
                    candidates.append(nbr)
            if not candidates and prev is not None:
                for nbr in adj.get(cur, []):
                    edge = tuple(sorted((cur, nbr)))
                    if edge in unused:
                        candidates.append(nbr)
            if not candidates:
                break
            if prev is None or len(candidates) == 1:
                nxt = candidates[0]
            else:
                p_prev = pts[prev]
                p_cur = pts[cur]
                base = math.atan2(float(p_cur[1] - p_prev[1]), float(p_cur[0] - p_prev[0]))

                def turn_score(nbr: int) -> float:
                    p_next = pts[nbr]
                    ang = math.atan2(float(p_next[1] - p_cur[1]), float(p_next[0] - p_cur[0]))
                    return abs(((ang - base + math.pi) % (2.0 * math.pi)) - math.pi)

                nxt = min(candidates, key=turn_score)
            unused.discard(tuple(sorted((cur, nxt))))
            if nxt == start:
                loop.append(start)
                break
            loop.append(nxt)
            prev, cur = cur, nxt
        if len(loop) >= 3:
            loops.append(loop)

    best: list[tuple[float, float]] | None = None
    best_area = -1.0
    for loop in loops:
        loop_pts = [(float(pts[i][0]), float(pts[i][1])) for i in loop if 0 <= i < len(pts)]
        if len(loop_pts) < 3:
            continue
        area = abs(polygon_area(loop_pts + [loop_pts[0]]))
        if area > best_area:
            best_area = area
            best = loop_pts
    if best and best[0] != best[-1]:
        best.append(best[0])
    return best


def boundary_has_unreasonable_jump(points: list[tuple[float, float]]) -> bool:
    if len(points) < 6:
        return True
    segs = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points[:-1], points[1:])]
    good = [s for s in segs if math.isfinite(s) and s > 1e-9]
    if len(good) < 5:
        return True
    median = float(np.median(good))
    return bool(max(good) > max(5.0, 8.0 * median))


def bbox_center_x(points: list[tuple[float, float]]) -> float:
    xs = [float(x) for x, _y in points]
    return 0.5 * (min(xs) + max(xs))


def closed_result_matches_open_alignment(
    open_pts: list[tuple[float, float]],
    closed_pts: list[tuple[float, float]],
) -> bool:
    if len(open_pts) < 3 or len(closed_pts) < 3:
        return False
    open_xs = [float(x) for x, _y in open_pts]
    open_width = max(open_xs) - min(open_xs)
    max_center_shift = max(5.0, 0.15 * open_width)
    return abs(bbox_center_x(closed_pts) - bbox_center_x(open_pts)) <= max_center_shift


def deformed_boundary_from_frd(frd_path: Path) -> list[tuple[float, float]] | None:
    inp_path = frd_path.with_suffix(".inp")
    inp_mesh = read_lock_mesh_from_inp(inp_path) if inp_path.exists() else None
    if inp_mesh is not None:
        pts, tri = inp_mesh
        frd_disp = read_frd_displacements(frd_path)
        if not frd_disp:
            return None
        for nid, (ux, uy, _uz) in frd_disp.items():
            idx = int(nid) - 1
            if 0 <= idx < pts.shape[0]:
                pts[idx, 0] += float(ux)
                pts[idx, 1] += float(uy)
        boundary = ordered_boundary_from_tris(pts, tri)
        if boundary and not boundary_has_unreasonable_jump(boundary):
            return boundary

    try:
        import meshio
    except Exception:
        return None
    try:
        mesh = meshio.read(str(frd_path))
    except Exception:
        return None
    pts = np.asarray(mesh.points[:, :2], dtype=float)
    disp = None
    for key, arr in getattr(mesh, "point_data", {}).items():
        k = key.lower()
        if "disp" in k or k == "u" or k.startswith("u"):
            disp = np.asarray(arr, dtype=float)
            break
    if disp is not None:
        pts = pts + disp[:, :2]
    tri = extract_surface_tris(mesh)
    if tri is None:
        return None
    boundary = ordered_boundary_from_tris(pts, tri)
    if boundary and not boundary_has_unreasonable_jump(boundary):
        return boundary
    return None


def plot_overlay(
    frame_pts: list[tuple[float, float]],
    open_pts: list[tuple[float, float]] | None,
    closed_pts: list[tuple[float, float]] | None,
    out_png: Path,
    title: str,
) -> Path:
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(6, 5), dpi=160)
    if frame_pts:
        f = list(frame_pts)
        if f[0] != f[-1]:
            f.append(f[0])
        ax.plot([p[0] for p in f], [p[1] for p in f], color="black", linewidth=0.6, label="Rahmen")
    if open_pts:
        ax.plot([p[0] for p in open_pts], [p[1] for p in open_pts], "--", color="#1f77b4", linewidth=0.7, label="Schloss offen")
    if closed_pts:
        c = list(closed_pts)
        if c[0] != c[-1]:
            c.append(c[0])
        ax.plot([p[0] for p in c], [p[1] for p in c], color="#d62728", linewidth=0.7, label="Schloss FEM")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linestyle=":", linewidth=0.4)
    ax.legend(fontsize=8)
    ax.set_title(title)
    fig.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)
    return out_png


def find_ccx() -> str | None:
    env_path = os.environ.get("CCX_PATH")
    if env_path and Path(env_path).exists():
        return env_path

    for name in ("ccx", "ccx.exe", "ccx_2.22", "ccx_2.22.exe", "ccx_2.21", "ccx_2.21.exe", "ccx_2.20", "ccx_2.20.exe"):
        found = shutil.which(name)
        if found:
            return found
    for candidate in (
        PROJECT_ROOT / "env" / "bin" / "ccx",
        Path("/opt/homebrew/Caskroom/miniforge/base/bin/ccx"),
        Path("/opt/homebrew/bin/ccx"),
        Path("/usr/local/bin/ccx"),
        Path(r"C:\CalculiX\bin\ccx.exe"),
        Path(r"C:\CalculiX\ccx.exe"),
        Path(r"C:\Program Files\CalculiX\ccx.exe"),
        Path(r"C:\Program Files\CalculiX\bin\ccx.exe"),
        Path(r"C:\Program Files (x86)\CalculiX\ccx.exe"),
        Path(r"C:\Program Files (x86)\CalculiX\bin\ccx.exe"),
    ):
        if candidate.exists():
            return str(candidate)
    if os.name == "nt":
        for root_dir in (Path("C:/CalculiX"), Path("C:/Program Files/CalculiX"), Path("C:/Program Files (x86)/CalculiX")):
            if not root_dir.exists():
                continue
            try:
                matches = sorted(root_dir.rglob("ccx*.exe"))
            except Exception:
                matches = []
            if matches:
                return str(matches[0])
    return None


def tail_text(path: Path, lines: int = 35) -> str:
    try:
        with open(path, "r", encoding="utf-8", errors="ignore") as f:
            data = f.readlines()
        return "".join(data[-lines:]).strip()
    except Exception:
        return ""


def run_pipeline(
    txt_path: Path,
    frame_path: Path,
    out_root: Path,
    gap_mm: float = 1.5,
    run_fem: bool = True,
    angle_sign: int = 1,
    edge_bend_offset_mm: float = 14.0,
    edge_bend_angle_deg: float = -89.0,
    frame_rotation_deg: int = 0,
) -> dict[str, Path | None]:
    txt_path = txt_path.expanduser().resolve()
    frame_path = frame_path.expanduser().resolve()
    if not txt_path.exists():
        raise FileNotFoundError(txt_path)
    if not frame_path.exists():
        raise FileNotFoundError(frame_path)

    frame_rotation_deg = int(frame_rotation_deg) % 360
    if frame_rotation_deg not in (0, 90, 180, 270):
        raise ValueError("Rahmen-Drehung muss 0, 90, 180 oder 270 Grad sein.")

    rot_suffix = "" if frame_rotation_deg == 0 else f"_r{frame_rotation_deg}"
    run_name = safe_stem(f"{txt_path.stem}_{frame_path.stem}{rot_suffix}")
    out_dir = out_root.expanduser().resolve() / run_name
    fem_dir = out_dir / "fem"
    out_dir.mkdir(parents=True, exist_ok=True)
    fem_dir.mkdir(parents=True, exist_ok=True)

    copied_txt = out_dir / f"{txt_path.stem}.txt"
    copied_frame = out_dir / f"{frame_path.stem}_rahmen.dxf"
    shutil.copy2(txt_path, copied_txt)

    frame_pts = roc.load_frame_main_polyline(frame_path)
    if not frame_pts:
        raise RuntimeError("Rahmen-DXF konnte nicht gelesen werden.")
    frame_pts = rotate_points_quarter_turns(frame_pts, frame_rotation_deg // 90)
    write_frame_dxf(frame_pts, copied_frame)

    open_raw = build_open_polyline_from_txt(
        txt_path,
        angle_sign=angle_sign,
        edge_bend_offset_mm=edge_bend_offset_mm,
        edge_bend_angle_deg=edge_bend_angle_deg,
    )
    open_aligned = align_open_to_frame(open_raw, frame_pts, gap_mm=gap_mm)
    align_dx = open_aligned[0][0] - open_raw[0][0] if open_raw and open_aligned else 0.0
    align_dy = open_aligned[0][1] - open_raw[0][1] if open_raw and open_aligned else 0.0
    open_dxf = out_dir / f"{run_name}_offen_am_rahmen.dxf"
    open_neutral_dxf = fem_dir / f"{run_name}_offen_neutral.dxf"
    write_open_dxf(open_aligned, open_dxf)
    write_open_dxf(open_raw, open_neutral_dxf)

    open_png = out_dir / f"{run_name}_overlay_offen.png"
    plot_overlay(frame_pts, open_aligned, None, open_png, "TXT-Schloss offen am Rahmen")

    result: dict[str, Path | None] = {
        "out_dir": out_dir,
        "txt": copied_txt,
        "frame": copied_frame,
        "open_dxf": open_dxf,
        "open_png": open_png,
        "closed_dxf": None,
        "closed_png": None,
        "inp": None,
        "frd": None,
    }

    if not run_fem:
        return result

    ccx_path = find_ccx()
    if ccx_path is None:
        raise RuntimeError("CalculiX/ccx wurde nicht gefunden. Offene Dateien wurden gespeichert, FEM-Schliessung nicht gestartet.")
    ccx_dir = str(Path(ccx_path).parent)
    if ccx_dir not in os.environ.get("PATH", ""):
        os.environ["PATH"] = ccx_dir + os.pathsep + os.environ.get("PATH", "")
    os.environ["CCX_PATH"] = str(ccx_path)

    fem_mod = _import_module(FEMTEST_PATH, "txt_rahmen_femtest")
    safe_job = safe_stem(run_name[-48:])
    out_inp = fem_dir / f"fem_{safe_job}.inp"
    fem_mod.run_pipeline(
        frame_path=str(copied_frame),
        lock_path=str(open_neutral_dxf),
        out_inp=str(out_inp),
        mesh_h=0.5,
        offset=2.0,
        y_target_offset_mm=2.0,
        thickness=100.0,
        e_mpa=210000.0,
        uy_end=10.0,
        ux_end=5.0,
        enable_contact=False,
        fem_element_type="CPS3",
        run_ccx=True,
    )
    frd_path = out_inp.with_suffix(".frd")
    result["inp"] = out_inp
    result["frd"] = frd_path if frd_path.exists() else None
    if not frd_path.exists() or frd_path.stat().st_size < 100:
        details = []
        for ext in (".sta", ".dat", ".msg", ".cvg"):
            p = out_inp.with_suffix(ext)
            if p.exists():
                tail = tail_text(p)
                if tail:
                    details.append(f"--- {p.name} ---\n{tail}")
        spooles = out_inp.parent / "spooles.out"
        if spooles.exists():
            tail = tail_text(spooles)
            if tail:
                details.append(f"--- {spooles.name} ---\n{tail}")
        suffix = "\n\n" + "\n\n".join(details) if details else ""
        raise RuntimeError(f"FEM wurde gestartet, aber keine gueltige FRD erzeugt: {frd_path}{suffix}")

    closed_neutral_pts = deformed_boundary_from_frd(frd_path)
    closed_pts = translate_points(closed_neutral_pts, align_dx, align_dy) if closed_neutral_pts else None
    if not closed_pts:
        raise RuntimeError("FEM-Ergebnis konnte nicht als geschlossene Kontur gelesen werden.")
    if not closed_result_matches_open_alignment(open_aligned, closed_pts):
        raise RuntimeError("FEM-Ergebnis ist seitlich aus der Schloss-Ausrichtung gelaufen und wurde verworfen.")
    closed_dxf = out_dir / f"{run_name}_geschlossen_fem.dxf"
    write_closed_dxf(closed_pts, closed_dxf)
    closed_png = out_dir / f"{run_name}_overlay_geschlossen.png"
    plot_overlay(frame_pts, open_aligned, closed_pts, closed_png, "FEM geschlossen am Rahmen")
    result["closed_dxf"] = closed_dxf
    result["closed_png"] = closed_png
    return result


def result_to_jsonable(result: dict[str, Path | None]) -> dict[str, str | None]:
    out: dict[str, str | None] = {}
    for key, value in result.items():
        out[key] = str(value) if value is not None else None
    return out


def result_from_jsonable(data: dict) -> dict[str, Path | None]:
    out: dict[str, Path | None] = {}
    for key, value in data.items():
        out[key] = Path(value) if value else None
    return out


def write_batch_report(rows: list[dict], out_root: Path) -> Path:
    out_root.mkdir(parents=True, exist_ok=True)
    columns = [
        "key",
        "txt_original",
        "frame_original",
        "rotation_deg",
        "output_dir",
        "txt_copy",
        "frame_rotated_dxf",
        "open_dxf",
        "closed_dxf",
        "open_png",
        "closed_png",
        "inp",
        "frd",
        "status",
        "error",
    ]
    xlsx_path = out_root / "paar_report.xlsx"
    csv_path = out_root / "paar_report.csv"
    normalized = [{col: str(row.get(col) or "") for col in columns} for row in rows]
    try:
        import pandas as pd

        pd.DataFrame(normalized, columns=columns).to_excel(xlsx_path, index=False)
        return xlsx_path
    except Exception:
        with open(csv_path, "w", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=columns, delimiter=";")
            writer.writeheader()
            writer.writerows(normalized)
        return csv_path


def write_export_report(rows: list[dict], export_root: Path) -> Path:
    export_root.mkdir(parents=True, exist_ok=True)
    columns = [
        "key",
        "rotation_deg",
        "rahmen_breite_mm",
        "rahmen_hoehe_mm",
        "rahmen_seitenverhaeltnis",
        "rahmen_umfang_mm",
        "pair_dir",
        "txt",
        "combined_dxf",
        "frame_dxf",
        "open_dxf",
        "closed_dxf",
        "overlay_png",
        "fem_inp",
        "fem_frd",
        "logic_dir",
        "source_result_dir",
        "source_txt",
        "source_frame",
    ]
    xlsx_path = export_root / "paar_export_report.xlsx"
    csv_path = export_root / "paar_export_report.csv"

    def cell(row: dict, col: str) -> str:
        metrics = row.get("rahmen") if isinstance(row.get("rahmen"), dict) else {}
        metric_map = {
            "rahmen_breite_mm": "breite_mm",
            "rahmen_hoehe_mm": "hoehe_mm",
            "rahmen_seitenverhaeltnis": "seitenverhaeltnis",
            "rahmen_umfang_mm": "umfang_mm",
        }
        if col in metric_map:
            value = metrics.get(metric_map[col], "")
        else:
            value = row.get(col, "")
        if isinstance(value, float):
            return f"{value:.6g}"
        return str(value or "")

    normalized = [{col: cell(row, col) for col in columns} for row in rows]
    try:
        import pandas as pd

        pd.DataFrame(normalized, columns=columns).to_excel(xlsx_path, index=False)
        return xlsx_path
    except Exception:
        with open(csv_path, "w", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=columns, delimiter=";")
            writer.writeheader()
            writer.writerows(normalized)
        return csv_path


def frame_metrics_from_dxf(path: Path) -> dict[str, float]:
    pts, closed = read_main_polyline_from_dxf(path)
    if not pts:
        raise ValueError(f"Rahmen-DXF hat keine Punkte: {path}")
    xs = [float(x) for x, _y in pts]
    ys = [float(y) for _x, y in pts]
    width = max(xs) - min(xs)
    height = max(ys) - min(ys)
    return {
        "breite_mm": float(width),
        "hoehe_mm": float(height),
        "seitenverhaeltnis": float(width / height) if abs(height) > 1e-9 else float("inf"),
        "umfang_mm": float(polyline_length(pts, closed=closed)),
    }


def write_export_index(rows: list[dict], export_root: Path) -> Path:
    export_root.mkdir(parents=True, exist_ok=True)
    projects = []
    for row in rows:
        key = str(row.get("key") or "").strip()
        if not key:
            continue
        pair_dir = Path(row.get("pair_dir") or "").expanduser()
        if not pair_dir.exists():
            continue
        frame_dxf = Path(row.get("frame_dxf") or "")
        open_dxf = Path(row.get("open_dxf") or "")
        closed_dxf = Path(row.get("closed_dxf") or "")
        txt = Path(row.get("txt") or "")
        overlay_png = Path(row.get("overlay_png") or "")
        fem_inp = Path(row.get("fem_inp") or "")
        fem_frd = Path(row.get("fem_frd") or "")
        logic_dir = Path(row.get("logic_dir") or "")
        metrics = row.get("rahmen") if isinstance(row.get("rahmen"), dict) else {}
        projects.append(
            {
                "name": f"kattfix_{key}",
                "key": key,
                "path": str(pair_dir.resolve()),
                "rotation_deg": row.get("rotation_deg", 0),
                "rahmen": metrics,
                "dateien": {
                    "rahmen": frame_dxf.name,
                    "frame_aligned": frame_dxf.name,
                    "geschlossen_dxf": closed_dxf.name,
                    "offenes_schloss": open_dxf.name,
                    "fertigungs_txt": txt.name,
                    "open_overlay": overlay_png.name,
                    "fem_inp": fem_inp.name if fem_inp.exists() else "",
                    "fem_frd": fem_frd.name if fem_frd.exists() else "",
                    "fem_logik": logic_dir.name if logic_dir.exists() else "",
                },
            }
        )
    payload = {
        "format": "txt_rahmen_fem_export_index",
        "version": 1,
        "projects": projects,
    }
    index_path = export_root / "paar_export_index.json"
    index_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    return index_path


def scan_export_rows(export_root: Path) -> list[dict]:
    rows: list[dict] = []
    if not export_root.exists():
        return rows
    for pair_dir in sorted(p for p in export_root.glob("kattfix_*") if p.is_dir()):
        m = re.fullmatch(r"kattfix_(\d+)", pair_dir.name)
        if not m:
            continue
        key = m.group(1)
        prefix = f"kattfix_{key}"
        txt = pair_dir / f"{key}.txt"
        frame_dxf = pair_dir / f"{prefix}_rahmen.dxf"
        open_dxf = pair_dir / f"{prefix}_offen.dxf"
        closed_dxf = pair_dir / f"{prefix}_geschlossen.dxf"
        combined_dxf = pair_dir / f"{prefix}_kombi.dxf"
        overlay_png = pair_dir / f"{prefix}_overlay.png"
        fem_inp = pair_dir / f"{prefix}_fem.inp"
        fem_frd = pair_dir / f"{prefix}_fem.frd"
        logic_dir = pair_dir / "_logik"
        if not frame_dxf.exists() or not closed_dxf.exists():
            continue
        try:
            metrics = frame_metrics_from_dxf(frame_dxf)
        except Exception:
            metrics = {}
        rows.append(
            {
                "key": key,
                "rotation_deg": "",
                "rahmen": metrics,
                "pair_dir": pair_dir,
                "txt": txt if txt.exists() else "",
                "combined_dxf": combined_dxf if combined_dxf.exists() else "",
                "frame_dxf": frame_dxf,
                "open_dxf": open_dxf if open_dxf.exists() else "",
                "closed_dxf": closed_dxf,
                "overlay_png": overlay_png if overlay_png.exists() else "",
                "fem_inp": fem_inp if fem_inp.exists() else "",
                "fem_frd": fem_frd if fem_frd.exists() else "",
                "logic_dir": logic_dir if logic_dir.exists() else "",
                "source_result_dir": "",
                "source_txt": "",
                "source_frame": "",
            }
        )
    return rows


def copy_export_logic(export_root: Path) -> Path:
    logic_dir = export_root / "_logik"
    logic_dir.mkdir(parents=True, exist_ok=True)
    for src in (
        Path(__file__).resolve(),
        FEMTEST_PATH,
        SCRIPT_DIR / "Rahmen_offen_geschlossen.py",
        SCRIPT_DIR / "Fertigungsdatei_erstellen.py",
    ):
        if src.exists():
            shutil.copy2(src, logic_dir / src.name)
    return logic_dir


def write_pair_logic_manifest(pair: dict, result: dict, logic_dir: Path) -> Path:
    logic_dir.mkdir(parents=True, exist_ok=True)
    payload = {
        "format": "txt_rahmen_fem_logic_manifest",
        "version": 1,
        "key": str(pair.get("key") or ""),
        "rotation_deg": int(pair.get("rotation_deg") or 0),
        "fem_pipeline": str(FEMTEST_PATH.resolve()),
        "gui_pipeline": str(Path(__file__).resolve()),
        "result_files": {k: str(v) for k, v in result.items() if v},
        "notes": [
            "Schloss wird aus TXT erzeugt.",
            "FEM-Schliessung nutzt die gespeicherte tests/femtest.py Logik.",
            "Export-Rahmen ist die vom Nutzer gedrehte DXF-Version.",
        ],
    }
    manifest = logic_dir / "fem_logik_manifest.json"
    manifest.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    return manifest


def rotated_frame_points_for_pair(pair: dict, fallback_frame: Path | None = None) -> list[tuple[float, float]]:
    frame_src = Path(pair.get("frame") or fallback_frame or "").expanduser()
    if not frame_src.exists():
        raise FileNotFoundError(f"Rahmen-DXF fehlt fuer Export: {frame_src}")
    frame_pts = roc.load_frame_main_polyline(frame_src)
    if not frame_pts:
        raise RuntimeError(f"Rahmen-DXF konnte nicht gelesen werden: {frame_src}")
    rotation_deg = int(pair.get("rotation_deg") or 0) % 360
    if rotation_deg not in (0, 90, 180, 270):
        raise ValueError("Rahmen-Drehung muss 0, 90, 180 oder 270 Grad sein.")
    return rotate_points_quarter_turns(frame_pts, rotation_deg // 90)


def realign_lock_points_to_frame(
    open_pts: list[tuple[float, float]],
    closed_pts: list[tuple[float, float]] | None,
    frame_pts: list[tuple[float, float]],
    gap_mm: float,
) -> tuple[list[tuple[float, float]], list[tuple[float, float]] | None]:
    open_aligned = align_open_to_frame(open_pts, frame_pts, gap_mm=gap_mm)
    dx = open_aligned[0][0] - open_pts[0][0] if open_pts and open_aligned else 0.0
    dy = open_aligned[0][1] - open_pts[0][1] if open_pts and open_aligned else 0.0
    closed_aligned = translate_points(closed_pts, dx, dy) if closed_pts else None
    return open_aligned, closed_aligned


def export_pair_files(pair: dict, export_root: Path) -> dict:
    result = pair.get("result")
    if not isinstance(result, dict):
        raise ValueError("Paar hat noch kein Ergebnis.")

    key = str(pair.get("key") or "").strip()
    if not key:
        raise ValueError("Paar-Key fehlt.")
    prefix = f"kattfix_{key}"
    pair_dir = export_root / prefix
    pair_dir.mkdir(parents=True, exist_ok=True)

    txt_src = Path(result.get("txt") or pair.get("txt"))
    frame_src = Path(result.get("frame") or "")
    open_src = Path(result.get("open_dxf") or "")
    closed_src = Path(result.get("closed_dxf") or "")
    inp_src = Path(result.get("inp") or "")
    frd_src = Path(result.get("frd") or "")
    required = [txt_src, open_src, closed_src]
    missing = [str(p) for p in required if not p.exists()]
    if missing:
        raise FileNotFoundError("Export-Dateien fehlen:\n" + "\n".join(missing))

    txt_out = pair_dir / f"{key}.txt"
    frame_out = pair_dir / f"{prefix}_rahmen.dxf"
    open_out = pair_dir / f"{prefix}_offen.dxf"
    closed_out = pair_dir / f"{prefix}_geschlossen.dxf"
    combined_out = pair_dir / f"{prefix}_kombi.dxf"
    png_out = pair_dir / f"{prefix}_overlay.png"
    inp_out = pair_dir / f"{prefix}_fem.inp"
    frd_out = pair_dir / f"{prefix}_fem.frd"

    shutil.copy2(txt_src, txt_out)
    frame_pts = rotated_frame_points_for_pair(pair, frame_src)
    write_frame_dxf(frame_pts, frame_out)
    open_pts, _open_closed = read_main_polyline_from_dxf(open_src)
    closed_pts, _closed_closed = read_main_polyline_from_dxf(closed_src)
    open_pts, closed_pts = realign_lock_points_to_frame(
        open_pts,
        closed_pts,
        frame_pts,
        float(pair.get("gap_mm", 1.5) or 1.5),
    )
    write_open_dxf(open_pts, open_out)
    if not closed_pts:
        raise RuntimeError("Geschlossenes Schloss konnte fuer Export nicht neu angelegt werden.")
    write_closed_dxf(closed_pts, closed_out)
    plot_overlay(frame_pts, open_pts, closed_pts, png_out, "Export: FEM geschlossen am gedrehten Rahmen")
    if inp_src.is_file():
        shutil.copy2(inp_src, inp_out)
    if frd_src.is_file():
        shutil.copy2(frd_src, frd_out)
    write_combined_pair_dxf(frame_out, open_out, closed_out, combined_out)
    copy_export_logic(export_root)
    logic_dir = copy_export_logic(pair_dir)
    write_pair_logic_manifest(pair, result, logic_dir)
    metrics = frame_metrics_from_dxf(frame_out)

    return {
        "key": key,
        "rotation_deg": pair.get("rotation_deg", 0),
        "rahmen": metrics,
        "pair_dir": pair_dir,
        "txt": txt_out,
        "combined_dxf": combined_out,
        "frame_dxf": frame_out,
        "open_dxf": open_out,
        "closed_dxf": closed_out,
        "overlay_png": png_out,
        "fem_inp": inp_out if inp_out.exists() else "",
        "fem_frd": frd_out if frd_out.exists() else "",
        "logic_dir": logic_dir,
        "source_result_dir": result.get("out_dir"),
        "source_txt": pair.get("txt"),
        "source_frame": pair.get("frame"),
    }


def run_pipeline_subprocess(
    txt: Path,
    frame: Path,
    out: Path,
    gap: float,
    sign: int,
    edge_offset: float,
    edge_angle: float,
    run_fem_flag: bool,
    frame_rotation_deg: int,
) -> dict[str, Path | None]:
    cmd = [
        sys.executable,
        str(Path(__file__).resolve()),
        "--run",
        str(txt),
        str(frame),
        str(out),
        "--gap",
        str(gap),
        "--sign",
        str(sign),
        "--edge-offset",
        str(edge_offset),
        "--edge-angle",
        str(edge_angle),
        "--frame-rotation",
        str(frame_rotation_deg),
        "--json",
    ]
    if not run_fem_flag:
        cmd.append("--no-fem")

    env = os.environ.copy()
    env.setdefault("MPLCONFIGDIR", str(Path("/private/tmp") / "matplotlib-codex"))
    proc = subprocess.run(cmd, cwd=str(PROJECT_ROOT), text=True, capture_output=True, env=env)
    marker = "RESULT_JSON:"
    for line in reversed((proc.stdout or "").splitlines()):
        if line.startswith(marker):
            return result_from_jsonable(json.loads(line[len(marker):]))

    tail = "\n".join(((proc.stdout or "") + "\n" + (proc.stderr or "")).splitlines()[-80:])
    if proc.returncode != 0:
        raise RuntimeError(f"Unterprozess fehlgeschlagen (Code {proc.returncode}).\n{tail}")
    raise RuntimeError(f"Unterprozess hat kein Ergebnis geliefert.\n{tail}")


class App:
    def __init__(self, root: Tk):
        self.root = root
        self.root.title("TXT + Rahmen -> Schloss am Rahmen -> FEM")
        self.txt_var = StringVar()
        self.frame_var = StringVar()
        self.txt_dir_var = StringVar(value=str(DEFAULT_TXT_DIR))
        self.frame_dir_var = StringVar(value=str(DEFAULT_FRAME_DIR))
        self.out_var = StringVar(value=str(DEFAULT_OUT_ROOT))
        self.gap_var = StringVar(value="1.5")
        self.edge_offset_var = StringVar(value="14.0")
        self.edge_angle_var = StringVar(value="-89.0")
        self.run_fem_var = BooleanVar(value=True)
        self.sign_var = StringVar(value="normal")
        self.frame_rotation_var = StringVar(value="0")
        self.progress_var = StringVar(value="Bereit")
        self.preview_image: Path | None = None
        self.pairs: list[dict] = []
        self.current_pair_index: int | None = None
        self.batch_rows: list[dict] = []
        self.export_rows: list[dict] = []
        self.batch_busy = False
        self._suppress_pair_select = False

        self.fig, self.ax = plt.subplots(figsize=(6, 4), dpi=100)
        self.canvas = None
        self._build()

    def _build(self):
        outer = ttk.Frame(self.root, padding=10)
        outer.pack(fill=BOTH, expand=True)

        form = ttk.Frame(outer)
        form.pack(fill=X)
        self._path_row(form, "TXT", self.txt_var, self.pick_txt)
        self._path_row(form, "Rahmen", self.frame_var, self.pick_frame)
        self._path_row(form, "Ausgabe", self.out_var, self.pick_out_dir)
        self._path_row(form, "TXT-Ordner", self.txt_dir_var, self.pick_txt_dir)
        self._path_row(form, "Rahmenord.", self.frame_dir_var, self.pick_frame_dir)

        opts = ttk.Frame(outer)
        opts.pack(fill=X, pady=(8, 4))
        ttk.Label(opts, text="Abstand mm").pack(side=LEFT)
        ttk.Entry(opts, textvariable=self.gap_var, width=8).pack(side=LEFT, padx=(6, 14))
        ttk.Label(opts, text="Rand mm").pack(side=LEFT)
        ttk.Entry(opts, textvariable=self.edge_offset_var, width=7).pack(side=LEFT, padx=(6, 10))
        ttk.Label(opts, text="Randwinkel").pack(side=LEFT)
        ttk.Entry(opts, textvariable=self.edge_angle_var, width=7).pack(side=LEFT, padx=(6, 14))
        ttk.Checkbutton(opts, text="normale FEM/CalculiX schliessen", variable=self.run_fem_var).pack(side=LEFT)
        ttk.Label(opts, text="Biegemuster").pack(side=LEFT, padx=(14, 6))
        ttk.Combobox(opts, textvariable=self.sign_var, values=("normal", "gespiegelt"), width=10, state="readonly").pack(side=LEFT)

        rot = ttk.Frame(outer)
        rot.pack(fill=X, pady=(0, 4))
        ttk.Label(rot, text="Rahmen drehen").pack(side=LEFT)
        for deg in (0, 90, 180, 270):
            ttk.Button(rot, text=f"{deg}°", width=6, command=lambda d=deg: self.set_frame_rotation(d)).pack(side=LEFT, padx=(6, 0))
        ttk.Label(rot, textvariable=self.frame_rotation_var, width=5).pack(side=LEFT, padx=(8, 0))

        actions = ttk.Frame(outer)
        actions.pack(fill=X, pady=(4, 8))
        ttk.Button(actions, text="Vorschau offen", command=self.preview_open).pack(side=LEFT)
        ttk.Button(actions, text="Erzeugen", command=self.start_run).pack(side=LEFT, padx=6)

        batch_actions = ttk.Frame(outer)
        batch_actions.pack(fill=X, pady=(0, 8))
        ttk.Button(batch_actions, text="Paare suchen", command=self.scan_pairs).pack(side=LEFT)
        ttk.Button(batch_actions, text="Paar laden", command=self.load_selected_pair).pack(side=LEFT, padx=6)
        ttk.Button(batch_actions, text="Paar erzeugen", command=self.process_current_pair).pack(side=LEFT)
        ttk.Button(batch_actions, text="Nächstes Paar", command=self.next_pair).pack(side=LEFT, padx=6)
        ttk.Button(batch_actions, text="Paar speichern", command=self.save_current_pair_export).pack(side=LEFT)
        ttk.Button(batch_actions, text="Alle Schlösser schließen", command=self.process_all_pairs).pack(side=LEFT)
        ttk.Button(batch_actions, text="Review starten", command=self.start_review).pack(side=LEFT, padx=6)
        ttk.Label(batch_actions, textvariable=self.progress_var).pack(side=LEFT, padx=(12, 0))

        self.pair_tree = ttk.Treeview(
            outer,
            columns=("key", "status", "rotation", "txt", "frame"),
            show="headings",
            height=6,
        )
        for col, width in [("key", 55), ("status", 85), ("rotation", 70), ("txt", 160), ("frame", 300)]:
            self.pair_tree.heading(col, text=col)
            self.pair_tree.column(col, width=width, anchor="w")
        self.pair_tree.pack(fill=X, pady=(0, 8))
        self.pair_tree.bind("<Double-1>", self.on_pair_selected)

        self.canvas = FigureCanvasTkAgg(self.fig, master=outer)
        self.canvas.get_tk_widget().pack(fill=BOTH, expand=True)

        log_frame = ttk.Frame(outer)
        log_frame.pack(fill=BOTH, expand=False, pady=(8, 0))
        self.log = ttk.Treeview(log_frame, columns=("msg",), show="", height=6)
        self.log.column("msg", anchor="w", width=820)
        self.log.pack(side=LEFT, fill=BOTH, expand=True)
        scroll = ttk.Scrollbar(log_frame, orient="vertical", command=self.log.yview)
        scroll.pack(side=RIGHT, fill="y")
        self.log.configure(yscrollcommand=scroll.set)

    def _path_row(self, parent, label: str, var: StringVar, command):
        row = ttk.Frame(parent)
        row.pack(fill=X, pady=2)
        ttk.Label(row, text=label, width=9).pack(side=LEFT)
        ttk.Entry(row, textvariable=var).pack(side=LEFT, fill=X, expand=True, padx=6)
        ttk.Button(row, text="Wählen", command=command).pack(side=RIGHT)

    def add_log(self, msg: str):
        self.log.insert("", END, values=(msg,))
        self.log.yview_moveto(1.0)
        self.root.update_idletasks()

    def set_frame_rotation(self, deg: int):
        self.frame_rotation_var.set(str(int(deg) % 360))
        self.add_log(f"Rahmen-Drehung: {int(deg) % 360}°")
        if self.current_pair_index is not None and 0 <= self.current_pair_index < len(self.pairs):
            pair = self.pairs[self.current_pair_index]
            pair["rotation_deg"] = int(deg) % 360
            self.refresh_pair_tree()
            if pair.get("result") is not None:
                self.show_pair_result(pair)
        try:
            if self.txt_var.get() and self.frame_var.get():
                if self.current_pair_index is None or not isinstance(self.pairs[self.current_pair_index].get("result"), dict):
                    self.preview_open()
        except Exception:
            pass

    def pick_txt(self):
        path = filedialog.askopenfilename(
            title="Fertigungs-TXT wählen",
            initialdir=str(DEFAULT_TXT_DIR if DEFAULT_TXT_DIR.exists() else PROJECT_ROOT),
            filetypes=[("TXT", "*.txt"), ("Alle Dateien", "*.*")],
        )
        if path:
            self.txt_var.set(path)

    def pick_frame(self):
        path = filedialog.askopenfilename(
            title="Rahmen-DXF wählen",
            initialdir=str(DEFAULT_FRAME_DIR if DEFAULT_FRAME_DIR.exists() else PROJECT_ROOT),
            filetypes=[("DXF", "*.dxf"), ("Alle Dateien", "*.*")],
        )
        if path:
            self.frame_var.set(path)

    def pick_txt_dir(self):
        path = filedialog.askdirectory(
            title="TXT-Ordner wählen",
            initialdir=str(DEFAULT_TXT_DIR if DEFAULT_TXT_DIR.exists() else PROJECT_ROOT),
        )
        if path:
            self.txt_dir_var.set(path)

    def pick_frame_dir(self):
        path = filedialog.askdirectory(
            title="Rahmen-Ordner wählen",
            initialdir=str(DEFAULT_FRAME_DIR if DEFAULT_FRAME_DIR.exists() else PROJECT_ROOT),
        )
        if path:
            self.frame_dir_var.set(path)

    def pick_out_dir(self):
        path = filedialog.askdirectory(
            title="Ausgabeordner wählen",
            initialdir=str(DEFAULT_OUT_ROOT.parent if DEFAULT_OUT_ROOT.parent.exists() else PROJECT_ROOT),
        )
        if path:
            self.out_var.set(path)

    def scan_pairs(self):
        txt_dir = Path(self.txt_dir_var.get()).expanduser()
        frame_dir = Path(self.frame_dir_var.get()).expanduser()
        if not txt_dir.exists() or not txt_dir.is_dir():
            messagebox.showerror("Fehler", f"TXT-Ordner fehlt: {txt_dir}")
            return
        if not frame_dir.exists() or not frame_dir.is_dir():
            messagebox.showerror("Fehler", f"Rahmen-Ordner fehlt: {frame_dir}")
            return
        self.pairs, warnings = find_matching_pairs(txt_dir, frame_dir)
        self.current_pair_index = 0 if self.pairs else None
        self.batch_rows = []
        self.refresh_pair_tree()
        self.add_log(f"Paare gefunden: {len(self.pairs)}")
        self.progress_var.set(f"{len(self.pairs)} Paare gefunden")
        for warning in warnings[:20]:
            self.add_log(f"Hinweis: {warning}")
        if len(warnings) > 20:
            self.add_log(f"Hinweis: {len(warnings) - 20} weitere Meldungen ausgelassen.")
        if self.pairs:
            pair = self.pairs[0]
            self.txt_var.set(str(pair["txt"]))
            self.frame_var.set(str(pair["frame"]))
            self.frame_rotation_var.set(str(pair.get("rotation_deg", 0)))
            self.add_log("Erstes Paar geladen. Vorschau bei Bedarf mit 'Vorschau offen'.")
        self.add_log("Paare suchen liest nur Dateinamen. Es wird dabei nichts gebogen.")

    def refresh_pair_tree(self):
        self._suppress_pair_select = True
        for item in self.pair_tree.get_children():
            self.pair_tree.delete(item)
        for idx, pair in enumerate(self.pairs):
            self.pair_tree.insert(
                "",
                END,
                iid=str(idx),
                values=(
                    pair["key"],
                    pair.get("status", "offen"),
                    pair.get("rotation_deg", 0),
                    Path(pair["txt"]).name,
                    Path(pair["frame"]).name,
                ),
            )
        if self.current_pair_index is not None and 0 <= self.current_pair_index < len(self.pairs):
            self.pair_tree.see(str(self.current_pair_index))
        self._suppress_pair_select = False

    def on_pair_selected(self, _event=None):
        if self._suppress_pair_select:
            return
        self.load_selected_pair()

    def load_selected_pair(self):
        selection = self.pair_tree.selection()
        if not selection:
            return
        self.load_pair(int(selection[0]))

    def load_pair(self, idx: int):
        if idx < 0 or idx >= len(self.pairs):
            return
        self.current_pair_index = idx
        pair = self.pairs[idx]
        self.txt_var.set(str(pair["txt"]))
        self.frame_var.set(str(pair["frame"]))
        self.frame_rotation_var.set(str(pair.get("rotation_deg", 0)))
        self.refresh_pair_tree()
        self.add_log(f"Paar geladen: {pair['key']} ({idx + 1}/{len(self.pairs)})")
        self.show_pair_result(pair)

    def next_pair(self):
        if self.current_pair_index is None:
            return
        nxt = self.current_pair_index + 1
        if nxt >= len(self.pairs):
            self.add_log("Kein weiteres Paar.")
            self.progress_var.set("Review fertig")
            return
        self.load_pair(nxt)
        pair = self.pairs[nxt]
        self.progress_var.set(f"Review {nxt + 1}/{len(self.pairs)}: {pair['key']}")

    def start_review(self):
        if not self.pairs:
            messagebox.showerror("Fehler", "Keine Paare gefunden.")
            return
        for idx, pair in enumerate(self.pairs):
            if pair.get("result") is not None:
                self.load_pair(idx)
                self.progress_var.set(f"Review {idx + 1}/{len(self.pairs)}: {pair['key']}")
                return
        messagebox.showinfo("Review", "Noch keine fertigen Paare vorhanden. Erst 'Alle Schlösser schließen' starten.")

    def show_pair_result(self, pair: dict):
        result = pair.get("result")
        if not isinstance(result, dict):
            return
        try:
            frame_pts = rotated_frame_points_for_pair(pair, Path(result.get("frame") or ""))
            open_dxf = Path(result.get("open_dxf") or "")
            closed_dxf = Path(result.get("closed_dxf") or "")
            open_pts = read_main_polyline_from_dxf(open_dxf)[0] if open_dxf.exists() else None
            closed_pts = read_main_polyline_from_dxf(closed_dxf)[0] if closed_dxf.exists() else None
            if open_pts:
                open_pts, closed_pts = realign_lock_points_to_frame(
                    open_pts,
                    closed_pts,
                    frame_pts,
                    float((self.gap_var.get() or "1.5").replace(",", ".")),
                )
            self.ax.clear()
            f = list(frame_pts)
            if f and f[0] != f[-1]:
                f.append(f[0])
            if f:
                self.ax.plot([p[0] for p in f], [p[1] for p in f], color="black", linewidth=0.7, label="Rahmen")
            if open_pts:
                self.ax.plot([p[0] for p in open_pts], [p[1] for p in open_pts], "--", color="#1f77b4", linewidth=0.8, label="Schloss offen")
            if closed_pts:
                c = list(closed_pts)
                if c and c[0] != c[-1]:
                    c.append(c[0])
                self.ax.plot([p[0] for p in c], [p[1] for p in c], color="#d62728", linewidth=0.8, label="Schloss FEM")
            self.ax.set_aspect("equal", adjustable="box")
            self.ax.grid(True, linestyle=":", linewidth=0.4)
            self.ax.legend(fontsize=8)
            self.ax.set_title("Review: FEM geschlossen am gedrehten Rahmen")
            self.fig.tight_layout()
            self.canvas.draw_idle()
        except Exception as e:
            self.add_log(f"Review konnte nicht neu gezeichnet werden: {e}")
            png = result.get("closed_png") or result.get("open_png")
            if png and Path(png).exists():
                self.show_png(Path(png))

    def show_png(self, png: Path):
        try:
            img = plt.imread(str(png))
            self.ax.clear()
            self.ax.imshow(img)
            self.ax.axis("off")
            self.fig.tight_layout()
            self.canvas.draw_idle()
        except Exception as e:
            self.add_log(f"Bild konnte nicht angezeigt werden: {e}")

    def _report_row_from_result(
        self,
        pair: dict,
        result: dict[str, Path | None] | None,
        status: str,
        error: str = "",
    ) -> dict:
        result = result or {}
        return {
            "key": pair.get("key"),
            "txt_original": pair.get("txt"),
            "frame_original": pair.get("frame"),
            "rotation_deg": pair.get("rotation_deg", 0),
            "output_dir": result.get("out_dir"),
            "txt_copy": result.get("txt"),
            "frame_rotated_dxf": result.get("frame"),
            "open_dxf": result.get("open_dxf"),
            "closed_dxf": result.get("closed_dxf"),
            "open_png": result.get("open_png"),
            "closed_png": result.get("closed_png"),
            "inp": result.get("inp"),
            "frd": result.get("frd"),
            "status": status,
            "error": error,
        }

    def _upsert_report_row(self, row: dict):
        key = str(row.get("key") or "")
        frame = str(row.get("frame_original") or "")
        self.batch_rows = [
            old for old in self.batch_rows
            if not (str(old.get("key") or "") == key and str(old.get("frame_original") or "") == frame)
        ]
        self.batch_rows.append(row)
        report = write_batch_report(self.batch_rows, Path(self.out_var.get()).expanduser())
        self.add_log(f"Report aktualisiert: {report}")

    def _upsert_export_row(self, row: dict):
        key = str(row.get("key") or "")
        known_rows = scan_export_rows(DEFAULT_EXPORT_ROOT)
        by_key = {str(old.get("key") or ""): old for old in known_rows}
        for old in self.export_rows:
            old_key = str(old.get("key") or "")
            if old_key:
                by_key[old_key] = old
        if key:
            by_key[key] = row
        self.export_rows = list(by_key.values())
        report = write_export_report(self.export_rows, DEFAULT_EXPORT_ROOT)
        index = write_export_index(self.export_rows, DEFAULT_EXPORT_ROOT)
        self.add_log(f"Export-Report aktualisiert: {report}")
        self.add_log(f"Export-Index aktualisiert: {index}")

    def save_current_pair_export(self):
        if self.current_pair_index is None or not self.pairs:
            messagebox.showerror("Fehler", "Kein Paar geladen.")
            return
        pair = self.pairs[self.current_pair_index]
        if not isinstance(pair.get("result"), dict):
            messagebox.showerror("Fehler", "Dieses Paar hat noch kein Ergebnis. Erst 'Paar erzeugen' oder Batch laufen lassen.")
            return
        try:
            pair["rotation_deg"] = int(float(self.frame_rotation_var.get() or "0")) % 360
            pair["gap_mm"] = float((self.gap_var.get() or "1.5").replace(",", "."))
            row = export_pair_files(pair, DEFAULT_EXPORT_ROOT)
            self._upsert_export_row(row)
            self.progress_var.set(f"Paar gespeichert: {pair['key']}")
            self.add_log(f"Paar gespeichert: {row.get('pair_dir')}")
        except Exception as e:
            messagebox.showerror("Export Fehler", str(e))
            self.add_log(f"Export Fehler: {e}")

    def process_current_pair(self):
        if self.current_pair_index is None or not self.pairs:
            messagebox.showerror("Fehler", "Kein Paar geladen.")
            return
        if self.batch_busy:
            messagebox.showinfo("Läuft", "Es läuft bereits eine Verarbeitung.")
            return
        idx = self.current_pair_index
        pair = self.pairs[idx]
        pair["rotation_deg"] = int(float(self.frame_rotation_var.get() or "0")) % 360
        try:
            options = self._batch_options()
        except Exception as e:
            messagebox.showerror("Fehler", str(e))
            return
        self.batch_busy = True
        pair["gap_mm"] = options["gap"]
        pair["status"] = "läuft"
        self.refresh_pair_tree()
        self.progress_var.set(f"FEM {idx + 1}/{len(self.pairs)}: {pair['key']}")
        self.add_log(f"Erzeuge Paar {pair['key']} mit Drehung {pair['rotation_deg']}°")
        thread = threading.Thread(target=self._process_pair_worker, args=(idx, options), daemon=True)
        thread.start()

    def _batch_options(self) -> dict:
        out = Path(self.out_var.get()).expanduser()
        gap = float((self.gap_var.get() or "1.5").replace(",", "."))
        edge_offset = float((self.edge_offset_var.get() or "14.0").replace(",", "."))
        edge_angle = float((self.edge_angle_var.get() or "-89.0").replace(",", "."))
        sign = -1 if self.sign_var.get() == "gespiegelt" else 1
        run_fem_flag = bool(self.run_fem_var.get())
        return {
            "out": out,
            "gap": gap,
            "sign": sign,
            "edge_offset": edge_offset,
            "edge_angle": edge_angle,
            "run_fem_flag": run_fem_flag,
        }

    def _process_pair_worker(self, idx: int, options: dict):
        pair = self.pairs[idx]
        try:
            result = run_pipeline_subprocess(
                Path(pair["txt"]),
                Path(pair["frame"]),
                options["out"],
                options["gap"],
                options["sign"],
                options["edge_offset"],
                options["edge_angle"],
                options["run_fem_flag"],
                int(pair.get("rotation_deg", 0)),
            )
            self.root.after(0, self._pair_done, idx, result)
        except Exception as e:
            tb = traceback.format_exc(limit=6)
            self.root.after(0, self._pair_failed, idx, str(e), tb)

    def _pair_done(self, idx: int, result: dict[str, Path | None]):
        pair = self.pairs[idx]
        pair["status"] = "fertig"
        pair["result"] = result
        self.batch_busy = False
        self._upsert_report_row(self._report_row_from_result(pair, result, "fertig"))
        self.refresh_pair_tree()
        self.progress_var.set(f"Fertig {idx + 1}/{len(self.pairs)}: {pair['key']}")
        self._run_done(result)

    def _pair_failed(self, idx: int, msg: str, tb: str):
        pair = self.pairs[idx]
        pair["status"] = "fehler"
        self.batch_busy = False
        self._upsert_report_row(self._report_row_from_result(pair, None, "fehler", msg))
        self.refresh_pair_tree()
        self.progress_var.set(f"Fehler {idx + 1}/{len(self.pairs)}: {pair['key']}")
        self._run_failed(msg, tb)

    def process_all_pairs(self):
        if not self.pairs:
            messagebox.showerror("Fehler", "Keine Paare gefunden.")
            return
        if self.batch_busy:
            messagebox.showinfo("Läuft", "Es läuft bereits eine Verarbeitung.")
            return
        if not messagebox.askyesno(
            "Alle Schlösser schließen",
            "Alle Schlösser mit der aktuell gesetzten Drehung neu schließen?",
        ):
            return
        try:
            options = self._batch_options()
        except Exception as e:
            messagebox.showerror("Fehler", str(e))
            return
        rotation = int(float(self.frame_rotation_var.get() or "0")) % 360
        for pair in self.pairs:
            pair["rotation_deg"] = rotation
            pair["gap_mm"] = options["gap"]
            pair["status"] = "wartet"
            pair["result"] = None
        self.batch_busy = True
        self.refresh_pair_tree()
        todo = len(self.pairs)
        self.progress_var.set(f"Starte FEM-Batch: {todo} Schlösser")
        threading.Thread(target=self._process_all_worker, args=(options,), daemon=True).start()

    def _process_all_worker(self, options: dict):
        total = len(self.pairs)
        for idx, pair in enumerate(self.pairs):
            pair["status"] = "läuft"
            self.root.after(0, self._batch_pair_started, idx)
            try:
                result = run_pipeline_subprocess(
                    Path(pair["txt"]),
                    Path(pair["frame"]),
                    options["out"],
                    options["gap"],
                    options["sign"],
                    options["edge_offset"],
                    options["edge_angle"],
                    options["run_fem_flag"],
                    int(pair.get("rotation_deg", 0)),
                )
                pair["status"] = "fertig"
                pair["result"] = result
                row = self._report_row_from_result(pair, result, "fertig")
                self.root.after(0, self._upsert_report_row, row)
                self.root.after(0, self._batch_pair_finished, idx, total)
            except Exception as e:
                pair["status"] = "fehler"
                row = self._report_row_from_result(pair, None, "fehler", str(e))
                self.root.after(0, self._upsert_report_row, row)
                self.root.after(0, self.add_log, f"Fehler bei Paar {pair.get('key')}: {e}")
                self.root.after(0, self._batch_pair_failed, idx, total)
            self.root.after(0, self.refresh_pair_tree)
        self.root.after(0, self._all_done)

    def _batch_pair_started(self, idx: int):
        self.load_pair(idx)
        pair = self.pairs[idx]
        self.progress_var.set(f"FEM {idx + 1}/{len(self.pairs)}: {pair['key']}")
        self.add_log(f"FEM läuft: {pair['key']} ({idx + 1}/{len(self.pairs)})")

    def _batch_pair_finished(self, idx: int, total: int):
        pair = self.pairs[idx]
        self.progress_var.set(f"Fertig {idx + 1}/{total}: {pair['key']}")
        if self.current_pair_index == idx:
            self.show_pair_result(pair)

    def _batch_pair_failed(self, idx: int, total: int):
        pair = self.pairs[idx]
        self.progress_var.set(f"Fehler {idx + 1}/{total}: {pair['key']}")

    def _all_done(self):
        self.batch_busy = False
        self.refresh_pair_tree()
        finished = sum(1 for pair in self.pairs if pair.get("status") == "fertig")
        failed = sum(1 for pair in self.pairs if pair.get("status") == "fehler")
        self.progress_var.set(f"Batch fertig: {finished} fertig, {failed} Fehler")
        self.add_log("Alle Schloss-FEM-Verarbeitungen abgeschlossen. Danach mit 'Review starten' beginnen.")

    def _inputs(self):
        txt = Path(self.txt_var.get()).expanduser()
        frame = Path(self.frame_var.get()).expanduser()
        out = Path(self.out_var.get()).expanduser()
        gap = float((self.gap_var.get() or "1.5").replace(",", "."))
        edge_offset = float((self.edge_offset_var.get() or "14.0").replace(",", "."))
        edge_angle = float((self.edge_angle_var.get() or "-89.0").replace(",", "."))
        sign = -1 if self.sign_var.get() == "gespiegelt" else 1
        frame_rotation = int(float(self.frame_rotation_var.get() or "0")) % 360
        if frame_rotation not in (0, 90, 180, 270):
            raise ValueError("Rahmen-Drehung muss 0, 90, 180 oder 270 Grad sein.")
        if not txt.exists():
            raise FileNotFoundError(f"TXT fehlt: {txt}")
        if not frame.exists():
            raise FileNotFoundError(f"Rahmen fehlt: {frame}")
        return txt, frame, out, gap, sign, edge_offset, edge_angle, frame_rotation

    def preview_open(self):
        try:
            txt, frame, _out, gap, sign, edge_offset, edge_angle, frame_rotation = self._inputs()
            frame_pts = roc.load_frame_main_polyline(frame)
            if not frame_pts:
                raise RuntimeError("Rahmen konnte nicht gelesen werden.")
            frame_pts = rotate_points_quarter_turns(frame_pts, frame_rotation // 90)
            open_pts = align_open_to_frame(
                build_open_polyline_from_txt(
                    txt,
                    sign,
                    edge_bend_offset_mm=edge_offset,
                    edge_bend_angle_deg=edge_angle,
                ),
                frame_pts,
                gap,
            )
            self.ax.clear()
            f = list(frame_pts)
            if f[0] != f[-1]:
                f.append(f[0])
            self.ax.plot([p[0] for p in f], [p[1] for p in f], color="black", linewidth=0.7, label="Rahmen")
            self.ax.plot([p[0] for p in open_pts], [p[1] for p in open_pts], "--", color="#1f77b4", linewidth=0.8, label="Schloss offen")
            self.ax.set_aspect("equal", adjustable="box")
            self.ax.grid(True, linestyle=":", linewidth=0.4)
            self.ax.legend(fontsize=8)
            self.ax.set_title("Vorschau: TXT-Schloss offen am Rahmen")
            self.fig.tight_layout()
            self.canvas.draw_idle()
            self.add_log("Vorschau aktualisiert.")
        except Exception as e:
            messagebox.showerror("Fehler", str(e))
            self.add_log(f"Fehler: {e}")

    def start_run(self):
        try:
            txt, frame, out, gap, sign, edge_offset, edge_angle, frame_rotation = self._inputs()
        except Exception as e:
            messagebox.showerror("Fehler", str(e))
            return
        self.add_log("Starte Verarbeitung...")
        thread = threading.Thread(
            target=self._run_worker,
            args=(txt, frame, out, gap, sign, edge_offset, edge_angle, bool(self.run_fem_var.get()), frame_rotation),
            daemon=True,
        )
        thread.start()

    def _run_worker(
        self,
        txt: Path,
        frame: Path,
        out: Path,
        gap: float,
        sign: int,
        edge_offset: float,
        edge_angle: float,
        run_fem_flag: bool,
        frame_rotation: int,
    ):
        try:
            result = run_pipeline_subprocess(
                txt,
                frame,
                out,
                gap,
                sign,
                edge_offset,
                edge_angle,
                run_fem_flag,
                frame_rotation,
            )
            self.root.after(0, self._run_done, result)
        except Exception as e:
            tb = traceback.format_exc(limit=6)
            self.root.after(0, self._run_failed, str(e), tb)

    def _run_done(self, result: dict[str, Path | None]):
        self.add_log(f"Fertig. Ausgabe: {result.get('out_dir')}")
        for key in ("txt", "frame", "open_dxf", "closed_dxf", "open_png", "closed_png"):
            p = result.get(key)
            if p:
                self.add_log(f"{key}: {p}")
        png = result.get("closed_png") or result.get("open_png")
        if png and Path(png).exists():
            try:
                img = plt.imread(str(png))
                self.ax.clear()
                self.ax.imshow(img)
                self.ax.axis("off")
                self.fig.tight_layout()
                self.canvas.draw_idle()
            except Exception:
                pass
        messagebox.showinfo("Fertig", f"Ausgabe gespeichert in:\n{result.get('out_dir')}")

    def _run_failed(self, msg: str, tb: str):
        self.add_log(f"Fehler: {msg}")
        self.add_log(tb)
        messagebox.showerror("Fehler", msg)


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--run":
        if len(sys.argv) < 4:
            raise SystemExit(
                "Usage: txt_rahmen_fem_gui.py --run fertigung.txt rahmen.dxf [out_dir] "
                "[--gap 1.5] [--sign 1|-1] [--edge-offset 14] [--edge-angle -89] "
                "[--frame-rotation 0|90|180|270] [--no-fem] [--json]"
            )
        txt = Path(sys.argv[2])
        frame = Path(sys.argv[3])
        out = DEFAULT_OUT_ROOT
        idx = 4
        if idx < len(sys.argv) and not sys.argv[idx].startswith("--"):
            out = Path(sys.argv[idx])
            idx += 1

        gap = 1.5
        sign = 1
        edge_offset = 14.0
        edge_angle = -89.0
        frame_rotation = 0
        run_fem_flag = True
        emit_json = False

        while idx < len(sys.argv):
            arg = sys.argv[idx]
            if arg == "--gap":
                idx += 1
                gap = float(sys.argv[idx])
            elif arg == "--sign":
                idx += 1
                sign = int(float(sys.argv[idx]))
            elif arg == "--edge-offset":
                idx += 1
                edge_offset = float(sys.argv[idx])
            elif arg == "--edge-angle":
                idx += 1
                edge_angle = float(sys.argv[idx])
            elif arg == "--frame-rotation":
                idx += 1
                frame_rotation = int(float(sys.argv[idx]))
            elif arg == "--no-fem":
                run_fem_flag = False
            elif arg == "--json":
                emit_json = True
            else:
                raise SystemExit(f"Unbekanntes Argument: {arg}")
            idx += 1

        result = run_pipeline(
            txt,
            frame,
            out,
            gap_mm=gap,
            run_fem=run_fem_flag,
            angle_sign=sign,
            edge_bend_offset_mm=edge_offset,
            edge_bend_angle_deg=edge_angle,
            frame_rotation_deg=frame_rotation,
        )
        if emit_json:
            print("RESULT_JSON:" + json.dumps(result_to_jsonable(result), ensure_ascii=False))
        else:
            print(f"Ausgabe: {result['out_dir']}")
            for k, v in result.items():
                if k != "out_dir" and v:
                    print(f"{k}: {v}")
        return

    root = Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
