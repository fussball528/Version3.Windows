#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
FEMTEST2 – Minimal-Setup:
- Fixpunkt unten (Anchor)
- Arm-Knoten (links/rechts) und Achsenziele
- Rahmen als starrer Kontakt
- 100% Zielweg; bei Fehler: stoppen
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import ezdxf
import gmsh
from shapely.geometry import LineString, Polygon, Point
from shapely.geometry.polygon import orient


# -----------------------------
# DXF helpers
# -----------------------------
def _read_polyline_raw(dxf_path: str) -> tuple[list[tuple[float, float]], bool]:
    doc = ezdxf.readfile(dxf_path)
    msp = doc.modelspace()

    candidates: list[tuple[list[tuple[float, float]], bool]] = []

    for e in msp:
        dxft = e.dxftype()
        if dxft == "LWPOLYLINE":
            pts = [(p[0], p[1]) for p in e.get_points()]
            if len(pts) >= 2:
                candidates.append((pts, bool(e.closed)))
        elif dxft == "POLYLINE":
            pts = [(v.dxf.location.x, v.dxf.location.y) for v in e.vertices()]
            if len(pts) >= 2:
                candidates.append((pts, bool(e.is_closed)))
        elif dxft == "SPLINE":
            pts = [(p[0], p[1]) for p in e.fit_points]
            if len(pts) < 2:
                pts = [(p[0], p[1]) for p in e.control_points]
            if len(pts) >= 2:
                candidates.append((pts, False))
        elif dxft == "LINE":
            p0 = (e.dxf.start.x, e.dxf.start.y)
            p1 = (e.dxf.end.x, e.dxf.end.y)
            candidates.append(([p0, p1], False))

    if not candidates:
        return [], False

    def poly_len(pts):
        return sum(
            math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
            for i in range(len(pts) - 1)
        )

    pts, closed = max(candidates, key=lambda t: poly_len(t[0]))
    return pts, closed


def read_lwpolyline_points(dxf_path: str) -> list[tuple[float, float]]:
    pts, closed = _read_polyline_raw(dxf_path)
    if not pts:
        raise ValueError(f"Keine (LW)POLYLINE, POLYLINE, SPLINE oder LINE in {dxf_path} gefunden.")
    if closed and pts[0] != pts[-1]:
        pts = pts + [pts[0]]
    if not closed and pts[0] != pts[-1]:
        pts = pts + [pts[0]]
    return pts


def read_midline_points(dxf_path: str) -> list[tuple[float, float]]:
    pts, closed = _read_polyline_raw(dxf_path)
    if not pts:
        raise ValueError(f"Keine (LW)POLYLINE, POLYLINE, SPLINE oder LINE in {dxf_path} gefunden.")
    # offen lassen, falls nicht geschlossen
    return pts if not closed else (pts + [pts[0]])


def poly_from_dxf(dxf_path: str, line_width_mm: float = 0.5) -> Polygon:
    pts, closed = _read_polyline_raw(dxf_path)
    if not pts:
        raise ValueError(f"Keine (LW)POLYLINE, POLYLINE, SPLINE oder LINE in {dxf_path} gefunden.")
    if closed or (len(pts) >= 3 and pts[0] == pts[-1]):
        poly = Polygon(pts)
    else:
        line = LineString(pts)
        poly = line.buffer(line_width_mm / 2.0, cap_style=2, join_style=2)
    if not poly.is_valid:
        poly = poly.buffer(0)
    if not poly.is_valid:
        raise ValueError(f"Polygon aus {dxf_path} ist ungültig.")
    return poly


# -----------------------------
# Geometry helpers
# -----------------------------
def symmetry_axis_x(frame_poly: Polygon) -> float:
    minx, miny, maxx, maxy = frame_poly.bounds
    return 0.5 * (minx + maxx)


def _polyline_length(pts: list[tuple[float, float]]) -> float:
    if len(pts) < 2:
        return 0.0
    return sum(
        math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        for i in range(len(pts) - 1)
    )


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
    return min(pts, key=lambda p: (abs(p[0] - x_axis), p[1]))


# -----------------------------
# Meshing (gmsh) for lock only
# -----------------------------
@dataclass
class MeshData:
    points: np.ndarray
    tri: np.ndarray
    boundary_node_ids: np.ndarray


def mesh_lock_polygon(lock_poly: Polygon, h: float) -> MeshData:
    if not lock_poly.is_valid:
        lock_poly = lock_poly.buffer(0)
    if lock_poly.geom_type == "MultiPolygon":
        lock_poly = max(lock_poly.geoms, key=lambda g: g.area)
    lock_poly = orient(lock_poly, sign=1.0)

    gmsh.initialize()
    gmsh.model.add("lock")

    coords = list(lock_poly.exterior.coords)
    ptags = []
    for (x, y) in coords[:-1]:
        ptags.append(gmsh.model.geo.addPoint(float(x), float(y), 0.0, h))
    ltags = []
    for i in range(len(ptags)):
        a = ptags[i]
        b = ptags[(i + 1) % len(ptags)]
        ltags.append(gmsh.model.geo.addLine(a, b))

    cl = gmsh.model.geo.addCurveLoop(ltags)
    gmsh.model.geo.addPlaneSurface([cl])
    gmsh.model.geo.synchronize()

    gmsh.option.setNumber("Mesh.Algorithm", 6)
    gmsh.option.setNumber("Mesh.Optimize", 1)
    gmsh.option.setNumber("Mesh.OptimizeNetgen", 1)
    gmsh.model.mesh.generate(2)

    node_tags, node_coords, _ = gmsh.model.mesh.getNodes()
    pts_all = np.array(node_coords, dtype=float).reshape(-1, 3)

    elem_types, _, elem_node_tags = gmsh.model.mesh.getElements(2)
    tri_nodes = None
    for et, nodes in zip(elem_types, elem_node_tags):
        name, dim, order, nnode, *_ = gmsh.model.mesh.getElementProperties(et)
        if dim == 2 and nnode == 3:
            tri_nodes = np.array(nodes, dtype=int).reshape(-1, 3)
            break
    if tri_nodes is None:
        gmsh.finalize()
        raise RuntimeError("Keine 3-Knoten-Dreiecke (CPS3) im Mesh gefunden.")

    # boundary nodes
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

    # Filter used nodes only
    used = sorted({int(t) for t in tri_nodes.flatten().tolist()})
    tag_to_coord = {int(tag): pts_all[i] for i, tag in enumerate(node_tags)}
    pts_new = np.array([tag_to_coord[t] for t in used], dtype=float)

    tag_to_new = {int(tag): i + 1 for i, tag in enumerate(used)}
    tri_new = np.vectorize(lambda t: tag_to_new[int(t)])(tri_nodes)

    # ensure CCW
    pts2 = pts_new[:, :2]
    for i in range(tri_new.shape[0]):
        n1, n2, n3 = tri_new[i] - 1
        x1, y1 = pts2[n1]
        x2, y2 = pts2[n2]
        x3, y3 = pts2[n3]
        area2 = (x2 - x1) * (y3 - y1) - (x3 - x1) * (y2 - y1)
        if area2 < 0:
            tri_new[i, 1], tri_new[i, 2] = tri_new[i, 2], tri_new[i, 1]

    bnd_new = np.array([tag_to_new[int(t)] for t in sorted(bnd) if int(t) in tag_to_new], dtype=int)
    return MeshData(points=pts_new, tri=tri_new, boundary_node_ids=bnd_new)


# -----------------------------
# Write CalculiX/Abaqus inp
# -----------------------------
def write_inp(
    out_inp: str,
    mesh: MeshData,
    frame_segments: list[tuple[float, float]],
    anchor_xy: tuple[float, float],
    left_target: tuple[float, float],
    right_target: tuple[float, float],
    axis_left_target: tuple[float, float],
    axis_right_target: tuple[float, float],
    thickness_mm: float = 0.5,
    E_MPa: float = 210000.0,
    nu: float = 0.3,
    disp_scale: float = 1.0,
):
    pts2 = mesh.points[:, :2]

    def closest_node_id(target):
        tx, ty = target
        d = np.hypot(pts2[:, 0] - tx, pts2[:, 1] - ty)
        return int(np.argmin(d)) + 1

    bnd = mesh.boundary_node_ids
    bxy = pts2[bnd - 1]

    def closest_bnd_node_id(target, exclude: set[int] | None = None):
        tx, ty = target
        d = np.hypot(bxy[:, 0] - tx, bxy[:, 1] - ty)
        order = np.argsort(d)
        exclude = exclude or set()
        for idx in order:
            nid = int(bnd[int(idx)])
            if nid not in exclude:
                return nid
        return int(bnd[int(np.argmin(d))])

    anchor_nid = closest_node_id(anchor_xy)
    left_end = closest_bnd_node_id(left_target, exclude={anchor_nid})
    right_end = closest_bnd_node_id(right_target, exclude={anchor_nid, left_end})
    if left_end == right_end:
        raise RuntimeError("LEFT_END == RIGHT_END – Armknoten kollidieren.")

    # Fix2 gegen starre Rotation (minimaler Zusatzfix)
    fix2_nid = None
    try:
        ax, ay = pts2[anchor_nid - 1]
        d = np.hypot(bxy[:, 0] - ax, bxy[:, 1] - ay)
        order = np.argsort(-d)
        exclude = {anchor_nid, left_end, right_end}
        for idx in order:
            cand = int(bnd[int(idx)])
            if cand not in exclude:
                fix2_nid = cand
                break
    except Exception:
        fix2_nid = None

    left_node_xy = (float(pts2[left_end - 1, 0]), float(pts2[left_end - 1, 1]))
    right_node_xy = (float(pts2[right_end - 1, 0]), float(pts2[right_end - 1, 1]))

    left_disp = (
        float(axis_left_target[0] - left_node_xy[0]) * disp_scale,
        float(axis_left_target[1] - left_node_xy[1]) * disp_scale,
    )
    right_disp = (
        float(axis_right_target[0] - right_node_xy[0]) * disp_scale,
        float(axis_right_target[1] - right_node_xy[1]) * disp_scale,
    )

    # Frame nodes (rigid)
    seg_pts = frame_segments or []
    if seg_pts and seg_pts[0] == seg_pts[-1]:
        seg_pts = seg_pts[:-1]
    frame_node_ids = list(range(mesh.points.shape[0] + 1, mesh.points.shape[0] + 1 + len(seg_pts)))

    with open(out_inp, "w", encoding="utf-8") as f:
        f.write("*HEADING\n")
        f.write("** FEMTEST2 minimal\n")
        f.write("*NODE\n")
        for i, (x, y, z) in enumerate(mesh.points, start=1):
            f.write(f"{i}, {x:.6f}, {y:.6f}, {z:.6f}\n")
        for nid, (x, y) in zip(frame_node_ids, seg_pts):
            f.write(f"{nid}, {x:.6f}, {y:.6f}, 0.000000\n")

        f.write("*ELEMENT, TYPE=CPS3, ELSET=ELOCK\n")
        for eid, (n1, n2, n3) in enumerate(mesh.tri, start=1):
            f.write(f"{eid}, {n1}, {n2}, {n3}\n")

        frame_elem_ids = []
        if len(frame_node_ids) >= 2:
            f.write("*ELEMENT, TYPE=T2D2, ELSET=EFRAME\n")
            feid = mesh.tri.shape[0] + 1
            for a, b in zip(frame_node_ids, frame_node_ids[1:] + frame_node_ids[:1]):
                f.write(f"{feid}, {a}, {b}\n")
                frame_elem_ids.append(feid)
                feid += 1

        f.write("*MATERIAL, NAME=STEEL\n")
        f.write("*ELASTIC\n")
        f.write(f"{E_MPa:.3f}, {nu:.6f}\n")
        f.write("*SOLID SECTION, ELSET=ELOCK, MATERIAL=STEEL\n")
        f.write(f"{thickness_mm:.6f}\n")
        if frame_elem_ids:
            f.write("*SOLID SECTION, ELSET=EFRAME, MATERIAL=STEEL\n")
            f.write("1.0\n")

        f.write(f"*NSET, NSET=ANCHOR\n{anchor_nid}\n")
        if fix2_nid is not None:
            f.write(f"*NSET, NSET=FIX2\n{fix2_nid}\n")
        f.write(f"*NSET, NSET=LEFT_END\n{left_end}\n")
        f.write(f"*NSET, NSET=RIGHT_END\n{right_end}\n")
        if frame_node_ids:
            f.write("*NSET, NSET=FRAME_NODES\n")
            for i in range(0, len(frame_node_ids), 16):
                line = ", ".join(str(int(n)) for n in frame_node_ids[i:i + 16])
                f.write(line + "\n")

        # Slave surface = lock boundary nodes
        f.write("*NSET, NSET=SLAVE_NODES\n")
        for i in range(0, len(bnd), 16):
            line = ", ".join(str(int(n)) for n in bnd[i:i + 16])
            f.write(line + "\n")
        f.write("*SURFACE, NAME=SLAVE, TYPE=NODE\n")
        f.write("SLAVE_NODES,\n")

        # Master surface from frame elements (rigid)
        if frame_elem_ids:
            f.write("*SURFACE, NAME=MASTER, TYPE=ELEMENT\n")
            for eid in frame_elem_ids:
                f.write(f"{eid}, S1\n")
            f.write("*SURFACE INTERACTION, NAME=INT1\n")
            f.write("*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=HARD\n")
            f.write("*CONTACT PAIR, INTERACTION=INT1, TYPE=NODE TO SURFACE\n")
            f.write("SLAVE, MASTER\n")

        f.write("*STEP, NLGEOM=YES, INC=1000\n")
        f.write("*STATIC\n")
        f.write("1e-5, 1.0, 1e-09, 0.01\n")
        f.write("*AMPLITUDE, NAME=RAMP\n")
        f.write("0.0, 0.0, 1.0, 1.0\n")

        f.write("*BOUNDARY, AMPLITUDE=RAMP\n")
        f.write("ANCHOR, 1, 2, 0.0\n")
        if fix2_nid is not None:
            f.write("FIX2, 1, 1, 0.0\n")
        if frame_node_ids:
            f.write("FRAME_NODES, 1, 2, 0.0\n")

        f.write(f"LEFT_END, 1, 1, {left_disp[0]:.6f}\n")
        f.write(f"LEFT_END, 2, 2, {left_disp[1]:.6f}\n")
        f.write(f"RIGHT_END, 1, 1, {right_disp[0]:.6f}\n")
        f.write(f"RIGHT_END, 2, 2, {right_disp[1]:.6f}\n")

        f.write("*NODE FILE\nU\n")
        f.write("*END STEP\n")

    return {
        "anchor_nid": anchor_nid,
        "left_node_xy": left_node_xy,
        "right_node_xy": right_node_xy,
        "left_disp": left_disp,
        "right_disp": right_disp,
        "disp_scale": disp_scale,
        "fix2_node_xy": (float(pts2[fix2_nid - 1, 0]), float(pts2[fix2_nid - 1, 1])) if fix2_nid else None,
    }


def run_pipeline(
    frame_path: str,
    lock_path: str,
    out_inp: str,
    mesh_h: float = 2.0,
    thickness: float = 0.5,
    run_ccx: bool = True,
    disp_scale: float = 1.0,
) -> dict:
    frame_poly = poly_from_dxf(frame_path)
    lock_midline = read_midline_points(lock_path)
    lock_poly = poly_from_dxf(lock_path, line_width_mm=0.5)

    x_axis = symmetry_axis_x(frame_poly)

    # Fixpunkt: tiefster Punkt auf der Achse
    anchor = _lowest_point_on_axis(lock_midline, x_axis)

    # Armknoten: 14mm von Start/Ende
    total_len = _polyline_length(lock_midline)
    s = 14.0
    if total_len < 2 * s:
        s = total_len * 0.1
    p_start = _point_at_s(lock_midline, s)
    p_end = _point_at_s(lock_midline, max(total_len - s, 0.0))
    if p_start[0] <= p_end[0]:
        left_target, right_target = p_start, p_end
    else:
        left_target, right_target = p_end, p_start

    frame_pts = read_lwpolyline_points(frame_path)
    max_y_frame = max(p[1] for p in frame_pts) if frame_pts else 0.0
    axis_left_target = (x_axis - 1.5, max_y_frame + 2.0)
    axis_right_target = (x_axis + 1.5, max_y_frame + 2.0)

    mesh = mesh_lock_polygon(lock_poly, h=mesh_h)
    info = write_inp(
        out_inp=out_inp,
        mesh=mesh,
        frame_segments=frame_pts,
        anchor_xy=anchor,
        left_target=left_target,
        right_target=right_target,
        axis_left_target=axis_left_target,
        axis_right_target=axis_right_target,
        thickness_mm=thickness,
        disp_scale=disp_scale,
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
        "out_inp": os.path.abspath(out_inp),
    }
    with open(os.path.splitext(out_inp)[0] + "_meta.json", "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2)

    if run_ccx:
        out_dir = os.path.dirname(os.path.abspath(out_inp)) or "."
        jobname = os.path.splitext(os.path.basename(out_inp))[0]
        res = subprocess.run(["ccx", jobname], check=False, cwd=out_dir)
        if res.returncode != 0:
            return {"ok": False, "reason": f"ccx returncode={res.returncode}"}

    frd = Path(out_inp).with_suffix(".frd")
    if not frd.exists() or frd.stat().st_size < 50:
        return {"ok": False, "reason": "no_frd"}
    # prüfen, ob DISP-Block vorhanden ist
    try:
        txt = frd.read_text(encoding="utf-8", errors="ignore")
        if "DISP" not in txt:
            return {"ok": False, "reason": "no_disp"}
    except Exception:
        return {"ok": False, "reason": "no_disp"}
    return {"ok": True, "reason": "ok"}


def run_with_backoff(
    frame_path: str,
    lock_path: str,
    out_inp: str,
    mesh_h: float = 2.0,
    thickness: float = 0.5,
    run_ccx: bool = True,
) -> dict:
    """Versucht 100% → 80% → 60% → 40%, bricht beim ersten Erfolg ab."""
    base = os.path.splitext(out_inp)[0]
    last_result = {"ok": False, "reason": "all_scales_failed", "last_out_inp": out_inp}
    for scale in (1.0, 0.8, 0.6, 0.4):
        suffix = int(scale * 100)
        out_inp_scale = f"{base}_s{suffix}.inp"
        result = run_pipeline(
            frame_path=frame_path,
            lock_path=lock_path,
            out_inp=out_inp_scale,
            mesh_h=mesh_h,
            thickness=thickness,
            run_ccx=run_ccx,
            disp_scale=scale,
        )
        if result.get("ok"):
            result["disp_scale"] = scale
            result["last_out_inp"] = out_inp_scale
            return result
        last_result = result
        last_result["last_out_inp"] = out_inp_scale
    return last_result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frame", required=True)
    ap.add_argument("--lock", required=True)
    ap.add_argument("--out", default="job.inp")
    ap.add_argument("--mesh", type=float, default=2.0)
    ap.add_argument("--thickness", type=float, default=0.5)
    ap.add_argument("--run", action="store_true")
    args = ap.parse_args()

    result = run_pipeline(
        frame_path=args.frame,
        lock_path=args.lock,
        out_inp=args.out,
        mesh_h=args.mesh,
        thickness=args.thickness,
        run_ccx=args.run,
    )
    if not result.get("ok"):
        raise SystemExit(f"FEMTEST2 failed: {result.get('reason')}")


if __name__ == "__main__":
    main()
