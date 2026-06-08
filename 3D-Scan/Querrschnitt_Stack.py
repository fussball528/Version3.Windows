#!/usr/bin/env python3
"""
Mehrfach-Querschnitt-Extraktor
Erstellt Querschnitte entlang der Picked-Points-Ebene in festen Abstaenden
und legt sie uebereinander.
"""

import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh
import xml.etree.ElementTree as ET

try:
    import tkinter as tk
    from tkinter import filedialog
    HAS_TK = True
except Exception:
    HAS_TK = False


def parse_float(value: str) -> float:
    value = value.strip().replace(",", ".")
    return float(value)


def load_picked_points(pp_path: str) -> np.ndarray:
    tree = ET.parse(pp_path)
    root = tree.getroot()
    points = []
    for point in root.findall("point"):
        if point.get("active") == "1":
            x = float(point.get("x"))
            y = float(point.get("y"))
            z = float(point.get("z"))
            points.append([x, y, z])
    if not points:
        raise ValueError("Keine aktiven Picked Points gefunden.")
    return np.asarray(points, dtype=float)


def compute_plane_from_points(picked_points: np.ndarray):
    if len(picked_points) < 3:
        raise ValueError("Mindestens 3 Punkte erforderlich!")
    p1, p2, p3 = picked_points[:3]
    v1 = p2 - p1
    v2 = p3 - p1
    normal = np.cross(v1, v2)
    normal = normal / np.linalg.norm(normal)
    plane_point = np.mean(picked_points[:3], axis=0)
    return plane_point, normal


def ordered_contour_points(slice_2d: trimesh.path.Path2D) -> np.ndarray:
    if hasattr(slice_2d, "paths") and len(slice_2d.paths) > 0:
        try:
            discrete = slice_2d.discrete()
        except Exception:
            discrete = slice_2d.discrete if not callable(slice_2d.discrete) else slice_2d.discrete()
        candidates = [pts for pts in discrete if pts is not None and len(pts) > 1]
        if candidates:
            return np.asarray(max(candidates, key=len), dtype=float)

    best = None
    for entity in slice_2d.entities:
        try:
            pts = entity.discrete(slice_2d.vertices)
        except Exception:
            continue
        if pts is None or len(pts) < 2:
            continue
        if best is None or len(pts) > len(best):
            best = pts
    if best is None:
        raise ValueError("Kein gueltiger Konturpfad gefunden.")
    return np.asarray(best, dtype=float)


def list_contour_points(slice_2d: trimesh.path.Path2D) -> list[np.ndarray]:
    contours = []
    if hasattr(slice_2d, "paths") and len(slice_2d.paths) > 0:
        try:
            discrete = slice_2d.discrete()
        except Exception:
            discrete = slice_2d.discrete if not callable(slice_2d.discrete) else slice_2d.discrete()
        for pts in discrete:
            if pts is not None and len(pts) > 1:
                contours.append(np.asarray(pts, dtype=float))
        if contours:
            return contours

    for entity in slice_2d.entities:
        try:
            pts = entity.discrete(slice_2d.vertices)
        except Exception:
            continue
        if pts is None or len(pts) < 2:
            continue
        contours.append(np.asarray(pts, dtype=float))
    return contours


def choose_contour_by_anchor(
    slice_2d: trimesh.path.Path2D,
    anchor_2d: np.ndarray | None,
) -> np.ndarray:
    contours = list_contour_points(slice_2d)
    if not contours:
        raise ValueError("Kein gueltiger Konturpfad gefunden.")
    if anchor_2d is None or not np.all(np.isfinite(anchor_2d)):
        return max(contours, key=len)

    anchors = np.atleast_2d(np.asarray(anchor_2d, dtype=float))
    if anchors.shape[1] != 2:
        anchors = anchors.reshape(-1, 2)

    def score(pts: np.ndarray):
        diff = pts[None, :, :] - anchors[:, None, :]
        d2 = np.sum(diff * diff, axis=2)
        min_per_anchor = np.min(d2, axis=1)
        return float(np.sum(min_per_anchor)), -len(pts)

    return min(contours, key=score)


def mirror_alignment(points: np.ndarray):
    axis_v, axis_p0, loss = optimize_symmetry_axis(points)
    v = axis_v.copy()
    if v[1] < 0:
        v = -v
    alpha = math.atan2(v[1], v[0])
    theta = (math.pi / 2.0) - alpha
    c, s = math.cos(theta), math.sin(theta)
    R = np.array([[c, -s], [s, c]], dtype=float)
    center = axis_p0
    aligned = (points - center) @ R.T + center
    translate_x = -center[0]
    if translate_x != 0.0:
        aligned[:, 0] += translate_x
    info = {
        "rotation_deg": math.degrees(theta),
        "center": center.tolist(),
        "translate_x": float(translate_x),
        "mirror_loss": float(loss),
    }
    return aligned, center, R, translate_x, info


def optimize_symmetry_axis(
    pts,
    angle_steps=90,
    offset_steps=21,
    refine_iters=2,
    max_points=800,
):
    pts = np.asarray(pts, dtype=float)
    if len(pts) == 0:
        raise ValueError("Keine Punkte fuer Symmetrie-Optimierung.")
    if len(pts) > max_points:
        idx = np.linspace(0, len(pts) - 1, max_points).astype(int)
        pts = pts[idx]

    mean = pts.mean(axis=0)
    pts0 = pts - mean

    best = {"loss": float("inf"), "theta": 0.0, "offset": 0.0}
    angle_center = 0.0
    angle_span = math.pi
    offset_center = 0.0
    offset_span = None

    for _ in range(refine_iters + 1):
        angle_min = angle_center - angle_span / 2.0
        angle_max = angle_center + angle_span / 2.0
        angles = np.linspace(angle_min, angle_max, angle_steps, endpoint=False)
        for theta in angles:
            v = np.array([math.cos(theta), math.sin(theta)], dtype=float)
            n = np.array([-v[1], v[0]], dtype=float)
            with np.errstate(divide="ignore", over="ignore", invalid="ignore"):
                proj = pts0 @ n
            d_min = float(proj.min())
            d_max = float(proj.max())

            if offset_span is None:
                off_min, off_max = d_min, d_max
            else:
                off_min = max(d_min, offset_center - offset_span / 2.0)
                off_max = min(d_max, offset_center + offset_span / 2.0)

            if abs(off_max - off_min) < 1e-9:
                offsets = np.array([off_min])
            else:
                offsets = np.linspace(off_min, off_max, offset_steps)

            for d in offsets:
                p0 = mean + n * d
                loss = mirror_loss(pts, p0, n)
                if loss < best["loss"]:
                    best.update({"loss": loss, "theta": float(theta), "offset": float(d)})

        angle_center = best["theta"]
        angle_span = angle_span / 3.0

        if offset_span is None:
            v_best = np.array([math.cos(best["theta"]), math.sin(best["theta"])], dtype=float)
            n_best = np.array([-v_best[1], v_best[0]], dtype=float)
            with np.errstate(divide="ignore", over="ignore", invalid="ignore"):
                proj_best = pts0 @ n_best
            offset_span = float(proj_best.max() - proj_best.min())
        else:
            offset_span = offset_span / 3.0
        offset_center = best["offset"]

    v = np.array([math.cos(best["theta"]), math.sin(best["theta"])], dtype=float)
    n = np.array([-v[1], v[0]], dtype=float)
    p0 = mean + n * best["offset"]
    return v, p0, best["loss"]


def mirror_loss(pts, axis_point, axis_normal):
    n = np.asarray(axis_normal, dtype=float)
    n = n / np.linalg.norm(n)
    p0 = np.asarray(axis_point, dtype=float)
    pts = np.asarray(pts, dtype=float)
    diff = pts - p0
    with np.errstate(divide="ignore", over="ignore", invalid="ignore"):
        proj = diff @ n
    reflected = pts - 2.0 * proj[:, None] * n
    d2 = ((reflected[:, None, :] - pts[None, :, :]) ** 2).sum(axis=2)
    min_d = np.sqrt(np.min(d2, axis=1))
    return float(np.mean(min_d))


def apply_alignment(points, center, R, translate_x, scale_factor):
    aligned = (points - center) @ R.T + center
    if translate_x != 0.0:
        aligned[:, 0] += translate_x
    if scale_factor != 1.0:
        aligned = aligned * scale_factor
    return aligned


def center_y(points):
    pts = np.asarray(points, dtype=float)
    if len(pts) == 0:
        return pts
    min_y = float(pts[:, 1].min())
    max_y = float(pts[:, 1].max())
    shift = 0.5 * (min_y + max_y)
    pts[:, 1] -= shift
    return pts


def map_points_to_ref_plane(points_2d, to_3d, ref_inv):
    pts = np.asarray(points_2d, dtype=float)
    if len(pts) == 0:
        return pts
    pts_h = np.c_[pts, np.zeros(len(pts)), np.ones(len(pts))]
    to_3d = np.asarray(to_3d, dtype=float)
    ref_inv = np.asarray(ref_inv, dtype=float)
    with np.errstate(divide="ignore", over="ignore", invalid="ignore"):
        pts_3d = (to_3d @ pts_h.T).T
        pts_ref = (ref_inv @ pts_3d.T).T
    return pts_ref[:, :2]


def _dxf_header():
    return [
        "0", "SECTION",
        "2", "HEADER",
        "9", "$ACADVER",
        "1", "AC1015",
        "0", "ENDSEC",
        "0", "SECTION",
        "2", "ENTITIES",
    ]


def _dxf_polyline_entity(pts, layer, closed=True):
    lines = [
        "0", "LWPOLYLINE",
        "100", "AcDbEntity",
        "8", layer,
        "100", "AcDbPolyline",
        "90", str(len(pts)),
        "70", "1" if closed else "0",
        "43", "0.0",
        "38", "0.0",
        "39", "0.0",
    ]
    for v in pts:
        lines.extend(["10", f"{v[0]:.6f}", "20", f"{v[1]:.6f}"])
    return lines


def export_dxf_polylines(slices, output_path):
    lines = _dxf_header()
    for item in slices:
        pts = item["points"]
        if len(pts) == 0:
            continue
        layer = item["layer"]
        lines.extend(_dxf_polyline_entity(pts, layer, closed=True))
    lines.extend(["0", "ENDSEC", "0", "EOF"])
    with open(output_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))


def export_dxf_polyline(points, output_path, layer="mean"):
    pts = np.asarray(points, dtype=float)
    if len(pts) == 0:
        raise ValueError("Keine Punkte fuer DXF Export.")
    lines = _dxf_header()
    lines.extend(_dxf_polyline_entity(pts, layer, closed=True))
    lines.extend(["0", "ENDSEC", "0", "EOF"])
    with open(output_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))


def resample_closed_contour(points, n=400):
    pts = np.asarray(points, dtype=float)
    if len(pts) < 2:
        return pts
    if np.linalg.norm(pts[0] - pts[-1]) < 1e-9:
        pts = pts[:-1]
    pts = np.vstack([pts, pts[0]])
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    length = float(seg.sum())
    if length <= 0:
        return pts[:-1]
    s = np.r_[0.0, np.cumsum(seg)]
    t = np.linspace(0.0, length, n + 1)
    x = np.interp(t, s, pts[:, 0])
    y = np.interp(t, s, pts[:, 1])
    res = np.column_stack([x, y])
    return res[:-1]


def rotate_to_max_x(points):
    pts = np.asarray(points, dtype=float)
    if len(pts) == 0:
        return pts
    idx = int(np.argmax(pts[:, 0] + 1e-6 * pts[:, 1]))
    return np.roll(pts, -idx, axis=0)


def smooth_closed_contour(points, window=9):
    pts = np.asarray(points, dtype=float)
    n = len(pts)
    if n == 0:
        return pts
    w = max(3, int(window))
    if w % 2 == 0:
        w += 1
    pad = w // 2
    ext = np.vstack([pts[-pad:], pts, pts[:pad]])
    kernel = np.ones(w, dtype=float) / w
    xs = np.convolve(ext[:, 0], kernel, mode="valid")
    ys = np.convolve(ext[:, 1], kernel, mode="valid")
    return np.column_stack([xs, ys])


def mean_contour(slices, n=400, smooth_window=9):
    resampled = []
    for s in slices:
        pts = s["points"]
        if len(pts) < 2:
            continue
        r = resample_closed_contour(pts, n=n)
        r = rotate_to_max_x(r)
        resampled.append(r)
    if not resampled:
        return np.empty((0, 2))
    stack = np.stack(resampled, axis=0)
    mean_pts = stack.mean(axis=0)
    return smooth_closed_contour(mean_pts, window=smooth_window)

def export_svg(slices, output_path):
    all_pts = np.concatenate([s["points"] for s in slices if len(s["points"]) > 0], axis=0)
    min_pt = all_pts.min(axis=0)
    max_pt = all_pts.max(axis=0)
    width = max_pt[0] - min_pt[0]
    height = max_pt[1] - min_pt[1]
    margin = 10
    svg_width = width + 2 * margin
    svg_height = height + 2 * margin

    def color_hex(value):
        cmap = plt.get_cmap("viridis")
        r, g, b, _ = cmap(value)
        return f"#{int(r*255):02x}{int(g*255):02x}{int(b*255):02x}"

    n = max(1, len(slices) - 1)
    paths = []
    for i, item in enumerate(slices):
        pts = item["points"]
        if len(pts) < 2:
            continue
        pts = pts - min_pt + margin
        path_data = f"M {pts[0][0]:.3f},{pts[0][1]:.3f} "
        for v in pts[1:]:
            path_data += f"L {v[0]:.3f},{v[1]:.3f} "
        path_data += "Z"
        color = color_hex(i / n) if len(slices) > 1 else "#000000"
        paths.append(
            f'<path d="{path_data}" fill="none" stroke="{color}" stroke-width="1"/>'
        )

    svg_content = f'''<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="{svg_width:.1f}mm" height="{svg_height:.1f}mm"
     viewBox="0 0 {svg_width:.1f} {svg_height:.1f}">
  <title>Querschnitt-Stack</title>
  <line x1="{margin - min_pt[0]:.3f}" y1="{margin:.3f}" x2="{margin - min_pt[0]:.3f}" y2="{svg_height - margin:.3f}"
        stroke="#1f77b4" stroke-width="1" stroke-dasharray="4,3" />
  {"".join(paths)}
</svg>'''
    with open(output_path, "w") as f:
        f.write(svg_content)


def export_png(
    slices,
    output_path,
    stats=None,
    picked_points=None,
    mean_perimeter_mm=None,
    lock_side_point=None,
    mossgummi_points=None,
    kante_points=None,
):
    fig, ax = plt.subplots(figsize=(10, 10))
    cmap = plt.get_cmap("viridis")
    n = max(1, len(slices) - 1)
    for i, item in enumerate(slices):
        pts = item["points"]
        if len(pts) < 2:
            continue
        color = cmap(i / n) if len(slices) > 1 else "r"
        ax.plot(pts[:, 0], pts[:, 1], color=color, linewidth=1.5, label=item["label"])
    ax.axvline(0.0, color="#1f77b4", linestyle="--", linewidth=1.5, label="Symmetrieachse")
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("X [mm]")
    ax.set_ylabel("Y [mm]")
    ax.set_title("Querschnitt-Stack")
    if stats or mean_perimeter_mm is not None:
        lines = []
        if stats:
            lines.append(
                f"Breite: {stats['width_min']:.1f}..{stats['width_max']:.1f} mm"
            )
            lines.append(f"Mittelwert: {stats['width_mean']:.1f} mm")
            lines.append(
                f"Hoehe: {stats['height_min']:.1f}..{stats['height_max']:.1f} mm"
            )
            lines.append(f"Mittelwert: {stats['height_mean']:.1f} mm")
        if mean_perimeter_mm is not None:
            lines.append(f"Umfang (gegl.): {mean_perimeter_mm:.1f} mm")
        text = (
            "\n".join(lines)
        )
        ax.text(
            0.02,
            0.98,
            text,
            transform=ax.transAxes,
            verticalalignment="top",
            bbox=dict(boxstyle="round", facecolor="wheat", alpha=0.6),
        )
    if picked_points is not None and len(picked_points) > 0:
        picked = np.asarray(picked_points, dtype=float)
        ax.scatter(
            picked[:, 0],
            picked[:, 1],
            c="#d62728",
            marker="x",
            s=60,
            linewidths=2.0,
            label="Picked Points",
            zorder=5,
        )
        for i, p in enumerate(picked[:3], start=1):
            ax.text(
                float(p[0]),
                float(p[1]),
                f"P{i}",
                color="#d62728",
                fontsize=8,
                ha="left",
                va="bottom",
            )
    if lock_side_point is not None:
        lock = np.asarray(lock_side_point, dtype=float).reshape(-1)
        if lock.size >= 2 and np.all(np.isfinite(lock[:2])):
            lx, ly = float(lock[0]), float(lock[1])
            ax.scatter(
                [lx],
                [ly],
                c="#e377c2",
                marker="*",
                s=150,
                linewidths=1.2,
                edgecolors="black",
                label="Klebe-Seite",
                zorder=6,
            )
            ax.text(
                lx,
                ly,
                "K",
                color="#8c2d6b",
                fontsize=9,
                ha="left",
                va="top",
            )
    if mossgummi_points is not None and len(mossgummi_points) > 0:
        mg = np.asarray(mossgummi_points, dtype=float)
        if mg.ndim == 2 and mg.shape[1] >= 2:
            ax.scatter(
                mg[:, 0],
                mg[:, 1],
                c="#2ca02c",
                marker="s",
                s=80,
                linewidths=1.5,
                edgecolors="darkgreen",
                label="Mossgummi",
                zorder=7,
            )
            for i, p in enumerate(mg, start=1):
                ax.text(float(p[0]), float(p[1]), f"M{i}", color="#2ca02c", fontsize=8, ha="left", va="bottom")
    if kante_points is not None and len(kante_points) > 0:
        kp = np.asarray(kante_points, dtype=float)
        if kp.ndim == 2 and kp.shape[1] >= 2:
            ax.scatter(
                kp[:, 0],
                kp[:, 1],
                c="#1f77b4",
                marker="^",
                s=80,
                linewidths=1.5,
                edgecolors="darkblue",
                label="Kante",
                zorder=7,
            )
            for i, p in enumerate(kp, start=1):
                ax.text(float(p[0]), float(p[1]), f"E{i}", color="#1f77b4", fontsize=8, ha="left", va="bottom")
    ax.legend(loc="best", fontsize=8)
    plt.tight_layout()
    plt.savefig(output_path, dpi=150, bbox_inches="tight")
    plt.close()


def main():
    parser = argparse.ArgumentParser(
        description="Erstellt mehrere Querschnitte um eine Picked-Points-Ebene",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Beispiele:
  python %(prog)s model.obj --points picked.pp
  python %(prog)s model.obj --points picked.pp --step 2 --sides 5
        """,
    )

    parser.add_argument("obj_file", nargs="?", default=None, help="Pfad zur OBJ-Datei")
    parser.add_argument("--points", "-p", default=None, help="Pfad zur PickedPoints (.pp) Datei")
    parser.add_argument("--output", "-o", default="cross_section_stack", help="Output-Dateiname (ohne Endung)")
    parser.add_argument("--step", type=float, default=2.0, help="Schrittweite in mm (default: 2.0)")
    parser.add_argument("--sides", type=int, default=5, help="Anzahl Schritte pro Seite (default: 5)")
    parser.add_argument("--scale", type=float, default=None, help="Skalierungsfaktor fuer 2D-Ausgabe")
    parser.add_argument("--input_dir", default=None, help="Startordner fuer Dateiauswahl")

    args = parser.parse_args()

    def pick_file(title: str, exts: tuple[str, ...], initial_dir: Path | None):
        if HAS_TK:
            root = tk.Tk()
            root.withdraw()
            file_path = filedialog.askopenfilename(
                title=title,
                initialdir=str(initial_dir) if initial_dir else None,
                filetypes=[("Dateien", " ".join([f"*{e}" for e in exts])), ("Alle Dateien", "*.*")],
            )
            root.destroy()
            return file_path if file_path else None
        prompt = f"{title} (Pfad eingeben): "
        path = input(prompt).strip()
        return path if path else None

    input_dir = Path(args.input_dir) if args.input_dir else None
    if not args.obj_file:
        args.obj_file = pick_file("OBJ-Datei waehlen", (".obj",), input_dir)
    if not args.obj_file:
        print("✗ FEHLER: Keine OBJ-Datei ausgewaehlt.")
        return 1

    if not args.points:
        points_dir = Path(args.obj_file).parent
        args.points = pick_file("PickedPoints-Datei waehlen", (".pp",), points_dir)
    if not args.points:
        print("✗ FEHLER: Keine PickedPoints-Datei ausgewaehlt.")
        return 1

    if args.scale is None:
        val = input("Skalierung fuer 2D-Ausgabe (Faktor, Enter = 1.0): ").strip()
        args.scale = parse_float(val) if val else 1.0

    obj_dir = Path(args.obj_file).parent
    out_path = Path(args.output)
    if not out_path.is_absolute():
        args.output = str(obj_dir / out_path)

    print("=" * 60)
    print("Querschnitt-Stack")
    print("=" * 60)

    try:
        mesh = trimesh.load(args.obj_file)
        picked_points = load_picked_points(args.points)
        plane_point, plane_normal = compute_plane_from_points(picked_points)
        if not np.all(np.isfinite(mesh.vertices)):
            raise ValueError("Mesh enthaelt ungueltige (NaN/Inf) Werte.")

        if args.scale is None:
            args.scale = 1.0
        scale = float(args.scale)
        if scale <= 0:
            raise ValueError("Skalierungsfaktor muss > 0 sein.")

        offsets_mm = [i * args.step for i in range(-args.sides, args.sides + 1)]
        offsets_model = [off / scale for off in offsets_mm]

        proj = mesh.vertices @ plane_normal
        plane_d = float(plane_normal @ plane_point)
        min_off = float(proj.min() - plane_d)
        max_off = float(proj.max() - plane_d)
        print(
            f"• Moeglicher Bereich entlang Normalen (nach Skalierung): "
            f"{min_off * scale:.2f} .. {max_off * scale:.2f} mm"
        )

        slices_raw = []
        slices_with_tf = []
        for offset_mm, offset_model in zip(offsets_mm, offsets_model):
            if offset_model < min_off or offset_model > max_off:
                print(f"• Offset {offset_mm:+.2f} mm: ausserhalb des Mesh-Bereichs")
                continue
            plane_origin = plane_point + offset_model * plane_normal
            anchor_points = picked_points + offset_model * plane_normal
            section = mesh.section(plane_origin=plane_origin, plane_normal=plane_normal)
            if section is None:
                print(f"• Offset {offset_mm:+.2f} mm: kein Schnitt")
                continue
            slice_planar, to_3d = section.to_2D()
            try:
                inv = np.linalg.inv(to_3d)
                anchors_h = np.c_[anchor_points, np.ones(len(anchor_points))]
                anchor_2d = (inv @ anchors_h.T).T[:, :2]
                pts = choose_contour_by_anchor(slice_planar, anchor_2d)
            except Exception as e:
                print(f"• Offset {offset_mm:+.2f} mm: {e}")
                continue
            if not np.all(np.isfinite(pts)):
                print(f"• Offset {offset_mm:+.2f} mm: ungueltige Punkte")
                continue
            slices_raw.append({"offset": float(offset_mm), "offset_model": float(offset_model), "points": pts})
            slices_with_tf.append(
                {
                    "offset": float(offset_mm),
                    "offset_model": float(offset_model),
                    "points": pts,
                    "to_3d": to_3d,
                }
            )

        if not slices_raw:
            raise ValueError("Keine Schnitte gefunden.")

        ref = next((s for s in slices_with_tf if abs(s["offset"]) < 1e-9), None)
        if ref is None:
            raise ValueError("Kein Schnitt bei Offset 0 gefunden (Picked-Points-Ebene).")
        ref_inv = np.linalg.inv(ref["to_3d"])
        ref_points = map_points_to_ref_plane(ref["points"], ref["to_3d"], ref_inv)
        aligned_ref, center, R, translate_x, info = mirror_alignment(ref_points)
        print(f"✓ Ausrichtung (mirror): rotation={info['rotation_deg']:.2f}°")

        picked_ref_h = np.c_[picked_points, np.ones(len(picked_points))]
        picked_ref = (ref_inv @ picked_ref_h.T).T[:, :2]
        picked_aligned = apply_alignment(picked_ref, center, R, translate_x, scale)
        picked_aligned = center_y(picked_aligned)

        slices = []
        for item in slices_with_tf:
            pts_ref = map_points_to_ref_plane(item["points"], item["to_3d"], ref_inv)
            pts = apply_alignment(pts_ref, center, R, translate_x, scale)
            pts = center_y(pts)
            label = f"{item['offset']:+.1f} mm"
            layer = f"slice_{item['offset']:+.1f}".replace("+", "p").replace("-", "m")
            slices.append({"offset": item["offset"], "points": pts, "label": label, "layer": layer})

        def contour_size(pts):
            if len(pts) == 0:
                return None
            size = pts.max(axis=0) - pts.min(axis=0)
            return float(size[0]), float(size[1])

        sizes = []
        for s in slices:
            size = contour_size(s["points"])
            if size:
                sizes.append(size)

        if sizes:
            widths_all = np.array([w for w, _ in sizes], dtype=float)
            heights_all = np.array([h for _, h in sizes], dtype=float)
            w_ref = float(np.median(widths_all))
            h_ref = float(np.median(heights_all))
            tol = 0.05
            kept = []
            dropped = 0
            for s in slices:
                size = contour_size(s["points"])
                if not size:
                    dropped += 1
                    continue
                w, h = size
                if w_ref > 0 and h_ref > 0:
                    w_ok = abs(w - w_ref) / w_ref <= tol
                    h_ok = abs(h - h_ref) / h_ref <= tol
                    if abs(float(s["offset"])) < 1e-9:
                        kept.append(s)
                    elif w_ok and h_ok:
                        kept.append(s)
                    else:
                        dropped += 1
                else:
                    kept.append(s)
            if kept:
                slices = kept
                print(
                    f"✓ Filter 5%: {len(slices)} Schnitte behalten, {dropped} verworfen "
                    f"(Referenz: {w_ref:.1f} × {h_ref:.1f} mm)"
                )
            else:
                print("• Hinweis: 5%-Filter wuerde alle Schnitte verwerfen, Filter deaktiviert.")

        widths = []
        heights = []
        widths_nonzero = []
        heights_nonzero = []
        for s in slices:
            pts = s["points"]
            if len(pts) == 0:
                continue
            size = pts.max(axis=0) - pts.min(axis=0)
            widths.append(float(size[0]))
            heights.append(float(size[1]))
            if abs(float(s["offset"])) > 1e-9:
                widths_nonzero.append(float(size[0]))
                heights_nonzero.append(float(size[1]))

        all_pts = np.concatenate([s["points"] for s in slices], axis=0)
        size = all_pts.max(axis=0) - all_pts.min(axis=0)
        print(f"✓ Abmessungen (ausgerichtet): {size[0]:.1f} × {size[1]:.1f} mm")
        if widths and heights:
            w_min, w_max = min(widths), max(widths)
            h_min, h_max = min(heights), max(heights)
            expected_count = int(2 * args.sides)
            if expected_count > 0:
                w_mean = float(sum(widths_nonzero) / expected_count)
                h_mean = float(sum(heights_nonzero) / expected_count)
            else:
                w_mean = float(np.mean(widths))
                h_mean = float(np.mean(heights))
            if expected_count > 0 and (len(widths_nonzero) != expected_count or len(heights_nonzero) != expected_count):
                print(
                    f"• Hinweis: Mittelwert nutzt {expected_count} Werte, "
                    f"vorhanden: {len(widths_nonzero)}"
                )
            print(
                f"✓ Breite: {w_min:.1f} .. {w_max:.1f} mm (Mittelwert: {w_mean:.1f} mm)"
            )
            print(
                f"✓ Hoehe: {h_min:.1f} .. {h_max:.1f} mm (Mittelwert: {h_mean:.1f} mm)"
            )
            stats = {
                "width_min": float(w_min),
                "width_max": float(w_max),
                "width_mean": float(w_mean),
                "height_min": float(h_min),
                "height_max": float(h_max),
                "height_mean": float(h_mean),
                "mean_expected_count": expected_count,
                "mean_actual_count": int(len(widths_nonzero)),
            }
        else:
            stats = None

        base = Path(args.output)
        json_path = base.with_suffix(".json")
        svg_path = base.with_suffix(".svg")
        png_path = base.with_suffix(".png")
        dxf_stack_path = base.with_name(f"{base.name}_stack").with_suffix(".dxf")
        dxf_mean_path = base.with_suffix(".dxf")

        data = {
            "unit": "mm",
            "step_mm": float(args.step),
            "sides": int(args.sides),
            "scale": float(args.scale),
            "bounds": {
                "min": all_pts.min(axis=0).tolist(),
                "max": all_pts.max(axis=0).tolist(),
            },
            "stats": {
                "width_mm_min": float(min(widths)) if widths else None,
                "width_mm_max": float(max(widths)) if widths else None,
                "width_mm_mean": float(np.mean(widths)) if widths else None,
                "height_mm_min": float(min(heights)) if heights else None,
                "height_mm_max": float(max(heights)) if heights else None,
                "height_mm_mean": float(np.mean(heights)) if heights else None,
            },
            "slices": [
                {"offset_mm": s["offset"], "vertices": s["points"].tolist()}
                for s in slices
            ],
        }
        with open(json_path, "w") as f:
            json.dump(data, f, indent=2)
        print(f"✓ JSON exportiert: {json_path}")

        export_svg(slices, svg_path)
        print(f"✓ SVG exportiert: {svg_path}")

        export_dxf_polylines(slices, dxf_stack_path)
        print(f"✓ DXF (Stack): {dxf_stack_path}")

        mean_pts = mean_contour(slices, n=400, smooth_window=9)
        mean_perimeter_mm = None
        if len(mean_pts) > 0:
            current = mean_pts.max(axis=0) - mean_pts.min(axis=0)
            width_mean = None
            height_mean = None
            if widths_nonzero:
                width_mean = float(sum(widths_nonzero) / len(widths_nonzero))
                height_mean = float(sum(heights_nonzero) / len(heights_nonzero))
            elif widths and heights:
                width_mean = float(sum(widths) / len(widths))
                height_mean = float(sum(heights) / len(heights))
            if width_mean is not None and height_mean is not None and current[0] > 0 and current[1] > 0:
                sx = width_mean / current[0]
                sy = height_mean / current[1]
                mean_pts = mean_pts * np.array([sx, sy], dtype=float)
            seg = np.diff(np.vstack([mean_pts, mean_pts[0]]), axis=0)
            mean_perimeter_mm = float(np.sum(np.linalg.norm(seg, axis=1)))
            export_dxf_polyline(mean_pts, dxf_mean_path, layer="mean_smoothed")
            print(f"✓ DXF (geglattet, Mittelwert aus allen Schnitten): {dxf_mean_path}")
        else:
            print("• Hinweis: Kein geglaetteter Mittelwert-Konturpfad erzeugt.")

        export_png(
            slices,
            png_path,
            stats=stats,
            picked_points=picked_aligned,
            mean_perimeter_mm=mean_perimeter_mm,
        )
        print(f"✓ PNG exportiert: {png_path}")

        print("\n✓ FERTIG!")
        return 0

    except Exception as e:
        print(f"\n✗ FEHLER: {e}")
        import traceback
        traceback.print_exc()
        return 1


if __name__ == "__main__":
    exit(main())
