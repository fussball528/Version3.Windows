#!/usr/bin/env python3
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path

import ezdxf
import numpy as np
from scipy.optimize import least_squares


def _close_if_needed(pts: list[tuple[float, float]]) -> list[tuple[float, float]]:
    if pts and pts[0] != pts[-1]:
        return pts + [pts[0]]
    return list(pts)


def _polyline_length(pts: list[tuple[float, float]], close: bool = False) -> float:
    work = _close_if_needed(pts) if close else pts
    return sum(
        math.hypot(work[i + 1][0] - work[i][0], work[i + 1][1] - work[i][1])
        for i in range(len(work) - 1)
    )


def _build_chain(lines: list, tol: float = 1e-3):
    if not lines:
        return None
    chain = list(lines[0])
    used = [False] * len(lines)
    used[0] = True
    changed = True
    while changed:
        changed = False
        for i, (a, b) in enumerate(lines):
            if used[i]:
                continue
            if math.hypot(chain[-1][0] - a[0], chain[-1][1] - a[1]) <= tol:
                chain.append(b)
            elif math.hypot(chain[-1][0] - b[0], chain[-1][1] - b[1]) <= tol:
                chain.append(a)
            elif math.hypot(chain[0][0] - b[0], chain[0][1] - b[1]) <= tol:
                chain.insert(0, a)
            elif math.hypot(chain[0][0] - a[0], chain[0][1] - a[1]) <= tol:
                chain.insert(0, b)
            else:
                continue
            used[i] = True
            changed = True
            break
    return chain if len(chain) >= 2 else None


def _read_polyline_raw(dxf_path: str) -> tuple[list[tuple[float, float]], bool]:
    doc = ezdxf.readfile(dxf_path)
    msp = doc.modelspace()
    candidates = []

    for e in msp.query("LWPOLYLINE"):
        pts = [(float(p[0]), float(p[1])) for p in e.get_points()]
        if len(pts) >= 2:
            candidates.append((pts, bool(e.closed)))

    for e in msp.query("POLYLINE"):
        pts = [(float(v.dxf.location.x), float(v.dxf.location.y)) for v in e.vertices]
        if len(pts) >= 2:
            candidates.append((pts, bool(getattr(e, "is_closed", False))))

    lines = []
    for e in msp.query("LINE"):
        s, t = e.dxf.start, e.dxf.end
        lines.append(((float(s[0]), float(s[1])), (float(t[0]), float(t[1]))))
    if lines:
        chain = _build_chain(lines)
        if chain:
            closed = math.hypot(chain[0][0] - chain[-1][0], chain[0][1] - chain[-1][1]) <= 1e-3
            candidates.append((chain, closed))

    if not candidates:
        raise ValueError(f"Keine Polylinie in {dxf_path} gefunden.")

    pts, closed = max(candidates, key=lambda c: _polyline_length(c[0], c[1]))
    if closed:
        pts = _close_if_needed(pts)
    return pts, closed


def _axis_x_from_pts(pts: list[tuple[float, float]]) -> float:
    xs = [p[0] for p in pts]
    return 0.5 * (min(xs) + max(xs))


def _dist(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def _lerp(a: tuple[float, float], b: tuple[float, float], t: float) -> tuple[float, float]:
    return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)


def _segment_axis_intersection(
    a: tuple[float, float], b: tuple[float, float], axis_x: float
) -> tuple[float, tuple[float, float]] | None:
    x0, y0 = a
    x1, y1 = b
    dx = x1 - x0
    if abs(dx) < 1e-12:
        if abs(x0 - axis_x) > 1e-9:
            return None
        return 0.5, ((x0 + x1) * 0.5, (y0 + y1) * 0.5)
    t = (axis_x - x0) / dx
    if 0.0 <= t <= 1.0:
        return t, (axis_x, y0 + t * (y1 - y0))
    return None


def _find_anchor_on_axis(
    pts: list[tuple[float, float]], axis_x: float
) -> tuple[list[tuple[float, float]], int, tuple[float, float], int]:
    hits: list[tuple[float, int, float, tuple[float, float]]] = []
    for i in range(len(pts) - 1):
        inter = _segment_axis_intersection(pts[i], pts[i + 1], axis_x)
        if inter is None:
            continue
        t, point = inter
        hits.append((point[1], i, t, point))

    if hits:
        _, seg_idx, t, anchor = min(hits, key=lambda item: item[0])
    else:
        ref = (axis_x, min(p[1] for p in pts))
        best = None
        for i in range(len(pts) - 1):
            a = pts[i]
            b = pts[i + 1]
            abx = b[0] - a[0]
            aby = b[1] - a[1]
            ab2 = abx * abx + aby * aby
            if ab2 <= 1e-12:
                t = 0.0
            else:
                t = ((ref[0] - a[0]) * abx + (ref[1] - a[1]) * aby) / ab2
                t = max(0.0, min(1.0, t))
            p = _lerp(a, b, t)
            d = _dist(ref, p)
            if best is None or d < best[0]:
                best = (d, i, t, p)
        if best is None:
            raise ValueError("Kein Fixpunkt auf der Polyline gefunden.")
        _, seg_idx, t, anchor = best
        anchor = (axis_x, anchor[1])

    new_pts = list(pts)
    eps = 1e-9
    if t <= eps:
        new_pts[seg_idx] = anchor
        anchor_idx = seg_idx
    elif t >= 1.0 - eps:
        new_pts[seg_idx + 1] = anchor
        anchor_idx = seg_idx + 1
    else:
        new_pts.insert(seg_idx + 1, anchor)
        anchor_idx = seg_idx + 1
    return new_pts, anchor_idx, anchor, seg_idx


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _subdivide_branch(
    branch: list[tuple[float, float]], step_mm: float
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    pts = np.asarray(branch, dtype=float)
    seg_vec = np.diff(pts, axis=0)
    seg_len = np.linalg.norm(seg_vec, axis=1)
    seg_ang = np.arctan2(seg_vec[:, 1], seg_vec[:, 0])

    lengths: list[float] = []
    ref_angles: list[float] = []
    parent_seg: list[int] = []
    boundary_after: list[bool] = []
    step_mm = max(4.0, float(step_mm))

    for i, L in enumerate(seg_len):
        n = max(1, int(round(float(L) / step_mm)))
        ds = float(L) / n
        for j in range(n):
            lengths.append(ds)
            ref_angles.append(float(seg_ang[i]))
            parent_seg.append(i)
            boundary_after.append(j == n - 1)

    return (
        pts[0].copy(),
        np.asarray(lengths, dtype=float),
        np.asarray(ref_angles, dtype=float),
        np.asarray(boundary_after, dtype=bool),
    )


def _angles_to_points(base: np.ndarray, lengths: np.ndarray, angles: np.ndarray) -> np.ndarray:
    pts = [base]
    cur = base.astype(float, copy=True)
    for ds, ang in zip(lengths, angles):
        cur = cur + np.asarray([ds * math.cos(float(ang)), ds * math.sin(float(ang))], dtype=float)
        pts.append(cur.copy())
    return np.asarray(pts, dtype=float)


def _solve_elastic_branch(
    branch: list[tuple[float, float]],
    target: tuple[float, float],
    step_mm: float = 6.0,
) -> np.ndarray:
    if len(branch) < 2:
        return np.asarray(branch, dtype=float)

    base, lengths, ref_angles, boundary_after = _subdivide_branch(branch, step_mm=step_mm)
    if len(lengths) == 0:
        return np.asarray(branch, dtype=float)

    tip = np.asarray(target, dtype=float)
    ref_turn = np.diff(ref_angles)
    boundary_idx = np.where(boundary_after[:-1])[0]
    internal_idx = np.where(~boundary_after[:-1])[0]
    total_len = max(float(np.sum(lengths)), 1e-9)
    s_mid = (np.cumsum(lengths) - 0.5 * lengths) / total_len

    theta0 = ref_angles.copy()

    def residuals(theta: np.ndarray) -> np.ndarray:
        pts = _angles_to_points(base, lengths, theta)
        end_err = pts[-1] - tip
        res: list[float] = [20.0 * float(end_err[0]), 20.0 * float(end_err[1])]

        if len(theta) >= 1:
            res.append(10.0 * _wrap_angle(float(theta[0] - ref_angles[0])))

        if len(theta) >= 2:
            dtheta = np.diff(theta)
            for i in boundary_idx:
                res.append(22.0 * _wrap_angle(float(dtheta[i] - ref_turn[i])))
            for i in internal_idx:
                res.append(0.2 * float(dtheta[i]))
            if len(dtheta) >= 2:
                ddtheta = np.diff(dtheta)
                for i, val in enumerate(ddtheta):
                    w = 4.0 + 16.0 * (1.0 - float(s_mid[min(i + 1, len(s_mid) - 1)]))
                    res.append(w * float(val))

        for i, ang in enumerate(theta):
            w = 0.08 + 0.18 * (1.0 - float(s_mid[min(i, len(s_mid) - 1)]))
            res.append(w * _wrap_angle(float(ang - ref_angles[i])))

        return np.asarray(res, dtype=float)

    result = least_squares(
        residuals,
        theta0,
        method="trf",
        ftol=1e-9,
        xtol=1e-9,
        gtol=1e-9,
        max_nfev=1200,
    )
    return _angles_to_points(base, lengths, result.x)


def _rotate_vector(vec: np.ndarray, angle_rad: float) -> np.ndarray:
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    return np.asarray([c * vec[0] - s * vec[1], s * vec[0] + c * vec[1]], dtype=float)


def _signed_angle(a: np.ndarray, b: np.ndarray) -> float:
    na = float(np.linalg.norm(a))
    nb = float(np.linalg.norm(b))
    if na <= 1e-12 or nb <= 1e-12:
        return 0.0
    au = a / na
    bu = b / nb
    cross = float(au[0] * bu[1] - au[1] * bu[0])
    dot = float(np.clip(np.dot(au, bu), -1.0, 1.0))
    return math.atan2(cross, dot)


def close_points(
    points: list[tuple[float, float]],
    frame_path: str | None = None,
    target_gap_mm: float = 3.0,
    lift_gain: float = 0.0,
) -> tuple[list[tuple[float, float]], dict]:
    was_closed = len(points) >= 2 and points[0] == points[-1]
    pts = list(points[:-1] if was_closed else points)
    if len(pts) < 4:
        raise ValueError("Zu wenige Punkte fuer Balkenmodell.")

    frame_pts: list[tuple[float, float]] | None = None
    if frame_path:
        try:
            frame_raw, frame_closed = _read_polyline_raw(frame_path)
            frame_pts = _close_if_needed(frame_raw) if frame_closed else list(frame_raw)
        except Exception:
            frame_pts = None

    axis_x = _axis_x_from_pts(frame_pts) if frame_pts else _axis_x_from_pts(pts)
    pts_with_anchor, anchor_idx, anchor_point, anchor_seg_idx = _find_anchor_on_axis(pts, axis_x)

    left_branch = [pts_with_anchor[i] for i in range(anchor_idx, -1, -1)]
    right_branch = [pts_with_anchor[i] for i in range(anchor_idx, len(pts_with_anchor))]
    if len(left_branch) < 2 or len(right_branch) < 2:
        raise ValueError("Fixpunkt teilt die offene Kontur nicht in zwei Arme.")

    if len(left_branch) < 3 or len(right_branch) < 3:
        raise ValueError("Zu wenige Armknoten fuer inneres Arm-Ziel.")

    left_tip = left_branch[-1]
    right_tip = right_branch[-1]
    left_node = left_branch[-2]
    right_node = right_branch[-2]

    target_y = 0.5 * (left_node[1] + right_node[1])
    if abs(lift_gain) > 1e-12:
        current_gap = abs(right_node[0] - left_node[0])
        target_y += float(lift_gain) * max(0.0, current_gap - float(target_gap_mm))

    half_gap = 0.5 * float(target_gap_mm)
    left_target = (axis_x - half_gap, target_y)
    right_target = (axis_x + half_gap, target_y)

    elastic_step_mm = 6.0
    left_core = left_branch[:-1]
    right_core = right_branch[:-1]
    left_elastic = _solve_elastic_branch(left_core, left_target, step_mm=elastic_step_mm)
    right_elastic = _solve_elastic_branch(right_core, right_target, step_mm=elastic_step_mm)

    left_orig_last = np.asarray(left_tip, dtype=float) - np.asarray(left_node, dtype=float)
    right_orig_last = np.asarray(right_tip, dtype=float) - np.asarray(right_node, dtype=float)
    left_orig_prev = np.asarray(left_node, dtype=float) - np.asarray(left_branch[-3], dtype=float)
    right_orig_prev = np.asarray(right_node, dtype=float) - np.asarray(right_branch[-3], dtype=float)
    left_new_prev = left_elastic[-1] - left_elastic[-2]
    right_new_prev = right_elastic[-1] - right_elastic[-2]
    left_rot = _signed_angle(left_orig_prev, left_new_prev)
    right_rot = _signed_angle(right_orig_prev, right_new_prev)
    left_tip_new = left_elastic[-1] + _rotate_vector(left_orig_last, left_rot)
    right_tip_new = right_elastic[-1] + _rotate_vector(right_orig_last, right_rot)
    left_full = np.vstack([left_elastic, left_tip_new[None, :]])
    right_full = np.vstack([right_elastic, right_tip_new[None, :]])

    out_arr = np.vstack([left_full[:0:-1], right_full])
    out = [(float(p[0]), float(p[1])) for p in out_arr]

    out_lengths = np.linalg.norm(np.diff(out_arr, axis=0), axis=1)
    max_seg = float(np.max(out_lengths)) if len(out_lengths) else 0.0
    min_seg = float(np.min(out_lengths)) if len(out_lengths) else 0.0

    meta = {
        "model": "beam_elastica_v3",
        "axis_x": axis_x,
        "anchor_point": anchor_point,
        "anchor_segment_index0": int(anchor_seg_idx),
        "left_tip": left_tip,
        "right_tip": right_tip,
        "left_node": left_node,
        "right_node": right_node,
        "left_target": left_target,
        "right_target": right_target,
        "target_gap_mm": float(target_gap_mm),
        "old_gap_mm": abs(right_node[0] - left_node[0]),
        "new_gap_mm": abs(float(right_elastic[-1, 0] - left_elastic[-1, 0])),
        "input_closed": was_closed,
        "input_length_mm": _polyline_length(pts, close=False),
        "output_length_mm": _polyline_length(out, close=False),
        "lift_mm": float(target_y - 0.5 * (left_tip[1] + right_tip[1])),
        "samples_left": int(len(left_elastic)),
        "samples_right": int(len(right_elastic)),
        "elastic_step_mm": elastic_step_mm,
        "min_segment_mm": min_seg,
        "max_segment_mm": max_seg,
    }
    return out, meta


def write_dxf(out_path: str | Path, points: list, closed: bool = False) -> Path:
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    doc = ezdxf.new(setup=True)
    msp = doc.modelspace()
    if "BEAM_CLOSED" not in doc.layers:
        doc.layers.new("BEAM_CLOSED", dxfattribs={"color": 3})
    pts = _close_if_needed(points) if closed else list(points)
    msp.add_lwpolyline(pts, dxfattribs={"layer": "BEAM_CLOSED"}, close=closed)
    doc.saveas(out)
    return out


def run_pipeline(
    frame_path: str,
    lock_path: str,
    out_dxf: str,
    target_gap_mm: float = 3.0,
    lift_gain: float = 0.0,
) -> dict:
    pts, closed = _read_polyline_raw(lock_path)
    out_pts, meta = close_points(
        pts,
        frame_path=frame_path,
        target_gap_mm=target_gap_mm,
        lift_gain=lift_gain,
    )
    out_path = write_dxf(out_dxf, out_pts, closed=closed)
    meta["out_dxf"] = os.path.abspath(str(out_path))
    meta_path = Path(out_dxf).with_name(Path(out_dxf).stem + "_meta.json")
    meta_path.write_text(json.dumps(meta, indent=2, default=str), encoding="utf-8")
    return {
        "ok": True,
        "points": out_pts,
        "meta": meta,
        "out_dxf": str(out_path),
        "meta_path": str(meta_path),
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--frame", required=True)
    ap.add_argument("--lock", required=True)
    ap.add_argument("--out", default="beam_closed.dxf")
    ap.add_argument("--gap", type=float, default=3.0)
    ap.add_argument("--lift-gain", type=float, default=0.0)
    args = ap.parse_args()
    res = run_pipeline(
        args.frame,
        args.lock,
        args.out,
        target_gap_mm=args.gap,
        lift_gain=args.lift_gain,
    )
    print(json.dumps({k: v for k, v in res.items() if k != "points"}, indent=2))


if __name__ == "__main__":
    main()
