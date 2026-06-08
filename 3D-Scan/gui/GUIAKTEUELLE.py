import os
import sys
import json
import re
from pathlib import Path

import numpy as np

# Tkinter VOR PyVista/VTK initialisieren – verhindert Cocoa-Crash auf macOS 15
import tkinter as _tk_mod
try:
    _tk_root = _tk_mod.Tk()
    _tk_root.withdraw()
except Exception:
    _tk_root = None

import pyvista as pv
import shlex
import subprocess
import trimesh

# Ensure project root is on sys.path so Querrschnitt_Stack can be imported
ROOT_DIR = Path(__file__).resolve().parents[1]
PROJECT_ROOT = Path(__file__).resolve().parents[2]
LAST_EXPORT_FILE = PROJECT_ROOT / "last_querschnitt_export.txt"
MONTAGEART_DEFAULT = "2"
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

import Querrschnitt_Stack as qs


def _env_bool(name: str, default: bool = True) -> bool:
    raw = os.environ.get(name)
    if raw is None:
        return bool(default)
    return str(raw).strip().lower() not in ("0", "false", "no", "nein", "off", "aus")


def _env_float(name: str, default: float) -> float:
    try:
        value = float(os.environ.get(name, default))
        return value if np.isfinite(value) else float(default)
    except Exception:
        return float(default)


def _env_int(name: str, default: int) -> int:
    try:
        return int(os.environ.get(name, default))
    except Exception:
        return int(default)


def _env_side_mode(name: str, default: str = "both") -> str:
    value = str(os.environ.get(name, default) or "").strip().lower()
    return value if value in ("both", "plus", "minus") else default


def _as_bool(value, default: bool = True) -> bool:
    if isinstance(value, bool):
        return value
    if value is None:
        return bool(default)
    return str(value).strip().lower() not in ("0", "false", "no", "nein", "off", "aus")


POLYGONFIRST_ENFORCE_SYMMETRY = _env_bool("POLYGONFIRST_ENFORCE_SYMMETRY", True)


def _sanitize_export_name(raw: str | None) -> str:
    name = (raw or "").strip()
    if not name:
        return ""
    name = re.sub(r"[^A-Za-z0-9_-]+", "_", name)
    return re.sub(r"_+", "_", name).strip("_")


def _get_polygonfirst_export_context(source_path: str | None) -> tuple[Path, str]:
    source = Path(source_path).expanduser() if source_path else None
    out_raw = os.environ.get("POLYGONFIRST_OUTPUT_DIR", "").strip()
    if out_raw:
        out_dir = Path(out_raw).expanduser()
    elif source is not None:
        out_dir = source.parent
    else:
        out_dir = Path.cwd()

    name = _sanitize_export_name(os.environ.get("POLYGONFIRST_PROJECT_NAME", ""))
    if not name:
        name = _sanitize_export_name(source.stem if source is not None else "") or "querschnitt"
    return out_dir, name


def normalize_montageart(value):
    raw = str(value).strip() if value is not None else ""
    return "1" if raw == "1" else "2"


def is_valid_montageart(value) -> bool:
    return str(value).strip() in ("1", "2")


def normalize(v, eps=1e-12):
    n = float(np.linalg.norm(v))
    if not np.isfinite(n) or n < eps:
        return v
    return v / n


def rotation_matrix_from_vectors(a, b):
    """Return R so that R @ a = b."""
    a = normalize(np.asarray(a, dtype=float))
    b = normalize(np.asarray(b, dtype=float))
    v = np.cross(a, b)
    c = float(np.dot(a, b))
    s = float(np.linalg.norm(v))

    if s < 1e-12:
        if c > 0:
            return np.eye(3)
        # 180° rotation around any axis orthogonal to a
        axis = np.array([1.0, 0.0, 0.0])
        if abs(a[0]) > 0.9:
            axis = np.array([0.0, 1.0, 0.0])
        axis = normalize(np.cross(a, axis))
        K = np.array([[0, -axis[2], axis[1]],
                      [axis[2], 0, -axis[0]],
                      [-axis[1], axis[0], 0]])
        return np.eye(3) + 2.0 * (K @ K)

    K = np.array([[0, -v[2], v[1]],
                  [v[2], 0, -v[0]],
                  [-v[1], v[0], 0]])
    R = np.eye(3) + K + (K @ K) * ((1.0 - c) / (s * s))
    return R


def _pv_text(pl, text, position, font_size, **kw):
    """add_text mit schwarzer Schrift auf weißem Hintergrunds-Block."""
    actor = pl.add_text(text, position=position, font_size=font_size,
                        color="black", **kw)
    try:
        tp = actor.GetTextProperty()
        tp.SetBackgroundColor(1.0, 1.0, 1.0)
        tp.SetBackgroundOpacity(1.0)
    except Exception:
        pass
    return actor


# ── Querschnitt polygon helpers ───────────────────────────────────────────────

def _make_symmetric(pts: np.ndarray) -> np.ndarray:
    """Nur die rechte Hälfte (x ≥ 0) nehmen und spiegeln → exakt symmetrisches Polygon.
    Der alte Ansatz (alle Punkte + Spiegel) erzeugte ein Zickzack-Polygon."""
    pts = np.asarray(pts, dtype=float).copy()
    pts[:, 0] -= float(pts[:, 0].mean())   # x-Schwerpunkt auf 0
    # Rechte Hälfte: x ≥ 0, von oben nach unten sortiert
    right = pts[pts[:, 0] >= 0]
    if len(right) < 3:
        right = pts.copy()
        right[:, 0] = np.abs(right[:, 0])
    right = right[np.argsort(-right[:, 1])]  # absteigendes y: oben → unten
    right[:, 0] = np.abs(right[:, 0])        # x sicherheitshalber positiv
    # Linke Hälfte = Spiegel, von unten nach oben
    left = right[::-1].copy()
    left[:, 0] = -left[:, 0]
    # Kombinieren – mittlere Achsenpunkte (Anfang/Ende von right) nicht doppeln
    return np.vstack([right, left[1:-1]])


def _force_symmetric(nodes: np.ndarray) -> np.ndarray:
    """Feinkorrektur nach dem Resampling: Knotenpaare (xi,yi) ↔ (−xi,yi) exakt angleichen."""
    nodes = nodes.copy()
    n = len(nodes)
    used = [False] * n
    result = nodes.copy()
    for i in range(n):
        if used[i]:
            continue
        xi, yi = float(nodes[i, 0]), float(nodes[i, 1])
        if abs(xi) < 0.5:          # Achsenpunkt – auf x=0 setzen
            result[i, 0] = 0.0
            used[i] = True
            continue
        best_j, best_d = -1, float('inf')
        for j in range(n):
            if j == i or used[j]:
                continue
            d = (float(nodes[j, 0]) + xi) ** 2 + (float(nodes[j, 1]) - yi) ** 2
            if d < best_d:
                best_d = d
                best_j = j
        if best_j >= 0:
            xj, yj = float(nodes[best_j, 0]), float(nodes[best_j, 1])
            avg_x = (abs(xi) + abs(xj)) / 2.0
            avg_y = (yi + yj) / 2.0
            result[i]      = [ avg_x if xi > 0 else -avg_x,  avg_y]
            result[best_j] = [-avg_x if xi > 0 else  avg_x,  avg_y]
            used[i] = True
            used[best_j] = True
    return result


def _resample_polygon(pts: np.ndarray, n: int) -> np.ndarray:
    """Resample a closed polygon to n evenly-spaced nodes."""
    pts = np.asarray(pts, dtype=float)
    if not np.allclose(pts[0], pts[-1], atol=1e-9):
        pts = np.vstack([pts, pts[0]])
    diffs = np.diff(pts, axis=0)
    seg_lens = np.sqrt((diffs ** 2).sum(axis=1))
    cum = np.concatenate([[0.0], np.cumsum(seg_lens)])
    total = float(cum[-1])
    if total < 1e-9 or n < 3:
        return pts[:max(3, n)].copy()
    targets = np.linspace(0.0, total, n, endpoint=False)
    result = np.empty((n, 2), dtype=float)
    for i, t in enumerate(targets):
        idx = int(np.searchsorted(cum, t, side='right')) - 1
        idx = min(max(idx, 0), len(cum) - 2)
        s0, s1 = float(cum[idx]), float(cum[idx + 1])
        alpha = (t - s0) / (s1 - s0) if (s1 - s0) > 1e-12 else 0.0
        result[i] = pts[idx] * (1.0 - alpha) + pts[idx + 1] * alpha
    return result


def _resample_polygon_adaptive(pts: np.ndarray, n: int,
                                curvature_weight: float = 4.0) -> np.ndarray:
    """Resample polygon with nodes concentrated in high-curvature regions.

    Knoten werden dichter gesetzt wo der Querschnitt stärker gebogen ist,
    damit das Polygon die Form besser abbildet.
    """
    pts = np.asarray(pts, dtype=float)
    if len(pts) < 3 or n < 3:
        return _resample_polygon(pts, n)
    # Geschlossenes Polygon
    closed = pts if np.allclose(pts[0], pts[-1], atol=1e-9) else np.vstack([pts, pts[0]])
    diffs = np.diff(closed, axis=0)
    seg_lens = np.sqrt((diffs ** 2).sum(axis=1))
    if seg_lens.sum() < 1e-9:
        return _resample_polygon(pts, n)
    num_segs = len(seg_lens)
    # Krümmung an jedem Punkt = Drehwinkel zwischen einlaufendem und auslaufendem Segment
    kappa = np.zeros(num_segs)
    for i in range(num_segs):
        v_in  = diffs[i - 1]
        v_out = diffs[i]
        l_in, l_out = seg_lens[i - 1], seg_lens[i]
        if l_in > 1e-12 and l_out > 1e-12:
            cos_a = float(np.clip(np.dot(v_in, v_out) / (l_in * l_out), -1.0, 1.0))
            kappa[i] = np.pi - np.arccos(cos_a)  # 0 = gerade, π = U-Kurve
    # Gewicht pro Segment = Länge × (1 + w × normierte Krümmung)
    kappa_norm = kappa / (kappa.max() + 1e-9)
    seg_weight = seg_lens * (1.0 + curvature_weight * kappa_norm)
    cum_w = np.concatenate([[0.0], np.cumsum(seg_weight)])
    total_w = float(cum_w[-1])
    targets = np.linspace(0.0, total_w, n, endpoint=False)
    result = np.empty((n, 2), dtype=float)
    for i, t in enumerate(targets):
        idx = int(np.searchsorted(cum_w, t, side='right')) - 1
        idx = min(max(idx, 0), len(cum_w) - 2)
        s0, s1 = float(cum_w[idx]), float(cum_w[idx + 1])
        alpha = (t - s0) / (s1 - s0) if (s1 - s0) > 1e-12 else 0.0
        result[i] = closed[idx] * (1.0 - alpha) + closed[idx + 1] * alpha
    return result


def _right_outer_envelope_chain(pts: np.ndarray, max_samples: int = 500) -> np.ndarray:
    """Build top-axis -> right outer envelope -> bottom-axis from a raw contour."""
    pts = np.asarray(pts, dtype=float)
    if len(pts) < 3:
        return pts.copy()

    centered = pts.copy()
    centered[:, 0] -= float(np.mean(centered[:, 0]))
    y_vals = centered[:, 1]
    top_y = float(np.max(y_vals))
    bot_y = float(np.min(y_vals))
    y_span = top_y - bot_y
    if y_span <= 1e-9:
        return np.column_stack([np.abs(centered[:, 0]), centered[:, 1]])

    # Preserve the real top/bottom points nearest the symmetry axis. Without
    # these fixed axis nodes, the mirrored polygon closes with a flat chord.
    end_band = max(0.5, 0.08 * y_span)
    top_candidates = centered[centered[:, 1] >= top_y - end_band]
    bot_candidates = centered[centered[:, 1] <= bot_y + end_band]
    top_axis_src = top_candidates[int(np.argmin(np.abs(top_candidates[:, 0])))] if len(top_candidates) else centered[int(np.argmax(centered[:, 1]))]
    bot_axis_src = bot_candidates[int(np.argmin(np.abs(bot_candidates[:, 0])))] if len(bot_candidates) else centered[int(np.argmin(centered[:, 1]))]
    top_axis = np.array([0.0, float(top_axis_src[1])], dtype=float)
    bot_axis = np.array([0.0, float(bot_axis_src[1])], dtype=float)

    env = np.column_stack([np.abs(centered[:, 0]), centered[:, 1]])
    # Keep side envelope away from the axis caps; the caps are explicit nodes.
    env = env[(env[:, 1] < top_axis[1] - 1e-6) & (env[:, 1] > bot_axis[1] + 1e-6)]
    if len(env) < 2:
        return np.vstack([top_axis, bot_axis])
    order = np.argsort(-env[:, 1])
    env = env[order]

    side_span = float(np.max(env[:, 1]) - np.min(env[:, 1]))
    if side_span <= 1e-9:
        return np.vstack([top_axis, env[:1], bot_axis])

    bins = int(min(max_samples, max(40, min(len(env), 300))))
    y_max = float(np.max(env[:, 1]))
    y_min = float(np.min(env[:, 1]))
    edges = np.linspace(y_max, y_min, bins + 1)

    picked: list[np.ndarray] = []
    for i in range(bins):
        hi = edges[i]
        lo = edges[i + 1]
        if i == bins - 1:
            mask = (env[:, 1] <= hi) & (env[:, 1] >= lo)
        else:
            mask = (env[:, 1] <= hi) & (env[:, 1] > lo)
        group = env[mask]
        if len(group) == 0:
            continue
        picked.append(group[int(np.argmax(group[:, 0]))].copy())

    if len(picked) < 3:
        picked = [p.copy() for p in env]
    chain = np.asarray(picked, dtype=float)
    chain = chain[np.argsort(-chain[:, 1])]

    # Collapse near-duplicate y rows, keeping the outermost x.
    compact: list[np.ndarray] = []
    y_tol = max(1e-6, y_span * 1e-4)
    for p in chain:
        if compact and abs(float(p[1]) - float(compact[-1][1])) <= y_tol:
            if float(p[0]) > float(compact[-1][0]):
                compact[-1] = p.copy()
        else:
            compact.append(p.copy())

    if compact:
        return np.vstack([top_axis, np.asarray(compact, dtype=float), bot_axis])
    return np.vstack([top_axis, bot_axis])


def _segment_deviation_score(chain: np.ndarray, i0: int, i1: int) -> tuple[float, int, float]:
    """Return score, best point index, and remaining inside deficit for one segment."""
    if i1 <= i0 + 1:
        return 0.0, -1, 0.0
    a = chain[i0]
    b = chain[i1]
    ab = b - a
    ab_len2 = float(np.dot(ab, ab))
    best_score = 0.0
    best_idx = -1
    max_inside = 0.0

    y0 = float(a[1])
    y1 = float(b[1])
    for idx in range(i0 + 1, i1):
        p = chain[idx]
        if abs(y1 - y0) > 1e-12:
            t_y = float((p[1] - y0) / (y1 - y0))
            t_y = max(0.0, min(1.0, t_y))
        else:
            t_y = 0.0
        x_on_seg = float(a[0] + t_y * (b[0] - a[0]))
        inside = max(0.0, float(p[0]) - x_on_seg)
        max_inside = max(max_inside, inside)

        if ab_len2 > 1e-12:
            t = float(np.clip(np.dot(p - a, ab) / ab_len2, 0.0, 1.0))
            q = a + t * ab
            perp = float(np.linalg.norm(p - q))
        else:
            perp = float(np.linalg.norm(p - a))

        # Innenabschneiden ist deutlich schlimmer als normaler Formfehler.
        score = max(perp, inside * 4.0)
        if score > best_score:
            best_score = score
            best_idx = idx

    return best_score, best_idx, max_inside


def _shape_faithful_symmetric_polygon(
    pts: np.ndarray,
    total_nodes: int,
    outer_clearance_mm: float = 0.6,
) -> np.ndarray:
    """Create a symmetric edit polygon with non-uniform, shape-critical nodes.

    The simplified right side is chosen by maximum contour deviation and
    inside-cut deficit, then shifted outward enough that straight segments do
    not shrink the original contour as aggressively.
    """
    raw = np.asarray(pts, dtype=float)
    if len(raw) < 3:
        return raw.copy()

    right = _right_outer_envelope_chain(raw)
    if len(right) < 3:
        return _force_symmetric(_resample_polygon_adaptive(_make_symmetric(raw), total_nodes))

    right_target = max(4, int(total_nodes // 2 + 1))
    right_target = min(right_target, len(right))
    selected: set[int] = {0, len(right) - 1}

    while len(selected) < right_target:
        ordered = sorted(selected)
        best_score = 0.0
        best_idx = -1
        for a, b in zip(ordered[:-1], ordered[1:]):
            score, idx, _inside = _segment_deviation_score(right, a, b)
            if idx >= 0 and score > best_score:
                best_score = score
                best_idx = idx
        if best_idx < 0:
            break
        selected.add(best_idx)

    idxs = sorted(selected)
    simp = right[idxs].copy()

    node_shift = np.zeros(len(simp), dtype=float)
    idx_to_pos = {idx: pos for pos, idx in enumerate(idxs)}
    for a, b in zip(idxs[:-1], idxs[1:]):
        _score, _idx, inside = _segment_deviation_score(right, a, b)
        if inside <= 1e-9:
            continue
        pa = idx_to_pos[a]
        pb = idx_to_pos[b]
        shift = min(max(0.0, inside) + max(0.0, outer_clearance_mm), 4.0)
        node_shift[pa] = max(node_shift[pa], shift)
        node_shift[pb] = max(node_shift[pb], shift)

    if np.max(node_shift) <= 1e-9 and outer_clearance_mm > 0:
        node_shift[:] = float(outer_clearance_mm)
    if len(node_shift) >= 2:
        node_shift[0] = 0.0
        node_shift[-1] = 0.0
    simp[:, 0] = np.maximum(0.0, simp[:, 0] + node_shift)
    if len(simp) >= 2 and outer_clearance_mm > 0:
        simp[0, 1] += float(outer_clearance_mm)
        simp[-1, 1] -= float(outer_clearance_mm)

    left = simp[::-1].copy()
    left[:, 0] *= -1.0
    full = np.vstack([simp, left[1:-1]])
    return _force_symmetric(full)


def _shape_faithful_asymmetric_polygon(pts: np.ndarray, total_nodes: int) -> np.ndarray:
    """Reduce the complete contour without mirroring or pairing any nodes."""
    raw = np.asarray(pts, dtype=float)
    if len(raw) < 3:
        return raw.copy()
    if np.allclose(raw[0], raw[-1], atol=1e-9):
        raw = raw[:-1]
    target = max(3, min(int(total_nodes), len(raw)))
    if len(raw) <= target:
        return raw.copy()

    # Start with well-separated contour anchors, then add the point with the
    # largest deviation from the currently simplified contour.
    anchors = np.linspace(0, len(raw), min(4, target), endpoint=False).astype(int)
    selected: set[int] = {int(i) for i in anchors}
    while len(selected) < target:
        ordered = sorted(selected)
        best_score = -1.0
        best_idx = -1
        for pos, start in enumerate(ordered):
            end = ordered[(pos + 1) % len(ordered)]
            indices = []
            idx = (start + 1) % len(raw)
            while idx != end:
                indices.append(idx)
                idx = (idx + 1) % len(raw)
            if not indices:
                continue

            a = raw[start]
            b = raw[end]
            ab = b - a
            ab_len2 = float(np.dot(ab, ab))
            for idx in indices:
                p = raw[idx]
                if ab_len2 > 1e-12:
                    t = float(np.clip(np.dot(p - a, ab) / ab_len2, 0.0, 1.0))
                    distance = float(np.linalg.norm(p - (a + t * ab)))
                else:
                    distance = float(np.linalg.norm(p - a))
                if distance > best_score:
                    best_score = distance
                    best_idx = idx
        if best_idx < 0:
            break
        selected.add(best_idx)

    result = raw[sorted(selected)]
    if len(result) < target:
        return _resample_polygon_adaptive(raw, target)
    return result


def _rotate_pts_2d(
    pts: np.ndarray,
    deg: float,
    center: "np.ndarray | None" = None,
) -> np.ndarray:
    """Rotate 2D points around centroid (or given center)."""
    pts = np.asarray(pts, dtype=float)
    c = pts.mean(axis=0) if center is None else np.asarray(center, dtype=float)
    rad = np.radians(float(deg))
    cos_a, sin_a = float(np.cos(rad)), float(np.sin(rad))
    R = np.array([[cos_a, -sin_a], [sin_a, cos_a]], dtype=float)
    return (R @ (pts - c).T).T + c


class _QuerschnittStartDialog:
    """
    Vorschalt-Dialog: Achse + Klebeseite bestätigen, dann Editor öffnen
    oder Original direkt übernehmen.
    """

    def __init__(self, tk_root, axis_rec: str, side_rec: str, has_lock_side: bool):
        self._root = tk_root
        self._axis_var = _tk_mod.StringVar(value=axis_rec)
        self._side_var = _tk_mod.StringVar(value=side_rec)
        self._action: "str | None" = None   # "edit" | "original" | None
        self._build(axis_rec, side_rec, has_lock_side)

    def _build(self, axis_rec: str, side_rec: str, has_lock_side: bool):
        self.window = _tk_mod.Toplevel(self._root)
        self.window.title("Querschnitt – Ausrichtung wählen")
        self.window.geometry("440x310")
        self.window.resizable(False, False)
        self.window.protocol("WM_DELETE_WINDOW", self._on_cancel)

        pad = dict(padx=16, pady=6)

        # Titel
        _tk_mod.Label(
            self.window,
            text="Ausrichtung des Querschnitt-Polygons",
            font=("Helvetica", 12, "bold"),
        ).pack(anchor="w", **pad)

        # Empfehlung
        rec_axis = "Vertikal" if axis_rec == "vertical" else "Horizontal"
        rec_side = "Unten" if side_rec == "u" else "Oben"
        if has_lock_side:
            rec_text = (
                f"Empfehlung: Achse = {rec_axis}, Klebeseite = {rec_side}\n"
                "(abgeleitet aus dem im 3D-Tool gewählten Klebeseiten-Punkt)"
            )
            rec_color = "#1b5e20"
        else:
            rec_text = "Kein Klebeseiten-Punkt vorhanden – Standard-Ausrichtung."
            rec_color = "#555555"
        _tk_mod.Label(
            self.window,
            text=rec_text,
            fg=rec_color,
            justify="left",
            font=("Helvetica", 9),
        ).pack(anchor="w", padx=16, pady=(0, 8))

        # Achse
        f_axis = _tk_mod.LabelFrame(self.window, text="Achse", padx=8, pady=4)
        f_axis.pack(fill="x", padx=16, pady=4)
        for val, lbl in (("vertical", "Vertikal"), ("horizontal", "Horizontal")):
            _tk_mod.Radiobutton(
                f_axis, text=lbl, variable=self._axis_var, value=val
            ).pack(side="left", padx=8)

        # Klebeseite
        f_side = _tk_mod.LabelFrame(self.window, text="Klebeseite", padx=8, pady=4)
        f_side.pack(fill="x", padx=16, pady=4)
        for val, lbl in (("u", "Unten (Standard)"), ("o", "Oben")):
            _tk_mod.Radiobutton(
                f_side, text=lbl, variable=self._side_var, value=val
            ).pack(side="left", padx=8)

        # Buttons
        bf = _tk_mod.Frame(self.window)
        bf.pack(fill="x", padx=16, pady=(12, 8))
        _tk_mod.Button(bf, text="Abbrechen", command=self._on_cancel
                       ).pack(side="left")
        _tk_mod.Button(
            bf, text="Original direkt verwenden",
            command=self._on_original,
        ).pack(side="left", padx=8)
        _tk_mod.Button(
            bf, text="Bearbeiten…",
            command=self._on_edit,
            bg="#c3e6cb",
        ).pack(side="right")

    def _on_edit(self):
        self._action = "edit"
        self.window.destroy()

    def _on_original(self):
        self._action = "original"
        self.window.destroy()

    def _on_cancel(self):
        self._action = None
        self.window.destroy()

    @property
    def result(self) -> "tuple[str | None, str, str]":
        return self._action, self._axis_var.get(), self._side_var.get()


class _QuerschnittTkEditor:
    """
    Tkinter-Toplevel-Editor für den Rahmen-Querschnitt.
    Gleiches Styling wie PolygonNodeEditor in GUI_Fusion_PolygonFirst.py.
    """

    _NODE_R       = 5
    _PICK_PX      = 14
    _PAD_PX       = 28
    _AXIS_FINISH_PX = 28   # größerer Snap-Radius für den Abschluss-Klick

    def __init__(self, ed: "QuerschnittNodeEditorSplit", tk_root: "_tk_mod.Tk"):
        self._ed = ed
        self._root = tk_root
        self._preview_mode = bool(getattr(ed, "_preview_first", False))
        self._drag_idx: "int | None" = None
        self._node_canvas_pos: "list[tuple[float,float]]" = []
        self._bounds = (-100.0, 100.0, -100.0, 100.0)
        self._transform = (1.0, 0.0, 0.0, 600.0)
        self._draw_mode: bool = False
        self._sym_mode: bool = False
        self._sym_drag: bool = False   # gespiegeltes Ziehen nach sym. Zeichnen
        self._axis_pick_mode: bool = False
        self._axis_pick_points: "list[tuple[float, float]]" = []
        self._saved_nodes: "np.ndarray | None" = None
        self._pan_start: "tuple[int,int] | None" = None
        self._build()

    # ─── Fenster aufbauen ─────────────────────────────────────────────────────

    def _build(self):
        self.window = _tk_mod.Toplevel(self._root)
        achse_lbl = "Horizontal" if self._ed._axis_choice == "horizontal" else "Vertikal"
        seite_lbl = "Oben" if self._ed._side_flag == "o" else "Unten"
        self.window.title(
            f"Querschnitt-Editor  —  Achse: {achse_lbl}  |  Klebeseite: {seite_lbl}"
        )
        self.window.geometry("1200x860")
        self.window.minsize(800, 600)
        self.window.protocol("WM_DELETE_WINDOW", self._on_cancel)

        F, FS = "Helvetica", 12   # Basis-Schriftgröße (+50 % gegenüber vorher)

        # ── Hauptlayout: linke Sidebar + rechter Canvas-Bereich ──────────────
        main = _tk_mod.Frame(self.window)
        main.pack(fill="both", expand=True)

        # ── Linke Sidebar ─────────────────────────────────────────────────────
        left = _tk_mod.Frame(main, width=220, bg="#f0f0f0", relief="raised", bd=1)
        left.pack(side="left", fill="y", padx=(4, 2), pady=4)
        left.pack_propagate(False)

        def mkbtn(parent, text, cmd, **kw):
            b = _tk_mod.Button(parent, text=text, command=cmd, font=(F, FS), **kw)
            b.pack(fill="x", padx=5, pady=3)
            return b

        def gbtn2(parent, r, c, text, cmd, **kw):
            b = _tk_mod.Button(parent, text=text, command=cmd, font=(F, FS), **kw)
            b.grid(row=r, column=c, padx=3, pady=3, sticky="ew")
            return b

        # ── Gruppe ① Ausrichten (Klebeseite, Achse, Rotation) ────────────────
        g1 = _tk_mod.LabelFrame(left, text="① Ausrichten",
                                 font=(F, 10), padx=5, pady=4, bg="#f0f0f0")
        g1.pack(fill="x", padx=6, pady=(14, 8))
        seite = "Oben" if self._ed._side_flag == "o" else "Unten"
        self._btn_side = mkbtn(g1, f"Klebeseite: {seite}", self._on_side_toggle)
        achse = "Horizontal" if self._ed._axis_choice == "horizontal" else "Vertikal"
        self._btn_axis = mkbtn(g1, f"Achse: {achse}", self._on_axis_toggle)
        self._btn_ref_axis = mkbtn(g1, "Referenzachse setzen", self._on_toggle_axis_pick)
        rot_row = _tk_mod.Frame(g1, bg="#f0f0f0")
        rot_row.pack(fill="x", padx=2, pady=2)
        rot_row.columnconfigure(0, weight=1)
        rot_row.columnconfigure(1, weight=1)
        gbtn2(rot_row, 0, 0, "−1°", lambda: self._on_rotate(-1.0))
        gbtn2(rot_row, 0, 1, "+1°", lambda: self._on_rotate(+1.0))

        # ── Vorschau-Entscheidung ─────────────────────────────────────────────
        self._preview_frame = _tk_mod.LabelFrame(
            left, text="Vorschau",
            font=(F, 10), padx=5, pady=4, bg="#f0f0f0"
        )
        self._preview_frame.pack(fill="x", padx=6, pady=(0, 8))
        _tk_mod.Label(
            self._preview_frame,
            text="Querschnitt prüfen, Achse/Klebeseite wählen.",
            justify="left", wraplength=185,
            font=(F, 9), bg="#f0f0f0",
        ).pack(fill="x", padx=5, pady=(2, 4))
        mkbtn(self._preview_frame, "✓ So übernehmen", self._on_preview_accept,
              bg="#c8e6c9")
        mkbtn(self._preview_frame, "Knoten bearbeiten", self._on_preview_edit,
              bg="#bbdefb")

        # ── Gruppe Anpassungen (Knoten, Original, Sym-Schalter) ───────────────
        self._edit_groups: list[object] = []
        g3 = _tk_mod.LabelFrame(left, text="Anpassungen",
                                 font=(F, 10), padx=5, pady=4, bg="#f0f0f0")
        g3.pack(fill="x", padx=6, pady=(0, 8))
        self._edit_groups.append(g3)
        kn_row = _tk_mod.Frame(g3, bg="#f0f0f0")
        kn_row.pack(fill="x", padx=2, pady=2)
        kn_row.columnconfigure(0, weight=1)
        kn_row.columnconfigure(1, weight=1)
        gbtn2(kn_row, 0, 0, "−5 Kn.", lambda: self._on_change_n(-5))
        gbtn2(kn_row, 0, 1, "+5 Kn.", lambda: self._on_change_n(+5))
        mkbtn(g3, "Original", self._on_use_original, bg="#fce4ec")
        # Symmetrie-Schalter
        self._btn_sym_drag = _tk_mod.Button(
            g3, text="⬦ Sym. ziehen",
            command=self._on_toggle_sym_drag,
            font=(F, FS), relief="raised",
        )
        self._btn_sym_drag.pack(fill="x", padx=5, pady=3)

        # ── Gruppe ② Zeichnen ─────────────────────────────────────────────────
        g2 = _tk_mod.LabelFrame(left, text="② Zeichnen",
                                 font=(F, 10), padx=5, pady=4, bg="#f0f0f0")
        g2.pack(fill="x", padx=6, pady=(0, 8))
        self._edit_groups.append(g2)
        self._btn_sym_draw = mkbtn(g2, "Sym. zeichnen",
                                   self._on_toggle_sym_draw_mode)
        self._btn_draw     = mkbtn(g2, "Frei zeichnen",
                                   self._on_toggle_draw_mode)
        if not self._ed._symmetry_enabled:
            try:
                self._btn_sym_draw.config(state="disabled")
                self._btn_sym_drag.config(state="disabled")
            except Exception:
                pass

        # ── Gruppe Weitere Tools ──────────────────────────────────────────────
        g4 = _tk_mod.LabelFrame(left, text="Weitere Tools",
                                 font=(F, 10), padx=5, pady=4, bg="#f0f0f0")
        g4.pack(fill="x", padx=6, pady=(0, 8))
        self._btn_undo = mkbtn(g4, "↩ Undo",      self._on_undo,     bg="#fff3e0")
        mkbtn(g4, "⊡ Ansicht",   self._on_fit_view,  bg="#e3f2fd")
        mkbtn(g4, "3D-Vorschau", self._on_show_3d,   bg="#d4edda")

        # Dehnbarer Spacer → drückt die Aktionsknöpfe nach unten
        _tk_mod.Frame(left, bg="#f0f0f0").pack(fill="both", expand=True)

        # Aktionsknöpfe ganz unten
        _tk_mod.Frame(left, height=1, bg="#cccccc").pack(fill="x", padx=6, pady=4)
        # Grüner Rahmen als Hintergrund (macOS ignoriert Button bg, Frame nicht)
        ok_frame = _tk_mod.Frame(left, bg="#2e7d32", padx=3, pady=3)
        ok_frame.pack(fill="x", padx=6, pady=(3, 3))
        _tk_mod.Button(
            ok_frame, text="✓  Übernehmen", command=self._on_confirm,
            font=(F, 14, "bold"), bg="#2e7d32", fg="white",
            relief="flat", bd=0, padx=6, pady=4,
            activebackground="#1b5e20", activeforeground="white",
            highlightthickness=0,
        ).pack(fill="both")
        _tk_mod.Button(
            left, text="Abbrechen", command=self._on_cancel,
            font=(F, 12), relief="flat", bg="#e0e0e0",
            highlightthickness=0,
        ).pack(fill="x", padx=6, pady=(0, 10))

        # ── Rechter Bereich: Info + Canvas + Legende + Status ─────────────────
        right = _tk_mod.Frame(main)
        right.pack(side="left", fill="both", expand=True)

        _tk_mod.Label(
            right,
            text=("Knoten ziehen  ·  Strg+Klick/Doppelklick: einfügen  ·  "
                  "Shift+Klick/Rechtsklick: löschen  ·  "
                  "Mausrad: Zoom  ·  Mitteltaste: Verschieben"),
            justify="left", anchor="w", font=(F, 9),
        ).pack(fill="x", padx=6, pady=(4, 2))

        content = _tk_mod.Frame(right)
        content.pack(fill="both", expand=True, padx=6, pady=(0, 2))

        self.canvas = _tk_mod.Canvas(content, bg="#fafafa", highlightthickness=0)
        self.canvas.pack(side="left", fill="both", expand=True)

        self._legend_frame = _tk_mod.Frame(content, width=165, bg="#f8f8f8",
                                           relief="ridge", bd=1)
        self._legend_frame.pack(side="right", fill="y")
        self._legend_frame.pack_propagate(False)
        self._build_legend()

        self._status_var = _tk_mod.StringVar(value="Knoten anklicken und ziehen.")
        _tk_mod.Label(right, textvariable=self._status_var,
                      justify="left", anchor="w",
                      font=(F, 9)).pack(fill="x", padx=6, pady=(0, 6))

        # Bindings
        self.canvas.bind("<ButtonPress-1>",         self._on_press)
        self.canvas.bind("<Double-ButtonPress-1>",  self._on_insert_press)
        self.canvas.bind("<Control-ButtonPress-1>", self._on_insert_press)
        self.canvas.bind("<Shift-ButtonPress-1>",   self._on_delete_press)
        self.canvas.bind("<ButtonPress-3>",         self._on_delete_press)
        self.canvas.bind("<B1-Motion>",             self._on_drag)
        self.canvas.bind("<ButtonRelease-1>",       self._on_release)
        self.canvas.bind("<Configure>",             self._on_resize)
        self.canvas.bind("<MouseWheel>",            self._on_mousewheel)
        self.canvas.bind("<Button-4>",  lambda e: self._do_zoom(e.x, e.y, True))
        self.canvas.bind("<Button-5>",  lambda e: self._do_zoom(e.x, e.y, False))
        self.canvas.bind("<ButtonPress-2>",   self._on_pan_start)
        self.canvas.bind("<B2-Motion>",       self._on_pan_drag)
        self.canvas.bind("<ButtonRelease-2>", self._on_pan_end)

        self._apply_preview_mode()
        self._recompute_bounds()
        self._redraw()

    def _apply_preview_mode(self):
        def _set_tree_state(widget, state: str):
            try:
                if isinstance(widget, _tk_mod.Button):
                    widget.config(state=state)
            except Exception:
                pass
            try:
                for child in widget.winfo_children():
                    _set_tree_state(child, state)
            except Exception:
                pass

        try:
            if self._preview_mode:
                self._preview_frame.pack(fill="x", padx=6, pady=(0, 8))
                for group in self._edit_groups:
                    _set_tree_state(group, "disabled")
                self._btn_undo.config(state="disabled")
            else:
                self._preview_frame.pack_forget()
                for group in self._edit_groups:
                    _set_tree_state(group, "normal")
                self._btn_undo.config(state="normal")
                if not self._ed._symmetry_enabled:
                    self._btn_sym_draw.config(state="disabled")
                    self._btn_sym_drag.config(state="disabled")
        except Exception:
            pass

    # ─── Transform ────────────────────────────────────────────────────────────

    def _build_legend(self):
        f = self._legend_frame
        _tk_mod.Label(f, text="Legende", font=("Helvetica", 9, "bold"),
                      bg="#f8f8f8").pack(anchor="w", padx=8, pady=(8, 4))
        entries = [
            ("#1976d2", "━━", "Querschnitt"),
            ("#bbbbbb", "╌╌", "Original"),
            ("#ef5350", "●",  "Knoten"),
            ("#2e7d32", "●",  "Klebeseite"),
            ("#f9a825", "×",  "Kante"),
            ("#1565c0", "●",  "Mossgummi"),
            ("#aaaaaa", "╎",  "Sym.-Achse"),
        ]
        for color, sym, lbl in entries:
            row = _tk_mod.Frame(f, bg="#f8f8f8")
            row.pack(fill="x", padx=6, pady=1)
            _tk_mod.Label(row, text=sym, fg=color, bg="#f8f8f8",
                          font=("Courier", 10, "bold"), width=3,
                          anchor="center").pack(side="left")
            _tk_mod.Label(row, text=lbl, bg="#f8f8f8",
                          font=("Helvetica", 8)).pack(side="left")
        _tk_mod.Frame(f, height=1, bg="#cccccc").pack(fill="x", padx=6, pady=6)
        _tk_mod.Label(f, text="Abmessungen", font=("Helvetica", 8, "bold"),
                      bg="#f8f8f8").pack(anchor="w", padx=8)
        self._dim_var = _tk_mod.StringVar(value="")
        _tk_mod.Label(f, textvariable=self._dim_var, bg="#f8f8f8",
                      font=("Helvetica", 8), justify="left",
                      anchor="w").pack(anchor="w", padx=8, pady=(2, 0))

    def _draw_grid(self):
        """Gitter mit mm-Beschriftung in den Canvas zeichnen."""
        import math as _math
        min_x, max_x, min_y, max_y = self._bounds
        span = max(max_x - min_x, max_y - min_y, 1.0)
        raw = span / 6.0
        exp = 10 ** int(_math.floor(_math.log10(max(raw, 1e-9))))
        step = float(exp)
        for m in (1, 2, 5, 10):
            if exp * m >= raw:
                step = float(exp * m)
                break
        x = _math.floor(min_x / step) * step
        while x <= max_x + step * 0.01:
            cx, _ = self._w2c(x, 0)
            _, cy_t = self._w2c(x, max_y)
            _, cy_b = self._w2c(x, min_y)
            self.canvas.create_line(cx, cy_t, cx, cy_b,
                                    fill="#eeeeee", width=1, tags="grid")
            if min_x <= x <= max_x:
                self.canvas.create_text(cx, cy_b - 8, text=f"{x:.0f}",
                                        fill="#bbbbbb", font=("Helvetica", 7),
                                        tags="grid_lbl")
            x = round(x + step, 10)
        y = _math.floor(min_y / step) * step
        while y <= max_y + step * 0.01:
            _, cy = self._w2c(0, y)
            cx_l, _ = self._w2c(min_x, y)
            cx_r, _ = self._w2c(max_x, y)
            self.canvas.create_line(cx_l, cy, cx_r, cy,
                                    fill="#eeeeee", width=1, tags="grid")
            if min_y <= y <= max_y:
                self.canvas.create_text(cx_l + 18, cy, text=f"{y:.0f}",
                                        fill="#bbbbbb", font=("Helvetica", 7),
                                        tags="grid_lbl")
            y = round(y + step, 10)

    def _recompute_bounds(self):
        nodes = self._ed._nodes
        ref = nodes if len(nodes) >= 2 else self._ed._original_nodes
        xs = list(ref[:, 0])
        ys = list(ref[:, 1])
        if self._ed._lock_side is not None:
            xs.append(float(self._ed._lock_side[0]))
            ys.append(float(self._ed._lock_side[1]))
        for arr in (self._ed._kante_pts, self._ed._mossgummi_pts):
            if arr is not None and len(arr) > 0:
                xs.extend(arr[:, 0].tolist())
                ys.extend(arr[:, 1].tolist())
        for px, py in self._axis_pick_points:
            xs.append(float(px))
            ys.append(float(py))
        if not xs:
            self._bounds = (-100.0, 100.0, -100.0, 100.0)
            return
        span_x = max(1e-6, max(xs) - min(xs))
        span_y = max(1e-6, max(ys) - min(ys))
        margin = max(5.0, 0.15 * max(span_x, span_y))
        self._bounds = (min(xs) - margin, max(xs) + margin,
                        min(ys) - margin, max(ys) + margin)

    def _update_transform(self):
        self.canvas.update_idletasks()
        cw = max(80, int(self.canvas.winfo_width()))
        ch = max(80, int(self.canvas.winfo_height()))
        min_x, max_x, min_y, max_y = self._bounds
        sx = max(1e-9, (cw - 2 * self._PAD_PX) / max(1e-9, max_x - min_x))
        sy = max(1e-9, (ch - 2 * self._PAD_PX) / max(1e-9, max_y - min_y))
        scale = min(sx, sy)
        dw = (max_x - min_x) * scale
        dh = (max_y - min_y) * scale
        off_x = (cw - dw) / 2.0
        off_y = (ch - dh) / 2.0
        self._transform = (scale, off_x, off_y, float(ch))

    def _w2c(self, wx, wy):
        min_x, _mx, min_y, _my = self._bounds
        scale, off_x, off_y, ch = self._transform
        return (off_x + (wx - min_x) * scale,
                ch - (off_y + (wy - min_y) * scale))

    def _c2w(self, cx, cy):
        min_x, _mx, min_y, _my = self._bounds
        scale, off_x, off_y, ch = self._transform
        if scale <= 0:
            return 0.0, 0.0
        return (min_x + (cx - off_x) / scale,
                min_y + ((ch - cy) - off_y) / scale)

    # ─── Zeichnen ──────────────────────────────────────────────────────────────

    def _redraw(self, _event=None):
        try:
            if not self.window.winfo_exists():
                return
        except Exception:
            return
        self._update_transform()
        self.canvas.delete("all")
        nodes = self._ed._nodes
        n = len(nodes)
        min_x, max_x, min_y, max_y = self._bounds

        # Gitter
        self._draw_grid()

        # Polygon-Füllung nur im Bearbeitungsmodus, nicht in der Roh-Vorschau.
        if not self._preview_mode and not self._draw_mode and n >= 3:
            fill_pts = []
            for pt in nodes:
                fill_pts.extend(self._w2c(float(pt[0]), float(pt[1])))
            self.canvas.create_polygon(*fill_pts, fill="#dbeafe",
                                       outline="", tags="poly_fill")

        # Symmetrieachse — im Sym-Modus hervorgehoben
        ax0 = self._w2c(0.0, max_y)
        ax1 = self._w2c(0.0, min_y)
        if self._sym_mode:
            self.canvas.create_line(*ax0, *ax1, fill="#42a5f5", width=2.0,
                                    dash=(8, 3), tags="sym_axis")
        else:
            self.canvas.create_line(*ax0, *ax1, fill="#aaaaaa", dash=(6, 4), width=0.8)

        if self._axis_pick_points:
            pick_canvas = [self._w2c(float(x), float(y)) for x, y in self._axis_pick_points]
            for cx, cy in pick_canvas:
                self.canvas.create_oval(cx - 5, cy - 5, cx + 5, cy + 5,
                                        fill="#6a1b9a", outline="#ffffff", width=1.2,
                                        tags="ref_axis_pick")
            if len(pick_canvas) == 1:
                cx, cy = pick_canvas[0]
                self.canvas.create_text(cx + 10, cy - 10, text="1",
                                        fill="#6a1b9a", font=("Helvetica", 9, "bold"),
                                        tags="ref_axis_pick")
            elif len(pick_canvas) >= 2:
                self.canvas.create_line(
                    pick_canvas[0][0], pick_canvas[0][1],
                    pick_canvas[1][0], pick_canvas[1][1],
                    fill="#6a1b9a", width=2.0, dash=(4, 3),
                    tags="ref_axis_pick",
                )

        # Original-Querschnitt wird nach der Polygonfüllung als Referenz
        # oben gezeichnet, damit er nicht von der Fläche verdeckt wird.
        orig = self._ed._original_nodes
        if not self._preview_mode and orig is not None and len(orig) >= 2:
            opts = []
            for pt in orig:
                opts.extend(self._w2c(float(pt[0]), float(pt[1])))
            opts.extend(self._w2c(float(orig[0][0]), float(orig[0][1])))
            self.canvas.create_line(*opts, fill="#7a7a7a", width=1.8, dash=(5, 4),
                                    tags="orig_poly")

        # Kante-Punkte (orange × Kreuz)
        kante = self._ed._kante_pts
        if kante is not None and len(kante) > 0:
            r_k = 7
            for pt in kante:
                cx, cy = self._w2c(float(pt[0]), float(pt[1]))
                self.canvas.create_line(cx - r_k, cy - r_k, cx + r_k, cy + r_k,
                                        fill="#f9a825", width=2.2, tags="kante_mark")
                self.canvas.create_line(cx - r_k, cy + r_k, cx + r_k, cy - r_k,
                                        fill="#f9a825", width=2.2, tags="kante_mark")

        # Mossgummi-Punkte (blau, gefüllter Kreis)
        moos = self._ed._mossgummi_pts
        if moos is not None and len(moos) > 0:
            r_m = 6
            for pt in moos:
                cx, cy = self._w2c(float(pt[0]), float(pt[1]))
                self.canvas.create_oval(cx - r_m, cy - r_m, cx + r_m, cy + r_m,
                                        fill="#1565c0", outline="#0d47a1", width=1.2,
                                        tags="moos_mark")

        # Klebeseiten-Punkt (grün)
        if self._ed._lock_side is not None:
            lx, ly = self._w2c(*self._ed._lock_side)
            r = 6
            self.canvas.create_oval(lx - r, ly - r, lx + r, ly + r,
                                    fill="#2e7d32", outline="#1b5e20", width=1)

        # Kontur/Kanten
        if self._preview_mode and n >= 2:
            # Roh-Vorschau: einfache Querschnitt-Kontur ohne Füllung/Knoten.
            pts = []
            for pt in nodes:
                pts.extend(self._w2c(*pt))
            pts.extend(self._w2c(*nodes[0]))
            self.canvas.create_line(*pts, fill="#ffffff", width=4.0, tags="poly_halo")
            self.canvas.create_line(*pts, fill="#1976d2", width=2.0, tags="poly_line")
        elif not self._draw_mode and n >= 2:
            # Normalmodus: blau + weißer Halo
            pts = []
            for pt in nodes:
                pts.extend(self._w2c(*pt))
            pts.extend(self._w2c(*nodes[0]))
            self.canvas.create_line(*pts, fill="#ffffff", width=3.0, tags="poly_halo")
            self.canvas.create_line(*pts, fill="#1976d2", width=1.8, tags="poly_line")
        elif self._draw_mode and n >= 2:
            # Nachzeichnen-Modus: gestrichelter Entwurf
            pts = []
            for pt in nodes:
                pts.extend(self._w2c(*pt))
            pts.extend(self._w2c(*nodes[0]))
            self.canvas.create_line(*pts, fill="#90caf9", width=1.4, dash=(5, 3),
                                    tags="poly_line")

        # Knoten nur im Bearbeitungsmodus anzeigen.
        self._node_canvas_pos = []
        r = self._NODE_R
        if not self._preview_mode:
            for i in range(n):
                cx, cy = self._w2c(*nodes[i])
                self._node_canvas_pos.append((cx, cy))
                if self._draw_mode:
                    fill    = "#42a5f5"
                    outline = "#1565c0"
                else:
                    active  = (i == self._drag_idx)
                    fill    = "#ffb300" if active else "#ef5350"
                    outline = "#e65100" if active else "#7f0000"
                self.canvas.create_oval(cx - r, cy - r, cx + r, cy + r,
                                        fill=fill, outline=outline, width=1.2,
                                        tags="node_marker")

        self.canvas.tag_lower("grid")
        self.canvas.tag_lower("grid_lbl")
        self.canvas.tag_lower("poly_fill")
        self.canvas.tag_raise("orig_poly")
        self.canvas.tag_raise("kante_mark")
        self.canvas.tag_raise("moos_mark")
        self.canvas.tag_raise("poly_halo")
        self.canvas.tag_raise("poly_line")
        self.canvas.tag_raise("sym_axis")
        self.canvas.tag_raise("ref_axis_pick")
        self.canvas.tag_raise("node_marker")

        # Abmessungen aktualisieren
        if n >= 2:
            w = float(nodes[:, 0].max() - nodes[:, 0].min())
            h = float(nodes[:, 1].max() - nodes[:, 1].min())
            try:
                label = "Konturpunkte" if self._preview_mode else "Knoten"
                self._dim_var.set(f"B: {w:.1f} mm\nH: {h:.1f} mm\n{label}: {n}")
            except Exception:
                pass

        seite = "Oben" if self._ed._side_flag == "o" else "Unten"
        achse = "Horizontal" if self._ed._axis_choice == "horizontal" else "Vertikal"
        if self._sym_mode:
            if n == 0:
                msg = "Sym. zeichnen: Irgendwo klicken – erster Punkt landet automatisch auf der Achse"
            elif n == 1:
                msg = "Sym. zeichnen: Startpunkt auf Achse gesetzt. Jetzt rechte Seite zeichnen →"
            else:
                msg = (f"Sym. zeichnen: {n} Punkte  ·  "
                       "Symmetrieachse erneut anklicken → spiegeln + fertig")
            self._status_var.set(msg)
        elif self._draw_mode:
            self._status_var.set(
                f"Frei zeichnen: {n} Knoten  |  Linksklick = Knoten hinzufügen  |  "
                f"'Frei zeichnen' erneut klicken zum Beenden"
            )
        elif self._axis_pick_mode:
            if len(self._axis_pick_points) == 0:
                self._status_var.set("Referenzachse: ersten Punkt auf der gewünschten Achse anklicken.")
            else:
                self._status_var.set("Referenzachse: zweiten Punkt auf derselben Achse anklicken.")
        elif self._preview_mode:
            if not self._ed._symmetry_enabled and not self._ed._manual_axis_set:
                self._status_var.set(
                    "Unsymmetrisch: erst 'Referenzachse setzen' wählen und zwei Achsenpunkte anklicken."
                )
            else:
                self._status_var.set(
                    f"Vorschau: rohe Kontur  |  Achse: {achse}  |  Klebeseite: {seite}  |  "
                    "So übernehmen oder Knoten bearbeiten"
                )
        else:
            self._status_var.set(
                f"Knoten: {n}  |  Achse: {achse}  |  Klebeseite: {seite}"
            )

    # ─── Knoten-Treffertest ───────────────────────────────────────────────────

    def _nearest_node_px(self, px, py, max_px=None):
        if max_px is None:
            max_px = self._PICK_PX
        best_idx, best_d2 = -1, float("inf")
        for i, (nx, ny) in enumerate(self._node_canvas_pos):
            d2 = (px - nx) ** 2 + (py - ny) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_idx = i
        return best_idx if best_d2 <= max_px ** 2 else -1

    # ─── Maus-Events ──────────────────────────────────────────────────────────

    _AXIS_SNAP_PX = 14   # Canvas-Pixel: Klick innerhalb dieser Distanz zur Achse → Snap auf x=0

    def _near_axis(self, event_x, world_y) -> bool:
        """True wenn der Klick nah genug an der Symmetrieachse (x=0) liegt."""
        ax_cx, _ = self._w2c(0.0, world_y)
        return abs(event_x - ax_cx) <= self._AXIS_SNAP_PX

    def _on_press(self, event):
        if self._axis_pick_mode:
            wx, wy = self._c2w(event.x, event.y)
            self._axis_pick_points.append((float(wx), float(wy)))
            if len(self._axis_pick_points) >= 2:
                p0 = np.asarray(self._axis_pick_points[0], dtype=float)
                p1 = np.asarray(self._axis_pick_points[1], dtype=float)
                try:
                    self._ed._set_reference_axis_from_points(p0, p1)
                    self._ed._manual_axis_set = True
                    self._axis_pick_mode = False
                    self._axis_pick_points = []
                    self._btn_ref_axis.config(text="Referenzachse setzen", bg="SystemButtonFace")
                    self._btn_axis.config(text="Achse: Vertikal")
                    self._recompute_bounds()
                except Exception as exc:
                    self._axis_pick_points = []
                    self._status_var.set(f"Referenzachse konnte nicht gesetzt werden: {exc}")
            self._redraw()
            return
        if self._preview_mode:
            return
        if self._sym_mode:
            wx, wy = self._c2w(event.x, event.y)
            n = len(self._ed._nodes)

            if n == 0:
                # Erster Klick: immer auf die Symmetrieachse (x=0) setzen
                self._ed._nodes = np.array([[0.0, wy]])
                self._ed._n = 1
                self._redraw()
                return

            # Abschluss: größerer Snap-Radius (_AXIS_FINISH_PX)
            ax_cx, _ = self._w2c(0.0, wy)
            near_axis_finish = abs(event.x - ax_cx) <= self._AXIS_FINISH_PX
            if near_axis_finish and n >= 2:
                # Abschlusspunkt genau auf Achse setzen + Spiegeln
                self._ed._nodes = np.vstack([self._ed._nodes,
                                             np.array([[0.0, wy]])])
                self._ed._n = len(self._ed._nodes)
                self._finish_sym_draw()
                return

            # Normaler Klick: Punkt hinzufügen
            self._ed._nodes = np.vstack([self._ed._nodes,
                                         np.array([[wx, wy]])])
            self._ed._n = len(self._ed._nodes)
            self._redraw()
        elif self._draw_mode:
            wx, wy = self._c2w(event.x, event.y)
            new_pt = np.array([[wx, wy]])
            if len(self._ed._nodes) == 0:
                self._ed._nodes = new_pt
            else:
                self._ed._nodes = np.vstack([self._ed._nodes, new_pt])
            self._ed._n = len(self._ed._nodes)
            self._redraw()
        else:
            idx = self._nearest_node_px(event.x, event.y)
            if idx >= 0:
                self._drag_idx = idx
                self._redraw()

    def _find_mirror_idx(self, idx: int) -> int:
        """Gespiegelten Knoten zu nodes[idx] finden (x → −x).
        Gibt −1 zurück wenn keiner gefunden oder Knoten auf der Achse liegt."""
        nodes = self._ed._nodes
        px, py = float(nodes[idx, 0]), float(nodes[idx, 1])
        if abs(px) < 1e-4:
            return -1
        ext = float(max(1e-3, (nodes.max(axis=0) - nodes.min(axis=0)).max()))
        tol = ext * 0.18
        best_i, best_d = -1, float('inf')
        for i, pt in enumerate(nodes):
            if i == idx:
                continue
            d = float(np.hypot(float(pt[0]) - (-px), float(pt[1]) - py))
            if d < best_d:
                best_d = d
                best_i = i
        return best_i if best_d <= tol else -1

    def _on_drag(self, event):
        if self._axis_pick_mode:
            return
        if self._preview_mode:
            return
        if self._drag_idx is None:
            return
        wx, wy = self._c2w(event.x, event.y)
        self._ed._nodes[self._drag_idx] = np.array([wx, wy])
        if self._sym_drag:
            mirror = self._find_mirror_idx(self._drag_idx)
            if mirror >= 0:
                self._ed._nodes[mirror] = np.array([-wx, wy])
        self._redraw()

    def _on_release(self, event):
        if self._drag_idx is not None:
            self._drag_idx = None
            self._redraw()

    def _on_toggle_draw_mode(self):
        """Frei-Zeichnen-Modus (ohne Spiegelung) ein-/ausschalten."""
        if self._preview_mode:
            return
        if not self._draw_mode:
            self._sym_mode = False
            self._sym_drag = False
            self._update_sym_drag_btn()
            self._saved_nodes = self._ed._nodes.copy()
            self._ed._nodes = np.empty((0, 2), dtype=float)
            self._ed._n = 0
            self._drag_idx = None
            self._draw_mode = True
            self._btn_draw.config(text="Fertig zeichnen", bg="#ffcc02")
            self._btn_sym_draw.config(text="Sym. zeichnen", bg="SystemButtonFace")
        else:
            if len(self._ed._nodes) < 3 and self._saved_nodes is not None:
                self._ed._nodes = self._saved_nodes.copy()
                self._ed._n = len(self._ed._nodes)
            else:
                self._ed._n = len(self._ed._nodes)
            self._draw_mode = False
            self._btn_draw.config(text="Frei zeichnen", bg="SystemButtonFace")
        self._recompute_bounds()
        self._redraw()

    def _on_toggle_axis_pick(self):
        """Referenzachse ueber zwei Klicks setzen."""
        self._axis_pick_mode = not self._axis_pick_mode
        self._axis_pick_points = []
        if self._axis_pick_mode:
            self._draw_mode = False
            self._sym_mode = False
            self._sym_drag = False
            self._drag_idx = None
            self._btn_ref_axis.config(text="Achse: Punkt 1/2", bg="#ce93d8")
            try:
                self._btn_draw.config(text="Frei zeichnen", bg="SystemButtonFace")
                self._btn_sym_draw.config(text="Sym. zeichnen", bg="SystemButtonFace")
                self._update_sym_drag_btn()
            except Exception:
                pass
        else:
            self._btn_ref_axis.config(text="Referenzachse setzen", bg="SystemButtonFace")
        self._redraw()

    def _on_toggle_sym_draw_mode(self):
        """Symmetrie-Zeichenmodus ein-/ausschalten."""
        if self._preview_mode:
            return
        if not self._ed._symmetry_enabled:
            return
        if not self._sym_mode:
            # Sym-Zeichnen starten
            self._draw_mode = False
            self._saved_nodes = self._ed._nodes.copy()
            self._ed._nodes = np.empty((0, 2), dtype=float)
            self._ed._n = 0
            self._drag_idx = None
            self._sym_mode = True
            self._btn_sym_draw.config(text="Fertig (spiegeln)", bg="#ffcc02")
            self._btn_draw.config(text="Frei zeichnen", bg="SystemButtonFace")
        else:
            # Sym-Zeichnen beenden
            if len(self._ed._nodes) >= 3:
                self._finish_sym_draw()
            else:
                if self._saved_nodes is not None:
                    self._ed._nodes = self._saved_nodes.copy()
                    self._ed._n = len(self._ed._nodes)
                self._sym_mode = False
                self._btn_sym_draw.config(text="Sym. zeichnen", bg="SystemButtonFace")
                self._recompute_bounds()
                self._redraw()

    def _finish_sym_draw(self):
        """Gezeichnete Hälfte an x=0 spiegeln und vollständiges Polygon erstellen."""
        half = self._ed._nodes
        if len(half) < 2:
            return
        half = half.copy()
        half[0, 0] = 0.0    # Startpunkt exakt auf Achse
        half[-1, 0] = 0.0   # Endpunkt exakt auf Achse
        inner = half[1:-1]
        mirror_inner = inner[::-1].copy()
        mirror_inner[:, 0] *= -1.0
        full = np.vstack([half, mirror_inner])
        # KEIN Resampling – Knotenposition bleibt exakt wie gezeichnet + gespiegelt
        self._ed._nodes = full
        self._ed._n = len(full)
        self._sym_mode = False
        self._btn_sym_draw.config(text="Sym. zeichnen", bg="SystemButtonFace")
        self._sym_drag = True   # Sym-Ziehen nach dem Zeichnen automatisch aktivieren
        self._update_sym_drag_btn()
        self._recompute_bounds()
        self._redraw()

    def _on_insert_press(self, event):
        if self._axis_pick_mode:
            return
        if self._preview_mode:
            return
        wx, wy = self._c2w(event.x, event.y)
        self._ed._insert_node(np.array([wx, wy]))
        self._recompute_bounds()
        self._redraw()

    def _on_delete_press(self, event):
        if self._axis_pick_mode:
            return
        if self._preview_mode:
            return
        idx = self._nearest_node_px(event.x, event.y, max_px=18)
        if idx >= 0:
            self._ed._delete_node(idx)
            self._recompute_bounds()
            self._redraw()

    def _on_resize(self, event):
        self._redraw()

    # ─── Zoom / Pan ────────────────────────────────────────────────────────────

    def _on_mousewheel(self, event):
        zoom_in = event.delta > 0
        self._do_zoom(event.x, event.y, zoom_in)

    def _do_zoom(self, cx: int, cy: int, zoom_in: bool):
        factor = 1.0 / 1.15 if zoom_in else 1.15
        wx, wy = self._c2w(cx, cy)
        min_x, max_x, min_y, max_y = self._bounds
        self._bounds = (
            wx + (min_x - wx) * factor,
            wx + (max_x - wx) * factor,
            wy + (min_y - wy) * factor,
            wy + (max_y - wy) * factor,
        )
        self._redraw()

    def _on_pan_start(self, event):
        self._pan_start = (event.x, event.y)

    def _on_pan_drag(self, event):
        if self._pan_start is None:
            return
        dx_c = event.x - self._pan_start[0]
        dy_c = event.y - self._pan_start[1]
        self._pan_start = (event.x, event.y)
        scale = self._transform[0]
        if scale <= 0:
            return
        dx_w = -dx_c / scale
        dy_w =  dy_c / scale   # Canvas-Y ist invertiert zur Welt-Y
        min_x, max_x, min_y, max_y = self._bounds
        self._bounds = (min_x + dx_w, max_x + dx_w,
                        min_y + dy_w, max_y + dy_w)
        self._redraw()

    def _on_pan_end(self, event):
        self._pan_start = None

    # ─── Symmetrie-Schalter ────────────────────────────────────────────────────

    def _on_toggle_sym_drag(self):
        """Symmetrisches Ziehen ein-/ausschalten."""
        if self._preview_mode:
            return
        if not self._ed._symmetry_enabled:
            return
        self._sym_drag = not self._sym_drag
        self._update_sym_drag_btn()
        self._redraw()

    def _update_sym_drag_btn(self):
        try:
            if self._sym_drag:
                self._btn_sym_drag.config(
                    text="⬦ Sym. ziehen  ●",
                    bg="#a5d6a7", relief="sunken",
                )
            else:
                self._btn_sym_drag.config(
                    text="⬦ Sym. ziehen",
                    bg="SystemButtonFace", relief="raised",
                )
        except Exception:
            pass

    def _on_fit_view(self):
        """Ansicht an aktuelle Daten anpassen (Zoom zurücksetzen)."""
        self._recompute_bounds()
        self._redraw()

    def _on_undo(self):
        """Letzten gesetzten Knoten entfernen."""
        if self._preview_mode:
            return
        if self._draw_mode or self._sym_mode:
            if len(self._ed._nodes) > 0:
                self._ed._nodes = self._ed._nodes[:-1]
                self._ed._n = len(self._ed._nodes)
        else:
            if len(self._ed._nodes) > self._ed._MIN_N:
                self._ed._nodes = self._ed._nodes[:-1]
                self._ed._n = len(self._ed._nodes)
        self._redraw()

    # ─── Button-Handler ────────────────────────────────────────────────────────

    def _on_preview_accept(self):
        if not self._ed._symmetry_enabled and not self._ed._manual_axis_set:
            self._axis_pick_mode = True
            self._axis_pick_points = []
            self._btn_ref_axis.config(text="Achse: Punkt 1/2", bg="#ce93d8")
            self._status_var.set("Unsymmetrisch: Bitte zuerst zwei Punkte fuer die Referenzachse anklicken.")
            self._redraw()
            return
        if len(self._ed._nodes) >= 3:
            self._ed._confirmed = True
        self.window.destroy()

    def _on_preview_edit(self):
        self._ed._build_edit_polygon_from_preview()
        self._preview_mode = False
        self._apply_preview_mode()
        self._recompute_bounds()
        self._status_var.set("Bearbeitung aktiv: Knoten ziehen, einfügen oder löschen.")
        self._redraw()

    def _on_side_toggle(self):
        new_flag = "o" if self._ed._side_flag == "u" else "u"
        if new_flag == self._ed._side_flag:
            return
        self._ed._flip_y_all()
        self._ed._side_flag = new_flag
        self._btn_side.config(
            text="Klebeseite: " + ("Oben" if new_flag == "o" else "Unten")
        )
        self._recompute_bounds()
        self._redraw()

    def _on_axis_toggle(self):
        new_axis = "horizontal" if self._ed._axis_choice == "vertical" else "vertical"
        deg = 90.0 if new_axis == "horizontal" else -90.0
        center = self._ed._nodes.mean(axis=0)
        self._ed._rotate_all(deg, center)
        self._ed._axis_choice = new_axis
        self._btn_axis.config(
            text="Achse: " + ("Horizontal" if new_axis == "horizontal" else "Vertikal")
        )
        self._recompute_bounds()
        self._redraw()

    def _on_rotate(self, delta_deg):
        center = self._ed._nodes.mean(axis=0)
        self._ed._rotate_all(delta_deg, center)
        self._ed._rot_deg += delta_deg
        self._redraw()

    def _on_change_n(self, delta):
        if self._preview_mode:
            return
        new_n = int(np.clip(
            self._ed._n + delta, self._ed._MIN_N, self._ed._MAX_N
        ))
        if new_n == self._ed._n:
            return
        self._ed._n = new_n
        if self._ed._symmetry_enabled:
            self._ed._nodes = _shape_faithful_symmetric_polygon(self._ed._nodes, new_n)
        else:
            self._ed._nodes = _shape_faithful_asymmetric_polygon(self._ed._nodes, new_n)
        self._redraw()

    def _on_show_3d(self):
        pl = pv.Plotter(
            window_size=(1200, 800),
            title="3D-Vorschau  |  Fenster schließen = zurück",
        )
        if self._ed._texture is not None:
            pl.add_mesh(self._ed._mesh, texture=self._ed._texture, show_edges=False)
        else:
            pl.add_mesh(self._ed._mesh, color="lightgray", show_edges=False)
        colors = ["#ff6666", "#6699ff", "#66ff66", "#ffcc00", "#ff66cc"]
        for i, s in enumerate(self._ed._edata.get("slices_3d", [])):
            pts3 = np.asarray(s["points"], dtype=float)
            if len(pts3) < 2:
                continue
            closed = np.vstack([pts3, pts3[0]])
            pd = pv.PolyData(closed)
            pd.lines = np.array([len(closed)] + list(range(len(closed))))
            pl.add_mesh(pd, color=colors[i % len(colors)], line_width=2)
        _pv_text(pl, "Fenster schließen → zurück", position="lower_left", font_size=10)
        pl.show(auto_close=False)
        pl.close()

    def _on_use_original(self):
        """Knoten auf den unbearbeiteten Original-Querschnitt zurücksetzen."""
        if self._preview_mode:
            return
        if self._ed._symmetry_enabled:
            self._ed._nodes = _shape_faithful_symmetric_polygon(
                self._ed._original_nodes, self._ed._DEFAULT_N
            )
        else:
            self._ed._nodes = _shape_faithful_asymmetric_polygon(
                self._ed._original_nodes, self._ed._DEFAULT_N
            )
        self._ed._n = len(self._ed._nodes)
        self._sym_mode = False
        self._sym_drag = False
        self._draw_mode = False
        self._axis_pick_mode = False
        self._axis_pick_points = []
        self._btn_sym_draw.config(text="Sym. zeichnen", bg="SystemButtonFace")
        self._btn_draw.config(text="Frei zeichnen", bg="SystemButtonFace")
        self._btn_ref_axis.config(text="Referenzachse setzen", bg="SystemButtonFace")
        self._recompute_bounds()
        self._redraw()

    def _on_confirm(self):
        if not self._ed._symmetry_enabled and not self._ed._manual_axis_set:
            self._axis_pick_mode = True
            self._axis_pick_points = []
            self._btn_ref_axis.config(text="Achse: Punkt 1/2", bg="#ce93d8")
            self._status_var.set("Unsymmetrisch: Bitte zuerst zwei Punkte fuer die Referenzachse anklicken.")
            self._redraw()
            return
        if len(self._ed._nodes) >= 3:
            self._ed._confirmed = True
        self.window.destroy()

    def _on_cancel(self):
        self._ed._confirmed = False
        self.window.destroy()


class QuerschnittNodeEditorSplit:
    """
    Querschnitt-Editor: tkinter-Toplevel (2D-Bearbeitung) + PyVista (3D-Vorschau).
    Identisches Styling wie PolygonNodeEditor in GUI_Fusion_PolygonFirst.py.
    """

    _DEFAULT_N = 20
    _MIN_N = 6
    _MAX_N = 30

    def __init__(
        self,
        mesh,
        mesh_path: "str | None",
        texture,
        export_data: dict,
        callback_on_confirm,
        preview_first: bool = True,
    ):
        self._mesh = mesh
        self._mesh_path = mesh_path
        self._texture = texture
        self._edata = export_data
        self._cb = callback_on_confirm
        self._preview_first = bool(preview_first)
        self._symmetry_enabled = _as_bool(
            export_data.get("symmetry_enabled"),
            POLYGONFIRST_ENFORCE_SYMMETRY,
        )
        self._manual_axis_set = bool(self._symmetry_enabled)

        mean_pts = np.asarray(export_data.get("mean_pts", []), dtype=float)
        if len(mean_pts) < 3:
            raise ValueError("mean_pts hat weniger als 3 Punkte.")
        self._n = len(mean_pts) if self._preview_first else self._DEFAULT_N
        if self._preview_first:
            self._nodes = mean_pts.copy()
        elif self._symmetry_enabled:
            self._nodes = _force_symmetric(_resample_polygon_adaptive(_make_symmetric(mean_pts), self._DEFAULT_N))
        else:
            self._nodes = _shape_faithful_asymmetric_polygon(mean_pts, self._DEFAULT_N)
        self._slices = []
        for item in export_data.get("slices", []) or []:
            try:
                cp = dict(item)
                cp["points"] = np.asarray(item.get("points", []), dtype=float).copy()
                self._slices.append(cp)
            except Exception:
                pass
        picked_raw = export_data.get("picked_aligned")
        self._picked_pts: "np.ndarray | None" = (
            np.asarray(picked_raw, dtype=float).copy()
            if picked_raw is not None and len(picked_raw) > 0
            else None
        )

        lsp = export_data.get("lock_side_aligned")
        self._lock_side: "np.ndarray | None" = (
            np.asarray(lsp, dtype=float) if lsp is not None else None
        )

        self._axis_choice = "vertical"
        self._side_flag = "u"

        kante_raw = export_data.get("kante_aligned") or []
        self._kante_pts: "np.ndarray | None" = (
            np.asarray(kante_raw, dtype=float) if len(kante_raw) > 0 else None
        )
        moos_raw = export_data.get("mossgummi_aligned") or []
        self._mossgummi_pts: "np.ndarray | None" = (
            np.asarray(moos_raw, dtype=float) if len(moos_raw) > 0 else None
        )

        # Klebeseite unter den Schwerpunkt zwingen (= Unten)
        if self._lock_side is not None:
            centroid_y = float(np.mean(self._nodes[:, 1]))
            if float(self._lock_side[1]) > centroid_y:
                mean_pts[:, 1] *= -1.0
                self._flip_y_all()

        # Im Preview bleibt die Original-Kontur exakt roh. Erst im Bearbeiten
        # wird daraus ein reduziertes/symmetrisches Knotenpolygon erzeugt.
        orig = mean_pts.copy()
        if not self._preview_first:
            orig[:, 0] -= float(orig[:, 0].mean())
        self._original_nodes: np.ndarray = orig

        self._rot_deg = 0.0
        self._confirmed = False
        self._edit_polygon_built = not self._preview_first

    # ─── Daten-Operationen ────────────────────────────────────────────────────

    def _build_edit_polygon_from_preview(self):
        """Erzeugt erst beim Bearbeiten das reduzierte Knotenpolygon."""
        if self._edit_polygon_built:
            return
        raw = np.asarray(self._nodes, dtype=float)
        if len(raw) < 3:
            return
        self._original_nodes = raw.copy()
        self._n = self._DEFAULT_N
        if self._symmetry_enabled:
            self._nodes = _shape_faithful_symmetric_polygon(raw, self._n)
        else:
            self._nodes = _shape_faithful_asymmetric_polygon(raw, self._n)
        self._edit_polygon_built = True

    def _flip_y_all(self) -> None:
        self._nodes[:, 1] *= -1.0
        if hasattr(self, "_original_nodes"):
            self._original_nodes[:, 1] *= -1.0
        if self._lock_side is not None:
            self._lock_side = np.array([self._lock_side[0], -self._lock_side[1]])
        if self._kante_pts is not None:
            self._kante_pts[:, 1] *= -1.0
        if self._mossgummi_pts is not None:
            self._mossgummi_pts[:, 1] *= -1.0
        if self._picked_pts is not None:
            self._picked_pts[:, 1] *= -1.0
        for item in self._slices:
            pts = item.get("points")
            if pts is not None and len(pts) > 0:
                pts[:, 1] *= -1.0

    def _rotate_all(self, deg: float, center: np.ndarray) -> None:
        self._nodes = _rotate_pts_2d(self._nodes, deg, center)
        self._original_nodes = _rotate_pts_2d(self._original_nodes, deg, center)
        if self._lock_side is not None:
            self._lock_side = _rotate_pts_2d(
                self._lock_side.reshape(1, 2), deg, center
            ).reshape(2)
        if self._kante_pts is not None and len(self._kante_pts) > 0:
            self._kante_pts = _rotate_pts_2d(self._kante_pts, deg, center)
        if self._mossgummi_pts is not None and len(self._mossgummi_pts) > 0:
            self._mossgummi_pts = _rotate_pts_2d(self._mossgummi_pts, deg, center)
        if self._picked_pts is not None and len(self._picked_pts) > 0:
            self._picked_pts = _rotate_pts_2d(self._picked_pts, deg, center)
        for item in self._slices:
            pts = item.get("points")
            if pts is not None and len(pts) > 0:
                item["points"] = _rotate_pts_2d(pts, deg, center)

    def _translate_all(self, delta: np.ndarray) -> None:
        d = np.asarray(delta, dtype=float).reshape(2)
        self._nodes = self._nodes + d
        self._original_nodes = self._original_nodes + d
        if self._lock_side is not None:
            self._lock_side = self._lock_side + d
        if self._kante_pts is not None and len(self._kante_pts) > 0:
            self._kante_pts = self._kante_pts + d
        if self._mossgummi_pts is not None and len(self._mossgummi_pts) > 0:
            self._mossgummi_pts = self._mossgummi_pts + d
        if self._picked_pts is not None and len(self._picked_pts) > 0:
            self._picked_pts = self._picked_pts + d
        for item in self._slices:
            pts = item.get("points")
            if pts is not None and len(pts) > 0:
                item["points"] = np.asarray(pts, dtype=float) + d

    def _set_reference_axis_from_points(self, p0: np.ndarray, p1: np.ndarray) -> None:
        a = np.asarray(p0, dtype=float).reshape(2)
        b = np.asarray(p1, dtype=float).reshape(2)
        v = b - a
        if float(np.linalg.norm(v)) <= 1e-6:
            raise ValueError("Punkte liegen zu nah beieinander.")
        angle = np.degrees(np.arctan2(float(v[1]), float(v[0])))
        rot_deg = 90.0 - float(angle)
        self._rotate_all(rot_deg, a)
        a_rot = _rotate_pts_2d(a.reshape(1, 2), rot_deg, a).reshape(2)
        self._translate_all(np.array([-float(a_rot[0]), 0.0], dtype=float))
        self._axis_choice = "vertical"
        self._rot_deg += rot_deg

    def _insert_node(self, world: np.ndarray):
        n = len(self._nodes)
        if n >= self._MAX_N:
            return
        best_seg, best_dist = 0, float("inf")
        for i in range(n):
            p0 = self._nodes[i]
            p1 = self._nodes[(i + 1) % n]
            seg = p1 - p0
            seg_len = float(np.linalg.norm(seg))
            if seg_len < 1e-12:
                continue
            t = float(np.clip(np.dot(world - p0, seg) / seg_len ** 2, 0.0, 1.0))
            dist = float(np.linalg.norm(world - (p0 + t * seg)))
            if dist < best_dist:
                best_dist = dist
                best_seg = i
        self._nodes = np.insert(self._nodes, best_seg + 1, world.reshape(1, 2), axis=0)
        self._n = len(self._nodes)

    def _delete_node(self, idx: int):
        if len(self._nodes) <= self._MIN_N:
            return
        self._nodes = np.delete(self._nodes, idx, axis=0)
        self._n = len(self._nodes)

    # ─── Achse/Seite Empfehlung + Anwenden ───────────────────────────────────

    def _recommend_axis_side(self) -> "tuple[str, str]":
        bbox = self._nodes.max(axis=0) - self._nodes.min(axis=0)
        width, height = float(bbox[0]), float(bbox[1])
        axis_rec = "horizontal" if width > height * 1.2 else "vertical"
        return axis_rec, "u"   # Klebeseite nach __init__ immer unten

    def _apply_axis_side(self, axis: str, side: str):
        """Wendet Achse + Klebeseite auf alle Datensätze an."""
        if side != self._side_flag:
            self._flip_y_all()
            self._side_flag = side
        if axis != self._axis_choice:
            deg = 90.0 if axis == "horizontal" else -90.0
            center = self._nodes.mean(axis=0)
            self._rotate_all(deg, center)
            self._axis_choice = axis

    # ─── Entry point ──────────────────────────────────────────────────────────

    def show(self) -> bool:
        root = _tk_root
        if root is None:
            raise RuntimeError("tkinter-Root nicht initialisiert.")

        # Symmetrische Projekte nutzen weiter die automatische Empfehlung.
        # Unsymmetrische Projekte muessen ihre Referenzachse im Editor per
        # Zwei-Klick-Modus setzen; bis dahin bleibt die Rohkontur unverändert.
        if self._symmetry_enabled:
            axis_rec, side_rec = self._recommend_axis_side()
            self._apply_axis_side(axis_rec, side_rec)

        editor = _QuerschnittTkEditor(self, root)
        root.wait_window(editor.window)
        if self._confirmed and self._cb is not None:
            self._cb(
                self._nodes.copy(),
                self._lock_side.copy() if self._lock_side is not None else None,
                self._rot_deg,
                self._axis_choice,
                self._side_flag,
                self._mossgummi_pts.copy() if self._mossgummi_pts is not None else None,
                self._kante_pts.copy() if self._kante_pts is not None else None,
                [dict(item, points=np.asarray(item.get("points", []), dtype=float).copy()) for item in self._slices],
                self._picked_pts.copy() if self._picked_pts is not None else None,
            )
        return self._confirmed


class PVPickTool:
    MODE_MEASURE = "measure"
    MODE_PLANE = "plane"
    MODE_LOCK_SIDE = "lock_side"
    MODE_MOSSGUMMI = "mossgummi"
    MODE_KANTE = "kante"

    def __init__(self, path: str | None = None):
        self.path = path
        self.mesh = None  # pv.DataSet
        self.actor = None
        self.texture = None

        # picking state
        self.mode = self.MODE_MEASURE
        self.pending = []          # points being collected for current action
        self.measurements = []     # list[float]
        self.measure_pairs = []    # list[(p0,p1)]
        self.plane_points = None   # np.ndarray (3,3)
        self.plane_normal = None   # np.ndarray (3,)
        self.lock_side_point = None  # np.ndarray (3,)
        self.mossgummi_points = []   # list[np.ndarray (3,)]
        self.kante_points = []       # list[np.ndarray (3,)]

        # settings
        self.known_length_mm = 80.0
        self.point_size = 12
        self.line_width = 4
        self.point_actors = []
        self.line_actors = []
        self.plane_actor = None
        self.sym_axis_actor = None
        self.slice_actors = []
        self.slice_cache = None
        self.lock_side_actor = None
        self.mossgummi_actors = []
        self.kante_actors = []
        self.scale_applied = False
        self.scale_factor_last = 1.0
        self.input_mode = False
        self.input_buffer = ""
        self.input_mode_kind = None

        # cross-section stack params (default)
        self.cs_step_mm = max(0.001, _env_float("POLYGONFIRST_QUERSCHNITT_STEP_MM", 2.0))
        self.cs_sides = max(0, _env_int("POLYGONFIRST_QUERSCHNITT_SIDES", 5))
        self.cs_side_mode = _env_side_mode("POLYGONFIRST_QUERSCHNITT_SIDE_MODE", "both")
        self.montageart = None
        self.montage_label_id = None

        # trimesh cache
        self._tmesh_cache: "tuple | None" = None   # (pv_mesh_id, trimesh_obj)

        # plotter
        self.pl = pv.Plotter(window_size=(1400, 900))
        self._build_ui_text()
        self._build_ui_widgets()
        self._bind_keys()

        # enable surface picking
        self.pl.enable_surface_point_picking(
            callback=self._on_pick,
            show_message=False,
            show_point=False,
            color="red",
            point_size=self.point_size,
            tolerance=0.025,
            left_clicking=True,
        )

        if path:
            self.load(path)

    # ---------- UI ----------
    def _build_ui_text(self):
        self.hud_id = _pv_text(self.pl, "", position="lower_left", font_size=12)

    def _build_ui_widgets(self):
        # Clear existing widgets (after plotter reset)
        try:
            self.pl.clear_button_widgets()
        except Exception:
            pass
        try:
            self.pl.clear_slider_widgets()
        except Exception:
            pass
        try:
            self.pl.clear_radio_button_widgets()
        except Exception:
            pass

        win_w, win_h = self.pl.window_size
        pixel_scale = 2.0 if sys.platform == "darwin" else 1.0
        win_w_px = win_w * pixel_scale
        win_h_px = win_h * pixel_scale

        ui_scale = 1.2
        scale = ui_scale * pixel_scale

        x = int(10 * scale)
        y = int(win_h_px - 10 * scale)
        font = max(12, int(14 * ui_scale))
        btn_size = int(34 * scale)
        y_step = int(42 * scale)
        small_gap = int(26 * scale)
        big_gap = int(56 * scale)
        label_dx = int(46 * scale)
        label_dy = int(6 * scale)

        # Hint text aligned with button column (top-left)
        try:
            self.pl.remove_actor(self.ui_hint_id)
        except Exception:
            pass
        self.ui_hint_id = _pv_text(
            self.pl,
            "SHIFT + Left Click: Punkt wählen",
            position=(x, y),
            font_size=font,
        )
        y -= int(32 * scale)

        self.load_btn = self.pl.add_checkbox_button_widget(
            callback=self._on_load_obj_btn,
            value=False,
            position=(x, y),
            size=btn_size,
            color_on="orange",
            color_off="grey",
        )
        _pv_text(self.pl, "OBJ laden", position=(x + label_dx, y + label_dy), font_size=font)
        y -= y_step

        self.mode_measure_btn = self.pl.add_checkbox_button_widget(
            callback=self._on_mode_measure_btn,
            value=(self.mode == self.MODE_MEASURE),
            position=(x, y),
            size=btn_size,
            color_on="green",
            color_off="grey",
        )
        _pv_text(self.pl, "1. Messung", position=(x + label_dx, y + label_dy), font_size=font)
        y -= small_gap

        _pv_text(self.pl, "Bekanntes Maß (mm)", position=(x, y), font_size=font)
        y -= y_step

        self.known_btn = self.pl.add_checkbox_button_widget(
            callback=self._on_known_len_btn,
            value=False,
            position=(x, y),
            size=btn_size,
            color_on="orange",
            color_off="grey",
        )
        _pv_text(self.pl, "Wert eingeben", position=(x + label_dx, y + label_dy), font_size=font)
        y -= y_step

        self.scale_btn = self.pl.add_checkbox_button_widget(
            callback=self._on_apply_scale_btn,
            value=False,
            position=(x, y),
            size=btn_size,
            color_on="orange",
            color_off="grey",
        )
        _pv_text(self.pl, "Skalierung anwenden", position=(x + label_dx, y + label_dy), font_size=font)
        y -= big_gap

        self.mode_plane_btn = self.pl.add_checkbox_button_widget(
            callback=self._on_mode_plane_btn,
            value=(self.mode == self.MODE_PLANE),
            position=(x, y),
            size=btn_size,
            color_on="green",
            color_off="grey",
        )
        _pv_text(self.pl, "2. Ebene", position=(x + label_dx, y + label_dy), font_size=font)
        y -= y_step

        self.mode_lock_side_btn = self.pl.add_checkbox_button_widget(
            callback=self._on_mode_lock_side_btn,
            value=(self.mode == self.MODE_LOCK_SIDE),
            position=(x, y),
            size=btn_size,
            color_on="green",
            color_off="grey",
        )
        _pv_text(self.pl, "3. Klebe-Seite", position=(x + label_dx, y + label_dy), font_size=font)
        y -= y_step

        self.mode_mossgummi_btn = self.pl.add_checkbox_button_widget(
            callback=self._on_mode_mossgummi_btn,
            value=(self.mode == self.MODE_MOSSGUMMI),
            position=(x, y),
            size=btn_size,
            color_on="#1565c0",
            color_off="grey",
        )
        _pv_text(self.pl, "4. Mossgummi", position=(x + label_dx, y + label_dy), font_size=font)
        y -= y_step

        self.mode_kante_btn = self.pl.add_checkbox_button_widget(
            callback=self._on_mode_kante_btn,
            value=(self.mode == self.MODE_KANTE),
            position=(x, y),
            size=btn_size,
            color_on="blue",
            color_off="grey",
        )
        _pv_text(self.pl, "5. Kante", position=(x + label_dx, y + label_dy), font_size=font)
        y -= y_step

        self.montage_btn = self.pl.add_checkbox_button_widget(
            callback=self._on_montage_btn,
            value=False,
            position=(x, y),
            size=btn_size,
            color_on="orange",
            color_off="grey",
        )
        self._draw_montage_label((x + label_dx, y + label_dy), font)
        y -= y_step

        self.stack_btn = self.pl.add_checkbox_button_widget(
            callback=self._on_export_stack_btn,
            value=False,
            position=(x, y),
            size=btn_size,
            color_on="orange",
            color_off="grey",
        )
        _pv_text(self.pl, "Querschnitt export", position=(x + label_dx, y + label_dy), font_size=font)
        y -= big_gap

        self.undo_btn = self.pl.add_checkbox_button_widget(
            callback=self._on_undo_btn,
            value=False,
            position=(x, y),
            size=btn_size,
            color_on="orange",
            color_off="grey",
        )
        _pv_text(self.pl, "Zurück (letzter Punkt)", position=(x + label_dx, y + label_dy), font_size=font)

    def _draw_montage_label(self, position=None, font_size=None):
        if position is not None:
            self.montage_label_position = position
        if font_size is not None:
            self.montage_label_font_size = font_size
        pos = getattr(self, "montage_label_position", (10, 10))
        font = getattr(self, "montage_label_font_size", 14)
        try:
            if self.montage_label_id is not None:
                self.pl.remove_actor(self.montage_label_id, reset_camera=False)
        except Exception:
            pass
        label = f"Montageart: {self.montageart if is_valid_montageart(self.montageart) else '-'}"
        self.montage_label_id = _pv_text(self.pl, label, position=pos, font_size=font)

    def _update_hud(self, extra=""):
        mean = float(np.mean(self.measurements)) if self.measurements else None
        factor = (self.known_length_mm / mean) if (mean and mean > 0) else None

        lines = []
        lines.append(f"Mode: {self.mode}")
        lines.append(f"Known length (mm): {self.known_length_mm:.6g}")
        lines.append(f"Measurements: {len(self.measurements)}")
        if mean is not None:
            lines.append(f"Mean distance: {mean:.6g} (mesh units)")
        if factor is not None:
            lines.append(f"Scale factor: {factor:.8f}")
        if self.plane_normal is not None:
            n = self.plane_normal
            lines.append(f"Plane normal: [{n[0]:.4f}, {n[1]:.4f}, {n[2]:.4f}]")
        if self.lock_side_point is not None:
            p = self.lock_side_point
            lines.append(f"Lock side point: [{p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}]")
        lines.append(f"Montageart: {self.montageart if is_valid_montageart(self.montageart) else '-'}")
        if extra:
            lines.append("")
            lines.append(extra)

        self.pl.remove_actor(self.hud_id, reset_camera=False)
        self.hud_id = _pv_text(self.pl, "\n".join(lines), position="lower_left", font_size=12)

    # ---------- Mesh IO ----------
    def load(self, path: str, reuse_plotter: bool = False):
        if not os.path.isfile(path):
            raise FileNotFoundError(path)

        mesh = pv.read(path)
        if mesh.n_points == 0:
            raise ValueError("Mesh has 0 points")

        try:
            mesh = mesh.triangulate()
        except Exception:
            pass

        self.mesh = mesh
        self.path = path
        self.point_actors = []
        self.line_actors = []
        self.plane_actor = None
        self.slice_actors = []
        self.slice_cache = None
        self.lock_side_point = None
        self.lock_side_actor = None
        self.mossgummi_points = []
        self.mossgummi_actors = []
        self.kante_points = []
        self.kante_actors = []
        self._tmesh_cache = None  # invalidate on new mesh

        try:
            self.pl.clear()
        except Exception:
            pass
        if not reuse_plotter:
            self.pl = pv.Plotter(window_size=(1400, 900))
        self._build_ui_text()
        self._build_ui_widgets()
        self._bind_keys()

        texture = None
        if path.lower().endswith(".obj"):
            texture = self._find_obj_texture(path)

        self.texture = texture if (texture is not None and self._mesh_has_tcoords(self.mesh)) else None

        if self.texture is not None:
            self.actor = self.pl.add_mesh(self.mesh, show_edges=False, texture=self.texture)
        else:
            self.actor = self.pl.add_mesh(self.mesh, show_edges=False)
        self.pl.show_axes()

        self.pl.enable_surface_point_picking(
            callback=self._on_pick,
            show_message=False,
            show_point=False,
            color="red",
            point_size=self.point_size,
            tolerance=0.025,
            left_clicking=True,
        )

        tex_note = " | texture: yes" if self.texture is not None else " | texture: no"
        self._update_hud(f"Loaded: {os.path.basename(path)}{tex_note}")

    def _mesh_has_tcoords(self, mesh) -> bool:
        try:
            tc = mesh.active_texture_coordinates
            return tc is not None and len(tc) > 0
        except Exception:
            return False

    def _find_obj_texture(self, obj_path: str):
        obj_dir = os.path.dirname(obj_path)
        mtl_files = []

        try:
            with open(obj_path, "r", errors="ignore") as f:
                for line in f:
                    if line.lower().startswith("mtllib"):
                        parts = shlex.split(line.strip())
                        for name in parts[1:]:
                            mtl_files.append(os.path.join(obj_dir, name))
        except Exception:
            return None

        for mtl in mtl_files:
            if not os.path.isfile(mtl):
                continue
            try:
                with open(mtl, "r", errors="ignore") as f:
                    for line in f:
                        if line.lower().startswith("map_kd"):
                            parts = shlex.split(line.strip())
                            if len(parts) < 2:
                                continue
                            tex_name = parts[-1]
                            tex_path = tex_name
                            if not os.path.isabs(tex_path):
                                tex_path = os.path.normpath(os.path.join(os.path.dirname(mtl), tex_path))
                            if os.path.isfile(tex_path):
                                try:
                                    return pv.read_texture(tex_path)
                                except Exception:
                                    return None
            except Exception:
                continue

        return None

    # ---------- Picking ----------
    def _on_pick(self, point):
        if self.mesh is None:
            self._update_hud("No mesh loaded.")
            return

        if not self._is_shift_down():
            self._update_hud("SHIFT gedrückt halten zum Messen.")
            return

        p = np.asarray(point, dtype=float).reshape(3)
        if self.mode == self.MODE_MEASURE:
            self.pending.append(p)
            self._draw_measure_points()
            if len(self.pending) == 1:
                self._update_hud("Measure: Punkt A gesetzt. Wähle Punkt B (SHIFT+Klick).")
                return
            if len(self.pending) == 2:
                p0, p1 = self.pending
                d = float(np.linalg.norm(p1 - p0))
                self.measurements.append(d)
                self.measure_pairs.append((p0, p1))
                self.pending = []
                self._draw_measure_lines()
                self._draw_measure_points()
                self._update_hud(f"Messung gespeichert: {d:.6g}. Weitere Messung? SHIFT+Klick 2 Punkte.")
                return

        if self.mode == self.MODE_PLANE:
            self.pending.append(p)
            self._draw_measure_points()
            if len(self.pending) < 3:
                self._update_hud(f"Ebene: Punkt {len(self.pending)}/3 gesetzt.")
                return
            if len(self.pending) == 3:
                pts = np.array(self.pending, dtype=float)
                self.pending = []
                self._set_plane(pts)
                return

        if self.mode == self.MODE_LOCK_SIDE:
            self.lock_side_point = p
            self._draw_lock_side_point()
            self.slice_cache = None
            self._update_hud("Klebe-Seitenpunkt gesetzt.")
            return

        if self.mode == self.MODE_MOSSGUMMI:
            p_proj = self._project_onto_plane(p)
            self.mossgummi_points.append(p_proj)
            self._draw_mossgummi_points()
            self.slice_cache = None
            on_plane = self.plane_points is not None
            suffix = " (auf Ebene projiziert)" if on_plane else " (keine Ebene gesetzt)"
            self._update_hud(f"Mossgummi-Punkt gesetzt ({len(self.mossgummi_points)} gesamt){suffix}.")
            return

        if self.mode == self.MODE_KANTE:
            p_proj = self._project_onto_plane(p)
            self.kante_points.append(p_proj)
            self._draw_kante_points()
            self.slice_cache = None
            on_plane = self.plane_points is not None
            suffix = " (auf Ebene projiziert)" if on_plane else " (keine Ebene gesetzt)"
            self._update_hud(f"Kanten-Punkt gesetzt ({len(self.kante_points)} gesamt){suffix}.")
            return

    def _draw_measure_lines(self):
        if self.mesh is None:
            return

        self._remove_measure_lines()

        for (p0, p1) in self.measure_pairs:
            line = pv.Line(p0, p1, resolution=1)
            actor = self.pl.add_mesh(
                line,
                line_width=self.line_width,
                color="yellow",
                render_lines_as_tubes=True,
            )
            self.line_actors.append(actor)

        self._draw_measure_points()

        if self.plane_points is not None and self.plane_normal is not None:
            self._draw_plane_vis()

        self._update_hud()

    def _project_onto_plane(self, p: np.ndarray) -> np.ndarray:
        """Projiziert p senkrecht auf die Schnittebene. Gibt p unverändert zurück wenn keine Ebene gesetzt."""
        if self.plane_points is None or self.plane_normal is None:
            return p
        n = self.plane_normal / np.linalg.norm(self.plane_normal)
        plane_center = np.mean(self.plane_points, axis=0)
        dist = float(np.dot(p - plane_center, n))
        return p - dist * n

    # ---------- Plane ----------
    def _set_plane(self, pts):
        v1 = pts[1] - pts[0]
        v2 = pts[2] - pts[0]
        n = np.cross(v1, v2)
        if np.linalg.norm(n) < 1e-9:
            self._update_hud("Plane invalid: points nearly collinear.")
            return
        n = normalize(n)

        self.plane_points = pts
        self.plane_normal = n
        self._clear_lock_side(reset_cache=False)
        self._remove_slice_actors()
        self._draw_measure_lines()
        self._update_hud("Plane set. Vorschau wird erstellt. Optional: Klebe-Seite setzen.")
        self._update_slice_preview()

    def _draw_plane_vis(self):
        if self.plane_actor is not None:
            try:
                self.pl.remove_actor(self.plane_actor, reset_camera=False)
            except Exception:
                pass
            self.plane_actor = None

        if self.plane_points is None or self.plane_normal is None:
            return

        pts = self.plane_points
        n = self.plane_normal
        c = pts.mean(axis=0)

        u = normalize(pts[1] - pts[0])
        v = normalize(np.cross(n, u))

        b = np.asarray(self.mesh.bounds)
        diag = float(np.linalg.norm([b[1]-b[0], b[3]-b[2], b[5]-b[4]]))
        size = max(diag * 0.15, 10.0)

        corners = np.array([
            c + ( u + v) * size,
            c + ( u - v) * size,
            c + (-u - v) * size,
            c + (-u + v) * size,
        ], dtype=float)

        faces = np.hstack([[4, 0, 1, 2, 3]])
        quad = pv.PolyData(corners, faces)
        self.plane_actor = self.pl.add_mesh(quad, opacity=0.25, color="dodgerblue")

    def _draw_sym_axis(self):
        """Symmetrieachse des Querschnitts als rote Linie anzeigen.
        Richtung per PCA aus den 3D-Schnittscheibenpunkten ermittelt –
        entspricht der Hauptachse die auch im 2D-Editor als x=0 erscheint."""
        if self.sym_axis_actor is not None:
            try:
                self.pl.remove_actor(self.sym_axis_actor, reset_camera=False)
            except Exception:
                pass
            self.sym_axis_actor = None
        if self.plane_points is None or self.plane_normal is None or self.mesh is None:
            return

        # Hauptachse per PCA aus den Schnittscheiben-Punkten (3D)
        axis_dir = None
        centroid_3d = np.mean(self.plane_points, axis=0)
        if self.slice_cache is not None:
            slices_3d = self.slice_cache.get("slices_3d", [])
            # Referenzschnitt (Offset ≈ 0) bevorzugen, sonst alle zusammen
            ref = min(slices_3d, key=lambda s: abs(s.get("offset", 999)), default=None)
            all_pts = []
            if ref is not None and ref.get("points") is not None:
                all_pts = ref["points"]
            if len(all_pts) < 4:
                for s in slices_3d:
                    if s.get("points") is not None:
                        all_pts = all_pts + list(s["points"])
            if len(all_pts) >= 4:
                pts3 = np.asarray(all_pts, dtype=float)
                centroid_3d = pts3.mean(axis=0)
                centered = pts3 - centroid_3d
                cov = centered.T @ centered
                _, eigvecs = np.linalg.eigh(cov)
                # Größter Eigenwert = Richtung der größten Streuung (Längsachse des Ovals)
                major = eigvecs[:, -1]
                # Auf Schnittebene projizieren damit die Linie in der Ebene bleibt
                n_hat = self.plane_normal / float(np.linalg.norm(self.plane_normal))
                major = major - float(np.dot(major, n_hat)) * n_hat
                l = float(np.linalg.norm(major))
                if l > 1e-9:
                    axis_dir = major / l

        if axis_dir is None:
            # Fallback: Weltkoordinate Z auf Ebene projiziert
            n_hat = self.plane_normal / float(np.linalg.norm(self.plane_normal))
            proj = np.array([0.0, 0.0, 1.0])
            proj = proj - float(np.dot(proj, n_hat)) * n_hat
            if float(np.linalg.norm(proj)) < 0.1:
                proj = np.array([0.0, 1.0, 0.0])
                proj = proj - float(np.dot(proj, n_hat)) * n_hat
            axis_dir = proj / float(np.linalg.norm(proj))

        b = np.asarray(self.mesh.bounds)
        half = max(float(np.linalg.norm([b[1]-b[0], b[3]-b[2], b[5]-b[4]])) * 0.14, 10.0)
        line = pv.Line(centroid_3d - axis_dir * half, centroid_3d + axis_dir * half)
        self.sym_axis_actor = self.pl.add_mesh(
            line, color="#e53935", line_width=3.0, render_lines_as_tubes=True
        )

    # ---------- Actions ----------
    def _set_all_mode_btns_off(self):
        for btn in (
            getattr(self, "mode_measure_btn", None),
            getattr(self, "mode_plane_btn", None),
            getattr(self, "mode_lock_side_btn", None),
            getattr(self, "mode_mossgummi_btn", None),
            getattr(self, "mode_kante_btn", None),
        ):
            try:
                if btn is not None:
                    btn.GetRepresentation().SetState(0)
            except Exception:
                pass

    def _set_mode_measure(self):
        if self.input_mode:
            return
        self.mode = self.MODE_MEASURE
        self.pending = []
        self._set_all_mode_btns_off()
        try:
            self.mode_measure_btn.GetRepresentation().SetState(1)
        except Exception:
            pass
        self._update_hud("Mode set: MEASURE (2 points).")

    def _set_mode_plane(self):
        if self.input_mode:
            return
        self.mode = self.MODE_PLANE
        self.pending = []
        self._set_all_mode_btns_off()
        try:
            self.mode_plane_btn.GetRepresentation().SetState(1)
        except Exception:
            pass
        self._update_hud("Mode set: PLANE (3 points).")

    def _set_mode_lock_side(self):
        if self.input_mode:
            return
        self.mode = self.MODE_LOCK_SIDE
        self.pending = []
        self._set_all_mode_btns_off()
        try:
            self.mode_lock_side_btn.GetRepresentation().SetState(1)
        except Exception:
            pass
        self._update_hud("Mode set: LOCK SIDE (1 Punkt).")

    def _set_mode_mossgummi(self):
        if self.input_mode:
            return
        self.mode = self.MODE_MOSSGUMMI
        self.pending = []
        self._set_all_mode_btns_off()
        try:
            self.mode_mossgummi_btn.GetRepresentation().SetState(1)
        except Exception:
            pass
        self._update_hud("Mode set: MOSSGUMMI (beliebig viele Punkte, SHIFT+Klick).")

    def _set_mode_kante(self):
        if self.input_mode:
            return
        self.mode = self.MODE_KANTE
        self.pending = []
        self._set_all_mode_btns_off()
        try:
            self.mode_kante_btn.GetRepresentation().SetState(1)
        except Exception:
            pass
        self._update_hud("Mode set: KANTE (beliebig viele Punkte, SHIFT+Klick).")

    def _set_montageart(self, value, update_hud=True):
        self.montageart = str(value).strip() if is_valid_montageart(value) else None
        try:
            self.montage_btn.GetRepresentation().SetState(0)
        except Exception:
            pass
        self._draw_montage_label()
        if update_hud:
            self._update_hud(f"Montageart gesetzt: {self.montageart if self.montageart else '-'}")

    def _clear_measurements(self):
        if self.input_mode:
            return
        self.pending = []
        self.measurements = []
        self.measure_pairs = []
        self._draw_measure_lines()
        self._update_hud("Measurements cleared.")

    def _clear_plane(self):
        if self.input_mode:
            return
        self.pending = []
        self.plane_points = None
        self.plane_normal = None
        self._clear_lock_side(reset_cache=False)
        if self.plane_actor is not None:
            try:
                self.pl.remove_actor(self.plane_actor, reset_camera=False)
            except Exception:
                pass
            self.plane_actor = None
        if self.sym_axis_actor is not None:
            try:
                self.pl.remove_actor(self.sym_axis_actor, reset_camera=False)
            except Exception:
                pass
            self.sym_axis_actor = None
        self._remove_slice_actors()
        self._draw_measure_lines()
        self._update_hud("Plane cleared.")

    def _clear_all(self):
        if self.input_mode:
            return
        self.pending = []
        self.measurements = []
        self.measure_pairs = []
        self.plane_points = None
        self.plane_normal = None
        self._clear_lock_side(reset_cache=False)
        self.mossgummi_points = []
        self._remove_mossgummi_actors()
        self.kante_points = []
        self._remove_kante_actors()
        if self.plane_actor is not None:
            try:
                self.pl.remove_actor(self.plane_actor, reset_camera=False)
            except Exception:
                pass
            self.plane_actor = None
        if self.sym_axis_actor is not None:
            try:
                self.pl.remove_actor(self.sym_axis_actor, reset_camera=False)
            except Exception:
                pass
            self.sym_axis_actor = None
        self._remove_slice_actors()
        self._draw_measure_lines()
        self._update_hud("All cleared.")

    # ---------- UI callbacks ----------
    def _on_mode_measure_btn(self, state):
        if state:
            self._set_mode_measure()

    def _on_load_obj_btn(self, state):
        if state:
            self._restart_for_obj_dialog()
            try:
                self.load_btn.GetRepresentation().SetState(0)
            except Exception:
                pass

    def _on_mode_plane_btn(self, state):
        if state:
            self._set_mode_plane()

    def _on_mode_lock_side_btn(self, state):
        if state:
            self._set_mode_lock_side()

    def _on_mode_mossgummi_btn(self, state):
        if state:
            self._set_mode_mossgummi()

    def _on_mode_kante_btn(self, state):
        if state:
            self._set_mode_kante()

    def _on_montage_btn(self, state):
        if state:
            self._set_montageart("1" if self.montageart != "1" else "2")

    def _on_undo_btn(self, state):
        if state:
            self._undo_last_point()
            try:
                self.undo_btn.GetRepresentation().SetState(0)
            except Exception:
                pass

    def _on_apply_scale_btn(self, state):
        if state:
            self._apply_scale()
            try:
                self.scale_btn.GetRepresentation().SetState(0)
            except Exception:
                pass

    def _on_export_stack_btn(self, state):
        if not state:
            return
        try:
            self.stack_btn.GetRepresentation().SetState(0)
        except Exception:
            pass
        data = self._compute_export_data()
        if data is None:
            return

        try:
            LAST_EXPORT_FILE.write_text("", encoding="utf-8")
        except Exception:
            pass

        # Store data; show() will open the preview-first editor after this window closes.
        self._pending_editor_data = data
        self._update_hud(
            "Querschnitt berechnet.\nVorschau wird geoeffnet..."
        )
        try:
            self.pl.iren.interactor.TerminateApp()
        except Exception:
            self.pl.close()

    def _on_known_len_btn(self, state):
        if state:
            self._start_known_length_input()
            try:
                self.known_btn.GetRepresentation().SetState(0)
            except Exception:
                pass

    def _start_known_length_input(self):
        self.input_mode = True
        self.input_buffer = ""
        self.input_mode_kind = "known_len"
        self._update_hud("Eingabe bekanntes Maß (mm):  (Enter = OK, Esc = Abbruch)")

    def _input_key(self, ch: str):
        if not self.input_mode:
            return
        if self.input_mode_kind == "known_len" and ch not in "0123456789.,-":
            return
        if ch == "backspace":
            self.input_buffer = self.input_buffer[:-1]
        elif ch == "enter":
            if self.input_mode_kind == "known_len":
                self._commit_known_length()
            return
        elif ch == "escape":
            self._cancel_input()
            return
        else:
            self.input_buffer += ch

        buf = self.input_buffer if self.input_buffer else "_"
        self._update_hud(f"Eingabe bekanntes Maß (mm): {buf}  (Enter = OK, Esc = Abbruch)")

    def _commit_known_length(self):
        buf = self.input_buffer.strip().replace(",", ".")
        if not buf:
            self._cancel_known_length()
            return
        try:
            val = float(buf)
        except Exception:
            self._update_hud("Ungültiger Wert.")
            return
        if not np.isfinite(val) or val <= 0:
            self._update_hud("Ungültiger Wert.")
            return
        self.known_length_mm = float(val)
        self.input_mode = False
        self.input_buffer = ""
        self.input_mode_kind = None
        self._update_hud("Known length updated.")

    def _cancel_input(self):
        self.input_mode = False
        self.input_buffer = ""
        self.input_mode_kind = None
        self._update_hud("Eingabe abgebrochen.")

    def _restart_for_obj_dialog(self):
        if self.input_mode:
            return
        self._update_hud("Neustart für Dateiauswahl...")
        try:
            self.pl.close()
        except Exception:
            pass
        script_path = os.path.abspath(__file__)
        os.execv(sys.executable, [sys.executable, script_path, "--choose"])

    def _draw_measure_points(self):
        self._remove_measure_points()
        points = []
        for (p0, p1) in self.measure_pairs:
            points.append(p0)
            points.append(p1)
        points.extend(self.pending)

        if len(points) == 0:
            return

        pts = pv.PolyData(np.asarray(points, dtype=float))
        actor = self.pl.add_mesh(
            pts,
            color="red",
            point_size=self.point_size,
            render_points_as_spheres=True,
        )
        self.point_actors.append(actor)

    def _draw_lock_side_point(self):
        self._remove_lock_side_actor()
        if self.lock_side_point is None:
            return
        pts = pv.PolyData(np.asarray([self.lock_side_point], dtype=float))
        self.lock_side_actor = self.pl.add_mesh(
            pts,
            color="magenta",
            point_size=max(self.point_size + 4, 16),
            render_points_as_spheres=True,
        )

    def _clear_lock_side(self, reset_cache=True):
        self.lock_side_point = None
        if reset_cache:
            self.slice_cache = None
        self._remove_lock_side_actor()

    def _remove_lock_side_actor(self):
        if self.lock_side_actor is not None:
            try:
                self.pl.remove_actor(self.lock_side_actor, reset_camera=False)
            except Exception:
                pass
            self.lock_side_actor = None

    def _draw_mossgummi_points(self):
        self._remove_mossgummi_actors()
        if not self.mossgummi_points:
            return
        pts = pv.PolyData(np.asarray(self.mossgummi_points, dtype=float))
        actor = self.pl.add_mesh(
            pts,
            color="#1565c0",
            point_size=max(self.point_size + 2, 14),
            render_points_as_spheres=True,
        )
        self.mossgummi_actors.append(actor)

    def _remove_mossgummi_actors(self):
        for actor in self.mossgummi_actors:
            try:
                self.pl.remove_actor(actor, reset_camera=False)
            except Exception:
                pass
        self.mossgummi_actors = []

    def _draw_kante_points(self):
        self._remove_kante_actors()
        if not self.kante_points:
            return
        pts = pv.PolyData(np.asarray(self.kante_points, dtype=float))
        actor = self.pl.add_mesh(
            pts,
            color="blue",
            point_size=max(self.point_size + 2, 14),
            render_points_as_spheres=True,
        )
        self.kante_actors.append(actor)

    def _remove_kante_actors(self):
        for actor in self.kante_actors:
            try:
                self.pl.remove_actor(actor, reset_camera=False)
            except Exception:
                pass
        self.kante_actors = []

    def _remove_measure_lines(self):
        for actor in self.line_actors:
            try:
                self.pl.remove_actor(actor, reset_camera=False)
            except Exception:
                pass
        self.line_actors = []

    def _remove_measure_points(self):
        for actor in self.point_actors:
            try:
                self.pl.remove_actor(actor, reset_camera=False)
            except Exception:
                pass
        self.point_actors = []

    def _remove_slice_actors(self):
        for actor in self.slice_actors:
            try:
                self.pl.remove_actor(actor, reset_camera=False)
            except Exception:
                pass
        self.slice_actors = []

    def _bind_keys(self):
        self.pl.add_key_event("m", self._set_mode_measure)
        self.pl.add_key_event("p", self._set_mode_plane)
        self.pl.add_key_event("l", self._set_mode_lock_side)
        self.pl.add_key_event("g", self._set_mode_mossgummi)
        self.pl.add_key_event("k", self._set_mode_kante)
        self.pl.add_key_event("c", self._clear_all)
        self.pl.add_key_event("x", self._clear_measurements)
        self.pl.add_key_event("z", self._clear_plane)
        self.pl.add_key_event("a", self._apply_scale)
        self.pl.add_key_event("r", self._align_plane_to_z)
        self.pl.add_key_event("e", self._export_obj)
        self.pl.add_key_event("q", lambda: self._on_export_stack_btn(True))

        for d in "0123456789":
            self.pl.add_key_event(d, lambda d=d: self._input_key(d))
        self.pl.add_key_event(".", lambda: self._input_key("."))
        self.pl.add_key_event(",", lambda: self._input_key(","))
        self.pl.add_key_event("BackSpace", lambda: self._input_key("backspace"))
        self.pl.add_key_event("Return", lambda: self._input_key("enter"))
        self.pl.add_key_event("KP_Enter", lambda: self._input_key("enter"))
        self.pl.add_key_event("Enter", lambda: self._input_key("enter"))
        self.pl.add_key_event("Escape", lambda: self._input_key("escape"))

    def _is_shift_down(self) -> bool:
        try:
            iren = getattr(self.pl, "iren", None)
            interactor = getattr(iren, "interactor", None) if iren is not None else None
            if interactor is None:
                interactor = getattr(self.pl, "interactor", None)
            if interactor is not None and hasattr(interactor, "GetShiftKey"):
                return bool(interactor.GetShiftKey())
        except Exception:
            pass
        return False

    def _undo_last_point(self):
        # If we're currently picking points, remove the last pending point
        if self.pending:
            self.pending.pop()
            self._draw_measure_points()
            self._update_hud("Letzter Punkt entfernt.")
            return

        # Otherwise remove last measurement pair if in measure mode
        if self.mode == self.MODE_MEASURE and self.measure_pairs:
            self.measure_pairs.pop()
            if self.measurements:
                self.measurements.pop()
            self._draw_measure_lines()
            self._update_hud("Letzte Messung entfernt.")
            return

        # In plane mode: clear the plane if already set
        if self.mode == self.MODE_PLANE and self.plane_points is not None:
            self._clear_plane()
            self._update_hud("Ebene gelöscht.")
            return

        if self.mode == self.MODE_LOCK_SIDE and self.lock_side_point is not None:
            self._clear_lock_side()
            self._update_hud("Klebe-Seitenpunkt gelöscht.")
            return

        if self.mode == self.MODE_MOSSGUMMI and self.mossgummi_points:
            self.mossgummi_points.pop()
            self._draw_mossgummi_points()
            self.slice_cache = None
            self._update_hud(f"Letzter Mossgummi-Punkt entfernt ({len(self.mossgummi_points)} verbleibend).")
            return

        if self.mode == self.MODE_KANTE and self.kante_points:
            self.kante_points.pop()
            self._draw_kante_points()
            self.slice_cache = None
            self._update_hud(f"Letzter Kanten-Punkt entfernt ({len(self.kante_points)} verbleibend).")
            return

        self._update_hud("Kein Punkt zum Entfernen.")

    def _apply_scale(self):
        if self.input_mode:
            return
        if self.mesh is None:
            self._update_hud("No mesh loaded.")
            return
        if not self.measurements:
            self._update_hud("No measurements. Pick 2 points first.")
            return

        mean = float(np.mean(self.measurements))
        if not np.isfinite(mean) or mean <= 0:
            self._update_hud("Invalid mean.")
            return

        factor = float(self.known_length_mm / mean)
        self.scale_factor_last = factor
        self.scale_applied = True

        center = np.asarray(self.mesh.center)
        pts = self.mesh.points.copy()
        pts = (pts - center) * factor + center
        self.mesh.points = pts
        if self.lock_side_point is not None:
            self.lock_side_point = (self.lock_side_point - center) * factor + center
            self._draw_lock_side_point()
        if self.mossgummi_points:
            self.mossgummi_points = [(p - center) * factor + center for p in self.mossgummi_points]
            self._draw_mossgummi_points()
        if self.kante_points:
            self.kante_points = [(p - center) * factor + center for p in self.kante_points]
            self._draw_kante_points()
        try:
            self.pl.reset_camera()
            self.pl.render()
        except Exception:
            pass

        self._clear_measurements()
        self._update_hud(f"Scaled mesh by factor {factor:.8f}. Measurements reset.")

    def _align_plane_to_z(self):
        if self.input_mode:
            return
        if self.mesh is None:
            self._update_hud("No mesh loaded.")
            return
        if self.plane_points is None or self.plane_normal is None:
            self._update_hud("No plane set. Pick 3 points in Plane mode.")
            return

        target = np.array([0.0, 0.0, 1.0], dtype=float)
        R = rotation_matrix_from_vectors(self.plane_normal, target)

        pivot = self.plane_points[0].copy()
        pts = self.mesh.points.copy()
        pts = (pts - pivot) @ R.T + pivot
        self.mesh.points = pts

        plane_pts = (self.plane_points - pivot) @ R.T + pivot
        self.plane_points = plane_pts
        self.plane_normal = normalize(R @ self.plane_normal)
        if self.lock_side_point is not None:
            self.lock_side_point = (self.lock_side_point - pivot) @ R.T + pivot
            self._draw_lock_side_point()
        if self.mossgummi_points:
            self.mossgummi_points = [(p - pivot) @ R.T + pivot for p in self.mossgummi_points]
            self._draw_mossgummi_points()
        if self.kante_points:
            self.kante_points = [(p - pivot) @ R.T + pivot for p in self.kante_points]
            self._draw_kante_points()

        self._draw_measure_lines()
        self._update_hud("Aligned plane normal to +Z.")

    def _export_obj(self):
        if self.input_mode:
            return
        if self.mesh is None:
            self._update_hud("No mesh loaded.")
            return

        out_dir, export_name = _get_polygonfirst_export_context(self.path)
        base = f"{export_name}_edited"
        out_dir.mkdir(parents=True, exist_ok=True)
        out = os.path.join(str(out_dir), base + ".obj")
        if os.path.exists(out):
            i = 2
            while True:
                cand = os.path.join(os.path.dirname(out), f"{base}_{i}.obj")
                if not os.path.exists(cand):
                    out = cand
                    break
                i += 1

        self.mesh.save(out)
        self._update_hud(f"Exported OBJ: {os.path.basename(out)}")

    # ---------- Cross Section Export ----------
    def _export_querschnitt_stack(self):
        if self.input_mode:
            return
        if self.mesh is None:
            self._update_hud("Kein Mesh geladen.")
            return
        if not is_valid_montageart(self.montageart):
            self._update_hud("Export blockiert: Bitte Montageart 1 oder 2 wählen.")
            return
        if self.plane_points is None or self.plane_normal is None:
            self._update_hud("Keine Ebene gesetzt (3 Punkte im Ebenenmodus).")
            return
        if not np.all(np.isfinite(self.mesh.points)):
            self._update_hud("Mesh enthält ungültige Werte (NaN/Inf).")
            return
        if not np.all(np.isfinite(self.plane_points)) or not np.all(np.isfinite(self.plane_normal)):
            self._update_hud("Ebene enthält ungültige Werte (NaN/Inf).")
            return
        n_norm = float(np.linalg.norm(self.plane_normal))
        if not np.isfinite(n_norm) or n_norm < 1e-9:
            self._update_hud("Ebenennormale ist ungültig.")
            return

        scale = self._compute_scale_for_export()

        step = float(self.cs_step_mm)
        sides = int(self.cs_sides)

        plane_point = np.mean(self.plane_points, axis=0)
        plane_normal = self.plane_normal / n_norm

        # Use cached preview if scale matches
        if self._slice_cache_matches(scale, step, sides):
            slices = self.slice_cache["slices"]
            picked_aligned = self.slice_cache["picked_aligned"]
            lock_side_aligned = self.slice_cache.get("lock_side_aligned")
            stats = self.slice_cache["stats"]
            mean_pts = self.slice_cache["mean_pts"]
            mean_perimeter = self.slice_cache["mean_perimeter"]
            slices_3d = self.slice_cache["slices_3d"]
            mossgummi_aligned = self.slice_cache.get("mossgummi_aligned", [])
            kante_aligned = self.slice_cache.get("kante_aligned", [])
        else:
            try:
                tmesh = self._to_trimesh(self.mesh)
            except Exception as e:
                self._update_hud(f"TriMesh Fehler: {e}")
                return
            try:
                slices, picked_aligned, lock_side_aligned, stats, mean_pts, mean_perimeter, slices_3d, mossgummi_aligned, kante_aligned = self._compute_slices(
                    tmesh, plane_point, plane_normal, scale, step, sides
                )
            except Exception as e:
                self._update_hud(f"Querschnitt Fehler: {e}")
                return
            self.slice_cache = {
                "scale": scale,
                "step": step,
                "sides": sides,
                "side_mode": self.cs_side_mode,
                "slices": slices,
                "picked_aligned": picked_aligned,
                "lock_side_aligned": lock_side_aligned,
                "stats": stats,
                "mean_pts": mean_pts,
                "mean_perimeter": mean_perimeter,
                "slices_3d": slices_3d,
                "mossgummi_aligned": mossgummi_aligned,
                "kante_aligned": kante_aligned,
            }

        out_dir, export_name = _get_polygonfirst_export_context(self.path)
        out_dir.mkdir(parents=True, exist_ok=True)
        base = out_dir / f"{export_name}_querschnitt"

        dxf_stack_path = base.with_name(f"{base.name}_stack").with_suffix(".dxf")
        dxf_mean_path = base.with_suffix(".dxf")
        png_path = base.with_suffix(".png")

        qs.export_dxf_polylines(slices, dxf_stack_path)
        if len(mean_pts) > 0:
            qs.export_dxf_polyline(mean_pts, dxf_mean_path, layer="mean_smoothed")
        qs.export_png(
            slices,
            png_path,
            stats=stats,
            picked_points=picked_aligned,
            mean_perimeter_mm=mean_perimeter,
            lock_side_point=lock_side_aligned,
            mossgummi_points=mossgummi_aligned if mossgummi_aligned else None,
            kante_points=kante_aligned if kante_aligned else None,
        )

        # draw all slice contours in the 3D view (persist)
        self._draw_slice_actors(slices_3d)

        try:
            export_meta = {
                "source_mesh_path": str(self.path) if self.path else None,
                "dxf_mean_path": str(dxf_mean_path),
                "dxf_stack_path": str(dxf_stack_path),
                "png_path": str(png_path),
                "montageart": str(self.montageart),
                "symmetry_enabled": bool(POLYGONFIRST_ENFORCE_SYMMETRY),
                "querschnitt_step_mm": float(self.cs_step_mm),
                "querschnitt_sides": int(self.cs_sides),
                "querschnitt_side_mode": str(self.cs_side_mode),
                "lock_side_point_aligned": (
                    [float(lock_side_aligned[0]), float(lock_side_aligned[1])]
                    if lock_side_aligned is not None
                    else None
                ),
                "mossgummi_points_aligned": mossgummi_aligned if mossgummi_aligned else [],
                "kante_points_aligned": kante_aligned if kante_aligned else [],
            }
            LAST_EXPORT_FILE.write_text(json.dumps(export_meta, ensure_ascii=True, indent=2), encoding="utf-8")
        except Exception:
            pass

        self._update_hud(
            f"Export OK:\n{dxf_mean_path.name}\n{dxf_stack_path.name}\n{png_path.name}"
        )

    def _compute_slices(self, mesh, plane_point, plane_normal, scale, step, sides):
        if not np.all(np.isfinite(mesh.vertices)):
            raise ValueError("Mesh enthält ungültige Werte (NaN/Inf).")
        if not np.all(np.isfinite(plane_point)) or not np.all(np.isfinite(plane_normal)):
            raise ValueError("Ebene enthält ungültige Werte (NaN/Inf).")
        n_norm = float(np.linalg.norm(plane_normal))
        if not np.isfinite(n_norm) or n_norm < 1e-9:
            raise ValueError("Ebenennormale ist ungültig.")

        if self.cs_side_mode == "plus":
            indices = range(0, sides + 1)
        elif self.cs_side_mode == "minus":
            indices = range(-sides, 1)
        else:
            indices = range(-sides, sides + 1)
        offsets_mm = [i * step for i in indices]
        offsets_model = [off / scale for off in offsets_mm]

        with np.errstate(divide="ignore", over="ignore", invalid="ignore"):
            proj = mesh.vertices @ plane_normal
        if not np.all(np.isfinite(proj)):
            raise ValueError("Projektion der Vertices ist ungültig.")
        plane_d = float(plane_normal @ plane_point)
        min_off = float(proj.min() - plane_d)
        max_off = float(proj.max() - plane_d)

        slices_raw = []
        slices_with_tf = []
        slices_3d = []
        anchor_points_base = np.asarray(self.plane_points, dtype=float)
        for offset_mm, offset_model in zip(offsets_mm, offsets_model):
            if offset_model < min_off or offset_model > max_off:
                continue
            plane_origin = plane_point + offset_model * plane_normal
            anchor_points = anchor_points_base + offset_model * plane_normal
            section = mesh.section(plane_origin=plane_origin, plane_normal=plane_normal)
            if section is None:
                continue
            slice_planar, to_3d = section.to_2D()
            if to_3d is None or not np.all(np.isfinite(to_3d)):
                continue
            inv = np.linalg.inv(to_3d)
            anchors_h = np.c_[anchor_points, np.ones(len(anchor_points))]
            anchor_2d = (inv @ anchors_h.T).T[:, :2]
            pts = qs.choose_contour_by_anchor(slice_planar, anchor_2d)
            if not np.all(np.isfinite(pts)):
                continue
            slices_raw.append({"offset": float(offset_mm), "points": pts})
            slices_with_tf.append(
                {"offset": float(offset_mm), "points": pts, "to_3d": to_3d}
            )
            pts_h = np.c_[pts, np.zeros(len(pts)), np.ones(len(pts))]
            with np.errstate(divide="ignore", over="ignore", invalid="ignore"):
                pts_3d = (to_3d @ pts_h.T).T[:, :3]
            if not np.all(np.isfinite(pts_3d)):
                continue
            slices_3d.append({"offset": float(offset_mm), "points": pts_3d})

        if not slices_raw:
            raise ValueError("Keine Schnitte gefunden.")

        ref = next((s for s in slices_with_tf if abs(s["offset"]) < 1e-9), None)
        if ref is None:
            raise ValueError("Kein Schnitt bei Offset 0 gefunden (Picked-Points-Ebene).")
        ref_inv = np.linalg.inv(ref["to_3d"])
        ref_points = qs.map_points_to_ref_plane(ref["points"], ref["to_3d"], ref_inv)
        aligned_ref, center, R, translate_x, _info = qs.mirror_alignment(ref_points)
        ref_shift_y = 0.0
        if len(aligned_ref) > 0:
            ref_shift_y = 0.5 * (float(np.min(aligned_ref[:, 1])) + float(np.max(aligned_ref[:, 1])))

        picked = np.asarray(self.plane_points, dtype=float)
        picked_ref_h = np.c_[picked, np.ones(len(picked))]
        picked_ref = (ref_inv @ picked_ref_h.T).T[:, :2]
        picked_aligned = qs.apply_alignment(picked_ref, center, R, translate_x, scale)
        if len(picked_aligned) > 0:
            picked_aligned[:, 1] -= ref_shift_y

        slices = []
        for item in slices_with_tf:
            pts_ref = qs.map_points_to_ref_plane(item["points"], item["to_3d"], ref_inv)
            pts = qs.apply_alignment(pts_ref, center, R, translate_x, scale)
            pts = qs.center_y(pts)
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

        stats = None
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

        if widths and heights:
            w_min, w_max = min(widths), max(widths)
            h_min, h_max = min(heights), max(heights)
            if widths_nonzero:
                w_mean = float(np.mean(widths_nonzero))
                h_mean = float(np.mean(heights_nonzero))
            else:
                w_mean = float(np.mean(widths))
                h_mean = float(np.mean(heights))
            stats = {
                "width_min": float(w_min),
                "width_max": float(w_max),
                "width_mean": float(w_mean),
                "height_min": float(h_min),
                "height_max": float(h_max),
                "height_mean": float(h_mean),
            }

        mean_pts = qs.mean_contour(slices, n=400, smooth_window=9)
        mean_perimeter_mm = None
        if len(mean_pts) > 0 and widths and heights:
            current = mean_pts.max(axis=0) - mean_pts.min(axis=0)
            width_mean = float(np.mean(widths))
            height_mean = float(np.mean(heights))
            if current[0] > 0 and current[1] > 0:
                sx = width_mean / current[0]
                sy = height_mean / current[1]
                mean_pts = mean_pts * np.array([sx, sy], dtype=float)
            seg = np.diff(np.vstack([mean_pts, mean_pts[0]]), axis=0)
            mean_perimeter_mm = float(np.sum(np.linalg.norm(seg, axis=1)))

        lock_side_aligned = None
        if self.lock_side_point is not None:
            lock_ref_h = np.c_[np.asarray([self.lock_side_point], dtype=float), np.ones(1)]
            lock_ref = (ref_inv @ lock_ref_h.T).T[:, :2]
            lock_side_aligned_arr = qs.apply_alignment(lock_ref, center, R, translate_x, scale)
            if len(lock_side_aligned_arr) > 0:
                lock_side_aligned_arr[:, 1] -= ref_shift_y
            if len(lock_side_aligned_arr) > 0:
                lock_side_aligned = (
                    float(lock_side_aligned_arr[0, 0]),
                    float(lock_side_aligned_arr[0, 1]),
                )

        def _align_points_3d(pts_3d):
            if not pts_3d:
                return []
            arr = np.asarray(pts_3d, dtype=float)
            arr_h = np.c_[arr, np.ones(len(arr))]
            arr_ref = (ref_inv @ arr_h.T).T[:, :2]
            arr_aligned = qs.apply_alignment(arr_ref, center, R, translate_x, scale)
            if len(arr_aligned) > 0:
                arr_aligned[:, 1] -= ref_shift_y
            return [[float(p[0]), float(p[1])] for p in arr_aligned]

        mossgummi_aligned = _align_points_3d(self.mossgummi_points)
        kante_aligned = _align_points_3d(self.kante_points)

        return slices, picked_aligned, lock_side_aligned, stats, mean_pts, mean_perimeter_mm, slices_3d, mossgummi_aligned, kante_aligned

    def _draw_slice_actors(self, slices_3d):
        self._remove_slice_actors()
        if not slices_3d:
            return
        colors = ["#00bcd4", "#26c6da", "#4dd0e1", "#0097a7", "#80deea"]
        for i, item in enumerate(slices_3d):
            pts = item["points"]
            if pts is None or len(pts) < 2:
                continue
            line = pv.lines_from_points(pts, close=True)
            actor = self.pl.add_mesh(
                line,
                line_width=2,
                color=colors[i % len(colors)],
                render_lines_as_tubes=True,
            )
            self.slice_actors.append(actor)

    def _compute_scale_for_export(self):
        if self.scale_applied:
            return 1.0
        if self.measurements:
            mean = float(np.mean(self.measurements))
            return float(self.known_length_mm / mean) if mean > 0 else 1.0
        return 1.0

    def _slice_cache_matches(self, scale: float, step: float, sides: int) -> bool:
        if self.slice_cache is None:
            return False
        return (
            abs(float(self.slice_cache.get("scale", -1.0)) - float(scale)) < 1e-9
            and abs(float(self.slice_cache.get("step", -1.0)) - float(step)) < 1e-9
            and int(self.slice_cache.get("sides", -1)) == int(sides)
            and str(self.slice_cache.get("side_mode", "")) == str(self.cs_side_mode)
        )

    def _update_slice_preview(self):
        if self.mesh is None or self.plane_points is None or self.plane_normal is None:
            return
        n_norm = float(np.linalg.norm(self.plane_normal))
        if not np.isfinite(n_norm) or n_norm < 1e-9:
            self._update_hud("Ebenennormale ist ungültig.")
            return

        try:
            tmesh = self._to_trimesh(self.mesh)
        except Exception as e:
            self._update_hud(f"TriMesh Fehler: {e}")
            return

        scale = self._compute_scale_for_export()
        step = float(self.cs_step_mm)
        sides = int(self.cs_sides)
        plane_point = np.mean(self.plane_points, axis=0)
        plane_normal = self.plane_normal / n_norm

        try:
            slices, picked_aligned, lock_side_aligned, stats, mean_pts, \
                mean_perimeter, slices_3d, mossgummi_aligned, kante_aligned = \
                self._compute_slices(tmesh, plane_point, plane_normal, scale, step, sides)
        except Exception as e:
            self._update_hud(f"Vorschau Fehler: {e}")
            return

        self.slice_cache = {
            "scale": scale, "slices": slices,
            "step": step, "sides": sides, "side_mode": self.cs_side_mode,
            "picked_aligned": picked_aligned,
            "lock_side_aligned": lock_side_aligned,
            "stats": stats, "mean_pts": mean_pts,
            "mean_perimeter": mean_perimeter,
            "slices_3d": slices_3d,
            "mossgummi_aligned": mossgummi_aligned,
            "kante_aligned": kante_aligned,
        }
        self._draw_slice_actors(slices_3d)
        self._draw_sym_axis()
        self._update_hud("Vorschau der Querschnitte erstellt. Export möglich.")

    def _to_trimesh(self, mesh):
        # Return cached result when the same mesh object is passed again.
        if self._tmesh_cache is not None and self._tmesh_cache[0] == id(mesh):
            return self._tmesh_cache[1]

        poly = mesh
        try:
            poly = poly.triangulate()
        except Exception:
            pass

        faces = poly.faces
        if faces.size % 4 != 0:
            # fallback: triangulate fan
            tris = []
            i = 0
            while i < len(faces):
                n = int(faces[i])
                i += 1
                if n < 3:
                    i += n
                    continue
                idxs = faces[i:i + n]
                i += n
                if n == 3:
                    tris.append(idxs)
                else:
                    for k in range(1, n - 1):
                        tris.append([idxs[0], idxs[k], idxs[k + 1]])
            faces_arr = np.asarray(tris, dtype=int)
        else:
            faces_arr = faces.reshape(-1, 4)[:, 1:4]

        result = trimesh.Trimesh(vertices=poly.points, faces=faces_arr, process=False)
        self._tmesh_cache = (id(mesh), result)
        return result

    # ---------- Editor-Flow ----------

    def _compute_export_data(self) -> "dict | None":
        """Validate state and compute cross-section data. Returns None on failure."""
        if self.input_mode:
            return None
        if self.mesh is None:
            self._update_hud("Kein Mesh geladen.")
            return None
        if not is_valid_montageart(self.montageart):
            self._update_hud("Export blockiert: Bitte Montageart 1 oder 2 wählen.")
            return None
        if self.plane_points is None or self.plane_normal is None:
            self._update_hud("Keine Ebene gesetzt (3 Punkte im Ebenenmodus).")
            return None
        if not np.all(np.isfinite(self.mesh.points)):
            self._update_hud("Mesh enthält ungültige Werte (NaN/Inf).")
            return None
        if not np.all(np.isfinite(self.plane_points)) or not np.all(np.isfinite(self.plane_normal)):
            self._update_hud("Ebene enthält ungültige Werte (NaN/Inf).")
            return None
        n_norm = float(np.linalg.norm(self.plane_normal))
        if not np.isfinite(n_norm) or n_norm < 1e-9:
            self._update_hud("Ebenennormale ist ungültig.")
            return None

        scale = self._compute_scale_for_export()
        step = float(self.cs_step_mm)
        sides = int(self.cs_sides)
        plane_point = np.mean(self.plane_points, axis=0)
        plane_normal = self.plane_normal / n_norm

        if self._slice_cache_matches(scale, step, sides):
            slices = self.slice_cache["slices"]
            picked_aligned = self.slice_cache["picked_aligned"]
            lock_side_aligned = self.slice_cache.get("lock_side_aligned")
            stats = self.slice_cache["stats"]
            mean_pts = self.slice_cache["mean_pts"]
            mean_perimeter = self.slice_cache["mean_perimeter"]
            slices_3d = self.slice_cache["slices_3d"]
            mossgummi_aligned = self.slice_cache.get("mossgummi_aligned", [])
            kante_aligned = self.slice_cache.get("kante_aligned", [])
        else:
            try:
                tmesh = self._to_trimesh(self.mesh)
            except Exception as e:
                self._update_hud(f"TriMesh Fehler: {e}")
                return None
            try:
                (slices, picked_aligned, lock_side_aligned, stats,
                 mean_pts, mean_perimeter, slices_3d,
                 mossgummi_aligned, kante_aligned) = self._compute_slices(
                    tmesh, plane_point, plane_normal, scale, step, sides
                )
            except Exception as e:
                self._update_hud(f"Querschnitt Fehler: {e}")
                return None
            self.slice_cache = {
                "scale": scale,
                "step": step,
                "sides": sides,
                "side_mode": self.cs_side_mode,
                "slices": slices,
                "picked_aligned": picked_aligned,
                "lock_side_aligned": lock_side_aligned,
                "stats": stats,
                "mean_pts": mean_pts,
                "mean_perimeter": mean_perimeter,
                "slices_3d": slices_3d,
                "mossgummi_aligned": mossgummi_aligned,
                "kante_aligned": kante_aligned,
            }

        out_dir, export_name = _get_polygonfirst_export_context(self.path)
        out_dir.mkdir(parents=True, exist_ok=True)

        return {
            "slices": slices,
            "slices_3d": slices_3d,
            "mean_pts": mean_pts,
            "picked_aligned": picked_aligned,
            "lock_side_aligned": lock_side_aligned,
            "mossgummi_aligned": mossgummi_aligned,
            "kante_aligned": kante_aligned,
            "stats": stats,
            "mean_perimeter": mean_perimeter,
            "out_dir": out_dir,
            "export_name": export_name,
            "montageart": str(self.montageart),
            "symmetry_enabled": bool(POLYGONFIRST_ENFORCE_SYMMETRY),
            "querschnitt_step_mm": float(self.cs_step_mm),
            "querschnitt_sides": int(self.cs_sides),
            "querschnitt_side_mode": str(self.cs_side_mode),
            "source_path": str(self.path) if self.path else None,
        }

    def _do_final_export(
        self,
        data: dict,
        edited_mean_pts: np.ndarray,
        lock_side_aligned: "np.ndarray | None",
        axis_choice: str = "vertical",
        side_flag: str = "u",
        mossgummi_aligned: "np.ndarray | None" = None,
        kante_aligned: "np.ndarray | None" = None,
        slices_aligned: "list[dict] | None" = None,
        picked_aligned: "np.ndarray | None" = None,
    ):
        """Save DXF / PNG / JSON with the (edited) polygon."""
        import traceback as _tb

        slices = slices_aligned if slices_aligned is not None else data["slices"]
        out_dir = data["out_dir"]
        export_name = data["export_name"]

        # Sicherstellen dass Out-Dir existiert
        try:
            out_dir.mkdir(parents=True, exist_ok=True)
        except Exception as e:
            print(f"[GUIAKTEUELLE] out_dir konnte nicht erstellt werden: {e}", file=sys.stderr)

        base = out_dir / f"{export_name}_querschnitt"
        dxf_stack_path = base.with_name(f"{base.name}_stack").with_suffix(".dxf")
        dxf_mean_path = base.with_suffix(".dxf")
        png_path = base.with_suffix(".png")
        mossgummi_export = (
            [[float(p[0]), float(p[1])] for p in np.asarray(mossgummi_aligned, dtype=float)]
            if mossgummi_aligned is not None and len(mossgummi_aligned) > 0
            else (data["mossgummi_aligned"] or [])
        )
        kante_export = (
            [[float(p[0]), float(p[1])] for p in np.asarray(kante_aligned, dtype=float)]
            if kante_aligned is not None and len(kante_aligned) > 0
            else (data["kante_aligned"] or [])
        )
        picked_export = (
            np.asarray(picked_aligned, dtype=float)
            if picked_aligned is not None and len(picked_aligned) > 0
            else data["picked_aligned"]
        )

        # LAST_EXPORT_FILE zuerst schreiben (Pfad registrieren), dann Exports
        export_meta = {
            "source_mesh_path": data["source_path"],
            "dxf_mean_path": str(dxf_mean_path),
            "dxf_stack_path": str(dxf_stack_path),
            "png_path": str(png_path),
            "montageart": data["montageart"],
            "symmetry_enabled": bool(data.get("symmetry_enabled", POLYGONFIRST_ENFORCE_SYMMETRY)),
            "querschnitt_step_mm": float(self.cs_step_mm),
            "querschnitt_sides": int(self.cs_sides),
            "querschnitt_side_mode": str(self.cs_side_mode),
            "lock_side_point_aligned": (
                [float(lock_side_aligned[0]), float(lock_side_aligned[1])]
                if lock_side_aligned is not None else None
            ),
            "axis_choice": axis_choice,
            "side_flag": side_flag,
            "mossgummi_points_aligned": mossgummi_export,
            "kante_points_aligned": kante_export,
        }
        try:
            LAST_EXPORT_FILE.write_text(
                json.dumps(export_meta, ensure_ascii=True, indent=2),
                encoding="utf-8",
            )
        except Exception:
            print(f"[GUIAKTEUELLE] Fehler beim Schreiben von LAST_EXPORT_FILE:\n{_tb.format_exc()}",
                  file=sys.stderr)

        try:
            qs.export_dxf_polylines(slices, dxf_stack_path)
        except Exception:
            print(f"[GUIAKTEUELLE] Stack-DXF fehlgeschlagen:\n{_tb.format_exc()}", file=sys.stderr)

        try:
            if len(edited_mean_pts) > 0:
                qs.export_dxf_polyline(edited_mean_pts, dxf_mean_path, layer="mean_smoothed")
        except Exception:
            print(f"[GUIAKTEUELLE] Mean-DXF fehlgeschlagen:\n{_tb.format_exc()}", file=sys.stderr)

        try:
            qs.export_png(
                slices,
                png_path,
                stats=data["stats"],
                picked_points=picked_export,
                mean_perimeter_mm=data["mean_perimeter"],
                lock_side_point=(
                    [float(lock_side_aligned[0]), float(lock_side_aligned[1])]
                    if lock_side_aligned is not None else None
                ),
                mossgummi_points=mossgummi_export or None,
                kante_points=kante_export or None,
            )
        except Exception:
            print(f"[GUIAKTEUELLE] PNG-Export fehlgeschlagen:\n{_tb.format_exc()}", file=sys.stderr)

    # ---------- Run ----------
    def show(self):
        self._update_hud("Ready.")
        try:
            self.pl.show(auto_close=False)
        except Exception:
            pass  # pyvista-Cleanup nach TerminateApp – harmlos ignorieren

        pending = getattr(self, "_pending_editor_data", None)
        if pending is not None:
            self._pending_editor_data = None

            def _on_confirm(
                edited_nodes,
                lock_side,
                rot_deg,
                axis_choice="vertical",
                side_flag="u",
                mossgummi_aligned=None,
                kante_aligned=None,
                slices_aligned=None,
                picked_aligned=None,
            ):
                self._do_final_export(
                    pending,
                    edited_nodes,
                    lock_side,
                    axis_choice,
                    side_flag,
                    mossgummi_aligned=mossgummi_aligned,
                    kante_aligned=kante_aligned,
                    slices_aligned=slices_aligned,
                    picked_aligned=picked_aligned,
                )

            try:
                editor = QuerschnittNodeEditorSplit(
                    mesh=self.mesh,
                    mesh_path=self.path,
                    texture=self.texture,
                    export_data=pending,
                    callback_on_confirm=_on_confirm,
                    preview_first=True,
                )
                if not editor.show():
                    try:
                        LAST_EXPORT_FILE.write_text(
                            json.dumps({"cancelled": True}, ensure_ascii=True, indent=2),
                            encoding="utf-8",
                        )
                    except Exception:
                        pass
            except Exception as e:
                print(f"Editor-Fehler: {e}")
                try:
                    LAST_EXPORT_FILE.write_text(
                        json.dumps({"cancelled": True, "error": str(e)}, ensure_ascii=True, indent=2),
                        encoding="utf-8",
                    )
                except Exception:
                    pass


def _choose_obj_path():
    if sys.platform == "darwin":
        try:
            script = 'POSIX path of (choose file with prompt "OBJ auswählen")'
            res = subprocess.run(
                ["osascript", "-e", script],
                check=False,
                capture_output=True,
                text=True,
            )
            if res.returncode == 0:
                path = res.stdout.strip()
                return path if path else None
        except Exception:
            pass
    # Plattformübergreifender Dialog (insb. Windows/Linux)
    try:
        import tkinter as tk
        from tkinter import filedialog

        root = tk.Tk()
        root.withdraw()
        root.update_idletasks()
        path = filedialog.askopenfilename(
            title="OBJ auswählen",
            filetypes=[
                ("OBJ Dateien", "*.obj"),
                ("Alle Dateien", "*.*"),
            ],
        )
        try:
            root.destroy()
        except Exception:
            pass
        if path:
            return path
    except Exception:
        pass
    try:
        path = input("OBJ Pfad eingeben: ").strip()
        return path if path else None
    except Exception:
        return None


def main():
    path = None
    if len(sys.argv) >= 2:
        if sys.argv[1] == "--choose":
            path = _choose_obj_path()
            if not path:
                print("Kein File ausgewählt. Beende.")
                return
            script_path = os.path.abspath(__file__)
            os.execv(sys.executable, [sys.executable, script_path, path])
        path = sys.argv[1]
    else:
        path = _choose_obj_path()
        if not path:
            print("Kein File ausgewählt. Beende.")
            return

    tool = PVPickTool(path=path)

    # macOS: Fenster nach kurzem Delay in den Vordergrund bringen
    if sys.platform == "darwin":
        import threading
        def _activate():
            import time; time.sleep(1.5)
            try:
                subprocess.run(
                    ["osascript", "-e",
                     'tell application "System Events" to set frontmost of first process whose name is "Python" to true'],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=3
                )
            except Exception:
                pass
        threading.Thread(target=_activate, daemon=True).start()

    tool.show()


if __name__ == "__main__":
    main()
