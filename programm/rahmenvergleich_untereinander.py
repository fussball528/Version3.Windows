#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Rahmenvergleich untereinander.

Eigenes Tool für den bestehenden Vergleichsdatenbestand:
- Index/Ordner wählen
- alle gespeicherten Vergleichsrahmen laden
- Rahmen paarweise vergleichen
- ähnliche Paare anzeigen
- Schlösser gegenseitig auf den jeweils anderen Rahmen legen und als DXF/PNG ausgeben
"""

from __future__ import annotations

import csv
import json
import math
import os
import re
import sys
from dataclasses import dataclass
from pathlib import Path
import tempfile
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

try:
    import ezdxf

    EZDXF_AVAILABLE = True
except Exception:
    EZDXF_AVAILABLE = False

try:
    os.environ.setdefault("MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "polygonfirst_matplotlib"))
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    MATPLOTLIB_AVAILABLE = True
except Exception:
    MATPLOTLIB_AVAILABLE = False

try:
    from PIL import Image, ImageTk

    PIL_AVAILABLE = True
except Exception:
    PIL_AVAILABLE = False

try:
    from shapely.geometry import Polygon as ShapelyPolygon  # type: ignore

    SHAPELY_AVAILABLE = True
except Exception:
    SHAPELY_AVAILABLE = False


SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent
DEFAULT_GUI_ROOT = PROJECT_ROOT / "GUI" / "GUI_Fusion_PolygonFirst"
DEFAULT_TXT_EXPORT = PROJECT_ROOT / "GUI" / "TXT_Rahmen_FEM_Export" / "paar_export_index.json"

FRAME_COMPARE_SAMPLE_STEP_MM = 5.0
FRAME_COMPARE_MAX_GAP_GOOD_MM = 8.0
DIM_GOOD_MM = 7.0
DIM_MID_MM = 15.0


@dataclass
class ProjectFrame:
    name: str
    project_path: Path
    frame_path: Path
    open_path: Path | None
    closed_path: Path | None
    metrics: dict[str, float]
    frame_pts: list[tuple[float, float]]


@dataclass
class PairResult:
    a: ProjectFrame
    b: ProjectFrame
    rating: str
    score: float
    delta_breite_mm: float
    delta_hoehe_mm: float
    max_abstand_mm: float
    mittel_abstand_mm: float
    p95_abstand_mm: float
    spaltflaeche_mm2: float
    samples: int


def sanitize_name(raw: str | None) -> str:
    s = str(raw or "").strip()
    s = re.sub(r"[^A-Za-z0-9_.-]+", "_", s)
    s = s.strip("._-")
    return s or "rahmen"


def ensure_closed_loop(pts: list[tuple[float, float]]) -> list[tuple[float, float]]:
    out = [(float(x), float(y)) for x, y in pts]
    if len(out) >= 2 and math.hypot(out[0][0] - out[-1][0], out[0][1] - out[-1][1]) > 1e-7:
        out.append(out[0])
    return out


def polygon_area(pts: list[tuple[float, float]]) -> float:
    loop = ensure_closed_loop(pts)
    if len(loop) < 4:
        return 0.0
    area = 0.0
    for (x1, y1), (x2, y2) in zip(loop, loop[1:]):
        area += float(x1) * float(y2) - float(x2) * float(y1)
    return 0.5 * area


def polyline_length(pts: list[tuple[float, float]], closed: bool = False) -> float:
    loop = ensure_closed_loop(pts) if closed else pts
    return float(
        sum(math.hypot(float(b[0]) - float(a[0]), float(b[1]) - float(a[1])) for a, b in zip(loop, loop[1:]))
    )


def frame_metrics_from_points(pts: list[tuple[float, float]]) -> dict[str, float]:
    xs = [float(x) for x, _y in pts]
    ys = [float(y) for _x, y in pts]
    width = max(xs) - min(xs)
    height = max(ys) - min(ys)
    return {
        "breite_mm": float(width),
        "hoehe_mm": float(height),
        "seitenverhaeltnis": float(width / height) if abs(height) > 1e-9 else float("inf"),
        "umfang_mm": polyline_length(pts, closed=True),
    }


def read_polyline_candidates(path: Path) -> list[tuple[list[tuple[float, float]], bool]]:
    if not EZDXF_AVAILABLE:
        raise RuntimeError("ezdxf fehlt. Bitte ezdxf installieren.")
    doc = ezdxf.readfile(str(path))
    msp = doc.modelspace()
    candidates: list[tuple[list[tuple[float, float]], bool]] = []

    for e in msp:
        dxftype = e.dxftype()
        try:
            if dxftype == "LWPOLYLINE":
                pts = [(float(x), float(y)) for x, y, *_ in e.get_points()]
                if len(pts) >= 2:
                    candidates.append((pts, bool(e.closed)))
            elif dxftype == "POLYLINE":
                pts = [(float(v.dxf.location.x), float(v.dxf.location.y)) for v in e.vertices]
                if len(pts) >= 2:
                    candidates.append((pts, bool(e.is_closed)))
            elif dxftype == "LINE":
                a = e.dxf.start
                b = e.dxf.end
                candidates.append(([(float(a.x), float(a.y)), (float(b.x), float(b.y))], False))
            elif dxftype == "SPLINE":
                pts = [(float(p[0]), float(p[1])) for p in e.approximate(160)]
                if len(pts) >= 2:
                    closed = math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) < 1e-3
                    candidates.append((pts, closed))
        except Exception:
            continue
    return candidates


def read_main_contour(path: Path, prefer_closed: bool) -> list[tuple[float, float]] | None:
    candidates = read_polyline_candidates(path)
    if not candidates:
        return None

    scored = []
    for pts, closed in candidates:
        if len(pts) < 2:
            continue
        loop_closed = closed or (len(pts) >= 3 and math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) < 1e-5)
        area = abs(polygon_area(pts)) if len(pts) >= 3 else 0.0
        length = polyline_length(pts, closed=loop_closed)
        closed_bonus = 10_000_000.0 if prefer_closed and loop_closed else 0.0
        scored.append((closed_bonus + area * 1000.0 + length, pts, loop_closed))
    if not scored:
        return None
    scored.sort(key=lambda x: x[0], reverse=True)
    pts = scored[0][1]
    return ensure_closed_loop(pts) if prefer_closed else [(float(x), float(y)) for x, y in pts]


def axis_value(pts: list[tuple[float, float]]) -> float:
    xs = [float(x) for x, _y in pts]
    return 0.5 * (min(xs) + max(xs))


def side_value(pts: list[tuple[float, float]]) -> float:
    ys = [float(y) for _x, y in pts]
    return min(ys)


def translate_pts(pts: list[tuple[float, float]] | None, dx: float, dy: float) -> list[tuple[float, float]] | None:
    if not pts:
        return None
    return [(float(x) + dx, float(y) + dy) for x, y in pts]


def alignment_delta(ref_pts: list[tuple[float, float]], cmp_pts: list[tuple[float, float]]) -> tuple[float, float]:
    return axis_value(ref_pts) - axis_value(cmp_pts), side_value(ref_pts) - side_value(cmp_pts)


def polyline_profile(loop: list[tuple[float, float]]) -> tuple[list[float], float]:
    cum = [0.0]
    total = 0.0
    for a, b in zip(loop, loop[1:]):
        total += math.hypot(float(b[0]) - float(a[0]), float(b[1]) - float(a[1]))
        cum.append(total)
    return cum, total


def sample_at_s(loop: list[tuple[float, float]], cum: list[float], s: float) -> tuple[float, float] | None:
    if not loop or len(loop) < 2 or not cum:
        return None
    total = cum[-1]
    if total <= 1e-9:
        return None
    s = float(s) % total
    for i in range(len(loop) - 1):
        if cum[i] <= s <= cum[i + 1]:
            seg = cum[i + 1] - cum[i]
            if seg <= 1e-12:
                return loop[i]
            t = (s - cum[i]) / seg
            ax, ay = loop[i]
            bx, by = loop[i + 1]
            return (float(ax) + (float(bx) - float(ax)) * t, float(ay) + (float(by) - float(ay)) * t)
    return loop[-2]


def nearest_point_distance(p: tuple[float, float], loop: list[tuple[float, float]]) -> float:
    px, py = float(p[0]), float(p[1])
    best = float("inf")
    for a, b in zip(loop, loop[1:]):
        ax, ay = float(a[0]), float(a[1])
        bx, by = float(b[0]), float(b[1])
        vx, vy = bx - ax, by - ay
        ll2 = vx * vx + vy * vy
        if ll2 <= 1e-12:
            d = math.hypot(px - ax, py - ay)
        else:
            t = max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / ll2))
            qx, qy = ax + t * vx, ay + t * vy
            d = math.hypot(px - qx, py - qy)
        if d < best:
            best = d
    return best


def frame_gap_metrics(
    ref_pts: list[tuple[float, float]],
    cmp_aligned: list[tuple[float, float]],
    step_mm: float = FRAME_COMPARE_SAMPLE_STEP_MM,
) -> dict[str, float] | None:
    ref_loop = ensure_closed_loop(ref_pts)
    cmp_loop = ensure_closed_loop(cmp_aligned)
    if len(ref_loop) < 4 or len(cmp_loop) < 4:
        return None
    cum, total = polyline_profile(ref_loop)
    if total <= 1e-9:
        return None
    count = max(8, int(math.ceil(total / max(0.5, float(step_mm)))))
    distances = []
    for i in range(count):
        p = sample_at_s(ref_loop, cum, i * total / count)
        if p is not None:
            distances.append(nearest_point_distance(p, cmp_loop))
    if not distances:
        return None

    symdiff_area = abs(abs(polygon_area(ref_loop)) - abs(polygon_area(cmp_loop)))
    if SHAPELY_AVAILABLE:
        try:
            a = ShapelyPolygon(ref_loop)
            b = ShapelyPolygon(cmp_loop)
            if a.is_valid and b.is_valid:
                symdiff_area = float(a.symmetric_difference(b).area)
        except Exception:
            pass

    distances.sort()
    n = len(distances)
    p95_idx = min(n - 1, max(0, int(math.ceil(0.95 * n)) - 1))
    return {
        "max_abstand_mm": float(max(distances)),
        "mittel_abstand_mm": float(sum(distances) / n),
        "p95_abstand_mm": float(distances[p95_idx]),
        "spaltflaeche_mm2": float(symdiff_area),
        "samples": int(n),
    }


def resolve_file(entry: dict, *keys: str) -> Path | None:
    files = entry.get("dateien") if isinstance(entry.get("dateien"), dict) else {}
    root = Path(str(entry.get("path") or "")).expanduser()
    for key in keys:
        raw = files.get(key) if isinstance(files, dict) else None
        if not raw:
            continue
        p = Path(str(raw)).expanduser()
        if not p.is_absolute():
            p = root / p
        if p.exists():
            return p
    return None


def read_index(path: Path) -> tuple[Path, list[dict]]:
    data = json.loads(path.read_text(encoding="utf-8"))
    projects = data.get("projects") if isinstance(data, dict) else None
    if not isinstance(projects, list):
        raise ValueError(f"Kein project-index: {path}")
    return path, [p for p in projects if isinstance(p, dict)]


def find_indexes(base: Path) -> list[Path]:
    if base.is_file() and base.suffix.lower() == ".json":
        return [base]
    candidates = []
    for name in ("projekte_index.json", "paar_export_index.json"):
        p = base / name
        if p.exists():
            candidates.append(p)
    if not candidates:
        candidates = sorted(base.rglob("projekte_index.json")) + sorted(base.rglob("paar_export_index.json"))
    return candidates


def load_projects_from_path(path: Path) -> tuple[list[ProjectFrame], list[Path], list[str]]:
    indexes = find_indexes(path.expanduser())
    logs: list[str] = []
    entries: list[dict] = []
    for idx in indexes:
        try:
            _idx_path, projects = read_index(idx)
            logs.append(f"Index geladen: {idx} ({len(projects)} Einträge)")
            entries.extend(projects)
        except Exception as e:
            logs.append(f"Index übersprungen: {idx} ({e})")

    by_frame: dict[str, ProjectFrame] = {}
    for entry in entries:
        frame_path = resolve_file(entry, "frame_aligned", "rahmen")
        if frame_path is None:
            continue
        try:
            key = str(frame_path.resolve())
            if key in by_frame:
                continue
            frame_pts = read_main_contour(frame_path, prefer_closed=True)
            if not frame_pts:
                continue
            metrics = entry.get("rahmen") if isinstance(entry.get("rahmen"), dict) else {}
            if not metrics or "breite_mm" not in metrics or "hoehe_mm" not in metrics:
                metrics = frame_metrics_from_points(frame_pts)
            open_path = resolve_file(entry, "offenes_schloss")
            closed_path = resolve_file(entry, "geschlossen_dxf")
            by_frame[key] = ProjectFrame(
                name=str(entry.get("name") or frame_path.stem),
                project_path=Path(str(entry.get("path") or frame_path.parent)).expanduser(),
                frame_path=frame_path,
                open_path=open_path,
                closed_path=closed_path,
                metrics={k: float(v) for k, v in metrics.items() if isinstance(v, (int, float))},
                frame_pts=frame_pts,
            )
        except Exception as e:
            logs.append(f"Rahmen übersprungen: {frame_path} ({e})")
    return sorted(by_frame.values(), key=lambda p: p.name.lower()), indexes, logs


def compare_pair(a: ProjectFrame, b: ProjectFrame) -> PairResult | None:
    try:
        dx, dy = alignment_delta(a.frame_pts, b.frame_pts)
        b_aligned = translate_pts(b.frame_pts, dx, dy)
        if not b_aligned:
            return None
        gap = frame_gap_metrics(a.frame_pts, b_aligned)
        if not gap:
            return None
        aw = float(a.metrics.get("breite_mm", frame_metrics_from_points(a.frame_pts)["breite_mm"]))
        ah = float(a.metrics.get("hoehe_mm", frame_metrics_from_points(a.frame_pts)["hoehe_mm"]))
        bw = float(b.metrics.get("breite_mm", frame_metrics_from_points(b.frame_pts)["breite_mm"]))
        bh = float(b.metrics.get("hoehe_mm", frame_metrics_from_points(b.frame_pts)["hoehe_mm"]))
        dw = bw - aw
        dh = bh - ah
        max_gap = float(gap["max_abstand_mm"])
        area = float(gap["spaltflaeche_mm2"])
        if abs(dw) <= DIM_GOOD_MM and abs(dh) <= DIM_GOOD_MM and max_gap <= FRAME_COMPARE_MAX_GAP_GOOD_MM:
            rating = "gut"
        elif abs(dw) <= DIM_MID_MM and abs(dh) <= DIM_MID_MM and max_gap <= FRAME_COMPARE_MAX_GAP_GOOD_MM:
            rating = "mittel"
        else:
            rating = "schlecht"
        score = abs(dw) + abs(dh) + area / 1000.0 + max_gap
        return PairResult(
            a=a,
            b=b,
            rating=rating,
            score=float(score),
            delta_breite_mm=float(dw),
            delta_hoehe_mm=float(dh),
            max_abstand_mm=max_gap,
            mittel_abstand_mm=float(gap["mittel_abstand_mm"]),
            p95_abstand_mm=float(gap["p95_abstand_mm"]),
            spaltflaeche_mm2=area,
            samples=int(gap["samples"]),
        )
    except Exception:
        return None


def compare_all(projects: list[ProjectFrame]) -> list[PairResult]:
    rows: list[PairResult] = []
    for i, a in enumerate(projects):
        for b in projects[i + 1 :]:
            res = compare_pair(a, b)
            if res is not None:
                rows.append(res)
    order = {"gut": 0, "mittel": 1, "schlecht": 2}
    rows.sort(
        key=lambda r: (
            order.get(r.rating, 9),
            r.spaltflaeche_mm2,
            r.max_abstand_mm,
            r.mittel_abstand_mm,
            abs(r.delta_breite_mm) + abs(r.delta_hoehe_mm),
        )
    )
    return rows


def write_polyline_dxf(path: Path, pts: list[tuple[float, float]], closed: bool) -> None:
    if not EZDXF_AVAILABLE:
        raise RuntimeError("ezdxf fehlt.")
    path.parent.mkdir(parents=True, exist_ok=True)
    doc = ezdxf.new("R2010")
    msp = doc.modelspace()
    out_pts = [(float(x), float(y)) for x, y in pts]
    if closed and len(out_pts) >= 2 and math.hypot(out_pts[0][0] - out_pts[-1][0], out_pts[0][1] - out_pts[-1][1]) <= 1e-7:
        out_pts = out_pts[:-1]
    msp.add_lwpolyline(out_pts, close=closed)
    doc.saveas(str(path))


def plot_direction(
    out_png: Path,
    ref: ProjectFrame,
    donor: ProjectFrame,
    title: str,
) -> tuple[Path | None, dict[str, Path]]:
    if not MATPLOTLIB_AVAILABLE:
        return None, {}
    out_png.parent.mkdir(parents=True, exist_ok=True)
    dx, dy = alignment_delta(ref.frame_pts, donor.frame_pts)
    donor_frame = translate_pts(donor.frame_pts, dx, dy) or []
    donor_open = translate_pts(read_main_contour(donor.open_path, prefer_closed=False), dx, dy) if donor.open_path else None
    donor_closed = translate_pts(read_main_contour(donor.closed_path, prefer_closed=True), dx, dy) if donor.closed_path else None

    fig, ax = plt.subplots(figsize=(6.4, 5.2), dpi=160)
    ref_loop = ensure_closed_loop(ref.frame_pts)
    ax.plot([p[0] for p in ref_loop], [p[1] for p in ref_loop], color="black", linewidth=1.0, label=f"Rahmen {ref.name}")
    if donor_frame:
        loop = ensure_closed_loop(donor_frame)
        ax.plot([p[0] for p in loop], [p[1] for p in loop], color="#888888", linewidth=0.55, linestyle=":", label=f"Rahmen {donor.name}")
    if donor_open:
        ax.plot([p[0] for p in donor_open], [p[1] for p in donor_open], color="#1f77b4", linewidth=0.9, linestyle="--", label="Schloss offen")
    if donor_closed:
        loop = ensure_closed_loop(donor_closed)
        ax.plot([p[0] for p in loop], [p[1] for p in loop], color="#d62728", linewidth=0.9, label="Schloss geschlossen")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linestyle=":", linewidth=0.35)
    ax.legend(fontsize=7)
    ax.set_title(title, fontsize=9)
    fig.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)

    dxf_paths: dict[str, Path] = {}
    out_base = out_png.parent / out_png.stem
    if donor_open:
        p = out_base.with_name(out_png.stem + "_offen_angelegt.dxf")
        write_polyline_dxf(p, donor_open, closed=False)
        dxf_paths["open"] = p
    if donor_closed:
        p = out_base.with_name(out_png.stem + "_geschlossen_angelegt.dxf")
        write_polyline_dxf(p, ensure_closed_loop(donor_closed), closed=True)
        dxf_paths["closed"] = p
    return out_png, dxf_paths


def create_pair_outputs(result: PairResult, output_root: Path) -> dict[str, Path]:
    a = result.a
    b = result.b
    pair_dir = output_root / f"{sanitize_name(a.name)}__{sanitize_name(b.name)}"
    pair_dir.mkdir(parents=True, exist_ok=True)
    a_png, _a_dxfs = plot_direction(pair_dir / f"{sanitize_name(a.name)}_mit_schloss_von_{sanitize_name(b.name)}.png", a, b, f"{a.name} mit Schloss von {b.name}")
    b_png, _b_dxfs = plot_direction(pair_dir / f"{sanitize_name(b.name)}_mit_schloss_von_{sanitize_name(a.name)}.png", b, a, f"{b.name} mit Schloss von {a.name}")
    meta = {
        "a": a.name,
        "b": b.name,
        "rating": result.rating,
        "delta_breite_mm": result.delta_breite_mm,
        "delta_hoehe_mm": result.delta_hoehe_mm,
        "max_abstand_mm": result.max_abstand_mm,
        "mittel_abstand_mm": result.mittel_abstand_mm,
        "p95_abstand_mm": result.p95_abstand_mm,
        "spaltflaeche_mm2": result.spaltflaeche_mm2,
        "a_frame": str(a.frame_path),
        "b_frame": str(b.frame_path),
        "a_open": str(a.open_path) if a.open_path else "",
        "a_closed": str(a.closed_path) if a.closed_path else "",
        "b_open": str(b.open_path) if b.open_path else "",
        "b_closed": str(b.closed_path) if b.closed_path else "",
    }
    (pair_dir / "paar_info.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    out: dict[str, Path] = {"dir": pair_dir}
    if a_png:
        out["a_png"] = a_png
    if b_png:
        out["b_png"] = b_png
    return out


def export_results(results: list[PairResult], output_root: Path) -> tuple[Path, Path]:
    output_root.mkdir(parents=True, exist_ok=True)
    json_path = output_root / "rahmen_untereinander_vergleich.json"
    csv_path = output_root / "rahmen_untereinander_vergleich.csv"
    payload = {
        "vergleich": {
            "sample_step_mm": FRAME_COMPARE_SAMPLE_STEP_MM,
            "max_abstand_gut_mm": FRAME_COMPARE_MAX_GAP_GOOD_MM,
            "dim_good_mm": DIM_GOOD_MM,
            "ranking": "Bewertung, dann Spaltfläche, Max-Abstand, Mittel-Abstand",
        },
        "results": [
            {
                "rahmen_a": r.a.name,
                "rahmen_b": r.b.name,
                "bewertung": r.rating,
                "score": r.score,
                "delta_breite_mm": r.delta_breite_mm,
                "delta_hoehe_mm": r.delta_hoehe_mm,
                "max_abstand_mm": r.max_abstand_mm,
                "mittel_abstand_mm": r.mittel_abstand_mm,
                "p95_abstand_mm": r.p95_abstand_mm,
                "spaltflaeche_mm2": r.spaltflaeche_mm2,
                "samples": r.samples,
                "frame_a": str(r.a.frame_path),
                "frame_b": str(r.b.frame_path),
            }
            for r in results
        ],
    }
    json_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        fields = [
            "rahmen_a",
            "rahmen_b",
            "bewertung",
            "score",
            "delta_breite_mm",
            "delta_hoehe_mm",
            "max_abstand_mm",
            "mittel_abstand_mm",
            "p95_abstand_mm",
            "spaltflaeche_mm2",
            "samples",
            "frame_a",
            "frame_b",
        ]
        writer = csv.DictWriter(f, fieldnames=fields, delimiter=";")
        writer.writeheader()
        for r in payload["results"]:
            writer.writerow(r)
    return json_path, csv_path


class ScrollImage(tk.Frame):
    def __init__(self, master):
        super().__init__(master)
        self.canvas = tk.Canvas(self, background="#202020")
        self.hbar = tk.Scrollbar(self, orient="horizontal", command=self.canvas.xview)
        self.vbar = tk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.canvas.configure(xscrollcommand=self.hbar.set, yscrollcommand=self.vbar.set)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        self.vbar.grid(row=0, column=1, sticky="ns")
        self.hbar.grid(row=1, column=0, sticky="ew")
        self.grid_rowconfigure(0, weight=1)
        self.grid_columnconfigure(0, weight=1)
        self.tk_img = None

    def set_image(self, path: Path | None) -> None:
        self.canvas.delete("all")
        self.tk_img = None
        if path is None or not path.exists() or not PIL_AVAILABLE:
            self.canvas.create_text(20, 20, anchor="nw", fill="white", text="Keine Vorschau")
            return
        img = Image.open(path)
        img.thumbnail((720, 520), Image.LANCZOS)
        self.tk_img = ImageTk.PhotoImage(img)
        self.canvas.create_image(0, 0, anchor="nw", image=self.tk_img)
        self.canvas.configure(scrollregion=(0, 0, img.width, img.height))


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Rahmenvergleich untereinander")
        self.geometry("1320x820")
        self.minsize(1080, 680)
        self.projects: list[ProjectFrame] = []
        self.results: list[PairResult] = []
        self.output_root = DEFAULT_GUI_ROOT / "rahmenvergleich_untereinander"
        self.only_good = tk.BooleanVar(value=True)
        self.path_var = tk.StringVar(value=str(DEFAULT_GUI_ROOT if DEFAULT_GUI_ROOT.exists() else PROJECT_ROOT))
        self.status_var = tk.StringVar(value="Datenbestand wählen und laden.")
        self._build_ui()

    def _build_ui(self) -> None:
        top = tk.Frame(self)
        top.pack(fill="x", padx=10, pady=8)
        tk.Label(top, text="Daten/Index:").pack(side="left")
        tk.Entry(top, textvariable=self.path_var, width=92).pack(side="left", fill="x", expand=True, padx=6)
        tk.Button(top, text="Auswählen", command=self.choose_path).pack(side="left", padx=3)
        tk.Button(top, text="Laden", command=self.load_data).pack(side="left", padx=3)
        tk.Button(top, text="Vergleichen", command=self.run_compare).pack(side="left", padx=3)

        body = tk.PanedWindow(self, orient="horizontal", sashrelief="raised")
        body.pack(fill="both", expand=True, padx=10, pady=(0, 8))

        left = tk.Frame(body)
        body.add(left, minsize=620)
        right = tk.Frame(body)
        body.add(right, minsize=480)

        filt = tk.Frame(left)
        filt.pack(fill="x", pady=(0, 5))
        tk.Checkbutton(filt, text="Nur gute Paare", variable=self.only_good, command=self.refresh_tree).pack(side="left")
        tk.Button(filt, text="Gegenseitige Schloss-DXF/PNG anlegen", command=self.create_selected_outputs).pack(side="left", padx=8)
        tk.Button(filt, text="Top 20 anlegen", command=self.create_top_outputs).pack(side="left", padx=3)
        tk.Button(filt, text="Export öffnen im Finder", command=self.open_output_folder).pack(side="right")

        cols = ("bewertung", "a", "b", "d_b", "d_h", "max", "area")
        self.tree = ttk.Treeview(left, columns=cols, show="headings", height=24)
        headings = {
            "bewertung": "Bewertung",
            "a": "Rahmen A",
            "b": "Rahmen B",
            "d_b": "ΔB",
            "d_h": "ΔH",
            "max": "Max",
            "area": "Spaltfläche",
        }
        widths = {"bewertung": 80, "a": 170, "b": 170, "d_b": 70, "d_h": 70, "max": 70, "area": 95}
        for c in cols:
            self.tree.heading(c, text=headings[c])
            self.tree.column(c, width=widths[c], anchor="center")
        yscroll = ttk.Scrollbar(left, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=yscroll.set)
        self.tree.pack(side="left", fill="both", expand=True)
        yscroll.pack(side="left", fill="y")
        self.tree.bind("<<TreeviewSelect>>", lambda _e: self.preview_selected())

        tk.Label(right, text="oben: Rahmen A mit Schloss von B | unten: Rahmen B mit Schloss von A", anchor="w").pack(fill="x")
        self.preview_top = ScrollImage(right)
        self.preview_top.pack(fill="both", expand=True, pady=(4, 4))
        self.preview_bottom = ScrollImage(right)
        self.preview_bottom.pack(fill="both", expand=True, pady=(4, 0))

        bottom = tk.Frame(self)
        bottom.pack(fill="x", padx=10, pady=(0, 8))
        tk.Label(bottom, textvariable=self.status_var, anchor="w").pack(side="left", fill="x", expand=True)

    def choose_path(self) -> None:
        initial = Path(self.path_var.get()).expanduser()
        filename = filedialog.askopenfilename(
            title="Index wählen",
            initialdir=str(initial if initial.is_dir() else initial.parent),
            filetypes=[("JSON Index", "*.json"), ("Alle Dateien", "*.*")],
        )
        if filename:
            self.path_var.set(filename)
            return
        dirname = filedialog.askdirectory(title="Datenordner wählen", initialdir=str(initial if initial.is_dir() else initial.parent))
        if dirname:
            self.path_var.set(dirname)

    def load_data(self) -> None:
        try:
            path = Path(self.path_var.get()).expanduser()
            self.projects, indexes, logs = load_projects_from_path(path)
            base = indexes[0].parent if indexes else (path if path.is_dir() else path.parent)
            self.output_root = base / "rahmenvergleich_untereinander"
            self.results = []
            self.tree.delete(*self.tree.get_children())
            self.status_var.set(f"{len(self.projects)} Rahmen geladen. Ausgabe: {self.output_root}")
            if logs:
                print("\n".join(logs))
            if len(self.projects) < 2:
                messagebox.showwarning("Zu wenige Rahmen", "Es wurden weniger als zwei gültige Rahmen gefunden.")
        except Exception as e:
            messagebox.showerror("Laden fehlgeschlagen", str(e))

    def run_compare(self) -> None:
        if len(self.projects) < 2:
            self.load_data()
        if len(self.projects) < 2:
            return
        self.status_var.set("Vergleich läuft...")
        self.update_idletasks()
        self.results = compare_all(self.projects)
        json_path, csv_path = export_results(self.results, self.output_root)
        self.refresh_tree()
        good = sum(1 for r in self.results if r.rating == "gut")
        self.status_var.set(f"{len(self.results)} Paare verglichen, {good} gute Paare. Export: {json_path.name}, {csv_path.name}")

    def visible_results(self) -> list[PairResult]:
        if self.only_good.get():
            good = [r for r in self.results if r.rating == "gut"]
            return good if good else self.results[:50]
        return self.results

    def refresh_tree(self) -> None:
        self.tree.delete(*self.tree.get_children())
        for idx, r in enumerate(self.visible_results()):
            self.tree.insert(
                "",
                "end",
                iid=str(idx),
                values=(
                    r.rating,
                    r.a.name,
                    r.b.name,
                    f"{r.delta_breite_mm:+.1f}",
                    f"{r.delta_hoehe_mm:+.1f}",
                    f"{r.max_abstand_mm:.1f}",
                    f"{r.spaltflaeche_mm2:.0f}",
                ),
            )

    def selected_result(self) -> PairResult | None:
        sel = self.tree.selection()
        if not sel:
            return None
        rows = self.visible_results()
        idx = int(sel[0])
        return rows[idx] if 0 <= idx < len(rows) else None

    def preview_selected(self) -> None:
        r = self.selected_result()
        if r is None:
            return
        out = create_pair_outputs(r, self.output_root / "preview")
        self.preview_top.set_image(out.get("a_png"))
        self.preview_bottom.set_image(out.get("b_png"))
        self.status_var.set(f"Vorschau angelegt: {out.get('dir')}")

    def create_selected_outputs(self) -> None:
        r = self.selected_result()
        if r is None:
            messagebox.showinfo("Keine Auswahl", "Bitte zuerst ein Paar auswählen.")
            return
        out = create_pair_outputs(r, self.output_root / "paare")
        self.preview_top.set_image(out.get("a_png"))
        self.preview_bottom.set_image(out.get("b_png"))
        self.status_var.set(f"Gegenseitige Dateien angelegt: {out.get('dir')}")

    def create_top_outputs(self) -> None:
        rows = self.visible_results()[:20]
        if not rows:
            return
        for r in rows:
            create_pair_outputs(r, self.output_root / "paare")
        self.status_var.set(f"Top {len(rows)} Paare angelegt: {self.output_root / 'paare'}")

    def open_output_folder(self) -> None:
        try:
            import subprocess

            self.output_root.mkdir(parents=True, exist_ok=True)
            subprocess.run(["open", str(self.output_root)], check=False)
        except Exception:
            messagebox.showinfo("Ausgabeordner", str(self.output_root))


def main() -> int:
    if not EZDXF_AVAILABLE:
        print("Fehler: ezdxf fehlt.")
        return 2
    app = App()
    app.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
