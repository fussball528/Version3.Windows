#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
GUI-Pipeline (Polygon-First) für offene Schlösser:
- Rahmen-DXF wählen
- rahmenpolygon.py erstellt zuerst das offene Polygon-Schloss (Achse/Seite per GUI)
- Anschließend wird FEM/CalculiX zum Biegen aufgerufen und die PNG-Vorschau angezeigt.
"""

import sys
import csv
import subprocess
import importlib.util
import shutil
import tempfile
import os
import re
import inspect
import json
import atexit
import threading
import shlex
from dataclasses import dataclass
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox
import math
import numpy as np

try:
    from PIL import Image, ImageTk
    PIL_AVAILABLE = True
except ImportError:
    PIL_AVAILABLE = False

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    MATPLOTLIB_AVAILABLE = True
except Exception:
    MATPLOTLIB_AVAILABLE = False

try:
    import ezdxf
    EZDXF_AVAILABLE = True
except Exception:
    EZDXF_AVAILABLE = False

try:
    import cadquery as cq
    CADQUERY_AVAILABLE = True
except Exception:
    CADQUERY_AVAILABLE = False
    cq = None

try:
    from shapely.geometry import Polygon as ShapelyPolygon  # type: ignore
    SHAPELY_AVAILABLE = True
except Exception:
    SHAPELY_AVAILABLE = False

# --- dein bestehendes Skript importieren ---
import Rahmen_offen_geschlossen as roc
import Fertigungsdatei_erstellen as fertig
import rahmenvergleich as rv
import rahmenvergleich_schloss_top5 as rv_top5
import rahmenpolygon as rp

# --- 3D-Tool (Querschnitt) ---
SCRIPT_DIR = Path(__file__).resolve().parent


def _detect_project_root(start: Path) -> Path:
    for p in [start] + list(start.parents):
        if (p / "ki_Training" / "Daten_Vorbereitung" / "Final").exists():
            return p
    return start


def _first_existing_path(candidates: list[Path]) -> Path:
    for p in candidates:
        try:
            if p.exists():
                return p
        except Exception:
            continue
    return candidates[0]


PROJECT_ROOT = _detect_project_root(SCRIPT_DIR)
GUIAKTUELLE_SCRIPT = _first_existing_path(
    [
        PROJECT_ROOT / "kattfix_schlossPipeline" / "3D-Scan" / "gui" / "GUIAKTEUELLE.py",
        PROJECT_ROOT / "3D-Scan" / "gui" / "GUIAKTEUELLE.py",
        SCRIPT_DIR / "GUIAKTEUELLE.py",
    ]
)
LAST_EXPORT_FILE = _first_existing_path(
    [
        PROJECT_ROOT / "kattfix_schlossPipeline" / "last_querschnitt_export.txt",
        PROJECT_ROOT / "last_querschnitt_export.txt",
        SCRIPT_DIR / "last_querschnitt_export.txt",
    ]
)
_output_root_env = os.environ.get("POLYGONFIRST_OUTPUT_ROOT", "").strip()
if _output_root_env:
    _base_output_root = Path(_output_root_env).expanduser()
elif (PROJECT_ROOT / "GUI").exists():
    _base_output_root = PROJECT_ROOT / "GUI" / "GUI_Fusion_PolygonFirst"
else:
    _base_output_root = SCRIPT_DIR / "output"
OUTPUT_ROOT = _base_output_root
DXF_OUTPUT_DIR = OUTPUT_ROOT / "DXF"
OPEN_OUTPUT_DIR = DXF_OUTPUT_DIR / "open"
CLOSED_OUTPUT_DIR = DXF_OUTPUT_DIR / "closed"
COMBINED_OUTPUT_DIR = DXF_OUTPUT_DIR / "kombi"
TXT_RAHMEN_FEM_EXPORT_ROOT = PROJECT_ROOT / "GUI" / "TXT_Rahmen_FEM_Export"
FERTIG_OUTPUT_DIR = OUTPUT_ROOT / "Fertigung"
PREVIEW_OUTPUT_DIR = OUTPUT_ROOT / "PNG"
FERTIG_EXTRA_OUTPUT_DIR = PREVIEW_OUTPUT_DIR
FEM_OUTPUT_DIR = OUTPUT_ROOT / "FEM"
BIEGE_OUTPUT_DIR = FEM_OUTPUT_DIR
BASE_OUTPUT_ROOT = OUTPUT_ROOT
PERSIST_OUTPUT_ROOT = OUTPUT_ROOT
_staging_output_root: Path | None = None
_output_root_override: Path | None = None
_current_output_slug: str = ""
_pre_test_output_context: dict[str, object] | None = None
FEMTEST_SCRIPT = _first_existing_path(
    [
        SCRIPT_DIR / "tests" / "femtest.py",
        PROJECT_ROOT / "ki_Training" / "Daten_Vorbereitung" / "Final" / "tests" / "femtest.py",
    ]
)
BEAM_CLOSE_SCRIPT = _first_existing_path(
    [
        SCRIPT_DIR / "tests" / "beam_close_model.py",
        PROJECT_ROOT / "ki_Training" / "Daten_Vorbereitung" / "Final" / "tests" / "beam_close_model.py",
    ]
)
LASER_EXCLUDE_EDGE_SEGMENTS = 2
LASER_POSITION_DEFAULT_MM = 0.0
MOSSGUMMI_POSITION_DEFAULT_RATIO = 0.20
MOSSGUMMI_POSITION_DEFAULT_MM = 4.0
MOSSGUMMI_RECT_WIDTH_MM = 3.5
MOSSGUMMI_RECT_LENGTH_MM = 12.0
MOSSGUMMI_OUTLINE_WIDTH_PT = 0.6
MOSSGUMMI_EXTRA_FIXPOINT_ENABLED = True
MOSSGUMMI_EXTRA_RECT_WIDTH_MM = 1.5
MOSSGUMMI_EXTRA_RECT_LENGTH_MM = 12.0
MOSSGUMMI_EXTRA_FIXPOINT_OFFSET_MM = 2.0
MOSSGUMMI_EXTRA_FIXPOINT_COUNT = 2
MOSSGUMMI_EXTRA_START_MM = 0.0
MONTAGEART_DEFAULT = "2"
OUTPUT_NAME_AUTO_PREFIX = "kattfix_"

AUTO_FIT_MAX_ITERS = 6
AUTO_FIT_TARGET_GAP_MM = 2.0
AUTO_FIT_GAP_TOL_MM = 1.0
AUTO_FIT_ANGLE_TOL_DEG = 1.0
AUTO_FIT_LEN_GAIN = 0.35
AUTO_FIT_ANG_GAIN = 0.6
OPEN_SCALE_MIN = 0.80
OPEN_SCALE_MAX = 1.20
OPEN_SCALE_DEFAULT_X = 0.0  # mm-Zuschlag relativ zur Rahmenbreite
OPEN_SCALE_DEFAULT_Y = 0.0  # mm-Zuschlag relativ zur Rahmenhoehe

# Polygon-First Formparameter:
# Seitlicher Abstand zum Rahmen (inkl. Profil entlang unten -> oben).
POLY_OUTSIDE_CLEARANCE_DEFAULT_MM = 2.0
POLY_OUTSIDE_CLEARANCE_TOP_MM = 2.3
POLY_OUTSIDE_CLEARANCE_BOTTOM_MM = 2.0
# Längenprofil entlang der Symmetrieachse (unten -> oben).
POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM = 2.3
POLY_OUTSIDE_CLEARANCE_MID_MM = 2.6
POLY_OUTSIDE_CLEARANCE_MID_TOP_MM = 3.0
# Abstand oben/unten auf der Symmetrieachse zum Rahmen.
POLY_AXIS_END_GAP_MM = 1.0
# Weitere Polygonisierungsgrenzen.
POLY_MIN_EDGE_LEN_MM = 15.0
POLY_MAX_INSIDE_CUT_AREA_MM2 = 500.0
# Lock-Feature (geschlossen/offen) Geometrie.
LOCK_FEATURE_TOTAL_LEN_MM = 64.0
LOCK_FEATURE_CENTER_GAP_MM = 3.0
LOCK_FEATURE_INNER_WING_MM = 14.0
# Zusätzliche Glättung kleiner Biegungen beim Neuaufbau.
POLY_COLLAPSE_MIN_BEND_DEG = 7.0
# Harte Untergrenze für offene Konturen: Winkel darunter werden immer zusammengeführt.
OPEN_HARD_MIN_BEND_DEG = 7.0
# Globale Symmetrie-Erzwingung der offenen Kontur.
ENFORCE_OPEN_SYMMETRY = True
FEM_Y_TARGET_OFFSET_MM = 2.0
FEM_MESH_H_MM = 0.5
FEM_SECTION_DEPTH_MM = 100.0
FEM_E_MPA = 210000.0
FEM_ENABLE_CONTACT = False
FEM_ELEMENT_TYPE = "CPS3"
CLOSING_MODEL = "fem"
BEAM_TARGET_GAP_MM = 3.0
BEAM_LIFT_GAIN = 0.0
FRAME_COMPARE_SAMPLE_STEP_MM = 5.0
FRAME_COMPARE_MAX_GAP_GOOD_MM = 8.0
QUERSCHNITT_STEP_MM = 2.0
QUERSCHNITT_SIDES = 5
QUERSCHNITT_SIDE_MODE = "both"
# Fixpunkt-Versatz: additiv zum automatisch berechneten Ankerpunkt.
# Y: positiv = weiter oben, negativ = weiter unten; X: Versatz von der Symmetrieachse.
FIXPOINT_OFFSET_Y_MM = 0.0
FIXPOINT_OFFSET_X_MM = 0.0

_biege_mod = None
_fem_mod = None
_beam_close_mod = None

# Globaler Pfad des gewählten Rahmens
selected_frame_path: Path | None = None

# Tk-Root wird später gesetzt
root: tk.Tk | None = None
log_text: tk.Text | None = None
image_canvas: "ImagePreviewCanvas | None" = None
output_preview_listbox: "tk.Listbox | None" = None
mm_var: tk.StringVar | None = None
open_scale_x_var: tk.StringVar | None = None
open_scale_y_var: tk.StringVar | None = None
project_name_var: tk.StringVar | None = None
test_mode_var: tk.BooleanVar | None = None
closing_model_var: tk.StringVar | None = None
current_image = None  # Referenz halten, damit das Bild nicht vom GC gelöscht wird
last_preview_png: Path | None = None
last_open_dxf: Path | None = None
last_frame_dxf: Path | None = None
last_open_overlay_png: Path | None = None
last_frd_path: Path | None = None
last_closed_dxf: Path | None = None
fem_preview_attempted = False
axis_dialog_count = 0  # Zählt, wie oft die Achsen-Auswahl aufgerufen wurde
preselected_axis: str | None = None
preselected_side: str | None = None
preselected_montageart: str | None = None
edit_panel_frame: tk.LabelFrame | None = None
_top5_shown_key: tuple[str, str | None, str | None] | None = None
_poly_edit_model = None
_poly_edit_base_points = None
last_querschnitt_lock_side_point: tuple[float, float] | None = None
last_querschnitt_preview_png: Path | None = None
last_querschnitt_marked_edges: list[dict] = []
last_querschnitt_mossgummi_points: list[tuple[float, float]] = []
last_querschnitt_kante_points: list[tuple[float, float]] = []
current_input_is_querschnitt = False
_output_preview_items: list[tuple[str, Path]] = []
_manual_preview_paths: dict[str, Path] = {}
_interactive_node_editor = None
_workspace_undo_stack: list[dict[str, object]] = []


@dataclass
class PolygonFirstWorkspaceState:
    frame_path: Path
    frame_pts: list[tuple[float, float]]
    axis_choice: str
    side_flag: str
    axis: object
    polygon_pts: list[tuple[float, float]]
    reference_closed_polygon_pts: list[tuple[float, float]]
    closed_polygon_pts: list[tuple[float, float]]
    open_pts: list[tuple[float, float]]
    open_pts_axis_only: list[tuple[float, float]]
    laser_segment_index: int | None
    laser_position_mm: float
    mossgummi_segment_index: int | None
    mossgummi_position_mm: float
    scan_mossgummi_points: list[tuple[float, float]]
    scan_kante_points: list[tuple[float, float]]
    montageart: str
    laser_segment_info: dict | None
    collapse_min_bend_deg: float | None
    frame_aligned: Path
    open_dxf: Path
    polygon_dxf: Path
    open_overlay_png: Path


polygonfirst_state: PolygonFirstWorkspaceState | None = None


def _normalize_montageart(value) -> str:
    raw = str(value).strip() if value is not None else ""
    return "1" if raw == "1" else "2"


def _get_active_montageart() -> str:
    if polygonfirst_state is not None:
        return _normalize_montageart(getattr(polygonfirst_state, "montageart", MONTAGEART_DEFAULT))
    if preselected_montageart is not None:
        return _normalize_montageart(preselected_montageart)
    return _normalize_montageart(MONTAGEART_DEFAULT)


def _sanitize_output_name(raw: str | None) -> str:
    name = (raw or "").strip()
    if not name:
        return ""
    name = re.sub(r"[^A-Za-z0-9_-]+", "_", name)
    name = re.sub(r"_+", "_", name).strip("_")
    return name


def _auto_prefix_output_name(clean_name: str) -> str:
    if not clean_name:
        return ""
    prefix_lower = OUTPUT_NAME_AUTO_PREFIX.lower()
    if clean_name.lower().startswith(prefix_lower):
        rest = clean_name[len(OUTPUT_NAME_AUTO_PREFIX):]
        return f"{OUTPUT_NAME_AUTO_PREFIX}{rest}"
    return f"{OUTPUT_NAME_AUTO_PREFIX}{clean_name}"


def _get_manual_output_name_raw() -> str:
    raw = project_name_var.get() if project_name_var is not None else ""
    clean = _sanitize_output_name(raw)
    if not clean:
        return ""
    prefix_lower = OUTPUT_NAME_AUTO_PREFIX.lower()
    if clean.lower().startswith(prefix_lower):
        stripped = clean[len(OUTPUT_NAME_AUTO_PREFIX):].strip("_")
        return stripped
    return clean


def _apply_output_namespace(raw_name: str | None,
                            log_change: bool = False,
                            force_refresh: bool = False) -> str:
    global OUTPUT_ROOT, DXF_OUTPUT_DIR, OPEN_OUTPUT_DIR, PREVIEW_OUTPUT_DIR, BIEGE_OUTPUT_DIR
    global CLOSED_OUTPUT_DIR, FERTIG_OUTPUT_DIR, FERTIG_EXTRA_OUTPUT_DIR
    global COMBINED_OUTPUT_DIR, FEM_OUTPUT_DIR, _current_output_slug

    slug = _auto_prefix_output_name(_sanitize_output_name(raw_name))
    if slug == _current_output_slug and not force_refresh:
        return slug

    OUTPUT_ROOT = _output_root_override if _output_root_override is not None else (BASE_OUTPUT_ROOT / slug if slug else BASE_OUTPUT_ROOT)
    DXF_OUTPUT_DIR = OUTPUT_ROOT / "DXF"
    OPEN_OUTPUT_DIR = DXF_OUTPUT_DIR / "open"
    CLOSED_OUTPUT_DIR = DXF_OUTPUT_DIR / "closed"
    COMBINED_OUTPUT_DIR = DXF_OUTPUT_DIR / "kombi"
    FERTIG_OUTPUT_DIR = OUTPUT_ROOT / "Fertigung"
    PREVIEW_OUTPUT_DIR = OUTPUT_ROOT / "PNG"
    FERTIG_EXTRA_OUTPUT_DIR = PREVIEW_OUTPUT_DIR
    FEM_OUTPUT_DIR = OUTPUT_ROOT / "FEM"
    BIEGE_OUTPUT_DIR = FEM_OUTPUT_DIR
    _current_output_slug = slug
    _configure_external_module_paths()

    if log_change and log_text is not None:
        target = OUTPUT_ROOT
        if slug:
            append_log(f"ℹ️ Output-Ordner gesetzt: {target}\n")
        else:
            append_log(f"ℹ️ Output-Ordner zurück auf Standard: {target}\n")
    return slug


def _ensure_output_namespace(log_change: bool = False) -> str:
    raw = project_name_var.get() if project_name_var is not None else ""
    return _apply_output_namespace(raw, log_change=log_change)


def _is_test_mode() -> bool:
    try:
        return bool(test_mode_var is not None and test_mode_var.get())
    except Exception:
        return False


def _activate_test_output_context(context: str = "Testmodus", reset: bool = False) -> None:
    global _pre_test_output_context
    if _pre_test_output_context is None:
        _pre_test_output_context = {
            "base": BASE_OUTPUT_ROOT,
            "persist": PERSIST_OUTPUT_ROOT,
            "override": _output_root_override,
        }
    if reset or _staging_output_root is None:
        _set_output_root_override(None)
        _reset_output_staging(log_change=False, context=context)
    elif _staging_output_root is not None:
        _set_output_root_override(None)
        _set_base_output_root(_staging_output_root, log_change=False, context=context)
    _ensure_output_namespace(log_change=False)
    _configure_external_module_paths()
    if log_text is not None:
        append_log(f"🧪 {context}: Testmodus aktiv – nur temporärer Arbeitsordner: {OUTPUT_ROOT}\n")


def _on_test_mode_toggle() -> None:
    global BASE_OUTPUT_ROOT, PERSIST_OUTPUT_ROOT, _output_root_override, _pre_test_output_context
    if _is_test_mode():
        _activate_test_output_context("Testmodus", reset=True)
        _refresh_output_preview_browser()
    else:
        if isinstance(_pre_test_output_context, dict):
            try:
                BASE_OUTPUT_ROOT = Path(_pre_test_output_context.get("base") or BASE_OUTPUT_ROOT)
                PERSIST_OUTPUT_ROOT = Path(_pre_test_output_context.get("persist") or PERSIST_OUTPUT_ROOT)
                raw_override = _pre_test_output_context.get("override")
                _output_root_override = Path(raw_override) if raw_override is not None else None
                _apply_output_namespace(
                    project_name_var.get() if project_name_var is not None else "",
                    log_change=False,
                    force_refresh=True,
                )
            except Exception:
                pass
        _pre_test_output_context = None
        append_log("ℹ️ Testmodus aus. Projekt-/Output-Kontext wurde wiederhergestellt.\n")
        _refresh_output_preview_browser()


def _on_closing_model_change(*_args) -> None:
    global CLOSING_MODEL
    label = closing_model_var.get() if closing_model_var is not None else ""
    CLOSING_MODEL = "beam" if "Balken" in label else "fem"
    append_log(f"ℹ️ Schließmodell: {'Balkenmodell' if CLOSING_MODEL == 'beam' else 'FEM Fläche'}\n")


def _cleanup_staging_output() -> None:
    try:
        if _staging_output_root is not None and Path(_staging_output_root).exists():
            shutil.rmtree(_staging_output_root, ignore_errors=True)
    except Exception:
        pass


atexit.register(_cleanup_staging_output)


def _set_base_output_root(new_base: Path, log_change: bool = True, context: str | None = None) -> None:
    global BASE_OUTPUT_ROOT
    try:
        base = Path(new_base).expanduser().resolve()
    except Exception:
        return
    if BASE_OUTPUT_ROOT == base:
        return
    BASE_OUTPUT_ROOT = base
    _apply_output_namespace(
        project_name_var.get() if project_name_var is not None else "",
        log_change=False,
        force_refresh=True,
    )
    if log_change and log_text is not None:
        prefix = f"{context}: " if context else ""
        append_log(f"ℹ️ {prefix}Output-Basisordner gesetzt: {BASE_OUTPUT_ROOT}\n")


def _set_output_root_override(path: Path | None) -> None:
    global _output_root_override
    _output_root_override = Path(path).expanduser().resolve() if path is not None else None


def _set_persist_output_root(new_base: Path, log_change: bool = True, context: str | None = None) -> None:
    global PERSIST_OUTPUT_ROOT
    try:
        base = Path(new_base).expanduser().resolve()
    except Exception:
        return
    if PERSIST_OUTPUT_ROOT == base:
        return
    PERSIST_OUTPUT_ROOT = base
    if log_change and log_text is not None:
        prefix = f"{context}: " if context else ""
        append_log(f"ℹ️ {prefix}Output-Zielordner gesetzt: {PERSIST_OUTPUT_ROOT}\n")


def _reset_output_staging(log_change: bool = True, context: str | None = None) -> None:
    global _staging_output_root
    old_stage = _staging_output_root
    try:
        stage_dir = Path(tempfile.mkdtemp(prefix="polygonfirst_stage_", dir="/tmp")).resolve()
    except Exception:
        stage_dir = Path(tempfile.mkdtemp(prefix="polygonfirst_stage_")).resolve()
    _staging_output_root = stage_dir
    _set_base_output_root(stage_dir, log_change=False, context=context)
    if old_stage is not None and old_stage != stage_dir:
        try:
            shutil.rmtree(old_stage, ignore_errors=True)
        except Exception:
            pass
    if log_change and log_text is not None:
        prefix = f"{context}: " if context else ""
        append_log(f"ℹ️ {prefix}Arbeits-Output gesetzt: {stage_dir}\n")


def _persist_output_root_for_slug(slug: str | None = None) -> Path:
    cur_slug = slug if slug is not None else _auto_prefix_output_name(_sanitize_output_name(
        project_name_var.get() if project_name_var is not None else ""
    ))
    return PERSIST_OUTPUT_ROOT / cur_slug if cur_slug else PERSIST_OUTPUT_ROOT


def _choose_project_context(default_source: Path | None,
                            title: str = "Projekt anlegen") -> tuple[str, Path, bool] | None:
    """Fragt Projektname und Output-Basisordner ab."""
    parent = Path(default_source).expanduser().parent if default_source is not None else Path.home()
    default_name = _sanitize_output_name(parent.name) or _sanitize_output_name(
        Path(default_source).stem if default_source is not None else ""
    ) or "projekt"
    default_output = parent if parent.exists() else Path.home()

    dialog = tk.Toplevel(root)
    dialog.title(title)
    dialog.transient(root)
    dialog.resizable(False, False)

    name_var = tk.StringVar(value=default_name)
    output_var = tk.StringVar(value=str(default_output))
    symmetry_var = tk.BooleanVar(value=bool(ENFORCE_OPEN_SYMMETRY))
    result: dict[str, object] = {}

    body = tk.Frame(dialog, padx=12, pady=12)
    body.pack(fill="both", expand=True)
    body.grid_columnconfigure(1, weight=1)

    tk.Label(body, text="Projektname:").grid(row=0, column=0, sticky="w", pady=(0, 8))
    name_entry = tk.Entry(body, textvariable=name_var, width=42)
    name_entry.grid(row=0, column=1, columnspan=2, sticky="ew", pady=(0, 8))

    tk.Label(body, text="Output-Ordner:").grid(row=1, column=0, sticky="w")
    output_entry = tk.Entry(body, textvariable=output_var, width=42)
    output_entry.grid(row=1, column=1, sticky="ew", padx=(0, 6))

    def browse_output():
        chosen = filedialog.askdirectory(
            title="Output-Ordner wählen",
            initialdir=output_var.get() or str(default_output),
            parent=dialog,
            mustexist=False,
        )
        if chosen:
            output_var.set(chosen)

    tk.Button(body, text="...", command=browse_output, width=4).grid(row=1, column=2, sticky="e")

    options = tk.LabelFrame(body, text="Projektmodus", padx=8, pady=6)
    options.grid(row=2, column=0, columnspan=3, sticky="ew", pady=(10, 0))
    options.grid_columnconfigure(1, weight=1)
    tk.Checkbutton(
        options,
        text="Symmetrie erzwingen",
        variable=symmetry_var,
    ).grid(row=0, column=0, sticky="w")

    def open_parameters_from_project_dialog():
        try:
            dialog.grab_release()
        except Exception:
            pass
        try:
            on_open_parameter_dialog(parent=dialog)
        finally:
            if dialog.winfo_exists():
                symmetry_var.set(bool(ENFORCE_OPEN_SYMMETRY))
                dialog.grab_set()
                dialog.lift()
                dialog.focus_force()

    tk.Button(
        options,
        text="Parameter...",
        command=open_parameters_from_project_dialog,
    ).grid(row=0, column=2, sticky="e", padx=(12, 0))

    hint = (
        "Standard: Projektname und Output-Ordner kommen vom Ordner der gewählten Datei."
    )
    tk.Label(body, text=hint, justify="left", fg="#555").grid(
        row=3, column=0, columnspan=3, sticky="w", pady=(8, 0)
    )

    buttons = tk.Frame(body)
    buttons.grid(row=4, column=0, columnspan=3, sticky="e", pady=(12, 0))

    def accept():
        clean_name = _sanitize_output_name(name_var.get())
        if not clean_name:
            messagebox.showerror("Projekt", "Bitte einen Projektnamen eingeben.", parent=dialog)
            return
        out_dir = Path(output_var.get()).expanduser()
        result["value"] = (clean_name, out_dir, bool(symmetry_var.get()))
        dialog.destroy()

    def cancel():
        dialog.destroy()

    tk.Button(buttons, text="Abbrechen", command=cancel).pack(side="right", padx=(6, 0))
    tk.Button(buttons, text="OK", command=accept).pack(side="right")
    dialog.bind("<Return>", lambda _event: accept())
    dialog.bind("<Escape>", lambda _event: cancel())

    try:
        dialog.update_idletasks()
        x = root.winfo_rootx() + max(0, (root.winfo_width() - dialog.winfo_width()) // 2)
        y = root.winfo_rooty() + max(0, (root.winfo_height() - dialog.winfo_height()) // 2)
        dialog.geometry(f"+{x}+{y}")
    except Exception:
        pass
    dialog.wait_visibility()
    dialog.grab_set()
    dialog.lift()
    name_entry.focus_set()
    root.wait_window(dialog)
    value = result.get("value")
    return value if isinstance(value, tuple) else None


def _apply_project_context(project_name: str,
                           output_base: Path,
                           context: str | None = None,
                           log_change: bool = True) -> None:
    _clear_output_preview_browser()
    _set_output_root_override(None)
    if project_name_var is not None:
        project_name_var.set(_sanitize_output_name(project_name))
    _set_persist_output_root(output_base, log_change=log_change, context=context)
    _set_base_output_root(output_base, log_change=log_change, context=context)
    _ensure_output_namespace(log_change=log_change)


def _copy_tree_merge(src: Path, dst: Path) -> None:
    if not src.exists():
        return
    for item in src.iterdir():
        if item.name.startswith("Version_"):
            continue
        if item.name in {"projekte_index.json", "projekte_index.xlsx"}:
            continue
        target = dst / item.name
        if item.is_dir():
            target.mkdir(parents=True, exist_ok=True)
            _copy_tree_merge(item, target)
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        try:
            if item.resolve() == target.resolve():
                continue
        except Exception:
            pass
        shutil.copy2(item, target)


def _paths_equivalent(a: Path | None, b: Path | None) -> bool:
    if a is None or b is None:
        return False
    try:
        return Path(a).expanduser().resolve() == Path(b).expanduser().resolve()
    except Exception:
        try:
            return str(Path(a)) == str(Path(b))
        except Exception:
            return False


def _configure_external_module_paths() -> None:
    """Setzt modulweite Pfade (roc/fertig/rp) auf den aktuellen GUI-Output."""
    try:
        roc.OUTPUT_ROOT = OUTPUT_ROOT
    except Exception:
        pass
    try:
        roc.OUT_DIR = OPEN_OUTPUT_DIR
        Path(roc.OUT_DIR).mkdir(parents=True, exist_ok=True)
    except Exception:
        pass
    try:
        if not Path(getattr(roc, "BASE_DIR", Path.home())).exists():
            roc.BASE_DIR = PROJECT_ROOT if PROJECT_ROOT.exists() else Path.home()
    except Exception:
        pass

    try:
        fertig.OUTPUT_ROOT = str(OUTPUT_ROOT)
    except Exception:
        pass
    try:
        fertig.NEW_DXF_DIR = str(OPEN_OUTPUT_DIR)
    except Exception:
        pass
    try:
        fertig.OUTPUT_TXT_DIR = str(FERTIG_OUTPUT_DIR)
        Path(fertig.OUTPUT_TXT_DIR).mkdir(parents=True, exist_ok=True)
        FERTIG_EXTRA_OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    except Exception:
        pass
    try:
        fertig.OUTPUT_PDF_DIR = str(FERTIG_OUTPUT_DIR)
        Path(fertig.OUTPUT_PDF_DIR).mkdir(parents=True, exist_ok=True)
    except Exception:
        pass

    try:
        if selected_frame_path is not None and selected_frame_path.parent.exists():
            rp.DEFAULT_INPUT_DIR = selected_frame_path.parent
    except Exception:
        pass


def _make_output_stem(base_stem: str) -> str:
    slug = _ensure_output_namespace(log_change=False)
    clean_base = re.sub(r"[^A-Za-z0-9_-]+", "_", str(base_stem)).strip("_")
    if not slug:
        return clean_base
    return slug


def _base_stem_without_known_suffix(raw_stem: str | None) -> str:
    stem = re.sub(r"[^A-Za-z0-9_-]+", "_", str(raw_stem or "")).strip("_")
    if not stem:
        return ""
    for suffix in (
        "_offen_polygon",
        "_polygon_closed",
        "_rahmen_aligned",
        "_querschnitt",
        "_overlay_offen",
    ):
        if stem.endswith(suffix) and len(stem) > len(suffix):
            return stem[: -len(suffix)]
    return stem


def _get_fertigung_model_stem(default_stem: str | None = None) -> str:
    slug = _ensure_output_namespace(log_change=False)
    if slug:
        return slug
    stem = _base_stem_without_known_suffix(default_stem)
    return stem or "fertigung"


def _get_fertigung_txt_stem(default_stem: str | None = None) -> str:
    manual_raw = _get_manual_output_name_raw()
    if manual_raw:
        return manual_raw
    stem = _base_stem_without_known_suffix(default_stem)
    return stem or "fertigung"


class TextRedirector:
    """Leitet print-Ausgaben in das Textfeld der GUI um."""

    def __init__(self, text_widget: tk.Text):
        self.text_widget = text_widget

    def write(self, s: str):
        if not s:
            return
        self.text_widget.insert(tk.END, s)
        self.text_widget.see(tk.END)
        self.text_widget.update_idletasks()

    def flush(self):
        # Für Kompatibilität mit sys.stdout
        pass


class ImagePreviewCanvas:
    """Canvas-Vorschau mit Zoom, Pan und Messfunktion."""

    def __init__(self, canvas: tk.Canvas, log_fn):
        self.canvas = canvas
        self.log_fn = log_fn
        self.orig_img = None  # PIL.Image
        self.tk_img = None
        self.image_id = None
        self.scale = 1.0
        self.offset_x = 0.0
        self.offset_y = 0.0
        self._drag_last = None
        self._auto_fit = False
        self._warned_no_pil = False

        self.measure_mode = False
        self.pending_measure = None
        self.pending_id = None
        self.measurements = []  # list[dict]
        self.mm_per_px = None

        self._bind_events()

    def _bind_events(self):
        self.canvas.bind("<ButtonPress-1>", self._on_left_press)
        self.canvas.bind("<B1-Motion>", self._on_left_drag)
        self.canvas.bind("<ButtonRelease-1>", self._on_left_release)
        self.canvas.bind("<MouseWheel>", self._on_mousewheel)
        self.canvas.bind("<Button-4>", self._on_mousewheel_linux)
        self.canvas.bind("<Button-5>", self._on_mousewheel_linux)
        self.canvas.bind("<Configure>", self._on_resize)

    def set_image(self, png_path: Path):
        self.clear_measurements()
        self.pending_measure = None
        self._clear_pending_point()
        try:
            if PIL_AVAILABLE:
                self.orig_img = Image.open(png_path)
                self._auto_fit = True
                self._render_image()
            else:
                # Fallback: nur statische Anzeige ohne Zoom
                self.orig_img = None
                self.tk_img = tk.PhotoImage(file=str(png_path))
                self.scale = 1.0
                self.offset_x = 0.0
                self.offset_y = 0.0
                self._draw_image_only()
        except Exception as e:
            self.log_fn(f"❌ Konnte PNG nicht laden: {png_path} ({e})\n")

    def set_measure_mode(self, enabled: bool):
        self.measure_mode = bool(enabled)
        if not self.measure_mode:
            self.pending_measure = None
            self._clear_pending_point()

    def set_mm_per_px(self, value: str):
        value = (value or "").strip()
        if not value:
            self.mm_per_px = None
            self.log_fn("ℹ️ Maßstab zurückgesetzt (Pixel-Anzeige).\n")
            self._redraw_measurements()
            return
        try:
            self.mm_per_px = float(value)
            self.log_fn(f"ℹ️ Maßstab gesetzt: {self.mm_per_px} mm/px\n")
            self._redraw_measurements()
        except ValueError:
            self.log_fn("⚠️ Ungültiger Maßstab. Beispiel: 0.12\n")

    def zoom(self, factor: float, center=None):
        if not PIL_AVAILABLE:
            if not self._warned_no_pil:
                self.log_fn("⚠️ Zoom benötigt PIL/Pillow.\n")
                self._warned_no_pil = True
            return
        if self.orig_img is None:
            return
        if center is None:
            center = (self.canvas.winfo_width() / 2, self.canvas.winfo_height() / 2)
        self._zoom_at(factor, center[0], center[1])

    def reset_view(self):
        if self.orig_img is None:
            return
        self._fit_to_canvas()

    def clear_measurements(self):
        for m in self.measurements:
            for key in ("line_id", "text_id", "p0_id", "p1_id"):
                item = m.get(key)
                if item is not None:
                    try:
                        self.canvas.delete(item)
                    except Exception:
                        pass
        self.measurements = []

    # --- intern --- #
    def _draw_image_only(self):
        if self.tk_img is None:
            return
        if self.image_id is None:
            self.image_id = self.canvas.create_image(
                self.offset_x, self.offset_y, anchor="nw", image=self.tk_img
            )
        else:
            self.canvas.coords(self.image_id, self.offset_x, self.offset_y)
            self.canvas.itemconfig(self.image_id, image=self.tk_img)

    def _render_image(self):
        if self.orig_img is None:
            return
        if self._auto_fit:
            self._fit_to_canvas()
            self._auto_fit = False
        else:
            self._draw_scaled_image()

    def _draw_scaled_image(self):
        if self.orig_img is None:
            return
        w, h = self.orig_img.size
        new_w = max(1, int(w * self.scale))
        new_h = max(1, int(h * self.scale))
        img = self.orig_img.resize((new_w, new_h), Image.LANCZOS)
        self.tk_img = ImageTk.PhotoImage(img)
        self._draw_image_only()
        self._redraw_measurements()

    def _fit_to_canvas(self):
        if self.orig_img is None:
            return
        self.canvas.update_idletasks()
        cw = max(1, self.canvas.winfo_width())
        ch = max(1, self.canvas.winfo_height())
        w, h = self.orig_img.size
        scale = min((cw - 20) / w, (ch - 20) / h, 1.0)
        scale = max(scale, 0.05)
        self.scale = scale
        self.offset_x = (cw - w * self.scale) / 2
        self.offset_y = (ch - h * self.scale) / 2
        self._draw_scaled_image()

    def _img_to_canvas(self, p):
        return (self.offset_x + p[0] * self.scale, self.offset_y + p[1] * self.scale)

    def _canvas_to_img(self, x, y):
        if self.scale == 0:
            return (0.0, 0.0)
        return ((x - self.offset_x) / self.scale, (y - self.offset_y) / self.scale)

    def _point_in_image(self, p):
        if self.orig_img is None:
            return False
        w, h = self.orig_img.size
        return 0 <= p[0] <= w and 0 <= p[1] <= h

    def _zoom_at(self, factor, cx, cy):
        new_scale = self.scale * factor
        new_scale = min(max(new_scale, 0.05), 10.0)
        if abs(new_scale - self.scale) < 1e-6:
            return
        ix, iy = self._canvas_to_img(cx, cy)
        self.scale = new_scale
        self.offset_x = cx - ix * self.scale
        self.offset_y = cy - iy * self.scale
        self._draw_scaled_image()

    def _on_left_press(self, event):
        if self.measure_mode:
            self._on_measure_click(event.x, event.y)
            return
        self._drag_last = (event.x, event.y)

    def _on_left_drag(self, event):
        if self.measure_mode:
            return
        if self._drag_last is None:
            return
        dx = event.x - self._drag_last[0]
        dy = event.y - self._drag_last[1]
        self._drag_last = (event.x, event.y)
        self.offset_x += dx
        self.offset_y += dy
        self._draw_image_only()
        self._redraw_measurements()

    def _on_left_release(self, _event):
        self._drag_last = None

    def _on_mousewheel(self, event):
        direction = 1 if event.delta > 0 else -1
        factor = 1.1 if direction > 0 else 0.9
        self.zoom(factor, (event.x, event.y))

    def _on_mousewheel_linux(self, event):
        if event.num == 4:
            self.zoom(1.1, (event.x, event.y))
        elif event.num == 5:
            self.zoom(0.9, (event.x, event.y))

    def _on_resize(self, _event):
        if self._auto_fit and self.orig_img is not None:
            self._fit_to_canvas()

    def _on_measure_click(self, x, y):
        if self.orig_img is None:
            return
        p = self._canvas_to_img(x, y)
        if not self._point_in_image(p):
            return
        if self.pending_measure is None:
            self.pending_measure = p
            self._draw_pending_point()
            self.log_fn("ℹ️ Messung: Punkt 1 gesetzt.\n")
            return
        p0 = self.pending_measure
        p1 = p
        self.pending_measure = None
        self._clear_pending_point()
        self._add_measurement(p0, p1)

    def _add_measurement(self, p0, p1):
        dx = p1[0] - p0[0]
        dy = p1[1] - p0[1]
        dist_px = math.hypot(dx, dy)
        if self.mm_per_px is not None:
            dist = dist_px * self.mm_per_px
            label = f"{dist:.2f} mm"
        else:
            label = f"{dist_px:.1f} px"
        x0, y0 = self._img_to_canvas(p0)
        x1, y1 = self._img_to_canvas(p1)
        line_id = self.canvas.create_line(x0, y0, x1, y1, fill="#ff4d4d", width=2)
        text_id = self.canvas.create_text(
            (x0 + x1) / 2,
            (y0 + y1) / 2 - 8,
            text=label,
            fill="#ff4d4d",
            font=("Helvetica", 10, "bold"),
        )
        p0_id = self.canvas.create_oval(x0 - 3, y0 - 3, x0 + 3, y0 + 3, fill="#ff4d4d", outline="")
        p1_id = self.canvas.create_oval(x1 - 3, y1 - 3, x1 + 3, y1 + 3, fill="#ff4d4d", outline="")
        self.measurements.append(
            {"p0": p0, "p1": p1, "line_id": line_id, "text_id": text_id, "p0_id": p0_id, "p1_id": p1_id}
        )
        self.log_fn(f"✅ Messung: {label}\n")

    def _draw_pending_point(self):
        if self.pending_measure is None:
            return
        x, y = self._img_to_canvas(self.pending_measure)
        self._clear_pending_point()
        self.pending_id = self.canvas.create_oval(
            x - 4, y - 4, x + 4, y + 4, fill="#ffd54f", outline=""
        )

    def _clear_pending_point(self):
        if self.pending_id is not None:
            try:
                self.canvas.delete(self.pending_id)
            except Exception:
                pass
            self.pending_id = None

    def _redraw_measurements(self):
        for m in self.measurements:
            p0 = m["p0"]
            p1 = m["p1"]
            x0, y0 = self._img_to_canvas(p0)
            x1, y1 = self._img_to_canvas(p1)
            try:
                self.canvas.coords(m["line_id"], x0, y0, x1, y1)
                self.canvas.coords(m["p0_id"], x0 - 3, y0 - 3, x0 + 3, y0 + 3)
                self.canvas.coords(m["p1_id"], x1 - 3, y1 - 3, x1 + 3, y1 + 3)
                self.canvas.coords(m["text_id"], (x0 + x1) / 2, (y0 + y1) / 2 - 8)
                if self.mm_per_px is not None:
                    dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1]) * self.mm_per_px
                    label = f"{dist:.2f} mm"
                else:
                    dist_px = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
                    label = f"{dist_px:.1f} px"
                self.canvas.itemconfig(m["text_id"], text=label)
            except Exception:
                pass
        if self.pending_measure is not None:
            self._draw_pending_point()


class PolygonNodeEditor:
    """Interaktiver Knoten-Editor fuer die offene Schloss-Kontur."""

    def __init__(
        self,
        parent: tk.Misc,
        frame_points: list[tuple[float, float]],
        open_points: list[tuple[float, float]],
        closed_polygon_points: list[tuple[float, float]] | None,
        fem_closed_points: list[tuple[float, float]] | None,
        axis_x: float,
        apply_callback,
        log_fn,
        close_callback=None,
        fix_segment_index: int | None = None,
        mossgummi_segment_index: int | None = None,
        mossgummi_position_mm: float | None = None,
        scan_mossgummi_points: list[tuple[float, float]] | None = None,
        scan_kante_points: list[tuple[float, float]] | None = None,
    ):
        self.parent = parent
        self.frame_points: list[tuple[float, float]] = []
        self.open_points: list[tuple[float, float]] = []
        self.closed_points: list[tuple[float, float]] = []
        self.fem_closed_points: list[tuple[float, float]] = []
        self._initial_points: list[tuple[float, float]] = []
        self._reference_open_points: list[tuple[float, float]] = []
        self.axis_x = float(axis_x)
        self.apply_callback = apply_callback
        self.log_fn = log_fn
        self.close_callback = close_callback
        self._is_applying = False
        self.fix_segment_index: int | None = None
        self._initial_fix_segment_index: int | None = None
        self.mossgummi_segment_index: int | None = None
        self.mossgummi_position_mm: float | None = None
        self.scan_mossgummi_points: list[tuple[float, float]] = []
        self.scan_kante_points: list[tuple[float, float]] = []
        self._fixed_node_y: dict[int, float] = {}
        self._rigid_node_xy: dict[int, tuple[float, float]] = {}

        self.drag_idx: int | None = None
        self._drag_start_world: tuple[float, float] | None = None
        self._drag_start_points: list[tuple[float, float]] = []
        self.node_radius_px = 5
        self.pad_px = 28
        self.axis_line_width = 0.8
        self.frame_line_width = 1.4
        self.closed_line_width = 1.0
        self.reference_line_width = 1.1
        self.open_halo_line_width = 2.4
        self.open_line_width = 1.5
        self._bounds = (-1.0, 1.0, -1.0, 1.0)
        self._transform = (1.0, 0.0, 0.0, 600.0)  # scale, off_x, off_y, canvas_h
        self._node_canvas_positions: list[tuple[float, float]] = []
        self._segment_canvas_positions: list[tuple[tuple[float, float], tuple[float, float]]] = []

        self.window = tk.Toplevel(parent)
        self.window.title("Interaktiver Knoten-Editor")
        self.window.geometry("980x720")
        self.window.minsize(780, 520)

        self.symmetry_var = tk.BooleanVar(value=bool(ENFORCE_OPEN_SYMMETRY))
        self.show_indices_var = tk.BooleanVar(value=True)
        self.status_var = tk.StringVar(value="Knoten anklicken und mit der Maus ziehen.")

        toolbar = tk.Frame(self.window)
        toolbar.pack(fill="x", padx=8, pady=(8, 4))
        tk.Checkbutton(
            toolbar,
            text="Symmetrisch koppeln (i <-> n-1-i)",
            variable=self.symmetry_var,
            command=self._on_symmetry_toggle,
        ).pack(side="left", padx=(0, 10))
        tk.Checkbutton(
            toolbar,
            text="Index anzeigen",
            variable=self.show_indices_var,
            command=self._redraw,
        ).pack(side="left", padx=(0, 10))
        tk.Button(toolbar, text="Zuruecksetzen", command=self._on_reset).pack(side="left", padx=(0, 6))
        self.apply_button = tk.Button(toolbar, text="Uebernehmen", command=self._on_apply)
        self.apply_button.pack(side="left", padx=(0, 6))
        tk.Button(toolbar, text="Schliessen", command=self.close).pack(side="left", padx=(0, 6))

        info = tk.Label(
            self.window,
            text=(
                "Blau = Rahmen/Moosgummi, Orange = Kantenmarkierung, "
                "Gruen gestrichelt = Polygon geschlossen, Rot = offenes Schloss, "
                "Rot gestrichelt = vorheriger Zustand / FEM gebogen, "
                "Grau gestrichelt = Symmetrieachse. "
                "Knoten werden im Weltkoordinatensystem verschoben. "
                "Strg-Klick oder Doppelklick auf ein rotes Segment fuegt einen Knoten ein. "
                "Shift-Klick oder Rechtsklick auf einen Knoten loescht ihn. "
                "Die ersten und letzten drei Knoten werden jeweils als starre Endgruppe verschoben."
            ),
            justify="left",
            anchor="w",
            font=("Helvetica", 8),
        )
        info.pack(fill="x", padx=8, pady=(0, 6))

        self.canvas = tk.Canvas(self.window, bg="#fafafa", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True, padx=8, pady=4)

        status = tk.Label(self.window, textvariable=self.status_var, justify="left", anchor="w", font=("Helvetica", 8))
        status.pack(fill="x", padx=8, pady=(0, 8))

        self.canvas.bind("<ButtonPress-1>", self._on_press)
        self.canvas.bind("<Control-ButtonPress-1>", self._on_insert_press)
        self.canvas.bind("<Shift-ButtonPress-1>", self._on_delete_press)
        self.canvas.bind("<Double-ButtonPress-1>", self._on_insert_press)
        self.canvas.bind("<ButtonPress-3>", self._on_delete_press)
        self.canvas.bind("<B1-Motion>", self._on_drag)
        self.canvas.bind("<ButtonRelease-1>", self._on_release)
        self.canvas.bind("<Configure>", self._on_resize)
        self.window.protocol("WM_DELETE_WINDOW", self.close)
        self.window.bind("<Destroy>", self._on_destroy, add="+")

        self.set_data(
            frame_points,
            open_points,
            closed_polygon_points,
            fem_closed_points,
            axis_x,
            fix_segment_index,
            mossgummi_segment_index=mossgummi_segment_index,
            mossgummi_position_mm=mossgummi_position_mm,
            scan_mossgummi_points=scan_mossgummi_points,
            scan_kante_points=scan_kante_points,
        )

    def is_alive(self) -> bool:
        try:
            return bool(self.window is not None and self.window.winfo_exists())
        except Exception:
            return False

    def focus(self) -> None:
        if not self.is_alive():
            return
        try:
            self.window.deiconify()
            self.window.lift()
            self.window.focus_force()
        except Exception:
            pass

    def set_callbacks(self, apply_callback=None, log_fn=None, close_callback=None) -> None:
        if apply_callback is not None:
            self.apply_callback = apply_callback
        if log_fn is not None:
            self.log_fn = log_fn
        if close_callback is not None:
            self.close_callback = close_callback

    def close(self) -> None:
        if not self.is_alive():
            return
        try:
            self.window.destroy()
        except Exception:
            pass

    def set_data(
        self,
        frame_points: list[tuple[float, float]],
        open_points: list[tuple[float, float]],
        closed_polygon_points: list[tuple[float, float]] | None,
        fem_closed_points: list[tuple[float, float]] | None,
        axis_x: float,
        fix_segment_index: int | None = None,
        mossgummi_segment_index: int | None = None,
        mossgummi_position_mm: float | None = None,
        scan_mossgummi_points: list[tuple[float, float]] | None = None,
        scan_kante_points: list[tuple[float, float]] | None = None,
    ) -> None:
        self.frame_points = [(float(x), float(y)) for (x, y) in (frame_points or [])]
        self.open_points = [(float(x), float(y)) for (x, y) in (open_points or [])]
        if closed_polygon_points:
            self.closed_points = [(float(x), float(y)) for (x, y) in closed_polygon_points]
        else:
            self.closed_points = self._compute_closed_preview_points(self.open_points)
        self.fem_closed_points = (
            [(float(x), float(y)) for (x, y) in fem_closed_points]
            if fem_closed_points
            else []
        )
        self._initial_points = list(self.open_points)
        self._reference_open_points = list(self.open_points)
        self._capture_rigid_node_positions()
        self.axis_x = float(axis_x)
        if not ENFORCE_OPEN_SYMMETRY:
            self.symmetry_var.set(False)
        self.drag_idx = None
        self._drag_start_world = None
        self._drag_start_points = []
        self._initial_fix_segment_index = int(fix_segment_index) if fix_segment_index is not None else None
        self.mossgummi_segment_index = int(mossgummi_segment_index) if mossgummi_segment_index is not None else None
        self.mossgummi_position_mm = float(mossgummi_position_mm) if mossgummi_position_mm is not None else None
        self.scan_mossgummi_points = [(float(x), float(y)) for (x, y) in (scan_mossgummi_points or [])]
        self.scan_kante_points = [(float(x), float(y)) for (x, y) in (scan_kante_points or [])]
        self._set_fix_segment_index(fix_segment_index)
        self._recompute_bounds()
        self._redraw()

    def _set_fix_segment_index(self, fix_segment_index: int | None) -> None:
        self.fix_segment_index = None
        self._fixed_node_y = {}
        if fix_segment_index is None:
            return
        try:
            idx = int(fix_segment_index)
        except Exception:
            return
        if idx < 0 or idx >= len(self.open_points) - 1:
            return
        self.fix_segment_index = idx
        self._fixed_node_y = {
            idx: float(self.open_points[idx][1]),
            idx + 1: float(self.open_points[idx + 1][1]),
        }

    def _is_fix_node(self, idx: int) -> bool:
        return int(idx) in self._fixed_node_y

    def _rigid_node_indices(self) -> set[int]:
        n = len(self.open_points)
        return {
            i
            for i in (0, 1, 2, n - 3, n - 2, n - 1)
            if 0 <= i < n
        }

    def _rigid_segment_indices(self) -> set[int]:
        n_seg = max(0, len(self.open_points) - 1)
        return {
            i
            for i in (0, 1, n_seg - 2, n_seg - 1)
            if 0 <= i < n_seg
        }

    def _capture_rigid_node_positions(self) -> None:
        self._rigid_node_xy = {
            idx: (float(self.open_points[idx][0]), float(self.open_points[idx][1]))
            for idx in self._rigid_node_indices()
        }

    def _is_rigid_node(self, idx: int) -> bool:
        return int(idx) in self._rigid_node_indices()

    def _is_rigid_segment(self, seg_idx: int) -> bool:
        return int(seg_idx) in self._rigid_segment_indices()

    def _mirror_node_index(self, idx: int) -> int | None:
        if not self.open_points:
            return None
        mirror_idx = len(self.open_points) - 1 - int(idx)
        return int(mirror_idx) if 0 <= mirror_idx < len(self.open_points) else None

    def _mirror_segment_index(self, seg_idx: int) -> int | None:
        if len(self.open_points) < 2:
            return None
        mirror_idx = len(self.open_points) - 2 - int(seg_idx)
        return int(mirror_idx) if 0 <= mirror_idx < len(self.open_points) - 1 else None

    def _would_touch_rigid_node(self, idx: int) -> bool:
        if self._is_rigid_node(idx):
            return True
        if self.symmetry_var.get():
            mirror_idx = self._mirror_node_index(idx)
            return mirror_idx is not None and self._is_rigid_node(mirror_idx)
        return False

    def _would_touch_rigid_segment(self, seg_idx: int) -> bool:
        if self._is_rigid_segment(seg_idx):
            return True
        if self.symmetry_var.get():
            mirror_idx = self._mirror_segment_index(seg_idx)
            return mirror_idx is not None and self._is_rigid_segment(mirror_idx)
        return False

    def _fix_node_y(self, idx: int, fallback_y: float) -> float:
        return float(self._fixed_node_y.get(int(idx), fallback_y))

    def _apply_fixed_y_constraints(self) -> None:
        if not self._fixed_node_y:
            return
        for idx, y in list(self._fixed_node_y.items()):
            if 0 <= idx < len(self.open_points):
                x, _old_y = self.open_points[idx]
                self.open_points[idx] = (float(x), float(y))

    def _apply_rigid_node_constraints(self) -> None:
        for idx, xy in list(self._rigid_node_xy.items()):
            if self.symmetry_var.get() and idx >= max(0, len(self.open_points) - 3):
                continue
            if 0 <= idx < len(self.open_points):
                self.open_points[idx] = (float(xy[0]), float(xy[1]))

    def _shift_rigid_tracking_for_insert(self, insert_pos: int) -> None:
        self._rigid_node_xy = {
            idx + 1 if idx >= insert_pos else idx: xy
            for idx, xy in self._rigid_node_xy.items()
        }

    def _shift_rigid_tracking_for_delete(self, delete_indices: set[int]) -> None:
        shifted: dict[int, tuple[float, float]] = {}
        for idx, xy in self._rigid_node_xy.items():
            if idx in delete_indices:
                continue
            shift = sum(1 for del_idx in delete_indices if del_idx < idx)
            shifted[idx - shift] = xy
        self._rigid_node_xy = shifted

    def _shift_fix_tracking_for_insert(self, insert_pos: int, new_point: tuple[float, float]) -> None:
        if self.fix_segment_index is None:
            return
        old_seg = int(self.fix_segment_index)
        old_fixed = dict(self._fixed_node_y)
        if insert_pos <= old_seg:
            self.fix_segment_index = old_seg + 1
        elif insert_pos == old_seg + 1:
            self.fix_segment_index = old_seg

        shifted: dict[int, float] = {}
        for idx, y in old_fixed.items():
            shifted[idx + 1 if idx >= insert_pos else idx] = float(y)
        if insert_pos == old_seg + 1:
            shifted[insert_pos] = float(new_point[1])
        self._fixed_node_y = shifted

    def _shift_fix_tracking_for_delete(self, delete_indices: set[int]) -> bool:
        if self.fix_segment_index is None:
            return True
        if any(idx in self._fixed_node_y for idx in delete_indices):
            self.status_var.set("Fixsegment-Endknoten koennen nicht geloescht werden.")
            return False

        old_seg = int(self.fix_segment_index)
        deleted_before = sum(1 for idx in delete_indices if idx <= old_seg)
        self.fix_segment_index = old_seg - deleted_before
        shifted: dict[int, float] = {}
        for idx, y in self._fixed_node_y.items():
            shift = sum(1 for del_idx in delete_indices if del_idx < idx)
            shifted[idx - shift] = float(y)
        self._fixed_node_y = shifted
        if self.fix_segment_index < 0 or self.fix_segment_index >= len(self.open_points) - len(delete_indices) - 1:
            self.fix_segment_index = None
            self._fixed_node_y = {}
        return True

    def _on_destroy(self, event) -> None:
        if event is None or event.widget is not self.window:
            return
        if self.close_callback is not None:
            try:
                self.close_callback()
            except Exception:
                pass

    def _recompute_bounds(self) -> None:
        if not self.closed_points:
            self.closed_points = self._compute_closed_preview_points(self.open_points)
        all_pts = (
            list(self.frame_points)
            + list(self.closed_points)
            + list(self.fem_closed_points)
            + list(self._reference_open_points)
            + list(self.open_points)
            + [p for rect in self._mossgummi_rectangles_for_editor() for p in rect]
            + self._projected_scan_marker_points()
        )
        if not all_pts:
            self._bounds = (-100.0, 100.0, -100.0, 100.0)
            return
        xs = [float(p[0]) for p in all_pts] + [float(self.axis_x)]
        ys = [float(p[1]) for p in all_pts]
        min_x = min(xs)
        max_x = max(xs)
        min_y = min(ys)
        max_y = max(ys)
        span_x = max(1e-6, max_x - min_x)
        span_y = max(1e-6, max_y - min_y)
        margin = max(2.0, 0.12 * max(span_x, span_y))
        self._bounds = (
            min_x - margin,
            max_x + margin,
            min_y - margin,
            max_y + margin,
        )

    def _update_transform(self) -> None:
        self.canvas.update_idletasks()
        cw = max(80, int(self.canvas.winfo_width()))
        ch = max(80, int(self.canvas.winfo_height()))
        min_x, max_x, min_y, max_y = self._bounds
        span_x = max(1e-9, max_x - min_x)
        span_y = max(1e-9, max_y - min_y)
        sx = max(1e-9, (cw - 2 * self.pad_px) / span_x)
        sy = max(1e-9, (ch - 2 * self.pad_px) / span_y)
        scale = min(sx, sy)
        draw_w = span_x * scale
        draw_h = span_y * scale
        off_x = (cw - draw_w) / 2.0
        off_y = (ch - draw_h) / 2.0
        self._transform = (scale, off_x, off_y, float(ch))

    def _world_to_canvas(self, p: tuple[float, float]) -> tuple[float, float]:
        min_x, _max_x, min_y, _max_y = self._bounds
        scale, off_x, off_y, ch = self._transform
        x = off_x + (float(p[0]) - min_x) * scale
        y = ch - (off_y + (float(p[1]) - min_y) * scale)
        return float(x), float(y)

    def _canvas_to_world(self, x: float, y: float) -> tuple[float, float]:
        min_x, _max_x, min_y, _max_y = self._bounds
        scale, off_x, off_y, ch = self._transform
        if scale <= 0.0:
            return 0.0, 0.0
        wx = min_x + (float(x) - off_x) / scale
        wy = min_y + ((ch - float(y)) - off_y) / scale
        return float(wx), float(wy)

    def _compute_closed_preview_points(self, open_points: list[tuple[float, float]]) -> list[tuple[float, float]]:
        if not open_points:
            return []
        try:
            closed = _reconstruct_closed_polygon_with_lock_from_open(open_points)
            return [(float(x), float(y)) for (x, y) in (closed or [])]
        except Exception:
            return []

    def _draw_polyline(
        self,
        points: list[tuple[float, float]],
        color: str,
        width: float,
        close: bool = False,
        dash=None,
        tag: str | None = None,
    ) -> None:
        if len(points) < 2:
            return
        draw_pts = list(points)
        if close:
            draw_pts.append(draw_pts[0])
        coords: list[float] = []
        for p in draw_pts:
            cx, cy = self._world_to_canvas(p)
            coords.extend([cx, cy])
        tags = (tag,) if tag else ()
        self.canvas.create_line(*coords, fill=color, width=width, dash=dash, tags=tags)

    def _mossgummi_rectangles_for_editor(self) -> list[list[tuple[float, float]]]:
        if not self.open_points or self.mossgummi_segment_index is None:
            return []
        markers = _compute_mossgummi_s_markers(
            self.open_points,
            self.mossgummi_segment_index,
            position_mm=self.mossgummi_position_mm,
        )
        markers = [m for m in markers if not bool(m.get("extra_fixpoint"))]
        if not markers:
            return []
        try:
            closed = _reconstruct_closed_polygon_with_lock_from_open(self.open_points)
        except Exception:
            closed = None
        centroid_src = closed if closed and len(closed) >= 3 else self.open_points
        try:
            centroid = (
                float(np.mean([p[0] for p in centroid_src])),
                float(np.mean([p[1] for p in centroid_src])),
            )
        except Exception:
            return []
        return _mossgummi_rectangles_from_markers_on_polyline(
            self.open_points,
            markers,
            centroid=centroid,
            rect_width_mm=3.0,
            rect_length_mm=MOSSGUMMI_RECT_LENGTH_MM,
            closed_contour=False,
        )

    def _draw_mossgummi_rectangles_for_editor(self) -> None:
        rects = self._mossgummi_rectangles_for_editor()
        if not rects:
            return
        for rect in rects:
            if not rect or len(rect) < 4:
                continue
            loop = list(rect) + [rect[0]]
            coords: list[float] = []
            for p in loop:
                cx, cy = self._world_to_canvas(p)
                coords.extend([cx, cy])
            self.canvas.create_polygon(
                *coords,
                fill="#bbdefb",
                outline="#0d47a1",
                width=1.2,
                tags=("mossgummi_marker",),
            )

    def _projected_scan_marker_points(self) -> list[tuple[float, float]]:
        if not self.frame_points:
            return []
        projected: list[tuple[float, float]] = []
        for points in (self.scan_mossgummi_points, self.scan_kante_points):
            try:
                projected.extend(_project_points_to_frame_contour(points or [], self.frame_points))
            except Exception:
                continue
        return [(float(x), float(y)) for x, y in projected]

    def _draw_scan_marker_points_for_editor(self) -> None:
        if not self.frame_points:
            return

        def _draw(points: list[tuple[float, float]], color: str, marker: str, tag: str) -> None:
            try:
                projected = _project_points_to_frame_contour(points or [], self.frame_points)
            except Exception:
                projected = []
            if not projected:
                return
            for p in projected:
                cx, cy = self._world_to_canvas((float(p[0]), float(p[1])))
                if marker == "square":
                    r = 4.0
                    self.canvas.create_rectangle(
                        cx - r, cy - r, cx + r, cy + r,
                        fill=color, outline="#ffffff", width=1.0, tags=(tag, "scan_marker"),
                    )
                else:
                    r = 4.2
                    self.canvas.create_oval(
                        cx - r, cy - r, cx + r, cy + r,
                        fill=color, outline="#ffffff", width=1.0, tags=(tag, "scan_marker"),
                    )

        _draw(self.scan_mossgummi_points, "#0d47a1", "circle", "scan_mossgummi_marker")
        _draw(self.scan_kante_points, "#ff7f0e", "square", "scan_kante_marker")

    def _redraw(self, _event=None) -> None:
        if not self.is_alive():
            return
        self._update_transform()
        self.canvas.delete("all")

        min_x, _max_x, min_y, max_y = self._bounds
        axis_top = self._world_to_canvas((self.axis_x, max_y))
        axis_bot = self._world_to_canvas((self.axis_x, min_y))
        self.canvas.create_line(
            axis_top[0],
            axis_top[1],
            axis_bot[0],
            axis_bot[1],
            fill="#777777",
            width=self.axis_line_width,
            dash=(6, 4),
        )

        self._draw_polyline(
            self.frame_points,
            color="#1976d2",
            width=self.frame_line_width,
            close=True,
            tag="frame_polyline",
        )
        has_fem_closed = bool(self.fem_closed_points and len(self.fem_closed_points) >= 3)
        if self.closed_points and len(self.closed_points) >= 3 and not has_fem_closed:
            self._draw_polyline(
                self.closed_points,
                color="#2e7d32",
                width=self.closed_line_width,
                close=True,
                dash=(5, 3),
                tag="closed_polyline",
            )
        if self._reference_open_points and len(self._reference_open_points) >= 2:
            self._draw_polyline(
                self._reference_open_points,
                color="#c62828",
                width=self.reference_line_width,
                close=False,
                dash=(5, 3),
                tag="open_reference_polyline",
            )
        if has_fem_closed:
            self._draw_polyline(
                self.fem_closed_points,
                color="#d32f2f",
                width=self.closed_line_width,
                close=True,
                dash=(7, 4),
                tag="fem_closed_polyline",
            )
        # Offene Kontur explizit sichtbar halten (Halo + rote Linie).
        self._draw_polyline(
            self.open_points,
            color="#ffffff",
            width=self.open_halo_line_width,
            close=False,
            tag="open_polyline_halo",
        )
        self._draw_polyline(
            self.open_points,
            color="#d32f2f",
            width=self.open_line_width,
            close=False,
            tag="open_polyline",
        )
        self._draw_mossgummi_rectangles_for_editor()
        self._draw_scan_marker_points_for_editor()

        self._segment_canvas_positions = []
        for i in range(max(0, len(self.open_points) - 1)):
            self._segment_canvas_positions.append(
                (
                    self._world_to_canvas(self.open_points[i]),
                    self._world_to_canvas(self.open_points[i + 1]),
                )
            )

        self._node_canvas_positions = []
        for idx, p in enumerate(self.open_points):
            cx, cy = self._world_to_canvas(p)
            self._node_canvas_positions.append((cx, cy))
            is_active = idx == self.drag_idx
            is_rigid = self._is_rigid_node(idx)
            fill = "#9e9e9e" if is_rigid else ("#ffb300" if is_active else "#ef5350")
            outline = "#111111" if (self._is_fix_node(idx) or is_rigid) else ("#5d4037" if is_active else "#7f0000")
            r = self.node_radius_px
            self.canvas.create_oval(
                cx - r, cy - r, cx + r, cy + r,
                fill=fill, outline=outline, width=1.2,
                tags=("node_marker",),
            )
            if self.show_indices_var.get():
                self.canvas.create_text(
                    cx + 10,
                    cy - 10,
                    text=f"K{idx + 1}",
                    fill="#222222",
                    font=("Helvetica", 8),
                    tags=("node_label",),
                )
        # Sichere Zeichenreihenfolge: offene Linie und Knoten immer oben.
        self.canvas.tag_raise("open_polyline_halo")
        self.canvas.tag_raise("open_polyline")
        self.canvas.tag_raise("mossgummi_marker")
        self.canvas.tag_raise("scan_marker")
        self.canvas.tag_raise("node_marker")
        self.canvas.tag_raise("node_label")

    def _nearest_node_index(self, cx: float, cy: float, max_dist_px: float = 12.0) -> int | None:
        if not self._node_canvas_positions:
            return None
        best_idx = None
        best_d2 = float("inf")
        for i, (nx, ny) in enumerate(self._node_canvas_positions):
            d2 = (float(cx) - nx) ** 2 + (float(cy) - ny) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_idx = i
        if best_idx is None:
            return None
        if best_d2 > float(max_dist_px) ** 2:
            return None
        return int(best_idx)

    def _nearest_segment_hit(
        self,
        cx: float,
        cy: float,
        max_dist_px: float = 10.0,
    ) -> tuple[int, float] | None:
        if not self._segment_canvas_positions:
            return None

        best: tuple[int, float, float] | None = None
        px = float(cx)
        py = float(cy)
        for i, (a, b) in enumerate(self._segment_canvas_positions):
            ax, ay = a
            bx, by = b
            vx = bx - ax
            vy = by - ay
            ll2 = vx * vx + vy * vy
            if ll2 <= 1e-9:
                continue
            t = ((px - ax) * vx + (py - ay) * vy) / ll2
            t_clamped = max(0.0, min(1.0, float(t)))
            qx = ax + t_clamped * vx
            qy = ay + t_clamped * vy
            d2 = (px - qx) ** 2 + (py - qy) ** 2
            if best is None or d2 < best[2]:
                best = (int(i), float(t_clamped), float(d2))

        if best is None or best[2] > float(max_dist_px) ** 2:
            return None
        return best[0], best[1]

    def _insert_node_on_segment(self, seg_idx: int, t: float) -> int | None:
        if not self.open_points or len(self.open_points) < 2:
            return None
        if seg_idx < 0 or seg_idx >= len(self.open_points) - 1:
            return None
        if self._would_touch_rigid_segment(seg_idx):
            self.status_var.set("Die ersten und letzten zwei Segmente sind starr; dort kann kein Knoten eingefuegt werden.")
            return None

        # Avoid creating zero-length neighbour segments when the click is very close to an endpoint.
        t = max(0.02, min(0.98, float(t)))
        a = self.open_points[seg_idx]
        b = self.open_points[seg_idx + 1]
        new_point = (
            float(a[0] + (b[0] - a[0]) * t),
            float(a[1] + (b[1] - a[1]) * t),
        )

        if not self.symmetry_var.get():
            insert_pos = seg_idx + 1
            self.open_points.insert(insert_pos, new_point)
            self._shift_fix_tracking_for_insert(insert_pos, new_point)
            self._shift_rigid_tracking_for_insert(insert_pos)
            return insert_pos

        mirror_seg_idx = len(self.open_points) - 2 - seg_idx
        if mirror_seg_idx == seg_idx:
            insert_pos = seg_idx + 1
            y_val = self._fix_node_y(seg_idx, new_point[1]) if seg_idx == self.fix_segment_index else new_point[1]
            axis_point = (float(self.axis_x), float(y_val))
            self.open_points.insert(insert_pos, axis_point)
            self._shift_fix_tracking_for_insert(insert_pos, axis_point)
            self._shift_rigid_tracking_for_insert(insert_pos)
            return insert_pos

        if seg_idx == self.fix_segment_index:
            new_point = (float(new_point[0]), self._fix_node_y(seg_idx, new_point[1]))
        mirror_point = (
            float(2.0 * self.axis_x - new_point[0]),
            float(new_point[1]),
        )
        new_insert_pos = seg_idx + 1
        mirror_insert_pos = mirror_seg_idx + 1
        inserts = [
            (new_insert_pos, new_point),
            (mirror_insert_pos, mirror_point),
        ]
        for pos, point in sorted(inserts, key=lambda item: item[0], reverse=True):
            self.open_points.insert(pos, point)
            self._shift_fix_tracking_for_insert(pos, point)
            self._shift_rigid_tracking_for_insert(pos)

        target = new_point
        best_idx = None
        best_d2 = float("inf")
        for i, p in enumerate(self.open_points):
            d2 = (float(p[0]) - target[0]) ** 2 + (float(p[1]) - target[1]) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_idx = i
        return int(best_idx) if best_idx is not None else None

    def _on_insert_press(self, event):
        if self._nearest_node_index(event.x, event.y, max_dist_px=8.0) is not None:
            self.drag_idx = None
            self.status_var.set("Zum Einfuegen bitte zwischen zwei Knoten auf das rote Segment klicken.")
            self._redraw()
            return "break"

        hit = self._nearest_segment_hit(event.x, event.y)
        if hit is None:
            self.drag_idx = None
            self.status_var.set("Kein Segment getroffen. Bitte direkt auf ein rotes Segment klicken.")
            self._redraw()
            return "break"

        seg_idx, t = hit
        if self._would_touch_rigid_segment(seg_idx):
            self.drag_idx = None
            self.status_var.set("Die ersten und letzten zwei Segmente sind starr; dort kann kein Knoten eingefuegt werden.")
            self._redraw()
            return "break"

        inserted_idx = self._insert_node_on_segment(seg_idx, t)
        if inserted_idx is None:
            self.drag_idx = None
            self.status_var.set("Knoten konnte nicht eingefuegt werden.")
            self._redraw()
            return "break"

        self.drag_idx = inserted_idx
        if self.symmetry_var.get():
            self.status_var.set(
                f"Knoten K{inserted_idx + 1} eingefuegt; symmetrischer Gegenknoten wurde mit eingefuegt. Ziehen, dann loslassen."
            )
        else:
            self.status_var.set(f"Knoten K{inserted_idx + 1} eingefuegt. Ziehen, dann loslassen.")
        self._recompute_bounds()
        self._redraw()
        return "break"

    def _delete_node_at_index(self, idx: int) -> bool:
        if not self.open_points or len(self.open_points) <= 2:
            return False
        if self._would_touch_rigid_node(idx):
            self.status_var.set("Knoten der ersten oder letzten Dreiergruppe sind starr und koennen nicht geloescht werden.")
            return False
        if idx <= 0 or idx >= len(self.open_points) - 1:
            self.status_var.set("Endpunkte koennen nicht geloescht werden.")
            return False

        delete_indices = {int(idx)}
        if self.symmetry_var.get():
            mirror_idx = len(self.open_points) - 1 - int(idx)
            if self._is_rigid_node(mirror_idx):
                self.status_var.set("Der gekoppelte Knoten liegt in einer starren Endgruppe und kann nicht geloescht werden.")
                return False
            if mirror_idx <= 0 or mirror_idx >= len(self.open_points) - 1:
                self.status_var.set("Gekoppelter Endpunkt kann nicht geloescht werden.")
                return False
            delete_indices.add(int(mirror_idx))

        if len(self.open_points) - len(delete_indices) < 2:
            self.status_var.set("Knoten kann nicht geloescht werden: Kontur haette zu wenige Punkte.")
            return False
        if not self._shift_fix_tracking_for_delete(delete_indices):
            return False

        for del_idx in sorted(delete_indices, reverse=True):
            del self.open_points[del_idx]
        self._shift_rigid_tracking_for_delete(delete_indices)
        return True

    def _on_delete_press(self, event):
        idx = self._nearest_node_index(event.x, event.y)
        if idx is None:
            self.drag_idx = None
            self.status_var.set("Kein Knoten getroffen. Bitte direkt auf einen roten Punkt klicken.")
            self._redraw()
            return "break"

        deleted_count = 2 if self.symmetry_var.get() and idx != len(self.open_points) - 1 - idx else 1
        if not self._delete_node_at_index(idx):
            self.drag_idx = None
            self._redraw()
            return "break"

        self.drag_idx = None
        if deleted_count > 1:
            self.status_var.set("Knoten und symmetrischer Gegenknoten geloescht. Mit 'Uebernehmen' speichern.")
        else:
            self.status_var.set("Knoten geloescht. Mit 'Uebernehmen' speichern.")
        self._recompute_bounds()
        self._redraw()
        return "break"

    def _on_press(self, event) -> None:
        if bool(getattr(event, "state", 0) & 0x0001):
            self._on_delete_press(event)
            return
        if bool(getattr(event, "state", 0) & 0x0004):
            self._on_insert_press(event)
            return

        idx = self._nearest_node_index(event.x, event.y)
        if idx is None:
            self.drag_idx = None
            self.status_var.set(
                "Kein Knoten getroffen. Strg/Doppelklick fuegt ein, Shift/Rechtsklick loescht."
            )
            self._redraw()
            return
        self.drag_idx = idx
        self._drag_start_world = self._canvas_to_world(event.x, event.y)
        self._drag_start_points = list(self.open_points)
        if self._would_touch_rigid_node(idx):
            end_name = "erste" if idx <= 2 else "letzte"
            self.status_var.set(f"Knoten K{idx + 1} aktiv: Die {end_name} Dreiergruppe wird starr mitverschoben.")
        else:
            self.status_var.set(f"Knoten K{idx + 1} aktiv. Ziehen, dann loslassen.")
        self._redraw()

    def _drag_rigid_edge_group(self, idx: int, wx: float, wy: float) -> bool:
        if not self._drag_start_points or self._drag_start_world is None:
            return False
        n = len(self.open_points)
        if n < 3 or idx < 0 or idx >= n:
            return False
        start_group = [i for i in (0, 1, 2) if i < n]
        end_group = [i for i in (n - 3, n - 2, n - 1) if 0 <= i < n]
        if idx in start_group:
            group = start_group
        elif idx in end_group:
            group = end_group
        else:
            return False

        sx, sy = self._drag_start_points[idx]
        dx = float(wx) - float(sx)
        dy = float(wy) - float(sy)
        new_points = list(self._drag_start_points)
        for gi in group:
            gx, gy = self._drag_start_points[gi]
            new_points[gi] = (float(gx) + dx, float(gy) + dy)

        if self.symmetry_var.get():
            for gi in group:
                mirror_idx = len(new_points) - 1 - gi
                if 0 <= mirror_idx < len(new_points) and mirror_idx not in group:
                    mx, my = new_points[gi]
                    new_points[mirror_idx] = (float(2.0 * self.axis_x - mx), float(my))

        self.open_points = new_points
        self._apply_fixed_y_constraints()
        return True

    def _on_drag(self, event) -> None:
        if self.drag_idx is None:
            return
        if not self.open_points or self.drag_idx >= len(self.open_points):
            return
        wx, wy = self._canvas_to_world(event.x, event.y)
        if not (math.isfinite(wx) and math.isfinite(wy)):
            return

        idx = int(self.drag_idx)
        if self._would_touch_rigid_node(idx):
            self._drag_rigid_edge_group(idx, wx, wy)
            self._redraw()
            return
        if self._is_fix_node(idx):
            wy = self._fix_node_y(idx, wy)
        self.open_points[idx] = (float(wx), float(wy))

        if self.symmetry_var.get():
            mirror_idx = len(self.open_points) - 1 - idx
            if mirror_idx == idx:
                self.open_points[idx] = (float(self.axis_x), float(wy))
            elif 0 <= mirror_idx < len(self.open_points):
                mirror_y = self._fix_node_y(mirror_idx, wy) if self._is_fix_node(mirror_idx) else wy
                self.open_points[mirror_idx] = (float(2.0 * self.axis_x - wx), float(mirror_y))

        self._redraw()

    def _on_release(self, _event) -> None:
        if self.drag_idx is not None:
            self.status_var.set("Knoten verschoben. Mit 'Uebernehmen' in den Arbeitsstand schreiben.")
        self.drag_idx = None
        self._drag_start_world = None
        self._drag_start_points = []
        self._redraw()

    def _on_resize(self, _event) -> None:
        self._redraw()

    def _on_symmetry_toggle(self) -> None:
        if self.symmetry_var.get():
            self.open_points = _points_to_list(_enforce_open_symmetry_about_axis(self.open_points, self.axis_x))
            self._apply_rigid_node_constraints()
            self._apply_fixed_y_constraints()
        self._redraw()

    def _on_reset(self) -> None:
        self.open_points = list(self._initial_points)
        self._apply_rigid_node_constraints()
        self._set_fix_segment_index(self._initial_fix_segment_index)
        if self.symmetry_var.get():
            self.open_points = _points_to_list(_enforce_open_symmetry_about_axis(self.open_points, self.axis_x))
            self._apply_rigid_node_constraints()
            self._set_fix_segment_index(self._initial_fix_segment_index)
            self._apply_fixed_y_constraints()
        self.drag_idx = None
        self.status_var.set("Geometrie auf Startzustand im Editor zurueckgesetzt.")
        self._redraw()

    def _on_apply(self) -> None:
        if self._is_applying:
            return
        if not callable(self.apply_callback):
            self.status_var.set("Uebernahme nicht moeglich: Editor ist nicht mit dem Arbeitsstand verbunden.")
            return
        candidate = [(float(x), float(y)) for (x, y) in self.open_points]
        self._is_applying = True
        self.status_var.set("Uebernehme Knoten-Edit...")
        try:
            self.window.update_idletasks()
        except Exception:
            pass
        try:
            result = self.apply_callback(candidate)
        except Exception as e:
            self.status_var.set(f"Fehler beim Uebernehmen: {e}")
            self._is_applying = False
            return
        finally:
            self._is_applying = False

        if result is False:
            self.status_var.set("Uebernahme fehlgeschlagen. Details im Log.")
            return

        if isinstance(result, list) and result:
            try:
                # Referenz für die nächste Edit-Runde: Zustand vor dem letzten Übernehmen.
                self._reference_open_points = list(self._initial_points)
                self.open_points = [(float(p[0]), float(p[1])) for p in result]
                self._initial_points = list(self.open_points)
                self._capture_rigid_node_positions()
                self._initial_fix_segment_index = self.fix_segment_index
                self._set_fix_segment_index(self.fix_segment_index)
            except Exception:
                self._reference_open_points = list(self._initial_points)
                self._initial_points = list(self.open_points)
                self._capture_rigid_node_positions()
                self._initial_fix_segment_index = self.fix_segment_index
        else:
            self._reference_open_points = list(self._initial_points)
            self._initial_points = list(self.open_points)
            self._capture_rigid_node_positions()
            self._initial_fix_segment_index = self.fix_segment_index

        self._recompute_bounds()
        self.status_var.set("Knoten-Edit uebernommen.")
        self._redraw()


def _scale_meta_path(png_path: Path) -> Path:
    return png_path.with_suffix(".scale.json")


def _compute_mm_per_px_from_axes(ax, fig) -> float | None:
    try:
        fig.canvas.draw()
        bbox = ax.get_window_extent()
        w_px = max(1.0, float(bbox.width))
        h_px = max(1.0, float(bbox.height))
        x0, x1 = ax.get_xlim()
        y0, y1 = ax.get_ylim()
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        if dx <= 1e-9 or dy <= 1e-9:
            return None
        mm_per_px_x = dx / w_px
        mm_per_px_y = dy / h_px
        # Korrektur: bisher war der Maßstab ~2x zu groß
        return (mm_per_px_x + mm_per_px_y) * 0.25
    except Exception:
        return None


def _write_png_scale_meta(png_path: Path, mm_per_px: float, source: str | None = None):
    try:
        meta = {
            "mm_per_px": float(mm_per_px),
            "source": source or "axes",
            "scale_version": 2,
        }
        _scale_meta_path(png_path).write_text(json.dumps(meta, indent=2), encoding="utf-8")
    except Exception:
        pass


def _load_png_scale_meta(png_path: Path) -> float | None:
    try:
        meta_path = _scale_meta_path(png_path)
        if not meta_path.exists():
            return None
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        val = meta.get("mm_per_px")
        if val is None:
            return None
        version = int(meta.get("scale_version") or 1)
        if version < 2:
            return float(val) * 0.5
        return float(val)
    except Exception:
        return None


def _infer_related_mm_per_px(png_path: Path) -> float | None:
    """Fallback: versucht Maßstab aus naheliegenden/zusammengehörigen PNG-Metas zu übernehmen."""
    try:
        stem = png_path.stem
        candidates: list[Path] = []

        if stem.endswith("_closed_fit_measurement_plus_profile"):
            base = stem[: -len("_closed_fit_measurement_plus_profile")]
            candidates.append(png_path.with_name(f"{base}_closed_fit_measurements.png"))
            candidates.append(png_path.with_name(f"{base}_closed_fit_profile.png"))

        # Generischer Fallback: suche in gleicher Serie (gleicher Präfix vor bekannten Suffixen).
        known_suffixes = (
            "_closed_fit_measurement_plus_profile",
            "_closed_fit_measurements",
            "_closed_fit_profile",
            "_stacked_open_result",
            "_overlay_offen",
            "_deform",
            "_abwicklung_preview",
            "_symmetrieachsen",
            "_top5",
            "_overview",
        )
        series_prefix = stem
        for suf in known_suffixes:
            if stem.endswith(suf) and len(stem) > len(suf):
                series_prefix = stem[: -len(suf)]
                break
        if series_prefix:
            try:
                for p in png_path.parent.glob(f"{series_prefix}*.png"):
                    if p != png_path:
                        candidates.append(p)
            except Exception:
                pass

        seen: set[str] = set()
        for c in candidates:
            key = str(c.resolve()) if c.exists() else str(c)
            if key in seen:
                continue
            seen.add(key)
            mm = _load_png_scale_meta(c)
            if mm is not None:
                return float(mm)
    except Exception:
        return None
    return None


def _polygon_area(pts: list[tuple[float, float]]) -> float:
    if len(pts) < 3:
        return 0.0
    area = 0.0
    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        area += x0 * y1 - x1 * y0
    return 0.5 * area


def _point_in_closed_loop(point: tuple[float, float],
                          loop_pts: list[tuple[float, float]],
                          boundary_tol: float = 1e-6) -> bool:
    """Ray-casting point-in-polygon test. Boundary counts as inside."""
    if len(loop_pts) < 3:
        return False

    x, y = point
    inside = False
    for i in range(len(loop_pts) - 1):
        x0, y0 = loop_pts[i]
        x1, y1 = loop_pts[i + 1]

        dx = x1 - x0
        dy = y1 - y0
        seg_len2 = dx * dx + dy * dy
        if seg_len2 > 1e-12:
            t = ((x - x0) * dx + (y - y0) * dy) / seg_len2
            t = max(0.0, min(1.0, t))
            px = x0 + t * dx
            py = y0 + t * dy
            if math.hypot(x - px, y - py) <= boundary_tol:
                return True

        crosses = ((y0 > y) != (y1 > y))
        if not crosses:
            continue
        x_cross = x0 + (y - y0) * (x1 - x0) / (y1 - y0)
        if x_cross >= x:
            inside = not inside
    return inside


_contour_dxf_cache: dict[str, list[tuple[float, float]] | None] = {}


def _load_closed_contour_dxf(path: Path) -> list[tuple[float, float]] | None:
    cache_key = str(Path(path).resolve())
    if cache_key in _contour_dxf_cache:
        return _contour_dxf_cache[cache_key]
    if not EZDXF_AVAILABLE:
        _contour_dxf_cache[cache_key] = None
        return None
    try:
        doc = ezdxf.readfile(str(path))
    except Exception:
        _contour_dxf_cache[cache_key] = None
        return None
    msp = doc.modelspace()
    candidates: list[list[tuple[float, float]]] = []
    open_candidates: list[list[tuple[float, float]]] = []

    for e in msp.query("LWPOLYLINE"):
        pts = [(float(p[0]), float(p[1])) for p in e.get_points()]
        if len(pts) >= 2:
            if len(pts) >= 3 and (e.closed or pts[0] == pts[-1]):
                if pts[0] != pts[-1]:
                    pts = pts + [pts[0]]
                candidates.append(pts)
            else:
                open_candidates.append(pts)

    for e in msp.query("POLYLINE"):
        if e.is_2d_polyline:
            pts = [(float(v.dxf.location.x), float(v.dxf.location.y)) for v in e.vertices]
            if len(pts) >= 2:
                if len(pts) >= 3 and (e.is_closed or pts[0] == pts[-1]):
                    if pts[0] != pts[-1]:
                        pts = pts + [pts[0]]
                    candidates.append(pts)
                else:
                    open_candidates.append(pts)

    for e in msp.query("SPLINE"):
        try:
            approx = e.approximate(segments=200)
            pts = [(float(p[0]), float(p[1])) for p in approx]
            if len(pts) >= 3:
                if pts[0] != pts[-1]:
                    pts = pts + [pts[0]]
                candidates.append(pts)
        except Exception:
            continue

    if not candidates and open_candidates:
        # Fallback: längste offene Polyline
        def _len_poly(poly):
            total = 0.0
            for i in range(len(poly) - 1):
                dx = poly[i + 1][0] - poly[i][0]
                dy = poly[i + 1][1] - poly[i][1]
                total += math.hypot(dx, dy)
            return total
        result = max(open_candidates, key=_len_poly)
        _contour_dxf_cache[cache_key] = result
        return result

    if not candidates:
        _contour_dxf_cache[cache_key] = None
        return None

    areas = [abs(_polygon_area(c)) for c in candidates]
    best = candidates[int(np.argmax(areas))]
    _contour_dxf_cache[cache_key] = best
    return best


def _line_intersections_vertical(pts: list[tuple[float, float]], x: float, eps: float = 1e-9) -> list[float]:
    ys: list[float] = []
    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        dx = x1 - x0
        if abs(dx) < eps:
            if abs(x - x0) < eps:
                ys.extend([y0, y1])
            continue
        t = (x - x0) / dx
        if 0.0 <= t <= 1.0:
            y = y0 + t * (y1 - y0)
            ys.append(y)
    return ys


def _line_intersections_horizontal(pts: list[tuple[float, float]], y: float, eps: float = 1e-9) -> list[float]:
    xs: list[float] = []
    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        dy = y1 - y0
        if abs(dy) < eps:
            if abs(y - y0) < eps:
                xs.extend([x0, x1])
            continue
        t = (y - y0) / dy
        if 0.0 <= t <= 1.0:
            x = x0 + t * (x1 - x0)
            xs.append(x)
    return xs


def _sorted_unique_values(values: list[float], tol: float = 1e-6) -> list[float]:
    vals: list[float] = []
    for v in values or []:
        try:
            fv = float(v)
        except Exception:
            continue
        if math.isfinite(fv):
            vals.append(fv)
    if not vals:
        return []
    vals.sort()
    uniq: list[float] = [vals[0]]
    for v in vals[1:]:
        if abs(v - uniq[-1]) > tol:
            uniq.append(v)
    return uniq


def _longest_paired_interval(values_sorted: list[float]) -> tuple[float, float, float] | None:
    if len(values_sorted) < 2:
        return None
    best = None
    for i in range(0, len(values_sorted) - 1, 2):
        a = float(values_sorted[i])
        b = float(values_sorted[i + 1])
        if b < a:
            a, b = b, a
        span = b - a
        if span <= 1e-9:
            continue
        if best is None or span > best[2]:
            best = (a, b, span)
    return best


def _find_max_span_line_in_frame(
    frame_pts: list[tuple[float, float]],
    axis: str = "horizontal",
    samples: int = 420,
) -> dict | None:
    loop = _ensure_closed_loop(frame_pts or [])
    if len(loop) < 3:
        return None
    xs = [float(p[0]) for p in loop]
    ys = [float(p[1]) for p in loop]
    if not xs or not ys:
        return None
    x_min = min(xs)
    x_max = max(xs)
    y_min = min(ys)
    y_max = max(ys)
    if (x_max - x_min) <= 1e-9 or (y_max - y_min) <= 1e-9:
        return None

    best: dict | None = None
    n = max(25, int(samples))
    if axis == "vertical":
        probes = [float(v) for v in np.linspace(x_min, x_max, n)]
        probes.extend(xs)
        for x0 in probes:
            ys_i = _sorted_unique_values(_line_intersections_vertical(loop, x0))
            seg = _longest_paired_interval(ys_i)
            if seg is None:
                continue
            y0, y1, span = seg
            if best is None or span > float(best["span"]):
                best = {"axis": "vertical", "x": float(x0), "y0": float(y0), "y1": float(y1), "span": float(span)}
        if best is None:
            return {"axis": "vertical", "x": 0.5 * (x_min + x_max), "y0": y_min, "y1": y_max, "span": y_max - y_min}
        return best

    probes = [float(v) for v in np.linspace(y_min, y_max, n)]
    probes.extend(ys)
    for y0 in probes:
        xs_i = _sorted_unique_values(_line_intersections_horizontal(loop, y0))
        seg = _longest_paired_interval(xs_i)
        if seg is None:
            continue
        x0, x1, span = seg
        if best is None or span > float(best["span"]):
            best = {"axis": "horizontal", "y": float(y0), "x0": float(x0), "x1": float(x1), "span": float(span)}
    if best is None:
        return {"axis": "horizontal", "y": 0.5 * (y_min + y_max), "x0": x_min, "x1": x_max, "span": x_max - x_min}
    return best


def _compute_centerline_gaps(frame_pts: list[tuple[float, float]],
                             lock_pts: list[tuple[float, float]]) -> dict[str, float]:
    fx = [p[0] for p in frame_pts]
    fy = [p[1] for p in frame_pts]
    lx = [p[0] for p in lock_pts]
    ly = [p[1] for p in lock_pts]

    f_xmin, f_xmax = min(fx), max(fx)
    f_ymin, f_ymax = min(fy), max(fy)
    l_xmin, l_xmax = min(lx), max(lx)
    l_ymin, l_ymax = min(ly), max(ly)

    x_mid = 0.5 * (f_xmin + f_xmax)
    y_mid = 0.5 * (f_ymin + f_ymax)

    f_ys = _line_intersections_vertical(frame_pts, x_mid)
    l_ys = _line_intersections_vertical(lock_pts, x_mid)
    if len(f_ys) >= 2 and len(l_ys) >= 2:
        f_top, f_bottom = max(f_ys), min(f_ys)
        l_top, l_bottom = max(l_ys), min(l_ys)
    else:
        f_top, f_bottom = f_ymax, f_ymin
        l_top, l_bottom = l_ymax, l_ymin

    f_xs = _line_intersections_horizontal(frame_pts, y_mid)
    l_xs = _line_intersections_horizontal(lock_pts, y_mid)
    if len(f_xs) >= 2 and len(l_xs) >= 2:
        f_left, f_right = min(f_xs), max(f_xs)
        l_left, l_right = min(l_xs), max(l_xs)
    else:
        f_left, f_right = f_xmin, f_xmax
        l_left, l_right = l_xmin, l_xmax

    gaps = {
        "top": float(f_top - l_top),
        "bottom": float(l_bottom - f_bottom),
        "left": float(l_left - f_left),
        "right": float(f_right - l_right),
    }
    return gaps


def _segment_angle_to_y(dir_vec: tuple[float, float]) -> float:
    dx, dy = dir_vec
    if abs(dx) < 1e-12 and abs(dy) < 1e-12:
        return 0.0
    return math.degrees(math.atan2(dx, dy))


def _find_latest_frd(search_dir: Path) -> Path | None:
    try:
        frd_candidates = sorted(
            search_dir.rglob("*.frd"),
            key=lambda p: p.stat().st_mtime,
            reverse=True,
        )
        return frd_candidates[0] if frd_candidates else None
    except Exception:
        return None


def _load_deformed_boundary_from_frd(frd_path: Path) -> list[tuple[float, float]] | None:
    try:
        import meshio  # type: ignore
    except Exception:
        append_log("⚠️ meshio fehlt – FEM-Resultat kann nicht gelesen werden.\n")
        return None

    try:
        mesh = meshio.read(str(frd_path))
    except Exception:
        try:
            mesh = meshio.read(str(frd_path), file_format="calculix")
        except Exception:
            try:
                mesh = meshio.read(str(frd_path), file_format="frd")
            except Exception:
                inp_path = frd_path.with_suffix(".inp")
                if not inp_path.exists():
                    append_log("⚠️ FEM-Resultat konnte nicht gelesen werden.\n")
                    return None
                try:
                    mesh = meshio.read(str(inp_path))
                    append_log("ℹ️ FEM-Fallback: undeformiertes Mesh aus .inp.\n")
                except Exception:
                    try:
                        mesh = meshio.read(str(inp_path), file_format="abaqus")
                        append_log("ℹ️ FEM-Fallback: undeformiertes Mesh aus .inp (abaqus).\n")
                    except Exception:
                        append_log("⚠️ FEM-Resultat konnte nicht gelesen werden.\n")
                        return None

    disp = None
    for key, arr in getattr(mesh, "point_data", {}).items():
        k = key.lower()
        if "disp" in k or k == "u" or k.startswith("u"):
            disp = arr
            break

    if disp is None:
        frd_disp = _read_frd_displacements(frd_path)
        if frd_disp:
            disp = _map_frd_disp_to_mesh(mesh, frd_disp)

    mesh_pts_xy = mesh.points[:, :2]
    pts = np.asarray(mesh_pts_xy, dtype=float)
    if disp is not None:
        disp_xy = disp[:, :2] if disp.shape[1] >= 2 else disp
        pts = pts + disp_xy

    tri = _extract_surface_tris_from_mesh(mesh)
    if tri is None:
        append_log("⚠️ Keine auswertbaren Flaechenelemente im FEM-Resultat.\n")
        return None

    edge_counts: dict[tuple[int, int], int] = {}
    for a, b, c in tri:
        for u, v in ((a, b), (b, c), (c, a)):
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

    loops: list[list[int]] = []
    visited: set[int] = set()
    for start in adj.keys():
        if start in visited:
            continue
        loop = [start]
        prev = None
        cur = start
        visited.add(start)
        for _ in range(len(adj) + 5):
            nbrs = adj.get(cur, [])
            if not nbrs:
                break
            if prev is None:
                nxt = nbrs[0]
            else:
                if len(nbrs) == 1:
                    nxt = nbrs[0]
                else:
                    nxt = nbrs[0] if nbrs[0] != prev else nbrs[1]
            if nxt == start:
                loop.append(start)
                break
            loop.append(nxt)
            if nxt in visited:
                break
            visited.add(nxt)
            prev, cur = cur, nxt
        loops.append(loop)

    best_pts = None
    best_area = -1.0
    for loop in loops:
        pts_loop = [tuple(pts[i]) for i in loop]
        if len(pts_loop) < 3:
            continue
        area = abs(_polygon_area(pts_loop))
        if area > best_area:
            best_area = area
            best_pts = pts_loop

    if best_pts and best_pts[0] != best_pts[-1]:
        best_pts = list(best_pts) + [best_pts[0]]
    return best_pts


def _write_closed_dxf_from_frd(out_path: Path, frd_path: Path) -> Path | None:
    if not EZDXF_AVAILABLE:
        append_log("⚠️ Closed-DXF: ezdxf fehlt.\n")
        return None
    if frd_path is None or not frd_path.exists():
        append_log("⚠️ Closed-DXF: FRD fehlt.\n")
        return None
    closed_pts = _load_deformed_boundary_from_frd(frd_path)
    if not closed_pts:
        append_log("⚠️ Closed-DXF: Geschlossene Kontur fehlt.\n")
        return None
    if closed_pts[0] != closed_pts[-1]:
        closed_pts = list(closed_pts) + [closed_pts[0]]
    out_path.parent.mkdir(parents=True, exist_ok=True)
    doc = ezdxf.new(setup=True)
    msp = doc.modelspace()
    if "CLOSED" not in doc.layers:
        doc.layers.new("CLOSED", dxfattribs={"color": 3})
    msp.add_lwpolyline(closed_pts, dxfattribs={"layer": "CLOSED"}, close=True)
    doc.saveas(out_path)
    return out_path


def _ensure_closed_loop(pts: list[tuple[float, float]]) -> list[tuple[float, float]]:
    if not pts:
        return []
    if pts[0] == pts[-1]:
        return list(pts)
    return list(pts) + [pts[0]]


def _iter_closed_edges(pts: list[tuple[float, float]]):
    if len(pts) < 2:
        return
    if pts[0] == pts[-1]:
        for i in range(len(pts) - 1):
            yield pts[i], pts[i + 1]
    else:
        for i in range(len(pts)):
            yield pts[i], pts[(i + 1) % len(pts)]


def _write_frame_closed_dxf(out_path: Path,
                            frame_pts: list[tuple[float, float]],
                            closed_pts: list[tuple[float, float]]) -> Path | None:
    if not EZDXF_AVAILABLE:
        append_log("⚠️ Analyse-DXF: ezdxf fehlt.\n")
        return None
    if not frame_pts or not closed_pts:
        append_log("⚠️ Analyse-DXF: FRAME/CLOSED Kontur fehlt.\n")
        return None
    frame_loop = _ensure_closed_loop(frame_pts)
    closed_loop = _ensure_closed_loop(closed_pts)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    doc = ezdxf.new(setup=True)
    msp = doc.modelspace()
    for name, color in [("FRAME", 7), ("CLOSED", 3)]:
        if name not in doc.layers:
            doc.layers.new(name, dxfattribs={"color": color})
    msp.add_lwpolyline(frame_loop, dxfattribs={"layer": "FRAME"}, close=True)
    msp.add_lwpolyline(closed_loop, dxfattribs={"layer": "CLOSED"}, close=True)
    doc.saveas(out_path)
    return out_path


def _write_closed_points_dxf(out_path: Path,
                             closed_pts: list[tuple[float, float]]) -> Path | None:
    if not EZDXF_AVAILABLE:
        append_log("⚠️ Closed-DXF: ezdxf fehlt.\n")
        return None
    closed_loop = _ensure_closed_loop(closed_pts)
    if len(closed_loop) < 4:
        append_log("⚠️ Closed-DXF: Geschlossene Kontur fehlt.\n")
        return None
    out_path.parent.mkdir(parents=True, exist_ok=True)
    doc = ezdxf.new(setup=True)
    msp = doc.modelspace()
    if "CLOSED" not in doc.layers:
        doc.layers.new("CLOSED", dxfattribs={"color": 3})
    msp.add_lwpolyline(closed_loop, dxfattribs={"layer": "CLOSED"}, close=True)
    doc.saveas(out_path)
    return out_path


def _normalize_polyline_points(points, close: bool = False) -> list[tuple[float, float]]:
    pts: list[tuple[float, float]] = []
    if points is None:
        return pts
    for p in points:
        if p is None:
            continue
        try:
            x = float(p[0])
            y = float(p[1])
            if not (math.isfinite(x) and math.isfinite(y)):
                continue
            pts.append((x, y))
        except Exception:
            continue
    if close and len(pts) >= 2 and pts[0] != pts[-1]:
        pts.append(pts[0])
    return pts


def _iter_polyline_edges(points: list[tuple[float, float]], close: bool):
    if len(points) < 2:
        return
    for i in range(len(points) - 1):
        yield points[i], points[i + 1]
    if close and points[0] != points[-1]:
        yield points[-1], points[0]


def _write_polygonfirst_combo_dxf(out_path: Path,
                                  frame_pts,
                                  open_pts,
                                  bent_pts,
                                  bent_layer: str = "LOCK_BENT") -> Path | None:
    if not EZDXF_AVAILABLE:
        append_log("⚠️ Kombi-DXF: ezdxf fehlt.\n")
        return None
    frame_loop = _normalize_polyline_points(frame_pts, close=True)
    open_line = _normalize_polyline_points(open_pts, close=False)
    bent_line = _normalize_polyline_points(bent_pts, close=False)
    if not frame_loop and not open_line and not bent_line:
        append_log("⚠️ Kombi-DXF: Keine Geometrie für Export.\n")
        return None

    out_path.parent.mkdir(parents=True, exist_ok=True)
    doc = ezdxf.new(setup=True)
    msp = doc.modelspace()
    for name, color in [("FRAME", 7), ("LOCK_OPEN", 1), (bent_layer, 3)]:
        if name not in doc.layers:
            doc.layers.new(name, dxfattribs={"color": color})
    if frame_loop:
        msp.add_lwpolyline(frame_loop, dxfattribs={"layer": "FRAME"}, close=True)
    if open_line:
        msp.add_lwpolyline(open_line, dxfattribs={"layer": "LOCK_OPEN"}, close=False)
    if bent_line:
        msp.add_lwpolyline(bent_line, dxfattribs={"layer": bent_layer}, close=False)
    doc.saveas(out_path)
    return out_path


def _build_step_edge_compound(points, close: bool):
    if not CADQUERY_AVAILABLE:
        return None
    pts = _normalize_polyline_points(points, close=False)
    if len(pts) < 2:
        return None
    edges = []
    for a, b in _iter_polyline_edges(pts, close=close):
        seg_len = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg_len < 1e-6:
            continue
        edge = cq.Edge.makeLine(
            cq.Vector(float(a[0]), float(a[1]), 0.0),
            cq.Vector(float(b[0]), float(b[1]), 0.0),
        )
        edges.append(edge)
    if not edges:
        return None
    return cq.Compound.makeCompound(edges)


def _write_polygonfirst_combo_step(out_path: Path,
                                   frame_pts,
                                   open_pts,
                                   bent_pts) -> Path | None:
    if not CADQUERY_AVAILABLE:
        append_log("⚠️ Kombi-STEP: cadquery fehlt.\n")
        return None
    try:
        shapes = []
        frame_shape = _build_step_edge_compound(frame_pts, close=True)
        open_shape = _build_step_edge_compound(open_pts, close=False)
        bent_shape = _build_step_edge_compound(bent_pts, close=False)
        if frame_shape is not None:
            shapes.append(frame_shape)
        if open_shape is not None:
            shapes.append(open_shape)
        if bent_shape is not None:
            shapes.append(bent_shape)
        if not shapes:
            append_log("⚠️ Kombi-STEP: Keine Geometrie für Export.\n")
            return None

        comp = cq.Compound.makeCompound(shapes)

        out_path.parent.mkdir(parents=True, exist_ok=True)
        cq.exporters.export(comp, str(out_path))
        return out_path
    except Exception as e:
        append_log(f"⚠️ Kombi-STEP fehlgeschlagen: {e}\n")
        return None


def _export_polygonfirst_fem_combo_files(stem: str,
                                         frame_pts,
                                         open_pts,
                                         fem_bent_pts) -> tuple[Path | None, Path | None]:
    COMBINED_OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    dxf_out = COMBINED_OUTPUT_DIR / f"{stem}_rahmen_offen_femgebogen.dxf"
    step_out = COMBINED_OUTPUT_DIR / f"{stem}_rahmen_offen_femgebogen.step"
    combo_dxf = _write_polygonfirst_combo_dxf(
        dxf_out, frame_pts, open_pts, fem_bent_pts, bent_layer="LOCK_FEM_BENT"
    )
    combo_step = _write_polygonfirst_combo_step(step_out, frame_pts, open_pts, fem_bent_pts)
    return combo_dxf, combo_step


def _export_polygonfirst_beam_combo_files(stem: str,
                                          frame_pts,
                                          open_pts,
                                          beam_pts) -> tuple[Path | None, Path | None]:
    COMBINED_OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    dxf_out = COMBINED_OUTPUT_DIR / f"{stem}_rahmen_offen_beamgeschlossen.dxf"
    step_out = COMBINED_OUTPUT_DIR / f"{stem}_rahmen_offen_beamgeschlossen.step"
    combo_dxf = _write_polygonfirst_combo_dxf(
        dxf_out, frame_pts, open_pts, beam_pts, bent_layer="LOCK_BEAM_CLOSED"
    )
    combo_step = _write_polygonfirst_combo_step(step_out, frame_pts, open_pts, beam_pts)
    return combo_dxf, combo_step


def _compute_laser_segment_info(points, preferred_segment_index: int | None = None) -> dict | None:
    pts = np.asarray(points, dtype=float)
    if pts.ndim != 2 or pts.shape[0] < 2:
        return None
    diffs = np.diff(pts, axis=0)
    seg_lens = np.linalg.norm(diffs, axis=1)
    if seg_lens.size == 0:
        return None
    n_seg = int(seg_lens.size)
    excluded: set[int] = set()
    if ENFORCE_OPEN_SYMMETRY:
        for i in range(min(LASER_EXCLUDE_EDGE_SEGMENTS, n_seg)):
            excluded.add(i)
            excluded.add(n_seg - 1 - i)
        if n_seg % 2 == 1:
            excluded.add(n_seg // 2)
        else:
            excluded.add((n_seg // 2) - 1)
            excluded.add(n_seg // 2)

    candidates = [i for i in range(n_seg) if i not in excluded and seg_lens[i] > 1e-9]
    if not candidates:
        return None

    selected_idx = None
    if preferred_segment_index is not None:
        try:
            cand_idx = int(preferred_segment_index) - 1
        except Exception:
            cand_idx = -1
        if cand_idx in candidates:
            selected_idx = cand_idx
    if selected_idx is None:
        selected_idx = max(candidates, key=lambda i: float(seg_lens[i]))

    l_sel = float(seg_lens[selected_idx])
    if l_sel <= 1e-9:
        return None
    cum = np.concatenate(([0.0], np.cumsum(seg_lens)))
    total = float(cum[-1])
    s_start = float(cum[selected_idx])
    s_mid = s_start + 0.5 * l_sel
    pa = pts[selected_idx]
    pb = pts[selected_idx + 1]
    p_mid = 0.5 * (pa + pb)
    return {
        "segment_index": selected_idx + 1,
        "segment_length_mm": l_sel,
        "default_position_mm": 0.5 * l_sel,
        "segment_start_mm": s_start,
        "cumulative_before_mm": s_start,
        "midpoint_mm": s_mid,
        "total_mm": total,
        "segments_total": n_seg,
        "segment_points": [
            (float(pa[0]), float(pa[1])),
            (float(pb[0]), float(pb[1])),
        ],
        "midpoint_point": (float(p_mid[0]), float(p_mid[1])),
        "allowed_indices": [int(i) + 1 for i in candidates],
        "excluded_indices": sorted(int(i) + 1 for i in excluded if 0 <= i < n_seg),
        "selection_source": "manual" if preferred_segment_index == (selected_idx + 1) else "auto",
    }


def _default_laser_position_mm(seg_info: dict | None) -> float:
    try:
        seg_len = float((seg_info or {}).get("segment_length_mm", 0.0))
    except Exception:
        seg_len = 0.0
    if seg_len > 1e-9:
        return 0.5 * seg_len
    return float(LASER_POSITION_DEFAULT_MM)


def _compute_segment_position_info(points, segment_index: int | None) -> dict | None:
    pts = np.asarray(points, dtype=float)
    if pts.ndim != 2 or pts.shape[0] < 2 or segment_index is None:
        return None
    try:
        idx = int(segment_index) - 1
    except Exception:
        return None
    if idx < 0 or idx >= pts.shape[0] - 1:
        return None
    pa = pts[idx]
    pb = pts[idx + 1]
    seg_len = float(np.linalg.norm(pb - pa))
    if seg_len <= 1e-9:
        return None
    diffs = np.diff(pts, axis=0)
    seg_lens = np.linalg.norm(diffs, axis=1)
    cum = np.concatenate(([0.0], np.cumsum(seg_lens)))
    return {
        "segment_index": int(idx + 1),
        "segment_length_mm": float(seg_len),
        "segment_start_mm": float(cum[idx]),
        "cumulative_before_mm": float(cum[idx]),
        "total_mm": float(cum[-1]),
        "segment_points": [(float(pa[0]), float(pa[1])), (float(pb[0]), float(pb[1]))],
    }


def _default_mossgummi_position_mm(seg_info: dict | None) -> float:
    return float(MOSSGUMMI_POSITION_DEFAULT_MM)


def _default_mossgummi_segment_index(points: list[tuple[float, float]] | np.ndarray) -> int | None:
    _pts, _cum, seg_lens, _total = _polyline_length_profile(points, close=False)
    if len(seg_lens) == 0:
        return None
    half_limit = int(math.floor(len(seg_lens) / 2.0))
    preferred = [
        (i + 1, float(seg_lens[i]))
        for i in range(2, max(2, half_limit - 1))
        if float(seg_lens[i]) > 1e-9
    ]
    if preferred:
        return max(preferred, key=lambda item: item[1])[0]
    fallback = [
        (i + 1, float(seg_lens[i]))
        for i in range(0, max(0, int(math.ceil(len(seg_lens) / 2.0))))
        if float(seg_lens[i]) > 1e-9
    ]
    return max(fallback, key=lambda item: item[1])[0] if fallback else None


def _normalize_feature_entries(
    points,
    entries,
    *,
    mossgummi: bool = False,
) -> list[dict]:
    normalized: list[dict] = []
    for raw in list(entries or [])[:2]:
        if not isinstance(raw, dict):
            continue
        try:
            segment_index = int(raw.get("segment_index"))
        except Exception:
            continue
        seg_info = _compute_segment_position_info(points, segment_index)
        if seg_info is None:
            continue
        position = raw.get("position_mm")
        if mossgummi:
            position = _clamp_mossgummi_position_mm(position, seg_info)
        else:
            position = _clamp_laser_position_mm(position, seg_info)
        normalized.append(
            {
                "segment_index": int(seg_info["segment_index"]),
                "position_mm": float(position),
            }
        )
    return normalized


def _state_laser_entries(state=None) -> list[dict]:
    st = state if state is not None else polygonfirst_state
    if st is None:
        return []
    entries = _normalize_feature_entries(
        getattr(st, "open_pts", []),
        getattr(st, "laser_entries", None),
    )
    if entries:
        return entries
    segment_index = getattr(st, "laser_segment_index", None)
    if segment_index is None:
        return []
    return _normalize_feature_entries(
        getattr(st, "open_pts", []),
        [{"segment_index": segment_index, "position_mm": getattr(st, "laser_position_mm", 0.0)}],
    )


def _state_mossgummi_entries(state=None) -> list[dict]:
    st = state if state is not None else polygonfirst_state
    if st is None:
        return []
    entries = _normalize_feature_entries(
        getattr(st, "open_pts", []),
        getattr(st, "mossgummi_entries", None),
        mossgummi=True,
    )
    if entries:
        return entries
    segment_index = getattr(st, "mossgummi_segment_index", None)
    if segment_index is None:
        return []
    return _normalize_feature_entries(
        getattr(st, "open_pts", []),
        [{"segment_index": segment_index, "position_mm": getattr(st, "mossgummi_position_mm", 0.0)}],
        mossgummi=True,
    )


def _sync_legacy_feature_fields(state) -> None:
    laser_entries = _state_laser_entries(state)
    state.laser_entries = list(laser_entries)
    if laser_entries:
        state.laser_segment_index = int(laser_entries[0]["segment_index"])
        state.laser_position_mm = float(laser_entries[0]["position_mm"])
    else:
        state.laser_segment_index = None
        state.laser_position_mm = 0.0

    moss_entries = _state_mossgummi_entries(state)
    state.mossgummi_entries = list(moss_entries)
    if moss_entries:
        state.mossgummi_segment_index = int(moss_entries[0]["segment_index"])
        state.mossgummi_position_mm = float(moss_entries[0]["position_mm"])
    else:
        state.mossgummi_segment_index = None
        state.mossgummi_position_mm = 0.0


def _clamp_position_mm(value, seg_info: dict | None, default_mm: float) -> float:
    try:
        v = float(value)
    except Exception:
        v = default_mm
    if not math.isfinite(v):
        v = default_mm
    try:
        seg_len = float((seg_info or {}).get("segment_length_mm", 0.0))
    except Exception:
        seg_len = 0.0
    if seg_len > 1e-9:
        return float(max(0.0, min(seg_len, v)))
    return float(max(0.0, v))


def _clamp_laser_position_mm(value, seg_info: dict | None) -> float:
    return _clamp_position_mm(value, seg_info, _default_laser_position_mm(seg_info))


def _clamp_mossgummi_position_mm(value, seg_info: dict | None) -> float:
    try:
        v = float(value)
    except Exception:
        v = _default_mossgummi_position_mm(seg_info)
    if not math.isfinite(v):
        v = _default_mossgummi_position_mm(seg_info)
    try:
        seg_len = float((seg_info or {}).get("segment_length_mm", 0.0))
    except Exception:
        seg_len = 0.0
    if seg_len > 1e-9:
        max_start = max(0.0, seg_len - float(MOSSGUMMI_RECT_LENGTH_MM))
        return float(max(0.0, min(max_start, v)))
    return float(max(0.0, v))


def _compute_longest_segment_midpoint(points) -> dict | None:
    return _compute_laser_segment_info(points, preferred_segment_index=None)


def _rewrite_laser_to_longest_segment_midpoint(open_dxf: Path,
                                               txt_path: Path,
                                               preferred_segment_index: int | None = None,
                                               laser_position_mm: float | None = None,
                                               laser_entries: list[dict] | None = None,
                                               montageart_override: str | None = None) -> dict | None:
    if not txt_path or not txt_path.exists():
        return None
    if not EZDXF_AVAILABLE:
        append_log("⚠️ Laser-Update: ezdxf fehlt.\n")
        return None
    try:
        doc = ezdxf.readfile(str(open_dxf))
        poly = np.asarray(fertig.get_longest_polyline(doc), dtype=float)
        if poly.ndim != 2 or poly.shape[0] < 2:
            return None
        if np.allclose(poly[0], poly[-1]):
            poly = poly[:-1]

        seg_info = _compute_laser_segment_info(poly, preferred_segment_index=preferred_segment_index)
        if seg_info is None:
            append_log("⚠️ Laser-Update: Kein erlaubtes Segment gefunden (Mitte/erste2/letzte2 ausgeschlossen).\n")
            return None

        txt_data = fertig.read_fertigungs_txt(str(txt_path))
        laengen = [float(v) for v in (txt_data.get("laengen") or [])]
        if not laengen:
            return None

        total_txt = float(laengen[-1])
        total_geom = float(seg_info["total_mm"])
        if total_txt <= 1e-9 or total_geom <= 1e-9:
            return None

        scale = total_txt / total_geom
        normalized_entries = _normalize_feature_entries(poly, laser_entries)
        if not ENFORCE_OPEN_SYMMETRY and normalized_entries:
            laser_positions_txt: list[float] = []
            for item in normalized_entries[:2]:
                item_info = _compute_segment_position_info(poly, int(item["segment_index"]))
                if item_info is None:
                    continue
                d_geom = float(item_info["cumulative_before_mm"]) + float(item["position_mm"])
                laser_positions_txt.append(max(0.0, min(total_txt, d_geom * scale)))
            if not laser_positions_txt:
                return None
            d_pos_txt = float(laser_positions_txt[0])
            d_pos_geom = d_pos_txt / scale
            pos_on_segment_mm = float(normalized_entries[0]["position_mm"])
            laser_laengen = laser_positions_txt + [total_txt]
        else:
            pos_on_segment_mm = _clamp_laser_position_mm(laser_position_mm, seg_info)
            d_pos_geom = float(seg_info["cumulative_before_mm"]) + float(pos_on_segment_mm)
            d_pos_txt = d_pos_geom * scale
            d_pos_txt = max(0.0, min(total_txt, d_pos_txt))
            laser_laengen = [d_pos_txt, total_txt - d_pos_txt, total_txt]
        laser_laengen = [float(v) for v in sorted(laser_laengen)]

        montageart_value = _normalize_montageart(
            montageart_override if montageart_override is not None else txt_data.get("montageart")
        )
        fertig.write_fertigungs_txt(
            str(txt_path),
            laser_laengen=laser_laengen,
            laengen=laengen,
            winkel=[float(v) for v in (txt_data.get("winkel") or [])],
            montageart=montageart_value,
            alternative=str(txt_data.get("alternative") or "nein"),
            symmetrie=str(txt_data.get("symmetrie") or "nein"),
        )

        return {
            "segment_index": int(seg_info["segment_index"]),
            "segment_length_mm": float(seg_info["segment_length_mm"]),
            "midpoint_geom_mm": float(seg_info["midpoint_mm"]),
            "midpoint_txt_mm": float(d_pos_txt),
            "position_mm": float(pos_on_segment_mm),
            "position_geom_mm": float(d_pos_geom),
            "position_txt_mm": float(d_pos_txt),
            "total_txt_mm": float(total_txt),
            "laser_values_mm": laser_laengen,
            "segments_total": int(seg_info.get("segments_total", 0)),
            "allowed_indices": list(seg_info.get("allowed_indices", [])),
            "excluded_indices": list(seg_info.get("excluded_indices", [])),
            "selection_source": str(seg_info.get("selection_source") or "auto"),
            "montageart": montageart_value,
        }
    except Exception as e:
        append_log(f"⚠️ Laser-Update fehlgeschlagen: {e}\n")
        return None


def _override_montageart_in_fertigungs_txt(txt_path: Path, montageart_value: str) -> bool:
    if txt_path is None or not txt_path.exists():
        return False
    try:
        data = fertig.read_fertigungs_txt(str(txt_path))
        laengen = [float(v) for v in (data.get("laengen") or [])]
        if not laengen:
            return False
        laser = [float(v) for v in (data.get("laser") or [])]
        if not laser:
            total = float(laengen[-1])
            laser = [total]
        fertig.write_fertigungs_txt(
            str(txt_path),
            laser_laengen=laser,
            laengen=laengen,
            winkel=[float(v) for v in (data.get("winkel") or [])],
            montageart=_normalize_montageart(montageart_value),
            alternative=str(data.get("alternative") or "nein"),
            symmetrie=str(data.get("symmetrie") or "nein"),
        )
        return True
    except Exception as e:
        append_log(f"⚠️ Montageart-Update fehlgeschlagen: {e}\n")
        return False


def _collect_orthogonal_gap_samples_segment_to_frame(seg_a, seg_b, frame_pts, samples_per_seg: int = 21):
    vx = seg_b[0] - seg_a[0]
    vy = seg_b[1] - seg_a[1]
    v_len = math.hypot(vx, vy)
    if v_len < 1e-9:
        return []
    frame_poly = _ensure_closed_loop(list(frame_pts))
    samples: list[dict] = []
    for i in range(max(2, samples_per_seg)):
        tseg = i / max(1, samples_per_seg - 1)
        p = (seg_a[0] + tseg * vx, seg_a[1] + tseg * vy)
        best_pt, best = _nearest_point_on_polyline(p, frame_poly)
        mode = "nearest"
        if best_pt is None:
            continue
        samples.append({
            "p": (float(p[0]), float(p[1])),
            "q": (float(best_pt[0]), float(best_pt[1])),
            "d": float(best),
            "mode": mode,
        })
    return samples


def _segment_gap_minmax_to_frame(
    seg_a: tuple[float, float],
    seg_b: tuple[float, float],
    frame_pts: list[tuple[float, float]],
    samples_per_seg: int = 21,
) -> tuple[float, float] | None:
    samples = _collect_orthogonal_gap_samples_segment_to_frame(seg_a, seg_b, frame_pts, samples_per_seg=samples_per_seg)
    dvals = [float(s["d"]) for s in samples if math.isfinite(float(s.get("d", float("inf"))))]
    if not dvals:
        return None
    return float(min(dvals)), float(max(dvals))


def _build_segment_gap_table_rows(
    polyline_pts: list[tuple[float, float]] | np.ndarray,
    frame_pts: list[tuple[float, float]],
    label_prefix: str = "S",
) -> list[dict]:
    pts = _normalize_polyline_points(polyline_pts, close=False)
    if len(pts) < 2:
        return []
    rows: list[dict] = []
    for i in range(len(pts) - 1):
        stat = _segment_gap_minmax_to_frame(pts[i], pts[i + 1], frame_pts, samples_per_seg=21)
        if stat is None:
            continue
        dmin, dmax = stat
        rows.append(
            {
                "label": f"{label_prefix}{i + 1}",
                "min_mm": float(dmin),
                "max_mm": float(dmax),
            }
        )
    return rows


def _build_moss_rect_gap_table_rows(
    rects: list[list[tuple[float, float]]],
    frame_pts: list[tuple[float, float]],
    label_prefix: str = "G",
) -> list[dict]:
    if not rects:
        return []
    rows: list[dict] = []
    for i, rect in enumerate(rects, start=1):
        if rect is None or len(rect) < 4:
            continue
        loop = list(rect) + [rect[0]]
        dvals: list[float] = []
        for j in range(len(loop) - 1):
            samples = _collect_orthogonal_gap_samples_segment_to_frame(loop[j], loop[j + 1], frame_pts, samples_per_seg=9)
            dvals.extend(float(s["d"]) for s in samples if math.isfinite(float(s.get("d", float("inf")))))
        if not dvals:
            continue
        rows.append(
            {
                "label": f"{label_prefix}{i}",
                "min_mm": float(min(dvals)),
                "max_mm": float(max(dvals)),
            }
        )
    return rows


def _collect_gap_measurement_samples_polyline(
    polyline_pts: list[tuple[float, float]] | np.ndarray,
    frame_pts: list[tuple[float, float]],
    samples_per_seg: int = 11,
) -> list[dict]:
    pts = _normalize_polyline_points(polyline_pts, close=False)
    if len(pts) < 2:
        return []
    out: list[dict] = []
    for i in range(len(pts) - 1):
        out.extend(
            _collect_orthogonal_gap_samples_segment_to_frame(
                pts[i],
                pts[i + 1],
                frame_pts,
                samples_per_seg=samples_per_seg,
            )
        )
    return [s for s in out if math.isfinite(float(s.get("d", float("inf"))))]


def _build_spaced_s_positions_from_starts(
    total_mm: float,
    start_s_values_mm: list[float] | tuple[float, ...] | None,
    spacing_mm: float = 10.0,
    dedupe_tol_mm: float = 0.2,
) -> list[float]:
    total = float(total_mm)
    step = max(1e-6, float(spacing_mm))
    if total <= 1e-9:
        return []
    starts_raw = list(start_s_values_mm or [])
    starts: list[float] = []
    for v in starts_raw:
        try:
            sv = float(v)
        except Exception:
            continue
        if not math.isfinite(sv):
            continue
        starts.append(max(0.0, min(total, sv)))
    if not starts:
        starts = [0.0]

    s_vals: list[float] = []
    for s0 in starts:
        k_min = int(math.floor((0.0 - s0) / step))
        k_max = int(math.ceil((total - s0) / step))
        for k in range(k_min, k_max + 1):
            s = s0 + k * step
            if -1e-9 <= s <= total + 1e-9:
                s_vals.append(max(0.0, min(total, s)))

    if not s_vals:
        return []
    s_vals.sort()
    out = [s_vals[0]]
    tol = max(1e-9, float(dedupe_tol_mm))
    for s in s_vals[1:]:
        if abs(s - out[-1]) > tol:
            out.append(s)
    return out


def _merge_s_ranges(ranges_mm: list[tuple[float, float]]) -> list[tuple[float, float]]:
    if not ranges_mm:
        return []
    norm: list[tuple[float, float]] = []
    for a, b in ranges_mm:
        try:
            x0 = float(a)
            x1 = float(b)
        except Exception:
            continue
        if not (math.isfinite(x0) and math.isfinite(x1)):
            continue
        if x1 < x0:
            x0, x1 = x1, x0
        norm.append((x0, x1))
    if not norm:
        return []
    norm.sort(key=lambda t: t[0])
    merged: list[tuple[float, float]] = [norm[0]]
    for a, b in norm[1:]:
        m0, m1 = merged[-1]
        if a <= m1 + 1e-6:
            merged[-1] = (m0, max(m1, b))
        else:
            merged.append((a, b))
    return merged


def _build_moss_exclusion_ranges_on_target_polyline(
    source_open_points: list[tuple[float, float]] | np.ndarray,
    target_polyline_pts: list[tuple[float, float]] | np.ndarray,
    segment_index: int | None,
    position_mm: float | None = None,
    strip_length_mm: float = MOSSGUMMI_RECT_LENGTH_MM,
) -> list[tuple[float, float]]:
    markers = _compute_mossgummi_s_markers(source_open_points, segment_index, position_mm=position_mm)
    if not markers:
        return []
    _, _, _, total_t = _polyline_length_profile(target_polyline_pts, close=False)
    if total_t <= 1e-9:
        return []
    half_len = max(0.0, float(strip_length_mm)) * 0.5
    ranges: list[tuple[float, float]] = []
    for m in markers:
        try:
            s_rel = float(m.get("s_rel", float("nan")))
        except Exception:
            continue
        if not math.isfinite(s_rel):
            continue
        s_center = max(0.0, min(total_t, s_rel * total_t))
        ranges.append((max(0.0, s_center - half_len), min(total_t, s_center + half_len)))
    return _merge_s_ranges(ranges)


def _collect_gap_measurement_samples_polyline_spaced(
    polyline_pts: list[tuple[float, float]] | np.ndarray,
    frame_pts: list[tuple[float, float]],
    spacing_mm: float = 10.0,
    start_s_values_mm: list[float] | tuple[float, ...] | None = None,
    exclude_ranges_mm: list[tuple[float, float]] | None = None,
) -> list[dict]:
    pts, _, _, total = _polyline_length_profile(polyline_pts, close=False)
    frame_poly = _ensure_closed_loop(list(frame_pts))
    if len(pts) < 2 or total <= 1e-9 or len(frame_poly) < 2:
        return []

    s_positions = _build_spaced_s_positions_from_starts(
        total,
        start_s_values_mm=start_s_values_mm,
        spacing_mm=spacing_mm,
        dedupe_tol_mm=0.2,
    )
    if not s_positions:
        return []
    excl = _merge_s_ranges(list(exclude_ranges_mm or []))
    out: list[dict] = []
    for s in s_positions:
        if any((a - 1e-6) <= s <= (b + 1e-6) for a, b in excl):
            continue
        sampled = _sample_polyline_at_s(pts, s, close=False)
        if sampled is None:
            continue
        p = sampled.get("anchor")
        if p is None:
            continue
        q, d = _nearest_point_on_polyline(p, frame_poly)
        if q is None:
            continue
        try:
            d_mm = float(d)
        except Exception:
            continue
        if not math.isfinite(d_mm):
            continue
        out.append(
            {
                "p": (float(p[0]), float(p[1])),
                "q": (float(q[0]), float(q[1])),
                "d": d_mm,
                "mode": "spaced_s",
                "s": float(s),
            }
        )
    return out


def _collect_gap_measurement_samples_rects(
    rects: list[list[tuple[float, float]]],
    frame_pts: list[tuple[float, float]],
    samples_per_seg: int = 9,
) -> list[dict]:
    if not rects:
        return []
    out: list[dict] = []
    for rect in rects:
        if rect is None or len(rect) < 4:
            continue
        loop = list(rect) + [rect[0]]
        for i in range(len(loop) - 1):
            out.extend(
                _collect_orthogonal_gap_samples_segment_to_frame(
                    loop[i],
                    loop[i + 1],
                    frame_pts,
                    samples_per_seg=samples_per_seg,
                )
            )
    return [s for s in out if math.isfinite(float(s.get("d", float("inf"))))]


def _draw_gap_measurement_lines_fem(
    ax,
    samples: list[dict],
    ok_min_mm: float = 0.5,
    ok_max_mm: float = 3.5,
    max_lines: int = 520,
) -> dict:
    if not samples:
        return {"total": 0, "ok": 0, "bad": 0}
    try:
        from matplotlib.collections import LineCollection
    except Exception:
        return {"total": 0, "ok": 0, "bad": 0}

    finite = [s for s in samples if math.isfinite(float(s.get("d", float("inf"))))]
    if not finite:
        return {"total": 0, "ok": 0, "bad": 0}

    stride = max(1, int(math.ceil(len(finite) / max(1, int(max_lines)))))
    seg_ok: list[list[tuple[float, float]]] = []
    seg_bad: list[list[tuple[float, float]]] = []
    c_ok = 0
    c_bad = 0
    for s in finite[::stride]:
        p = s.get("p")
        q = s.get("q")
        if p is None or q is None:
            continue
        try:
            d = float(s.get("d", float("inf")))
            seg = [
                (float(p[0]), float(p[1])),
                (float(q[0]), float(q[1])),
            ]
        except Exception:
            continue
        if ok_min_mm <= d <= ok_max_mm:
            seg_ok.append(seg)
            c_ok += 1
        else:
            seg_bad.append(seg)
            c_bad += 1

    if seg_ok:
        ax.add_collection(
            LineCollection(
                seg_ok,
                colors="#2ca02c",
                linewidths=0.11,
                alpha=0.85,
                antialiased=False,
                label=f"Abstand ok ({ok_min_mm:.1f}-{ok_max_mm:.1f} mm)",
            )
        )
    if seg_bad:
        ax.add_collection(
            LineCollection(
                seg_bad,
                colors="#d62728",
                linewidths=0.11,
                alpha=0.85,
                antialiased=False,
                label=f"Abstand ausserhalb ({ok_min_mm:.1f}-{ok_max_mm:.1f} mm)",
            )
        )
    return {"total": int(c_ok + c_bad), "ok": int(c_ok), "bad": int(c_bad)}


def _write_closed_fit_measurements_png(out_path: Path,
                                       frame_pts: list[tuple[float, float]],
                                       closed_pts: list[tuple[float, float]],
                                       measurements: list[dict],
                                       used_measurements: list[dict] | None = None,
                                       markers: dict | None = None) -> Path | None:
    if not MATPLOTLIB_AVAILABLE:
        return None
    try:
        frame_loop = _ensure_closed_loop(frame_pts)
        closed_loop = _ensure_closed_loop(closed_pts)
        draw_src = used_measurements if used_measurements else measurements
        finite = [m for m in draw_src if math.isfinite(float(m.get("d", float("inf"))))]

        fig, ax = plt.subplots(figsize=(8, 8))
        fx = [p[0] for p in frame_loop]
        fy = [p[1] for p in frame_loop]
        cx = [p[0] for p in closed_loop]
        cy = [p[1] for p in closed_loop]
        ax.plot(fx, fy, color="#1f77b4", linewidth=1.3, label="Rahmen")
        ax.plot(cx, cy, color="#d62728", linewidth=1.3, label="Schloss (geschlossen)")

        max_lines = 350
        stride = max(1, int(math.ceil(len(finite) / max_lines))) if finite else 1
        for m in finite[::stride]:
            p = m["p"]
            q = m["q"]
            ax.plot([p[0], q[0]], [p[1], q[1]], color="#7f7f7f", linewidth=0.6, alpha=0.6)

        if finite:
            m_min = min(finite, key=lambda s: float(s["d"]))
            m_max = max(finite, key=lambda s: float(s["d"]))
            for m, col, lbl in [
                (m_min, "#2ca02c", f"min {float(m_min['d']):.2f}mm"),
                (m_max, "#ff7f0e", f"max {float(m_max['d']):.2f}mm"),
            ]:
                p = m["p"]
                q = m["q"]
                ax.plot([p[0], q[0]], [p[1], q[1]], color=col, linewidth=2.0, label=lbl)
                ax.scatter([p[0], q[0]], [p[1], q[1]], c=col, s=10)

        if markers:
            pivot_p = markers.get("pivot_p")
            left_end_p = markers.get("left_end_p")
            right_end_p = markers.get("right_end_p")
            if pivot_p:
                ax.scatter([pivot_p[0]], [pivot_p[1]], c="#000000", s=20, marker="x", label="Pivot")
            if left_end_p:
                ax.scatter([left_end_p[0]], [left_end_p[1]], c="#9467bd", s=20, marker="o", label="Profil-Ende L")
            if right_end_p:
                ax.scatter([right_end_p[0]], [right_end_p[1]], c="#8c564b", s=20, marker="o", label="Profil-Ende R")

        ax.set_aspect("equal", adjustable="box")
        ax.grid(True, alpha=0.2)
        ax.set_title("Abstandsmessung FRAME ↔ CLOSED")
        ax.legend(loc="best", fontsize=8)
        fig.tight_layout()

        out_path.parent.mkdir(parents=True, exist_ok=True)
        _save_fig_supersampled(fig, ax, out_path, dpi=220, scale=1, source="closed_fit_measurements")
        plt.close(fig)
        return out_path
    except Exception:
        return None


def _distance_point_to_frame_with_segment_normal(p, seg_a, seg_b, frame_pts):
    _ = (seg_a, seg_b)  # Signatur bleibt kompatibel; Betrag weiter ueber nearest.
    frame_loop = _ensure_closed_loop(list(frame_pts))
    q, d = _nearest_point_on_polyline(p, frame_loop)
    if q is None:
        return float("inf"), None, "nearest_invalid"

    d = float(d)
    if d <= 1e-9:
        return 0.0, q, "signed_nearest_boundary"

    inside = _point_in_closed_loop((float(p[0]), float(p[1])), frame_loop, boundary_tol=max(1e-6, d * 1e-6))
    if inside:
        return -d, q, "signed_nearest_inside"
    return d, q, "signed_nearest_outside"


def _load_frd_meta(frd_path: Path) -> dict:
    try:
        meta_path = Path(str(frd_path.with_suffix("")) + "_meta.json")
        if not meta_path.exists():
            return {}
        return json.loads(meta_path.read_text(encoding="utf-8"))
    except Exception:
        return {}


def _sample_closed_profile_with_gaps(closed_loop, frame_loop, step_mm: float = 0.4):
    pts = _ensure_closed_loop(list(closed_loop))
    frame = _ensure_closed_loop(list(frame_loop))
    if len(pts) < 3 or len(frame) < 3:
        return []
    samples: list[dict] = []
    s0 = 0.0
    step = max(0.2, float(step_mm))
    for i in range(len(pts) - 1):
        a = pts[i]
        b = pts[i + 1]
        seg_len = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg_len < 1e-9:
            continue
        n = max(2, int(math.ceil(seg_len / step)))
        for j in range(n):
            t = j / n
            p = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
            d, q, mode = _distance_point_to_frame_with_segment_normal(p, a, b, frame)
            samples.append({
                "p": (float(p[0]), float(p[1])),
                "q": (float(q[0]), float(q[1])) if q is not None else None,
                "d": float(d),
                "mode": mode,
                "s": float(s0 + t * seg_len),
            })
        s0 += seg_len
    return samples


def _nearest_sample_index(samples: list[dict], target_xy: tuple[float, float]) -> int:
    tx, ty = target_xy
    best_i = 0
    best_d2 = float("inf")
    for i, s in enumerate(samples):
        px, py = s["p"]
        d2 = (px - tx) ** 2 + (py - ty) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_i = i
    return best_i


def _nearest_sample_index_side(samples: list[dict], target_xy: tuple[float, float], side_sign: int, axis_x: float, tol: float = 0.5) -> int:
    tx, ty = target_xy
    best_i = -1
    best_d2 = float("inf")
    for i, s in enumerate(samples):
        x, y = s["p"]
        if side_sign < 0 and x > axis_x + tol:
            continue
        if side_sign > 0 and x < axis_x - tol:
            continue
        d2 = (x - tx) ** 2 + (y - ty) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_i = i
    if best_i >= 0:
        return best_i
    return _nearest_sample_index(samples, target_xy)


def _build_profile_path(samples: list[dict], idx_start: int, idx_end: int, forward: bool):
    n = len(samples)
    if n == 0:
        return [], 0.0
    if idx_start == idx_end:
        return [idx_start], 0.0
    idxs = [idx_start]
    cur = idx_start
    total = 0.0
    for _ in range(n + 2):
        nxt = (cur + 1) % n if forward else (cur - 1 + n) % n
        p0 = samples[cur]["p"]
        p1 = samples[nxt]["p"]
        total += math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        idxs.append(nxt)
        cur = nxt
        if cur == idx_end:
            break
    return idxs, total


def _path_side_penalty(samples: list[dict], idxs: list[int], side_sign: int, axis_x: float, tol: float = 0.5):
    penalty = 0.0
    bad = 0
    if len(idxs) >= 2:
        x0 = float(samples[idxs[0]]["p"][0])
        x1 = float(samples[idxs[1]]["p"][0])
        dx0 = x1 - x0
        wrong_start = (side_sign < 0 and dx0 > 0.0) or (side_sign > 0 and dx0 < 0.0)
        if wrong_start:
            bad += 1
            penalty += abs(dx0) + 10.0
    for i in idxs[1:]:
        x = float(samples[i]["p"][0])
        if side_sign < 0:
            v = max(0.0, x - (axis_x + tol))
        else:
            v = max(0.0, (axis_x - tol) - x)
        if v > 0.0:
            bad += 1
            penalty += v
    return penalty, bad


def _choose_side_path(samples: list[dict], idx_pivot: int, idx_target: int, side_sign: int, axis_x: float):
    f_idx, f_len = _build_profile_path(samples, idx_pivot, idx_target, forward=True)
    b_idx, b_len = _build_profile_path(samples, idx_pivot, idx_target, forward=False)
    f_pen, f_bad = _path_side_penalty(samples, f_idx, side_sign, axis_x)
    b_pen, b_bad = _path_side_penalty(samples, b_idx, side_sign, axis_x)
    score_f = (f_bad, f_pen, f_len)
    score_b = (b_bad, b_pen, b_len)
    return (f_idx, f_len) if score_f <= score_b else (b_idx, b_len)


def _candidate_target_indices(samples: list[dict], target_xy: tuple[float, float], side_sign: int, axis_x: float, tol: float = 0.5, near_radius: float = 4.0, top_k: int = 120) -> list[int]:
    tx, ty = target_xy
    cand: list[tuple[float, int]] = []
    for i, s in enumerate(samples):
        x, y = s["p"]
        if side_sign < 0 and x > axis_x + tol:
            continue
        if side_sign > 0 and x < axis_x - tol:
            continue
        d = math.hypot(x - tx, y - ty)
        cand.append((d, i))
    if not cand:
        for i, s in enumerate(samples):
            x, y = s["p"]
            d = math.hypot(x - tx, y - ty)
            cand.append((d, i))
    cand.sort(key=lambda t: t[0])
    near = [i for d, i in cand if d <= near_radius]
    if near:
        return near[:top_k]
    return [i for _, i in cand[:top_k]]


def _path_length_from_indices(samples: list[dict], idxs: list[int]) -> float:
    if len(idxs) < 2:
        return 0.0
    total = 0.0
    for i in range(1, len(idxs)):
        p0 = samples[idxs[i - 1]]["p"]
        p1 = samples[idxs[i]]["p"]
        total += math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    return total


def _truncate_path_at_target_tolerance(samples: list[dict], path_idx: list[int], target_xy: tuple[float, float], tol_mm: float = 1.0) -> list[int]:
    if len(path_idx) < 2:
        return path_idx
    tx, ty = target_xy
    tol = max(0.05, float(tol_mm))
    for k in range(1, len(path_idx)):
        x, y = samples[path_idx[k]]["p"]
        if math.hypot(x - tx, y - ty) <= tol:
            return path_idx[:k + 1]
    return path_idx


def _select_best_side_path_to_target(samples: list[dict], idx_pivot: int, target_xy: tuple[float, float], side_sign: int, axis_x: float, target_tol_mm: float = 1.0):
    cands = _candidate_target_indices(samples, target_xy, side_sign, axis_x)
    pivot_xy = samples[idx_pivot]["p"]
    direct = math.hypot(target_xy[0] - pivot_xy[0], target_xy[1] - pivot_xy[1])
    max_len_expected = max(45.0, direct * 3.2 + 20.0)
    best = None
    for idx_t in cands:
        path_idx, path_len = _choose_side_path(samples, idx_pivot, idx_t, side_sign, axis_x)
        if len(path_idx) < 2:
            continue
        path_idx = _truncate_path_at_target_tolerance(samples, path_idx, target_xy, tol_mm=target_tol_mm)
        path_len = _path_length_from_indices(samples, path_idx)
        pen, bad = _path_side_penalty(samples, path_idx, side_sign, axis_x)
        px, py = samples[path_idx[-1]]["p"]
        reach = math.hypot(px - target_xy[0], py - target_xy[1])
        over = max(0.0, path_len - max_len_expected)
        score = (reach > target_tol_mm, reach, over > 0.0, over, bad, pen, path_len)
        if best is None or score < best[0]:
            best = (score, path_idx[-1], path_idx, path_len)
    if best is not None:
        _, idx_t, path_idx, path_len = best
        return idx_t, path_idx, path_len
    idx_t = _nearest_sample_index_side(samples, target_xy, side_sign=side_sign, axis_x=axis_x)
    path_idx, path_len = _choose_side_path(samples, idx_pivot, idx_t, side_sign, axis_x)
    path_idx = _truncate_path_at_target_tolerance(samples, path_idx, target_xy, tol_mm=target_tol_mm)
    path_len = _path_length_from_indices(samples, path_idx)
    return idx_t, path_idx, path_len


def _build_pivot_gap_profile_png(out_path: Path,
                                 frame_loop: list[tuple[float, float]],
                                 closed_loop: list[tuple[float, float]],
                                 frd_path: Path,
                                 run_id: str | None = None,
                                 aggregate_dir: Path | None = None,
                                 aggregate_prefix: str | None = None,
                                 profile_meta: dict | None = None) -> tuple[Path | None, Path | None, dict | None]:
    if not MATPLOTLIB_AVAILABLE:
        return None, None, None
    samples = _sample_closed_profile_with_gaps(closed_loop, frame_loop, step_mm=0.4)
    if len(samples) < 5:
        return None, None, None

    meta = dict(profile_meta or {})
    if not meta:
        meta = _load_frd_meta(frd_path)
    def _to_xy(v):
        if isinstance(v, (tuple, list)) and len(v) >= 2:
            return (float(v[0]), float(v[1]))
        return None

    pivot_xy = _to_xy(meta.get("anchor_point"))
    left_xy = _to_xy(meta.get("axis_left_target")) or _to_xy(meta.get("left_target"))
    right_xy = _to_xy(meta.get("axis_right_target")) or _to_xy(meta.get("right_target"))

    if pivot_xy is None:
        pivot_xy = min((s["p"] for s in samples), key=lambda p: p[1])
    axis_x = float(pivot_xy[0])
    if left_xy is None or right_xy is None:
        append_log("⚠️ Profil: axis_left/right_target fehlen in FEM-Meta – Profil wird übersprungen.\n")
        return None, None, None

    idx_pivot = _nearest_sample_index(samples, pivot_xy)
    idx_left, left_path, _ = _select_best_side_path_to_target(samples, idx_pivot, left_xy, side_sign=-1, axis_x=axis_x, target_tol_mm=1.0)
    idx_right, right_path, _ = _select_best_side_path_to_target(samples, idx_pivot, right_xy, side_sign=1, axis_x=axis_x, target_tol_mm=1.0)
    if len(left_path) < 2 or len(right_path) < 2:
        return None, None, None

    x_vals: list[float] = [0.0]
    y_vals: list[float] = [float(samples[idx_pivot]["d"])]
    side_vals: list[str] = ["pivot"]
    left_s = 0.0
    for i in range(1, len(left_path)):
        p0 = samples[left_path[i - 1]]["p"]
        p1 = samples[left_path[i]]["p"]
        left_s += math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        x_vals.append(-left_s)
        y_vals.append(float(samples[left_path[i]]["d"]))
        side_vals.append("left")
    right_s = 0.0
    for i in range(1, len(right_path)):
        p0 = samples[right_path[i - 1]]["p"]
        p1 = samples[right_path[i]]["p"]
        right_s += math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        x_vals.append(right_s)
        y_vals.append(float(samples[right_path[i]]["d"]))
        side_vals.append("right")
    if len(x_vals) < 4:
        return None, None, None

    pairs = sorted(zip(x_vals, y_vals, side_vals), key=lambda t: t[0])
    x_sorted = np.array([p[0] for p in pairs], dtype=float)
    y_sorted = np.array([p[1] for p in pairs], dtype=float)
    coeff = np.polyfit(x_sorted, y_sorted, deg=1)
    fit_y = coeff[0] * x_sorted + coeff[1]
    residual = y_sorted - fit_y
    penetration_count = int(np.sum(y_sorted < 0.0))

    left_pts = [(abs(x), y) for x, y, s in pairs if s == "left"]
    right_pts = [(x, y) for x, y, s in pairs if s == "right"]
    left_pts.sort(key=lambda t: t[0])
    right_pts.sort(key=lambda t: t[0])
    area_profile = 0.0
    if len(left_pts) >= 2:
        area_profile += float(np.trapz([p[1] for p in left_pts], [p[0] for p in left_pts]))
    if len(right_pts) >= 2:
        area_profile += float(np.trapz([p[1] for p in right_pts], [p[0] for p in right_pts]))

    symdiff_area = abs(_polygon_area(frame_loop) - _polygon_area(closed_loop))
    if SHAPELY_AVAILABLE:
        try:
            p_frame = ShapelyPolygon(frame_loop)
            p_closed = ShapelyPolygon(closed_loop)
            if p_frame.is_valid and p_closed.is_valid:
                symdiff_area = float(p_frame.symmetric_difference(p_closed).area)
        except Exception:
            pass

    fig, ax = plt.subplots(figsize=(10, 5.5))
    ax.plot(x_sorted, y_sorted, color="#1f77b4", linewidth=1.2, label="Abstand je Messpunkt")
    ax.scatter(x_sorted, y_sorted, s=8, color="#1f77b4", alpha=0.7)
    ax.plot(x_sorted, fit_y, "--", color="#d62728", linewidth=1.5, label="Ausgleichsgerade")
    ax.axvline(0.0, color="black", linestyle=":", linewidth=1.0, label="Pivot")
    ax.axhline(0.0, color="#555555", linestyle="--", linewidth=0.9)
    ax.set_xlabel("Abwicklung ab Pivot [mm] (links negativ, rechts positiv)")
    ax.set_ylabel("Signierter Abstand zum Rahmen [mm]")
    ax.grid(True, alpha=0.25)
    ax.legend(loc="best", fontsize=8)
    ax.set_title("Abstandsprofil vom Pivot zu beiden Enden")
    ax.text(0.01, 0.02,
            f"Fläche (FRAME↔CLOSED, symm. Diff): {symdiff_area:.1f} mm²\n"
            f"Signiertes Integral Abstandsprofil: {area_profile:.1f} mm²\n"
            f"Penetrationspunkte: {penetration_count}",
            transform=ax.transAxes, ha="left", va="bottom", fontsize=9)
    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    _save_fig_supersampled(fig, ax, out_path, dpi=220, scale=1, source="closed_fit_profile")
    plt.close(fig)

    csv_path = out_path.with_suffix(".csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["x_abwicklung_mm", "gap_mm", "side", "fit_mm", "residual_mm"])
        for i, (x, y, s) in enumerate(pairs):
            w.writerow([f"{x:.6f}", f"{y:.6f}", s, f"{fit_y[i]:.6f}", f"{residual[i]:.6f}"])

    stats = {
        "run_id": run_id or "",
        "n_points": int(len(x_sorted)),
        "integral_gap_mm2": float(area_profile),
        "gap_min_mm": float(np.min(y_sorted)),
        "gap_max_mm": float(np.max(y_sorted)),
        "penetration_detected": bool(penetration_count > 0),
        "penetration_samples": int(penetration_count),
        "residual_min_mm": float(np.min(residual)),
        "residual_max_mm": float(np.max(residual)),
        "residual_abs_max_mm": float(np.max(np.abs(residual))),
        "fit_slope": float(coeff[0]),
        "fit_intercept": float(coeff[1]),
        "symdiff_area_mm2": float(symdiff_area),
    }
    stats_json = out_path.with_name(out_path.stem + "_stats.json")
    with open(stats_json, "w", encoding="utf-8") as f:
        json.dump(stats, f, ensure_ascii=False, indent=2)
    stats_csv = out_path.with_name(out_path.stem + "_stats.csv")
    with open(stats_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(stats.keys()))
        w.writeheader()
        w.writerow(stats)

    try:
        agg_dir = Path(aggregate_dir) if aggregate_dir is not None else FERTIG_OUTPUT_DIR
        agg_dir.mkdir(parents=True, exist_ok=True)
        prefix = f"{aggregate_prefix}_" if aggregate_prefix else ""
        all_xy = agg_dir / f"{prefix}pivot_profile_lines_all.csv"
        all_stats = agg_dir / f"{prefix}pivot_profile_stats_all.csv"
        line_fields = ["run_id", "x_abwicklung_mm", "gap_mm", "side", "fit_mm", "residual_mm"]
        need_header_xy = not all_xy.exists() or all_xy.stat().st_size == 0
        with open(all_xy, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if need_header_xy:
                w.writerow(line_fields)
            rid = run_id or out_path.stem
            for i, (x, y, s) in enumerate(pairs):
                w.writerow([rid, f"{x:.6f}", f"{y:.6f}", s, f"{fit_y[i]:.6f}", f"{residual[i]:.6f}"])

        need_header_stats = not all_stats.exists() or all_stats.stat().st_size == 0
        with open(all_stats, "a", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(stats.keys()))
            if need_header_stats:
                w.writeheader()
            w.writerow(stats)
    except Exception:
        pass

    used_idx = sorted(set(left_path + right_path))
    used_measurements = [samples[i] for i in used_idx]
    profile_info = {
        "used_measurements": used_measurements,
        "pivot_p": samples[idx_pivot]["p"],
        "left_end_p": samples[idx_left]["p"],
        "right_end_p": samples[idx_right]["p"],
        "profile_stats": stats,
        "profile_stats_json": str(stats_json),
        "profile_stats_csv": str(stats_csv),
    }
    return out_path, csv_path, profile_info


def _run_closed_fit_analysis(open_dxf: Path,
                             frame_dxf: Path | None,
                             frd_path: Path | None,
                             output_stem: str | None = None,
                             output_dir: Path | None = None) -> dict | None:
    if frame_dxf is None or not frame_dxf.exists():
        append_log("⚠️ Analyse: Rahmen-DXF fehlt.\n")
        return None
    if frd_path is None or not frd_path.exists():
        append_log("⚠️ Analyse: FRD fehlt (geschlossenes Schloss fehlt).\n")
        return None
    frame_pts = _load_closed_contour_dxf(frame_dxf) or roc.load_frame_main_polyline(frame_dxf)
    closed_pts = _load_deformed_boundary_from_frd(frd_path)
    if not frame_pts or not closed_pts or len(closed_pts) < 3:
        append_log("⚠️ Analyse: Konturen konnten nicht geladen werden.\n")
        return None

    frame_loop = _ensure_closed_loop(frame_pts)
    closed_loop = _ensure_closed_loop(closed_pts)
    rows: list[dict] = []
    all_measurements: list[dict] = []
    global_min = float("inf")
    global_max = float("-inf")
    global_weighted_sum = 0.0
    global_weighted_n = 0
    penetration_samples = 0
    penetration_segments = 0

    for i in range(len(closed_loop) - 1):
        a = closed_loop[i]
        b = closed_loop[i + 1]
        seg_len = math.hypot(b[0] - a[0], b[1] - a[1])
        seg_samples = _collect_orthogonal_gap_samples_segment_to_frame(a, b, frame_loop, samples_per_seg=21)
        dvals = [float(s["d"]) for s in seg_samples if math.isfinite(float(s["d"]))]
        neg_count = sum(1 for d in dvals if d < 0.0)
        if dvals:
            dmin = float(min(dvals))
            dmax = float(max(dvals))
            dmean = float(sum(dvals) / len(dvals))
            scount = len(dvals)
        else:
            dmin = float("inf")
            dmax = float("inf")
            dmean = float("inf")
            scount = 0
        for s in seg_samples:
            all_measurements.append({
                "segment_idx": i + 1,
                "p": s["p"],
                "q": s["q"],
                "d": float(s["d"]),
                "mode": s["mode"],
                "penetrates": bool(float(s["d"]) < 0.0),
            })
        global_min = min(global_min, dmin)
        global_max = max(global_max, dmax)
        if math.isfinite(dmean) and scount > 0:
            global_weighted_sum += dmean * scount
            global_weighted_n += scount
        penetration_samples += neg_count
        if neg_count > 0:
            penetration_segments += 1
        rows.append({
            "segment_idx": i + 1,
            "x0": a[0], "y0": a[1], "x1": b[0], "y1": b[1],
            "segment_len_mm": seg_len,
            "gap_min_mm": dmin,
            "gap_max_mm": dmax,
            "gap_mean_mm": dmean,
            "samples": scount,
            "penetration_samples": neg_count,
        })

    frame_area = abs(_polygon_area(frame_loop))
    closed_area = abs(_polygon_area(closed_loop))
    symdiff_area = abs(frame_area - closed_area)
    inter_area = None
    if SHAPELY_AVAILABLE:
        try:
            p_frame = ShapelyPolygon(frame_loop)
            p_closed = ShapelyPolygon(closed_loop)
            if p_frame.is_valid and p_closed.is_valid:
                symdiff_area = float(p_frame.symmetric_difference(p_closed).area)
                inter_area = float(p_frame.intersection(p_closed).area)
        except Exception:
            pass

    analysis_dir = Path(output_dir) if output_dir is not None else FERTIG_OUTPUT_DIR
    analysis_dir.mkdir(parents=True, exist_ok=True)
    COMBINED_OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    base_stem = _sanitize_output_name(output_stem) or open_dxf.stem
    seg_csv = analysis_dir / f"{base_stem}_closed_fit_segments.csv"
    summary_json = analysis_dir / f"{base_stem}_closed_fit_summary.json"
    measurements_png = analysis_dir / f"{base_stem}_closed_fit_measurements.png"
    profile_png = analysis_dir / f"{base_stem}_closed_fit_profile.png"
    frame_closed_dxf = COMBINED_OUTPUT_DIR / f"{base_stem}_frame_closed.dxf"

    with open(seg_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(
            f,
            fieldnames=[
                "segment_idx", "x0", "y0", "x1", "y1", "segment_len_mm",
                "gap_min_mm", "gap_max_mm", "gap_mean_mm", "samples", "penetration_samples",
            ],
        )
        w.writeheader()
        w.writerows(rows)

    combo = _write_frame_closed_dxf(frame_closed_dxf, frame_loop, closed_loop)
    profile_out, profile_csv, profile_info = _build_pivot_gap_profile_png(
        profile_png,
        frame_loop,
        closed_loop,
        frd_path,
        run_id=base_stem,
        aggregate_dir=analysis_dir,
        aggregate_prefix=base_stem,
    )
    meas_png = _write_closed_fit_measurements_png(
        measurements_png,
        frame_loop,
        closed_loop,
        all_measurements,
        used_measurements=(profile_info or {}).get("used_measurements"),
        markers=profile_info,
    )

    summary = {
        "open_dxf": str(open_dxf),
        "frame_dxf": str(frame_dxf),
        "frd_path": str(frd_path),
        "segments_count": len(rows),
        "gap_min_mm": float(global_min),
        "gap_max_mm": float(global_max),
        "gap_mean_mm": float(global_weighted_sum / global_weighted_n) if global_weighted_n > 0 else float("inf"),
        "penetration_detected": bool(penetration_samples > 0),
        "penetration_samples": int(penetration_samples),
        "penetration_segments": int(penetration_segments),
        "frame_area_mm2": float(frame_area),
        "closed_area_mm2": float(closed_area),
        "symmetric_difference_area_mm2": float(symdiff_area),
        "intersection_area_mm2": float(inter_area) if inter_area is not None else None,
        "segment_csv": str(seg_csv),
        "frame_closed_dxf": str(combo) if combo is not None else None,
        "measurement_png": str(meas_png) if meas_png is not None else None,
        "pivot_profile_png": str(profile_out) if profile_out is not None else None,
        "pivot_profile_csv": str(profile_csv) if profile_csv is not None else None,
        "pivot_profile_stats_json": (profile_info or {}).get("profile_stats_json"),
        "pivot_profile_stats_csv": (profile_info or {}).get("profile_stats_csv"),
    }
    with open(summary_json, "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)

    append_log(f"✅ Analyse-CSV erstellt: {seg_csv}\n")
    if combo is not None:
        append_log(f"✅ Analyse-DXF (FRAME+CLOSED) erstellt: {combo}\n")
    if meas_png is not None:
        append_log(f"✅ Analyse-PNG (Messlinien) erstellt: {meas_png}\n")
    if profile_out is not None:
        append_log(f"✅ Profil-PNG (Pivot→Enden) erstellt: {profile_out}\n")
    if profile_csv is not None:
        append_log(f"✅ Profil-CSV erstellt: {profile_csv}\n")
    stats_csv = (profile_info or {}).get("profile_stats_csv")
    if stats_csv:
        append_log(f"✅ Profil-Stats erstellt: {stats_csv}\n")
    pstats = (profile_info or {}).get("profile_stats") or {}
    if pstats:
        append_log(
            "ℹ️ Profil-Kennwerte: "
            f"Integral={pstats.get('integral_gap_mm2', float('nan')):.2f} mm², "
            f"Min={pstats.get('gap_min_mm', float('nan')):.2f} mm, "
            f"Max={pstats.get('gap_max_mm', float('nan')):.2f} mm, "
            f"Max|Abw|={pstats.get('residual_abs_max_mm', float('nan')):.2f} mm, "
            f"Penetration={'ja' if pstats.get('penetration_detected') else 'nein'}\n"
        )
    append_log(
        "✅ Analyse-Summary: "
        f"min={summary['gap_min_mm']:.3f} mm, "
        f"max={summary['gap_max_mm']:.3f} mm, "
        f"mean={summary['gap_mean_mm']:.3f} mm, "
        f"symdiff={summary['symmetric_difference_area_mm2']:.2f} mm², "
        f"penetration={'ja' if summary['penetration_detected'] else 'nein'} "
        f"({summary['penetration_samples']} Samples)\n"
    )
    append_log(f"✅ Analyse-JSON erstellt: {summary_json}\n")
    return summary


def _frame_axis_x_for_reuse(frame_loop: list[tuple[float, float]]) -> float:
    try:
        return float(roc.estimate_vertical_symmetry_axis_x(frame_loop))
    except Exception:
        xs = [float(p[0]) for p in frame_loop]
        return 0.5 * (min(xs) + max(xs)) if xs else 0.0


def _translate_closed_lock_to_frame(
    closed_pts: list[tuple[float, float]],
    frame_pts: list[tuple[float, float]],
    bottom_offset_mm: float = POLY_AXIS_END_GAP_MM,
) -> tuple[list[tuple[float, float]], dict[str, float]]:
    closed_loop = _ensure_closed_loop(closed_pts)
    frame_loop = _ensure_closed_loop(frame_pts)
    c_unique = closed_loop[:-1] if len(closed_loop) > 1 and closed_loop[0] == closed_loop[-1] else closed_loop
    f_unique = frame_loop[:-1] if len(frame_loop) > 1 and frame_loop[0] == frame_loop[-1] else frame_loop
    if len(c_unique) < 3 or len(f_unique) < 3:
        raise ValueError("Rahmen oder geschlossenes Schloss hat zu wenige Punkte.")

    axis_x = _frame_axis_x_for_reuse(frame_loop)
    cxs = [float(p[0]) for p in c_unique]
    cys = [float(p[1]) for p in c_unique]
    fys = [float(p[1]) for p in f_unique]
    closed_center_x = 0.5 * (min(cxs) + max(cxs))
    dx = float(axis_x - closed_center_x)
    dy = float((min(fys) - float(bottom_offset_mm)) - min(cys))
    moved = [(float(x) + dx, float(y) + dy) for x, y in c_unique]
    moved_loop = _ensure_closed_loop(moved)
    return moved_loop, {
        "axis_x": float(axis_x),
        "dx_mm": dx,
        "dy_mm": dy,
        "bottom_offset_mm": float(bottom_offset_mm),
        "frame_bottom_y": float(min(fys)),
        "closed_bottom_y_before": float(min(cys)),
        "closed_bottom_y_after": float(min(p[1] for p in moved)),
    }


def _profile_meta_for_reused_closed_lock(
    frame_loop: list[tuple[float, float]],
    closed_loop: list[tuple[float, float]],
) -> dict[str, object]:
    c_unique = closed_loop[:-1] if len(closed_loop) > 1 and closed_loop[0] == closed_loop[-1] else closed_loop
    axis_x = _frame_axis_x_for_reuse(frame_loop)
    pivot = min(c_unique, key=lambda p: (float(p[1]), abs(float(p[0]) - axis_x)))
    left = min(c_unique, key=lambda p: (float(p[0]), -float(p[1])))
    right = max(c_unique, key=lambda p: (float(p[0]), float(p[1])))
    return {
        "anchor_point": [float(pivot[0]), float(pivot[1])],
        "axis_left_target": [float(left[0]), float(left[1])],
        "axis_right_target": [float(right[0]), float(right[1])],
    }


def _profile_meta_from_project_open_ends(
    project_path_raw: object,
    transform: dict[str, float],
    closed_loop: list[tuple[float, float]],
    frame_loop: list[tuple[float, float]],
) -> dict[str, object] | None:
    try:
        project_root = Path(str(project_path_raw or "")).expanduser()
        if not project_root.exists():
            return None
        manifest_path = project_root / "projekt.json"
        workspace_path = project_root / "state" / "workspace_state.json"
        if manifest_path.exists():
            try:
                manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
                raw_ws = manifest.get("workspace_state")
                if raw_ws:
                    cand = Path(str(raw_ws)).expanduser()
                    workspace_path = cand if cand.is_absolute() else project_root / cand
            except Exception:
                pass
        if not workspace_path.exists():
            return None
        ws = json.loads(workspace_path.read_text(encoding="utf-8"))
        raw_pts = ws.get("open_pts_axis_only") or ws.get("open_pts") or []
        pts: list[tuple[float, float]] = []
        for p in raw_pts:
            if isinstance(p, (list, tuple)) and len(p) >= 2:
                pts.append((float(p[0]), float(p[1])))
        if len(pts) < 2:
            return None
        dx = float(transform.get("dx_mm", 0.0))
        dy = float(transform.get("dy_mm", 0.0))
        p0 = (float(pts[0][0]) + dx, float(pts[0][1]) + dy)
        p1 = (float(pts[-1][0]) + dx, float(pts[-1][1]) + dy)
        if p0[0] <= p1[0]:
            left, right = p0, p1
        else:
            left, right = p1, p0

        fallback = _profile_meta_for_reused_closed_lock(frame_loop, closed_loop)
        fallback["axis_left_target"] = [float(left[0]), float(left[1])]
        fallback["axis_right_target"] = [float(right[0]), float(right[1])]
        fallback["left_target"] = [float(left[0]), float(left[1])]
        fallback["right_target"] = [float(right[0]), float(right[1])]
        fallback["target_source"] = "workspace_open_ends"
        return fallback
    except Exception:
        return None


def _run_closed_fit_analysis_from_closed_points(
    closed_source_dxf: Path,
    frame_dxf: Path | None,
    closed_pts: list[tuple[float, float]],
    output_stem: str | None = None,
    output_dir: Path | None = None,
    profile_meta: dict | None = None,
) -> dict | None:
    if frame_dxf is None or not frame_dxf.exists():
        append_log("⚠️ Top-3 Analyse: Rahmen-DXF fehlt.\n")
        return None
    frame_pts = _load_closed_contour_dxf(frame_dxf) or roc.load_frame_main_polyline(frame_dxf)
    if not frame_pts or not closed_pts or len(closed_pts) < 3:
        append_log("⚠️ Top-3 Analyse: Konturen konnten nicht geladen werden.\n")
        return None

    frame_loop = _ensure_closed_loop(frame_pts)
    closed_loop = _ensure_closed_loop(closed_pts)
    rows: list[dict] = []
    all_measurements: list[dict] = []
    global_min = float("inf")
    global_max = float("-inf")
    global_weighted_sum = 0.0
    global_weighted_n = 0
    penetration_samples = 0
    penetration_segments = 0

    for i in range(len(closed_loop) - 1):
        a = closed_loop[i]
        b = closed_loop[i + 1]
        seg_len = math.hypot(b[0] - a[0], b[1] - a[1])
        seg_samples = _collect_orthogonal_gap_samples_segment_to_frame(a, b, frame_loop, samples_per_seg=21)
        dvals = [float(s["d"]) for s in seg_samples if math.isfinite(float(s["d"]))]
        neg_count = sum(1 for d in dvals if d < 0.0)
        if dvals:
            dmin = float(min(dvals))
            dmax = float(max(dvals))
            dmean = float(sum(dvals) / len(dvals))
            scount = len(dvals)
        else:
            dmin = float("inf")
            dmax = float("inf")
            dmean = float("inf")
            scount = 0
        for s in seg_samples:
            all_measurements.append({
                "segment_idx": i + 1,
                "p": s["p"],
                "q": s["q"],
                "d": float(s["d"]),
                "mode": s["mode"],
                "penetrates": bool(float(s["d"]) < 0.0),
            })
        global_min = min(global_min, dmin)
        global_max = max(global_max, dmax)
        if math.isfinite(dmean) and scount > 0:
            global_weighted_sum += dmean * scount
            global_weighted_n += scount
        penetration_samples += neg_count
        if neg_count > 0:
            penetration_segments += 1
        rows.append({
            "segment_idx": i + 1,
            "x0": a[0], "y0": a[1], "x1": b[0], "y1": b[1],
            "segment_len_mm": seg_len,
            "gap_min_mm": dmin,
            "gap_max_mm": dmax,
            "gap_mean_mm": dmean,
            "samples": scount,
            "penetration_samples": neg_count,
        })

    frame_area = abs(_polygon_area(frame_loop))
    closed_area = abs(_polygon_area(closed_loop))
    symdiff_area = abs(frame_area - closed_area)
    inter_area = None
    if SHAPELY_AVAILABLE:
        try:
            p_frame = ShapelyPolygon(frame_loop)
            p_closed = ShapelyPolygon(closed_loop)
            if p_frame.is_valid and p_closed.is_valid:
                symdiff_area = float(p_frame.symmetric_difference(p_closed).area)
                inter_area = float(p_frame.intersection(p_closed).area)
        except Exception:
            pass

    analysis_dir = Path(output_dir) if output_dir is not None else FERTIG_OUTPUT_DIR
    analysis_dir.mkdir(parents=True, exist_ok=True)
    base_stem = _sanitize_output_name(output_stem) or closed_source_dxf.stem
    seg_csv = analysis_dir / f"{base_stem}_closed_fit_segments.csv"
    summary_json = analysis_dir / f"{base_stem}_closed_fit_summary.json"
    measurements_png = analysis_dir / f"{base_stem}_closed_fit_measurements.png"
    profile_png = analysis_dir / f"{base_stem}_closed_fit_profile.png"
    frame_closed_dxf = analysis_dir / f"{base_stem}_frame_closed.dxf"

    with open(seg_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(
            f,
            fieldnames=[
                "segment_idx", "x0", "y0", "x1", "y1", "segment_len_mm",
                "gap_min_mm", "gap_max_mm", "gap_mean_mm", "samples", "penetration_samples",
            ],
        )
        w.writeheader()
        w.writerows(rows)

    combo = _write_frame_closed_dxf(frame_closed_dxf, frame_loop, closed_loop)
    if profile_meta is None:
        profile_meta = _profile_meta_for_reused_closed_lock(frame_loop, closed_loop)
    profile_out, profile_csv, profile_info = _build_pivot_gap_profile_png(
        profile_png,
        frame_loop,
        closed_loop,
        closed_source_dxf,
        run_id=base_stem,
        aggregate_dir=analysis_dir,
        aggregate_prefix=base_stem,
        profile_meta=profile_meta,
    )
    meas_png = _write_closed_fit_measurements_png(
        measurements_png,
        frame_loop,
        closed_loop,
        all_measurements,
        used_measurements=(profile_info or {}).get("used_measurements"),
        markers=profile_info,
    )

    summary = {
        "closed_source_dxf": str(closed_source_dxf),
        "frame_dxf": str(frame_dxf),
        "segments_count": len(rows),
        "gap_min_mm": float(global_min),
        "gap_max_mm": float(global_max),
        "gap_mean_mm": float(global_weighted_sum / global_weighted_n) if global_weighted_n > 0 else float("inf"),
        "penetration_detected": bool(penetration_samples > 0),
        "penetration_samples": int(penetration_samples),
        "penetration_segments": int(penetration_segments),
        "frame_area_mm2": float(frame_area),
        "closed_area_mm2": float(closed_area),
        "symmetric_difference_area_mm2": float(symdiff_area),
        "intersection_area_mm2": float(inter_area) if inter_area is not None else None,
        "segment_csv": str(seg_csv),
        "frame_closed_dxf": str(combo) if combo is not None else None,
        "measurement_png": str(meas_png) if meas_png is not None else None,
        "pivot_profile_png": str(profile_out) if profile_out is not None else None,
        "pivot_profile_csv": str(profile_csv) if profile_csv is not None else None,
        "pivot_profile_stats_json": (profile_info or {}).get("profile_stats_json"),
        "pivot_profile_stats_csv": (profile_info or {}).get("profile_stats_csv"),
    }
    with open(summary_json, "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)
    append_log(f"✅ Top-3 Analyse gespeichert: {summary_json}\n")
    return summary


def _run_top3_closed_lock_fit_analysis(ref_path: Path, rows: list[dict], show_preview: bool = True) -> list[dict]:
    if ref_path is None or not Path(ref_path).exists() or not rows:
        return []
    frame_pts = _load_closed_contour_dxf(ref_path) or roc.load_frame_main_polyline(ref_path)
    if not frame_pts:
        append_log("⚠️ Top-3 Passung: Neuer Rahmen konnte nicht gelesen werden.\n")
        return []

    root_dir = Path(OUTPUT_ROOT) / "Top3_Passung"
    root_dir.mkdir(parents=True, exist_ok=True)
    slug = _ensure_output_namespace(log_change=False) or _make_output_stem(Path(ref_path).stem)
    results: list[dict] = []
    append_log("\n====== Top-3 Passung mit übernommenem geschlossenem Schloss ======\n")
    for rank, row in enumerate(rows[:3], start=1):
        name = _sanitize_output_name(str(row.get("name") or f"top{rank}")) or f"top{rank}"
        closed_raw = str(row.get("geschlossen_dxf") or "").strip()
        closed_dxf = Path(closed_raw).expanduser() if closed_raw else None
        if closed_dxf is None or not closed_dxf.exists() or not closed_dxf.is_file():
            append_log(f"⚠️ Top-{rank}: Kein geschlossenes FEM-Schloss vorhanden, überspringe ({name}).\n")
            continue
        try:
            closed_pts = _load_closed_contour_dxf(closed_dxf)
            if not closed_pts:
                append_log(f"⚠️ Top-{rank}: Geschlossene DXF konnte nicht gelesen werden: {closed_dxf}\n")
                continue
            out_dir = root_dir / f"{rank:02d}_{name}"
            out_dir.mkdir(parents=True, exist_ok=True)
            moved_pts, transform = _translate_closed_lock_to_frame(
                closed_pts,
                frame_pts,
                bottom_offset_mm=POLY_AXIS_END_GAP_MM,
            )
            stem = f"{slug}_top{rank}_{name}"
            moved_dxf = _write_closed_points_dxf(out_dir / f"{stem}_geschlossen_uebernommen.dxf", moved_pts)
            if moved_dxf is None:
                continue
            profile_meta = _profile_meta_from_project_open_ends(
                row.get("path", ""),
                transform,
                moved_pts,
                frame_pts,
            )
            if profile_meta is not None:
                append_log(f"ℹ️ Top-{rank}: Profil-Enden aus gespeicherten offenen Schloss-Endknoten übernommen.\n")
            else:
                append_log(f"⚠️ Top-{rank}: Keine Projekt-Endknoten gefunden, nutze Geometrie-Fallback.\n")
            analysis = _run_closed_fit_analysis_from_closed_points(
                moved_dxf,
                ref_path,
                moved_pts,
                output_stem=stem,
                output_dir=out_dir,
                profile_meta=profile_meta,
            )
            meta = {
                "rank": rank,
                "name": name,
                "source_project": row.get("path", ""),
                "source_closed_dxf": str(closed_dxf),
                "transformed_closed_dxf": str(moved_dxf),
                "score_mm": row.get("score_mm"),
                "transform": transform,
                "analysis": analysis or {},
            }
            (out_dir / f"{stem}_reuse_meta.json").write_text(
                json.dumps(meta, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
            results.append(meta)

            measurement_png = Path(str((analysis or {}).get("measurement_png") or ""))
            profile_png = Path(str((analysis or {}).get("pivot_profile_png") or ""))
            if measurement_png.exists() and profile_png.exists():
                stacked = _stack_preview_pngs(
                    measurement_png,
                    profile_png,
                    out_dir / f"{stem}_closed_fit_measurement_plus_profile.png",
                )
                if show_preview and stacked is not None and stacked.exists():
                    show_image_in_gui(stacked)
            elif show_preview and measurement_png.exists():
                show_image_in_gui(measurement_png)
            append_log(
                f"✅ Top-{rank}: Schloss übernommen ohne Skalierung, "
                f"dx={transform['dx_mm']:.2f} mm, dy={transform['dy_mm']:.2f} mm, "
                f"Bottom-Offset={transform['bottom_offset_mm']:.2f} mm\n"
            )
        except Exception as e:
            append_log(f"⚠️ Top-{rank}: Passungsanalyse fehlgeschlagen ({name}): {e}\n")

    _refresh_output_preview_browser()
    return results


def _apply_auto_fit_step(base_points, model, delta_len, delta_ang,
                         angle_tol_deg: float):
    if not hasattr(roc, "_apply_main_edits"):
        return None, None, None, "roc._apply_main_edits fehlt"
    if not hasattr(roc, "_build_main_edit_model_from_kp"):
        return None, None, None, "roc._build_main_edit_model_from_kp fehlt"

    pts = roc._apply_main_edits(base_points, model, delta_len, delta_ang)
    cur_model = roc._build_main_edit_model_from_kp(
        pts, model["kp_indices"], model.get("mid_bend_idx")
    ) or model

    seg_dirs = cur_model.get("seg_dirs") or model["seg_dirs"]
    ang_first = _segment_angle_to_y(seg_dirs[0]) if seg_dirs else 0.0
    ang_last = _segment_angle_to_y(seg_dirs[-1]) if seg_dirs else 0.0

    angle_ok = (abs(ang_first) <= angle_tol_deg and abs(ang_last) <= angle_tol_deg)
    return pts, cur_model, (ang_first, ang_last, angle_ok), None


def show_image_in_gui(png_path: Path):
    """Zeigt eine PNG-Datei im GUI unten im Bildbereich an."""
    global image_canvas, current_image, mm_var

    if image_canvas is None:
        return

    if not png_path or not png_path.exists():
        append_log(f"⚠️ PNG nicht gefunden: {png_path}\n")
        return

    try:
        _register_output_preview_path(png_path)
        _refresh_output_preview_browser(selected_path=png_path)
        image_canvas.set_image(png_path)
        current_image = image_canvas.tk_img
        append_log(f"🖼 PNG angezeigt: {png_path}\n")
        auto_mm = _load_png_scale_meta(png_path)
        if auto_mm is None:
            auto_mm = _infer_related_mm_per_px(png_path)
        if auto_mm is not None:
            if mm_var is not None:
                mm_var.set(f"{auto_mm:.6f}")
            image_canvas.set_mm_per_px(f"{auto_mm:.6f}")
        else:
            # Maßstab nicht gefunden: vorhandenen Wert beibehalten, statt ihn zu löschen.
            if image_canvas.mm_per_px is not None and mm_var is not None:
                mm_var.set(f"{float(image_canvas.mm_per_px):.6f}")
            elif mm_var is not None:
                mm_var.set("")
    except Exception as e:
        append_log(f"❌ Konnte PNG nicht anzeigen: {png_path} ({e})\n")


def _preview_browser_label(path: Path) -> str:
    name = path.name
    stem = path.stem
    label_map = [
        ("stacked_open_result", "Pipeline Stacked"),
        ("overlay_offen", "Open Overlay"),
        ("deform", "FEM"),
        ("abwicklung_preview", "Abwicklung"),
        ("closed_fit_measurement_plus_profile", "Messung + Profil"),
        ("closed_fit_measurements", "Messlinien"),
        ("closed_fit_profile", "Gap-Profil"),
        ("symmetrieachsen", "Symmetrieachsen"),
        ("top5", "Top5 Vergleich"),
        ("overview", "Overview"),
        ("no_preview", "Keine Vorschau"),
    ]
    for pattern, label in label_map:
        if pattern in stem:
            return label
    return name


def _register_output_preview_path(png_path: Path) -> None:
    if png_path is None:
        return
    try:
        path = Path(png_path)
    except Exception:
        return
    if not path.exists():
        return
    if not _is_path_in_current_output_root(path):
        return
    _manual_preview_paths[str(path.resolve())] = path.resolve()


def _active_preview_tokens() -> set[str]:
    tokens: set[str] = set()
    slug = _ensure_output_namespace(log_change=False)
    if slug:
        tokens.add(slug.lower())

    def _add_stem_variants(raw_stem: str | None):
        stem = (raw_stem or "").strip()
        if not stem:
            return
        tokens.add(stem.lower())
        for suffix in (
            "_offen_polygon",
            "_polygon_closed",
            "_rahmen_aligned",
            "_querschnitt",
            "_querschnitt_stack",
            "_overlay_offen",
        ):
            if stem.endswith(suffix) and len(stem) > len(suffix):
                tokens.add(stem[: -len(suffix)].lower())

    if polygonfirst_state is not None and polygonfirst_state.frame_path is not None:
        _add_stem_variants(_make_output_stem(polygonfirst_state.frame_path.stem))
        _add_stem_variants(polygonfirst_state.open_dxf.stem if polygonfirst_state.open_dxf else None)

    if selected_frame_path is not None:
        _add_stem_variants(_make_output_stem(selected_frame_path.stem))
        _add_stem_variants(selected_frame_path.stem)

    for p in (last_open_dxf, last_frame_dxf, last_preview_png, last_open_overlay_png):
        if p is not None:
            _add_stem_variants(p.stem)

    return {t for t in tokens if t}


def _is_preview_for_current_frame(path: Path, active_tokens: set[str]) -> bool:
    if not active_tokens:
        return False
    if not _is_path_in_current_output_root(path):
        return False
    stem = path.stem.lower()
    return any(tok in stem for tok in active_tokens)


def _is_path_in_current_output_root(path: Path) -> bool:
    try:
        root_path = Path(OUTPUT_ROOT).expanduser().resolve()
        cand = Path(path).expanduser().resolve()
        return cand == root_path or root_path in cand.parents
    except Exception:
        return False


def _collect_output_preview_paths() -> list[Path]:
    candidates: dict[str, Path] = {}
    active_tokens = _active_preview_tokens()
    if not active_tokens:
        return []

    search_dirs = [
        OUTPUT_ROOT,
        PREVIEW_OUTPUT_DIR,
        BIEGE_OUTPUT_DIR,
        FERTIG_OUTPUT_DIR,
    ]
    for d in search_dirs:
        try:
            if d.exists():
                for p in d.rglob("*.png"):
                    rp = p.resolve()
                    if _is_preview_for_current_frame(rp, active_tokens):
                        candidates[str(rp)] = rp
        except Exception:
            pass

    for p in (
        last_preview_png,
        last_open_overlay_png,
    ):
        if p is not None and p.exists():
            rp = p.resolve()
            if _is_preview_for_current_frame(rp, active_tokens):
                candidates[str(rp)] = rp

    for key, p in list(_manual_preview_paths.items()):
        if p.exists():
            rp = p.resolve()
            if _is_preview_for_current_frame(rp, active_tokens):
                candidates[key] = rp
        else:
            _manual_preview_paths.pop(key, None)

    items = list(candidates.values())
    items.sort(key=lambda p: (p.stat().st_mtime if p.exists() else 0.0), reverse=True)
    return items


def _refresh_output_preview_browser(selected_path: Path | None = None) -> None:
    global _output_preview_items
    if output_preview_listbox is None:
        return

    selected_resolved = None
    if selected_path is not None:
        try:
            selected_resolved = str(Path(selected_path).resolve())
        except Exception:
            selected_resolved = None

    current_sel_resolved = None
    try:
        cur = output_preview_listbox.curselection()
        if cur and 0 <= cur[0] < len(_output_preview_items):
            current_sel_resolved = str(_output_preview_items[cur[0]][1].resolve())
    except Exception:
        current_sel_resolved = None

    items = []
    for path in _collect_output_preview_paths():
        items.append((_preview_browser_label(path), path))
    _output_preview_items = items

    output_preview_listbox.delete(0, tk.END)
    for label, path in items:
        output_preview_listbox.insert(tk.END, label)

    wanted = selected_resolved or current_sel_resolved
    if wanted is None:
        return
    for idx, (_label, path) in enumerate(items):
        try:
            if str(path.resolve()) == wanted:
                output_preview_listbox.selection_clear(0, tk.END)
                output_preview_listbox.selection_set(idx)
                output_preview_listbox.activate(idx)
                output_preview_listbox.see(idx)
                break
        except Exception:
            continue


def _clear_output_preview_browser() -> None:
    global _output_preview_items
    _output_preview_items = []
    _manual_preview_paths.clear()
    if output_preview_listbox is not None:
        output_preview_listbox.delete(0, tk.END)


def _on_output_preview_select(_event=None):
    if output_preview_listbox is None:
        return
    sel = output_preview_listbox.curselection()
    if not sel:
        return
    idx = int(sel[0])
    if not (0 <= idx < len(_output_preview_items)):
        return
    path = _output_preview_items[idx][1]
    show_image_in_gui(path)


def _show_no_preview(message: str):
    """Zeigt eine Platzhalter-PNG oder schreibt eine Meldung ins Log."""
    append_log(f"⚠️ {message}\n")
    if not MATPLOTLIB_AVAILABLE:
        return
    try:
        out_dir = PREVIEW_OUTPUT_DIR
        out_dir.mkdir(parents=True, exist_ok=True)
        out_png = out_dir / "no_preview.png"
        fig, ax = plt.subplots(figsize=(6, 4))
        ax.set_axis_off()
        ax.text(0.5, 0.5, message, ha="center", va="center", fontsize=12, color="black")
        fig.tight_layout()
        fig.savefig(out_png, dpi=200)
        plt.close(fig)
        show_image_in_gui(out_png)
    except Exception:
        pass


def _capture_workspace_snapshot() -> dict[str, object] | None:
    if polygonfirst_state is None:
        return None
    st = polygonfirst_state
    return {
        "open_pts": [(float(x), float(y)) for (x, y) in (st.open_pts or [])],
        "polygon_pts": [(float(x), float(y)) for (x, y) in (st.polygon_pts or [])],
        "laser_segment_index": (
            int(st.laser_segment_index)
            if st.laser_segment_index is not None
            else None
        ),
        "laser_position_mm": float(
            getattr(
                st,
                "laser_position_mm",
                _default_laser_position_mm(getattr(st, "laser_segment_info", None)),
            )
        ),
        "laser_entries": [dict(item) for item in _state_laser_entries(st)],
        "mossgummi_segment_index": (
            int(getattr(st, "mossgummi_segment_index"))
            if getattr(st, "mossgummi_segment_index", None) is not None
            else None
        ),
        "mossgummi_position_mm": float(
            getattr(
                st,
                "mossgummi_position_mm",
                _default_mossgummi_position_mm(
                    _compute_segment_position_info(
                        st.open_pts,
                        getattr(st, "mossgummi_segment_index", None),
                    )
                ),
            )
        ),
        "mossgummi_entries": [dict(item) for item in _state_mossgummi_entries(st)],
        "klebegummi_start_mm": float(getattr(st, "klebegummi_start_mm", MOSSGUMMI_EXTRA_START_MM)),
        "montageart": _normalize_montageart(getattr(st, "montageart", MONTAGEART_DEFAULT)),
    }


def _push_workspace_undo_state() -> bool:
    global _workspace_undo_stack
    snap = _capture_workspace_snapshot()
    if snap is None:
        return False
    _workspace_undo_stack.append(snap)
    if len(_workspace_undo_stack) > 40:
        _workspace_undo_stack = _workspace_undo_stack[-40:]
    return True


def _undo_last_workspace_change() -> bool:
    global _workspace_undo_stack
    if polygonfirst_state is None:
        append_log("⚠️ Zurück: Kein aktiver Schloss-Arbeitsstand vorhanden.\n")
        return False
    if not _workspace_undo_stack:
        append_log("⚠️ Zurück: Keine vorherige Änderung vorhanden.\n")
        return False

    snap = _workspace_undo_stack.pop()
    st = polygonfirst_state
    st.open_pts = [(float(x), float(y)) for (x, y) in (snap.get("open_pts") or [])]
    st.polygon_pts = [(float(x), float(y)) for (x, y) in (snap.get("polygon_pts") or st.polygon_pts or [])]
    seg = snap.get("laser_segment_index")
    st.laser_segment_index = int(seg) if seg is not None else None
    st.laser_segment_info = _compute_laser_segment_info(st.open_pts, st.laser_segment_index)
    try:
        if "laser_position_mm" in snap:
            st.laser_position_mm = _clamp_laser_position_mm(snap.get("laser_position_mm"), st.laser_segment_info)
        elif "laser_position_pct" in snap:
            # Rückwärtskompatibilität für ältere Snapshots (% auf Segmentlänge).
            pct = float(snap.get("laser_position_pct", 50.0))
            seg_len = float((st.laser_segment_info or {}).get("segment_length_mm", 0.0))
            st.laser_position_mm = _clamp_laser_position_mm(seg_len * (pct / 100.0), st.laser_segment_info)
        else:
            st.laser_position_mm = _default_laser_position_mm(st.laser_segment_info)
    except Exception:
        st.laser_position_mm = _default_laser_position_mm(st.laser_segment_info)
    mseg = snap.get("mossgummi_segment_index")
    st.mossgummi_segment_index = int(mseg) if mseg is not None else None
    moss_info = _compute_segment_position_info(st.open_pts, st.mossgummi_segment_index)
    if moss_info is not None and moss_info.get("segment_index") is not None:
        st.mossgummi_segment_index = int(moss_info["segment_index"])
    else:
        st.mossgummi_segment_index = None
    try:
        st.mossgummi_position_mm = _clamp_mossgummi_position_mm(
            snap.get("mossgummi_position_mm"),
            moss_info,
        )
    except Exception:
        st.mossgummi_position_mm = _default_mossgummi_position_mm(moss_info)
    st.montageart = _normalize_montageart(snap.get("montageart"))
    st.laser_entries = _normalize_feature_entries(
        st.open_pts,
        snap.get("laser_entries"),
    )
    st.mossgummi_entries = _normalize_feature_entries(
        st.open_pts,
        snap.get("mossgummi_entries"),
        mossgummi=True,
    )
    st.klebegummi_start_mm = float(snap.get("klebegummi_start_mm", MOSSGUMMI_EXTRA_START_MM))
    _sync_legacy_feature_fields(st)

    _sync_edit_model_from_workspace()
    _refresh_polygonfirst_workspace_outputs(show_preview=True)
    _open_polygon_edit_panel(st.open_dxf, st.frame_aligned, st.open_overlay_png)
    if _interactive_node_editor is not None and _interactive_node_editor.is_alive():
        try:
            axis_x = float(roc.estimate_vertical_symmetry_axis_x(st.frame_pts))
        except Exception:
            frame_arr = _points_to_array(st.frame_pts)
            axis_x = float(np.mean(frame_arr[:, 0])) if len(frame_arr) else 0.0
        closed_ref = list(st.reference_closed_polygon_pts or st.closed_polygon_pts or [])
        fem_closed = _current_project_fem_closed_points()
        fix_segment_index = _find_fix_segment_pos(st.open_pts, st.polygon_pts, st.frame_pts)
        _interactive_node_editor.set_data(
            st.frame_pts,
            st.open_pts,
            closed_ref,
            fem_closed,
            axis_x,
            fix_segment_index,
            mossgummi_segment_index=getattr(st, "mossgummi_segment_index", None),
            mossgummi_position_mm=getattr(st, "mossgummi_position_mm", None),
            scan_mossgummi_points=getattr(st, "scan_mossgummi_points", None),
            scan_kante_points=getattr(st, "scan_kante_points", None),
        )
    append_log("↩️ Letzte Änderung zurückgenommen.\n")
    return True


def _reset_main_edit_state():
    """Setzt den Edit-Status zurück (z.B. beim Wechsel des Schlosses)."""
    global _poly_edit_model, _poly_edit_base_points, _workspace_undo_stack
    global polygonfirst_state
    try:
        roc.EXTRA_MID_BEND = False
        roc.MAIN_EDIT_VALUES = None
        roc.MAIN_EDIT_APPLY = False
        roc.MAIN_EDIT_MODEL = None
        roc.MAIN_EDIT_BASE_POINTS = None
        roc.MAIN_EDIT_ON_RESET = None
    except Exception:
        pass
    _poly_edit_model = None
    _poly_edit_base_points = None
    polygonfirst_state = None
    _close_interactive_node_editor()
    _workspace_undo_stack = []
    _clear_output_preview_browser()
    if edit_panel_frame is not None:
        for child in edit_panel_frame.winfo_children():
            child.destroy()


def _stack_preview_pngs(top_png: Path, bottom_png: Path, out_png: Path) -> Path | None:
    if not PIL_AVAILABLE:
        return None
    if not top_png or not bottom_png:
        return None
    if not top_png.exists() or not bottom_png.exists():
        return None
    try:
        img_top = Image.open(top_png)
        img_bottom = Image.open(bottom_png)
        target_w = max(img_top.width, img_bottom.width)
        if img_top.width != target_w:
            scale = target_w / max(1, img_top.width)
            img_top = img_top.resize((target_w, int(img_top.height * scale)), Image.LANCZOS)
        if img_bottom.width != target_w:
            scale = target_w / max(1, img_bottom.width)
            img_bottom = img_bottom.resize((target_w, int(img_bottom.height * scale)), Image.LANCZOS)
        out_h = img_top.height + img_bottom.height
        stacked = Image.new("RGB", (target_w, out_h), (255, 255, 255))
        stacked.paste(img_top, (0, 0))
        stacked.paste(img_bottom, (0, img_top.height))
        out_png.parent.mkdir(parents=True, exist_ok=True)
        stacked.save(out_png)
        top_scale = _load_png_scale_meta(top_png)
        bottom_scale = _load_png_scale_meta(bottom_png)
        if top_scale is not None and bottom_scale is not None:
            if abs(top_scale - bottom_scale) <= 1e-6:
                _write_png_scale_meta(out_png, top_scale, source="stacked")
            else:
                # Unterschiedliche Teil-Maßstäbe: für Messfunktion den oberen übernehmen.
                _write_png_scale_meta(out_png, top_scale, source="stacked_top")
        elif top_scale is not None:
            _write_png_scale_meta(out_png, top_scale, source="stacked_top_only")
        elif bottom_scale is not None:
            _write_png_scale_meta(out_png, bottom_scale, source="stacked_bottom_only")
        return out_png
    except Exception:
        return None


def _points_to_list(points) -> list[tuple[float, float]]:
    if points is None:
        return []
    return [(float(p[0]), float(p[1])) for p in points]


def _points_to_array(points) -> np.ndarray:
    if points is None:
        return np.zeros((0, 2), dtype=float)
    return np.array(points, dtype=float)


def _compute_polygon_scale_anchor(
    polygon_pts: list[tuple[float, float]],
    frame_pts: list[tuple[float, float]],
) -> tuple[float, float]:
    frame_arr = _points_to_array(frame_pts)
    poly_arr = _points_to_array(polygon_pts)
    if len(poly_arr) == 0:
        return 0.0, 0.0

    try:
        axis_x = float(roc.estimate_vertical_symmetry_axis_x(frame_pts))
    except Exception:
        axis_x = float(np.mean(frame_arr[:, 0])) if len(frame_arr) else float(np.mean(poly_arr[:, 0]))

    try:
        if hasattr(roc, "_find_fix_idx"):
            fix_idx = int(
                roc._find_fix_idx(
                    [(float(x), float(y)) for (x, y) in poly_arr.tolist()],
                    axis_x,
                )
            )
        else:
            raise RuntimeError("roc._find_fix_idx nicht verfügbar")
    except Exception:
        fix_idx = min(
            range(len(poly_arr)),
            key=lambda i: (float(poly_arr[i, 1]), abs(float(poly_arr[i, 0]) - axis_x)),
        )
    return axis_x + float(FIXPOINT_OFFSET_X_MM), float(poly_arr[fix_idx, 1]) + float(FIXPOINT_OFFSET_Y_MM)


def _scale_points_about_anchor(
    points: list[tuple[float, float]],
    axis_x: float,
    pivot_y: float,
    sx: float,
    sy: float,
) -> list[tuple[float, float]]:
    out: list[tuple[float, float]] = []
    for x, y in points:
        out.append(
            (
                axis_x + (float(x) - axis_x) * float(sx),
                pivot_y + (float(y) - pivot_y) * float(sy),
            )
        )
    return out


def _extract_polygon_body_from_open(open_points: list[tuple[float, float]]) -> list[tuple[float, float]] | None:
    if not open_points or len(open_points) < 7:
        return None
    body = [(float(x), float(y)) for (x, y) in open_points[2:-2]]
    if len(body) < 3:
        return None
    if math.hypot(body[0][0] - body[-1][0], body[0][1] - body[-1][1]) <= 1e-9:
        body = body[:-1]
    return body if len(body) >= 3 else None


def _reanchor_open_contour_to_fixpoint(
    open_points: list[tuple[float, float]],
    polygon_pts: list[tuple[float, float]],
    frame_pts: list[tuple[float, float]],
) -> tuple[list[tuple[float, float]], bool]:
    if not open_points or len(open_points) < 2 or not polygon_pts or not frame_pts:
        return list(open_points), False

    axis_x, pivot_y = _compute_polygon_scale_anchor(polygon_pts, frame_pts)
    target_anchor = (float(axis_x), float(pivot_y))

    # Suche nur auf dem Wirbelsäulen-Segment, damit ein verzerrtes Polygon
    # den Anker nicht fälschlicherweise an eine Armspitze legt (→ "fliegt auseinander").
    spine_seg_idx = _find_fix_segment_pos(open_points, polygon_pts, frame_pts)
    if spine_seg_idx is not None and spine_seg_idx + 1 < len(open_points):
        nearest = _nearest_point_on_segment(
            target_anchor,
            open_points[spine_seg_idx],
            open_points[spine_seg_idx + 1],
        )
    else:
        nearest, _ = _nearest_point_on_polyline(target_anchor, open_points)
        if nearest is None:
            return list(open_points), False

    dx = float(target_anchor[0] - nearest[0])
    dy = float(target_anchor[1] - nearest[1])
    if not math.isfinite(dx) or not math.isfinite(dy):
        return list(open_points), False
    if abs(dx) <= 1e-9 and abs(dy) <= 1e-9:
        return list(open_points), False
    if math.hypot(dx, dy) > 30.0:
        return list(open_points), False

    shifted = [(float(x) + dx, float(y) + dy) for (x, y) in open_points]
    return shifted, True


def _find_fix_segment_pos(
    open_points: list[tuple[float, float]],
    polygon_pts: list[tuple[float, float]],
    frame_pts: list[tuple[float, float]],
) -> int | None:
    if not open_points or len(open_points) < 2 or not polygon_pts or not frame_pts:
        return None
    axis_x, pivot_y = _compute_polygon_scale_anchor(polygon_pts, frame_pts)
    target_anchor = (float(axis_x), float(pivot_y))
    best_idx = None
    best_d2 = None
    for i in range(len(open_points) - 1):
        q = _nearest_point_on_segment(target_anchor, open_points[i], open_points[i + 1])
        d2 = (target_anchor[0] - q[0]) ** 2 + (target_anchor[1] - q[1]) ** 2
        if best_d2 is None or d2 < best_d2:
            best_d2 = d2
            best_idx = i
    return int(best_idx) if best_idx is not None else None


def _collapse_open_bends_with_hard_min(
    points: list[tuple[float, float]],
    collapse_min_bend_deg: float | None = None,
) -> list[tuple[float, float]]:
    if not points or len(points) <= 2:
        return list(points or [])
    if not hasattr(rp, "collapse_small_open_bends"):
        return list(points)

    thr = float(OPEN_HARD_MIN_BEND_DEG)
    if collapse_min_bend_deg is not None:
        try:
            user_thr = float(collapse_min_bend_deg)
            if math.isfinite(user_thr) and user_thr > thr:
                thr = user_thr
        except Exception:
            pass
    if thr <= 0.0:
        return list(points)

    collapsed = rp.collapse_small_open_bends(
        _points_to_array(points),
        min_bend_deg=float(thr),
    )
    return _points_to_list(collapsed)


def _build_polygonfirst_open_unsymmetric_from_symmetric_rules(
    polygon_pts: list[tuple[float, float]],
    frame_pts: list[tuple[float, float]],
    axis,
    side_flag: str,
    bend_mode: str = "frame_width",
    collapse_min_bend_deg: float | None = 10.0,
) -> list[tuple[float, float]]:
    poly_np = _points_to_array(polygon_pts)
    if bend_mode == "axis_only" and hasattr(rp, "compute_bent_lock_feature_segments_world_axis_only"):
        _bent_lock_segments, bend_info = rp.compute_bent_lock_feature_segments_world_axis_only(
            poly_np,
            axis,
            side_flag,
            total_len_mm=LOCK_FEATURE_TOTAL_LEN_MM,
            center_gap_mm=LOCK_FEATURE_CENTER_GAP_MM,
            inner_wing_mm=LOCK_FEATURE_INNER_WING_MM,
            axis_target_offset_mm=1.5,
        )
        poly_open = rp.build_polygon_with_lock_feature_world(
            poly_np,
            axis,
            side_flag,
            bend_info=bend_info,
            total_len_mm=LOCK_FEATURE_TOTAL_LEN_MM,
            center_gap_mm=LOCK_FEATURE_CENTER_GAP_MM,
            inner_wing_mm=LOCK_FEATURE_INNER_WING_MM,
        )
        poly_open = _collapse_open_bends_with_hard_min(
            _points_to_list(poly_open),
            collapse_min_bend_deg=collapse_min_bend_deg,
        )
        poly_open, _ = _reanchor_open_contour_to_fixpoint(
            _points_to_list(poly_open),
            polygon_pts,
            frame_pts,
        )
        return _points_to_list(poly_open)

    geo = rp._lock_feature_local_geometry(
        poly_np,
        axis,
        side_flag,
        total_len_mm=LOCK_FEATURE_TOTAL_LEN_MM,
        center_gap_mm=LOCK_FEATURE_CENTER_GAP_MM,
        inner_wing_mm=LOCK_FEATURE_INNER_WING_MM,
    )
    if geo is None:
        return list(polygon_pts)

    base_world = rp.build_polygon_with_lock_feature_world(
        poly_np,
        axis,
        side_flag,
        bend_info=None,
        total_len_mm=LOCK_FEATURE_TOTAL_LEN_MM,
        center_gap_mm=LOCK_FEATURE_CENTER_GAP_MM,
        inner_wing_mm=LOCK_FEATURE_INNER_WING_MM,
    )
    base_local, origin, R = rp.to_axis_frame(base_world, axis)
    if len(base_local) < 6:
        return _points_to_list(base_world)

    x_opp = float(geo["x_left"] if side_flag != "o" else geo["x_right"])
    pivot = np.array([x_opp, 0.0], dtype=float)
    i_left = 1
    i_right = len(base_local) - 2

    frame_local, _, _ = rp.to_axis_frame(poly_np, axis)
    half_w = 0.5 * (float(np.max(frame_local[:, 1])) - float(np.min(frame_local[:, 1])))
    target_left = float(base_local[i_left, 1] + half_w)
    target_right = float(base_local[i_right, 1] - half_w)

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

    left_arm_base = base_local[i_seg::-1].copy()
    right_arm_base = base_local[i_seg + 1 :].copy()
    if len(left_arm_base) < 2 or len(right_arm_base) < 2:
        return _points_to_list(base_world)

    def _apply_arm_bends(points: np.ndarray, delta_deg: float) -> np.ndarray:
        out = points.copy()
        seg_count = len(out) - 1
        for j in range(seg_count):
            t_rel = j / max(1, seg_count - 1)
            weight = 1.0 - 0.7 * t_rel
            beta = float(delta_deg) * weight
            if abs(beta) < 1e-12:
                continue
            pj = out[j]
            for k in range(j + 1, seg_count + 1):
                out[k] = rp._rotate_point_2d(out[k], pj, beta)
        return out

    def _build_bent(theta_left: float, theta_right: float) -> np.ndarray:
        la = _apply_arm_bends(left_arm_base, theta_left)
        ra = _apply_arm_bends(right_arm_base, theta_right)
        b = base_local.copy()
        b[: i_seg + 1] = la[::-1]
        b[i_seg + 1 :] = ra
        return b

    if len(base_local) > 6:
        core_idx = np.arange(2, len(base_local) - 2, dtype=int)
    else:
        core_idx = np.arange(0, len(base_local), dtype=int)
    base_side_vals = base_local[core_idx, 0] - pivot[0]
    med = float(np.median(base_side_vals)) if len(base_side_vals) else 0.0
    if abs(med) > 1e-9:
        side_sign = -1.0 if med < 0.0 else 1.0
    else:
        side_sign = -1.0 if side_flag != "o" else 1.0
    side_tol_mm = 0.2

    def _side_violation_mm(trial: np.ndarray) -> float:
        vals = trial[core_idx, 0] - pivot[0]
        if side_sign < 0.0:
            return max(0.0, float(np.max(vals)) - side_tol_mm)
        return max(0.0, float(np.max(-vals)) - side_tol_mm)

    best_left = 0.0
    best_left_err = float("inf")
    for theta in np.linspace(-60.0, 60.0, 481):
        trial = _build_bent(float(theta), 0.0)
        if _side_violation_mm(trial) > 0.0:
            continue
        err = abs(float(trial[i_left, 1]) - target_left)
        if err < best_left_err:
            best_left_err = err
            best_left = float(theta)

    best_right = 0.0
    best_right_err = float("inf")
    for theta in np.linspace(-60.0, 60.0, 481):
        trial = _build_bent(best_left, float(theta))
        if _side_violation_mm(trial) > 0.0:
            continue
        err = abs(float(trial[i_right, 1]) - target_right)
        if err < best_right_err:
            best_right_err = err
            best_right = float(theta)

    bent_local = _build_bent(
        best_left if np.isfinite(best_left_err) else 0.0,
        best_right if np.isfinite(best_right_err) else 0.0,
    )
    if _side_violation_mm(bent_local) > 0.0:
        bent_local = base_local.copy()

    poly_open = rp.from_axis_frame(bent_local, origin, R)
    poly_open = _collapse_open_bends_with_hard_min(_points_to_list(poly_open), collapse_min_bend_deg)
    poly_open, _ = _reanchor_open_contour_to_fixpoint(
        _points_to_list(poly_open),
        polygon_pts,
        frame_pts,
    )
    return _points_to_list(poly_open)


def _build_polygonfirst_open_from_polygon(
    polygon_pts: list[tuple[float, float]],
    frame_pts: list[tuple[float, float]],
    axis,
    side_flag: str,
    bend_mode: str = "frame_width",
    collapse_min_bend_deg: float | None = 10.0,
) -> list[tuple[float, float]]:
    if not ENFORCE_OPEN_SYMMETRY:
        return _build_polygonfirst_open_unsymmetric_from_symmetric_rules(
            polygon_pts,
            frame_pts,
            axis,
            side_flag,
            bend_mode=bend_mode,
            collapse_min_bend_deg=collapse_min_bend_deg,
        )

    poly_np = _points_to_array(polygon_pts)
    if bend_mode == "axis_only" and hasattr(rp, "compute_bent_lock_feature_segments_world_axis_only"):
        bent_lock_segments, bend_info = rp.compute_bent_lock_feature_segments_world_axis_only(
            poly_np,
            axis,
            side_flag,
            total_len_mm=LOCK_FEATURE_TOTAL_LEN_MM,
            center_gap_mm=LOCK_FEATURE_CENTER_GAP_MM,
            inner_wing_mm=LOCK_FEATURE_INNER_WING_MM,
            axis_target_offset_mm=1.5,
        )
    else:
        bent_lock_segments, bend_info = rp.compute_bent_lock_feature_segments_world(
            poly_np,
            axis,
            side_flag,
            total_len_mm=LOCK_FEATURE_TOTAL_LEN_MM,
            center_gap_mm=LOCK_FEATURE_CENTER_GAP_MM,
            inner_wing_mm=LOCK_FEATURE_INNER_WING_MM,
        )
    poly_open = rp.build_polygon_with_lock_feature_world(
        poly_np,
        axis,
        side_flag,
        bend_info=bend_info,
        total_len_mm=LOCK_FEATURE_TOTAL_LEN_MM,
        center_gap_mm=LOCK_FEATURE_CENTER_GAP_MM,
        inner_wing_mm=LOCK_FEATURE_INNER_WING_MM,
    )
    poly_open = _collapse_open_bends_with_hard_min(
        _points_to_list(poly_open),
        collapse_min_bend_deg=collapse_min_bend_deg,
    )

    try:
        axis_x_final = float(roc.estimate_vertical_symmetry_axis_x(frame_pts))
    except Exception:
        frame_arr = _points_to_array(frame_pts)
        axis_x_final = float(np.mean(frame_arr[:, 0])) if len(frame_arr) else 0.0
    if ENFORCE_OPEN_SYMMETRY:
        poly_open = _enforce_open_symmetry_about_axis(poly_open, axis_x_final)
    poly_open = _collapse_open_bends_with_hard_min(
        _points_to_list(poly_open),
        collapse_min_bend_deg=collapse_min_bend_deg,
    )
    poly_open, _ = _reanchor_open_contour_to_fixpoint(
        _points_to_list(poly_open),
        polygon_pts,
        frame_pts,
    )
    return _points_to_list(poly_open)


def _build_polygonfirst_closed_polygon_with_lock(
    polygon_pts: list[tuple[float, float]],
    axis,
    side_flag: str,
) -> list[tuple[float, float]]:
    if not polygon_pts:
        return []
    try:
        poly_np = _points_to_array(polygon_pts)
        pts_local, origin, R = rp.to_axis_frame(poly_np, axis)
        geo = rp._lock_feature_local_geometry(
            poly_np,
            axis,
            side_flag,
            total_len_mm=LOCK_FEATURE_TOTAL_LEN_MM,
            center_gap_mm=LOCK_FEATURE_CENTER_GAP_MM,
            inner_wing_mm=LOCK_FEATURE_INNER_WING_MM,
        )
        if geo is None:
            return list(polygon_pts)
        chain_local = np.array(
            [
                geo["top_chain"][2],
                geo["top_chain"][1],
                geo["top_chain"][0],
                geo["bot_chain"][0],
                geo["bot_chain"][1],
                geo["bot_chain"][2],
            ],
            dtype=float,
        )
        with_lock_local = rp._replace_lock_edge_with_chain(pts_local, chain_local, side_flag)
        return _points_to_list(rp.from_axis_frame(with_lock_local, origin, R))
    except Exception:
        return list(polygon_pts)


def _open_chain_from_closed_polygon_with_lock(
    closed_points: list[tuple[float, float]],
) -> list[tuple[float, float]] | None:
    if not closed_points or len(closed_points) < 4:
        return None

    pts = [(float(x), float(y)) for (x, y) in closed_points]
    n = len(pts)
    best_i = None
    best_d = None
    for i in range(n):
        j = (i + 1) % n
        d = math.hypot(pts[j][0] - pts[i][0], pts[j][1] - pts[i][1])
        if best_d is None or d < best_d:
            best_d = d
            best_i = i
    if best_i is None:
        return None

    a_idx = int(best_i)
    b_idx = int((best_i + 1) % n)
    top_idx = a_idx if pts[a_idx][1] >= pts[b_idx][1] else b_idx
    bot_idx = b_idx if top_idx == a_idx else a_idx

    out: list[tuple[float, float]] = []
    k = top_idx
    while True:
        out.append(pts[k])
        if k == bot_idx:
            break
        k = (k - 1) % n
        if len(out) > n + 1:
            return None
    return out if len(out) >= 2 else None


def _reconstruct_closed_polygon_with_lock_from_open(
    open_points: list[tuple[float, float]],
    target_gap_mm: float | None = None,
) -> list[tuple[float, float]]:
    if not open_points or len(open_points) < 6:
        return list(open_points)

    pts = [tuple(map(float, p)) for p in open_points]
    top_free = pts[0]
    top_inner = pts[1]
    bot_inner = pts[-2]
    bot_free = pts[-1]

    l_top = math.hypot(top_free[0] - top_inner[0], top_free[1] - top_inner[1])
    l_bot = math.hypot(bot_free[0] - bot_inner[0], bot_free[1] - bot_inner[1])
    if l_top <= 1e-9 or l_bot <= 1e-9:
        return list(pts)
    if target_gap_mm is None:
        target_gap_mm = float(LOCK_FEATURE_CENTER_GAP_MM)

    avg_dx = ((top_free[0] - top_inner[0]) + (bot_free[0] - bot_inner[0])) * 0.5
    sign_x = 1.0 if avg_dx >= 0.0 else -1.0

    if sign_x >= 0.0:
        x_low = max(top_inner[0], bot_inner[0])
        x_high = min(top_inner[0] + l_top, bot_inner[0] + l_bot)
    else:
        x_low = max(top_inner[0] - l_top, bot_inner[0] - l_bot)
        x_high = min(top_inner[0], bot_inner[0])

    def _eval_for_x(xc: float) -> tuple[float, tuple[float, float], tuple[float, float]] | None:
        dx_top = xc - top_inner[0]
        dx_bot = xc - bot_inner[0]
        if abs(dx_top) > l_top + 1e-9 or abs(dx_bot) > l_bot + 1e-9:
            return None
        y_top = top_inner[1] + math.sqrt(max(0.0, l_top * l_top - dx_top * dx_top))
        y_bot = bot_inner[1] - math.sqrt(max(0.0, l_bot * l_bot - dx_bot * dx_bot))
        gap = y_top - y_bot
        return gap, (xc, y_top), (xc, y_bot)

    best_top = top_free
    best_bot = bot_free
    best_err = None

    if x_high >= x_low:
        if abs(x_high - x_low) <= 1e-9:
            cand = _eval_for_x(0.5 * (x_low + x_high))
            if cand is not None:
                gap, tf, bf = cand
                best_top, best_bot = tf, bf
        else:
            for i in range(241):
                xc = x_low + (x_high - x_low) * (i / 240.0)
                cand = _eval_for_x(xc)
                if cand is None:
                    continue
                gap, tf, bf = cand
                err = abs(gap - float(target_gap_mm))
                if best_err is None or err < best_err:
                    best_err = err
                    best_top, best_bot = tf, bf

    closed = list(pts)
    closed[0] = best_top
    closed[-1] = best_bot
    return closed


def _sync_edit_model_from_workspace() -> None:
    global _poly_edit_model, _poly_edit_base_points
    if polygonfirst_state is None or not polygonfirst_state.open_pts:
        _poly_edit_model = None
        _poly_edit_base_points = None
        return

    _poly_edit_base_points = list(polygonfirst_state.open_pts)
    _poly_edit_model = _build_full_segment_edit_model(_poly_edit_base_points)
    if _poly_edit_model is not None and hasattr(roc, "_build_main_edit_model_from_kp") and _poly_edit_model.get("kp_indices"):
        rebuilt = roc._build_main_edit_model_from_kp(
            _poly_edit_base_points,
            _poly_edit_model["kp_indices"],
            _poly_edit_model.get("mid_bend_idx"),
        )
        if rebuilt is not None:
            _poly_edit_model = rebuilt


def _refresh_polygonfirst_workspace_outputs(show_preview: bool = True) -> Path | None:
    global last_open_dxf, last_frame_dxf, last_open_overlay_png, last_preview_png
    if polygonfirst_state is None:
        return None

    state = polygonfirst_state
    state.open_pts = _collapse_open_bends_with_hard_min(
        list(state.open_pts),
        collapse_min_bend_deg=state.collapse_min_bend_deg,
    )
    state.open_pts, _ = _reanchor_open_contour_to_fixpoint(
        list(state.open_pts),
        state.polygon_pts,
        state.frame_pts,
    )
    state.frame_aligned.parent.mkdir(parents=True, exist_ok=True)
    state.closed_polygon_pts = _reconstruct_closed_polygon_with_lock_from_open(state.open_pts)
    _sync_legacy_feature_fields(state)
    state.laser_segment_info = _compute_laser_segment_info(state.open_pts, state.laser_segment_index)
    state.laser_segment_index = (
        int(state.laser_segment_info["segment_index"])
        if state.laser_segment_info is not None and state.laser_segment_info.get("segment_index") is not None
        else None
    )
    state.laser_position_mm = _clamp_laser_position_mm(
        getattr(
            state,
            "laser_position_mm",
            _default_laser_position_mm(state.laser_segment_info),
        ),
        state.laser_segment_info,
    )
    moss_info = _compute_segment_position_info(
        state.open_pts,
        getattr(state, "mossgummi_segment_index", None),
    )
    state.mossgummi_segment_index = (
        int(moss_info["segment_index"])
        if moss_info is not None and moss_info.get("segment_index") is not None
        else None
    )
    state.mossgummi_position_mm = _clamp_mossgummi_position_mm(
        getattr(
            state,
            "mossgummi_position_mm",
            _default_mossgummi_position_mm(moss_info),
        ),
        moss_info,
    )
    try:
        state.open_pts_axis_only = _build_polygonfirst_open_from_polygon(
            state.polygon_pts,
            state.frame_pts,
            state.axis,
            state.side_flag,
            bend_mode="axis_only",
            collapse_min_bend_deg=state.collapse_min_bend_deg,
        )
    except Exception:
        pass
    polygon_with_lock = list(state.closed_polygon_pts)
    rp.save_polygon_to_dxf(str(state.frame_aligned), _points_to_array(state.frame_pts), close=True)
    rp.save_polygon_to_dxf(str(state.polygon_dxf), _points_to_array(polygon_with_lock), close=True)
    rp.save_polygon_to_dxf(str(state.open_dxf), _points_to_array(state.open_pts), close=False)
    _save_polygonfirst_open_overlay(
        state.frame_aligned,
        state.open_pts,
        state.open_overlay_png,
        state.open_pts_axis_only,
        state.laser_segment_index,
        laser_position_mm=float(getattr(state, "laser_position_mm", _default_laser_position_mm(state.laser_segment_info))),
        mossgummi_segment_index=state.mossgummi_segment_index,
        mossgummi_position_mm=float(getattr(state, "mossgummi_position_mm", _default_mossgummi_position_mm(moss_info))),
    )

    last_open_dxf = state.open_dxf
    last_frame_dxf = state.frame_aligned
    last_open_overlay_png = state.open_overlay_png
    last_preview_png = state.open_overlay_png
    if show_preview and last_preview_png is not None:
        show_image_in_gui(last_preview_png)
    return last_preview_png


def _show_polygonfirst_workspace_preview() -> None:
    if polygonfirst_state is not None:
        if polygonfirst_state.open_overlay_png.exists():
            show_image_in_gui(polygonfirst_state.open_overlay_png)
            return
    _show_open_overlay_preview()


def _save_fig_supersampled(fig, ax, out_png: Path, dpi: int = 200, scale: int = 2, source: str | None = None):
    """Speichert eine Matplotlib-Figur supersampled und schreibt mm/px-Meta."""
    out_png = Path(out_png)
    out_png.parent.mkdir(parents=True, exist_ok=True)
    mm_per_px = _compute_mm_per_px_from_axes(ax, fig)
    if not PIL_AVAILABLE:
        fig.savefig(out_png, dpi=max(1, int(dpi * scale)))
        if mm_per_px is not None:
            _write_png_scale_meta(out_png, mm_per_px / max(1, scale), source=source or "supersample")
        return
    try:
        tmp_path = out_png.with_name(out_png.stem + "_hires.png")
        fig.savefig(tmp_path, dpi=max(1, int(dpi * scale)))
        img = Image.open(tmp_path)
        target_w = max(1, int(img.width / max(1, scale)))
        target_h = max(1, int(img.height / max(1, scale)))
        img = img.resize((target_w, target_h), Image.LANCZOS)
        img.save(out_png)
        try:
            tmp_path.unlink()
        except Exception:
            pass
        if mm_per_px is not None:
            _write_png_scale_meta(out_png, mm_per_px, source=source or "supersample")
    except Exception:
        fig.savefig(out_png, dpi=dpi)
        if mm_per_px is not None:
            _write_png_scale_meta(out_png, mm_per_px, source=source or "supersample_fallback")


# Hilfsfunktion zum Finden des besten Overlay-PNGs
def _find_latest_png_with_patterns(search_dirs: list[Path], patterns: list[str]) -> Path | None:
    """Sucht rekursiv in mehreren Ordnern nach PNGs, priorisiert nach Patterns und Änderungszeit."""
    all_pngs: list[Path] = []
    for d in search_dirs:
        if not d or not d.exists():
            continue
        try:
            all_pngs.extend(d.rglob("*.png"))
        except Exception:
            continue
    if not all_pngs:
        return None

    def priority(p: Path) -> tuple[int, float]:
        name = p.name.lower()
        for i, pat in enumerate(patterns):
            if Path(name).match(pat.lower()):
                return (i, -p.stat().st_mtime)
        return (len(patterns), -p.stat().st_mtime)

    return min(all_pngs, key=priority, default=None)


def _find_latest_dxf_with_patterns(search_dirs: list[Path], patterns: list[str]) -> Path | None:
    """Sucht rekursiv in mehreren Ordnern nach DXFs, priorisiert nach Patterns und Änderungszeit."""
    all_dxfs: list[Path] = []
    for d in search_dirs:
        if not d or not d.exists():
            continue
        try:
            all_dxfs.extend(d.rglob("*.dxf"))
        except Exception:
            continue
    if not all_dxfs:
        return None

    def priority(p: Path) -> tuple[int, float]:
        name = p.name.lower()
        for i, pat in enumerate(patterns):
            if Path(name).match(pat.lower()):
                return (i, -p.stat().st_mtime)
        return (len(patterns), -p.stat().st_mtime)

    return min(all_dxfs, key=priority, default=None)



# --- Hilfsfunktionen für externe Gerade-Biegung (externer Scriptaufruf) ---

def _find_latest_dxf(search_dirs: list[Path]) -> Path | None:
    """Findet die neueste DXF (rekursiv) in den Suchordnern."""
    all_dxfs: list[Path] = []
    for d in search_dirs:
        if not d or not d.exists():
            continue
        try:
            all_dxfs.extend(d.rglob("*.dxf"))
        except Exception:
            continue
    if not all_dxfs:
        return None
    return max(all_dxfs, key=lambda p: p.stat().st_mtime, default=None)


def _load_fem_module():
    global _fem_mod
    if _fem_mod is not None:
        return _fem_mod
    if not FEMTEST_SCRIPT.exists():
        append_log(f"⚠️ FEM-Skript nicht gefunden: {FEMTEST_SCRIPT}\n")
        return None
    spec = importlib.util.spec_from_file_location("femtest", FEMTEST_SCRIPT)
    if spec is None or spec.loader is None:
        append_log("⚠️ Konnte FEM-Modul nicht laden.\n")
        return None
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    try:
        spec.loader.exec_module(mod)
    except Exception as e:
        append_log(f"⚠️ FEM-Modul konnte nicht geladen werden: {e}\n")
        append_log("ℹ️ Bitte Python-Pakete prüfen: numpy, ezdxf, gmsh, meshio, shapely, matplotlib.\n")
        return None
    _fem_mod = mod
    return _fem_mod


def _load_beam_close_module():
    global _beam_close_mod
    if _beam_close_mod is not None:
        return _beam_close_mod
    if not BEAM_CLOSE_SCRIPT.exists():
        append_log(f"⚠️ Balkenmodell-Skript nicht gefunden: {BEAM_CLOSE_SCRIPT}\n")
        return None
    spec = importlib.util.spec_from_file_location("beam_close_model", BEAM_CLOSE_SCRIPT)
    if spec is None or spec.loader is None:
        append_log("⚠️ Konnte Balkenmodell nicht laden.\n")
        return None
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    _beam_close_mod = mod
    return _beam_close_mod


def _find_ccx() -> str | None:
    """Findet ccx (CalculiX) über ENV, PATH oder bekannte Installationspfade."""
    env_path = os.environ.get("CCX_PATH")
    if env_path and Path(env_path).exists():
        return env_path

    for name in ("ccx", "ccx.exe", "ccx_2.22", "ccx_2.22.exe", "ccx_2.21", "ccx_2.21.exe", "ccx_2.20", "ccx_2.20.exe"):
        found = shutil.which(name)
        if found:
            return found

    candidates = [
        "/opt/homebrew/Caskroom/miniforge/base/bin/ccx",
        "/opt/homebrew/bin/ccx",
        "/usr/local/bin/ccx",
        # Windows-Pfade
        r"C:\CalculiX\bin\ccx.exe",
        r"C:\CalculiX\ccx.exe",
        r"C:\Program Files\CalculiX\ccx.exe",
        r"C:\Program Files\CalculiX\bin\ccx.exe",
        r"C:\Program Files (x86)\CalculiX\ccx.exe",
        r"C:\Program Files (x86)\CalculiX\bin\ccx.exe",
        str(Path(__file__).parent / "ccx.exe"),
        str(Path(__file__).parent.parent.parent.parent / "ccx.exe"),
    ]
    for c in candidates:
        if Path(c).exists():
            return c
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


_FRD_FLOAT_RE = re.compile(r"[+-]?(?:\d+\.\d*|\.\d+|\d+)(?:[Ee][+-]\d{3})?")


def _parse_frd_node_values(line: str, min_values: int = 3) -> tuple[int, list[float]] | None:
    """Parse a CalculiX FRD node data row.

    FRD rows often glue the node id to a negative value, e.g.
    ``-1        26-4.94038E+001...``.  The node id field is fixed-width,
    but the numeric fields after it are safer to parse with a float regex.
    """
    if not line.lstrip().startswith("-1"):
        return None
    try:
        nid = int(line[3:13])
        rest = line[13:]
    except Exception:
        parts = line.strip().split(maxsplit=2)
        if len(parts) < 3:
            return None
        try:
            nid = int(parts[1])
        except Exception:
            return None
        rest = parts[2]
    nums = [float(m.group(0)) for m in _FRD_FLOAT_RE.finditer(rest)]
    if len(nums) < min_values:
        return None
    return nid, nums


def _read_frd_displacements(frd_path: Path) -> dict[int, tuple[float, float, float]]:
    """Liest grob die Verschiebungen (U) aus einer CalculiX .frd."""
    disp: dict[int, tuple[float, float, float]] = {}
    in_disp = False
    try:
        with open(frd_path, "r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                s = line.strip()
                if not s:
                    continue
                if s.startswith("-4") and ("DISP" in s or "DISPLAC" in s or "U " in s):
                    # neue Displacement-Section
                    disp = {}
                    in_disp = True
                    continue
                if in_disp and s.startswith("-3"):
                    in_disp = False
                    continue
                if in_disp and s.startswith("-1"):
                    try:
                        parsed = _parse_frd_node_values(line, min_values=3)
                        if parsed is None:
                            continue
                        nid, nums = parsed
                        ux = nums[0]
                        uy = nums[1]
                        uz = nums[2]
                        disp[nid] = (ux, uy, uz)
                    except Exception:
                        continue
        return disp
    except Exception:
        return {}


def _map_frd_disp_to_mesh(mesh, frd_disp: dict[int, tuple[float, float, float]]):
    """Mappt FRD-Disp (node_id->U) auf mesh.point-Reihenfolge (node_id-1)."""
    if not frd_disp:
        return None
    try:
        n = int(mesh.points.shape[0])
    except Exception:
        return None
    max_id = max(frd_disp.keys())
    if max_id > n:
        append_log(
            f"⚠️ FEM: FRD-NodeIDs max={max_id} > Mesh-Nodes={n} – Mapping nicht möglich.\n"
        )
        return None
    disp = np.zeros((n, 3), dtype=float)
    for nid, (ux, uy, uz) in frd_disp.items():
        idx = nid - 1
        if 0 <= idx < n:
            disp[idx, 0] = ux
            disp[idx, 1] = uy
            disp[idx, 2] = uz
    return disp


def _extract_surface_tris_from_mesh(mesh) -> np.ndarray | None:
    tris: list[np.ndarray] = []
    for cell in getattr(mesh, "cells", []):
        ctype = str(getattr(cell, "type", "")).lower()
        data = np.asarray(getattr(cell, "data", []), dtype=int)
        if data.ndim != 2 or data.shape[0] == 0:
            continue
        if ctype in ("triangle", "tri") and data.shape[1] >= 3:
            tris.append(np.asarray(data[:, :3], dtype=int))
        elif ctype in ("quad", "quadrilateral") and data.shape[1] >= 4:
            q = np.asarray(data[:, :4], dtype=int)
            tris.append(np.column_stack([q[:, 0], q[:, 1], q[:, 2]]))
            tris.append(np.column_stack([q[:, 0], q[:, 2], q[:, 3]]))
    if not tris:
        return None
    try:
        return np.vstack(tris).astype(int, copy=False)
    except Exception:
        return None


def _plot_fem_deformed_png(
    frd_path: Path,
    frame_dxf: Path,
    lock_dxf: Path,
    out_png: Path,
    fem_mod,
    laser_segment_index: int | None = None,
    laser_position_mm: float | None = None,
    mossgummi_segment_index: int | None = None,
    mossgummi_position_mm: float | None = None,
) -> bool:
    if not MATPLOTLIB_AVAILABLE:
        append_log("⚠️ Matplotlib fehlt – kann FEM-PNG nicht erzeugen.\n")
        return False

    try:
        import meshio  # type: ignore
    except Exception:
        append_log("⚠️ meshio fehlt – FEM-Resultat kann nicht gelesen werden.\n")
        return False

    try:
        mesh = meshio.read(str(frd_path))
    except Exception as e:
        # Fallbacks für .frd
        try:
            mesh = meshio.read(str(frd_path), file_format="calculix")
        except Exception:
            try:
                mesh = meshio.read(str(frd_path), file_format="frd")
            except Exception as e2:
                # Letzter Fallback: undeformiertes Mesh aus .inp (falls vorhanden)
                inp_path = frd_path.with_suffix(".inp")
                if inp_path.exists():
                    try:
                        mesh = meshio.read(str(inp_path))
                        append_log("ℹ️ FEM-Fallback: undeformiertes Mesh aus .inp.\n")
                    except Exception:
                        try:
                            mesh = meshio.read(str(inp_path), file_format="abaqus")
                            append_log("ℹ️ FEM-Fallback: undeformiertes Mesh aus .inp (abaqus).\n")
                        except Exception:
                            append_log(f"⚠️ FEM-Resultat konnte nicht gelesen werden: {e2}\n")
                            return False
                else:
                    append_log(f"⚠️ FEM-Resultat konnte nicht gelesen werden: {e2}\n")
                    return False

    frd_disp = {}
    if frd_path.exists():
        frd_disp = _read_frd_displacements(frd_path)
        if frd_disp:
            max_mag = max(math.hypot(v[0], v[1]) for v in frd_disp.values())
            append_log(f"ℹ️ FEM: max |U| aus FRD-Parser = {max_mag:.6f} mm (n={len(frd_disp)})\n")

    # Displacement-Array finden
    disp = None
    for key, arr in getattr(mesh, "point_data", {}).items():
        k = key.lower()
        if "disp" in k or k == "u" or k.startswith("u"):
            disp = arr
            break
    if disp is None and frd_disp:
        disp = _map_frd_disp_to_mesh(mesh, frd_disp)
        if disp is not None:
            append_log("ℹ️ FEM: Verschiebungen aus FRD gemappt (node_id-1).\n")
    mesh_pts_xy = mesh.points[:, :2]
    disp_xy = None
    if disp is None:
        append_log("⚠️ Keine Verschiebungen in FEM-Resultat gefunden – zeige undeformiertes Mesh.\n")
        if not frd_disp:
            append_log("⚠️ FRD enthält keine DISP-Daten. Solver-Logauszug:\n")
            for ext in (".sta", ".dat", ".msg", ".log", ".cvg"):
                p = frd_path.with_suffix(ext)
                if p.exists():
                    tail = _tail_file(p, 25)
                    if tail:
                        append_log(f"\n--- {p.name} ---\n{tail}\n")
            spooles = frd_path.parent / "spooles.out"
            if spooles.exists():
                tail = _tail_file(spooles, 25)
                if tail:
                    append_log(f"\n--- {spooles.name} ---\n{tail}\n")
        pts_def = mesh_pts_xy
    else:
        disp_xy = disp[:, :2] if disp.shape[1] >= 2 else disp
        max_mag = float(np.linalg.norm(disp_xy, axis=1).max()) if disp_xy.size else 0.0
        append_log(f"ℹ️ FEM: max |U| aus Ergebnis = {max_mag:.6f} mm\n")
        pts_def = mesh_pts_xy + disp_xy

    tri = _extract_surface_tris_from_mesh(mesh)
    if tri is None:
        append_log("⚠️ Keine auswertbaren Flaechenelemente im FEM-Resultat.\n")
        return False
    meta = _load_frd_meta(frd_path)

    try:
        fig, ax = plt.subplots(figsize=(6, 5))
        main_boundary = None
        frame_pts_for_dist = None
        open_pts_deformed_for_table: list[tuple[float, float]] = []
        moss_rects_for_table: list[list[tuple[float, float]]] = []
        # Statt vollem Mesh: nur die Randkanten zeichnen (wirkt deutlich dünner)
        try:
            from matplotlib.collections import LineCollection
            edge_counts: dict[tuple[int, int], int] = {}
            for a, b, c in tri:
                for u, v in ((a, b), (b, c), (c, a)):
                    if u > v:
                        u, v = v, u
                    edge_counts[(u, v)] = edge_counts.get((u, v), 0) + 1
            segments = []
            for (u, v), cnt in edge_counts.items():
                if cnt == 1:
                    segments.append([pts_def[u], pts_def[v]])
            if segments:
                lc = LineCollection(
                    segments,
                    colors="#d62728",
                    linewidths=0.0667,
                    alpha=0.9,
                    antialiased=False,
                )
                ax.add_collection(lc)
            else:
                ax.triplot(pts_def[:, 0], pts_def[:, 1], tri, color="#d62728", linewidth=0.0333, alpha=0.9, antialiased=False)
        except Exception:
            ax.triplot(pts_def[:, 0], pts_def[:, 1], tri, color="#d62728", linewidth=0.0333, alpha=0.9, antialiased=False)

        try:
            main_boundary = _load_deformed_boundary_from_frd(frd_path)
            if main_boundary:
                ax.plot(
                    [p[0] for p in main_boundary],
                    [p[1] for p in main_boundary],
                    color="#d62728",
                    linewidth=0.22,
                    label="FEM gebogen",
                )
        except Exception:
            pass
        # Rahmen + offenes Schloss als Referenz
        open_pts = None
        if fem_mod is not None and hasattr(fem_mod, "poly_from_dxf"):
            try:
                frame_pts_for_dist = _load_closed_contour_dxf(frame_dxf) or roc.load_frame_main_polyline(frame_dxf)
            except Exception:
                frame_pts_for_dist = None
            try:
                frame_poly = fem_mod.poly_from_dxf(str(frame_dxf))
                x, y = frame_poly.exterior.xy
                ax.plot(x, y, "k", linewidth=0.0533, label="Rahmen", antialiased=False)
            except Exception:
                pass
            try:
                # Wichtig: gleicher Reader wie im Editor, damit Segmentindex/Spiegelung konsistent bleiben.
                try:
                    open_pts_src = roc.load_open_polyline_points(lock_dxf)
                except Exception:
                    open_pts_src = None
                if not open_pts_src and hasattr(fem_mod, "read_midline_points"):
                    open_pts_src = fem_mod.read_midline_points(str(lock_dxf))
                if open_pts_src:
                    open_pts = [(float(p[0]), float(p[1])) for p in open_pts_src]
                    if len(open_pts) >= 2 and open_pts[0] == open_pts[-1]:
                        open_pts = open_pts[:-1]
                    x = [p[0] for p in open_pts]
                    y = [p[1] for p in open_pts]
                    ax.plot(x, y, "--", linewidth=0.0533, label="Schloss offen", antialiased=False)
                    if len(open_pts) >= 2:
                        ax.scatter(
                            [open_pts[0][0], open_pts[-1][0]],
                            [open_pts[0][1], open_pts[-1][1]],
                            c="#1f77b4",
                            s=0.45,
                            marker="o",
                            label="Ende Mitte",
                        )
                else:
                    lock_poly = fem_mod.poly_from_dxf(str(lock_dxf))
                    x, y = lock_poly.exterior.xy
                    ax.plot(x, y, "--", linewidth=0.0533, label="Schloss offen", antialiased=False)
                    open_pts = list(lock_poly.exterior.coords)
            except Exception:
                pass

        try:
            if frame_pts_for_dist:
                scan_moss_points = (
                    list(getattr(polygonfirst_state, "scan_mossgummi_points", []) or [])
                    if polygonfirst_state is not None
                    else list(last_querschnitt_mossgummi_points)
                )
                scan_kante_points = (
                    list(getattr(polygonfirst_state, "scan_kante_points", []) or [])
                    if polygonfirst_state is not None
                    else list(last_querschnitt_kante_points)
                )
                scan_marker_positions = _draw_querschnitt_points_on_frame(
                    ax,
                    frame_pts_for_dist,
                    0.0,
                    mossgummi_points=scan_moss_points,
                    kante_points=scan_kante_points,
                )
                if scan_marker_positions:
                    ax.update_datalim(np.asarray(scan_marker_positions, dtype=float))
                    ax.autoscale_view()
        except Exception:
            pass

        # Segment- und Biegungs-Labels auf der offenen Linie (wie in der Overlay-Vorschau)
        try:
            if open_pts:
                try:
                    moss_dbg = _compute_mossgummi_s_markers(
                        open_pts,
                        mossgummi_segment_index,
                        position_mm=mossgummi_position_mm,
                    )
                    marker_segments = ", ".join(str(int(m.get("segment_index0", -1)) + 1) for m in moss_dbg) if moss_dbg else "-"
                    append_log(
                        f"ℹ️ FEM-Overlay: offene Punkte={len(open_pts)}, "
                        f"Moosgummi-Segment={mossgummi_segment_index}, "
                        f"Moosgummi-Start={float(mossgummi_position_mm) if mossgummi_position_mm is not None else float('nan'):.2f} mm, "
                        f"Marker={len(moss_dbg)} (Segmente: {marker_segments})\n"
                    )
                except Exception:
                    pass
                plt.sca(ax)
                label_positions = _annotate_full_edit_model(open_pts, laser_segment_index=laser_segment_index)
                if label_positions:
                    ax.update_datalim(np.asarray(label_positions, dtype=float))
                    ax.autoscale_view()
                laser_positions = _draw_laser_segment_highlight(
                    ax,
                    open_pts,
                    laser_segment_index,
                    position_mm=laser_position_mm,
                )
                if laser_positions:
                    ax.update_datalim(np.asarray(laser_positions, dtype=float))
                    ax.autoscale_view()
                deformed_open_pts = []
                if disp_xy is not None:
                    deformed_open_pts = _deform_polyline_by_mesh_interpolation(open_pts, mesh_pts_xy, tri, disp_xy)
                if deformed_open_pts and len(deformed_open_pts) >= 2:
                    moss_rects_for_table = _compute_mossgummi_rectangles_on_mapped_polyline(
                        open_pts,
                        deformed_open_pts,
                        mossgummi_segment_index,
                        position_mm=mossgummi_position_mm,
                    )
                    open_pts_deformed_for_table = list(deformed_open_pts)
                elif main_boundary:
                    moss_rects_for_table = _compute_mossgummi_rectangles_on_closed_contour(
                        open_pts,
                        main_boundary,
                        mossgummi_segment_index,
                        position_mm=mossgummi_position_mm,
                    )
                else:
                    moss_rects_for_table = _compute_mossgummi_rectangles(
                        open_pts,
                        mossgummi_segment_index,
                        position_mm=mossgummi_position_mm,
                    )
                moss_pts = _draw_mossgummi_rectangles_from_rects(ax, moss_rects_for_table)
                if moss_pts:
                    ax.update_datalim(np.asarray(moss_pts, dtype=float))
                    ax.autoscale_view()
        except Exception:
            pass

        try:
            if frame_pts_for_dist:
                seg_polyline = open_pts_deformed_for_table if len(open_pts_deformed_for_table) >= 2 else (open_pts or [])
                arm_start_s: list[float] = []
                for key in ("left_node_xy", "right_node_xy"):
                    v = meta.get(key) if isinstance(meta, dict) else None
                    if not (isinstance(v, (tuple, list)) and len(v) >= 2):
                        continue
                    try:
                        s0 = _nearest_s_on_polyline(
                            seg_polyline,
                            (float(v[0]), float(v[1])),
                            close=False,
                        )
                    except Exception:
                        s0 = None
                    if s0 is not None and math.isfinite(float(s0)):
                        arm_start_s.append(float(s0))
                _, _, _, seg_total_len = _polyline_length_profile(seg_polyline, close=False)
                if not arm_start_s and seg_total_len > 1e-9:
                    arm_start_s = [0.0, float(seg_total_len)]

                moss_exclusion_ranges = _build_moss_exclusion_ranges_on_target_polyline(
                    open_pts or [],
                    seg_polyline,
                    mossgummi_segment_index,
                    position_mm=mossgummi_position_mm,
                    strip_length_mm=MOSSGUMMI_RECT_LENGTH_MM,
                )

                seg_samples_draw = _collect_gap_measurement_samples_polyline_spaced(
                    seg_polyline,
                    frame_pts_for_dist,
                    spacing_mm=10.0,
                    start_s_values_mm=arm_start_s,
                    exclude_ranges_mm=moss_exclusion_ranges,
                )
                gummi_samples_draw = _collect_gap_measurement_samples_rects(
                    moss_rects_for_table,
                    frame_pts_for_dist,
                    samples_per_seg=9,
                )
                draw_stats = _draw_gap_measurement_lines_fem(
                    ax,
                    seg_samples_draw + gummi_samples_draw,
                    ok_min_mm=0.5,
                    ok_max_mm=3.5,
                    max_lines=520,
                )
                if draw_stats.get("total", 0) > 0:
                    append_log(
                        f"ℹ️ FEM-Abstandslinien: grün={draw_stats.get('ok', 0)}, "
                        f"rot={draw_stats.get('bad', 0)} (Grenzen 0.5-3.5 mm)\n"
                    )
                    append_log(
                        f"ℹ️ FEM-Abstandsraster: 10.0 mm ab Armknoten, "
                        f"ohne Standardmessung in Gummi-Zonen ({len(moss_exclusion_ranges)} Bereiche).\n"
                    )
        except Exception:
            pass

        # Debug-Punkte aus Meta-JSON (Fixpunkt + Armziele)
        try:
            if isinstance(meta, dict) and meta:
                anchor = meta.get("anchor_point")
                left_t = meta.get("left_target")
                right_t = meta.get("right_target")
                axis_left = meta.get("axis_left_target")
                axis_right = meta.get("axis_right_target")
                left_node = meta.get("left_node_xy")
                right_node = meta.get("right_node_xy")
                if anchor:
                    ax.scatter([anchor[0]], [anchor[1]], c="black", s=0.7, marker="x", label="Fixpunkt")
                    ax.text(anchor[0], anchor[1], "Fix", fontsize=8, color="black")
                fix2 = meta.get("fix2_node_xy")
                if fix2:
                    ax.scatter([fix2[0]], [fix2[1]], c="black", s=0.6, marker="+", label="Fix2")
                    ax.text(fix2[0], fix2[1], "Fix2", fontsize=8, color="black")
                if left_t:
                    ax.scatter([left_t[0]], [left_t[1]], c="magenta", s=0.6, marker="s", label="Arm-Ziel L")
                    ax.text(left_t[0], left_t[1], "L", fontsize=8, color="magenta")
                if right_t:
                    ax.scatter([right_t[0]], [right_t[1]], c="magenta", s=0.6, marker="s", label="Arm-Ziel R")
                    ax.text(right_t[0], right_t[1], "R", fontsize=8, color="magenta")
                if axis_left:
                    ax.scatter([axis_left[0]], [axis_left[1]], c="orange", s=0.6, marker="^", label="Achse-Ziel L")
                    ax.text(axis_left[0], axis_left[1], "A-L", fontsize=8, color="orange")
                if axis_right:
                    ax.scatter([axis_right[0]], [axis_right[1]], c="orange", s=0.6, marker="^", label="Achse-Ziel R")
                    ax.text(axis_right[0], axis_right[1], "A-R", fontsize=8, color="orange")
                if left_node:
                    ax.scatter([left_node[0]], [left_node[1]], c="#17becf", s=0.55, marker="o", label="Arm-Knoten L")
                    ax.text(left_node[0], left_node[1], "NL", fontsize=8, color="#17becf")
                if right_node:
                    ax.scatter([right_node[0]], [right_node[1]], c="#17becf", s=0.55, marker="o", label="Arm-Knoten R")
                    ax.text(right_node[0], right_node[1], "NR", fontsize=8, color="#17becf")
                # Pfeile: wohin gebogen werden soll (Arm-Knoten -> Achsen-Ziel)
                try:
                    if left_node and axis_left:
                        ax.annotate(
                            "",
                            xy=(axis_left[0], axis_left[1]),
                            xytext=(left_node[0], left_node[1]),
                            arrowprops=dict(arrowstyle="->", color="orange", lw=0.0533),
                        )
                    if right_node and axis_right:
                        ax.annotate(
                            "",
                            xy=(axis_right[0], axis_right[1]),
                            xytext=(right_node[0], right_node[1]),
                            arrowprops=dict(arrowstyle="->", color="orange", lw=0.0533),
                        )
                except Exception:
                    pass
        except Exception:
            pass

        try:
            seg_pts = open_pts_deformed_for_table if len(open_pts_deformed_for_table) >= 2 else (open_pts or [])
            if seg_pts and len(seg_pts) >= 2:
                p0, p1 = seg_pts[0], seg_pts[1]
                vx0, vy0 = p1[0] - p0[0], p1[1] - p0[1]
                ll0 = math.hypot(vx0, vy0)
                if ll0 > 1e-12:
                    ang1 = _segment_angle_to_y((vx0 / ll0, vy0 / ll0))
                    ax.plot(p0[0], p0[1], ".", markersize=2, color="#e67e00", zorder=6)
                    ax.annotate(
                        f"Seg 1: {ang1:+.1f}°",
                        xy=(p0[0], p0[1]),
                        xytext=(-22, 16),
                        textcoords="offset points",
                        fontsize=6, color="#e67e00", ha="center", va="bottom",
                        bbox=dict(boxstyle="round,pad=0.1", fc="white", alpha=0.8, ec="#e67e00", lw=0.4),
                        arrowprops=dict(arrowstyle="-", color="#e67e00", lw=0.5),
                    )
                pn1, pn = seg_pts[-2], seg_pts[-1]
                vxn, vyn = pn[0] - pn1[0], pn[1] - pn1[1]
                lln = math.hypot(vxn, vyn)
                if lln > 1e-12:
                    angN = _segment_angle_to_y((vxn / lln, vyn / lln))
                    ax.plot(pn[0], pn[1], ".", markersize=2, color="#e67e00", zorder=6)
                    ax.annotate(
                        f"Seg N: {angN:+.1f}°",
                        xy=(pn[0], pn[1]),
                        xytext=(22, 16),
                        textcoords="offset points",
                        fontsize=6, color="#e67e00", ha="center", va="bottom",
                        bbox=dict(boxstyle="round,pad=0.1", fc="white", alpha=0.8, ec="#e67e00", lw=0.4),
                        arrowprops=dict(arrowstyle="-", color="#e67e00", lw=0.5),
                    )
        except Exception:
            pass

        ax.axis("equal")
        ax.grid(True, linestyle=":", linewidth=0.0667)
        ax.legend(
            fontsize=6,
            framealpha=0.65,
            borderpad=0.22,
            labelspacing=0.2,
            handlelength=1.2,
            handletextpad=0.35,
            loc="best",
        )
        fig.tight_layout()
        out_png.parent.mkdir(parents=True, exist_ok=True)
        _save_fig_supersampled(fig, ax, out_png, dpi=200, scale=3, source="fem_plot")
        plt.close(fig)
        return True
    except Exception as e:
        append_log(f"⚠️ FEM-PNG konnte nicht erzeugt werden: {e}\n")
        return False


def _tail_file(path: Path, n: int = 20) -> str:
    try:
        lines = path.read_text(encoding="utf-8", errors="ignore").splitlines()
        if not lines:
            return ""
        return "\n".join(lines[-n:])
    except Exception:
        return ""


def _plot_beam_closed_png(
    out_png: Path,
    frame_dxf: Path,
    lock_dxf: Path,
    beam_pts: list[tuple[float, float]],
    meta: dict | None = None,
) -> bool:
    if not MATPLOTLIB_AVAILABLE:
        append_log("⚠️ Matplotlib fehlt – kann Balkenmodell-PNG nicht erzeugen.\n")
        return False
    try:
        fig, ax = plt.subplots(figsize=(6, 5))
        try:
            frame_pts = _load_closed_contour_dxf(frame_dxf) or roc.load_frame_main_polyline(frame_dxf)
            frame_loop = _ensure_closed_loop(frame_pts)
            ax.plot([p[0] for p in frame_loop], [p[1] for p in frame_loop], "k", linewidth=0.08, label="Rahmen")
        except Exception:
            frame_pts = []
        try:
            open_pts = roc.load_open_polyline_points(lock_dxf)
        except Exception:
            open_pts = _load_closed_contour_dxf(lock_dxf) or []
        if open_pts:
            ax.plot([p[0] for p in open_pts], [p[1] for p in open_pts], "--", color="#1f77b4", linewidth=0.08, label="Schloss offen")
        if beam_pts:
            beam_line = list(beam_pts)
            ax.plot([p[0] for p in beam_line], [p[1] for p in beam_line], color="#d62728", linewidth=0.22, label="Balkenmodell")
        if isinstance(meta, dict):
            for key, color, label in [
                ("anchor_point", "black", "Fix"),
                ("left_target", "orange", "L Ziel"),
                ("right_target", "orange", "R Ziel"),
                ("left_tip", "magenta", "L Arm"),
                ("right_tip", "magenta", "R Arm"),
            ]:
                p = meta.get(key)
                if isinstance(p, (list, tuple)) and len(p) >= 2:
                    ax.scatter([float(p[0])], [float(p[1])], c=color, s=3.0)
                    ax.text(float(p[0]), float(p[1]), label, fontsize=6, color=color)
        try:
            if open_pts and len(open_pts) >= 2:
                p0, p1 = open_pts[0], open_pts[1]
                vx0, vy0 = p1[0] - p0[0], p1[1] - p0[1]
                ll0 = math.hypot(vx0, vy0)
                if ll0 > 1e-12:
                    ang1 = _segment_angle_to_y((vx0 / ll0, vy0 / ll0))
                    ax.plot(p0[0], p0[1], "o", markersize=4, color="#e67e00", zorder=6)
                    ax.text(
                        p0[0], p0[1], f"  Seg 1: {ang1:+.1f}°",
                        fontsize=7, color="#e67e00", va="center",
                        bbox=dict(boxstyle="round,pad=0.15", fc="white", alpha=0.75, ec="none"),
                    )
                pn1, pn = open_pts[-2], open_pts[-1]
                vxn, vyn = pn[0] - pn1[0], pn[1] - pn1[1]
                lln = math.hypot(vxn, vyn)
                if lln > 1e-12:
                    angN = _segment_angle_to_y((vxn / lln, vyn / lln))
                    ax.plot(pn[0], pn[1], "o", markersize=4, color="#e67e00", zorder=6)
                    ax.text(
                        pn[0], pn[1], f"  Seg N: {angN:+.1f}°",
                        fontsize=7, color="#e67e00", va="center",
                        bbox=dict(boxstyle="round,pad=0.15", fc="white", alpha=0.75, ec="none"),
                    )
        except Exception:
            pass
        ax.axis("equal")
        ax.grid(True, linestyle=":", linewidth=0.0667)
        ax.legend(fontsize=6, framealpha=0.65, loc="best")
        fig.tight_layout()
        out_png.parent.mkdir(parents=True, exist_ok=True)
        _save_fig_supersampled(fig, ax, out_png, dpi=200, scale=3, source="beam_plot")
        plt.close(fig)
        return True
    except Exception as e:
        append_log(f"⚠️ Balkenmodell-PNG konnte nicht erzeugt werden: {e}\n")
        return False


def run_balken_schliessen(input_dxf: Path, frame_dxf: Path | None = None) -> int:
    """Schließt das Schloss mit dem alternativen Balken-/Geometriemodell."""
    if not input_dxf or not input_dxf.exists():
        append_log(f"⚠️ Balkenmodell: Input-DXF nicht gefunden: {input_dxf}\n")
        return 2
    if frame_dxf is None or not frame_dxf.exists():
        append_log("⚠️ Balkenmodell: Rahmen-DXF fehlt.\n")
        return 2

    global fem_preview_attempted, last_preview_png, last_closed_dxf, last_frd_path
    fem_preview_attempted = True
    last_frd_path = None
    append_log("\n====== Starte Balkenmodell-Schließung ======\n")
    append_log(f"Schloss: {input_dxf}\n")
    append_log(f"Rahmen: {frame_dxf}\n")

    beam_mod = _load_beam_close_module()
    if beam_mod is None:
        return 2

    try:
        BIEGE_OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
        CLOSED_OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
        safe_stem = re.sub(r"[^A-Za-z0-9_-]+", "_", input_dxf.stem[-40:]).strip("_")
        closed_out = CLOSED_OUTPUT_DIR / f"{input_dxf.stem}_beam_geschlossen.dxf"
        out_png = BIEGE_OUTPUT_DIR / f"beam_{safe_stem}_deform.png"
        result = beam_mod.run_pipeline(
            frame_path=str(frame_dxf),
            lock_path=str(input_dxf),
            out_dxf=str(closed_out),
            target_gap_mm=float(BEAM_TARGET_GAP_MM),
            lift_gain=float(BEAM_LIFT_GAIN),
        )
        beam_pts = result.get("points") if isinstance(result, dict) else None
        meta = result.get("meta") if isinstance(result, dict) else {}
        if not beam_pts:
            beam_pts = _load_closed_contour_dxf(closed_out)
        if not beam_pts:
            append_log("⚠️ Balkenmodell: Keine geschlossene Kontur erzeugt.\n")
            return 1

        last_closed_dxf = closed_out
        append_log(f"✅ Balkenmodell-DXF erstellt: {closed_out}\n")
        if isinstance(meta, dict):
            target_gap = float(meta.get("target_gap_mm", BEAM_TARGET_GAP_MM) or BEAM_TARGET_GAP_MM)
            old_gap = float(meta.get("old_gap_mm", float("nan")) or float("nan"))
            lift_mm = float(meta.get("lift_mm", 0.0) or 0.0)
            append_log(
                f"ℹ️ Balkenmodell: Zielabstand={target_gap:.2f} mm, "
                f"vorher={old_gap:.2f} mm, "
                f"Lift={lift_mm:.2f} mm\n"
            )

        try:
            frame_pts = _load_closed_contour_dxf(frame_dxf) or roc.load_frame_main_polyline(frame_dxf)
            try:
                open_pts = roc.load_open_polyline_points(input_dxf)
            except Exception:
                open_pts = _load_closed_contour_dxf(input_dxf)
            combo_dxf, combo_step = _export_polygonfirst_beam_combo_files(
                stem=input_dxf.stem,
                frame_pts=frame_pts,
                open_pts=open_pts,
                beam_pts=beam_pts,
            )
            if combo_dxf is not None:
                append_log(f"✅ Balken-Kombi-DXF erstellt: {combo_dxf}\n")
            if combo_step is not None:
                append_log(f"✅ Balken-Kombi-STEP erstellt: {combo_step}\n")
        except Exception as e:
            append_log(f"⚠️ Balken-Kombi-Export fehlgeschlagen: {e}\n")

        if _plot_beam_closed_png(out_png, frame_dxf, input_dxf, beam_pts, meta=meta):
            last_preview_png = out_png
            show_image_in_gui(out_png)
        else:
            append_log("⚠️ Balkenmodell-Vorschau konnte nicht erzeugt werden.\n")

        append_log("✅ Balkenmodell-Schließung fertig.\n")
        return 0
    except Exception as e:
        append_log(f"❌ Balkenmodell-Schließung fehlgeschlagen: {e}\n")
        return 1


def run_gerade_biegung(input_dxf: Path, frame_dxf: Path | None = None) -> int:
    """Biegt mit FEM (CalculiX) und zeigt eine Vorschau der deformierten Form."""
    if CLOSING_MODEL == "beam":
        return run_balken_schliessen(input_dxf, frame_dxf=frame_dxf)

    if not input_dxf or not input_dxf.exists():
        append_log(f"⚠️ FEM-Biegung: Input-DXF nicht gefunden: {input_dxf}\n")
        return 2

    if frame_dxf is None or not frame_dxf.exists():
        append_log("⚠️ FEM-Biegung: Rahmen-DXF fehlt.\n")
        return 2

    global fem_preview_attempted
    fem_preview_attempted = True
    append_log("\n====== Starte Gerade-Biegung (FEM/CalculiX) ======\n")
    append_log(f"Schloss: {input_dxf}\n")
    append_log(f"Rahmen: {frame_dxf}\n")

    ccx_path = _find_ccx()
    if ccx_path is None:
        append_log("⚠️ CalculiX (ccx) nicht gefunden. Bitte installieren oder PATH prüfen.\n")
        return 2
    # Sicherstellen, dass ccx im PATH für femtest.run_pipeline verfügbar ist
    ccx_dir = str(Path(ccx_path).parent)
    if ccx_dir not in os.environ.get("PATH", ""):
        os.environ["PATH"] = ccx_dir + os.pathsep + os.environ.get("PATH", "")
    os.environ["CCX_PATH"] = str(ccx_path)
    append_log(f"ℹ️ ccx gefunden: {ccx_path}\n")

    fem_mod = _load_fem_module()
    if fem_mod is None:
        return 2

    try:
        BIEGE_OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
        # CalculiX limit: jobname (ohne .inp) max ~127 Zeichen, keine Leerzeichen
        safe_stem = input_dxf.stem
        if len(safe_stem) > 40:
            safe_stem = safe_stem[-40:]
        safe_stem = re.sub(r"[^A-Za-z0-9_-]+", "_", safe_stem).strip("_")
        stem = f"fem_{safe_stem}"
        out_inp = BIEGE_OUTPUT_DIR / f"{stem}.inp"
        out_png = BIEGE_OUTPUT_DIR / f"{stem}_deform.png"
        frd_path = out_inp.with_suffix(".frd")

        # Alte Ergebnisse entfernen, damit nichts "verrutscht" angezeigt wird
        for p in [frd_path, out_png]:
            try:
                if p.exists():
                    p.unlink()
            except Exception:
                pass

        def _run_fem_variant(job_out_inp: Path):
            kwargs = dict(
                frame_path=str(frame_dxf),
                lock_path=str(input_dxf),
                out_inp=str(job_out_inp),
                mesh_h=float(FEM_MESH_H_MM),
                offset=2.0,
                y_target_offset_mm=float(FEM_Y_TARGET_OFFSET_MM),
                thickness=float(FEM_SECTION_DEPTH_MM),
                e_mpa=float(FEM_E_MPA),
                uy_end=10.0,
                ux_end=5.0,
                enable_contact=bool(FEM_ENABLE_CONTACT),
                fem_element_type=str(FEM_ELEMENT_TYPE),
                run_ccx=True,
            )
            try:
                fn = fem_mod.run_with_backoff if hasattr(fem_mod, "run_with_backoff") else fem_mod.run_pipeline
                sig = inspect.signature(fn)
                allowed = {k: v for k, v in kwargs.items() if k in sig.parameters}
                result_local = fn(**allowed)
            except Exception:
                fn = fem_mod.run_with_backoff if hasattr(fem_mod, "run_with_backoff") else fem_mod.run_pipeline
                result_local = fn(**kwargs)

            out_inp_local = job_out_inp
            if isinstance(result_local, dict):
                last_out = result_local.get("last_out_inp")
                if last_out:
                    try:
                        out_inp_local = Path(last_out)
                    except Exception:
                        pass
            return result_local, out_inp_local, out_inp_local.with_suffix(".frd")

        result, out_inp, frd_path = _run_fem_variant(out_inp)
        if isinstance(result, dict) and result.get("ok") is False:
            append_log(f"❌ FEMTEST2 abgebrochen: {result.get('reason')}\n")
            last_out = result.get("last_out_inp")
            if last_out:
                p = Path(last_out)
                for ext in (".sta", ".dat", ".msg", ".log", ".cvg"):
                    f = p.with_suffix(ext)
                    if f.exists():
                        tail = _tail_file(f, 25)
                        if tail:
                            append_log(f"\n--- {f.name} ---\n{tail}\n")
                spooles = p.parent / "spooles.out"
                if spooles.exists():
                        tail = _tail_file(spooles, 25)
                        if tail:
                            append_log(f"\n--- {spooles.name} ---\n{tail}\n")
            return 1
        if isinstance(result, dict):
            if "disp_scale" in result:
                append_log(f"ℹ️ FEMTEST2: disp_scale={result.get('disp_scale')}\n")

        if not frd_path.exists():
            try:
                frd_candidates = sorted(BIEGE_OUTPUT_DIR.rglob("*.frd"), key=lambda p: p.stat().st_mtime, reverse=True)
                if frd_candidates:
                    frd_path = frd_candidates[0]
            except Exception:
                pass
            if not frd_path.exists():
                append_log("⚠️ Keine .frd erzeugt. Letzte Zeilen aus Solver-Logs:\n")
                for ext in (".sta", ".dat", ".msg"):
                    p = out_inp.with_suffix(ext)
                    if p.exists():
                        tail = _tail_file(p, 25)
                        if tail:
                            append_log(f"\n--- {p.name} ---\n{tail}\n")

        global last_preview_png
        global last_frd_path
        global last_closed_dxf
        if frd_path.exists():
            last_frd_path = frd_path
            try:
                CLOSED_OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
                closed_out = CLOSED_OUTPUT_DIR / f"{input_dxf.stem}_geschlossen.dxf"
                closed_dxf = _write_closed_dxf_from_frd(closed_out, frd_path)
                if closed_dxf is not None:
                    last_closed_dxf = closed_dxf
                    append_log(f"✅ Geschlossen-DXF erstellt: {closed_dxf}\n")
            except Exception as e:
                append_log(f"⚠️ Closed-DXF konnte nicht erstellt werden: {e}\n")
            try:
                frame_pts = _load_closed_contour_dxf(frame_dxf) or roc.load_frame_main_polyline(frame_dxf)
                if hasattr(roc, "load_open_polyline_points"):
                    open_pts = roc.load_open_polyline_points(input_dxf)
                else:
                    open_pts = _load_closed_contour_dxf(input_dxf)
                fem_bent_pts = _load_deformed_boundary_from_frd(frd_path)
                combo_dxf, combo_step = _export_polygonfirst_fem_combo_files(
                    stem=input_dxf.stem,
                    frame_pts=frame_pts,
                    open_pts=open_pts,
                    fem_bent_pts=fem_bent_pts,
                )
                if combo_dxf is not None:
                    append_log(f"✅ FEM-Kombi-DXF erstellt: {combo_dxf}\n")
                if combo_step is not None:
                    append_log(f"✅ FEM-Kombi-STEP erstellt: {combo_step}\n")
            except Exception as e:
                append_log(f"⚠️ FEM-Kombi-Export fehlgeschlagen: {e}\n")
        laser_segment_index = polygonfirst_state.laser_segment_index if polygonfirst_state is not None else None
        laser_position_mm = (
            float(polygonfirst_state.laser_position_mm)
            if polygonfirst_state is not None
            else None
        )
        mossgummi_segment_index = (
            polygonfirst_state.mossgummi_segment_index
            if polygonfirst_state is not None
            else None
        )
        mossgummi_position_mm = (
            float(polygonfirst_state.mossgummi_position_mm)
            if polygonfirst_state is not None
            else None
        )
        if frd_path.exists() and _plot_fem_deformed_png(
            frd_path,
            frame_dxf,
            input_dxf,
            out_png,
            fem_mod,
            laser_segment_index=laser_segment_index,
            laser_position_mm=laser_position_mm,
            mossgummi_segment_index=mossgummi_segment_index,
            mossgummi_position_mm=mossgummi_position_mm,
        ):
            last_preview_png = out_png
            show_image_in_gui(out_png)
        else:
            append_log("⚠️ FEM-Vorschau konnte nicht erzeugt werden.\n")

        append_log(f"✅ FEM-Biegung fertig: {out_inp}\n")
        return 0
    except Exception as e:
        append_log(f"❌ FEM-Biegung fehlgeschlagen: {e}\n")
        return 1


_learn_params_cache: dict | None = None


def _get_learned_laser_frac() -> float | None:
    global _learn_params_cache
    if _learn_params_cache is not None:
        return _learn_params_cache.get("laser_frac")
    try:
        _, laser_frac = fertig.learn_parameters_from_pairs()
        _learn_params_cache = {"laser_frac": laser_frac}
        return laser_frac
    except Exception as e:
        append_log(
            "⚠️ Training für Fertigungsparameter nicht verfügbar "
            f"(Fallback ohne gelernte Laser-Fraktion): {e}\n"
        )
        _learn_params_cache = {"laser_frac": None}
        return None


def run_fertigungsdatei(input_dxf: Path) -> int:
    """Erstellt eine Fertigungsdatei aus dem offenen Schloss."""
    global last_frame_dxf, last_frd_path
    if not input_dxf or not input_dxf.exists():
        append_log(f"⚠️ Fertigungsdatei: Input-DXF nicht gefunden: {input_dxf}\n")
        return 2
    try:
        append_log("\n====== Erzeuge Fertigungsdatei ======\n")
        fertig_stem = _get_fertigung_model_stem(input_dxf.stem)
        fertig_txt_stem = _get_fertigung_txt_stem(input_dxf.stem)
        abwicklung_name = ""
        try:
            if project_name_var is not None:
                abwicklung_name = (project_name_var.get() or "").strip()
        except Exception:
            abwicklung_name = ""
        if not abwicklung_name:
            abwicklung_name = fertig_stem
        pdf_target = FERTIG_OUTPUT_DIR / f"{fertig_stem}_Abwicklung.pdf"
        overlay_target = FERTIG_OUTPUT_DIR / f"{fertig_stem}_1zu1.pdf"
        FERTIG_OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
        FERTIG_EXTRA_OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
        try:
            fertig.OUTPUT_TXT_DIR = str(FERTIG_OUTPUT_DIR)
            fertig.OUTPUT_PDF_DIR = str(FERTIG_OUTPUT_DIR)
            fertig.NEW_DXF_DIR = str(OPEN_OUTPUT_DIR)
        except Exception:
            pass
        laser_frac = _get_learned_laser_frac()
        txt_path, pdf_path = fertig.generate_fertigungs_txt_for_open(
            str(input_dxf),
            fertig.LENGTH_SCALE_FACTOR,
            laser_frac,
            output_name=fertig_stem,
        )
        txt_obj = Path(txt_path) if txt_path else None
        pdf_obj = Path(pdf_path) if pdf_path else None
        if txt_obj is not None and txt_obj.exists() and fertig_txt_stem:
            txt_target = txt_obj.with_name(f"{fertig_txt_stem}.txt")
            if txt_target != txt_obj:
                try:
                    if txt_target.exists():
                        txt_target.unlink()
                    txt_obj.replace(txt_target)
                    txt_obj = txt_target
                    txt_path = str(txt_obj)
                    append_log(f"ℹ️ Fertigungs-TXT umbenannt: {txt_obj.name}\n")
                except Exception as e:
                    append_log(f"⚠️ Fertigungs-TXT konnte nicht umbenannt werden: {e}\n")
        laser_info = None
        if txt_obj is not None and txt_obj.exists():
            montageart_value = _get_active_montageart()
            if _override_montageart_in_fertigungs_txt(txt_obj, montageart_value):
                append_log(f"ℹ️ Montageart gesetzt: {montageart_value}\n")
            preferred_laser_segment = polygonfirst_state.laser_segment_index if polygonfirst_state is not None else None
            laser_position_mm = (
                float(polygonfirst_state.laser_position_mm)
                if polygonfirst_state is not None
                else None
            )
            laser_info = _rewrite_laser_to_longest_segment_midpoint(
                input_dxf,
                txt_obj,
                preferred_segment_index=preferred_laser_segment,
                laser_position_mm=laser_position_mm,
                laser_entries=_state_laser_entries(),
                montageart_override=montageart_value,
            )
            if laser_info is not None:
                append_log(
                    "ℹ️ Laser aktualisiert (gewähltes erlaubtes Segment + Position): "
                    f"Segment #{laser_info['segment_index']} "
                    f"({laser_info['segment_length_mm']:.2f} mm), "
                    f"Pos={laser_info['position_mm']:.2f} mm "
                    f"(s={laser_info['position_txt_mm']:.2f} mm), "
                    f"Montageart={laser_info.get('montageart', montageart_value)}\n"
                )
                excl = laser_info.get("excluded_indices") or []
                if excl:
                    append_log(
                        f"ℹ️ Laser-Regel aktiv: Segmente {excl} sind ausgeschlossen "
                        "(erste/zweite, vorletzte/letzte, Mitte).\n"
                    )
                try:
                    if pdf_obj is None:
                        pdf_obj = pdf_target
                    fertig.generate_abwicklung_pdf_from_txt(
                        str(txt_obj),
                        str(pdf_obj),
                        model_name=abwicklung_name,
                    )
                    pdf_path = str(pdf_obj)
                except Exception as e:
                    append_log(f"⚠️ Abwicklung-PDF nach Laser-Update fehlgeschlagen: {e}\n")
        if txt_path:
            append_log(f"✅ Fertigungsdatei erstellt: {txt_path}\n")
        if pdf_path:
            append_log(f"✅ Abwicklung-PDF erstellt: {pdf_path}\n")
        if txt_obj is not None and txt_obj.exists():
            fertig_preview_png = FERTIG_EXTRA_OUTPUT_DIR / f"{fertig_stem}_abwicklung_preview.png"
            preview_png = _save_fertigungs_preview_png_from_txt(
                txt_obj,
                fertig_preview_png,
                model_name=abwicklung_name,
            )
            if preview_png is not None and preview_png.exists():
                show_image_in_gui(preview_png)
                append_log(f"✅ Abwicklungs-Vorschau erstellt: {preview_png}\n")
            else:
                append_log("⚠️ Abwicklungs-Vorschau konnte nicht erzeugt werden.\n")

        if last_frd_path is None or not last_frd_path.exists():
            append_log("⚠️ 1:1 Overlay-PDF: Keine FEM-.frd gefunden – geschlossenes Schloss fehlt.\n")
        overlay_pdf = _create_overlay_pdf_1to1(
            input_dxf,
            last_frame_dxf,
            last_frd_path,
            out_pdf_path=overlay_target,
            mossgummi_segment_index=(
                polygonfirst_state.mossgummi_segment_index
                if polygonfirst_state is not None
                else None
            ),
            mossgummi_position_mm=(
                float(polygonfirst_state.mossgummi_position_mm)
                if polygonfirst_state is not None
                else None
            ),
        )
        if overlay_pdf is not None:
            append_log(f"✅ 1:1 Overlay-PDF erstellt: {overlay_pdf}\n")
        else:
            append_log("⚠️ 1:1 Overlay-PDF konnte nicht erstellt werden.\n")

        try:
            analysis = _run_closed_fit_analysis(
                input_dxf,
                last_frame_dxf,
                last_frd_path,
                output_stem=fertig_stem,
                output_dir=FERTIG_EXTRA_OUTPUT_DIR,
            )
            if analysis is None:
                append_log("⚠️ Fit-Analyse übersprungen (fehlende Daten).\n")
            else:
                append_log(
                    "✅ Fit-Analyse fertig: "
                    f"min={analysis['gap_min_mm']:.2f} mm, "
                    f"max={analysis['gap_max_mm']:.2f} mm, "
                    f"Fläche={analysis['symmetric_difference_area_mm2']:.1f} mm², "
                    f"Penetration={'ja' if analysis.get('penetration_detected') else 'nein'}\n"
                )
                profile_png_path: Path | None = None
                profile = analysis.get("pivot_profile_png")
                if profile:
                    p2 = Path(profile)
                    if p2.exists():
                        profile_png_path = p2
                        show_image_in_gui(p2)
                measurement_png_path: Path | None = None
                png = analysis.get("measurement_png")
                if png:
                    p = Path(png)
                    if p.exists():
                        measurement_png_path = p
                        show_image_in_gui(p)

                # Zusatz: beide Analyse-PNGs in einer gestapelten Vorschau anzeigen.
                if measurement_png_path is not None and profile_png_path is not None:
                    stacked_out = FERTIG_EXTRA_OUTPUT_DIR / f"{fertig_stem}_closed_fit_measurement_plus_profile.png"
                    stacked = _stack_preview_pngs(
                        measurement_png_path,
                        profile_png_path,
                        stacked_out,
                    )
                    if stacked is not None and stacked.exists():
                        show_image_in_gui(stacked)
                        append_log(f"✅ Kombi-PNG (Messung + Pivot-Profil) angezeigt: {stacked}\n")
        except Exception as e:
            append_log(f"⚠️ Fit-Analyse fehlgeschlagen: {e}\n")
        return 0
    except Exception as e:
        append_log(f"❌ Fertigungsdatei konnte nicht erstellt werden: {e}\n")
        return 1


def _save_fertigungs_preview_png_from_txt(
    txt_path: Path,
    out_png: Path,
    model_name: str | None = None,
) -> Path | None:
    if not MATPLOTLIB_AVAILABLE:
        return None
    if txt_path is None or not txt_path.exists():
        return None
    try:
        data = fertig.read_fertigungs_txt(str(txt_path))
        laengen = [float(v) for v in (data.get("laengen") or [])]
        winkel = [float(v) for v in (data.get("winkel") or [])]
        laser = [float(v) for v in (data.get("laser") or [])]
        if not laengen:
            return None

        strip_w = float(getattr(fertig, "STRIP_WIDTH_MM", 100.0))
        total_len = float(laengen[-1])

        fig, ax = plt.subplots(figsize=(4.5, 8.5))
        ax.add_patch(plt.Rectangle((0.0, 0.0), strip_w, total_len, fill=False, linewidth=1.0, color="black"))

        for i, pos in enumerate(laengen[:-1], start=1):
            y = float(pos)
            ax.plot([0.0, strip_w], [y, y], color="black", linewidth=0.7)
            ax.text(-2.0, y, f"L{i}", fontsize=7, va="center", ha="right", color="black")
            if i - 1 < len(winkel):
                ax.text(strip_w + 2.0, y, f"B{i}", fontsize=7, va="center", ha="left", color="black")

        for i, pos in enumerate(laser[:-1], start=1):
            y = float(pos)
            ax.plot([0.0, strip_w], [y, y], color="#2ca02c", linewidth=0.6, linestyle="--")
            ax.text(strip_w * 0.5, y, f"Laser {i}", fontsize=6, va="bottom", ha="center", color="#2ca02c")

        pad_x = max(10.0, strip_w * 0.15)
        pad_y = max(10.0, total_len * 0.05)
        ax.set_xlim(-pad_x, strip_w + pad_x)
        ax.set_ylim(-pad_y, total_len + pad_y)
        ax.set_aspect("equal", adjustable="box")
        ax.grid(True, linewidth=0.2, linestyle=":")
        display_name = (model_name or "").strip() or txt_path.stem
        ax.set_title(f"Abwicklung: {display_name}")
        fig.tight_layout()
        _save_fig_supersampled(fig, ax, out_png, dpi=200, scale=2, source="fertigungs_preview")
        plt.close(fig)
        return out_png
    except Exception:
        return None


def _create_overlay_pdf_1to1(open_dxf: Path,
                             frame_dxf: Path | None,
                             frd_path: Path | None,
                             out_pdf_path: Path | None = None,
                             mossgummi_segment_index: int | None = None,
                             mossgummi_position_mm: float | None = None) -> Path | None:
    if not MATPLOTLIB_AVAILABLE:
        append_log("⚠️ PDF-Overlay: Matplotlib fehlt.\n")
        return None

    frame_pts = None
    open_pts = None
    closed_pts = None

    if frame_dxf is not None and frame_dxf.exists():
        try:
            frame_pts = _load_closed_contour_dxf(frame_dxf) or roc.load_frame_main_polyline(frame_dxf)
        except Exception:
            frame_pts = None

    if open_dxf is not None and open_dxf.exists():
        try:
            if hasattr(roc, "load_open_polyline_points"):
                open_pts = roc.load_open_polyline_points(open_dxf)
            else:
                open_pts = _load_closed_contour_dxf(open_dxf)
        except Exception:
            open_pts = None

    if frd_path is not None and frd_path.exists():
        try:
            closed_pts = _load_deformed_boundary_from_frd(frd_path)
        except Exception:
            closed_pts = None

    overlay_name = ""
    try:
        if project_name_var is not None:
            overlay_name = (project_name_var.get() or "").strip()
    except Exception:
        overlay_name = ""
    if not overlay_name:
        overlay_name = _get_fertigung_model_stem(open_dxf.stem if open_dxf is not None else None)
    overlay_name_display = _sanitize_output_name(overlay_name) or (overlay_name or "").strip()
    pref = str(OUTPUT_NAME_AUTO_PREFIX or "")
    pref_low = pref.lower()
    if pref_low:
        while overlay_name_display.lower().startswith(pref_low):
            overlay_name_display = overlay_name_display[len(pref):].lstrip("_- ")
    overlay_name_display = overlay_name_display.strip() or (overlay_name or "").strip() or "-"

    frame_width_mm = None
    frame_height_mm = None
    frame_perimeter_mm = None
    frame_width_line = None
    frame_height_line = None
    if frame_pts:
        try:
            fxs = [float(p[0]) for p in frame_pts]
            fys = [float(p[1]) for p in frame_pts]
            frame_width_line = _find_max_span_line_in_frame(frame_pts, axis="horizontal", samples=440)
            frame_height_line = _find_max_span_line_in_frame(frame_pts, axis="vertical", samples=440)
            if fxs and fys:
                frame_width_mm = (
                    float(frame_width_line["span"])
                    if isinstance(frame_width_line, dict) and math.isfinite(float(frame_width_line.get("span", float("nan"))))
                    else float(max(fxs) - min(fxs))
                )
                frame_height_mm = (
                    float(frame_height_line["span"])
                    if isinstance(frame_height_line, dict) and math.isfinite(float(frame_height_line.get("span", float("nan"))))
                    else float(max(fys) - min(fys))
                )
            _, _, _, frame_perimeter_mm = _polyline_length_profile(frame_pts, close=True)
        except Exception:
            frame_width_mm = None
            frame_height_mm = None
            frame_perimeter_mm = None
            frame_width_line = None
            frame_height_line = None

    if not frame_pts and not open_pts and not closed_pts:
        append_log("⚠️ PDF-Overlay: Keine Konturen vorhanden.\n")
        return None

    deformed_open_pts_pdf = None
    if open_pts and frd_path is not None and frd_path.exists():
        deformed_open_pts_pdf = _deform_open_polyline_from_frd(open_pts, frd_path)

    moss_rects_open = _compute_mossgummi_rectangles(
        open_pts or [],
        mossgummi_segment_index,
        position_mm=mossgummi_position_mm,
    )
    if deformed_open_pts_pdf and len(deformed_open_pts_pdf) >= 2:
        moss_rects_closed = _compute_mossgummi_rectangles_on_mapped_polyline(
            open_pts or [],
            deformed_open_pts_pdf,
            mossgummi_segment_index,
            position_mm=mossgummi_position_mm,
        )
        append_log("ℹ️ 1:1 Overlay: Gummi geschlossen über FEM-Mittellinien-Mapping platziert.\n")
    else:
        moss_rects_closed = _compute_mossgummi_rectangles_on_closed_contour(
            open_pts or [],
            closed_pts or [],
            mossgummi_segment_index,
            position_mm=mossgummi_position_mm,
        )
        append_log("ℹ️ 1:1 Overlay: Gummi geschlossen über Boundary-Fallback platziert.\n")
    moss_pts = [p for rect in moss_rects_open for p in rect] + [p for rect in moss_rects_closed for p in rect]

    def _bounds(pts):
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        return min(xs), max(xs), min(ys), max(ys)

    mins = []
    maxs = []
    for pts in (frame_pts, open_pts, closed_pts):
        if pts:
            x0, x1, y0, y1 = _bounds(pts)
            mins.append((x0, y0))
            maxs.append((x1, y1))
    if moss_pts:
        x0, x1, y0, y1 = _bounds(moss_pts)
        mins.append((x0, y0))
        maxs.append((x1, y1))

    x_min = min(m[0] for m in mins)
    y_min = min(m[1] for m in mins)
    x_max = max(m[0] for m in maxs)
    y_max = max(m[1] for m in maxs)

    width = max(1.0, x_max - x_min)
    height = max(1.0, y_max - y_min)
    span = max(width, height)
    # Matplotlib erwartet Linienbreite in Punkten; 1 pt = 0.352777... mm.
    overlay_line_width_mm = 0.5
    overlay_line_width_pt = overlay_line_width_mm / 0.3527777778
    closed_line_width_pt = max(0.45, overlay_line_width_pt * 0.72)
    moss_line_width_pt = max(0.35, overlay_line_width_pt * 0.45)

    # 10-cm Referenzlinien außerhalb der Geometrie platzieren.
    ref_len_mm = 100.0
    ref_offset = max(12.0, 0.08 * span)
    ref_tick = max(3.0, 0.015 * span)
    ref_label_gap = max(4.0, 0.02 * span)
    ref_label_extra = max(12.0, 0.06 * span)

    x_center = 0.5 * (x_min + x_max)
    y_center = 0.5 * (y_min + y_max)
    ref_h_x0 = x_center - 0.5 * ref_len_mm
    ref_h_x1 = x_center + 0.5 * ref_len_mm
    ref_h_y = y_min - ref_offset
    ref_v_x = x_max + ref_offset
    ref_v_y0 = y_center - 0.5 * ref_len_mm
    ref_v_y1 = y_center + 0.5 * ref_len_mm

    dim_ext = max(4.0, 0.025 * span)
    dim_label_gap = max(4.0, 0.02 * span)

    dim_h_x0 = None
    dim_h_x1 = None
    dim_h_y = None
    dim_h_label_y = None
    dim_v_x = None
    dim_v_y0 = None
    dim_v_y1 = None
    dim_v_label_x = None
    f_xmin = None
    f_xmax = None
    f_ymin = None
    f_ymax = None
    if frame_pts:
        try:
            fxs_pre = [float(p[0]) for p in frame_pts]
            fys_pre = [float(p[1]) for p in frame_pts]
            f_xmin = min(fxs_pre)
            f_xmax = max(fxs_pre)
            f_ymin = min(fys_pre)
            f_ymax = max(fys_pre)
            label_inset = max(3.0, 0.018 * span)
            if isinstance(frame_width_line, dict) and frame_width_mm is not None:
                dim_h_x0 = float(frame_width_line.get("x0", f_xmin))
                dim_h_x1 = float(frame_width_line.get("x1", f_xmax))
                dim_h_y = float(frame_width_line.get("y", 0.5 * (f_ymin + f_ymax)))
                dim_h_label_y = float(
                    max(f_ymin + label_inset, min(f_ymax - label_inset, f_ymax - label_inset))
                )
            if isinstance(frame_height_line, dict) and frame_height_mm is not None:
                dim_v_y0 = float(frame_height_line.get("y0", f_ymin))
                dim_v_y1 = float(frame_height_line.get("y1", f_ymax))
                dim_v_x = float(frame_height_line.get("x", 0.5 * (f_xmin + f_xmax)))
                dim_v_label_x = float(
                    max(f_xmin + label_inset, min(f_xmax - label_inset, f_xmin + label_inset))
                )
        except Exception:
            dim_h_x0 = dim_h_x1 = dim_h_y = dim_h_label_y = None
            dim_v_x = dim_v_y0 = dim_v_y1 = dim_v_label_x = None
            f_xmin = f_xmax = f_ymin = f_ymax = None

    bounds_x_min = min(x_min, ref_h_x0, ref_v_x - ref_tick)
    bounds_x_max = max(x_max, ref_h_x1, ref_v_x + ref_tick + ref_label_gap + ref_label_extra)
    bounds_y_min = min(y_min, ref_h_y - ref_tick - ref_label_gap - ref_label_extra, ref_v_y0)
    bounds_y_max = max(y_max, ref_v_y1)
    if dim_h_x0 is not None and dim_h_x1 is not None and dim_h_y is not None and dim_h_label_y is not None:
        bounds_x_min = min(bounds_x_min, dim_h_x0, dim_h_x1)
        bounds_x_max = max(bounds_x_max, dim_h_x0, dim_h_x1)
        bounds_y_max = max(bounds_y_max, dim_h_y, dim_h_label_y)
    if dim_v_x is not None and dim_v_y0 is not None and dim_v_y1 is not None and dim_v_label_x is not None:
        bounds_x_min = min(bounds_x_min, dim_v_x, dim_v_label_x)
        bounds_y_min = min(bounds_y_min, dim_v_y0, dim_v_y1)
        bounds_y_max = max(bounds_y_max, dim_v_y0, dim_v_y1)

    margin = max(8.0, 0.04 * max(bounds_x_max - bounds_x_min, bounds_y_max - bounds_y_min))
    fig_w_mm = (bounds_x_max - bounds_x_min) + 2 * margin
    fig_h_mm = (bounds_y_max - bounds_y_min) + 2 * margin
    fig = plt.figure(figsize=(fig_w_mm / 25.4, fig_h_mm / 25.4), dpi=300)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(bounds_x_min - margin, bounds_x_max + margin)
    ax.set_ylim(bounds_y_min - margin, bounds_y_max + margin)
    ax.set_aspect("equal")
    ax.axis("off")

    if frame_pts:
        fx = [p[0] for p in frame_pts]
        fy = [p[1] for p in frame_pts]
        ax.plot(fx, fy, color="black", linewidth=overlay_line_width_pt, label="Rahmen")
        f_xmin = min(fx) if fx else f_xmin
        f_xmax = max(fx) if fx else f_xmax
        f_ymin = min(fy) if fy else f_ymin
        f_ymax = max(fy) if fy else f_ymax
        try:
            axis_x = float(roc.estimate_vertical_symmetry_axis_x(frame_pts))
            axis_hits = _line_intersections_vertical(_ensure_closed_loop(frame_pts), axis_x)
            if len(axis_hits) >= 2:
                axis_y0 = float(min(axis_hits))
                axis_y1 = float(max(axis_hits))
            else:
                axis_y0 = float(f_ymin)
                axis_y1 = float(f_ymax)
            ax.plot(
                [axis_x, axis_x],
                [axis_y0, axis_y1],
                color="#666666",
                linewidth=max(0.35, overlay_line_width_pt * 0.45),
                linestyle=":",
                label="Symmetrieachse",
            )
        except Exception:
            pass

        if (
            dim_h_x0 is not None
            and dim_h_x1 is not None
            and dim_h_y is not None
            and dim_h_label_y is not None
            and frame_width_mm is not None
        ):
            x0 = float(dim_h_x0)
            x1 = float(dim_h_x1)
            y_line = float(dim_h_y)
            ax.annotate(
                "",
                xy=(x1, y_line),
                xytext=(x0, y_line),
                arrowprops={
                    "arrowstyle": "<->",
                    "color": "#333333",
                    "lw": overlay_line_width_pt * 0.85,
                    "shrinkA": 0.0,
                    "shrinkB": 0.0,
                },
            )
            ax.plot([x0, x0], [y_line - dim_ext, y_line + dim_ext], color="#333333", linewidth=overlay_line_width_pt * 0.75)
            ax.plot([x1, x1], [y_line - dim_ext, y_line + dim_ext], color="#333333", linewidth=overlay_line_width_pt * 0.75)
            ax.text(
                0.5 * (x0 + x1),
                float(dim_h_label_y),
                f"Breite: {frame_width_mm:.1f} mm",
                ha="center",
                va="center",
                fontsize=7,
                color="#222222",
                bbox={
                    "facecolor": "white",
                    "edgecolor": "#444444",
                    "linewidth": 0.25,
                    "alpha": 0.9,
                    "pad": 1.0,
                },
            )

        if (
            dim_v_x is not None
            and dim_v_y0 is not None
            and dim_v_y1 is not None
            and dim_v_label_x is not None
            and frame_height_mm is not None
        ):
            x_line = float(dim_v_x)
            y0 = float(dim_v_y0)
            y1 = float(dim_v_y1)
            ax.annotate(
                "",
                xy=(x_line, y1),
                xytext=(x_line, y0),
                arrowprops={
                    "arrowstyle": "<->",
                    "color": "#333333",
                    "lw": overlay_line_width_pt * 0.85,
                    "shrinkA": 0.0,
                    "shrinkB": 0.0,
                },
            )
            ax.plot([x_line - dim_ext, x_line + dim_ext], [y0, y0], color="#333333", linewidth=overlay_line_width_pt * 0.75)
            ax.plot([x_line - dim_ext, x_line + dim_ext], [y1, y1], color="#333333", linewidth=overlay_line_width_pt * 0.75)
            ax.text(
                float(dim_v_label_x),
                0.5 * (y0 + y1),
                f"Länge: {frame_height_mm:.1f} mm",
                ha="left",
                va="center",
                rotation=90,
                fontsize=7,
                color="#222222",
                bbox={
                    "facecolor": "white",
                    "edgecolor": "#444444",
                    "linewidth": 0.25,
                    "alpha": 0.9,
                    "pad": 1.0,
                },
            )

    if open_pts:
        ox = [p[0] for p in open_pts]
        oy = [p[1] for p in open_pts]
        ax.plot(ox, oy, color="#1f77b4", linewidth=overlay_line_width_pt, linestyle="--", label="Schloss offen")

    if closed_pts:
        cx = [p[0] for p in closed_pts]
        cy = [p[1] for p in closed_pts]
        ax.plot(cx, cy, color="#d62728", linewidth=closed_line_width_pt, label="Schloss geschlossen")

    if moss_rects_open:
        first_rect = True
        for rect in moss_rects_open:
            loop = rect + [rect[0]]
            ax.plot(
                [p[0] for p in loop],
                [p[1] for p in loop],
                color="#1565c0",
                linewidth=moss_line_width_pt,
                linestyle="--",
                label="Moosgummi/Klebegummi offen" if first_rect else None,
            )
            try:
                ax.fill(
                    [p[0] for p in loop],
                    [p[1] for p in loop],
                    color="#1565c0",
                    alpha=0.15,
                )
            except Exception:
                pass
            first_rect = False
    if moss_rects_closed:
        first_rect_closed = True
        for rect in moss_rects_closed:
            loop = rect + [rect[0]]
            ax.plot(
                [p[0] for p in loop],
                [p[1] for p in loop],
                color="#1565c0",
                linewidth=moss_line_width_pt,
                label="Moosgummi/Klebegummi geschlossen" if first_rect_closed else None,
            )
            try:
                ax.fill(
                    [p[0] for p in loop],
                    [p[1] for p in loop],
                    color="#1565c0",
                    alpha=0.15,
                )
            except Exception:
                pass
            first_rect_closed = False

    # Name zentral im Rahmen platzieren (ohne "kattfix_" Präfix).
    name_x = 0.5 * ((f_xmin if f_xmin is not None else x_min) + (f_xmax if f_xmax is not None else x_max))
    name_y = 0.5 * ((f_ymin if f_ymin is not None else y_min) + (f_ymax if f_ymax is not None else y_max))
    ax.text(
        name_x,
        name_y,
        overlay_name_display,
        ha="center",
        va="center",
        fontsize=10,
        color="#111111",
        bbox={
            "facecolor": "white",
            "edgecolor": "black",
            "linewidth": 0.35,
            "alpha": 0.92,
            "pad": 1.8,
        },
        zorder=20,
    )

    # Maßstabs-Referenz: 100 mm horizontal unterhalb.
    ax.plot([ref_h_x0, ref_h_x1], [ref_h_y, ref_h_y], color="black", linewidth=overlay_line_width_pt)
    ax.plot(
        [ref_h_x0, ref_h_x0],
        [ref_h_y - ref_tick, ref_h_y + ref_tick],
        color="black",
        linewidth=overlay_line_width_pt,
    )
    ax.plot(
        [ref_h_x1, ref_h_x1],
        [ref_h_y - ref_tick, ref_h_y + ref_tick],
        color="black",
        linewidth=overlay_line_width_pt,
    )
    ax.text(
        0.5 * (ref_h_x0 + ref_h_x1),
        ref_h_y - ref_label_gap,
        "100 mm",
        ha="center",
        va="top",
        fontsize=7,
        color="black",
    )

    # Maßstabs-Referenz: 100 mm vertikal rechts.
    ax.plot([ref_v_x, ref_v_x], [ref_v_y0, ref_v_y1], color="black", linewidth=overlay_line_width_pt)
    ax.plot(
        [ref_v_x - ref_tick, ref_v_x + ref_tick],
        [ref_v_y0, ref_v_y0],
        color="black",
        linewidth=overlay_line_width_pt,
    )
    ax.plot(
        [ref_v_x - ref_tick, ref_v_x + ref_tick],
        [ref_v_y1, ref_v_y1],
        color="black",
        linewidth=overlay_line_width_pt,
    )
    ax.text(
        ref_v_x + ref_label_gap,
        0.5 * (ref_v_y0 + ref_v_y1),
        "100 mm",
        ha="left",
        va="center",
        rotation=90,
        fontsize=7,
        color="black",
    )

    # kleine Legende oben links im Randbereich
    try:
        ax.legend(loc="upper left", fontsize=6, frameon=False)
    except Exception:
        pass

    info_lines = [
        (
            f"Rahmen Breite: {frame_width_mm:.1f} mm"
            if frame_width_mm is not None else
            "Rahmen Breite: n/v"
        ),
        (
            f"Rahmen Höhe: {frame_height_mm:.1f} mm"
            if frame_height_mm is not None else
            "Rahmen Höhe: n/v"
        ),
        (
            f"Rahmen Umfang: {frame_perimeter_mm:.1f} mm"
            if frame_perimeter_mm is not None else
            "Rahmen Umfang: n/v"
        ),
    ]
    ax.text(
        0.995,
        0.995,
        "\n".join(info_lines),
        transform=ax.transAxes,
        ha="right",
        va="top",
        fontsize=6,
        color="black",
        bbox={
            "facecolor": "white",
            "edgecolor": "black",
            "linewidth": 0.35,
            "alpha": 0.85,
            "pad": 2.2,
        },
    )

    out_dir = Path(getattr(fertig, "OUTPUT_TXT_DIR", OUTPUT_ROOT))
    out_dir.mkdir(parents=True, exist_ok=True)
    pdf_path = Path(out_pdf_path) if out_pdf_path is not None else (out_dir / f"{open_dxf.stem}_overlay_1to1.pdf")
    pdf_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(str(pdf_path), format="pdf")
    plt.close(fig)
    return pdf_path


def run_rahmenvergleich(ref_path: Path) -> bool:
    """Vergleicht den gewählten Rahmen mit anderen Rahmen und fragt nach Freigabe."""
    if ref_path is None or not ref_path.exists():
        append_log("⚠️ Rahmenvergleich: Referenzrahmen fehlt.\n")
        return True

    _ensure_output_namespace(log_change=False)
    cmp_dir = ref_path.parent
    out_dir = OUTPUT_ROOT / "rahmenvergleich"

    append_log("\n====== Rahmenvergleich ======\n")
    try:
        results, top5_png, best_png = rv.run_comparison(
            str(ref_path),
            str(cmp_dir),
            str(out_dir),
            skip_ref=True,
            axis_choice=preselected_axis,
            side_flag=preselected_side,
        )
    except Exception as e:
        append_log(f"⚠️ Rahmenvergleich fehlgeschlagen: {e}\n")
        return True

    if results:
        best = results[0]
        append_log(f"🏆 Bester Match: {best['name']} | Score {best['score']:.1f}%\n")
    else:
        append_log("⚠️ Rahmenvergleich: Keine Vergleichsrahmen gefunden.\n")

    if top5_png and Path(top5_png).exists():
        show_image_in_gui(Path(top5_png))
    elif best_png and Path(best_png).exists():
        show_image_in_gui(Path(best_png))

    if root is None:
        return True

    return messagebox.askyesno(
        "Rahmenvergleich",
        "Rahmenvergleich ok? Soll das offene Schloss erzeugt werden?",
    )


def run_rahmenvergleich_schloss_top5(ref_path: Path) -> bool:
    """Top-5 Rahmenvergleich mit geschlossenen Schlössern, als Overlay anzeigen."""
    global _top5_shown_key
    if ref_path is None or not ref_path.exists():
        append_log("⚠️ Rahmenvergleich-Top5: Referenzrahmen fehlt.\n")
        return True

    key = (str(ref_path.resolve()), preselected_axis, preselected_side)
    if _top5_shown_key == key:
        append_log("ℹ️ Top-5 bereits angezeigt – überspringe.\n")
        return True

    append_log("\n====== Rahmenvergleich + Schloss Top5 ======\n")
    try:
        result = rv_top5.run_top5_for_frame(
            str(ref_path),
            axis_choice=preselected_axis,
            side_flag=preselected_side,
            use_dialog_for_config=True,
            force_config_dialog=False,
        )
    except Exception as e:
        append_log(f"⚠️ Rahmenvergleich-Top5 fehlgeschlagen: {e}\n")
        return True

    if not result:
        append_log("⚠️ Rahmenvergleich-Top5: keine Ergebnisse.\n")
        return True

    overview = result.get("overview_png")
    if overview and Path(overview).exists():
        show_image_in_gui(Path(overview))

    if root is None:
        _top5_shown_key = key
        return True

    ok = messagebox.askokcancel(
        "Rahmenvergleich Top5",
        "Top-5 angezeigt. Weiter mit offenem Schloss?",
    )
    if ok:
        _top5_shown_key = key
    return ok


def disable_internal_bending_in_roc():
    """Versucht, die interne Biegelogik in Rahmen_offen_geschlossen zu deaktivieren."""
    candidates = [
        "biegung", "biegen", "biegung_schloss", "biegung_main",
        "simulate_bending", "bend", "bend_lock",
        "create_closed", "create_closed_lock", "make_closed", "make_closed_lock",
        "generate_closed", "generate_closed_lock", "closed_from_open",
        "schloss_geschlossen", "create_schloss_geschlossen",
    ]
    patched = 0

    def _noop(*args, **kwargs):
        append_log("ℹ️ Interne Biegung übersprungen (No-Op Patch).\n")
        return None

    for name in candidates:
        if hasattr(roc, name) and callable(getattr(roc, name)):
            try:
                setattr(roc, name, _noop)
                patched += 1
            except Exception:
                pass
    append_log(f"🔧 Interne Biegung deaktivieren: {patched} Funktionen gepatcht.\n")


def gui_choose_frame_dxf() -> Path | None:
    """Ersatz für roc.choose_frame_dxf – nutzt den im GUI gewählten Rahmen."""
    global selected_frame_path
    return selected_frame_path


def gui_choose_axis_and_side(preview_png: Path,
                             vert_axis_x: float,
                             horiz_axis_y: float,
                             default_axis: str | None = None,
                             default_side: str | None = None):
    """
    Ersatz für roc.choose_axis_and_side:
    - 1. Aufruf: zeigt die Symmetrie-Vorschau (Rahmen)
    - 2. Aufruf (offenes Schloss): zeigt bevorzugt Overlay
    """
    global root, selected_frame_path, axis_dialog_count, preselected_axis, preselected_side
    axis_dialog_count += 1

    if axis_dialog_count == 1:
        show_image_in_gui(preview_png)
    else:
        base_dir = getattr(roc, "BASE_DIR", None) or (selected_frame_path.parent if selected_frame_path else preview_png.parent)
        overlay_png = _find_latest_png_with_patterns(
            [
                getattr(roc, "OUT_DIR", base_dir),
            ],
            patterns=[
                "*_overlay_offen.png",
                "*overlay_offen*.png",
            ],
        )
        if overlay_png is not None:
            show_image_in_gui(overlay_png)
        else:
            _show_no_preview("Keine neue Vorschau erzeugt (Overlay fehlt).")

    if root is None:
        return roc.choose_axis_and_side(preview_png, vert_axis_x, horiz_axis_y, default_axis)

    dialog = tk.Toplevel(root)
    dialog.title("Achse und Klebe-Seite wählen")
    dialog.grab_set()

    info = (
        "Bitte Vorschau unten im Fenster anschauen.\n\n"
        "Achsen-Bedeutung:\n"
        "  • vertikal: Klebe-Seite sitzt unten/oben\n"
        "  • horizontal: Klebe-Seite sitzt links/rechts\n\n"
        "Klebe-Seite:\n"
        "  • unten = Klebe-Seite unten (oder links)\n"
        "  • oben  = Klebe-Seite oben (oder rechts)"
    )
    tk.Label(dialog, text=info, justify="left").pack(padx=10, pady=10)

    if preselected_axis in ("vertical", "horizontal") and preselected_side in ("u", "o"):
        tk.Label(
            dialog,
            text=f"Vorwahl aus 3D-Import: Achse={preselected_axis}, Klebe-Seite={preselected_side}",
            justify="left",
            fg="#1f6f3f",
        ).pack(padx=10, pady=(0, 10), anchor="w")

    axis_frame = tk.LabelFrame(dialog, text="Achse")
    axis_frame.pack(fill="x", padx=10, pady=5)
    axis_default = default_axis if default_axis in ("vertical", "horizontal") else None
    if axis_default is None and preselected_axis in ("vertical", "horizontal"):
        axis_default = preselected_axis
    axis_var = tk.StringVar(value=axis_default or "vertical")
    tk.Radiobutton(axis_frame, text="vertikal", value="vertical", variable=axis_var).pack(anchor="w", padx=5, pady=2)
    tk.Radiobutton(axis_frame, text="horizontal", value="horizontal", variable=axis_var).pack(anchor="w", padx=5, pady=2)

    side_frame = tk.LabelFrame(dialog, text="Klebe-Seite")
    side_frame.pack(fill="x", padx=10, pady=5)
    side_default = default_side if default_side in ("u", "o") else None
    if side_default is None and preselected_side in ("u", "o"):
        side_default = preselected_side
    side_var = tk.StringVar(value=side_default or "u")
    tk.Radiobutton(side_frame, text="unten (bzw. links)", value="u", variable=side_var).pack(anchor="w", padx=5, pady=2)
    tk.Radiobutton(side_frame, text="oben (bzw. rechts)", value="o", variable=side_var).pack(anchor="w", padx=5, pady=2)

    result = {"axis": None, "side": None}

    def on_ok():
        result["axis"] = axis_var.get()
        result["side"] = side_var.get()
        dialog.destroy()

    tk.Button(dialog, text="OK", command=on_ok).pack(pady=10)
    dialog.transient(root)
    dialog.wait_window(dialog)

    axis_choice = result["axis"] or (default_axis if default_axis in ("vertical", "horizontal") else "vertical")
    side_flag = result["side"] or "u"
    print(f"\n→ Gewählte Achse (GUI): {axis_choice}, Klebe-Seite: {side_flag}")
    return axis_choice, side_flag


def select_axis_and_side_for_frame(frame_path: Path) -> bool:
    """Wählt Achse/Seite vor dem Vergleich und merkt die Auswahl."""
    global preselected_axis, preselected_side, axis_dialog_count, last_querschnitt_lock_side_point

    if frame_path is None or not frame_path.exists():
        append_log("⚠️ Achsenwahl: Rahmen fehlt.\n")
        return False

    frame_poly = roc.load_frame_main_polyline(frame_path)
    if not frame_poly:
        append_log("⚠️ Achsenwahl: Konnte Rahmenkontur nicht bestimmen.\n")
        return False

    frame_axis_vertical = roc.estimate_vertical_symmetry_axis_x(frame_poly)
    frame_axis_horizontal = roc.estimate_horizontal_symmetry_axis_y(frame_poly)

    axis_auto = None
    eps_axis = 1.0
    if abs(frame_axis_vertical) < eps_axis and abs(frame_axis_horizontal) >= eps_axis:
        axis_auto = "vertical"
    elif abs(frame_axis_horizontal) < eps_axis and abs(frame_axis_vertical) >= eps_axis:
        axis_auto = "horizontal"

    _ensure_output_namespace(log_change=False)
    out_dir = PREVIEW_OUTPUT_DIR
    out_dir.mkdir(parents=True, exist_ok=True)
    preview_path = out_dir / f"{_make_output_stem(frame_path.stem)}_symmetrieachsen.png"
    roc.save_symmetry_preview(
        frame_poly,
        frame_axis_vertical,
        frame_axis_horizontal,
        preview_path,
        lock_side_point=last_querschnitt_lock_side_point,
    )

    axis_dialog_count = 0
    default_axis = preselected_axis if preselected_axis in ("vertical", "horizontal") else axis_auto
    default_side = preselected_side if preselected_side in ("u", "o") else "u"
    axis_choice, side_flag = gui_choose_axis_and_side(
        preview_path,
        frame_axis_vertical,
        frame_axis_horizontal,
        default_axis,
        default_side,
    )

    preselected_axis = axis_choice
    preselected_side = side_flag
    return True


def show_latest_png_after_run():
    """
    Wird nach Polygon-Open + externer Biegung aufgerufen.
    Zeigt bevorzugt eine FEM-Vorschau oder ein Overlay.
    """
    if last_preview_png is not None and last_preview_png.exists():
        show_image_in_gui(last_preview_png)
        return
    if fem_preview_attempted:
        append_log("⚠️ Keine FEM-Vorschau vorhanden – kein Fallback-PNG angezeigt.\n")
        return

    if selected_frame_path is None:
        return

    # Overlay (offen) + Ergebnis (FEM) übereinander anzeigen
    overlay_open = _find_latest_png_with_patterns(
        [PREVIEW_OUTPUT_DIR, OUTPUT_ROOT],
        patterns=[
            "*_overlay_offen.png",
            "*overlay_offen*.png",
            "*overlay*.png",
        ],
    )

    search_dirs = [BIEGE_OUTPUT_DIR, OUTPUT_ROOT]
    fem_png = _find_latest_png_with_patterns(
        search_dirs,
        patterns=[
            "*_fem*deform*.png",
            "*_fem*.png",
        ],
    )
    if overlay_open is not None and fem_png is not None:
        stacked = _stack_preview_pngs(
            overlay_open,
            fem_png,
            (BIEGE_OUTPUT_DIR / "stacked_open_result.png"),
        )
        if stacked is not None:
            show_image_in_gui(stacked)
            return

    if fem_png is not None:
        show_image_in_gui(fem_png)
        return

    _show_no_preview("Keine FEM-Vorschau erzeugt.")


def _load_polylines_from_dxf(path: Path) -> list[list[tuple[float, float]]]:
    """Liest alle (LW)POLYLINEs aus einer DXF als Liste von Punktlisten."""
    if not EZDXF_AVAILABLE:
        return []
    doc = ezdxf.readfile(str(path))
    msp = doc.modelspace()
    polylines: list[list[tuple[float, float]]] = []
    for e in msp.query("LWPOLYLINE"):
        pts = [(float(p[0]), float(p[1])) for p in e.get_points()]
        if len(pts) >= 2:
            polylines.append(pts)
    for e in msp.query("POLYLINE"):
        pts = [(float(v.dxf.location.x), float(v.dxf.location.y)) for v in e.vertices]
        if len(pts) >= 2:
            polylines.append(pts)
    return polylines


def _nearest_point_on_segment(p, a, b):
    ax, ay = a
    bx, by = b
    px, py = p
    abx = bx - ax
    aby = by - ay
    ab_len2 = abx * abx + aby * aby
    if ab_len2 < 1e-12:
        return a
    t = ((px - ax) * abx + (py - ay) * aby) / ab_len2
    t = max(0.0, min(1.0, t))
    return (ax + t * abx, ay + t * aby)


def _nearest_point_on_polyline(p, poly_pts):
    best = None
    best_d2 = float("inf")
    for i in range(len(poly_pts) - 1):
        a = poly_pts[i]
        b = poly_pts[i + 1]
        q = _nearest_point_on_segment(p, a, b)
        d2 = (p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best = q
    return best, math.sqrt(best_d2) if best is not None else float("inf")


def _coerce_xy_point(value) -> tuple[float, float] | None:
    try:
        if isinstance(value, dict):
            for key in ("point", "midpoint", "center", "anchor", "xy", "p"):
                if key in value:
                    p = _coerce_xy_point(value.get(key))
                    if p is not None:
                        return p
            pts = value.get("points") or value.get("vertices")
            if isinstance(pts, list) and pts:
                parsed = [_coerce_xy_point(p) for p in pts]
                parsed = [p for p in parsed if p is not None]
                if parsed:
                    return (
                        float(sum(p[0] for p in parsed) / len(parsed)),
                        float(sum(p[1] for p in parsed) / len(parsed)),
                    )
            p0 = _coerce_xy_point(value.get("start") or value.get("p0") or value.get("a"))
            p1 = _coerce_xy_point(value.get("end") or value.get("p1") or value.get("b"))
            if p0 is not None and p1 is not None:
                return ((p0[0] + p1[0]) * 0.5, (p0[1] + p1[1]) * 0.5)
            return None
        if isinstance(value, (list, tuple)) and len(value) >= 2:
            if all(isinstance(v, (int, float, np.integer, np.floating)) for v in value[:2]):
                x = float(value[0])
                y = float(value[1])
                if math.isfinite(x) and math.isfinite(y):
                    return (x, y)
            parsed = [_coerce_xy_point(p) for p in value]
            parsed = [p for p in parsed if p is not None]
            if parsed:
                return (
                    float(sum(p[0] for p in parsed) / len(parsed)),
                    float(sum(p[1] for p in parsed) / len(parsed)),
                )
    except Exception:
        return None
    return None


def _normalize_querschnitt_marker_points(raw) -> list[tuple[float, float]]:
    if raw is None:
        return []
    if isinstance(raw, dict):
        p = _coerce_xy_point(raw)
        return [p] if p is not None else []
    if not isinstance(raw, list):
        p = _coerce_xy_point(raw)
        return [p] if p is not None else []
    out: list[tuple[float, float]] = []
    for item in raw:
        p = _coerce_xy_point(item)
        if p is not None:
            out.append(p)
    return out


def _project_points_to_frame_contour(
    points: list[tuple[float, float]],
    frame_pts: list[tuple[float, float]],
) -> list[tuple[float, float]]:
    if not points or not frame_pts:
        return []
    frame_loop = _ensure_closed_loop(list(frame_pts))
    projected: list[tuple[float, float]] = []
    for p in points:
        q, _d = _nearest_point_on_polyline(p, frame_loop)
        if q is not None:
            projected.append((float(q[0]), float(q[1])))
    return projected


def _draw_querschnitt_points_on_frame(
    ax,
    frame_pts: list[tuple[float, float]],
    shift_x: float,
    mossgummi_points: list[tuple[float, float]] | None = None,
    kante_points: list[tuple[float, float]] | None = None,
) -> list[tuple[float, float]]:
    if ax is None or not frame_pts:
        return []
    drawn: list[tuple[float, float]] = []

    def _scatter(points, color: str, label: str, marker: str = "o") -> None:
        nonlocal drawn
        projected = _project_points_to_frame_contour(points or [], frame_pts)
        if not projected:
            return
        plot_pts = [(float(x) + float(shift_x), float(y)) for x, y in projected]
        ax.scatter(
            [p[0] for p in plot_pts],
            [p[1] for p in plot_pts],
            s=7,
            c=color,
            marker=marker,
            edgecolors="white",
            linewidths=0.25,
            zorder=10,
            label=label,
        )
        drawn.extend(plot_pts)

    _scatter(mossgummi_points or [], "#0d47a1", "3D Moosgummi-Punkt", marker="o")
    _scatter(kante_points or [], "#ff7f0e", "3D Kantenmarkierung", marker="s")
    return drawn


def _approx_min_distance_polyline_to_polyline(poly_pts: list[tuple[float, float]],
                                              frame_pts: list[tuple[float, float]],
                                              return_pair: bool = False,
                                              samples_per_seg: int = 12):
    if len(poly_pts) < 2 or len(frame_pts) < 2:
        return (float("inf"), None, None) if return_pair else float("inf")
    min_d = float("inf")
    best_pair = (None, None)
    for i in range(len(poly_pts) - 1):
        a0 = poly_pts[i]
        a1 = poly_pts[i + 1]
        for s in range(samples_per_seg + 1):
            t = s / samples_per_seg
            p = (a0[0] + t * (a1[0] - a0[0]), a0[1] + t * (a1[1] - a0[1]))
            q, d = _nearest_point_on_polyline(p, frame_pts)
            if d < min_d:
                min_d = d
                best_pair = (p, q)
                if min_d <= 0.0:
                    break
    if return_pair:
        return min_d, best_pair[0], best_pair[1]
    return min_d


def _line_segment_intersection_param(p, n, a, b):
    """Schnittpunkt der Geraden p+t*n mit Segment a->b. Gibt (t, point) oder None."""
    def cross2(u, v):
        return u[0] * v[1] - u[1] * v[0]

    r = n
    s = (b[0] - a[0], b[1] - a[1])
    den = cross2(r, s)
    if abs(den) < 1e-12:
        return None
    ap = (a[0] - p[0], a[1] - p[1])
    t = cross2(ap, s) / den
    u = cross2(ap, r) / den
    if 0.0 <= u <= 1.0:
        pt = (p[0] + t * r[0], p[1] + t * r[1])
        return t, pt
    return None


def _orthogonal_min_distance_segment_to_frame(seg_a, seg_b, frame_pts, samples_per_seg=12):
    """Min. Abstand eines Segmentes zur Rahmenkontur (nearest sampling)."""
    vx = seg_b[0] - seg_a[0]
    vy = seg_b[1] - seg_a[1]
    v_len = math.hypot(vx, vy)
    if v_len < 1e-9:
        return float("inf"), None, None
    frame_loop = _ensure_closed_loop(list(frame_pts))
    min_d = float("inf")
    best_pair = (None, None)
    for i in range(samples_per_seg + 1):
        t = i / samples_per_seg
        p = (seg_a[0] + t * vx, seg_a[1] + t * vy)
        best_pt, best = _nearest_point_on_polyline(p, frame_loop)
        if best is not None and best < min_d:
            min_d = float(best)
            best_pair = (p, best_pt)
    return min_d, best_pair[0], best_pair[1]


def _orthogonal_min_distance_polyline_to_frame(poly_pts, frame_pts, return_pair=False):
    if len(poly_pts) < 2 or len(frame_pts) < 2:
        return (float("inf"), None, None) if return_pair else float("inf")
    min_d = float("inf")
    best_pair = (None, None)
    for i in range(len(poly_pts) - 1):
        a0 = poly_pts[i]
        a1 = poly_pts[i + 1]
        d, p_seg, p_frame = _orthogonal_min_distance_segment_to_frame(a0, a1, frame_pts)
        if d < min_d:
            min_d = d
            best_pair = (p_seg, p_frame)
    if return_pair:
        return min_d, best_pair[0], best_pair[1]
    return min_d


def _approx_min_distance_between_polylines(poly_a: list[tuple[float, float]],
                                           poly_b: list[tuple[float, float]],
                                           return_pair: bool = False,
                                           samples_per_seg: int = 12):
    if len(poly_a) < 2 or len(poly_b) < 2:
        return (float("inf"), None, None) if return_pair else float("inf")
    min_d = float("inf")
    best_pair = (None, None)
    for i in range(len(poly_a) - 1):
        a0 = poly_a[i]
        a1 = poly_a[i + 1]
        for s in range(samples_per_seg + 1):
            t = s / samples_per_seg
            p = (a0[0] + t * (a1[0] - a0[0]), a0[1] + t * (a1[1] - a0[1]))
            q, d = _nearest_point_on_polyline(p, poly_b)
            if d < min_d:
                min_d = d
                best_pair = (p, q)
                if min_d <= 0.0:
                    break
    if return_pair:
        return min_d, best_pair[0], best_pair[1]
    return min_d


def _closest_endpoints(seg_a: list[tuple[float, float]],
                       seg_b: list[tuple[float, float]]):
    if len(seg_a) < 2 or len(seg_b) < 2:
        return None
    a0, a1 = seg_a[0], seg_a[-1]
    b0, b1 = seg_b[0], seg_b[-1]
    candidates = [(a0, b0), (a0, b1), (a1, b0), (a1, b1)]
    best = min(candidates, key=lambda p: (p[0][0] - p[1][0]) ** 2 + (p[0][1] - p[1][1]) ** 2)
    return best


def _flatten_polylines(polys: list[list[tuple[float, float]]]) -> list[tuple[float, float]]:
    pts: list[tuple[float, float]] = []
    for seg in polys:
        pts.extend(seg)
    return pts


def _polyline_centroid(pts: list[tuple[float, float]]) -> tuple[float, float]:
    if not pts:
        return (0.0, 0.0)
    sx = sum(p[0] for p in pts)
    sy = sum(p[1] for p in pts)
    n = len(pts)
    return (sx / n, sy / n)


def _min_distance_segment_to_polyline(seg_a, seg_b, frame_pts, return_pair: bool = False):
    min_d = float("inf")
    best_pair = (None, None)
    for i in range(len(frame_pts)):
        f0 = frame_pts[i]
        f1 = frame_pts[(i + 1) % len(frame_pts)]
        d, p_seg, p_frame = _segment_distance(seg_a, seg_b, f0, f1, return_pair=True)
        if d < min_d:
            min_d = d
            best_pair = (p_seg, p_frame)
            if min_d <= 0.0:
                break
    if return_pair:
        return min_d, best_pair[0], best_pair[1]
    return min_d


def _segment_distance(p1, p2, q1, q2, return_pair: bool = False):
    if _segments_intersect(p1, p2, q1, q2):
        return (0.0, p1, p1) if return_pair else 0.0
    d1, ps1, pf1 = _point_segment_distance(p1, q1, q2, return_pair=True)
    d2, ps2, pf2 = _point_segment_distance(p2, q1, q2, return_pair=True)
    d3, ps3, pf3 = _point_segment_distance(q1, p1, p2, return_pair=True)
    d4, ps4, pf4 = _point_segment_distance(q2, p1, p2, return_pair=True)
    candidates = [(d1, ps1, pf1), (d2, ps2, pf2), (d3, ps3, pf3), (d4, ps4, pf4)]
    d, ps, pf = min(candidates, key=lambda t: t[0])
    return (d, ps, pf) if return_pair else d


def _point_segment_distance(p, a, b, return_pair: bool = False):
    ax, ay = a
    bx, by = b
    px, py = p
    abx = bx - ax
    aby = by - ay
    ab_len2 = abx * abx + aby * aby
    if ab_len2 < 1e-12:
        d = math.hypot(px - ax, py - ay)
        return (d, p, a) if return_pair else d
    t = ((px - ax) * abx + (py - ay) * aby) / ab_len2
    t = max(0.0, min(1.0, t))
    projx = ax + t * abx
    projy = ay + t * aby
    d = math.hypot(px - projx, py - projy)
    proj = (projx, projy)
    return (d, p, proj) if return_pair else d


def _segments_intersect(p1, p2, q1, q2) -> bool:
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    def on_seg(a, b, p):
        return (
            min(a[0], b[0]) - 1e-9 <= p[0] <= max(a[0], b[0]) + 1e-9
            and min(a[1], b[1]) - 1e-9 <= p[1] <= max(a[1], b[1]) + 1e-9
        )

    o1 = orient(p1, p2, q1)
    o2 = orient(p1, p2, q2)
    o3 = orient(q1, q2, p1)
    o4 = orient(q1, q2, p2)
    if o1 == 0 and on_seg(p1, p2, q1):
        return True
    if o2 == 0 and on_seg(p1, p2, q2):
        return True
    if o3 == 0 and on_seg(q1, q2, p1):
        return True
    if o4 == 0 and on_seg(q1, q2, p2):
        return True
    return (o1 > 0) != (o2 > 0) and (o3 > 0) != (o4 > 0)


# --------- GUI-Callbacks --------- #

def on_select_frame():
    """Rahmen-DXF über Datei-Dialog wählen."""
    global selected_frame_path, root, preselected_axis, preselected_side, preselected_montageart
    global last_open_dxf, last_frame_dxf, last_open_overlay_png, last_preview_png
    global _poly_edit_model, _poly_edit_base_points
    global last_querschnitt_lock_side_point, last_querschnitt_preview_png, last_querschnitt_marked_edges
    global last_querschnitt_mossgummi_points, last_querschnitt_kante_points
    global current_input_is_querschnitt, ENFORCE_OPEN_SYMMETRY

    initialdir = roc.BASE_DIR if getattr(roc, "BASE_DIR", Path.home()).exists() else Path.home()
    file = filedialog.askopenfilename(
        title="Rahmen-DXF auswählen",
        initialdir=str(initialdir),
        filetypes=[("DXF-Dateien", "*.dxf *.DXF"), ("Alle Dateien", "*.*")]
    )
    if not file:
        return

    _reset_main_edit_state()
    selected_frame_path = Path(file)
    current_input_is_querschnitt = False
    if _is_test_mode():
        if project_name_var is not None and not (project_name_var.get() or "").strip():
            project_name_var.set(_sanitize_output_name(selected_frame_path.stem))
        _activate_test_output_context("Rahmen-Auswahl", reset=True)
    else:
        project_context = _choose_project_context(selected_frame_path, title="Projekt für Rahmen anlegen")
        if project_context is None:
            selected_frame_path = None
            return
        project_name, output_base, enforce_symmetry = project_context
        ENFORCE_OPEN_SYMMETRY = bool(enforce_symmetry)
        _apply_project_context(project_name, output_base, context="Rahmen-Auswahl", log_change=True)
        append_log(f"ℹ️ Projektmodus: Symmetrie={'an' if ENFORCE_OPEN_SYMMETRY else 'aus'}\n")
    frame_var.set(str(selected_frame_path))
    preselected_axis = None
    preselected_side = None
    preselected_montageart = None
    last_open_dxf = None
    last_frame_dxf = None
    last_open_overlay_png = None
    last_preview_png = None
    last_querschnitt_lock_side_point = None
    last_querschnitt_preview_png = None
    last_querschnitt_marked_edges = []
    last_querschnitt_mossgummi_points = []
    last_querschnitt_kante_points = []
    _poly_edit_model = None
    _poly_edit_base_points = None
    append_log(f"📂 Rahmen gewählt: {selected_frame_path}\n")
    _refresh_output_preview_browser()
    run_auto_frame_lock_compare(selected_frame_path)


def _read_last_querschnitt_export() -> tuple[Path | None, dict | None]:
    if not LAST_EXPORT_FILE.exists():
        return None, None
    try:
        raw = LAST_EXPORT_FILE.read_text(encoding="utf-8").strip()
    except Exception:
        return None, None
    if not raw:
        return None, None

    try:
        payload = json.loads(raw)
    except Exception:
        payload = None

    if isinstance(payload, dict):
        path_raw = payload.get("dxf_mean_path") or payload.get("dxf_path") or payload.get("path")
        if not path_raw:
            return None, payload
        cand = Path(str(path_raw)).expanduser()
        if not cand.is_absolute():
            cand = (LAST_EXPORT_FILE.parent / cand).resolve()
        return (cand if cand.exists() else None), payload

    cand = Path(raw).expanduser()
    if not cand.is_absolute():
        cand = (LAST_EXPORT_FILE.parent / cand).resolve()
    return (cand if cand.exists() else None), None


def _resolve_last_querschnitt_mesh(export_meta: dict | None, dxf_path: Path | None = None) -> Path | None:
    if isinstance(export_meta, dict):
        for key in ("source_mesh_path", "mesh_path", "obj_path", "source_path"):
            raw = export_meta.get(key)
            if not raw:
                continue
            cand = Path(str(raw)).expanduser()
            if not cand.is_absolute():
                cand = (LAST_EXPORT_FILE.parent / cand).resolve()
            if cand.exists():
                return cand

    if dxf_path is None:
        return None
    stem = dxf_path.stem
    for suffix in ("_querschnitt_stack", "_querschnitt"):
        if stem.endswith(suffix):
            stem = stem[: -len(suffix)]
            break
    for ext in (".obj", ".ply", ".stl", ".glb", ".vtp", ".vtk"):
        cand = dxf_path.with_name(stem + ext)
        if cand.exists():
            return cand
    return None


def _resolve_project_meta_path(root_path: Path, meta_path: Path, raw_path: object) -> Path | None:
    if not raw_path:
        return None
    p = Path(str(raw_path)).expanduser()
    if p.is_absolute():
        return p

    # Project metadata stores copied sources relative to the project root
    # ("source/foo.obj"). Older metadata may be relative to the json file.
    candidates = [
        (root_path / p).resolve(),
        (meta_path.parent / p).resolve(),
    ]
    for cand in candidates:
        if cand.exists():
            return cand
    return candidates[0]


def _read_project_querschnitt_export(project_root: Path | None) -> tuple[Path | None, dict | None]:
    if project_root is None:
        return None, None
    try:
        root_path = Path(project_root).expanduser().resolve()
    except Exception:
        root_path = Path(project_root)
    candidates: list[Path] = []
    manifest_path = root_path / "projekt.json"
    if manifest_path.exists():
        try:
            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
            sources = manifest.get("sources") if isinstance(manifest, dict) else {}
            raw = sources.get("last_querschnitt_export") if isinstance(sources, dict) else None
            if raw:
                p = Path(str(raw)).expanduser()
                candidates.append(p if p.is_absolute() else root_path / p)
        except Exception:
            pass
    candidates.append(root_path / "source" / "last_querschnitt_export.json")

    for meta_path in candidates:
        try:
            if not meta_path.exists():
                continue
            payload = json.loads(meta_path.read_text(encoding="utf-8"))
            if not isinstance(payload, dict):
                continue
            payload = dict(payload)
            for key in ("source_mesh_path", "mesh_path", "obj_path", "source_path", "dxf_mean_path", "dxf_path", "path"):
                raw_path = payload.get(key)
                if not raw_path:
                    continue
                resolved = _resolve_project_meta_path(root_path, meta_path, raw_path)
                if resolved is not None:
                    payload[key] = str(resolved)
            dxf_raw = payload.get("dxf_mean_path") or payload.get("dxf_path") or payload.get("path")
            dxf_path = None
            if dxf_raw:
                dxf_path = Path(str(dxf_raw)).expanduser()
                if not dxf_path.exists():
                    dxf_path = None
            return dxf_path, payload
        except Exception:
            continue
    return None, None


def on_reopen_querschnitt_tool():
    """Öffnet den zuletzt exportierten 3D-Scan wieder zur Ansicht/Bearbeitung."""
    if not GUIAKTUELLE_SCRIPT.exists():
        append_log(f"❌ 3D-Tool nicht gefunden: {GUIAKTUELLE_SCRIPT}\n")
        return

    dxf, export_meta = _read_project_querschnitt_export(Path(OUTPUT_ROOT))
    if dxf is None and not isinstance(export_meta, dict):
        dxf, export_meta = _read_last_querschnitt_export()
    if dxf is None and not isinstance(export_meta, dict):
        messagebox.showinfo("3D-Scan", "Noch kein Querschnitt exportiert.")
        append_log("ℹ️ 3D-Scan ansehen: Noch kein Querschnitt exportiert.\n")
        return

    mesh_path = _resolve_last_querschnitt_mesh(export_meta, dxf)
    if mesh_path is None:
        checked = []
        if isinstance(export_meta, dict):
            for key in ("source_mesh_path", "mesh_path", "obj_path", "source_path"):
                raw = export_meta.get(key)
                if raw:
                    checked.append(f"{key}={raw}")
        if dxf is not None:
            checked.append(f"dxf={dxf}")
        detail = "; ".join(checked) if checked else "keine Pfadangaben in den Metadaten"
        messagebox.showinfo(
            "3D-Scan",
            "Noch kein 3D-Scan zum letzten Querschnitt gefunden.\nBitte einmal über '3D-Import' öffnen/exportieren.",
        )
        append_log(f"⚠️ 3D-Scan ansehen: Quelldatei zum letzten Querschnitt nicht gefunden ({detail}).\n")
        return

    append_log(f"ℹ️ Öffne aktuellen 3D-Scan: {mesh_path}\n")
    try:
        env = os.environ.copy()
        env["POLYGONFIRST_MONTAGEART"] = _get_active_montageart()
        env["POLYGONFIRST_QUERSCHNITT_STEP_MM"] = str(float(QUERSCHNITT_STEP_MM))
        env["POLYGONFIRST_QUERSCHNITT_SIDES"] = str(int(QUERSCHNITT_SIDES))
        env["POLYGONFIRST_QUERSCHNITT_SIDE_MODE"] = str(QUERSCHNITT_SIDE_MODE)
        env["POLYGONFIRST_ENFORCE_SYMMETRY"] = "1" if ENFORCE_OPEN_SYMMETRY else "0"
        slug = _ensure_output_namespace(log_change=False)
        if slug:
            env["POLYGONFIRST_PROJECT_NAME"] = slug
            env["POLYGONFIRST_OUTPUT_DIR"] = str(OUTPUT_ROOT)
        subprocess.Popen([sys.executable, str(GUIAKTUELLE_SCRIPT), str(mesh_path)], env=env)
    except Exception as e:
        append_log(f"❌ 3D-Scan konnte nicht geöffnet werden: {e}\n")
        messagebox.showerror("3D-Scan", f"3D-Scan konnte nicht geöffnet werden:\n{e}")


def _derive_axis_side_from_lock_side_point(frame_path: Path,
                                           point_xy: tuple[float, float] | list[float] | None) -> tuple[str, str] | None:
    if point_xy is None or len(point_xy) < 2:
        return None
    try:
        px = float(point_xy[0])
        py = float(point_xy[1])
    except Exception:
        return None

    frame_poly = roc.load_frame_main_polyline(frame_path)
    if not frame_poly:
        return None

    vert_axis_x = float(roc.estimate_vertical_symmetry_axis_x(frame_poly))
    horiz_axis_y = float(roc.estimate_horizontal_symmetry_axis_y(frame_poly))
    dx = px - vert_axis_x
    dy = py - horiz_axis_y
    if abs(dx) < 1e-9 and abs(dy) < 1e-9:
        return None

    if abs(dy) >= abs(dx):
        return ("vertical", "o" if dy > 0.0 else "u")
    return ("horizontal", "o" if dx > 0.0 else "u")


def on_run_querschnitt_tool():
    """Startet GUIAKTEUELLE.py und lädt danach den neuesten Querschnitt-DXF."""
    global selected_frame_path, frame_var, preselected_axis, preselected_side, preselected_montageart
    global last_open_dxf, last_frame_dxf, last_open_overlay_png, last_preview_png
    global _poly_edit_model, _poly_edit_base_points
    global last_querschnitt_lock_side_point, last_querschnitt_preview_png, last_querschnitt_marked_edges
    global last_querschnitt_mossgummi_points, last_querschnitt_kante_points
    global current_input_is_querschnitt, ENFORCE_OPEN_SYMMETRY

    if not GUIAKTUELLE_SCRIPT.exists():
        append_log(f"❌ 3D-Tool nicht gefunden: {GUIAKTUELLE_SCRIPT}\n")
        return

    mesh_file = filedialog.askopenfilename(
        title="3D-Scan auswählen",
        initialdir=str(Path.home()),
        filetypes=[
            ("3D-Dateien", "*.obj *.ply *.stl *.glb *.vtp *.vtk"),
            ("OBJ-Dateien", "*.obj"),
            ("Alle Dateien", "*.*"),
        ],
    )
    if not mesh_file:
        return
    mesh_path = Path(mesh_file)
    if _is_test_mode():
        project_name = _sanitize_output_name(project_name_var.get() if project_name_var is not None else "") or _sanitize_output_name(mesh_path.stem) or "test"
        if project_name_var is not None and not (project_name_var.get() or "").strip():
            project_name_var.set(project_name)
        output_base = BASE_OUTPUT_ROOT
        _activate_test_output_context("3D-Import", reset=True)
    else:
        project_context = _choose_project_context(mesh_path, title="Projekt für 3D-Scan anlegen")
        if project_context is None:
            return
        project_name, output_base, enforce_symmetry = project_context
        ENFORCE_OPEN_SYMMETRY = bool(enforce_symmetry)
        _apply_project_context(project_name, output_base, context="3D-Import", log_change=True)
        append_log(f"ℹ️ Projektmodus: Symmetrie={'an' if ENFORCE_OPEN_SYMMETRY else 'aus'}\n")

    append_log("\n====== Starte 3D-Tool (Querschnitt) ======\n")
    append_log("$ " + " ".join([sys.executable, str(GUIAKTUELLE_SCRIPT), str(mesh_path)]) + "\n")

    try:
        env = os.environ.copy()
        env["POLYGONFIRST_MONTAGEART"] = _get_active_montageart()
        env["POLYGONFIRST_PROJECT_NAME"] = _auto_prefix_output_name(_sanitize_output_name(project_name))
        env["POLYGONFIRST_OUTPUT_DIR"] = str(OUTPUT_ROOT)
        env["POLYGONFIRST_QUERSCHNITT_STEP_MM"] = str(float(QUERSCHNITT_STEP_MM))
        env["POLYGONFIRST_QUERSCHNITT_SIDES"] = str(int(QUERSCHNITT_SIDES))
        env["POLYGONFIRST_QUERSCHNITT_SIDE_MODE"] = str(QUERSCHNITT_SIDE_MODE)
        env["POLYGONFIRST_ENFORCE_SYMMETRY"] = "1" if ENFORCE_OPEN_SYMMETRY else "0"
    except Exception as e:
        append_log(f"❌ 3D-Tool konnte nicht gestartet werden: {e}\n")
        return
    append_log(
        "ℹ️ Projektparameter 3D-Schnitte: "
        f"Abstand={QUERSCHNITT_STEP_MM:.2f} mm, "
        f"Anzahl je Seite={QUERSCHNITT_SIDES}, "
        f"Seite={QUERSCHNITT_SIDE_MODE}\n"
    )

    def _after_tool_done():
        global selected_frame_path, frame_var, preselected_axis, preselected_side, preselected_montageart
        global last_open_dxf, last_frame_dxf, last_open_overlay_png, last_preview_png
        global _poly_edit_model, _poly_edit_base_points
        global last_querschnitt_lock_side_point, last_querschnitt_preview_png, last_querschnitt_marked_edges
        global last_querschnitt_mossgummi_points, last_querschnitt_kante_points
        global current_input_is_querschnitt

        dxf = None
        export_meta = None
        dxf, export_meta = _read_last_querschnitt_export()
        if isinstance(export_meta, dict) and export_meta.get("cancelled"):
            append_log("⏹ Querschnitt-Export abgebrochen.\n")
            return

        if dxf is None:
            search_dirs = [
                PROJECT_ROOT / "3D-Scan",
                PROJECT_ROOT,
            ]
            dxf = _find_latest_dxf_with_patterns(
                search_dirs,
                patterns=[
                    "*_querschnitt.dxf",
                    "*_querschnitt_stack.dxf",
                    "cross_section*.dxf",
                ],
            )

        if dxf is None:
            append_log("⚠️ Kein Querschnitt-DXF gefunden.\n")
            return

        _reset_main_edit_state()
        selected_frame_path = Path(dxf)
        current_input_is_querschnitt = True
        frame_var.set(str(selected_frame_path))
        if _is_test_mode():
            _activate_test_output_context("3D-Import", reset=False)
        else:
            _apply_project_context(project_name, output_base, context="3D-Import", log_change=False)
        preselected_axis = None
        preselected_side = None
        preselected_montageart = None
        last_querschnitt_lock_side_point = None
        last_querschnitt_preview_png = None
        last_querschnitt_marked_edges = []
        last_querschnitt_mossgummi_points = []
        last_querschnitt_kante_points = []
        side_point = export_meta.get("lock_side_point_aligned") if isinstance(export_meta, dict) else None
        if side_point is not None and len(side_point) >= 2:
            try:
                last_querschnitt_lock_side_point = (float(side_point[0]), float(side_point[1]))
            except Exception:
                last_querschnitt_lock_side_point = None
        inferred = _derive_axis_side_from_lock_side_point(selected_frame_path, side_point)
        if inferred is not None:
            preselected_axis, preselected_side = inferred
        # Direkt aus 3D-Tool-Editor übernehmen, falls vorhanden (überschreibt Inferenz)
        if isinstance(export_meta, dict):
            explicit_axis = export_meta.get("axis_choice")
            explicit_side = export_meta.get("side_flag")
            if explicit_axis in ("vertical", "horizontal"):
                preselected_axis = explicit_axis
            if explicit_side in ("u", "o"):
                preselected_side = explicit_side
        if isinstance(export_meta, dict):
            marked_edges = export_meta.get("marked_edges_aligned")
            if isinstance(marked_edges, list):
                last_querschnitt_marked_edges = marked_edges
            last_querschnitt_mossgummi_points = _normalize_querschnitt_marker_points(
                export_meta.get("mossgummi_points_aligned")
            )
            last_querschnitt_kante_points = _normalize_querschnitt_marker_points(
                export_meta.get("kante_points_aligned")
            )
            if not last_querschnitt_kante_points and last_querschnitt_marked_edges:
                last_querschnitt_kante_points = _normalize_querschnitt_marker_points(last_querschnitt_marked_edges)
            m3d = export_meta.get("montageart")
            if m3d is not None:
                preselected_montageart = _normalize_montageart(m3d)
        last_open_dxf = None
        last_frame_dxf = None
        last_open_overlay_png = None
        last_preview_png = None
        _poly_edit_model = None
        _poly_edit_base_points = None
        append_log(f"✅ Querschnitt geladen: {selected_frame_path}\n")
        if inferred is not None:
            append_log(
                f"📍 Klebe-Seite aus 3D-Punkt übernommen: Achse={preselected_axis}, Klebe-Seite={preselected_side}\n"
            )
        if preselected_montageart is not None:
            append_log(f"📍 Montageart aus 3D-Tool übernommen: {preselected_montageart}\n")
        if last_querschnitt_marked_edges:
            append_log(f"📍 Kantenmarkierungen aus 3D-Tool übernommen: {len(last_querschnitt_marked_edges)}\n")
        if last_querschnitt_mossgummi_points:
            append_log(f"📍 Moosgummi-Punkte aus 3D-Tool übernommen: {len(last_querschnitt_mossgummi_points)}\n")
        if last_querschnitt_kante_points:
            append_log(f"📍 Kantenpunkte aus 3D-Tool übernommen: {len(last_querschnitt_kante_points)}\n")
        if isinstance(export_meta, dict):
            png_raw = export_meta.get("png_path")
            if png_raw:
                try:
                    png_cand = Path(str(png_raw)).expanduser()
                    if not png_cand.is_absolute():
                        png_cand = (LAST_EXPORT_FILE.parent / png_cand).resolve()
                    if png_cand.exists():
                        last_querschnitt_preview_png = png_cand
                        show_image_in_gui(png_cand)
                        append_log(f"🖼 Querschnitt-PNG angezeigt: {png_cand}\n")
                except Exception:
                    pass
        _refresh_output_preview_browser()
        run_auto_frame_lock_compare(selected_frame_path)

    def _run_tool():
        try:
            proc = subprocess.Popen([sys.executable, str(GUIAKTUELLE_SCRIPT), str(mesh_path)], env=env)
            proc.wait()
        except Exception as exc:
            root.after(0, lambda: append_log(f"❌ 3D-Tool konnte nicht gestartet werden: {exc}\n"))
            return
        root.after(0, _after_tool_done)

    threading.Thread(target=_run_tool, daemon=True).start()


def _ensure_polygonfirst_output_dirs() -> None:
    _ensure_output_namespace(log_change=False)
    _configure_external_module_paths()
    for d in (
        OUTPUT_ROOT,
        DXF_OUTPUT_DIR,
        OPEN_OUTPUT_DIR,
        CLOSED_OUTPUT_DIR,
        COMBINED_OUTPUT_DIR,
        FERTIG_OUTPUT_DIR,
        PREVIEW_OUTPUT_DIR,
        FEM_OUTPUT_DIR,
        BIEGE_OUTPUT_DIR,
    ):
        d.mkdir(parents=True, exist_ok=True)


def _enforce_open_symmetry_about_axis(points, axis_x: float):
    """
    Erzwingt eine paarweise Links/Rechts-Symmetrie der offenen Kontur
    (Index i <-> n-1-i) um die vertikale Achse axis_x.
    X wird gespiegelt, Y wird paarweise gemittelt, damit die Symmetrie
    auch numerisch sauber bleibt.
    """
    try:
        arr = np.array(points, dtype=float)
    except Exception:
        return points
    if arr.ndim != 2 or arr.shape[1] != 2 or len(arr) < 2:
        return points

    out = arr.copy()
    n = len(arr)
    ax = float(axis_x)

    for i in range(n // 2):
        j = n - 1 - i
        y_mean = 0.5 * (float(arr[i, 1]) + float(arr[j, 1]))
        half_span = 0.5 * (abs(float(arr[i, 0]) - ax) + abs(float(arr[j, 0]) - ax))
        if float(arr[i, 0]) <= float(arr[j, 0]):
            out[i, 0] = ax - half_span
            out[j, 0] = ax + half_span
        else:
            out[i, 0] = ax + half_span
            out[j, 0] = ax - half_span
        out[i, 1] = y_mean
        out[j, 1] = y_mean

    if (n % 2) == 1:
        out[n // 2, 0] = ax

    return out


def _outside_clearance_profile_points() -> list[tuple[float, float]]:
    vals = [
        POLY_OUTSIDE_CLEARANCE_BOTTOM_MM,
        POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM,
        POLY_OUTSIDE_CLEARANCE_MID_MM,
        POLY_OUTSIDE_CLEARANCE_MID_TOP_MM,
        POLY_OUTSIDE_CLEARANCE_TOP_MM,
    ]
    cleaned: list[float] = []
    for v in vals:
        try:
            fv = float(v)
        except Exception:
            fv = 0.0
        if not math.isfinite(fv) or fv < 0.0:
            fv = 0.0
        cleaned.append(float(fv))
    return [
        (0.00, cleaned[0]),  # unten
        (0.25, cleaned[1]),  # mitte unten
        (0.50, cleaned[2]),  # mitte
        (0.75, cleaned[3]),  # mitte oben
        (1.00, cleaned[4]),  # oben
    ]


def _build_polygonfirst_closed_polygon_from_frame(
    frame_path: Path,
    axis_choice: str,
    side_flag: str,
    scale_x: float = 1.0,
    scale_y: float = 1.0,
    collapse_min_bend_deg: float | None = 10.0,
) -> tuple[list[tuple[float, float]], str, str, object, list[tuple[float, float]]]:
    """Erzeugt den ausgerichteten Rahmen und das geschlossene Polygon als Basiszustand."""
    _ensure_polygonfirst_output_dirs()

    ring = rp.load_closed_polyline_from_dxf(str(frame_path))
    ring, axis_choice, side_flag = rp.normalize_to_vertical_axis(ring, axis_choice, side_flag)
    # Zusaetzliche Regel: Pivot immer unten.
    # In der aktuellen Biegelogik liegt der Pivot unten, wenn side_flag == "u".
    if side_flag == "o":
        if hasattr(rp, "_rotate_points_about_center"):
            ring = rp._rotate_points_about_center(ring, 180.0)
        else:
            c = np.mean(np.array(ring, dtype=float), axis=0)
            ring = (np.array(ring, dtype=float) - c) * -1.0 + c
        side_flag = "u"
        print("ℹ️ Pivot-Unten-Regel: Geometrie um 180° gedreht und Seite auf 'u' gesetzt.")

    poly_pts = None
    axis = None
    last_err: Exception | None = None
    if not ENFORCE_OPEN_SYMMETRY:
        attempt_cfgs = [
            {"segments_target": 9, "min_angle": 10.0},
            {"segments_target": 10, "min_angle": 10.0},
            {"segments_target": 10, "min_angle": 9.0},
            {"segments_target": 11, "min_angle": 9.0},
            {"segments_target": 11, "min_angle": 8.0},
        ]
        for cfg in attempt_cfgs:
            try:
                if not hasattr(rp, "polygonize_unsymmetric"):
                    raise RuntimeError("polygonize_unsymmetric nicht verfügbar")
                poly_pts, axis = rp.polygonize_unsymmetric(
                    ring_world=ring,
                    segments_target=cfg["segments_target"],
                    auto=True,
                    seg_min=9,
                    seg_max=13,
                    min_edge_len=POLY_MIN_EDGE_LEN_MM,
                    min_angle=float(cfg["min_angle"]),
                    axis_choice=axis_choice,
                    side_flag=side_flag,
                    fixed_seg_len=LOCK_FEATURE_TOTAL_LEN_MM,
                    outside_clearance=POLY_OUTSIDE_CLEARANCE_DEFAULT_MM,
                    outside_clearance_profile=_outside_clearance_profile_points(),
                    hard_outside_clearance=True,
                    max_inside_cut_area_mm2=POLY_MAX_INSIDE_CUT_AREA_MM2,
                )
                print(
                    "ℹ️ Unsymmetrischer Polygon-Fallback erfolgreich: "
                    f"seg_start={cfg['segments_target']}, "
                    "clear_profile="
                    f"({POLY_OUTSIDE_CLEARANCE_BOTTOM_MM:.1f}/"
                    f"{POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM:.1f}/"
                    f"{POLY_OUTSIDE_CLEARANCE_MID_MM:.1f}/"
                    f"{POLY_OUTSIDE_CLEARANCE_MID_TOP_MM:.1f}/"
                    f"{POLY_OUTSIDE_CLEARANCE_TOP_MM:.1f}), "
                    f"min_angle={cfg['min_angle']}"
                )
                break
            except Exception as e:
                last_err = e
                print(
                    "↪ Unsym. Versuch fehlgeschlagen: "
                    f"seg_start={cfg['segments_target']}, "
                    "clear_profile="
                    f"({POLY_OUTSIDE_CLEARANCE_BOTTOM_MM:.1f}/"
                    f"{POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM:.1f}/"
                    f"{POLY_OUTSIDE_CLEARANCE_MID_MM:.1f}/"
                    f"{POLY_OUTSIDE_CLEARANCE_MID_TOP_MM:.1f}/"
                    f"{POLY_OUTSIDE_CLEARANCE_TOP_MM:.1f}), "
                    f"min_angle={cfg['min_angle']} ({e})"
                )
                continue
    else:
        attempt_cfgs = [
            {"segments_target": 9, "min_angle": 10.0},
            {"segments_target": 10, "min_angle": 10.0},
            {"segments_target": 10, "min_angle": 9.0},
            {"segments_target": 11, "min_angle": 9.0},
            {"segments_target": 11, "min_angle": 8.0},
        ]
        for cfg in attempt_cfgs:
            try:
                poly_pts, axis = rp.polygonize_with_fallback(
                    ring_world=ring,
                    segments_target=cfg["segments_target"],
                    auto=True,
                    seg_min=9,
                    seg_max=13,
                    min_edge_len=POLY_MIN_EDGE_LEN_MM,
                    min_angle=float(cfg["min_angle"]),
                    axis_choice=axis_choice,
                    side_flag=side_flag,
                    fixed_seg_len=LOCK_FEATURE_TOTAL_LEN_MM,
                    outside_clearance=POLY_OUTSIDE_CLEARANCE_DEFAULT_MM,
                    outside_clearance_profile=_outside_clearance_profile_points(),
                    hard_outside_clearance=True,
                    max_inside_cut_area_mm2=POLY_MAX_INSIDE_CUT_AREA_MM2,
                )
                print(
                    "ℹ️ Polygon-Fallback erfolgreich: "
                    f"seg_start={cfg['segments_target']}, "
                    "clear_profile="
                    f"({POLY_OUTSIDE_CLEARANCE_BOTTOM_MM:.1f}/"
                    f"{POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM:.1f}/"
                    f"{POLY_OUTSIDE_CLEARANCE_MID_MM:.1f}/"
                    f"{POLY_OUTSIDE_CLEARANCE_MID_TOP_MM:.1f}/"
                    f"{POLY_OUTSIDE_CLEARANCE_TOP_MM:.1f}), "
                    f"min_angle={cfg['min_angle']}"
                )
                break
            except Exception as e:
                last_err = e
                print(
                    "↪ Versuch fehlgeschlagen: "
                    f"seg_start={cfg['segments_target']}, "
                    "clear_profile="
                    f"({POLY_OUTSIDE_CLEARANCE_BOTTOM_MM:.1f}/"
                    f"{POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM:.1f}/"
                    f"{POLY_OUTSIDE_CLEARANCE_MID_MM:.1f}/"
                    f"{POLY_OUTSIDE_CLEARANCE_MID_TOP_MM:.1f}/"
                    f"{POLY_OUTSIDE_CLEARANCE_TOP_MM:.1f}), "
                    f"min_angle={cfg['min_angle']} ({e})"
                )
                continue

    if poly_pts is None or axis is None:
        if last_err is not None:
            raise last_err
        raise RuntimeError("Polygon konnte nicht erzeugt werden.")
    # Neue Regel: oben/unten auf der Symmetrieachse jeweils POLY_AXIS_END_GAP_MM Abstand zum Rahmen.
    # Umsetzung in Achsen-Koordinaten (x entlang Symmetrieachse):
    # min/max-x des Polygons werden affine auf
    # [frame_min-POLY_AXIS_END_GAP_MM, frame_max+POLY_AXIS_END_GAP_MM] gemappt.
    try:
        frame_local, _, _ = rp.to_axis_frame(ring, axis)
        poly_local, o_loc, R_loc = rp.to_axis_frame(poly_pts, axis)
        fmin = float(np.min(frame_local[:, 0]))
        fmax = float(np.max(frame_local[:, 0]))
        pmin = float(np.min(poly_local[:, 0]))
        pmax = float(np.max(poly_local[:, 0]))
        if (pmax - pmin) > 1e-9:
            tmin = fmin - POLY_AXIS_END_GAP_MM
            tmax = fmax + POLY_AXIS_END_GAP_MM
            a = (tmax - tmin) / (pmax - pmin)
            b = tmin - a * pmin
            poly_local[:, 0] = a * poly_local[:, 0] + b
            poly_pts = rp.from_axis_frame(poly_local, o_loc, R_loc)
    except Exception:
        pass

    # Optional: geschlossene Polygonkontur anisotrop skalieren (vor Ableitung des offenen Schlosses).
    sx = float(scale_x)
    sy = float(scale_y)
    if abs(sx - 1.0) > 1e-12 or abs(sy - 1.0) > 1e-12:
        axis_x, pivot_y = _compute_polygon_scale_anchor(_points_to_list(poly_pts), _points_to_list(ring))
        poly_pts = _points_to_array(_scale_points_about_anchor(_points_to_list(poly_pts), axis_x, pivot_y, sx, sy))
        print(
            "ℹ️ Polygon-Skalierung angewendet (geschlossenes Polygon): "
            f"X={sx:.3f} um Achse x={axis_x:.3f}, "
            f"Y={sy:.3f} um Pivot-y={pivot_y:.3f}"
        )
    return _points_to_list(ring), axis_choice, side_flag, axis, _points_to_list(poly_pts)


def _create_open_polygon_from_frame(
    frame_path: Path,
    axis_choice: str,
    side_flag: str,
    scale_x: float = 1.0,
    scale_y: float = 1.0,
    collapse_min_bend_deg: float | None = 10.0,
) -> tuple[Path, Path, Path]:
    """Erstellt oder ersetzt den Polygon-First-Workspace und schreibt beide Vorschauen."""
    global polygonfirst_state

    frame_pts, axis_choice, side_flag, axis, polygon_pts = _build_polygonfirst_closed_polygon_from_frame(
        frame_path,
        axis_choice,
        side_flag,
        scale_x=scale_x,
        scale_y=scale_y,
        collapse_min_bend_deg=collapse_min_bend_deg,
    )
    open_pts = _build_polygonfirst_open_from_polygon(
        polygon_pts,
        frame_pts,
        axis,
        side_flag,
        collapse_min_bend_deg=collapse_min_bend_deg,
    )
    open_pts_axis_only = _build_polygonfirst_open_from_polygon(
        polygon_pts,
        frame_pts,
        axis,
        side_flag,
        bend_mode="axis_only",
        collapse_min_bend_deg=collapse_min_bend_deg,
    )
    laser_info = _compute_laser_segment_info(open_pts)
    open_norm_pts, _cum_tmp, open_seg_lens, _total_tmp = _polyline_length_profile(open_pts, close=False)
    moss_initial_segment = _default_mossgummi_segment_index(open_norm_pts)
    moss_initial_info = _compute_segment_position_info(open_norm_pts, moss_initial_segment)
    montageart_value = _normalize_montageart(preselected_montageart)

    stem = _make_output_stem(frame_path.stem)
    polygonfirst_state = PolygonFirstWorkspaceState(
        frame_path=frame_path,
        frame_pts=frame_pts,
        axis_choice=axis_choice,
        side_flag=side_flag,
        axis=axis,
        polygon_pts=polygon_pts,
        reference_closed_polygon_pts=_build_polygonfirst_closed_polygon_with_lock(
            polygon_pts,
            axis,
            side_flag,
        ),
        closed_polygon_pts=_reconstruct_closed_polygon_with_lock_from_open(open_pts),
        open_pts=open_pts,
        open_pts_axis_only=open_pts_axis_only,
        laser_segment_index=int(laser_info["segment_index"]) if laser_info is not None else None,
        laser_position_mm=_default_laser_position_mm(laser_info),
        mossgummi_segment_index=int(moss_initial_segment) if moss_initial_segment is not None else None,
        mossgummi_position_mm=_default_mossgummi_position_mm(moss_initial_info),
        scan_mossgummi_points=list(last_querschnitt_mossgummi_points),
        scan_kante_points=list(last_querschnitt_kante_points),
        montageart=montageart_value,
        laser_segment_info=laser_info,
        collapse_min_bend_deg=collapse_min_bend_deg,
        frame_aligned=OPEN_OUTPUT_DIR / f"{stem}_rahmen_aligned.dxf",
        open_dxf=OPEN_OUTPUT_DIR / f"{stem}_offen_polygon.dxf",
        polygon_dxf=OPEN_OUTPUT_DIR / f"{stem}_polygon_closed.dxf",
        open_overlay_png=PREVIEW_OUTPUT_DIR / f"{stem}_overlay_offen.png",
    )
    initial_laser_entry = (
        [{
            "segment_index": int(laser_info["segment_index"]),
            "position_mm": float(_default_laser_position_mm(laser_info)),
        }]
        if laser_info is not None
        else []
    )
    initial_moss_entry = (
        [{
            "segment_index": int(moss_initial_segment),
            "position_mm": float(_default_mossgummi_position_mm(moss_initial_info)),
        }]
        if moss_initial_segment is not None
        else []
    )
    polygonfirst_state.laser_entries = initial_laser_entry
    polygonfirst_state.mossgummi_entries = initial_moss_entry
    polygonfirst_state.klebegummi_start_mm = float(MOSSGUMMI_EXTRA_START_MM)
    _refresh_polygonfirst_workspace_outputs(show_preview=False)
    return (
        polygonfirst_state.open_dxf,
        polygonfirst_state.frame_aligned,
        polygonfirst_state.open_overlay_png,
    )


def _show_open_overlay_preview():
    """Zeigt die aktuelle Open-Overlay-PNG im GUI an (Rahmen + Schloss offen)."""
    if polygonfirst_state is not None:
        _show_polygonfirst_workspace_preview()
        return
    global last_open_overlay_png
    if last_open_overlay_png is not None and last_open_overlay_png.exists():
        show_image_in_gui(last_open_overlay_png)
        return
    overlay = _find_latest_png_with_patterns(
        [PREVIEW_OUTPUT_DIR, OUTPUT_ROOT],
        patterns=[
            "*_overlay_offen.png",
            "*overlay_offen*.png",
            "*overlay*.png",
        ],
    )
    if overlay is not None:
        last_open_overlay_png = overlay
        show_image_in_gui(overlay)
        return
    _show_no_preview("Keine Overlay-PNG gefunden.")


def _save_polygonfirst_open_overlay(
    frame_dxf: Path,
    open_points: list[tuple[float, float]],
    out_png: Path,
    open_points_axis_only: list[tuple[float, float]] | None = None,
    laser_segment_index: int | None = None,
    laser_position_mm: float | None = None,
    mossgummi_segment_index: int | None = None,
    mossgummi_position_mm: float | None = None,
) -> None:
    if not MATPLOTLIB_AVAILABLE:
        return
    try:
        frame_pts = _load_closed_contour_dxf(frame_dxf)
        if not frame_pts:
            frame_pts = roc.load_frame_main_polyline(frame_dxf)
        if not frame_pts:
            return

        axis_x = roc.estimate_vertical_symmetry_axis_x(frame_pts)
        shift_x = -axis_x
        frame_plot = [(x + shift_x, y) for (x, y) in frame_pts]
        open_plot = [(x + shift_x, y) for (x, y) in open_points]
        open_plot_axis_only = (
            [(x + shift_x, y) for (x, y) in open_points_axis_only]
            if open_points_axis_only
            else []
        )

        all_x = [p[0] for p in frame_plot] + [p[0] for p in open_plot] + [p[0] for p in open_plot_axis_only]
        all_y = [p[1] for p in frame_plot] + [p[1] for p in open_plot] + [p[1] for p in open_plot_axis_only]
        x_min_plot, x_max_plot = min(all_x), max(all_x)
        y_min_plot, y_max_plot = min(all_y), max(all_y)

        fig, ax = plt.subplots()
        fx = [p[0] for p in frame_plot]
        fy = [p[1] for p in frame_plot]
        ox = [p[0] for p in open_plot]
        oy = [p[1] for p in open_plot]
        ax.plot(fx, fy, label="Rahmen", linewidth=0.8, color="#1f77b4")
        ax.plot(ox, oy, label="Schloss offen", linewidth=0.8, color="#d62728")
        if open_plot_axis_only:
            ax.plot(
                [p[0] for p in open_plot_axis_only],
                [p[1] for p in open_plot_axis_only],
                label="Schloss offen (1.5mm Achse)",
                linewidth=0.9,
                color="#9467bd",
                linestyle="--",
            )

        label_positions = _annotate_full_edit_model(open_plot, laser_segment_index=laser_segment_index)
        if label_positions:
            all_x.extend(p[0] for p in label_positions)
            all_y.extend(p[1] for p in label_positions)
            x_min_plot, x_max_plot = min(all_x), max(all_x)
            y_min_plot, y_max_plot = min(all_y), max(all_y)

        laser_positions = _draw_laser_segment_highlight(
            ax,
            open_plot,
            laser_segment_index,
            position_mm=laser_position_mm,
        )
        if laser_positions:
            all_x.extend(p[0] for p in laser_positions)
            all_y.extend(p[1] for p in laser_positions)
            x_min_plot, x_max_plot = min(all_x), max(all_x)
            y_min_plot, y_max_plot = min(all_y), max(all_y)

        moss_positions = _draw_mossgummi_rectangles(
            ax,
            open_plot,
            mossgummi_segment_index,
            position_mm=mossgummi_position_mm,
        )
        if moss_positions:
            all_x.extend(p[0] for p in moss_positions)
            all_y.extend(p[1] for p in moss_positions)
            x_min_plot, x_max_plot = min(all_x), max(all_x)
            y_min_plot, y_max_plot = min(all_y), max(all_y)

        scan_moss_points = (
            list(getattr(polygonfirst_state, "scan_mossgummi_points", []) or [])
            if polygonfirst_state is not None
            else list(last_querschnitt_mossgummi_points)
        )
        scan_kante_points = (
            list(getattr(polygonfirst_state, "scan_kante_points", []) or [])
            if polygonfirst_state is not None
            else list(last_querschnitt_kante_points)
        )
        scan_marker_positions = _draw_querschnitt_points_on_frame(
            ax,
            frame_pts,
            shift_x,
            mossgummi_points=scan_moss_points,
            kante_points=scan_kante_points,
        )
        if scan_marker_positions:
            all_x.extend(p[0] for p in scan_marker_positions)
            all_y.extend(p[1] for p in scan_marker_positions)
            x_min_plot, x_max_plot = min(all_x), max(all_x)
            y_min_plot, y_max_plot = min(all_y), max(all_y)

        ax.plot([0, 0], [y_min_plot, y_max_plot], linestyle="--", linewidth=0.8, color="black", label="Symmetrieachse")
        pad_x = 0.1 * max(1e-6, (x_max_plot - x_min_plot))
        pad_y = 0.1 * max(1e-6, (y_max_plot - y_min_plot))
        ax.set_xlim(x_min_plot - pad_x, x_max_plot + pad_x)
        ax.set_ylim(y_min_plot - pad_y, y_max_plot + pad_y)
        ax.set_aspect("equal", adjustable="box")
        ax.grid(True, linewidth=0.2)
        ax.legend(
            fontsize=6,
            framealpha=0.65,
            borderpad=0.22,
            labelspacing=0.2,
            handlelength=1.2,
            handletextpad=0.35,
            loc="best",
        )
        ax.set_title("Rahmen + Schloss offen (Polygon-First)")
        fig.tight_layout()
        _save_fig_supersampled(fig, ax, out_png, dpi=200, scale=2, source="overlay_offen")
        plt.close(fig)
    except Exception:
        pass


def _bend_deg_for_display(val) -> float:
    try:
        if hasattr(roc, "_smallest_angle_deg"):
            return float(roc._smallest_angle_deg(float(val)))
    except Exception:
        pass
    try:
        return float(abs(math.degrees(float(val))))
    except Exception:
        return 0.0


def _build_full_segment_edit_model(points):
    """Build edit model on all vertices: every segment + every interior bend is editable."""
    if not points or len(points) < 3:
        return None
    kp_indices = list(range(len(points)))
    if hasattr(roc, "_build_main_edit_model_from_kp"):
        try:
            model = roc._build_main_edit_model_from_kp(points, kp_indices, None)
            if model is not None:
                return model
        except Exception:
            pass

    pts = [tuple(p) for p in points]
    seg_dirs = []
    seg_lens = []
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        vx, vy = (bx - ax), (by - ay)
        ll = math.hypot(vx, vy)
        seg_lens.append(float(ll))
        if ll > 1e-12:
            seg_dirs.append((vx / ll, vy / ll))
        else:
            seg_dirs.append((0.0, 0.0))

    bend_signed = []
    bend_indices = []
    for i in range(1, len(seg_dirs)):
        v1 = seg_dirs[i - 1]
        v2 = seg_dirs[i]
        cross = v1[0] * v2[1] - v1[1] * v2[0]
        dot = v1[0] * v2[0] + v1[1] * v2[1]
        bend_signed.append(float(math.atan2(cross, dot)))
        bend_indices.append(i)

    return {
        "kp_indices": kp_indices,
        "keypoints": pts,
        "seg_dirs": seg_dirs,
        "seg_lens": seg_lens,
        "bend_signed": bend_signed,
        "bend_indices": bend_indices,
        "mid_bend_idx": None,
        "mid_bend_pos": None,
    }


def _build_main_bend_controls(points, full_model):
    if not points or full_model is None:
        return []

    controls = []
    try:
        cum, _ = roc.cumulative_lengths(points)
    except Exception:
        cum = None

    bend_indices = full_model.get("bend_indices") or []
    bend_signed = full_model.get("bend_signed") or []
    for i, bend_idx in enumerate(bend_indices):
        bend_pos = i
        if bend_pos < 0 or bend_pos + 1 >= len(full_model.get("seg_lens") or []):
            continue
        angle_rad = 0.0
        if bend_pos < len(bend_signed):
            angle_rad = float(bend_signed[bend_pos])
        s_mm = float(cum[bend_idx]) if cum is not None and bend_idx < len(cum) else None
        controls.append(
            {
                "label": f"B{i + 1}",
                "bend_idx": int(bend_idx),
                "bend_pos": int(bend_pos),
                "left_seg_pos": int(bend_pos),
                "right_seg_pos": int(bend_pos + 1),
                "angle_deg": _bend_deg_for_display(angle_rad),
                "angle_rad": angle_rad,
                "s_mm": s_mm,
            }
        )
    return controls


def _compute_outward_label_vector(anchor, center, fallback=None) -> tuple[float, float]:
    vx = float(anchor[0] - center[0])
    vy = float(anchor[1] - center[1])
    norm = math.hypot(vx, vy)
    if norm <= 1e-9 and fallback is not None:
        vx = float(fallback[0])
        vy = float(fallback[1])
        norm = math.hypot(vx, vy)
    if norm <= 1e-9:
        return (0.0, 1.0)
    return (vx / norm, vy / norm)


def _segment_outward_normal(pa, pb, center) -> tuple[float, float]:
    dx = float(pb[0] - pa[0])
    dy = float(pb[1] - pa[1])
    seg_len = math.hypot(dx, dy)
    if seg_len <= 1e-9:
        return _compute_outward_label_vector(pa, center)

    nx0, ny0 = -dy / seg_len, dx / seg_len
    nx1, ny1 = -nx0, -ny0
    mid = ((pa[0] + pb[0]) * 0.5, (pa[1] + pb[1]) * 0.5)
    rx = mid[0] - center[0]
    ry = mid[1] - center[1]
    if nx0 * rx + ny0 * ry >= nx1 * rx + ny1 * ry:
        return (nx0, ny0)
    return (nx1, ny1)


def _callout_side_from_vector(vec) -> str:
    ux, uy = vec
    if abs(ux) >= abs(uy):
        return "right" if ux >= 0.0 else "left"
    return "top" if uy >= 0.0 else "bottom"


def _distribute_callout_axis_positions(targets: list[float], low: float, high: float, min_gap: float) -> list[float]:
    if not targets:
        return []
    if high < low:
        low, high = high, low

    positions = [min(high, max(low, float(t))) for t in targets]
    positions.sort()

    for i in range(1, len(positions)):
        need = positions[i - 1] + min_gap
        if positions[i] < need:
            positions[i] = need

    overflow = positions[-1] - high
    if overflow > 0.0:
        positions = [p - overflow for p in positions]
        for i in range(len(positions) - 2, -1, -1):
            need = positions[i + 1] - min_gap
            if positions[i] > need:
                positions[i] = need
        underflow = low - positions[0]
        if underflow > 0.0:
            positions = [p + underflow for p in positions]

    return positions


def _laser_segment_indices(points, segment_index: int | None) -> list[int]:
    if not points or segment_index is None:
        return []
    try:
        seg_idx0 = int(segment_index) - 1
    except Exception:
        return []
    n_seg = len(points) - 1
    if seg_idx0 < 0 or seg_idx0 >= n_seg:
        return []
    if not ENFORCE_OPEN_SYMMETRY and polygonfirst_state is not None:
        entries = _state_laser_entries()
        indices = []
        for item in entries:
            idx0 = int(item["segment_index"]) - 1
            if 0 <= idx0 < n_seg and idx0 not in indices:
                indices.append(idx0)
        return indices or [seg_idx0]
    mirror_idx0 = n_seg - 1 - seg_idx0
    indices = [seg_idx0]
    if mirror_idx0 != seg_idx0:
        indices.append(mirror_idx0)
    return indices


def _draw_laser_segment_highlight(
    ax,
    points,
    segment_index: int | None,
    position_mm: float | None = None,
):
    if ax is None or not points:
        return []
    try:
        seg_idx_selected = int(segment_index) - 1 if segment_index is not None else None
    except Exception:
        seg_idx_selected = None
    specs: list[tuple[int, float, str]] = []
    if not ENFORCE_OPEN_SYMMETRY and polygonfirst_state is not None:
        for number, item in enumerate(_state_laser_entries(), start=1):
            idx0 = int(item["segment_index"]) - 1
            if 0 <= idx0 < len(points) - 1:
                specs.append((idx0, float(item["position_mm"]), f"L{number}"))
    if not specs and seg_idx_selected is not None:
        specs = [
            (idx0, float(position_mm) if position_mm is not None else float("nan"), "L")
            for idx0 in _laser_segment_indices(points, segment_index)
        ]
    mids: list[tuple[float, float]] = []
    for seg_idx0, requested_pos, label in specs:
        if seg_idx0 < 0 or seg_idx0 + 1 >= len(points):
            continue
        pa = points[seg_idx0]
        pb = points[seg_idx0 + 1]
        seg_len = math.hypot(pb[0] - pa[0], pb[1] - pa[1])
        if seg_len <= 1e-9:
            continue
        if math.isfinite(requested_pos):
            pos = max(0.0, min(seg_len, requested_pos))
            t = pos / seg_len
        else:
            t = 0.5
        if ENFORCE_OPEN_SYMMETRY and seg_idx_selected is not None and seg_idx0 != seg_idx_selected:
            t = 1.0 - t
        mid = (
            pa[0] + (pb[0] - pa[0]) * t,
            pa[1] + (pb[1] - pa[1]) * t,
        )
        dx = pb[0] - pa[0]
        dy = pb[1] - pa[1]
        nx, ny = (0.0, 1.0) if seg_len <= 1e-9 else (-dy / seg_len, dx / seg_len)
        tick_len = max(1.2, min(3.0, seg_len * 0.12))
        tick_a = (mid[0] - nx * tick_len * 0.5, mid[1] - ny * tick_len * 0.5)
        tick_b = (mid[0] + nx * tick_len * 0.5, mid[1] + ny * tick_len * 0.5)
        ax.plot(
            [tick_a[0], tick_b[0]],
            [tick_a[1], tick_b[1]],
            color="#f2c200",
            linewidth=1.0,
            alpha=0.95,
            solid_capstyle="round",
            zorder=7,
        )
        ax.scatter([mid[0]], [mid[1]], s=10, c="#f2c200", edgecolors="white", linewidths=0.35, zorder=8)
        ax.text(
            mid[0],
            mid[1],
            label,
            fontsize=6,
            color="#b58900",
            ha="center",
            va="bottom",
            zorder=8,
        )
        mids.append(mid)
    return mids


def _compute_mossgummi_rectangles(
    points: list[tuple[float, float]] | np.ndarray,
    segment_index: int | None,
    position_mm: float | None = None,
    rect_width_mm: float = MOSSGUMMI_RECT_WIDTH_MM,
    rect_length_mm: float = MOSSGUMMI_RECT_LENGTH_MM,
) -> list[list[tuple[float, float]]]:
    markers = _compute_mossgummi_s_markers(points, segment_index, position_mm=position_mm)
    if not markers:
        return []
    pts = _normalize_polyline_points(points, close=False)
    if len(pts) < 2:
        return []
    try:
        closed = _reconstruct_closed_polygon_with_lock_from_open(pts)
    except Exception:
        closed = None
    centroid_src = closed if closed and len(closed) >= 3 else pts
    cx = float(np.mean([p[0] for p in centroid_src]))
    cy = float(np.mean([p[1] for p in centroid_src]))
    markers_base = [m for m in markers if not bool(m.get("extra_fixpoint"))]
    markers_extra = [m for m in markers if bool(m.get("extra_fixpoint"))]
    rects: list[list[tuple[float, float]]] = []
    if markers_base:
        rects.extend(
            _mossgummi_rectangles_from_markers_on_polyline(
                pts,
                markers_base,
                centroid=(cx, cy),
                rect_width_mm=rect_width_mm,
                rect_length_mm=rect_length_mm,
                closed_contour=False,
            )
        )
    if markers_extra:
        rects.extend(
            _mossgummi_rectangles_from_markers_on_polyline(
                pts,
                markers_extra,
                centroid=(cx, cy),
                rect_width_mm=MOSSGUMMI_EXTRA_RECT_WIDTH_MM,
                rect_length_mm=MOSSGUMMI_EXTRA_RECT_LENGTH_MM,
                closed_contour=False,
            )
        )
    return rects


def _polyline_length_profile(
    points: list[tuple[float, float]] | np.ndarray,
    close: bool = False,
) -> tuple[list[tuple[float, float]], np.ndarray, np.ndarray, float]:
    pts = _normalize_polyline_points(points, close=False)
    if not close and len(pts) >= 2 and pts[0] == pts[-1]:
        # Offene Konturen kommen teils mit doppeltem Endpunkt aus DXF-Readern.
        # Für s-Position und Spiegelsegment muss die Linie dann wieder offen sein.
        pts = list(pts[:-1])
    if close and len(pts) >= 2 and pts[0] != pts[-1]:
        pts = list(pts) + [pts[0]]
    if len(pts) < 2:
        return pts, np.asarray([0.0], dtype=float), np.asarray([], dtype=float), 0.0
    seg_lens = [
        math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        for i in range(len(pts) - 1)
    ]
    seg_lens_arr = np.asarray(seg_lens, dtype=float)
    cum = np.concatenate(([0.0], np.cumsum(seg_lens_arr))) if seg_lens_arr.size else np.asarray([0.0], dtype=float)
    total = float(cum[-1]) if cum.size else 0.0
    return pts, cum, seg_lens_arr, total


def _sample_polyline_at_s(
    points: list[tuple[float, float]] | np.ndarray,
    s_mm: float,
    close: bool = False,
) -> dict | None:
    pts, cum, seg_lens, total = _polyline_length_profile(points, close=close)
    if len(pts) < 2 or total <= 1e-9:
        return None
    s = float(s_mm)
    if close:
        s = s % total
    else:
        s = max(0.0, min(total, s))
    seg_idx = None
    local_t = 0.0
    for i in range(len(seg_lens)):
        seg_len = float(seg_lens[i])
        if seg_len <= 1e-9:
            continue
        s0 = float(cum[i])
        s1 = float(cum[i + 1])
        if s <= s1 + 1e-9 or i == (len(seg_lens) - 1):
            seg_idx = i
            local_t = max(0.0, min(1.0, (s - s0) / seg_len))
            break
    if seg_idx is None:
        return None
    pa = pts[seg_idx]
    pb = pts[seg_idx + 1]
    dx = float(pb[0] - pa[0])
    dy = float(pb[1] - pa[1])
    seg_len = math.hypot(dx, dy)
    if seg_len <= 1e-9:
        return None
    tx = dx / seg_len
    ty = dy / seg_len
    anchor = (pa[0] + dx * local_t, pa[1] + dy * local_t)
    return {
        "anchor": anchor,
        "tangent": (tx, ty),
        "segment_index0": int(seg_idx),
        "total_mm": float(total),
    }


def _resolve_fixpoint_anchor_on_open_polyline(
    points: list[tuple[float, float]] | np.ndarray,
) -> tuple[float, float] | None:
    pts = _normalize_polyline_points(points, close=False)
    if len(pts) < 2:
        return None

    axis_x = 0.5 * (min(float(p[0]) for p in pts) + max(float(p[0]) for p in pts))
    try:
        st = polygonfirst_state
    except Exception:
        st = None
    if st is not None and getattr(st, "frame_pts", None):
        try:
            axis_x = float(roc.estimate_vertical_symmetry_axis_x(list(st.frame_pts)))
        except Exception:
            try:
                frame_arr = _points_to_array(list(st.frame_pts))
                if len(frame_arr):
                    axis_x = float(np.mean(frame_arr[:, 0]))
            except Exception:
                pass

    axis_hits = _polyline_axis_intersections_y(pts, axis_x)
    if axis_hits:
        pivot_y = min(axis_hits)
    else:
        # Fallback: tiefster Punkt nahe der Symmetrieachse.
        pivot_y = min(pts, key=lambda p: (abs(float(p[0]) - axis_x), float(p[1])))[1]
    return (float(axis_x), float(pivot_y))


def _polyline_axis_intersections_y(
    points: list[tuple[float, float]],
    axis_x: float,
    tol: float = 1e-6,
) -> list[float]:
    hits: list[float] = []
    ax = float(axis_x)
    for i in range(len(points) - 1):
        x0, y0 = points[i]
        x1, y1 = points[i + 1]
        x0 = float(x0)
        y0 = float(y0)
        x1 = float(x1)
        y1 = float(y1)
        dx = x1 - x0
        if abs(dx) <= tol:
            if abs(x0 - ax) <= tol:
                hits.extend([y0, y1])
            continue
        t = (ax - x0) / dx
        if -tol <= t <= 1.0 + tol:
            t = max(0.0, min(1.0, t))
            hits.append(y0 + t * (y1 - y0))
    return _sorted_unique_values(hits, tol=1e-5)


def _middle_axis_s_candidates_on_polyline(
    points: list[tuple[float, float]] | np.ndarray,
    axis_x: float,
    tol: float = 1e-6,
) -> list[float]:
    pts, cum, seg_lens, total = _polyline_length_profile(points, close=False)
    if len(pts) < 2 or total <= 1e-9:
        return []
    ax = float(axis_x)
    candidates: list[float] = []
    for i in range(len(seg_lens)):
        seg_len = float(seg_lens[i])
        if seg_len <= 1e-12:
            continue
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        x0 = float(x0)
        x1 = float(x1)
        dx = x1 - x0
        if abs(dx) <= tol:
            if abs(x0 - ax) <= tol:
                candidates.extend([float(cum[i]), float(cum[i + 1])])
            continue
        t = (ax - x0) / dx
        if -tol <= t <= 1.0 + tol:
            t = max(0.0, min(1.0, float(t)))
            candidates.append(float(cum[i] + t * seg_len))
    if not candidates:
        return []
    # Das mittlere Schlosssegment liegt in der Abwicklung in der Nähe von total/2.
    best = min(candidates, key=lambda s: abs(float(s) - 0.5 * float(total)))
    return [float(best)]


def _compute_mossgummi_s_markers(
    points: list[tuple[float, float]] | np.ndarray,
    segment_index: int | None,
    position_mm: float | None = None,
    *,
    include_extra: bool = True,
    _single: bool = False,
) -> list[dict]:
    if not _single and not ENFORCE_OPEN_SYMMETRY and polygonfirst_state is not None:
        combined: list[dict] = []
        for item in _state_mossgummi_entries():
            combined.extend(
                _compute_mossgummi_s_markers(
                    points,
                    int(item["segment_index"]),
                    position_mm=float(item["position_mm"]),
                    include_extra=False,
                    _single=True,
                )
            )
        if include_extra:
            combined.extend(_compute_klebegummi_s_markers(points))
        return combined

    pts, cum, seg_lens, total = _polyline_length_profile(points, close=False)
    if len(pts) < 2 or segment_index is None or total <= 1e-9:
        return []
    try:
        seg_idx_selected = int(segment_index) - 1
    except Exception:
        return []
    n_seg = len(pts) - 1
    if seg_idx_selected < 0 or seg_idx_selected >= n_seg:
        return []
    sel_len = float(seg_lens[seg_idx_selected]) if seg_idx_selected < len(seg_lens) else 0.0
    if sel_len <= 1e-9:
        return []
    max_start = max(0.0, sel_len - float(MOSSGUMMI_RECT_LENGTH_MM))
    pos_clamped = max(0.0, min(max_start, float(position_mm) if position_mm is not None else _default_mossgummi_position_mm({"segment_length_mm": sel_len})))
    t_main = pos_clamped / sel_len
    axis_x = 0.5 * (min(float(p[0]) for p in pts) + max(float(p[0]) for p in pts))
    pa_sel = pts[seg_idx_selected]
    pb_sel = pts[seg_idx_selected + 1]
    anchor_sel = (
        pa_sel[0] + (pb_sel[0] - pa_sel[0]) * t_main,
        pa_sel[1] + (pb_sel[1] - pa_sel[1]) * t_main,
    )
    anchor_reflect = (2.0 * axis_x - anchor_sel[0], anchor_sel[1])

    # Spiegel-Segment geometrisch bestimmen (nicht nur per Index), damit
    # die Symmetrie auch bei geänderter Punktreihenfolge stabil bleibt.
    mirror_idx0 = None
    best_d2 = None
    for cand_idx in range(n_seg):
        if cand_idx == seg_idx_selected:
            continue
        cand_len = float(seg_lens[cand_idx]) if cand_idx < len(seg_lens) else 0.0
        if cand_len <= 1e-9:
            continue
        ca = pts[cand_idx]
        cb = pts[cand_idx + 1]
        vx = float(cb[0] - ca[0])
        vy = float(cb[1] - ca[1])
        v2 = vx * vx + vy * vy
        if v2 <= 1e-12:
            continue
        t_proj = ((anchor_reflect[0] - ca[0]) * vx + (anchor_reflect[1] - ca[1]) * vy) / v2
        t_proj = max(0.0, min(1.0, t_proj))
        qx = ca[0] + vx * t_proj
        qy = ca[1] + vy * t_proj
        d2 = (qx - anchor_reflect[0]) ** 2 + (qy - anchor_reflect[1]) ** 2
        if best_d2 is None or d2 < best_d2:
            best_d2 = d2
            mirror_idx0 = int(cand_idx)
    if mirror_idx0 is None:
        fallback_idx = n_seg - 1 - seg_idx_selected
        mirror_idx0 = int(fallback_idx) if fallback_idx != seg_idx_selected else None

    marker_indices: list[int] = [int(seg_idx_selected)]
    if ENFORCE_OPEN_SYMMETRY and mirror_idx0 is not None and mirror_idx0 != seg_idx_selected:
        marker_indices.append(int(mirror_idx0))

    markers: list[dict] = []
    for seg_idx0 in marker_indices:
        if seg_idx0 < 0 or seg_idx0 + 1 >= len(pts) or seg_idx0 >= len(seg_lens):
            continue
        pa = pts[seg_idx0]
        pb = pts[seg_idx0 + 1]
        seg_len = float(seg_lens[seg_idx0])
        if seg_len <= 1e-9:
            continue
        if seg_idx0 == seg_idx_selected:
            t = t_main
        else:
            dx = float(pb[0] - pa[0])
            dy = float(pb[1] - pa[1])
            v2 = dx * dx + dy * dy
            if v2 > 1e-12:
                t = ((anchor_reflect[0] - pa[0]) * dx + (anchor_reflect[1] - pa[1]) * dy) / v2
                t = max(0.0, min(1.0, t))
            else:
                t = 1.0 - t_main
        s_mm = float(cum[seg_idx0] + t * seg_len)
        markers.append(
            {
                "segment_index0": int(seg_idx0),
                "t_on_segment": float(t),
                "anchor": (pa[0] + (pb[0] - pa[0]) * t, pa[1] + (pb[1] - pa[1]) * t),
                "s_mm": s_mm,
                "s_rel": (s_mm / total) if total > 1e-9 else 0.0,
                "anchor_is_start": True,
                "anchor_edge": "start" if seg_idx0 == seg_idx_selected else "end",
            }
        )

    if include_extra and MOSSGUMMI_EXTRA_FIXPOINT_ENABLED and len(pts) >= 2 and len(seg_lens) >= 1:
        if not ENFORCE_OPEN_SYMMETRY:
            markers.extend(_compute_klebegummi_s_markers(pts))
            return markers
        anchor_fix = _resolve_fixpoint_anchor_on_open_polyline(pts)
        fix_s_candidates = []
        if anchor_fix is not None:
            fix_s_candidates = _middle_axis_s_candidates_on_polyline(pts, float(anchor_fix[0]))
            if not fix_s_candidates:
                fix_s_candidates = _nearest_s_candidates_on_polyline(pts, anchor_fix, close=False)
        if fix_s_candidates:
            offset_mm = float(MOSSGUMMI_EXTRA_FIXPOINT_OFFSET_MM)
            if not math.isfinite(offset_mm):
                offset_mm = 0.0
            offset_mm = max(0.0, offset_mm)
            try:
                extra_count = int(MOSSGUMMI_EXTRA_FIXPOINT_COUNT)
            except Exception:
                extra_count = 2
            if extra_count <= 1:
                extra_markers = []
                fix_s = float(fix_s_candidates[0])
                one_marker = _marker_from_s_on_polyline(
                    pts,
                    cum,
                    seg_lens,
                    total,
                    fix_s,
                    extra_fixpoint=True,
                    anchor_edge="center",
                )
                if one_marker is not None:
                    extra_markers.append(one_marker)
            else:
                extra_markers = _compute_fixpoint_side_offset_markers(
                    pts,
                    cum,
                    seg_lens,
                    total,
                    fix_s_candidates,
                    offset_mm,
                    axis_x=float(anchor_fix[0]),
                )
            for extra in extra_markers:
                seg_idx0 = int(extra.get("segment_index0", -1))
                t_fix = float(extra.get("t_on_segment", 0.0))
                duplicate = any(
                    int(m.get("segment_index0", -1)) == seg_idx0
                    and abs(float(m.get("t_on_segment", -10.0)) - t_fix) <= 1e-6
                    for m in markers
                )
                if duplicate:
                    continue
                markers.append(extra)
    return markers


def _compute_klebegummi_s_markers(
    points: list[tuple[float, float]] | np.ndarray,
) -> list[dict]:
    pts, cum, seg_lens, total = _polyline_length_profile(points, close=False)
    if len(pts) < 2 or total <= 1e-9 or not MOSSGUMMI_EXTRA_FIXPOINT_ENABLED:
        return []
    try:
        start_mm = float(
            getattr(polygonfirst_state, "klebegummi_start_mm", MOSSGUMMI_EXTRA_START_MM)
            if polygonfirst_state is not None
            else MOSSGUMMI_EXTRA_START_MM
        )
    except Exception:
        start_mm = 0.0
    max_start = max(0.0, total - float(MOSSGUMMI_EXTRA_RECT_LENGTH_MM))
    start_mm = max(0.0, min(max_start, start_mm))
    try:
        count = 1 if int(MOSSGUMMI_EXTRA_FIXPOINT_COUNT) <= 1 else 2
    except Exception:
        count = 2
    try:
        distance_mm = max(0.0, float(MOSSGUMMI_EXTRA_FIXPOINT_OFFSET_MM))
    except Exception:
        distance_mm = 0.0
    s_values = [start_mm]
    if count >= 2:
        s_values.append(min(max_start, start_mm + distance_mm))
    markers: list[dict] = []
    for s_mm in s_values:
        marker = _marker_from_s_on_polyline(
            pts,
            cum,
            seg_lens,
            total,
            s_mm,
            extra_fixpoint=True,
            anchor_edge="start",
        )
        if marker is not None:
            markers.append(marker)
    return markers


def _nearest_s_candidates_on_polyline(
    points: list[tuple[float, float]] | np.ndarray,
    target_xy: tuple[float, float],
    close: bool = False,
    tol_mm: float = 1e-4,
) -> list[float]:
    pts, cum, seg_lens, total = _polyline_length_profile(points, close=close)
    if len(pts) < 2 or total <= 1e-9:
        return []
    tx = float(target_xy[0])
    ty = float(target_xy[1])
    candidates: list[tuple[float, float]] = []
    best_d2 = None
    for i in range(len(seg_lens)):
        seg_len = float(seg_lens[i])
        if seg_len <= 1e-12:
            continue
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        vx = float(bx - ax)
        vy = float(by - ay)
        seg_len2 = vx * vx + vy * vy
        if seg_len2 <= 1e-12:
            t = 0.0
        else:
            t = max(0.0, min(1.0, ((tx - ax) * vx + (ty - ay) * vy) / seg_len2))
        qx = ax + vx * t
        qy = ay + vy * t
        d2 = (tx - qx) ** 2 + (ty - qy) ** 2
        s = float(cum[i] + t * seg_len)
        candidates.append((d2, s))
        if best_d2 is None or d2 < best_d2:
            best_d2 = d2
    if best_d2 is None:
        return []
    tol2 = max(float(tol_mm), 1e-9) ** 2
    return _sorted_unique_values([s for d2, s in candidates if d2 <= best_d2 + tol2], tol=1e-6)


def _marker_from_s_on_polyline(
    points: list[tuple[float, float]],
    cum: np.ndarray,
    seg_lens: np.ndarray,
    total: float,
    s_mm: float,
    extra_fixpoint: bool = False,
    anchor_edge: str | None = None,
) -> dict | None:
    sampled = _sample_polyline_at_s(points, s_mm, close=False)
    if sampled is None:
        return None
    seg_idx0 = int(sampled.get("segment_index0", -1))
    if seg_idx0 < 0 or seg_idx0 >= len(seg_lens):
        return None
    seg_len = float(seg_lens[seg_idx0])
    if seg_len <= 1e-9:
        return None
    s0 = float(cum[seg_idx0])
    s_clamped = max(0.0, min(float(total), float(s_mm)))
    t_fix = max(0.0, min(1.0, (s_clamped - s0) / seg_len))
    return {
        "segment_index0": int(seg_idx0),
        "t_on_segment": float(t_fix),
        "anchor": tuple(sampled["anchor"]),
        "s_mm": float(s_clamped),
        "s_rel": (float(s_clamped) / total) if total > 1e-9 else 0.0,
        "extra_fixpoint": bool(extra_fixpoint),
        "anchor_edge": str(anchor_edge) if anchor_edge else None,
    }


def _compute_fixpoint_side_offset_markers(
    points: list[tuple[float, float]],
    cum: np.ndarray,
    seg_lens: np.ndarray,
    total: float,
    fix_s_candidates: list[float],
    offset_mm: float,
    axis_x: float,
) -> list[dict]:
    if total <= 1e-9 or not fix_s_candidates:
        return []
    offset = max(0.0, float(offset_mm))
    markers: list[dict] = []

    # Fixpunkt liegt in der Abwicklung typischerweise nahe der Mitte. Die
    # Klebegummis sollen exakt offset links/rechts auf dieser Abwicklung sitzen.
    fix_s = min((float(s) for s in fix_s_candidates), key=lambda s: abs(s - 0.5 * float(total)))
    for direction, edge in [(-1.0, "end"), (1.0, "start")]:
        s = max(0.0, min(float(total), fix_s + direction * offset))
        candidate = _marker_from_s_on_polyline(
            points,
            cum,
            seg_lens,
            total,
            s,
            extra_fixpoint=True,
            anchor_edge=edge,
        )
        if candidate is None:
            continue
        duplicate = any(
            int(m.get("segment_index0", -1)) == int(candidate.get("segment_index0", -2))
            and abs(float(m.get("t_on_segment", -10.0)) - float(candidate.get("t_on_segment", 10.0))) <= 1e-6
            for m in markers
        )
        if not duplicate:
            markers.append(candidate)
    return markers


def _nearest_s_on_polyline(
    points: list[tuple[float, float]] | np.ndarray,
    target_xy: tuple[float, float],
    close: bool = False,
) -> float | None:
    pts, cum, seg_lens, total = _polyline_length_profile(points, close=close)
    if len(pts) < 2 or total <= 1e-9:
        return None
    tx = float(target_xy[0])
    ty = float(target_xy[1])
    best_s = None
    best_d2 = None
    for i in range(len(seg_lens)):
        seg_len = float(seg_lens[i])
        if seg_len <= 1e-12:
            continue
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        vx = float(bx - ax)
        vy = float(by - ay)
        seg_len2 = vx * vx + vy * vy
        if seg_len2 <= 1e-12:
            t = 0.0
        else:
            t = max(0.0, min(1.0, ((tx - ax) * vx + (ty - ay) * vy) / seg_len2))
        qx = ax + vx * t
        qy = ay + vy * t
        d2 = (tx - qx) ** 2 + (ty - qy) ** 2
        if best_d2 is None or d2 < best_d2:
            best_d2 = d2
            best_s = float(cum[i] + t * seg_len)
    return float(best_s) if best_s is not None else None


def _mossgummi_rectangles_from_markers_on_polyline(
    contour_points: list[tuple[float, float]] | np.ndarray,
    markers: list[dict],
    centroid: tuple[float, float],
    rect_width_mm: float = MOSSGUMMI_RECT_WIDTH_MM,
    rect_length_mm: float = MOSSGUMMI_RECT_LENGTH_MM,
    closed_contour: bool = False,
) -> list[list[tuple[float, float]]]:
    if not markers:
        return []
    contour_pts = _normalize_polyline_points(contour_points, close=False)
    if closed_contour and len(contour_pts) >= 2 and contour_pts[0] != contour_pts[-1]:
        contour_pts = list(contour_pts) + [contour_pts[0]]
    if len(contour_pts) < 2:
        return []
    half_len = max(0.0, float(rect_length_mm)) * 0.5
    rect_w = max(0.0, float(rect_width_mm))
    rects: list[list[tuple[float, float]]] = []
    for marker in markers:
        if closed_contour:
            sampled = _sample_polyline_at_s(
                contour_pts,
                float(marker.get("s_mm", 0.0)),
                close=True,
            )
            if sampled is None:
                continue
            anchor = tuple(sampled["anchor"])
            tx, ty = tuple(sampled["tangent"])
        else:
            seg_idx0 = int(marker.get("segment_index0", -1))
            if seg_idx0 < 0 or seg_idx0 + 1 >= len(contour_pts):
                continue
            pa = contour_pts[seg_idx0]
            pb = contour_pts[seg_idx0 + 1]
            dx = float(pb[0] - pa[0])
            dy = float(pb[1] - pa[1])
            seg_len = math.hypot(dx, dy)
            if seg_len <= 1e-9:
                continue
            tx, ty = (dx / seg_len, dy / seg_len)
            anchor = tuple(marker.get("anchor", (pa[0], pa[1])))

        n1 = (-ty, tx)
        n2 = (ty, -tx)
        to_center = (centroid[0] - anchor[0], centroid[1] - anchor[1])
        dot1 = n1[0] * to_center[0] + n1[1] * to_center[1]
        nx, ny = n1 if dot1 >= 0.0 else n2

        anchor_edge = str(marker.get("anchor_edge") or ("start" if bool(marker.get("anchor_is_start")) else "center"))
        if anchor_edge == "start":
            full_len = max(0.0, float(rect_length_mm))
            p0 = anchor
            p1 = (anchor[0] + tx * full_len, anchor[1] + ty * full_len)
        elif anchor_edge == "end":
            full_len = max(0.0, float(rect_length_mm))
            p0 = (anchor[0] - tx * full_len, anchor[1] - ty * full_len)
            p1 = anchor
        else:
            p0 = (anchor[0] - tx * half_len, anchor[1] - ty * half_len)
            p1 = (anchor[0] + tx * half_len, anchor[1] + ty * half_len)
        p2 = (p1[0] + nx * rect_w, p1[1] + ny * rect_w)
        p3 = (p0[0] + nx * rect_w, p0[1] + ny * rect_w)
        rects.append([p0, p1, p2, p3])
    return rects


def _compute_mossgummi_rectangles_on_closed_contour(
    open_points: list[tuple[float, float]] | np.ndarray,
    closed_points: list[tuple[float, float]] | np.ndarray,
    segment_index: int | None,
    position_mm: float | None = None,
    rect_width_mm: float = MOSSGUMMI_RECT_WIDTH_MM,
    rect_length_mm: float = MOSSGUMMI_RECT_LENGTH_MM,
) -> list[list[tuple[float, float]]]:
    markers = _compute_mossgummi_s_markers(open_points, segment_index, position_mm=position_mm)
    if not markers:
        return []
    open_pts, _, _, total_open = _polyline_length_profile(open_points, close=False)
    if len(open_pts) < 2 or total_open <= 1e-9:
        return []
    closed_pts, _, _, total_closed = _polyline_length_profile(closed_points, close=True)
    if len(closed_pts) < 2 or total_closed <= 1e-9:
        return []
    s_offset = _nearest_s_on_polyline(closed_pts, open_pts[0], close=True)
    if s_offset is None:
        s_offset = 0.0
    open_tangent = None
    for i in range(len(open_pts) - 1):
        dx = float(open_pts[i + 1][0] - open_pts[i][0])
        dy = float(open_pts[i + 1][1] - open_pts[i][1])
        seg_len = math.hypot(dx, dy)
        if seg_len > 1e-9:
            open_tangent = (dx / seg_len, dy / seg_len)
            break
    closed_sample = _sample_polyline_at_s(closed_pts, s_offset, close=True)
    dir_sign = 1.0
    if open_tangent is not None and closed_sample is not None:
        c_tx, c_ty = closed_sample["tangent"]
        if (open_tangent[0] * float(c_tx) + open_tangent[1] * float(c_ty)) < 0.0:
            dir_sign = -1.0
    centroid_pts = closed_pts[:-1] if len(closed_pts) >= 2 and closed_pts[0] == closed_pts[-1] else closed_pts
    cx = float(np.mean([p[0] for p in centroid_pts]))
    cy = float(np.mean([p[1] for p in centroid_pts]))
    markers_scaled = []
    for m in markers:
        ms = dict(m)
        ms["s_rel"] = float(ms.get("s_rel", 0.0))
        ms["s_mm"] = float(s_offset) + dir_sign * ms["s_rel"] * total_closed
        markers_scaled.append(ms)
    markers_base = [m for m in markers_scaled if not bool(m.get("extra_fixpoint"))]
    markers_extra = [m for m in markers_scaled if bool(m.get("extra_fixpoint"))]
    rects: list[list[tuple[float, float]]] = []
    if markers_base:
        rects.extend(
            _mossgummi_rectangles_from_markers_on_polyline(
                closed_pts,
                markers_base,
                centroid=(cx, cy),
                rect_width_mm=rect_width_mm,
                rect_length_mm=rect_length_mm,
                closed_contour=True,
            )
        )
    if markers_extra:
        rects.extend(
            _mossgummi_rectangles_from_markers_on_polyline(
                closed_pts,
                markers_extra,
                centroid=(cx, cy),
                rect_width_mm=MOSSGUMMI_EXTRA_RECT_WIDTH_MM,
                rect_length_mm=MOSSGUMMI_EXTRA_RECT_LENGTH_MM,
                closed_contour=True,
            )
        )
    return rects


def _compute_mossgummi_rectangles_on_mapped_polyline(
    source_open_points: list[tuple[float, float]] | np.ndarray,
    target_points: list[tuple[float, float]] | np.ndarray,
    segment_index: int | None,
    position_mm: float | None = None,
    rect_width_mm: float = MOSSGUMMI_RECT_WIDTH_MM,
    rect_length_mm: float = MOSSGUMMI_RECT_LENGTH_MM,
) -> list[list[tuple[float, float]]]:
    markers = _compute_mossgummi_s_markers(source_open_points, segment_index, position_mm=position_mm)
    if not markers:
        return []
    src_pts, _, _, _ = _polyline_length_profile(source_open_points, close=False)
    t_pts, _, _, total_t = _polyline_length_profile(target_points, close=False)
    if len(t_pts) < 2 or total_t <= 1e-9:
        return []
    same_topology = len(src_pts) >= 2 and (len(src_pts) == len(t_pts))
    centroid = (
        float(np.mean([p[0] for p in t_pts])),
        float(np.mean([p[1] for p in t_pts])),
    )
    rects: list[list[tuple[float, float]]] = []

    def _append_rects_for_markers(marker_list: list[dict], width_mm: float, length_mm: float) -> None:
        if not marker_list:
            return
        half_len = max(0.0, float(length_mm)) * 0.5
        rect_w = max(0.0, float(width_mm))
        for m in marker_list:
            sampled = None
            if same_topology:
                try:
                    seg_idx0 = int(m.get("segment_index0", -1))
                    t_loc = float(m.get("t_on_segment", 0.0))
                except Exception:
                    seg_idx0 = -1
                    t_loc = 0.0
                if 0 <= seg_idx0 < (len(t_pts) - 1):
                    pa = t_pts[seg_idx0]
                    pb = t_pts[seg_idx0 + 1]
                    dx = float(pb[0] - pa[0])
                    dy = float(pb[1] - pa[1])
                    seg_len = math.hypot(dx, dy)
                    if seg_len > 1e-9:
                        t_loc = max(0.0, min(1.0, t_loc))
                        sampled = {
                            "anchor": (
                                pa[0] + dx * t_loc,
                                pa[1] + dy * t_loc,
                            ),
                            "tangent": (dx / seg_len, dy / seg_len),
                        }
            if sampled is None:
                s_mm = float(m.get("s_rel", 0.0)) * total_t
                sampled = _sample_polyline_at_s(t_pts, s_mm, close=False)
                if sampled is None:
                    continue
            anchor = tuple(sampled["anchor"])
            tx, ty = tuple(sampled["tangent"])
            n1 = (-ty, tx)
            n2 = (ty, -tx)
            to_center = (centroid[0] - anchor[0], centroid[1] - anchor[1])
            dot1 = n1[0] * to_center[0] + n1[1] * to_center[1]
            nx, ny = n1 if dot1 >= 0.0 else n2
            anchor_edge = str(m.get("anchor_edge") or ("start" if bool(m.get("anchor_is_start")) else "center"))
            if anchor_edge == "start":
                full_len = max(0.0, float(length_mm))
                p0 = anchor
                p1 = (anchor[0] + tx * full_len, anchor[1] + ty * full_len)
            elif anchor_edge == "end":
                full_len = max(0.0, float(length_mm))
                p0 = (anchor[0] - tx * full_len, anchor[1] - ty * full_len)
                p1 = anchor
            else:
                p0 = (anchor[0] - tx * half_len, anchor[1] - ty * half_len)
                p1 = (anchor[0] + tx * half_len, anchor[1] + ty * half_len)
            p2 = (p1[0] + nx * rect_w, p1[1] + ny * rect_w)
            p3 = (p0[0] + nx * rect_w, p0[1] + ny * rect_w)
            rects.append([p0, p1, p2, p3])

    markers_base = [m for m in markers if not bool(m.get("extra_fixpoint"))]
    markers_extra = [m for m in markers if bool(m.get("extra_fixpoint"))]
    _append_rects_for_markers(markers_base, rect_width_mm, rect_length_mm)
    _append_rects_for_markers(markers_extra, MOSSGUMMI_EXTRA_RECT_WIDTH_MM, MOSSGUMMI_EXTRA_RECT_LENGTH_MM)
    return rects


def _deform_polyline_by_nearest_mesh_nodes(
    polyline_points: list[tuple[float, float]] | np.ndarray,
    mesh_points_xy: np.ndarray,
    disp_xy: np.ndarray,
) -> list[tuple[float, float]]:
    pts = _normalize_polyline_points(polyline_points, close=False)
    if len(pts) >= 2 and pts[0] == pts[-1]:
        pts = list(pts[:-1])
    if len(pts) < 2:
        return []
    try:
        mesh_xy = np.asarray(mesh_points_xy, dtype=float)
        disp_arr = np.asarray(disp_xy, dtype=float)
    except Exception:
        return []
    if mesh_xy.ndim != 2 or mesh_xy.shape[1] < 2:
        return []
    if disp_arr.ndim != 2 or disp_arr.shape[1] < 2:
        return []
    if mesh_xy.shape[0] != disp_arr.shape[0] or mesh_xy.shape[0] < 1:
        return []

    deformed: list[tuple[float, float]] = []
    for p in pts:
        dx = mesh_xy[:, 0] - float(p[0])
        dy = mesh_xy[:, 1] - float(p[1])
        d2 = dx * dx + dy * dy
        if d2.size == 0:
            deformed.append((float(p[0]), float(p[1])))
            continue
        idx = int(np.argmin(d2))
        deformed.append((float(p[0]) + float(disp_arr[idx, 0]), float(p[1]) + float(disp_arr[idx, 1])))
    return deformed


def _point_in_triangle_barycentric(
    qx: float,
    qy: float,
    ax: float,
    ay: float,
    bx: float,
    by: float,
    cx: float,
    cy: float,
    tol: float = 1e-8,
) -> tuple[bool, tuple[float, float, float]]:
    v0x = bx - ax
    v0y = by - ay
    v1x = cx - ax
    v1y = cy - ay
    v2x = qx - ax
    v2y = qy - ay
    den = v0x * v1y - v1x * v0y
    if abs(den) <= 1e-12:
        return False, (0.0, 0.0, 0.0)
    inv_den = 1.0 / den
    w1 = (v2x * v1y - v1x * v2y) * inv_den
    w2 = (v0x * v2y - v2x * v0y) * inv_den
    w0 = 1.0 - w1 - w2
    inside = (w0 >= -tol) and (w1 >= -tol) and (w2 >= -tol)
    return inside, (w0, w1, w2)


def _deform_polyline_by_mesh_interpolation(
    polyline_points: list[tuple[float, float]] | np.ndarray,
    mesh_points_xy: np.ndarray,
    tri_indices: np.ndarray,
    disp_xy: np.ndarray,
) -> list[tuple[float, float]]:
    pts = _normalize_polyline_points(polyline_points, close=False)
    if len(pts) >= 2 and pts[0] == pts[-1]:
        pts = list(pts[:-1])
    if len(pts) < 2:
        return []
    try:
        mesh_xy = np.asarray(mesh_points_xy, dtype=float)
        tris = np.asarray(tri_indices, dtype=int)
        disp_arr = np.asarray(disp_xy, dtype=float)
    except Exception:
        return []
    if mesh_xy.ndim != 2 or mesh_xy.shape[1] < 2:
        return []
    if disp_arr.ndim != 2 or disp_arr.shape[1] < 2:
        return []
    if mesh_xy.shape[0] != disp_arr.shape[0] or mesh_xy.shape[0] < 1:
        return []
    if tris.ndim != 2 or tris.shape[1] < 3:
        return _deform_polyline_by_nearest_mesh_nodes(pts, mesh_xy, disp_arr)

    valid_tris = []
    for tri in tris:
        i0 = int(tri[0])
        i1 = int(tri[1])
        i2 = int(tri[2])
        if (
            i0 < 0
            or i1 < 0
            or i2 < 0
            or i0 >= mesh_xy.shape[0]
            or i1 >= mesh_xy.shape[0]
            or i2 >= mesh_xy.shape[0]
        ):
            continue
        valid_tris.append((i0, i1, i2))
    if not valid_tris:
        return _deform_polyline_by_nearest_mesh_nodes(pts, mesh_xy, disp_arr)

    deformed: list[tuple[float, float]] = []
    for p in pts:
        px = float(p[0])
        py = float(p[1])
        disp_vec = None
        for i0, i1, i2 in valid_tris:
            ax, ay = mesh_xy[i0, 0], mesh_xy[i0, 1]
            bx, by = mesh_xy[i1, 0], mesh_xy[i1, 1]
            cx, cy = mesh_xy[i2, 0], mesh_xy[i2, 1]
            inside, (w0, w1, w2) = _point_in_triangle_barycentric(px, py, ax, ay, bx, by, cx, cy)
            if inside:
                disp_vec = (
                    w0 * disp_arr[i0, :2]
                    + w1 * disp_arr[i1, :2]
                    + w2 * disp_arr[i2, :2]
                )
                break
        if disp_vec is None:
            dx = mesh_xy[:, 0] - px
            dy = mesh_xy[:, 1] - py
            d2 = dx * dx + dy * dy
            idx = int(np.argmin(d2)) if d2.size else 0
            disp_vec = disp_arr[idx, :2] if d2.size else np.asarray([0.0, 0.0], dtype=float)
        deformed.append((px + float(disp_vec[0]), py + float(disp_vec[1])))
    return deformed


def _load_mesh_tri_disp_from_frd(
    frd_path: Path,
) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    if frd_path is None or not frd_path.exists():
        return None
    try:
        import meshio  # type: ignore
    except Exception:
        return None
    mesh = None
    try:
        mesh = meshio.read(str(frd_path))
    except Exception:
        try:
            mesh = meshio.read(str(frd_path), file_format="calculix")
        except Exception:
            try:
                mesh = meshio.read(str(frd_path), file_format="frd")
            except Exception:
                inp_path = frd_path.with_suffix(".inp")
                if not inp_path.exists():
                    return None
                try:
                    mesh = meshio.read(str(inp_path))
                except Exception:
                    try:
                        mesh = meshio.read(str(inp_path), file_format="abaqus")
                    except Exception:
                        return None
    if mesh is None:
        return None

    disp = None
    for key, arr in getattr(mesh, "point_data", {}).items():
        k = str(key).lower()
        if "disp" in k or k == "u" or k.startswith("u"):
            disp = arr
            break
    if disp is None:
        frd_disp = _read_frd_displacements(frd_path)
        if frd_disp:
            disp = _map_frd_disp_to_mesh(mesh, frd_disp)
    if disp is None:
        return None

    tri = _extract_surface_tris_from_mesh(mesh)
    if tri is None:
        return None

    try:
        mesh_pts_xy = np.asarray(mesh.points[:, :2], dtype=float)
        disp_xy = np.asarray(disp[:, :2] if disp.shape[1] >= 2 else disp, dtype=float)
        tri_arr = np.asarray(tri, dtype=int)
    except Exception:
        return None
    if mesh_pts_xy.ndim != 2 or mesh_pts_xy.shape[1] < 2:
        return None
    if disp_xy.ndim != 2 or disp_xy.shape[1] < 2:
        return None
    if tri_arr.ndim != 2 or tri_arr.shape[1] < 3:
        return None
    if mesh_pts_xy.shape[0] != disp_xy.shape[0]:
        return None
    return mesh_pts_xy, tri_arr, disp_xy


def _deform_open_polyline_from_frd(
    open_points: list[tuple[float, float]] | np.ndarray,
    frd_path: Path,
) -> list[tuple[float, float]] | None:
    loaded = _load_mesh_tri_disp_from_frd(frd_path)
    if loaded is None:
        return None
    mesh_pts_xy, tri_arr, disp_xy = loaded
    deformed = _deform_polyline_by_mesh_interpolation(open_points, mesh_pts_xy, tri_arr, disp_xy)
    return deformed if deformed else None


def _draw_mossgummi_rectangles_from_rects(
    ax,
    rects: list[list[tuple[float, float]]],
    color: str = "#1565c0",
) -> list[tuple[float, float]]:
    if ax is None or not rects:
        return []
    all_pts: list[tuple[float, float]] = []
    first = True
    for rect in rects:
        if not rect:
            continue
        loop = rect + [rect[0]]
        xs = [p[0] for p in loop]
        ys = [p[1] for p in loop]
        ax.plot(
            xs,
            ys,
            color=color,
            linewidth=MOSSGUMMI_OUTLINE_WIDTH_PT,
            label="Moosgummi/Klebegummi" if first else None,
            zorder=9,
        )
        try:
            ax.fill(xs, ys, color=color, alpha=0.15, zorder=8)
        except Exception:
            pass
        all_pts.extend(rect)
        first = False
    return all_pts


def _draw_mossgummi_rectangles(
    ax,
    points: list[tuple[float, float]] | np.ndarray,
    segment_index: int | None,
    position_mm: float | None = None,
    color: str = "#1565c0",
) -> list[tuple[float, float]]:
    rects = _compute_mossgummi_rectangles(points, segment_index, position_mm=position_mm)
    return _draw_mossgummi_rectangles_from_rects(ax, rects, color=color)


def _draw_mossgummi_rectangles_on_closed_contour(
    ax,
    open_points: list[tuple[float, float]] | np.ndarray,
    closed_points: list[tuple[float, float]] | np.ndarray,
    segment_index: int | None,
    position_mm: float | None = None,
    color: str = "#1565c0",
) -> list[tuple[float, float]]:
    rects = _compute_mossgummi_rectangles_on_closed_contour(
        open_points,
        closed_points,
        segment_index,
        position_mm=position_mm,
    )
    return _draw_mossgummi_rectangles_from_rects(ax, rects, color=color)


def _draw_mossgummi_rectangles_on_mapped_polyline(
    ax,
    source_open_points: list[tuple[float, float]] | np.ndarray,
    target_points: list[tuple[float, float]] | np.ndarray,
    segment_index: int | None,
    position_mm: float | None = None,
    color: str = "#1565c0",
) -> list[tuple[float, float]]:
    rects = _compute_mossgummi_rectangles_on_mapped_polyline(
        source_open_points,
        target_points,
        segment_index,
        position_mm=position_mm,
    )
    return _draw_mossgummi_rectangles_from_rects(ax, rects, color=color)


def _annotate_full_edit_model(points, show_bend_angles: bool = False, laser_segment_index: int | None = None):
    model = _build_full_segment_edit_model(points)
    if not model:
        return []

    ax = plt.gca()
    center = _polyline_centroid(points)
    xs = [float(p[0]) for p in points]
    ys = [float(p[1]) for p in points]
    span = max(max(xs) - min(xs), max(ys) - min(ys), 1.0)
    x_min = min(xs)
    x_max = max(xs)
    y_min = min(ys)
    y_max = max(ys)
    callout_margin = max(16.0, span * 0.12)
    text_inset = max(2.0, span * 0.015)
    lane_pad = max(4.0, span * 0.03)
    lane_gap = max(9.0, span * 0.07)
    label_positions: list[tuple[float, float]] = []
    callouts_by_side: dict[str, list[dict]] = {"left": [], "right": [], "top": [], "bottom": []}
    text_style = dict(
        fontsize=7,
        clip_on=False,
        zorder=6,
        bbox=dict(boxstyle="round,pad=0.22", facecolor="white", edgecolor="#d0d0d0", linewidth=0.4, alpha=0.95),
    )
    laser_seg_positions = set(_laser_segment_indices(points, laser_segment_index))

    seg_labels = model.get("kp_indices") or []
    for seg_i in range(len(seg_labels) - 1):
        a = seg_labels[seg_i]
        b = seg_labels[seg_i + 1]
        if a < 0 or b >= len(points) or a >= b:
            continue
        pa = points[a]
        pb = points[b]
        mid = ((pa[0] + pb[0]) * 0.5, (pa[1] + pb[1]) * 0.5)
        outward = _compute_outward_label_vector(mid, center, fallback=_segment_outward_normal(pa, pb, center))
        side = _callout_side_from_vector(outward)
        axis_value = mid[1] if side in ("left", "right") else mid[0]
        callouts_by_side[side].append(
            {
                "anchor": mid,
                "outward": outward,
                "axis_value": axis_value,
                "label": f"S{seg_i + 1}" + ("L" if seg_i in laser_seg_positions else ""),
                "color": "#d62728",
            }
        )

    bend_indices = model.get("bend_indices") or []
    bend_signed = model.get("bend_signed") or []
    for bend_i, bend_idx in enumerate(bend_indices):
        if bend_idx <= 0 or bend_idx >= len(points) - 1:
            continue
        p = points[bend_idx]
        ax.scatter([p[0]], [p[1]], s=14, c="#2ca02c", edgecolors="white", linewidths=0.5, zorder=7)
        label = f"B{bend_i + 1}"
        if show_bend_angles:
            ang = 0.0
            if bend_i < len(bend_signed):
                ang = _bend_deg_for_display(bend_signed[bend_i])
            label = f"{label} {ang:.1f}deg"
        prev_p = points[bend_idx - 1]
        next_p = points[bend_idx + 1]
        fallback = (
            (p[0] - prev_p[0]) + (p[0] - next_p[0]),
            (p[1] - prev_p[1]) + (p[1] - next_p[1]),
        )
        outward = _compute_outward_label_vector(p, center, fallback=fallback)
        side = _callout_side_from_vector(outward)
        axis_value = p[1] if side in ("left", "right") else p[0]
        callouts_by_side[side].append(
            {
                "anchor": p,
                "outward": outward,
                "axis_value": axis_value,
                "label": label,
                "color": "#2ca02c",
            }
        )

    side_specs = {
        "left": {
            "track": x_min - callout_margin,
            "ha": "right",
            "va": "center",
            "axis_low": y_min - lane_pad,
            "axis_high": y_max + lane_pad,
        },
        "right": {
            "track": x_max + callout_margin,
            "ha": "left",
            "va": "center",
            "axis_low": y_min - lane_pad,
            "axis_high": y_max + lane_pad,
        },
        "top": {
            "track": y_max + callout_margin,
            "ha": "center",
            "va": "bottom",
            "axis_low": x_min - lane_pad,
            "axis_high": x_max + lane_pad,
        },
        "bottom": {
            "track": y_min - callout_margin,
            "ha": "center",
            "va": "top",
            "axis_low": x_min - lane_pad,
            "axis_high": x_max + lane_pad,
        },
    }

    for side, entries in callouts_by_side.items():
        if not entries:
            continue
        entries.sort(key=lambda item: float(item["axis_value"]))
        spec = side_specs[side]
        axis_positions = _distribute_callout_axis_positions(
            [float(item["axis_value"]) for item in entries],
            float(spec["axis_low"]),
            float(spec["axis_high"]),
            lane_gap,
        )
        for item, axis_pos in zip(entries, axis_positions):
            anchor = item["anchor"]
            if side == "left":
                label_pos = (spec["track"], axis_pos)
                line_end = (label_pos[0] + text_inset, label_pos[1])
            elif side == "right":
                label_pos = (spec["track"], axis_pos)
                line_end = (label_pos[0] - text_inset, label_pos[1])
            elif side == "top":
                label_pos = (axis_pos, spec["track"])
                line_end = (label_pos[0], label_pos[1] - text_inset)
            else:
                label_pos = (axis_pos, spec["track"])
                line_end = (label_pos[0], label_pos[1] + text_inset)

            ax.plot(
                [anchor[0], line_end[0]],
                [anchor[1], line_end[1]],
                color="#808080",
                linewidth=0.45,
                alpha=0.85,
                solid_capstyle="round",
                zorder=5,
            )
            ax.text(
                label_pos[0],
                label_pos[1],
                item["label"],
                color=item["color"],
                ha=spec["ha"],
                va=spec["va"],
                **text_style,
            )
            label_positions.append(label_pos)
    return label_positions


def _parse_float_var(var, default: float = 0.0) -> float:
    try:
        return float((var.get() or "").replace(",", "."))
    except Exception:
        return float(default)


def _merge_main_bend_edits(seg_lens, delta_len, delta_ang, main_controls, shift_vars, delete_vars, locked_shift_indices=None):
    if not seg_lens:
        return list(delta_len), list(delta_ang), []

    merged_len = list(delta_len)
    merged_ang = list(delta_ang)
    target_lens = [float(seg_lens[i]) + (merged_len[i] if i < len(merged_len) else 0.0) for i in range(len(seg_lens))]
    notes = []
    locked = set(locked_shift_indices or [])

    for item, shift_var, delete_var in zip(main_controls, shift_vars, delete_vars):
        shift_mm = _parse_float_var(shift_var, 0.0)
        left_pos = item["left_seg_pos"]
        right_pos = item["right_seg_pos"]
        bend_pos = int(item.get("bend_pos", -1))
        if bend_pos in locked:
            if abs(shift_mm) > 1e-9:
                notes.append(f"ℹ️ {item['label']}: Δs gesperrt, weil das Fixpunkt-Segment betroffen ist.\n")
            continue
        if 0 <= left_pos < len(target_lens) and 0 <= right_pos < len(target_lens) and abs(shift_mm) > 1e-9:
            min_left = max(float(seg_lens[left_pos]) * 0.05, 1e-3)
            min_right = max(float(seg_lens[right_pos]) * 0.05, 1e-3)
            max_pos = target_lens[right_pos] - min_right
            max_neg = target_lens[left_pos] - min_left
            clamped = max(-max_neg, min(max_pos, shift_mm))
            if abs(clamped - shift_mm) > 1e-9:
                notes.append(
                    f"ℹ️ {item['label']}: Verschiebung {shift_mm:.3f} mm auf {clamped:.3f} mm begrenzt.\n"
                )
            merged_len[left_pos] += clamped
            merged_len[right_pos] -= clamped
            target_lens[left_pos] += clamped
            target_lens[right_pos] -= clamped

    return merged_len, merged_ang, notes


def _delete_selected_bends(points, model, delete_vars):
    if not points or model is None or not delete_vars:
        return list(points), []

    bend_indices = list(model.get("bend_indices") or [])
    delete_point_indices = []
    for i, var in enumerate(delete_vars):
        if i >= len(bend_indices):
            break
        if bool(var.get()):
            pt_idx = int(bend_indices[i])
            if 0 < pt_idx < len(points) - 1:
                delete_point_indices.append(pt_idx)

    delete_point_indices = sorted(set(delete_point_indices), reverse=True)
    if not delete_point_indices:
        return list(points), []

    new_points = list(points)
    deleted = 0
    for pt_idx in delete_point_indices:
        if len(new_points) <= 2:
            break
        if 0 < pt_idx < len(new_points) - 1:
            del new_points[pt_idx]
            deleted += 1

    notes = []
    if deleted > 0:
        notes.append(f"ℹ️ {deleted} Biegung(en) gelöscht und benachbarte Segmente gerade verbunden.\n")
    if len(new_points) < 2:
        return list(points), notes
    return new_points, notes


def _close_interactive_node_editor() -> None:
    global _interactive_node_editor
    if _interactive_node_editor is None:
        return
    try:
        _interactive_node_editor.close()
    except Exception:
        pass
    _interactive_node_editor = None


def _current_project_fem_closed_points() -> list[tuple[float, float]]:
    candidates: list[Path] = []
    if last_frd_path is not None and _path_exists(last_frd_path):
        candidates.append(Path(last_frd_path))
    if last_closed_dxf is not None and _path_exists(last_closed_dxf):
        candidates.append(Path(last_closed_dxf))

    for path in candidates:
        try:
            if not _is_path_in_current_output_root(path):
                continue
            pts = None
            if path.suffix.lower() == ".frd":
                pts = _load_deformed_boundary_from_frd(path)
            elif path.suffix.lower() == ".dxf":
                pts = _load_closed_contour_dxf(path)
            if pts and len(pts) >= 3:
                return [(float(x), float(y)) for x, y in pts]
        except Exception:
            continue
    return []


def _open_interactive_node_editor() -> None:
    global _interactive_node_editor

    if root is None:
        return
    if polygonfirst_state is None or not polygonfirst_state.open_pts:
        append_log("⚠️ Interaktiver Editor: Bitte zuerst ein offenes Schloss erzeugen.\n")
        return

    state = polygonfirst_state
    closed_ref = list(state.reference_closed_polygon_pts or state.closed_polygon_pts or [])
    fem_closed = _current_project_fem_closed_points()
    try:
        axis_x = float(roc.estimate_vertical_symmetry_axis_x(state.frame_pts))
    except Exception:
        frame_arr = _points_to_array(state.frame_pts)
        axis_x = float(np.mean(frame_arr[:, 0])) if len(frame_arr) else 0.0
    fix_segment_index = _find_fix_segment_pos(state.open_pts, state.polygon_pts, state.frame_pts)

    def _apply_from_interactive_editor(new_points: list[tuple[float, float]]):
        global _workspace_undo_stack
        if polygonfirst_state is None:
            append_log("⚠️ Interaktiver Editor: Kein aktiver Polygon-Workspace vorhanden.\n")
            return False
        if not new_points or len(new_points) < 2:
            append_log("⚠️ Interaktiver Editor: Kontur ungueltig (zu wenige Punkte).\n")
            return False

        undo_len_before = len(_workspace_undo_stack)
        pushed_undo = _push_workspace_undo_state()
        st = polygonfirst_state
        pts = [(float(x), float(y)) for (x, y) in new_points]

        try:
            try:
                axis_x_fix = float(roc.estimate_vertical_symmetry_axis_x(st.frame_pts))
            except Exception:
                frame_arr = _points_to_array(st.frame_pts)
                axis_x_fix = float(np.mean(frame_arr[:, 0])) if len(frame_arr) else 0.0

            if ENFORCE_OPEN_SYMMETRY:
                pts = _points_to_list(_enforce_open_symmetry_about_axis(pts, axis_x_fix))
            pts, fix_reanchored = _reanchor_open_contour_to_fixpoint(
                pts,
                st.polygon_pts,
                st.frame_pts,
            )

            st.open_pts = list(pts)
            _sync_edit_model_from_workspace()
            _refresh_polygonfirst_workspace_outputs(show_preview=True)
            _open_polygon_edit_panel(st.open_dxf, st.frame_aligned, st.open_overlay_png)
            append_log("✅ Schloss aktualisiert (interaktiver Knoten-Editor).\n")
            if fix_reanchored:
                append_log("ℹ️ Offene Kontur nach Edit wieder auf den Fixpunkt gelegt.\n")
            return list(st.open_pts)
        except Exception as e:
            if pushed_undo and len(_workspace_undo_stack) > undo_len_before:
                _workspace_undo_stack.pop()
            append_log(f"❌ Interaktiver Editor: Übernehmen fehlgeschlagen: {e}\n")
            return False

    def _on_editor_close():
        global _interactive_node_editor
        _interactive_node_editor = None

    if _interactive_node_editor is not None and _interactive_node_editor.is_alive():
        _interactive_node_editor.set_callbacks(
            apply_callback=_apply_from_interactive_editor,
            log_fn=append_log,
            close_callback=_on_editor_close,
        )
        _interactive_node_editor.set_data(
            state.frame_pts,
            state.open_pts,
            closed_ref,
            fem_closed,
            axis_x,
            fix_segment_index,
            mossgummi_segment_index=getattr(state, "mossgummi_segment_index", None),
            mossgummi_position_mm=getattr(state, "mossgummi_position_mm", None),
            scan_mossgummi_points=getattr(state, "scan_mossgummi_points", None),
            scan_kante_points=getattr(state, "scan_kante_points", None),
        )
        _interactive_node_editor.focus()
        return

    _interactive_node_editor = PolygonNodeEditor(
        parent=root,
        frame_points=state.frame_pts,
        open_points=state.open_pts,
        closed_polygon_points=closed_ref,
        fem_closed_points=fem_closed,
        axis_x=axis_x,
        apply_callback=_apply_from_interactive_editor,
        log_fn=append_log,
        close_callback=_on_editor_close,
        fix_segment_index=fix_segment_index,
        mossgummi_segment_index=getattr(state, "mossgummi_segment_index", None),
        mossgummi_position_mm=getattr(state, "mossgummi_position_mm", None),
        scan_mossgummi_points=getattr(state, "scan_mossgummi_points", None),
        scan_kante_points=getattr(state, "scan_kante_points", None),
    )


def _open_polygon_edit_panel(open_dxf: Path, frame_aligned: Path, overlay_png: Path) -> None:
    """
    Build a dedicated editor for polygon-first open lock:
    segment lengths + bend angles are detected from current open contour
    and can be changed via deltas.
    """
    global _poly_edit_model, _poly_edit_base_points
    global last_open_dxf, last_frame_dxf, last_open_overlay_png, last_preview_png

    if edit_panel_frame is None:
        return
    for child in edit_panel_frame.winfo_children():
        child.destroy()

    if not hasattr(roc, "_apply_main_edits"):
        tk.Label(
            edit_panel_frame,
            text="Edit-Logik nicht verfügbar (roc._apply_main_edits fehlt).",
            justify="left",
        ).pack(anchor="w", padx=6, pady=6)
        return

    pts = roc.load_open_polyline_points(open_dxf)
    if not pts or len(pts) < 3:
        tk.Label(edit_panel_frame, text="Offene Kontur konnte nicht geladen werden.", justify="left").pack(
            anchor="w", padx=6, pady=6
        )
        return

    if polygonfirst_state is not None and polygonfirst_state.open_pts:
        pts = list(polygonfirst_state.open_pts)

    if _poly_edit_base_points is None:
        _poly_edit_base_points = list(pts)
    if _poly_edit_model is None:
        _poly_edit_model = _build_full_segment_edit_model(_poly_edit_base_points)
    if _poly_edit_model is None:
        # Fallback: attempt directly from current points
        _poly_edit_base_points = list(pts)
        _poly_edit_model = _build_full_segment_edit_model(_poly_edit_base_points)
    if _poly_edit_model is None:
        tk.Label(edit_panel_frame, text="Keine Segment-/Biegungsstruktur erkannt.", justify="left").pack(
            anchor="w", padx=6, pady=6
        )
        return

    # Keep stable KP-indexing for subsequent updates.
    if hasattr(roc, "_build_main_edit_model_from_kp") and _poly_edit_model.get("kp_indices"):
        m2 = roc._build_main_edit_model_from_kp(
            _poly_edit_base_points,
            _poly_edit_model["kp_indices"],
            _poly_edit_model.get("mid_bend_idx"),
        )
        if m2 is not None:
            _poly_edit_model = m2

    model = _poly_edit_model
    seg_lens = [float(v) for v in (model.get("seg_lens") or [])]
    bend_signed = [float(v) for v in (model.get("bend_signed") or [])]
    main_bend_controls = _build_main_bend_controls(_poly_edit_base_points, model)
    fix_segment_pos = None
    if polygonfirst_state is not None:
        fix_segment_pos = _find_fix_segment_pos(
            _poly_edit_base_points,
            polygonfirst_state.polygon_pts,
            polygonfirst_state.frame_pts,
        )
    locked_shift_bend_positions: set[int] = set()
    if fix_segment_pos is not None:
        for item in main_bend_controls:
            left_pos = int(item.get("left_seg_pos", -1))
            right_pos = int(item.get("right_seg_pos", -1))
            if left_pos == fix_segment_pos or right_pos == fix_segment_pos:
                locked_shift_bend_positions.add(int(item.get("bend_pos", -1)))
    if not seg_lens:
        tk.Label(edit_panel_frame, text="Keine Hauptsegmente erkannt.", justify="left").pack(
            anchor="w", padx=6, pady=6
        )
        return

    max_item_count = max(len(seg_lens), len(bend_signed), 1)
    small_font = ("Helvetica", 7) if max_item_count >= 18 else ("Helvetica", 8)
    scale_bar = tk.Frame(edit_panel_frame)
    scale_bar.grid(row=0, column=0, columnspan=2, sticky="w", padx=4, pady=(0, 4))
    tk.Button(scale_bar, text="Interaktive Knoten...", command=_open_interactive_node_editor).pack(
        side="left", padx=(0, 10)
    )
    tk.Label(scale_bar, text="Schloss-Skalierung über Rahmenmaß:", font=small_font).pack(side="left", padx=(0, 8))
    tk.Label(scale_bar, text="Breite +mm", font=small_font).pack(side="left")
    if open_scale_x_var is None:
        # should not happen after GUI init
        pass
    else:
        tk.Entry(scale_bar, textvariable=open_scale_x_var, width=6, font=small_font).pack(side="left", padx=(3, 8))
    tk.Label(scale_bar, text="Höhe +mm", font=small_font).pack(side="left")
    if open_scale_y_var is None:
        pass
    else:
        tk.Entry(scale_bar, textvariable=open_scale_y_var, width=6, font=small_font).pack(side="left", padx=(3, 8))
    tk.Button(scale_bar, text="Skalierung anwenden", command=on_open_update).pack(side="left", padx=(2, 0))

    seg_frame = tk.LabelFrame(edit_panel_frame, text="Segmente", font=small_font)
    seg_frame.grid(row=1, column=0, padx=4, pady=4, sticky="nsew")
    bend_frame = tk.LabelFrame(edit_panel_frame, text="Biegungen", font=small_font)
    bend_frame.grid(row=1, column=1, padx=4, pady=4, sticky="nsew")
    edit_panel_frame.grid_columnconfigure(0, weight=1)
    edit_panel_frame.grid_columnconfigure(1, weight=1)
    edit_panel_frame.grid_rowconfigure(1, weight=1)

    max_visible_rows = 15
    row_px = 18 if max_item_count >= 18 else 20
    list_height_px = (max_visible_rows + 1) * row_px + 8

    def _make_scrollable_body(parent: tk.Misc, height_px: int):
        canvas = tk.Canvas(parent, highlightthickness=0, borderwidth=0, height=height_px)
        scrollbar = tk.Scrollbar(parent, orient="vertical", command=canvas.yview)
        body = tk.Frame(canvas)
        body_window = canvas.create_window((0, 0), window=body, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)

        def _on_body_config(_event):
            canvas.configure(scrollregion=canvas.bbox("all"))

        def _on_canvas_config(event):
            canvas.itemconfigure(body_window, width=event.width)

        body.bind("<Configure>", _on_body_config)
        canvas.bind("<Configure>", _on_canvas_config)
        canvas.pack(side="left", fill="both", expand=True, padx=(2, 0), pady=2)
        scrollbar.pack(side="right", fill="y", padx=(0, 2), pady=2)
        return body

    seg_body = _make_scrollable_body(seg_frame, list_height_px)
    bend_body = _make_scrollable_body(bend_frame, list_height_px)

    tk.Label(seg_body, text="Segment", font=small_font).grid(row=0, column=0, sticky="w", padx=2)
    tk.Label(seg_body, text="Länge (mm)", font=small_font).grid(row=0, column=1, sticky="w", padx=2)
    tk.Label(seg_body, text="ΔL (mm)", font=small_font).grid(row=0, column=2, sticky="w", padx=2)
    tk.Label(seg_body, text="Laser", font=small_font).grid(row=0, column=3, sticky="w", padx=2)
    tk.Label(seg_body, text="Laser-Pos [mm]", font=small_font).grid(row=0, column=4, sticky="w", padx=2)
    tk.Label(seg_body, text="Montage", font=small_font).grid(row=0, column=5, sticky="w", padx=2)

    seg_vars = []
    laser_vars = []
    saved_laser_entries = _state_laser_entries() if polygonfirst_state is not None else []
    current_laser_info = polygonfirst_state.laser_segment_info if polygonfirst_state is not None else None
    if current_laser_info is None:
        current_laser_info = _compute_laser_segment_info(_poly_edit_base_points)
    laser_selected_index = (
        int(current_laser_info["segment_index"])
        if current_laser_info is not None and current_laser_info.get("segment_index") is not None
        else None
    )
    laser_position_current_mm = (
        float(
            getattr(
                polygonfirst_state,
                "laser_position_mm",
                _default_laser_position_mm(current_laser_info),
            )
        )
        if polygonfirst_state is not None
        else float(_default_laser_position_mm(current_laser_info))
    )
    laser_position_current_mm = _clamp_laser_position_mm(laser_position_current_mm, current_laser_info)
    laser_position_var = tk.StringVar(value=f"{laser_position_current_mm:.1f}")
    laser_second_entry = saved_laser_entries[1] if len(saved_laser_entries) > 1 else None
    laser_second_segment_var = tk.StringVar(
        value=(f"S{int(laser_second_entry['segment_index'])}" if laser_second_entry else "-")
    )
    laser_second_position_var = tk.StringVar(
        value=(f"{float(laser_second_entry['position_mm']):.1f}" if laser_second_entry else "0.0")
    )
    mossgummi_default_index = _default_mossgummi_segment_index(_poly_edit_base_points or [])
    mossgummi_selected_index = (
        int(getattr(polygonfirst_state, "mossgummi_segment_index"))
        if polygonfirst_state is not None and getattr(polygonfirst_state, "mossgummi_segment_index", None) is not None
        else mossgummi_default_index
    )
    montageart_var = tk.StringVar(
        value=(
            _normalize_montageart(getattr(polygonfirst_state, "montageart", MONTAGEART_DEFAULT))
            if polygonfirst_state is not None
            else _normalize_montageart(preselected_montageart)
        )
    )
    laser_excluded = set(current_laser_info.get("excluded_indices") or []) if current_laser_info else set()
    laser_allowed = set(current_laser_info.get("allowed_indices") or []) if current_laser_info else set()
    all_segment_indices = {
        idx + 1 for idx, seg_len in enumerate(seg_lens) if float(seg_len) > 1e-9
    }
    if not ENFORCE_OPEN_SYMMETRY:
        laser_allowed = set(all_segment_indices)
        laser_excluded = set()
        if laser_second_segment_var.get() == "-" and laser_allowed:
            laser_second_segment_var.set(f"S{max(laser_allowed)}")
    first_half_limit = max(1, int(math.ceil(len(seg_lens) / 2.0))) if seg_lens else 0
    mossgummi_allowed_segments = [
        idx + 1
        for idx, seg_len in enumerate(
            seg_lens[:first_half_limit] if ENFORCE_OPEN_SYMMETRY else seg_lens
        )
        if float(seg_len) > 1e-9
    ]
    if mossgummi_selected_index not in mossgummi_allowed_segments:
        mossgummi_selected_index = (
            mossgummi_default_index
            if mossgummi_default_index in mossgummi_allowed_segments
            else (mossgummi_allowed_segments[0] if mossgummi_allowed_segments else None)
        )
    mossgummi_info_initial = _compute_segment_position_info(
        _poly_edit_base_points or [],
        mossgummi_selected_index,
    )
    mossgummi_position_current_mm = (
        float(
            getattr(
                polygonfirst_state,
                "mossgummi_position_mm",
                _default_mossgummi_position_mm(mossgummi_info_initial),
            )
        )
        if polygonfirst_state is not None
        else float(_default_mossgummi_position_mm(mossgummi_info_initial))
    )
    mossgummi_position_current_mm = _clamp_mossgummi_position_mm(mossgummi_position_current_mm, mossgummi_info_initial)
    mossgummi_position_var = tk.StringVar(value=f"{mossgummi_position_current_mm:.1f}")
    mossgummi_segment_var = tk.StringVar(
        value=(f"S{int(mossgummi_selected_index)}" if mossgummi_selected_index is not None else "-")
    )
    saved_moss_entries = _state_mossgummi_entries() if polygonfirst_state is not None else []
    moss_second_entry = saved_moss_entries[1] if len(saved_moss_entries) > 1 else None
    mossgummi_second_segment_var = tk.StringVar(
        value=(f"S{int(moss_second_entry['segment_index'])}" if moss_second_entry else "-")
    )
    mossgummi_second_position_var = tk.StringVar(
        value=(f"{float(moss_second_entry['position_mm']):.1f}" if moss_second_entry else "0.0")
    )
    if not ENFORCE_OPEN_SYMMETRY and not moss_second_entry and mossgummi_allowed_segments:
        mossgummi_second_segment_var.set(f"S{mossgummi_allowed_segments[-1]}")
    klebegummi_count_var = tk.StringVar(
        value=("1" if int(MOSSGUMMI_EXTRA_FIXPOINT_COUNT) <= 1 else "2")
    )
    klebegummi_fix_offset_var = tk.StringVar(value=f"{float(MOSSGUMMI_EXTRA_FIXPOINT_OFFSET_MM):.1f}")
    klebegummi_start_var = tk.StringVar(
        value=f"{float(getattr(polygonfirst_state, 'klebegummi_start_mm', MOSSGUMMI_EXTRA_START_MM)):.1f}"
    )
    selected_laser_segment_state = {"index": laser_selected_index}

    def _select_laser_segment(seg_idx: int, reset_position_on_change: bool = True):
        previous_seg_idx = selected_laser_segment_state.get("index")
        for j, var in enumerate(laser_vars, start=1):
            var.set(j == seg_idx)
        seg_info = _compute_laser_segment_info(_poly_edit_base_points or [], preferred_segment_index=seg_idx)
        selected_laser_segment_state["index"] = seg_idx
        if reset_position_on_change and previous_seg_idx != seg_idx:
            laser_position_var.set(f"{_default_laser_position_mm(seg_info):.1f}")
        else:
            laser_position_var.set(f"{_clamp_laser_position_mm(laser_position_var.get(), seg_info):.1f}")
        _place_laser_controls(seg_idx)

    def _place_laser_controls(seg_idx: int | None):
        if seg_idx is None:
            laser_pos_entry.grid_remove()
            montage_menu.grid_remove()
            return
        if seg_idx not in laser_allowed or seg_idx in laser_excluded:
            laser_pos_entry.grid_remove()
            montage_menu.grid_remove()
            return
        laser_pos_entry.grid(row=seg_idx, column=4, sticky="w", padx=2)
        montage_menu.grid(row=seg_idx, column=5, sticky="w", padx=2)

    def _selected_mossgummi_segment() -> int | None:
        raw = (mossgummi_segment_var.get() or "").strip()
        if not raw:
            return None
        if raw.upper().startswith("S"):
            raw = raw[1:]
        try:
            seg_idx = int(raw)
        except Exception:
            return None
        if seg_idx not in mossgummi_allowed_segments:
            return None
        return seg_idx

    def _segment_from_var(var, allowed_segments) -> int | None:
        raw = (var.get() or "").strip()
        if raw.upper().startswith("S"):
            raw = raw[1:]
        try:
            segment_index = int(raw)
        except Exception:
            return None
        return segment_index if segment_index in set(allowed_segments) else None

    def _on_mossgummi_segment_changed(*_args):
        seg_idx = _selected_mossgummi_segment()
        seg_info = _compute_segment_position_info(_poly_edit_base_points or [], seg_idx)
        mossgummi_position_var.set(f"{_clamp_mossgummi_position_mm(mossgummi_position_var.get(), seg_info):.1f}")

    for i, base in enumerate(seg_lens):
        tk.Label(seg_body, text=f"S{i + 1}", font=small_font).grid(row=i + 1, column=0, sticky="w", padx=2)
        tk.Label(seg_body, text=f"{base:.3f}", font=small_font).grid(row=i + 1, column=1, sticky="w", padx=2)
        v = tk.StringVar(value="0.0")
        tk.Entry(seg_body, textvariable=v, width=7, font=small_font).grid(row=i + 1, column=2, sticky="w", padx=2)
        seg_vars.append(v)
        laser_var = tk.BooleanVar(value=(laser_selected_index == (i + 1)))
        laser_vars.append(laser_var)
        if (i + 1) in laser_allowed and (i + 1) not in laser_excluded:
            tk.Checkbutton(
                seg_body,
                variable=laser_var,
                command=lambda seg_idx=i + 1: _select_laser_segment(seg_idx),
            ).grid(row=i + 1, column=3, sticky="w", padx=2)
            tk.Label(seg_body, text="-", font=small_font, fg="#888888").grid(row=i + 1, column=4, sticky="w", padx=2)
            tk.Label(seg_body, text="-", font=small_font, fg="#888888").grid(row=i + 1, column=5, sticky="w", padx=2)
        else:
            tk.Label(seg_body, text="x", font=small_font, fg="#888888").grid(row=i + 1, column=3, sticky="w", padx=6)
            tk.Label(seg_body, text="-", font=small_font, fg="#888888").grid(row=i + 1, column=4, sticky="w", padx=2)
            tk.Label(seg_body, text="-", font=small_font, fg="#888888").grid(row=i + 1, column=5, sticky="w", padx=2)

    laser_pos_entry = tk.Entry(seg_body, textvariable=laser_position_var, width=7, font=small_font)
    montage_menu = tk.OptionMenu(seg_body, montageart_var, "1", "2")
    montage_menu.configure(width=2, font=small_font)
    try:
        montage_menu["menu"].configure(font=small_font)
    except Exception:
        pass
    initial_laser_segment = laser_selected_index
    if initial_laser_segment is None or initial_laser_segment not in laser_allowed or initial_laser_segment in laser_excluded:
        initial_laser_segment = next((idx for idx in sorted(laser_allowed) if idx not in laser_excluded), None)
    if initial_laser_segment is not None:
        _select_laser_segment(int(initial_laser_segment), reset_position_on_change=False)
    else:
        _place_laser_controls(None)
    mossgummi_segment_var.trace_add("write", _on_mossgummi_segment_changed)
    _on_mossgummi_segment_changed()

    if current_laser_info is not None:
        excl_txt = ", ".join(f"S{int(v)}" for v in (current_laser_info.get("excluded_indices") or [])) or "-"
        active_txt = f"S{laser_selected_index}" if laser_selected_index is not None else "-"
        tk.Label(
            seg_body,
            text=f"Aktiv: {active_txt} | ausgeschlossen: {excl_txt}",
            justify="left",
            font=small_font,
            fg="#8a5a00",
        ).grid(row=len(seg_lens) + 1, column=0, columnspan=6, sticky="w", padx=2, pady=(4, 0))

    gummi_frame = tk.LabelFrame(edit_panel_frame, text="Moosgummi / Klebegummi", font=small_font)
    gummi_frame.grid(row=2, column=0, columnspan=2, padx=4, pady=(0, 4), sticky="ew")
    gummi_frame.grid_columnconfigure(7, weight=1)
    tk.Label(gummi_frame, text="Moosgummi-Segment", font=small_font).grid(row=0, column=0, sticky="w", padx=(4, 2), pady=2)
    segment_choices = [f"S{idx}" for idx in mossgummi_allowed_segments] or ["-"]
    if mossgummi_segment_var.get() not in segment_choices:
        mossgummi_segment_var.set(segment_choices[0])
    mossgummi_segment_menu = tk.OptionMenu(gummi_frame, mossgummi_segment_var, *segment_choices)
    mossgummi_segment_menu.configure(width=5, font=small_font)
    try:
        mossgummi_segment_menu["menu"].configure(font=small_font)
    except Exception:
        pass
    mossgummi_segment_menu.grid(row=0, column=1, sticky="w", padx=(0, 8), pady=2)
    tk.Label(gummi_frame, text="Moosgummi-Start [mm]", font=small_font).grid(row=0, column=2, sticky="w", padx=(0, 2), pady=2)
    mossgummi_pos_entry = tk.Entry(gummi_frame, textvariable=mossgummi_position_var, width=7, font=small_font)
    mossgummi_pos_entry.grid(row=0, column=3, sticky="w", padx=(0, 8), pady=2)

    feature_segment_choices = [f"S{idx}" for idx in sorted(all_segment_indices)] or ["-"]
    if not ENFORCE_OPEN_SYMMETRY:
        tk.Label(gummi_frame, text="Laser 2 Segment", font=small_font).grid(
            row=1, column=0, sticky="w", padx=(4, 2), pady=2
        )
        laser_second_segment_menu = tk.OptionMenu(
            gummi_frame,
            laser_second_segment_var,
            *feature_segment_choices,
        )
        laser_second_segment_menu.configure(width=5, font=small_font)
        laser_second_segment_menu.grid(row=1, column=1, sticky="w", padx=(0, 8), pady=2)
        tk.Label(gummi_frame, text="Laser 2 Pos [mm]", font=small_font).grid(
            row=1, column=2, sticky="w", padx=(0, 2), pady=2
        )
        tk.Entry(
            gummi_frame,
            textvariable=laser_second_position_var,
            width=7,
            font=small_font,
        ).grid(row=1, column=3, sticky="w", padx=(0, 8), pady=2)

        tk.Label(gummi_frame, text="Moosgummi 2 Segment", font=small_font).grid(
            row=2, column=0, sticky="w", padx=(4, 2), pady=2
        )
        mossgummi_second_segment_menu = tk.OptionMenu(
            gummi_frame,
            mossgummi_second_segment_var,
            *segment_choices,
        )
        mossgummi_second_segment_menu.configure(width=5, font=small_font)
        mossgummi_second_segment_menu.grid(row=2, column=1, sticky="w", padx=(0, 8), pady=2)
        tk.Label(gummi_frame, text="Moosgummi 2 Start [mm]", font=small_font).grid(
            row=2, column=2, sticky="w", padx=(0, 2), pady=2
        )
        tk.Entry(
            gummi_frame,
            textvariable=mossgummi_second_position_var,
            width=7,
            font=small_font,
        ).grid(row=2, column=3, sticky="w", padx=(0, 8), pady=2)

    klebe_row = 3 if not ENFORCE_OPEN_SYMMETRY else 1
    tk.Label(gummi_frame, text="Klebegummi", font=small_font).grid(row=klebe_row, column=0, sticky="w", padx=(4, 2), pady=2)
    klebegummi_count_menu = tk.OptionMenu(gummi_frame, klebegummi_count_var, "1", "2")
    klebegummi_count_menu.configure(width=3, font=small_font)
    try:
        klebegummi_count_menu["menu"].configure(font=small_font)
    except Exception:
        pass
    klebegummi_count_menu.grid(row=klebe_row, column=1, sticky="w", padx=(0, 8), pady=2)
    tk.Label(
        gummi_frame,
        text=("Abstand [mm]" if not ENFORCE_OPEN_SYMMETRY else "± [mm]"),
        font=small_font,
    ).grid(row=klebe_row, column=2, sticky="w", padx=(0, 2), pady=2)
    klebegummi_fix_offset_entry = tk.Entry(gummi_frame, textvariable=klebegummi_fix_offset_var, width=7, font=small_font)
    klebegummi_fix_offset_entry.grid(row=klebe_row, column=3, sticky="w", padx=(0, 8), pady=2)
    if not ENFORCE_OPEN_SYMMETRY:
        tk.Label(gummi_frame, text="Start s [mm]", font=small_font).grid(
            row=klebe_row, column=4, sticky="w", padx=(0, 2), pady=2
        )
        tk.Entry(
            gummi_frame,
            textvariable=klebegummi_start_var,
            width=7,
            font=small_font,
        ).grid(row=klebe_row, column=5, sticky="w", padx=(0, 8), pady=2)
    tk.Label(
        gummi_frame,
        text=(
            "1/2 ab freier Startposition auf der Abwicklung"
            if not ENFORCE_OPEN_SYMMETRY
            else "1 = mittig auf Symmetrieachse, 2 = links/rechts ab Fixpunkt"
        ),
        font=small_font,
        fg="#555555",
    ).grid(row=klebe_row, column=(6 if not ENFORCE_OPEN_SYMMETRY else 4), columnspan=3, sticky="w", padx=(0, 2), pady=2)

    tk.Label(
        gummi_frame,
        text=(
            f"Moosgummi: {MOSSGUMMI_RECT_WIDTH_MM:.1f} x {MOSSGUMMI_RECT_LENGTH_MM:.1f} mm "
            f"({'symmetrisch' if ENFORCE_OPEN_SYMMETRY else '2x frei'}) | "
            f"Klebegummi: {MOSSGUMMI_EXTRA_RECT_WIDTH_MM:.1f} x {MOSSGUMMI_EXTRA_RECT_LENGTH_MM:.1f} mm "
            + (
                f"1x mittig oder 2x mit ± Abstand | Segmentwahl S1-S{first_half_limit}"
                if ENFORCE_OPEN_SYMMETRY
                else "1x/2x ab freier Abwicklungsposition | alle Segmente"
            )
        ),
        font=small_font,
        fg="#1565c0",
    ).grid(row=0, column=6, rowspan=(4 if not ENFORCE_OPEN_SYMMETRY else 2), sticky="w", padx=(4, 4), pady=2)
    if not mossgummi_allowed_segments:
        mossgummi_segment_menu.configure(state="disabled")
        mossgummi_pos_entry.configure(state="disabled")
        klebegummi_count_menu.configure(state="disabled")
        klebegummi_fix_offset_entry.configure(state="disabled")

    def _sync_klebegummi_count_controls(*_args):
        try:
            count = int(klebegummi_count_var.get())
        except Exception:
            count = 2
        try:
            state = "normal" if count >= 2 and mossgummi_allowed_segments else "disabled"
            klebegummi_fix_offset_entry.configure(state=state)
        except Exception:
            pass

    klebegummi_count_var.trace_add("write", _sync_klebegummi_count_controls)
    _sync_klebegummi_count_controls()

    tk.Label(bend_body, text="Biegung", font=small_font).grid(row=0, column=0, sticky="w", padx=2)
    tk.Label(bend_body, text="Winkel (deg)", font=small_font).grid(row=0, column=1, sticky="w", padx=2)
    tk.Label(bend_body, text="ΔW (deg)", font=small_font).grid(row=0, column=2, sticky="w", padx=2)
    tk.Label(bend_body, text="s (mm)", font=small_font).grid(row=0, column=3, sticky="w", padx=2)
    tk.Label(bend_body, text="Δs (mm)", font=small_font).grid(row=0, column=4, sticky="w", padx=2)
    tk.Label(bend_body, text="Aktion", font=small_font).grid(row=0, column=5, sticky="w", padx=2)

    bend_vars = []
    shift_vars = []
    delete_vars = []
    delete_buttons = []

    def _set_delete_state(idx: int, value: bool):
        if idx < 0 or idx >= len(delete_vars):
            return
        delete_vars[idx].set(bool(value))
        if idx < len(delete_buttons):
            delete_buttons[idx].configure(text="Wiederherstellen" if value else "Löschen")

    def _toggle_delete(idx: int):
        pair_idx = len(delete_vars) - 1 - idx
        new_value = not bool(delete_vars[idx].get())
        _set_delete_state(idx, new_value)
        if ENFORCE_OPEN_SYMMETRY and pair_idx != idx:
            _set_delete_state(pair_idx, new_value)

    for i, ang in enumerate(bend_signed):
        tk.Label(bend_body, text=f"B{i + 1}", font=small_font).grid(row=i + 1, column=0, sticky="w", padx=2)
        tk.Label(bend_body, text=f"{_bend_deg_for_display(ang):.3f}", font=small_font).grid(
            row=i + 1, column=1, sticky="w", padx=2
        )
        v = tk.StringVar(value="0.0")
        tk.Entry(bend_body, textvariable=v, width=7, font=small_font).grid(row=i + 1, column=2, sticky="w", padx=2)
        bend_vars.append(v)
        item = main_bend_controls[i] if i < len(main_bend_controls) else None
        if item is None:
            tk.Label(bend_body, text="-", font=small_font).grid(row=i + 1, column=3, sticky="w", padx=2)
            tk.Label(bend_body, text="-", font=small_font).grid(row=i + 1, column=4, sticky="w", padx=2)
            tk.Label(bend_body, text="-", font=small_font).grid(row=i + 1, column=5, sticky="w", padx=2)
            continue
        s_label = "-" if item["s_mm"] is None else f"{item['s_mm']:.3f}"
        tk.Label(bend_body, text=s_label, font=small_font).grid(row=i + 1, column=3, sticky="w", padx=2)
        shift_var = tk.StringVar(value="0.0")
        shift_entry = tk.Entry(bend_body, textvariable=shift_var, width=7, font=small_font)
        shift_entry.grid(row=i + 1, column=4, sticky="w", padx=2)
        if int(item.get("bend_pos", -1)) in locked_shift_bend_positions:
            shift_var.set("0.0")
            try:
                shift_entry.configure(state="disabled", disabledbackground="#f0f0f0", disabledforeground="#666666")
            except Exception:
                pass
        delete_var = tk.BooleanVar(value=False)
        shift_vars.append(shift_var)
        delete_vars.append(delete_var)
        btn = tk.Button(
            bend_body,
            text="Löschen",
            font=small_font,
            command=lambda idx=len(delete_vars) - 1: _toggle_delete(idx),
        )
        btn.grid(row=i + 1, column=5, sticky="w", padx=2)
        delete_buttons.append(btn)

    if fix_segment_pos is not None:
        tk.Label(
            bend_body,
            text=f"Δs gesperrt für Fixpunkt-Segment S{fix_segment_pos + 1}.",
            justify="left",
            font=small_font,
            fg="#666666",
        ).grid(row=len(bend_signed) + 1, column=0, columnspan=6, sticky="w", padx=2, pady=(4, 0))

    # Symmetry-coupled editing (same as old behavior).
    updating = {"flag": False}

    def _mirror_trace(var_list, idx, pair_idx, transform=None):
        if pair_idx == idx:
            return

        def _sync(*_):
            if updating["flag"]:
                return
            updating["flag"] = True
            try:
                value = var_list[idx].get()
                if transform is not None:
                    value = transform(value)
                var_list[pair_idx].set(value)
            finally:
                updating["flag"] = False

        var_list[idx].trace_add("write", _sync)

    def _inverse_numeric_text(value: str) -> str:
        raw = (value or "").strip()
        if not raw:
            return raw
        normalized = raw.replace(",", ".")
        try:
            return str(-float(normalized))
        except Exception:
            if normalized.startswith("-"):
                return normalized[1:]
            return f"-{normalized}"

    if ENFORCE_OPEN_SYMMETRY:
        for i in range(len(seg_vars)):
            _mirror_trace(seg_vars, i, len(seg_vars) - 1 - i)
        for i in range(len(bend_vars)):
            _mirror_trace(bend_vars, i, len(bend_vars) - 1 - i)
        for i in range(len(shift_vars)):
            _mirror_trace(shift_vars, i, len(shift_vars) - 1 - i, transform=_inverse_numeric_text)

    def _parse_vars(vars_list):
        out = []
        for v in vars_list:
            try:
                out.append(float(v.get().replace(",", ".")))
            except Exception:
                out.append(0.0)
        return out

    def _parse_laser_position_mm() -> float:
        selected_laser_segment = next((i + 1 for i, var in enumerate(laser_vars) if bool(var.get())), None)
        seg_info = _compute_laser_segment_info(_poly_edit_base_points or [], preferred_segment_index=selected_laser_segment)
        default_mm = _default_laser_position_mm(seg_info)
        raw = (laser_position_var.get() or "").strip().replace(",", ".")
        if not raw:
            value = float(default_mm)
        else:
            try:
                value = float(raw)
            except Exception:
                append_log(f"⚠️ Laser-Position ungültig ('{raw}'), verwende {default_mm:.1f} mm.\n")
                value = float(default_mm)
        clamped = _clamp_laser_position_mm(value, seg_info)
        if abs(clamped - value) > 1e-12:
            seg_len = float((seg_info or {}).get("segment_length_mm", 0.0))
            if seg_len > 1e-9:
                append_log(f"ℹ️ Laser-Position auf Bereich [0..{seg_len:.1f}] mm begrenzt: {clamped:.1f} mm\n")
            else:
                append_log(f"ℹ️ Laser-Position auf >=0 mm begrenzt: {clamped:.1f} mm\n")
        laser_position_var.set(f"{clamped:.1f}")
        return float(clamped)

    def _parse_mossgummi_position_mm() -> float:
        selected_moss_segment = _selected_mossgummi_segment()
        seg_info = _compute_segment_position_info(_poly_edit_base_points or [], selected_moss_segment)
        default_mm = _default_mossgummi_position_mm(seg_info)
        raw = (mossgummi_position_var.get() or "").strip().replace(",", ".")
        if not raw:
            value = float(default_mm)
        else:
            try:
                value = float(raw)
            except Exception:
                append_log(f"⚠️ Moosgummi-Start ungültig ('{raw}'), verwende {default_mm:.1f} mm.\n")
                value = float(default_mm)
        clamped = _clamp_mossgummi_position_mm(value, seg_info)
        if abs(clamped - value) > 1e-12:
            seg_len = float((seg_info or {}).get("segment_length_mm", 0.0))
            if seg_len > 1e-9:
                max_start = max(0.0, seg_len - float(MOSSGUMMI_RECT_LENGTH_MM))
                append_log(f"ℹ️ Moosgummi-Start auf Bereich [0..{max_start:.1f}] mm begrenzt: {clamped:.1f} mm\n")
            else:
                append_log(f"ℹ️ Moosgummi-Start auf >=0 mm begrenzt: {clamped:.1f} mm\n")
        mossgummi_position_var.set(f"{clamped:.1f}")
        return float(clamped)

    def _parse_feature_position(var, segment_index: int | None, *, mossgummi: bool) -> float:
        seg_info = _compute_segment_position_info(_poly_edit_base_points or [], segment_index)
        default = (
            _default_mossgummi_position_mm(seg_info)
            if mossgummi
            else _default_laser_position_mm(seg_info)
        )
        try:
            value = float((var.get() or "").strip().replace(",", "."))
        except Exception:
            value = float(default)
        clamped = (
            _clamp_mossgummi_position_mm(value, seg_info)
            if mossgummi
            else _clamp_laser_position_mm(value, seg_info)
        )
        var.set(f"{clamped:.1f}")
        return float(clamped)

    def _parse_klebegummi_fixpoint_offset_mm() -> float:
        raw = (klebegummi_fix_offset_var.get() or "").strip().replace(",", ".")
        default_mm = max(0.0, float(MOSSGUMMI_EXTRA_FIXPOINT_OFFSET_MM))
        if not raw:
            value = default_mm
        else:
            try:
                value = float(raw)
            except Exception:
                append_log(f"⚠️ Klebegummi-Abstand ungültig ('{raw}'), verwende {default_mm:.1f} mm.\n")
                value = default_mm
        clamped = max(0.0, value)
        if abs(clamped - value) > 1e-12:
            append_log(f"ℹ️ Klebegummi-Abstand auf >=0 mm begrenzt: {clamped:.1f} mm\n")
        klebegummi_fix_offset_var.set(f"{clamped:.1f}")
        return float(clamped)

    def _parse_klebegummi_count() -> int:
        raw = (klebegummi_count_var.get() or "").strip()
        try:
            count = int(raw)
        except Exception:
            count = int(MOSSGUMMI_EXTRA_FIXPOINT_COUNT)
        count = 1 if count <= 1 else 2
        klebegummi_count_var.set(str(count))
        return int(count)

    def _parse_klebegummi_start_mm() -> float:
        _pts, _cum, _seg_lens, total = _polyline_length_profile(
            _poly_edit_base_points or [],
            close=False,
        )
        try:
            value = float((klebegummi_start_var.get() or "").strip().replace(",", "."))
        except Exception:
            value = float(MOSSGUMMI_EXTRA_START_MM)
        max_start = max(0.0, float(total) - float(MOSSGUMMI_EXTRA_RECT_LENGTH_MM))
        value = max(0.0, min(max_start, value)) if total > 1e-9 else max(0.0, value)
        klebegummi_start_var.set(f"{value:.1f}")
        return float(value)

    def _parse_montageart() -> str:
        return _normalize_montageart(montageart_var.get())

    def _enforce_pair_symmetry(values: list[float], choose_nonzero: bool = True) -> list[float]:
        out = [float(v) for v in (values or [])]
        n = len(out)
        for i in range(n // 2):
            j = n - 1 - i
            lv = float(out[i])
            rv = float(out[j])
            if choose_nonzero:
                if abs(lv) <= 1e-12 and abs(rv) > 1e-12:
                    v = rv
                elif abs(rv) <= 1e-12 and abs(lv) > 1e-12:
                    v = lv
                else:
                    v = 0.5 * (lv + rv)
            else:
                v = 0.5 * (lv + rv)
            out[i] = v
            out[j] = v
        return out

    def _enforce_bend_delta_geometry_symmetry(
        values: list[float],
        model_obj,
        point_count: int,
    ) -> list[float]:
        out = [float(v) for v in (values or [])]
        if model_obj is None or point_count < 3:
            return out
        bend_indices = [int(v) for v in (model_obj.get("bend_indices") or [])]
        if not bend_indices:
            return out
        idx_to_pos = {idx: pos for pos, idx in enumerate(bend_indices)}
        visited: set[int] = set()

        for pos, idx in enumerate(bend_indices):
            if pos in visited:
                continue
            mirror_idx = int(point_count - 1 - idx)
            mpos = idx_to_pos.get(mirror_idx)
            if mpos is None:
                continue
            visited.add(pos)
            visited.add(mpos)
            lv = float(out[pos]) if pos < len(out) else 0.0
            rv = float(out[mpos]) if mpos < len(out) else 0.0
            if abs(lv) <= 1e-12 and abs(rv) > 1e-12:
                v = rv
            elif abs(rv) <= 1e-12 and abs(lv) > 1e-12:
                v = lv
            else:
                v = 0.5 * (lv + rv)
            if pos < len(out):
                out[pos] = v
            if mpos < len(out):
                out[mpos] = v
        return out

    def _apply_changes():
        global _poly_edit_model, _poly_edit_base_points, _workspace_undo_stack, preselected_montageart
        global last_open_dxf, last_frame_dxf, last_open_overlay_png, last_preview_png
        global MOSSGUMMI_EXTRA_FIXPOINT_OFFSET_MM, MOSSGUMMI_EXTRA_FIXPOINT_COUNT
        global MOSSGUMMI_EXTRA_START_MM
        if ENFORCE_OPEN_SYMMETRY:
            dl = _enforce_pair_symmetry(_parse_vars(seg_vars), choose_nonzero=True)
            da_ui = _enforce_pair_symmetry(_parse_vars(bend_vars), choose_nonzero=True)
        else:
            dl = _parse_vars(seg_vars)
            da_ui = _parse_vars(bend_vars)
        dl, da, merge_notes = _merge_main_bend_edits(
            seg_lens,
            dl,
            da_ui,
            main_bend_controls,
            shift_vars,
            delete_vars,
            locked_shift_indices=locked_shift_bend_positions,
        )
        # roc._apply_main_edits nutzt die umgekehrte Vorzeichenkonvention.
        # UI: '+' = Winkel vergrößern, '-' = Winkel verkleinern.
        da_internal = [-(float(v)) for v in da]
        laser_position_mm = _parse_laser_position_mm()
        mossgummi_position_mm = _parse_mossgummi_position_mm()
        MOSSGUMMI_EXTRA_FIXPOINT_COUNT = _parse_klebegummi_count()
        MOSSGUMMI_EXTRA_FIXPOINT_OFFSET_MM = _parse_klebegummi_fixpoint_offset_mm()
        MOSSGUMMI_EXTRA_START_MM = _parse_klebegummi_start_mm()
        montageart_value = _parse_montageart()
        undo_len_before = len(_workspace_undo_stack)
        pushed_undo = _push_workspace_undo_state() if polygonfirst_state is not None else False
        try:
            new_pts = roc._apply_main_edits(_poly_edit_base_points, _poly_edit_model, dl, da_internal)
            if ENFORCE_OPEN_SYMMETRY and _poly_edit_base_points:
                _base_axis_x = roc.estimate_vertical_symmetry_axis_x(_poly_edit_base_points)
                new_pts = list(_enforce_open_symmetry_about_axis(new_pts, _base_axis_x))
            new_pts, delete_notes = _delete_selected_bends(new_pts, _poly_edit_model, delete_vars)
            if not new_pts or len(new_pts) < 2:
                if pushed_undo and len(_workspace_undo_stack) > undo_len_before:
                    _workspace_undo_stack.pop()
                append_log("⚠️ Schloss aktualisieren: Keine gültige Kontur erzeugt.\n")
                return
            selected_laser_segment = next((i + 1 for i, var in enumerate(laser_vars) if bool(var.get())), None)
            selected_mossgummi_segment = _selected_mossgummi_segment()
            laser_entries = []
            if selected_laser_segment is not None:
                laser_entries.append({
                    "segment_index": int(selected_laser_segment),
                    "position_mm": float(laser_position_mm),
                })
            if not ENFORCE_OPEN_SYMMETRY:
                second_laser_segment = _segment_from_var(laser_second_segment_var, all_segment_indices)
                if second_laser_segment is not None:
                    laser_entries.append({
                        "segment_index": int(second_laser_segment),
                        "position_mm": _parse_feature_position(
                            laser_second_position_var,
                            second_laser_segment,
                            mossgummi=False,
                        ),
                    })
            moss_entries = []
            if selected_mossgummi_segment is not None:
                moss_entries.append({
                    "segment_index": int(selected_mossgummi_segment),
                    "position_mm": float(mossgummi_position_mm),
                })
            if not ENFORCE_OPEN_SYMMETRY:
                second_moss_segment = _segment_from_var(
                    mossgummi_second_segment_var,
                    mossgummi_allowed_segments,
                )
                if second_moss_segment is not None:
                    moss_entries.append({
                        "segment_index": int(second_moss_segment),
                        "position_mm": _parse_feature_position(
                            mossgummi_second_position_var,
                            second_moss_segment,
                            mossgummi=True,
                        ),
                    })
            if polygonfirst_state is not None:
                fix_reanchored = False
                polygonfirst_state.laser_segment_index = selected_laser_segment
                seg_info_apply = _compute_laser_segment_info(
                    new_pts,
                    preferred_segment_index=selected_laser_segment,
                )
                polygonfirst_state.laser_position_mm = _clamp_laser_position_mm(
                    laser_position_mm,
                    seg_info_apply,
                )
                moss_info_apply = _compute_segment_position_info(
                    new_pts,
                    selected_mossgummi_segment,
                )
                polygonfirst_state.mossgummi_segment_index = (
                    int(moss_info_apply["segment_index"])
                    if moss_info_apply is not None and moss_info_apply.get("segment_index") is not None
                    else None
                )
                polygonfirst_state.mossgummi_position_mm = _clamp_mossgummi_position_mm(
                    mossgummi_position_mm,
                    moss_info_apply,
                )
                polygonfirst_state.laser_entries = _normalize_feature_entries(new_pts, laser_entries)
                polygonfirst_state.mossgummi_entries = _normalize_feature_entries(
                    new_pts,
                    moss_entries,
                    mossgummi=True,
                )
                polygonfirst_state.klebegummi_start_mm = float(MOSSGUMMI_EXTRA_START_MM)
                polygonfirst_state.montageart = montageart_value
                preselected_montageart = montageart_value
                # Wichtig: keine globale Nach-Symmetrisierung nach Winkel-Edit,
                # damit wirklich nur der jeweilige Arm ab der gewählten Biegung rotiert.
                new_pts, fix_reanchored = _reanchor_open_contour_to_fixpoint(
                    list(new_pts),
                    polygonfirst_state.polygon_pts,
                    polygonfirst_state.frame_pts,
                )
                polygonfirst_state.open_pts = list(new_pts)
                _sync_legacy_feature_fields(polygonfirst_state)
                _sync_edit_model_from_workspace()
                _refresh_polygonfirst_workspace_outputs(show_preview=True)
            else:
                preselected_montageart = montageart_value
                roc.write_open_dxf(new_pts, open_dxf)
                _save_polygonfirst_open_overlay(
                    frame_aligned,
                    new_pts,
                    overlay_png,
                    laser_segment_index=selected_laser_segment,
                    laser_position_mm=float(laser_position_mm),
                    mossgummi_segment_index=selected_mossgummi_segment,
                    mossgummi_position_mm=float(mossgummi_position_mm),
                )
                last_open_dxf = open_dxf
                last_frame_dxf = frame_aligned
                last_open_overlay_png = overlay_png
                last_preview_png = overlay_png
                _poly_edit_base_points = list(new_pts)
                if hasattr(roc, "_build_main_edit_model_from_kp") and _poly_edit_model.get("kp_indices"):
                    m3 = roc._build_main_edit_model_from_kp(
                        _poly_edit_base_points,
                        _poly_edit_model["kp_indices"],
                        _poly_edit_model.get("mid_bend_idx"),
                    )
                    _poly_edit_model = m3 if m3 is not None else _build_full_segment_edit_model(_poly_edit_base_points)
                else:
                    _poly_edit_model = _build_full_segment_edit_model(_poly_edit_base_points)
                show_image_in_gui(overlay_png)
            for note in merge_notes:
                append_log(note)
            for note in delete_notes:
                append_log(note)
            if polygonfirst_state is not None and fix_reanchored:
                append_log("ℹ️ Offene Kontur nach Edit wieder auf den Fixpunkt gelegt.\n")
            if polygonfirst_state is not None and polygonfirst_state.laser_segment_index is not None:
                laser_txt = ", ".join(
                    f"L{i}: S{int(item['segment_index'])} @ {float(item['position_mm']):.1f} mm"
                    for i, item in enumerate(_state_laser_entries(), start=1)
                )
                append_log(f"ℹ️ Laser aktiv: {laser_txt}\n")
            if polygonfirst_state is not None and polygonfirst_state.mossgummi_segment_index is not None:
                moss_txt = ", ".join(
                    f"M{i}: S{int(item['segment_index'])} @ {float(item['position_mm']):.1f} mm"
                    for i, item in enumerate(_state_mossgummi_entries(), start=1)
                )
                append_log(f"ℹ️ Moosgummi aktiv: {moss_txt}\n")
            append_log(
                "ℹ️ Klebegummi aktiv: "
                +
                (
                    (
                        f"{int(MOSSGUMMI_EXTRA_FIXPOINT_COUNT)}x ab "
                        f"s={float(MOSSGUMMI_EXTRA_START_MM):.1f} mm, "
                        f"Abstand={float(MOSSGUMMI_EXTRA_FIXPOINT_OFFSET_MM):.1f} mm\n"
                    )
                    if not ENFORCE_OPEN_SYMMETRY
                    else (
                        "1x mittig auf Symmetrieachse\n"
                        if int(MOSSGUMMI_EXTRA_FIXPOINT_COUNT) <= 1
                        else f"2x Fixpunkt ±{float(MOSSGUMMI_EXTRA_FIXPOINT_OFFSET_MM):.1f} mm auf Abwicklung\n"
                    )
                )
            )
            if polygonfirst_state is not None:
                append_log(f"ℹ️ Montageart aktiv: {polygonfirst_state.montageart}\n")
            append_log("✅ Schloss aktualisiert (Segmente/Winkel angewendet).\n")
            if polygonfirst_state is not None:
                _open_polygon_edit_panel(
                    polygonfirst_state.open_dxf,
                    polygonfirst_state.frame_aligned,
                    polygonfirst_state.open_overlay_png,
                )
            else:
                _open_polygon_edit_panel(open_dxf, frame_aligned, overlay_png)
        except Exception as e:
            if pushed_undo and len(_workspace_undo_stack) > undo_len_before:
                _workspace_undo_stack.pop()
            append_log(f"❌ Schloss aktualisieren fehlgeschlagen: {e}\n")

    def _zero_deltas():
        for v in seg_vars:
            v.set("0.0")
        for v in bend_vars:
            v.set("0.0")
        for v in shift_vars:
            v.set("0.0")
        for i in range(len(delete_vars)):
            _set_delete_state(i, False)

    btn_frame = tk.Frame(edit_panel_frame)
    btn_frame.grid(row=3, column=0, columnspan=2, sticky="w", padx=4, pady=(2, 4))
    tk.Button(btn_frame, text="Anwenden", command=_apply_changes).grid(row=0, column=0, padx=2)
    tk.Button(btn_frame, text="Deltas nullen", command=_zero_deltas).grid(row=0, column=1, padx=2)
    tk.Button(btn_frame, text="Zurück", command=_undo_last_workspace_change).grid(row=0, column=2, padx=2)


def _run_open_only(enable_edit: bool, force_axis_dialog: bool = True):
    """Erzeugt nur das offene Schloss (Polygon-First) und zeigt die Vorschau."""
    global selected_frame_path, axis_dialog_count, preselected_axis, preselected_side
    global last_open_dxf, last_frame_dxf, last_open_overlay_png, last_preview_png
    global _poly_edit_model, _poly_edit_base_points, polygonfirst_state, _workspace_undo_stack

    if _is_test_mode():
        # reset=False wenn der Input ein Querschnitt-DXF ist, damit der
        # Staging-Ordner (der die DXF enthält) nicht gelöscht wird.
        _activate_test_output_context("Schloss erstellen",
                                       reset=not current_input_is_querschnitt)
    else:
        _ensure_output_namespace(log_change=True)
    if selected_frame_path is None or not selected_frame_path.exists():
        messagebox.showerror("Fehler", "Bitte zuerst einen gültigen Rahmen-DXF auswählen.")
        return

    append_log("\n====== Offenes Schloss erzeugen ======\n")

    # stdout/stderr umleiten
    old_stdout, old_stderr = sys.stdout, sys.stderr
    redirector = TextRedirector(log_text)
    sys.stdout = sys.stderr = redirector

    try:
        need_axis_dialog = force_axis_dialog or preselected_axis not in ("vertical", "horizontal") or preselected_side not in ("u", "o")
        if need_axis_dialog:
            axis_dialog_count = 0
            if not select_axis_and_side_for_frame(selected_frame_path):
                append_log("⏹ Vorgang abgebrochen (Achsenwahl fehlgeschlagen).\n")
                return

        ref_width, ref_height = _get_frame_scale_reference_dimensions(
            selected_frame_path,
            preselected_axis or "vertical",
            preselected_side or "u",
            frame_pts=(
                polygonfirst_state.frame_pts
                if (
                    polygonfirst_state is not None
                    and _paths_equivalent(polygonfirst_state.frame_path, selected_frame_path)
                )
                else None
            ),
        )
        sx = _read_open_scale_factor(open_scale_x_var, "Breite X", ref_width)
        sy = _read_open_scale_factor(open_scale_y_var, "Höhe Y", ref_height)
        scale_applied = abs(sx - 1.0) > 1e-12 or abs(sy - 1.0) > 1e-12
        if (
            enable_edit
            and polygonfirst_state is not None
            and _paths_equivalent(polygonfirst_state.frame_path, selected_frame_path)
        ):
            axis_x, pivot_y = _compute_polygon_scale_anchor(
                polygonfirst_state.closed_polygon_pts or polygonfirst_state.polygon_pts,
                polygonfirst_state.frame_pts,
            )
            if abs(sx - 1.0) > 1e-12 or abs(sy - 1.0) > 1e-12:
                _push_workspace_undo_state()
                polygonfirst_state.polygon_pts = _scale_points_about_anchor(
                    polygonfirst_state.polygon_pts,
                    axis_x,
                    pivot_y,
                    sx,
                    sy,
                )
                polygonfirst_state.open_pts = _scale_points_about_anchor(
                    polygonfirst_state.open_pts,
                    axis_x,
                    pivot_y,
                    sx,
                    sy,
                )
                append_log(
                    "ℹ️ Skalierung auf aktuellen Arbeitsstand angewendet: "
                    f"X={sx:.3f}, Y={sy:.3f}\n"
                )
            _sync_edit_model_from_workspace()
            _refresh_polygonfirst_workspace_outputs(show_preview=True)
        else:
            _workspace_undo_stack = []
            open_dxf, frame_aligned, overlay_png = _create_open_polygon_from_frame(
                selected_frame_path,
                preselected_axis or "vertical",
                preselected_side or "u",
                scale_x=sx,
                scale_y=sy,
                collapse_min_bend_deg=POLY_COLLAPSE_MIN_BEND_DEG,
            )
            _sync_edit_model_from_workspace()

            last_open_dxf = open_dxf
            last_frame_dxf = frame_aligned
            last_open_overlay_png = overlay_png
            _refresh_polygonfirst_workspace_outputs(show_preview=True)

        if scale_applied:
            _set_open_scale_defaults()

        if enable_edit:
            state = polygonfirst_state
            if state is not None:
                _open_polygon_edit_panel(state.open_dxf, state.frame_aligned, state.open_overlay_png)
        append_log("✅ Offenes Schloss aktualisiert.\n")
    except Exception as e:
        append_log(f"\n❌ Fehler: {e}\n")
        messagebox.showerror("Fehler", f"Es ist ein Fehler aufgetreten:\n{e}")
    finally:
        sys.stdout, sys.stderr = old_stdout, old_stderr


def _set_open_scale_defaults() -> None:
    if open_scale_x_var is not None:
        open_scale_x_var.set(f"{OPEN_SCALE_DEFAULT_X:.1f}")
    if open_scale_y_var is not None:
        open_scale_y_var.set(f"{OPEN_SCALE_DEFAULT_Y:.1f}")


def _get_frame_scale_reference_dimensions(
    frame_path: Path | None,
    axis_choice: str | None = None,
    side_flag: str | None = None,
    frame_pts: list[tuple[float, float]] | None = None,
) -> tuple[float | None, float | None]:
    pts = None
    if frame_pts is not None and len(frame_pts) > 0:
        pts = _points_to_list(frame_pts)
    elif frame_path is not None and Path(frame_path).exists():
        try:
            pts = rp.load_closed_polyline_from_dxf(str(frame_path))
            pts, _, _ = rp.normalize_to_vertical_axis(
                pts,
                axis_choice if axis_choice in ("vertical", "horizontal") else "vertical",
                side_flag if side_flag in ("u", "o") else "u",
            )
        except Exception:
            try:
                pts = roc.load_frame_main_polyline(Path(frame_path))
            except Exception:
                pts = None
    try:
        arr = np.asarray(pts, dtype=float)
        if arr.ndim != 2 or arr.shape[0] < 2 or arr.shape[1] < 2:
            return None, None
        width = float(np.max(arr[:, 0]) - np.min(arr[:, 0]))
        height = float(np.max(arr[:, 1]) - np.min(arr[:, 1]))
        return (
            width if math.isfinite(width) and width > 1e-9 else None,
            height if math.isfinite(height) and height > 1e-9 else None,
        )
    except Exception:
        return None, None


def _read_open_scale_factor(var: tk.StringVar | None, axis_label: str, frame_span_mm: float | None) -> float:
    if var is None:
        return 1.0
    raw = (var.get() or "").strip().replace(",", ".")
    if not raw:
        var.set("0.0")
        return 1.0
    if frame_span_mm is None or not math.isfinite(float(frame_span_mm)) or float(frame_span_mm) <= 1e-9:
        append_log(f"⚠️ Skalierung {axis_label}: Rahmenmaß nicht bestimmbar, verwende Faktor 1.0.\n")
        return 1.0
    try:
        delta_mm = float(raw)
    except Exception:
        append_log(f"⚠️ Skalierung {axis_label}: Ungültiger mm-Wert '{raw}', verwende 0.0 mm.\n")
        var.set("0.0")
        return 1.0
    span = float(frame_span_mm)
    value = (span + delta_mm) / span
    clamped = max(OPEN_SCALE_MIN, min(OPEN_SCALE_MAX, value))
    clamped_delta = (clamped - 1.0) * span
    if abs(clamped - value) > 1e-12:
        append_log(
            f"ℹ️ Skalierung {axis_label}: Zuschlag {delta_mm:.1f} mm ergibt Faktor {value:.3f}; "
            f"auf {clamped:.3f} begrenzt.\n"
        )
    else:
        append_log(
            f"ℹ️ Skalierung {axis_label}: ({span:.1f} + {delta_mm:.1f}) / {span:.1f} = {clamped:.3f}\n"
        )
    var.set(f"{clamped_delta:.1f}")
    return float(clamped)


def _rebuild_active_workspace_from_runtime_parameters() -> bool:
    global polygonfirst_state, _workspace_undo_stack
    global last_open_dxf, last_frame_dxf, last_open_overlay_png
    st = polygonfirst_state
    if st is None or st.frame_path is None or not Path(st.frame_path).exists():
        return False

    axis_choice = st.axis_choice if st.axis_choice in ("vertical", "horizontal") else (preselected_axis or "vertical")
    side_flag = st.side_flag if st.side_flag in ("u", "o") else (preselected_side or "u")
    ref_width, ref_height = _get_frame_scale_reference_dimensions(st.frame_path, axis_choice, side_flag, frame_pts=st.frame_pts)
    sx = _read_open_scale_factor(open_scale_x_var, "Breite X", ref_width)
    sy = _read_open_scale_factor(open_scale_y_var, "Höhe Y", ref_height)

    _workspace_undo_stack = []
    open_dxf, frame_aligned, overlay_png = _create_open_polygon_from_frame(
        st.frame_path,
        axis_choice,
        side_flag,
        scale_x=sx,
        scale_y=sy,
        collapse_min_bend_deg=POLY_COLLAPSE_MIN_BEND_DEG,
    )
    _sync_edit_model_from_workspace()

    last_open_dxf = open_dxf
    last_frame_dxf = frame_aligned
    last_open_overlay_png = overlay_png
    _refresh_polygonfirst_workspace_outputs(show_preview=True)

    if polygonfirst_state is not None and edit_panel_frame is not None and edit_panel_frame.winfo_exists():
        _open_polygon_edit_panel(
            polygonfirst_state.open_dxf,
            polygonfirst_state.frame_aligned,
            polygonfirst_state.open_overlay_png,
        )
    return True


def on_open_preview():
    """Erzeugt das offene Schloss neu und öffnet den Editor (Reset auf Basiszustand)."""
    _set_open_scale_defaults()
    _reset_main_edit_state()
    _run_open_only(enable_edit=True, force_axis_dialog=False)


def on_open_update():
    """Wendet Skalierung auf den aktuellen Arbeitsstand an und öffnet den Editor."""
    _run_open_only(enable_edit=True, force_axis_dialog=False)


def on_reset_open():
    """Reset: setzt alle Edit-Werte zurück und lädt das offene Schloss neu."""
    _set_open_scale_defaults()
    _reset_main_edit_state()
    _run_open_only(enable_edit=True, force_axis_dialog=False)


def _on_apply_main_edit():
    """Wird aus dem eingebetteten Editor aufgerufen."""
    try:
        roc.MAIN_EDIT_APPLY = True
        _run_open_only(enable_edit=True, force_axis_dialog=False)
    finally:
        roc.MAIN_EDIT_APPLY = False


def append_log(text: str):
    if log_text is not None:
        log_text.insert(tk.END, text)
        log_text.see(tk.END)
        log_text.update_idletasks()


def on_clear_log():
    if log_text is not None:
        log_text.delete("1.0", tk.END)


def on_open_parameter_dialog(parent: tk.Misc | None = None):
    """Öffnet Dialog für Polygon-Geometrie + Symmetrie."""
    global POLY_OUTSIDE_CLEARANCE_DEFAULT_MM, POLY_OUTSIDE_CLEARANCE_TOP_MM
    global POLY_OUTSIDE_CLEARANCE_BOTTOM_MM, POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM
    global POLY_OUTSIDE_CLEARANCE_MID_MM, POLY_OUTSIDE_CLEARANCE_MID_TOP_MM
    global POLY_AXIS_END_GAP_MM
    global POLY_MIN_EDGE_LEN_MM, POLY_MAX_INSIDE_CUT_AREA_MM2
    global LOCK_FEATURE_TOTAL_LEN_MM, LOCK_FEATURE_CENTER_GAP_MM, LOCK_FEATURE_INNER_WING_MM
    global POLY_COLLAPSE_MIN_BEND_DEG, ENFORCE_OPEN_SYMMETRY, FEM_Y_TARGET_OFFSET_MM
    global FEM_MESH_H_MM, FEM_SECTION_DEPTH_MM, FEM_E_MPA, FEM_ENABLE_CONTACT, FEM_ELEMENT_TYPE
    global BEAM_TARGET_GAP_MM, BEAM_LIFT_GAIN
    global QUERSCHNITT_STEP_MM, QUERSCHNITT_SIDES, QUERSCHNITT_SIDE_MODE
    global FIXPOINT_OFFSET_Y_MM, FIXPOINT_OFFSET_X_MM

    if root is None:
        return

    owner = parent if parent is not None else root
    dialog = tk.Toplevel(owner)
    dialog.title("Parameter")
    dialog.transient(owner)
    dialog.resizable(False, False)

    fields: list[tuple[str, str, float, float | None]] = [
        ("POLY_OUTSIDE_CLEARANCE_DEFAULT_MM", "Clearance Default [mm]", float(POLY_OUTSIDE_CLEARANCE_DEFAULT_MM), 0.0),
        ("POLY_OUTSIDE_CLEARANCE_BOTTOM_MM", "Clearance Unten [mm]", float(POLY_OUTSIDE_CLEARANCE_BOTTOM_MM), 0.0),
        ("POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM", "Clearance Mitte-Unten [mm]", float(POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM), 0.0),
        ("POLY_OUTSIDE_CLEARANCE_MID_MM", "Clearance Mitte [mm]", float(POLY_OUTSIDE_CLEARANCE_MID_MM), 0.0),
        ("POLY_OUTSIDE_CLEARANCE_MID_TOP_MM", "Clearance Mitte-Oben [mm]", float(POLY_OUTSIDE_CLEARANCE_MID_TOP_MM), 0.0),
        ("POLY_OUTSIDE_CLEARANCE_TOP_MM", "Clearance Oben [mm]", float(POLY_OUTSIDE_CLEARANCE_TOP_MM), 0.0),
        ("POLY_AXIS_END_GAP_MM", "Achsen-End-Gap [mm]", float(POLY_AXIS_END_GAP_MM), 0.0),
        ("POLY_MIN_EDGE_LEN_MM", "Min Edge Len [mm]", float(POLY_MIN_EDGE_LEN_MM), 0.0),
        ("POLY_MAX_INSIDE_CUT_AREA_MM2", "Max Inside Cut Area [mm²]", float(POLY_MAX_INSIDE_CUT_AREA_MM2), 0.0),
        ("LOCK_FEATURE_TOTAL_LEN_MM", "Lock Total Len [mm]", float(LOCK_FEATURE_TOTAL_LEN_MM), 0.0),
        ("LOCK_FEATURE_CENTER_GAP_MM", "Lock Center Gap [mm]", float(LOCK_FEATURE_CENTER_GAP_MM), 0.0),
        ("LOCK_FEATURE_INNER_WING_MM", "Lock Inner Wing [mm]", float(LOCK_FEATURE_INNER_WING_MM), 0.0),
        ("POLY_COLLAPSE_MIN_BEND_DEG", "Collapse Min Bend [deg]", float(POLY_COLLAPSE_MIN_BEND_DEG), 0.0),
        ("FIXPOINT_OFFSET_Y_MM", "Fixpunkt Y-Versatz [mm] (+oben / -unten)", float(FIXPOINT_OFFSET_Y_MM), None),
        ("FIXPOINT_OFFSET_X_MM", "Fixpunkt X-Versatz von Achse [mm]", float(FIXPOINT_OFFSET_X_MM), None),
        ("FEM_Y_TARGET_OFFSET_MM", "FEM Y-Target Offset über Rahmen [mm]", float(FEM_Y_TARGET_OFFSET_MM), None),
        ("FEM_MESH_H_MM", "FEM Mesh h [mm]", float(FEM_MESH_H_MM), 0.05),
        ("FEM_SECTION_DEPTH_MM", "FEM Tiefe aus Ebene [mm]", float(FEM_SECTION_DEPTH_MM), 0.001),
        ("FEM_E_MPA", "FEM E-Modul [MPa]", float(FEM_E_MPA), 1.0),
        ("BEAM_TARGET_GAP_MM", "Balken Arm-Abstand [mm]", float(BEAM_TARGET_GAP_MM), 0.0),
        ("BEAM_LIFT_GAIN", "Balken Höhenkorrektur", float(BEAM_LIFT_GAIN), 0.0),
        ("QUERSCHNITT_STEP_MM", "3D Schnitte Abstand [mm]", float(QUERSCHNITT_STEP_MM), 0.001),
        ("QUERSCHNITT_SIDES", "3D Schnitte Anzahl je Seite", float(QUERSCHNITT_SIDES), 0.0),
    ]
    vars_by_key: dict[str, tk.StringVar] = {}
    fields_by_key = {k: (lbl, cur, minv) for k, lbl, cur, minv in fields}

    body = tk.Frame(dialog, padx=10, pady=8)
    body.pack(fill="both", expand=True)

    def _add_field(parent: tk.Widget, key: str, r: int) -> None:
        lbl, cur, _minv = fields_by_key[key]
        tk.Label(parent, text=lbl).grid(row=r, column=0, sticky="w", padx=(0, 8), pady=2)
        var = tk.StringVar(value=f"{cur:.6g}")
        vars_by_key[key] = var
        tk.Entry(parent, textvariable=var, width=10).grid(row=r, column=1, sticky="w", pady=2)

    # ── Spalte 0: Polygon-Geometrie ──────────────────────────────────
    col0 = tk.LabelFrame(body, text="Polygon-Geometrie", padx=8, pady=6)
    col0.grid(row=0, column=0, sticky="nsew", padx=(0, 8), pady=(0, 4))

    poly_field_keys = [
        "POLY_OUTSIDE_CLEARANCE_DEFAULT_MM",
        "POLY_OUTSIDE_CLEARANCE_BOTTOM_MM",
        "POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM",
        "POLY_OUTSIDE_CLEARANCE_MID_MM",
        "POLY_OUTSIDE_CLEARANCE_MID_TOP_MM",
        "POLY_OUTSIDE_CLEARANCE_TOP_MM",
        "POLY_AXIS_END_GAP_MM",
        "POLY_MIN_EDGE_LEN_MM",
        "POLY_MAX_INSIDE_CUT_AREA_MM2",
        "POLY_COLLAPSE_MIN_BEND_DEG",
    ]
    for i, key in enumerate(poly_field_keys):
        _add_field(col0, key, i)

    sym_var = tk.BooleanVar(value=bool(ENFORCE_OPEN_SYMMETRY))
    tk.Checkbutton(col0, text="Symmetrie erzwingen", variable=sym_var).grid(
        row=len(poly_field_keys), column=0, columnspan=2, sticky="w", pady=(6, 2))

    # ── Spalte 1: 3D-Tool Schloss + Fixpunkt / 3D-Schnitte ──────────
    col1 = tk.Frame(body)
    col1.grid(row=0, column=1, sticky="nsew", padx=(0, 8))

    schloss_frame = tk.LabelFrame(col1, text="3D-Tool Schlossgenerierung", padx=8, pady=6)
    schloss_frame.pack(fill="x", pady=(0, 8))

    schloss_field_keys = [
        "LOCK_FEATURE_TOTAL_LEN_MM",
        "LOCK_FEATURE_CENTER_GAP_MM",
        "LOCK_FEATURE_INNER_WING_MM",
        "FIXPOINT_OFFSET_Y_MM",
        "FIXPOINT_OFFSET_X_MM",
    ]
    for i, key in enumerate(schloss_field_keys):
        _add_field(schloss_frame, key, i)

    schnitte_frame = tk.LabelFrame(col1, text="3D-Schnitte", padx=8, pady=6)
    schnitte_frame.pack(fill="x")

    schnitte_field_keys = ["QUERSCHNITT_STEP_MM", "QUERSCHNITT_SIDES"]
    for i, key in enumerate(schnitte_field_keys):
        _add_field(schnitte_frame, key, i)

    side_label_to_value = {
        "beide Seiten": "both",
        "+ Normalenseite": "plus",
        "- Normalenseite": "minus",
    }
    side_value_to_label = {v: k for k, v in side_label_to_value.items()}
    side_var = tk.StringVar(value=side_value_to_label.get(str(QUERSCHNITT_SIDE_MODE), "beide Seiten"))
    tk.Label(schnitte_frame, text="3D Schnitte Seite").grid(
        row=len(schnitte_field_keys), column=0, sticky="w", padx=(0, 8), pady=2)
    tk.OptionMenu(schnitte_frame, side_var, *side_label_to_value.keys()).grid(
        row=len(schnitte_field_keys), column=1, sticky="w", pady=2)

    # ── Spalte 2: FEM / Balkenmodell ─────────────────────────────────
    col2 = tk.LabelFrame(body, text="FEM / Balkenmodell", padx=8, pady=6)
    col2.grid(row=0, column=2, sticky="nsew")

    fem_field_keys = [
        "FEM_Y_TARGET_OFFSET_MM",
        "FEM_MESH_H_MM",
        "FEM_SECTION_DEPTH_MM",
        "FEM_E_MPA",
        "BEAM_TARGET_GAP_MM",
        "BEAM_LIFT_GAIN",
    ]
    for i, key in enumerate(fem_field_keys):
        _add_field(col2, key, i)

    r2 = len(fem_field_keys)
    fem_contact_var = tk.BooleanVar(value=bool(FEM_ENABLE_CONTACT))
    tk.Checkbutton(col2, text="FEM Kontakt zum Rahmen aktivieren", variable=fem_contact_var).grid(
        row=r2, column=0, columnspan=2, sticky="w", pady=(6, 2))
    r2 += 1

    fem_element_var = tk.StringVar(value=str(FEM_ELEMENT_TYPE))
    tk.Label(col2, text="FEM Elementtyp").grid(row=r2, column=0, sticky="w", padx=(0, 8), pady=2)
    tk.OptionMenu(col2, fem_element_var, "CPS3", "S4R").grid(row=r2, column=1, sticky="w", pady=2)

    def _parse_float(name: str, min_val: float | None = None) -> float:
        raw = (vars_by_key[name].get() or "").strip().replace(",", ".")
        if not raw:
            raise ValueError(f"{name}: leer")
        try:
            val = float(raw)
        except Exception:
            raise ValueError(f"{name}: ungültige Zahl '{raw}'")
        if not math.isfinite(val):
            raise ValueError(f"{name}: nicht endlich")
        if min_val is not None and val < min_val:
            raise ValueError(f"{name}: muss >= {min_val} sein")
        return float(val)

    def _apply():
        nonlocal dialog
        global POLY_OUTSIDE_CLEARANCE_DEFAULT_MM, POLY_OUTSIDE_CLEARANCE_TOP_MM
        global POLY_OUTSIDE_CLEARANCE_BOTTOM_MM, POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM
        global POLY_OUTSIDE_CLEARANCE_MID_MM, POLY_OUTSIDE_CLEARANCE_MID_TOP_MM
        global POLY_AXIS_END_GAP_MM
        global POLY_MIN_EDGE_LEN_MM, POLY_MAX_INSIDE_CUT_AREA_MM2
        global LOCK_FEATURE_TOTAL_LEN_MM, LOCK_FEATURE_CENTER_GAP_MM, LOCK_FEATURE_INNER_WING_MM
        global POLY_COLLAPSE_MIN_BEND_DEG, ENFORCE_OPEN_SYMMETRY, FEM_Y_TARGET_OFFSET_MM
        global FEM_MESH_H_MM, FEM_SECTION_DEPTH_MM, FEM_E_MPA, FEM_ENABLE_CONTACT, FEM_ELEMENT_TYPE
        global BEAM_TARGET_GAP_MM, BEAM_LIFT_GAIN
        global QUERSCHNITT_STEP_MM, QUERSCHNITT_SIDES, QUERSCHNITT_SIDE_MODE
        global FIXPOINT_OFFSET_Y_MM, FIXPOINT_OFFSET_X_MM
        try:
            new_vals: dict[str, float] = {}
            for name, _label, _cur, min_v in fields:
                new_vals[name] = _parse_float(name, min_v)

            if new_vals["LOCK_FEATURE_CENTER_GAP_MM"] > new_vals["LOCK_FEATURE_TOTAL_LEN_MM"]:
                raise ValueError("LOCK_FEATURE_CENTER_GAP_MM darf nicht größer als LOCK_FEATURE_TOTAL_LEN_MM sein")

            POLY_OUTSIDE_CLEARANCE_DEFAULT_MM = new_vals["POLY_OUTSIDE_CLEARANCE_DEFAULT_MM"]
            POLY_OUTSIDE_CLEARANCE_BOTTOM_MM = new_vals["POLY_OUTSIDE_CLEARANCE_BOTTOM_MM"]
            POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM = new_vals["POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM"]
            POLY_OUTSIDE_CLEARANCE_MID_MM = new_vals["POLY_OUTSIDE_CLEARANCE_MID_MM"]
            POLY_OUTSIDE_CLEARANCE_MID_TOP_MM = new_vals["POLY_OUTSIDE_CLEARANCE_MID_TOP_MM"]
            POLY_OUTSIDE_CLEARANCE_TOP_MM = new_vals["POLY_OUTSIDE_CLEARANCE_TOP_MM"]
            POLY_AXIS_END_GAP_MM = new_vals["POLY_AXIS_END_GAP_MM"]
            POLY_MIN_EDGE_LEN_MM = new_vals["POLY_MIN_EDGE_LEN_MM"]
            POLY_MAX_INSIDE_CUT_AREA_MM2 = new_vals["POLY_MAX_INSIDE_CUT_AREA_MM2"]
            LOCK_FEATURE_TOTAL_LEN_MM = new_vals["LOCK_FEATURE_TOTAL_LEN_MM"]
            LOCK_FEATURE_CENTER_GAP_MM = new_vals["LOCK_FEATURE_CENTER_GAP_MM"]
            LOCK_FEATURE_INNER_WING_MM = new_vals["LOCK_FEATURE_INNER_WING_MM"]
            POLY_COLLAPSE_MIN_BEND_DEG = new_vals["POLY_COLLAPSE_MIN_BEND_DEG"]
            FIXPOINT_OFFSET_Y_MM = new_vals["FIXPOINT_OFFSET_Y_MM"]
            FIXPOINT_OFFSET_X_MM = new_vals["FIXPOINT_OFFSET_X_MM"]
            FEM_Y_TARGET_OFFSET_MM = new_vals["FEM_Y_TARGET_OFFSET_MM"]
            FEM_MESH_H_MM = new_vals["FEM_MESH_H_MM"]
            FEM_SECTION_DEPTH_MM = new_vals["FEM_SECTION_DEPTH_MM"]
            FEM_E_MPA = new_vals["FEM_E_MPA"]
            FEM_ENABLE_CONTACT = bool(fem_contact_var.get())
            FEM_ELEMENT_TYPE = str(fem_element_var.get() or "CPS3").strip().upper()
            BEAM_TARGET_GAP_MM = new_vals["BEAM_TARGET_GAP_MM"]
            BEAM_LIFT_GAIN = new_vals["BEAM_LIFT_GAIN"]
            QUERSCHNITT_STEP_MM = new_vals["QUERSCHNITT_STEP_MM"]
            QUERSCHNITT_SIDES = max(0, int(round(new_vals["QUERSCHNITT_SIDES"])))
            QUERSCHNITT_SIDE_MODE = side_label_to_value.get(side_var.get(), "both")
            ENFORCE_OPEN_SYMMETRY = bool(sym_var.get())
            if polygonfirst_state is not None:
                polygonfirst_state.collapse_min_bend_deg = POLY_COLLAPSE_MIN_BEND_DEG

            live_applied = False
            live_error = None
            try:
                live_applied = _rebuild_active_workspace_from_runtime_parameters()
            except Exception as e:
                live_error = e

            append_log(
                "✅ Parameter übernommen: "
                f"Symmetrie={'an' if ENFORCE_OPEN_SYMMETRY else 'aus'}, "
                f"LockLen={LOCK_FEATURE_TOTAL_LEN_MM:.2f}, "
                f"LockGap={LOCK_FEATURE_CENTER_GAP_MM:.2f}, "
                f"Collapse={POLY_COLLAPSE_MIN_BEND_DEG:.2f}, "
                f"FixptY={FIXPOINT_OFFSET_Y_MM:+.2f}, FixptX={FIXPOINT_OFFSET_X_MM:+.2f}, "
                f"FEM-YTarget={FEM_Y_TARGET_OFFSET_MM:.2f}, "
                f"FEM-h={FEM_MESH_H_MM:.2f}, "
                f"FEM-Tiefe={FEM_SECTION_DEPTH_MM:.1f}, "
                f"FEM-E={FEM_E_MPA:.0f}, "
                f"FEM-Typ={FEM_ELEMENT_TYPE}, "
                f"FEM-Kontakt={'an' if FEM_ENABLE_CONTACT else 'aus'}, "
                f"Beam-Gap={BEAM_TARGET_GAP_MM:.2f}, "
                f"3D-Schnitte={QUERSCHNITT_SIDES}x {QUERSCHNITT_STEP_MM:.2f}mm {QUERSCHNITT_SIDE_MODE}\n"
            )
            if live_applied:
                append_log("ℹ️ Parameter direkt auf den aktuellen Lauf angewendet (Schloss neu aufgebaut).\n")
            elif live_error is not None:
                append_log(f"⚠️ Parameter gespeichert, Live-Anwendung fehlgeschlagen: {live_error}\n")
            dialog.destroy()
        except Exception as e:
            messagebox.showerror("Parameter", str(e), parent=dialog)

    btns = tk.Frame(body)
    btns.grid(row=1, column=0, columnspan=3, sticky="w", pady=(8, 0))
    tk.Button(btns, text="Übernehmen", command=_apply).pack(side="left", padx=(0, 6))
    tk.Button(btns, text="Schließen", command=dialog.destroy).pack(side="left")
    dialog.bind("<Escape>", lambda _event: dialog.destroy())
    dialog.wait_visibility()
    dialog.grab_set()
    dialog.lift()
    dialog.focus_force()
    owner.wait_window(dialog)


def on_create_fertigungsdatei():
    """Erstellt die Fertigungsdatei aus dem zuletzt erzeugten offenen Schloss."""
    global last_open_dxf
    if _is_test_mode():
        _activate_test_output_context("Fertigungsdatei", reset=False)
    else:
        _ensure_output_namespace(log_change=True)
    if last_open_dxf is None or not last_open_dxf.exists():
        append_log("⚠️ Fertigungsdatei: Keine offene DXF vorhanden. Bitte erst Schloss erzeugen.\n")
        return
    run_fertigungsdatei(last_open_dxf)


def _json_safe_path(path: Path | None, base: Path | None = None) -> str | None:
    if path is None:
        return None
    try:
        p = Path(path).expanduser().resolve()
    except Exception:
        p = Path(path)
    if base is not None:
        try:
            return str(p.relative_to(base))
        except Exception:
            pass
    return str(p)


def _resolve_project_path(project_root: Path, raw) -> Path | None:
    if raw is None:
        return None
    p = Path(str(raw)).expanduser()
    if not p.is_absolute():
        p = project_root / p
    return p


def _runtime_parameters_snapshot() -> dict[str, object]:
    return {
        "POLY_OUTSIDE_CLEARANCE_DEFAULT_MM": float(POLY_OUTSIDE_CLEARANCE_DEFAULT_MM),
        "POLY_OUTSIDE_CLEARANCE_TOP_MM": float(POLY_OUTSIDE_CLEARANCE_TOP_MM),
        "POLY_OUTSIDE_CLEARANCE_BOTTOM_MM": float(POLY_OUTSIDE_CLEARANCE_BOTTOM_MM),
        "POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM": float(POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM),
        "POLY_OUTSIDE_CLEARANCE_MID_MM": float(POLY_OUTSIDE_CLEARANCE_MID_MM),
        "POLY_OUTSIDE_CLEARANCE_MID_TOP_MM": float(POLY_OUTSIDE_CLEARANCE_MID_TOP_MM),
        "POLY_AXIS_END_GAP_MM": float(POLY_AXIS_END_GAP_MM),
        "POLY_MIN_EDGE_LEN_MM": float(POLY_MIN_EDGE_LEN_MM),
        "POLY_MAX_INSIDE_CUT_AREA_MM2": float(POLY_MAX_INSIDE_CUT_AREA_MM2),
        "LOCK_FEATURE_TOTAL_LEN_MM": float(LOCK_FEATURE_TOTAL_LEN_MM),
        "LOCK_FEATURE_CENTER_GAP_MM": float(LOCK_FEATURE_CENTER_GAP_MM),
        "LOCK_FEATURE_INNER_WING_MM": float(LOCK_FEATURE_INNER_WING_MM),
        "POLY_COLLAPSE_MIN_BEND_DEG": float(POLY_COLLAPSE_MIN_BEND_DEG),
        "ENFORCE_OPEN_SYMMETRY": bool(ENFORCE_OPEN_SYMMETRY),
        "OPEN_SCALE_DEFAULT_X": float(OPEN_SCALE_DEFAULT_X),
        "OPEN_SCALE_DEFAULT_Y": float(OPEN_SCALE_DEFAULT_Y),
        "FEM_Y_TARGET_OFFSET_MM": float(FEM_Y_TARGET_OFFSET_MM),
        "FEM_MESH_H_MM": float(FEM_MESH_H_MM),
        "FEM_SECTION_DEPTH_MM": float(FEM_SECTION_DEPTH_MM),
        "FEM_E_MPA": float(FEM_E_MPA),
        "FEM_ENABLE_CONTACT": bool(FEM_ENABLE_CONTACT),
        "FEM_ELEMENT_TYPE": str(FEM_ELEMENT_TYPE),
        "CLOSING_MODEL": str(CLOSING_MODEL),
        "BEAM_TARGET_GAP_MM": float(BEAM_TARGET_GAP_MM),
        "BEAM_LIFT_GAIN": float(BEAM_LIFT_GAIN),
        "QUERSCHNITT_STEP_MM": float(QUERSCHNITT_STEP_MM),
        "QUERSCHNITT_SIDES": int(QUERSCHNITT_SIDES),
        "QUERSCHNITT_SIDE_MODE": str(QUERSCHNITT_SIDE_MODE),
        "MOSSGUMMI_EXTRA_FIXPOINT_COUNT": int(MOSSGUMMI_EXTRA_FIXPOINT_COUNT),
        "MOSSGUMMI_EXTRA_FIXPOINT_OFFSET_MM": float(MOSSGUMMI_EXTRA_FIXPOINT_OFFSET_MM),
        "MOSSGUMMI_EXTRA_START_MM": float(MOSSGUMMI_EXTRA_START_MM),
        "FIXPOINT_OFFSET_Y_MM": float(FIXPOINT_OFFSET_Y_MM),
        "FIXPOINT_OFFSET_X_MM": float(FIXPOINT_OFFSET_X_MM),
    }


def _apply_runtime_parameters_snapshot(params: dict | None) -> None:
    if not isinstance(params, dict):
        return
    global POLY_OUTSIDE_CLEARANCE_DEFAULT_MM, POLY_OUTSIDE_CLEARANCE_TOP_MM
    global POLY_OUTSIDE_CLEARANCE_BOTTOM_MM, POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM
    global POLY_OUTSIDE_CLEARANCE_MID_MM, POLY_OUTSIDE_CLEARANCE_MID_TOP_MM
    global POLY_AXIS_END_GAP_MM, POLY_MIN_EDGE_LEN_MM, POLY_MAX_INSIDE_CUT_AREA_MM2
    global LOCK_FEATURE_TOTAL_LEN_MM, LOCK_FEATURE_CENTER_GAP_MM, LOCK_FEATURE_INNER_WING_MM
    global POLY_COLLAPSE_MIN_BEND_DEG, ENFORCE_OPEN_SYMMETRY
    global OPEN_SCALE_DEFAULT_X, OPEN_SCALE_DEFAULT_Y
    global FEM_Y_TARGET_OFFSET_MM
    global FEM_MESH_H_MM, FEM_SECTION_DEPTH_MM, FEM_E_MPA, FEM_ENABLE_CONTACT, FEM_ELEMENT_TYPE
    global CLOSING_MODEL, BEAM_TARGET_GAP_MM, BEAM_LIFT_GAIN
    global QUERSCHNITT_STEP_MM, QUERSCHNITT_SIDES, QUERSCHNITT_SIDE_MODE
    global MOSSGUMMI_EXTRA_FIXPOINT_COUNT, MOSSGUMMI_EXTRA_FIXPOINT_OFFSET_MM, MOSSGUMMI_EXTRA_START_MM
    global FIXPOINT_OFFSET_Y_MM, FIXPOINT_OFFSET_X_MM

    def f(name: str, cur: float) -> float:
        try:
            return float(params.get(name, cur))
        except Exception:
            return float(cur)

    POLY_OUTSIDE_CLEARANCE_DEFAULT_MM = f("POLY_OUTSIDE_CLEARANCE_DEFAULT_MM", POLY_OUTSIDE_CLEARANCE_DEFAULT_MM)
    POLY_OUTSIDE_CLEARANCE_TOP_MM = f("POLY_OUTSIDE_CLEARANCE_TOP_MM", POLY_OUTSIDE_CLEARANCE_TOP_MM)
    POLY_OUTSIDE_CLEARANCE_BOTTOM_MM = f("POLY_OUTSIDE_CLEARANCE_BOTTOM_MM", POLY_OUTSIDE_CLEARANCE_BOTTOM_MM)
    POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM = f("POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM", POLY_OUTSIDE_CLEARANCE_MID_BOTTOM_MM)
    POLY_OUTSIDE_CLEARANCE_MID_MM = f("POLY_OUTSIDE_CLEARANCE_MID_MM", POLY_OUTSIDE_CLEARANCE_MID_MM)
    POLY_OUTSIDE_CLEARANCE_MID_TOP_MM = f("POLY_OUTSIDE_CLEARANCE_MID_TOP_MM", POLY_OUTSIDE_CLEARANCE_MID_TOP_MM)
    POLY_AXIS_END_GAP_MM = f("POLY_AXIS_END_GAP_MM", POLY_AXIS_END_GAP_MM)
    POLY_MIN_EDGE_LEN_MM = f("POLY_MIN_EDGE_LEN_MM", POLY_MIN_EDGE_LEN_MM)
    POLY_MAX_INSIDE_CUT_AREA_MM2 = f("POLY_MAX_INSIDE_CUT_AREA_MM2", POLY_MAX_INSIDE_CUT_AREA_MM2)
    LOCK_FEATURE_TOTAL_LEN_MM = f("LOCK_FEATURE_TOTAL_LEN_MM", LOCK_FEATURE_TOTAL_LEN_MM)
    LOCK_FEATURE_CENTER_GAP_MM = f("LOCK_FEATURE_CENTER_GAP_MM", LOCK_FEATURE_CENTER_GAP_MM)
    LOCK_FEATURE_INNER_WING_MM = f("LOCK_FEATURE_INNER_WING_MM", LOCK_FEATURE_INNER_WING_MM)
    POLY_COLLAPSE_MIN_BEND_DEG = f("POLY_COLLAPSE_MIN_BEND_DEG", POLY_COLLAPSE_MIN_BEND_DEG)
    OPEN_SCALE_DEFAULT_X = f("OPEN_SCALE_DEFAULT_X", OPEN_SCALE_DEFAULT_X)
    OPEN_SCALE_DEFAULT_Y = f("OPEN_SCALE_DEFAULT_Y", OPEN_SCALE_DEFAULT_Y)
    FEM_Y_TARGET_OFFSET_MM = f("FEM_Y_TARGET_OFFSET_MM", FEM_Y_TARGET_OFFSET_MM)
    FEM_MESH_H_MM = f("FEM_MESH_H_MM", FEM_MESH_H_MM)
    FEM_SECTION_DEPTH_MM = f("FEM_SECTION_DEPTH_MM", FEM_SECTION_DEPTH_MM)
    FEM_E_MPA = f("FEM_E_MPA", FEM_E_MPA)
    FEM_ENABLE_CONTACT = bool(params.get("FEM_ENABLE_CONTACT", FEM_ENABLE_CONTACT))
    fem_type = str(params.get("FEM_ELEMENT_TYPE", FEM_ELEMENT_TYPE) or "").strip().upper()
    if fem_type in ("CPS3", "S4R"):
        FEM_ELEMENT_TYPE = fem_type
    model = str(params.get("CLOSING_MODEL", CLOSING_MODEL) or "").strip().lower()
    if model in ("fem", "beam"):
        CLOSING_MODEL = model
        if closing_model_var is not None:
            closing_model_var.set("Balkenmodell" if model == "beam" else "FEM Fläche")
    BEAM_TARGET_GAP_MM = f("BEAM_TARGET_GAP_MM", BEAM_TARGET_GAP_MM)
    BEAM_LIFT_GAIN = f("BEAM_LIFT_GAIN", BEAM_LIFT_GAIN)
    QUERSCHNITT_STEP_MM = f("QUERSCHNITT_STEP_MM", QUERSCHNITT_STEP_MM)
    try:
        QUERSCHNITT_SIDES = max(0, int(round(float(params.get("QUERSCHNITT_SIDES", QUERSCHNITT_SIDES)))))
    except Exception:
        pass
    side_mode = str(params.get("QUERSCHNITT_SIDE_MODE", QUERSCHNITT_SIDE_MODE) or "").strip().lower()
    if side_mode in ("both", "plus", "minus"):
        QUERSCHNITT_SIDE_MODE = side_mode
    ENFORCE_OPEN_SYMMETRY = bool(params.get("ENFORCE_OPEN_SYMMETRY", ENFORCE_OPEN_SYMMETRY))
    try:
        MOSSGUMMI_EXTRA_FIXPOINT_COUNT = 1 if int(params.get("MOSSGUMMI_EXTRA_FIXPOINT_COUNT", MOSSGUMMI_EXTRA_FIXPOINT_COUNT)) <= 1 else 2
    except Exception:
        pass
    MOSSGUMMI_EXTRA_FIXPOINT_OFFSET_MM = f("MOSSGUMMI_EXTRA_FIXPOINT_OFFSET_MM", MOSSGUMMI_EXTRA_FIXPOINT_OFFSET_MM)
    MOSSGUMMI_EXTRA_START_MM = f("MOSSGUMMI_EXTRA_START_MM", MOSSGUMMI_EXTRA_START_MM)
    FIXPOINT_OFFSET_Y_MM = f("FIXPOINT_OFFSET_Y_MM", FIXPOINT_OFFSET_Y_MM)
    FIXPOINT_OFFSET_X_MM = f("FIXPOINT_OFFSET_X_MM", FIXPOINT_OFFSET_X_MM)


def _axis_to_json(axis_obj) -> dict | None:
    try:
        return {
            "p0": [float(axis_obj.p0[0]), float(axis_obj.p0[1])],
            "p1": [float(axis_obj.p1[0]), float(axis_obj.p1[1])],
        }
    except Exception:
        return None


def _axis_from_json(data: dict | None):
    if not isinstance(data, dict):
        return None
    try:
        return rp.Axis(np.asarray(data["p0"], dtype=float), np.asarray(data["p1"], dtype=float))
    except Exception:
        return None


def _workspace_state_snapshot(project_root: Path | None = None) -> dict[str, object] | None:
    if polygonfirst_state is None:
        return None
    st = polygonfirst_state
    base = project_root.resolve() if project_root is not None else None
    return {
        "frame_path": _json_safe_path(st.frame_path, base),
        "frame_pts": [(float(x), float(y)) for (x, y) in (st.frame_pts or [])],
        "axis_choice": st.axis_choice,
        "side_flag": st.side_flag,
        "axis": _axis_to_json(st.axis),
        "polygon_pts": [(float(x), float(y)) for (x, y) in (st.polygon_pts or [])],
        "reference_closed_polygon_pts": [(float(x), float(y)) for (x, y) in (st.reference_closed_polygon_pts or [])],
        "closed_polygon_pts": [(float(x), float(y)) for (x, y) in (st.closed_polygon_pts or [])],
        "open_pts": [(float(x), float(y)) for (x, y) in (st.open_pts or [])],
        "open_pts_axis_only": [(float(x), float(y)) for (x, y) in (st.open_pts_axis_only or [])],
        "laser_segment_index": st.laser_segment_index,
        "laser_position_mm": float(st.laser_position_mm),
        "laser_entries": [dict(item) for item in _state_laser_entries(st)],
        "mossgummi_segment_index": st.mossgummi_segment_index,
        "mossgummi_position_mm": float(st.mossgummi_position_mm),
        "mossgummi_entries": [dict(item) for item in _state_mossgummi_entries(st)],
        "klebegummi_start_mm": float(getattr(st, "klebegummi_start_mm", MOSSGUMMI_EXTRA_START_MM)),
        "scan_mossgummi_points": [(float(x), float(y)) for (x, y) in (st.scan_mossgummi_points or [])],
        "scan_kante_points": [(float(x), float(y)) for (x, y) in (st.scan_kante_points or [])],
        "montageart": _normalize_montageart(st.montageart),
        "collapse_min_bend_deg": st.collapse_min_bend_deg,
        "frame_aligned": _json_safe_path(st.frame_aligned, base),
        "open_dxf": _json_safe_path(st.open_dxf, base),
        "polygon_dxf": _json_safe_path(st.polygon_dxf, base),
        "open_overlay_png": _json_safe_path(st.open_overlay_png, base),
    }


def _copy_if_exists(src: Path | None, dst: Path) -> Path | None:
    if src is None:
        return None
    try:
        src = Path(src).expanduser()
        if not src.exists() or not src.is_file():
            return None
        try:
            if src.resolve() == dst.expanduser().resolve():
                return dst
        except Exception:
            pass
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        return dst
    except Exception:
        return None


def _portable_sidecar_rel(raw_path: str | Path) -> Path:
    p = Path(str(raw_path)).expanduser()
    if p.is_absolute() or any(part in ("..", "") for part in p.parts):
        return Path(p.name)
    return p


def _quote_obj_ref(path_text: str) -> str:
    return f'"{path_text}"' if any(ch.isspace() for ch in path_text) else path_text


def _copy_mtl_with_textures(src_mtl: Path, dst_mtl: Path) -> tuple[Path | None, int]:
    try:
        if not src_mtl.exists() or not src_mtl.is_file():
            return None, 0
        dst_mtl.parent.mkdir(parents=True, exist_ok=True)
        lines = src_mtl.read_text(encoding="utf-8", errors="ignore").splitlines(keepends=True)
    except Exception:
        copied = _copy_if_exists(src_mtl, dst_mtl)
        return copied, 0

    texture_count = 0
    out_lines: list[str] = []
    texture_keys = {"map_kd", "map_ka", "map_ks", "map_bump", "bump", "disp", "decal", "map_d", "norm", "map_ns"}

    for line in lines:
        stripped = line.strip()
        newline = "\n" if line.endswith("\n") else ""
        try:
            parts = shlex.split(stripped, comments=False, posix=True) if stripped and not stripped.startswith("#") else []
        except Exception:
            parts = []

        if len(parts) >= 2 and parts[0].lower() in texture_keys:
            tex_raw = parts[-1]
            tex_src = Path(tex_raw).expanduser()
            if not tex_src.is_absolute():
                tex_src = (src_mtl.parent / tex_src).resolve()
            if tex_src.exists() and tex_src.is_file():
                tex_rel = _portable_sidecar_rel(tex_raw)
                if Path(tex_raw).expanduser().is_absolute():
                    tex_rel = Path(tex_src.name)
                tex_dst = dst_mtl.parent / tex_rel
                if _copy_if_exists(tex_src, tex_dst) is not None:
                    texture_count += 1
                    parts[-1] = tex_rel.as_posix()
                    out_lines.append(" ".join(_quote_obj_ref(part) for part in parts) + newline)
                    continue
        out_lines.append(line)

    try:
        dst_mtl.write_text("".join(out_lines), encoding="utf-8")
        return dst_mtl, texture_count
    except Exception:
        copied = _copy_if_exists(src_mtl, dst_mtl)
        return copied, texture_count


def _copy_obj_texture_sidecars(src_obj: Path, dst_obj: Path) -> dict[str, int]:
    stats = {"mtl": 0, "textures": 0}
    try:
        if src_obj.suffix.lower() != ".obj" or not src_obj.exists() or not dst_obj.exists():
            return stats
        lines = src_obj.read_text(encoding="utf-8", errors="ignore").splitlines(keepends=True)
    except Exception:
        return stats

    changed = False
    out_lines: list[str] = []
    for line in lines:
        stripped = line.strip()
        newline = "\n" if line.endswith("\n") else ""
        try:
            parts = shlex.split(stripped, comments=False, posix=True) if stripped else []
        except Exception:
            parts = []

        if len(parts) >= 2 and parts[0].lower() == "mtllib":
            copied_refs: list[str] = []
            for mtl_ref in parts[1:]:
                src_mtl = Path(mtl_ref).expanduser()
                if not src_mtl.is_absolute():
                    src_mtl = (src_obj.parent / src_mtl).resolve()
                if not src_mtl.exists():
                    copied_refs.append(mtl_ref)
                    continue
                mtl_rel = _portable_sidecar_rel(mtl_ref)
                if Path(mtl_ref).expanduser().is_absolute():
                    mtl_rel = Path(src_mtl.name)
                dst_mtl = dst_obj.parent / mtl_rel
                copied_mtl, texture_count = _copy_mtl_with_textures(src_mtl, dst_mtl)
                if copied_mtl is not None:
                    stats["mtl"] += 1
                    stats["textures"] += texture_count
                    copied_refs.append(mtl_rel.as_posix())
                    changed = True
                else:
                    copied_refs.append(mtl_ref)
            out_lines.append("mtllib " + " ".join(_quote_obj_ref(ref) for ref in copied_refs) + newline)
        else:
            out_lines.append(line)

    if changed:
        try:
            dst_obj.write_text("".join(out_lines), encoding="utf-8")
        except Exception:
            pass
    return stats


def _copy_current_sources_to_project(project_root: Path) -> dict[str, str]:
    copied: dict[str, str] = {}
    source_dir = project_root / "source"
    if selected_frame_path is not None:
        dst = _copy_if_exists(selected_frame_path, source_dir / Path(selected_frame_path).name)
        if dst is not None:
            copied["selected_frame_path"] = _json_safe_path(dst, project_root) or str(dst)

    if not current_input_is_querschnitt:
        return copied

    dxf, export_meta = _read_last_querschnitt_export()
    if isinstance(export_meta, dict):
        meta_copy = dict(export_meta)
        for key in ("source_mesh_path", "dxf_mean_path", "dxf_stack_path", "png_path"):
            raw = export_meta.get(key)
            if not raw:
                continue
            src = Path(str(raw)).expanduser()
            dst = _copy_if_exists(src, source_dir / src.name)
            if dst is not None:
                if key == "source_mesh_path" and src.suffix.lower() == ".obj":
                    sidecar_stats = _copy_obj_texture_sidecars(src, dst)
                    if sidecar_stats["mtl"] or sidecar_stats["textures"]:
                        append_log(
                            "ℹ️ OBJ-Begleitdateien kopiert: "
                            f"{sidecar_stats['mtl']} MTL, {sidecar_stats['textures']} Textur(en).\n"
                        )
                meta_copy[key] = _json_safe_path(dst, project_root)
        meta_path = source_dir / "last_querschnitt_export.json"
        meta_path.parent.mkdir(parents=True, exist_ok=True)
        meta_path.write_text(json.dumps(meta_copy, ensure_ascii=False, indent=2), encoding="utf-8")
        copied["last_querschnitt_export"] = _json_safe_path(meta_path, project_root) or str(meta_path)
    elif dxf is not None:
        dst = _copy_if_exists(dxf, source_dir / dxf.name)
        if dst is not None:
            copied["last_querschnitt_dxf"] = _json_safe_path(dst, project_root) or str(dst)
    return copied


def _path_exists(path: Path | None) -> bool:
    try:
        return bool(path is not None and Path(path).exists())
    except Exception:
        return False


def _find_project_file(project_root: Path, patterns: tuple[str, ...]) -> Path | None:
    for pattern in patterns:
        try:
            found = sorted(project_root.rglob(pattern), key=lambda p: p.stat().st_mtime, reverse=True)
        except Exception:
            found = []
        if found:
            return found[0]
    return None


def _frame_metrics_from_dxf(path: Path | None) -> dict[str, float] | None:
    if path is None:
        return None
    try:
        p = Path(path).expanduser()
        pts = _load_closed_contour_dxf(p) or roc.load_frame_main_polyline(p)
        if not pts:
            return None
        arr = np.asarray(pts, dtype=float)
        if arr.ndim != 2 or arr.shape[0] < 3:
            return None
        xmin = float(np.min(arr[:, 0]))
        xmax = float(np.max(arr[:, 0]))
        ymin = float(np.min(arr[:, 1]))
        ymax = float(np.max(arr[:, 1]))
        loop = _ensure_closed_loop([(float(x), float(y)) for x, y in arr[:, :2]])
        perim = 0.0
        for a, b in zip(loop, loop[1:]):
            perim += math.hypot(float(b[0]) - float(a[0]), float(b[1]) - float(a[1]))
        width = xmax - xmin
        height = ymax - ymin
        return {
            "breite_mm": float(width),
            "hoehe_mm": float(height),
            "seitenverhaeltnis": float(width / height) if abs(height) > 1e-9 else float("inf"),
            "umfang_mm": float(perim),
        }
    except Exception:
        return None


def _project_index_path(project_root: Path) -> Path:
    base = PERSIST_OUTPUT_ROOT if PERSIST_OUTPUT_ROOT else project_root.parent
    try:
        base = Path(base).expanduser().resolve()
        project_root_resolved = project_root.expanduser().resolve()
        if base == project_root_resolved:
            return project_root_resolved.parent / "projekte_index.json"
        if base in project_root_resolved.parents:
            return base / "projekte_index.json"
    except Exception:
        pass
    return project_root.parent / "projekte_index.json"


def _project_index_xlsx_path(project_root: Path) -> Path:
    return _project_index_path(project_root).with_suffix(".xlsx")


def _versioned_project_key(project_root: Path, project_name: str) -> str:
    try:
        path = project_root.expanduser().resolve()
    except Exception:
        path = project_root
    if re.fullmatch(r"Version_\d+", path.name):
        return str(path.parent)
    return str(path)


def _next_project_version_dir(project_root: Path) -> Path:
    base = project_root
    if re.fullmatch(r"Version_\d+", base.name):
        base = base.parent
    max_version = 1
    try:
        for child in base.iterdir():
            if not child.is_dir():
                continue
            m = re.fullmatch(r"Version_(\d+)", child.name)
            if m:
                max_version = max(max_version, int(m.group(1)))
    except Exception:
        pass
    return base / f"Version_{max_version + 1}"


def _build_project_index_entry(project_root: Path,
                               project_name: str,
                               source_refs: dict[str, str] | None = None) -> dict[str, object]:
    source_refs = source_refs or {}
    st = polygonfirst_state

    frame_path = st.frame_path if st is not None else selected_frame_path
    frame_aligned = st.frame_aligned if st is not None else None
    open_dxf = st.open_dxf if st is not None else last_open_dxf
    polygon_dxf = st.polygon_dxf if st is not None else None
    open_overlay_png = st.open_overlay_png if st is not None else last_open_overlay_png

    fertigung_txt = _find_project_file(project_root, ("Fertigung/*.txt",))
    abwicklung_pdf = _find_project_file(project_root, ("Fertigung/*_Abwicklung.pdf",))
    overlay_pdf = _find_project_file(project_root, ("Fertigung/*_1zu1.pdf",))
    fit_summary = _find_project_file(project_root, ("PNG/*_closed_fit_summary.json", "Fertigung/*_closed_fit_summary.json"))
    fem_frd = last_frd_path if _path_exists(last_frd_path) else _find_project_file(project_root, ("FEM/*.frd",))
    closed_dxf = last_closed_dxf if _path_exists(last_closed_dxf) else _find_project_file(project_root, ("DXF/closed/*_geschlossen.dxf",))
    frame_metrics = _frame_metrics_from_dxf(frame_aligned if _path_exists(frame_aligned) else frame_path) or {}

    checks = {
        "projekt_json": _path_exists(project_root / "projekt.json"),
        "workspace_state": _path_exists(project_root / "state" / "workspace_state.json"),
        "runtime_parameters": _path_exists(project_root / "state" / "runtime_parameters.json"),
        "rahmen_oder_querschnitt": _path_exists(frame_path) or bool(source_refs.get("selected_frame_path") or source_refs.get("last_querschnitt_export") or source_refs.get("last_querschnitt_dxf")),
        "frame_aligned_dxf": _path_exists(frame_aligned),
        "offenes_schloss_dxf": _path_exists(open_dxf),
        "polygon_closed_dxf": _path_exists(polygon_dxf),
        "open_overlay_png": _path_exists(open_overlay_png),
        "fem_frd": _path_exists(fem_frd),
        "geschlossen_dxf": _path_exists(closed_dxf),
        "fertigungs_txt": _path_exists(fertigung_txt),
        "abwicklung_pdf": _path_exists(abwicklung_pdf),
        "overlay_1zu1_pdf": _path_exists(overlay_pdf),
        "fit_analyse_summary": _path_exists(fit_summary),
    }

    rel = lambda p: _json_safe_path(p, project_root) if p is not None else None
    return {
        "name": project_name,
        "project_key": _versioned_project_key(project_root, project_name),
        "path": str(project_root),
        "projekt_json": str(project_root / "projekt.json"),
        "vollstaendig": all(bool(v) for v in checks.values()),
        "rahmen": frame_metrics,
        "checkboxes": checks,
        "dateien": {
            "rahmen": rel(frame_path),
            "frame_aligned": rel(frame_aligned),
            "offenes_schloss": rel(open_dxf),
            "polygon_closed": rel(polygon_dxf),
            "open_overlay": rel(open_overlay_png),
            "fem_frd": rel(fem_frd),
            "geschlossen_dxf": rel(closed_dxf),
            "fertigungs_txt": rel(fertigung_txt),
            "abwicklung_pdf": rel(abwicklung_pdf),
            "overlay_1zu1_pdf": rel(overlay_pdf),
            "fit_summary": rel(fit_summary),
        },
    }


def _write_projects_index_xlsx(data: dict[str, object], xlsx_path: Path) -> Path | None:
    try:
        from openpyxl import Workbook
        from openpyxl.styles import Font, PatternFill
        from openpyxl.utils import get_column_letter
    except Exception as e:
        append_log(f"⚠️ Excel-Projektindex übersprungen (openpyxl fehlt): {e}\n")
        return None

    projects = data.get("projects") if isinstance(data, dict) else []
    if not isinstance(projects, list):
        projects = []

    metric_columns = [
        ("rahmenbreite_mm", "breite_mm"),
        ("rahmenhoehe_mm", "hoehe_mm"),
        ("rahmen_seitenverhaeltnis", "seitenverhaeltnis"),
        ("rahmenumfang_mm", "umfang_mm"),
    ]
    headers = [
        "Name",
        "Vollständig",
        "Projektordner",
        "Rahmenbreite mm",
        "Rahmenhöhe mm",
        "Rahmen-Seitenverhältnis",
        "Rahmenumfang mm",
        "FGM geschlossenes Schloss",
    ]

    wb = Workbook()
    ws = wb.active
    ws.title = "Projekte"
    ws.append(headers)

    for entry in projects:
        if not isinstance(entry, dict):
            continue
        row = [
            entry.get("name", ""),
            "✓" if bool(entry.get("vollstaendig")) else "",
            entry.get("path", ""),
        ]
        metrics = entry.get("rahmen") if isinstance(entry.get("rahmen"), dict) else {}
        row.extend(metrics.get(key, "") for _header_key, key in metric_columns)
        checks = entry.get("checkboxes") if isinstance(entry.get("checkboxes"), dict) else {}
        row.append("✓" if bool(checks.get("geschlossen_dxf")) else "")
        ws.append(row)

    header_fill = PatternFill("solid", fgColor="D9EAF7")
    for cell in ws[1]:
        cell.font = Font(bold=True)
        cell.fill = header_fill
    ws.freeze_panes = "A2"
    ws.auto_filter.ref = ws.dimensions

    for col_idx, header in enumerate(headers, start=1):
        letter = get_column_letter(col_idx)
        max_len = len(str(header))
        for cell in ws[letter]:
            max_len = max(max_len, len(str(cell.value)) if cell.value is not None else 0)
        ws.column_dimensions[letter].width = min(max(max_len + 2, 12), 48)

    xlsx_path.parent.mkdir(parents=True, exist_ok=True)
    wb.save(xlsx_path)
    return xlsx_path


def _update_projects_index(project_root: Path,
                           project_name: str,
                           source_refs: dict[str, str] | None = None) -> Path | None:
    index_path = _project_index_path(project_root)
    try:
        data = json.loads(index_path.read_text(encoding="utf-8")) if index_path.exists() else {}
    except Exception:
        data = {}
    if not isinstance(data, dict):
        data = {}
    projects = data.get("projects")
    if not isinstance(projects, list):
        projects = []

    entry = _build_project_index_entry(project_root, project_name, source_refs)
    project_path = str(project_root.resolve())
    project_key = str(entry.get("project_key") or project_path)
    replaced = False
    for i, old in enumerate(projects):
        if not isinstance(old, dict):
            continue
        old_key = str(old.get("project_key") or old.get("path") or "")
        if old_key == project_key:
            projects[i] = entry
            replaced = True
            break
    if not replaced:
        projects.append(entry)
    projects.sort(key=lambda item: str(item.get("name", "")).lower() if isinstance(item, dict) else "")

    data = {
        "format": "polygonfirst_projects_index",
        "version": 1,
        "projects": projects,
    }
    index_path.parent.mkdir(parents=True, exist_ok=True)
    index_path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    _write_projects_index_xlsx(data, _project_index_xlsx_path(project_root))
    return index_path


def _resolve_index_file_path(entry: dict, *keys: str) -> Path | None:
    files = entry.get("dateien") if isinstance(entry.get("dateien"), dict) else {}
    project_path = Path(str(entry.get("path") or "")).expanduser()
    for key in keys:
        raw = files.get(key) if isinstance(files, dict) else None
        if not raw:
            continue
        p = Path(str(raw)).expanduser()
        if not p.is_absolute():
            p = project_path / p
        if p.exists():
            return p
    return None


def _load_projects_index_for_compare() -> tuple[Path | None, list[dict]]:
    candidates = []
    try:
        candidates.append(_project_index_path(Path(OUTPUT_ROOT)))
    except Exception:
        pass
    try:
        candidates.append(Path(PERSIST_OUTPUT_ROOT) / "projekte_index.json")
    except Exception:
        pass
    try:
        candidates.append(Path(OUTPUT_ROOT).parent / "projekte_index.json")
    except Exception:
        pass

    seen: set[str] = set()
    for path in candidates:
        try:
            p = Path(path).expanduser().resolve()
        except Exception:
            continue
        if str(p) in seen:
            continue
        seen.add(str(p))
        if not p.exists():
            continue
        try:
            data = json.loads(p.read_text(encoding="utf-8"))
        except Exception:
            continue
        projects = data.get("projects") if isinstance(data, dict) else None
        if isinstance(projects, list):
            return p, [x for x in projects if isinstance(x, dict)]
    return None, []


def _load_txt_rahmen_fem_export_projects_for_compare() -> list[dict]:
    index_path = TXT_RAHMEN_FEM_EXPORT_ROOT / "paar_export_index.json"
    if not index_path.exists():
        return []
    try:
        data = json.loads(index_path.read_text(encoding="utf-8"))
    except Exception:
        return []
    projects_raw = data.get("projects") if isinstance(data, dict) else None
    if not isinstance(projects_raw, list):
        return []

    projects: list[dict] = []
    for item in projects_raw:
        if not isinstance(item, dict):
            continue
        project_path = Path(str(item.get("path") or "")).expanduser()
        if not project_path.exists():
            continue
        files = item.get("dateien") if isinstance(item.get("dateien"), dict) else {}
        frame_raw = files.get("frame_aligned") or files.get("rahmen")
        closed_raw = files.get("geschlossen_dxf")
        if not frame_raw or not closed_raw:
            continue
        frame_path = Path(str(frame_raw)).expanduser()
        closed_path = Path(str(closed_raw)).expanduser()
        if not frame_path.is_absolute():
            frame_path = project_path / frame_path
        if not closed_path.is_absolute():
            closed_path = project_path / closed_path
        if not frame_path.exists() or not closed_path.exists():
            continue
        metrics = item.get("rahmen") if isinstance(item.get("rahmen"), dict) else None
        if not metrics or "breite_mm" not in metrics or "hoehe_mm" not in metrics:
            metrics = _frame_metrics_from_dxf(frame_path)
        if not metrics:
            continue
        entry = dict(item)
        entry["name"] = str(item.get("name") or project_path.name)
        entry["path"] = str(project_path)
        entry["rahmen"] = metrics
        entry["source"] = "txt_rahmen_fem_export"
        entry["dateien"] = dict(files)
        projects.append(entry)
    return projects


def _write_auto_frame_compare_png(out_png: Path,
                                  ref_metrics: dict[str, float],
                                  rows: list[dict]) -> Path | None:
    if not MATPLOTLIB_AVAILABLE or not rows:
        return None
    try:
        top = rows[:5]
        fig_h = max(3.2, 1.2 + 0.55 * len(top))
        fig, ax = plt.subplots(figsize=(11.5, fig_h))
        ax.axis("off")
        cell_text = []
        for r in top:
            cell_text.append([
                str(r.get("name", "")),
                str(r.get("bewertung", "")),
                f"{float(r.get('breite_mm', 0.0)):.1f}",
                f"{float(r.get('hoehe_mm', 0.0)):.1f}",
                f"{float(r.get('delta_breite_mm', 0.0)):+.1f}",
                f"{float(r.get('delta_hoehe_mm', 0.0)):+.1f}",
                f"{float(r.get('max_abstand_mm', 0.0)):.1f}",
                f"{float(r.get('spaltflaeche_mm2', 0.0)):.0f}",
                "ja" if r.get("geschlossen_dxf") else "nein",
                "ja" if r.get("fit_summary") else "nein",
            ])
        table = ax.table(
            cellText=cell_text,
            colLabels=["Projekt", "Bewertung", "Breite", "Höhe", "Δ Breite", "Δ Höhe", "Max Abstand", "Spaltfläche", "Schloss", "Fit"],
            cellLoc="center",
            loc="center",
        )
        table.auto_set_font_size(False)
        table.set_fontsize(8)
        table.scale(1.0, 1.22)
        try:
            for (row, _col), cell in table.get_celld().items():
                if row == 0:
                    cell.set_facecolor("#d9eaf7")
                    cell.set_text_props(weight="bold")
        except Exception:
            pass
        fig.suptitle(
            "Automatischer Rahmen-/Schlossvergleich\n"
            f"Neuer Rahmen: {ref_metrics['breite_mm']:.1f} x {ref_metrics['hoehe_mm']:.1f} mm",
            fontsize=11,
            y=0.98,
        )
        fig.tight_layout()
        out_png.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(out_png, dpi=220)
        plt.close(fig)
        return out_png
    except Exception:
        return None


def _bbox_center(pts: list[tuple[float, float]]) -> tuple[float, float]:
    xs = [float(x) for x, _y in pts]
    ys = [float(y) for _x, y in pts]
    return 0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys))


def _translate_pts(pts: list[tuple[float, float]], dx: float, dy: float) -> list[tuple[float, float]]:
    return [(float(x) + dx, float(y) + dy) for x, y in pts]


def _normalize_frame_points_for_selected_compare(
    pts: list[tuple[float, float]] | None,
) -> list[tuple[float, float]] | None:
    if not pts:
        return None
    try:
        arr = np.asarray(pts, dtype=float)
        if arr.ndim != 2 or arr.shape[0] < 3:
            return None
        axis_choice = preselected_axis if preselected_axis in ("vertical", "horizontal") else "vertical"
        side_flag = preselected_side if preselected_side in ("u", "o") else "u"
        ring, _axis_choice, side_flag = rp.normalize_to_vertical_axis(arr, axis_choice, side_flag)
        if side_flag == "o":
            if hasattr(rp, "_rotate_points_about_center"):
                ring = rp._rotate_points_about_center(ring, 180.0)
            else:
                c = np.mean(np.asarray(ring, dtype=float), axis=0)
                ring = (np.asarray(ring, dtype=float) - c) * -1.0 + c
        return _points_to_list(ring)
    except Exception:
        return [(float(x), float(y)) for x, y in pts]


def _frame_metrics_from_points(pts: list[tuple[float, float]] | None) -> dict[str, float] | None:
    try:
        arr = np.asarray(pts or [], dtype=float)
        if arr.ndim != 2 or arr.shape[0] < 3:
            return None
        xmin = float(np.min(arr[:, 0]))
        xmax = float(np.max(arr[:, 0]))
        ymin = float(np.min(arr[:, 1]))
        ymax = float(np.max(arr[:, 1]))
        loop = _ensure_closed_loop([(float(x), float(y)) for x, y in arr[:, :2]])
        perim = 0.0
        for a, b in zip(loop, loop[1:]):
            perim += math.hypot(float(b[0]) - float(a[0]), float(b[1]) - float(a[1]))
        width = xmax - xmin
        height = ymax - ymin
        return {
            "breite_mm": float(width),
            "hoehe_mm": float(height),
            "seitenverhaeltnis": float(width / height) if abs(height) > 1e-9 else float("inf"),
            "umfang_mm": float(perim),
        }
    except Exception:
        return None


def _frame_gap_metrics(
    ref_pts: list[tuple[float, float]] | None,
    cmp_pts_aligned: list[tuple[float, float]] | None,
    step_mm: float = FRAME_COMPARE_SAMPLE_STEP_MM,
) -> dict[str, float] | None:
    """Misst den lokalen Spalt vom Referenzrahmen zum ausgerichteten Vergleichsrahmen."""
    if not ref_pts or not cmp_pts_aligned:
        return None
    ref_loop = _ensure_closed_loop(_normalize_polyline_points(ref_pts, close=False))
    cmp_loop = _ensure_closed_loop(_normalize_polyline_points(cmp_pts_aligned, close=False))
    if len(ref_loop) < 4 or len(cmp_loop) < 4:
        return None

    _pts, _cum, _seg_lens, total = _polyline_length_profile(ref_loop, close=True)
    if total <= 1e-9:
        return None
    step = max(0.5, float(step_mm))
    sample_count = max(8, int(math.ceil(total / step)))
    distances: list[float] = []
    for i in range(sample_count):
        sampled = _sample_polyline_at_s(ref_loop, i * total / sample_count, close=True)
        if sampled is None:
            continue
        p = sampled.get("anchor")
        if p is None:
            continue
        _q, d = _nearest_point_on_polyline(p, cmp_loop)
        if math.isfinite(float(d)):
            distances.append(float(d))
    if not distances:
        return None

    symdiff_area = abs(abs(_polygon_area(ref_loop)) - abs(_polygon_area(cmp_loop)))
    if SHAPELY_AVAILABLE:
        try:
            p_ref = ShapelyPolygon(ref_loop)
            p_cmp = ShapelyPolygon(cmp_loop)
            if p_ref.is_valid and p_cmp.is_valid:
                symdiff_area = float(p_ref.symmetric_difference(p_cmp).area)
        except Exception:
            pass

    arr = np.asarray(distances, dtype=float)
    return {
        "sample_step_mm": float(step),
        "sample_count": int(len(distances)),
        "max_abstand_mm": float(np.max(arr)),
        "mittel_abstand_mm": float(np.mean(arr)),
        "p95_abstand_mm": float(np.percentile(arr, 95)),
        "spaltflaeche_mm2": float(symdiff_area),
    }


def _load_compare_contour(path: str | Path | None) -> list[tuple[float, float]] | None:
    if not path:
        return None
    p = Path(path).expanduser()
    if not p.exists():
        return None
    return _load_closed_contour_dxf(p)


def _load_compare_frame_contour(path: str | Path | None) -> list[tuple[float, float]] | None:
    if not path:
        return None
    p = Path(path).expanduser()
    if not p.exists():
        return None
    return _load_closed_contour_dxf(p) or roc.load_frame_main_polyline(p)


def _axis_value_for_compare(pts: list[tuple[float, float]]) -> float:
    return float(roc.estimate_vertical_symmetry_axis_x(pts))


def _side_value_for_compare(pts: list[tuple[float, float]]) -> float:
    ys = [float(y) for _x, y in pts]
    return min(ys)


def _alignment_delta_to_reference(
    ref_pts: list[tuple[float, float]],
    cmp_pts: list[tuple[float, float]],
) -> tuple[float, float]:
    ref_axis = _axis_value_for_compare(ref_pts)
    cmp_axis = _axis_value_for_compare(cmp_pts)
    ref_side = _side_value_for_compare(ref_pts)
    cmp_side = _side_value_for_compare(cmp_pts)
    return ref_axis - cmp_axis, ref_side - cmp_side


def _aligned_match_geometry(
    ref_path: Path,
    row: dict,
) -> tuple[
    list[tuple[float, float]] | None,
    list[tuple[float, float]] | None,
    list[tuple[float, float]] | None,
    list[tuple[float, float]] | None,
]:
    ref_pts_raw = _load_compare_frame_contour(ref_path)
    ref_pts = _normalize_frame_points_for_selected_compare(ref_pts_raw) or ref_pts_raw
    cmp_pts = _load_compare_frame_contour(row.get("frame"))
    if not ref_pts or not cmp_pts:
        return ref_pts, None, None, None
    dx, dy = _alignment_delta_to_reference(ref_pts, cmp_pts)
    cmp_aligned = _translate_pts(cmp_pts, dx, dy)
    open_pts = _load_compare_contour(row.get("offenes_schloss"))
    closed_pts = _load_compare_contour(row.get("geschlossen_dxf"))
    open_aligned = _translate_pts(open_pts, dx, dy) if open_pts else None
    closed_aligned = _translate_pts(closed_pts, dx, dy) if closed_pts else None
    return ref_pts, cmp_aligned, open_aligned, closed_aligned


def _render_frame_match_preview(
    out_png: Path,
    ref_path: Path,
    row: dict,
    ref_metrics: dict[str, float],
) -> Path | None:
    if not MATPLOTLIB_AVAILABLE:
        return None
    ref_pts, cmp_aligned, open_aligned, closed_aligned = _aligned_match_geometry(ref_path, row)
    if not ref_pts:
        return None
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(6.2, 4.8), dpi=150)
    ax.plot([p[0] for p in _ensure_closed_loop(ref_pts)], [p[1] for p in _ensure_closed_loop(ref_pts)], color="black", linewidth=1.0, label="geladener Rahmen")
    if open_aligned:
        ax.plot([p[0] for p in open_aligned], [p[1] for p in open_aligned], color="#1f77b4", linewidth=0.9, linestyle="--", label="Schloss offen")
    if closed_aligned:
        loop = _ensure_closed_loop(closed_aligned)
        ax.plot([p[0] for p in loop], [p[1] for p in loop], color="#d62728", linewidth=0.9, label="Schloss geschlossen")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linestyle=":", linewidth=0.4)
    ax.legend(fontsize=8)
    ax.set_title(
        f"Geladener Rahmen + Treffer-Schloss: {row.get('name', '')} | {row.get('bewertung', '')}\n"
        f"ΔB={float(row.get('delta_breite_mm', 0.0)):+.1f} mm, "
        f"ΔH={float(row.get('delta_hoehe_mm', 0.0)):+.1f} mm, "
        f"Max={float(row.get('max_abstand_mm', 0.0)):.1f} mm, "
        f"A={float(row.get('spaltflaeche_mm2', 0.0)):.0f} mm²"
    )
    ax.text(
        0.01,
        0.01,
        f"Neu: {float(ref_metrics.get('breite_mm', 0.0)):.1f} x {float(ref_metrics.get('hoehe_mm', 0.0)):.1f} mm\n"
        f"Treffer: {float(row.get('breite_mm', 0.0)):.1f} x {float(row.get('hoehe_mm', 0.0)):.1f} mm",
        transform=ax.transAxes,
        ha="left",
        va="bottom",
        fontsize=8,
        bbox={"facecolor": "white", "edgecolor": "#888888", "alpha": 0.85, "pad": 3},
    )
    fig.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)
    return out_png


def _render_lock_match_preview(out_png: Path, ref_path: Path, row: dict) -> Path | None:
    if not MATPLOTLIB_AVAILABLE:
        return None
    frame_pts = _load_compare_frame_contour(row.get("frame"))
    open_pts = _load_compare_contour(row.get("offenes_schloss"))
    closed_pts = _load_compare_contour(row.get("geschlossen_dxf"))
    if not frame_pts and not open_pts and not closed_pts:
        return None
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(6.2, 4.8), dpi=150)
    if frame_pts:
        loop = _ensure_closed_loop(frame_pts)
        ax.plot([p[0] for p in loop], [p[1] for p in loop], color="black", linewidth=0.9, label="Vergleichsrahmen")
    if open_pts:
        ax.plot([p[0] for p in open_pts], [p[1] for p in open_pts], color="#1f77b4", linewidth=0.9, linestyle="--", label="Schloss offen")
    if closed_pts:
        loop = _ensure_closed_loop(closed_pts)
        ax.plot([p[0] for p in loop], [p[1] for p in loop], color="#d62728", linewidth=0.9, label="Schloss geschlossen")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linestyle=":", linewidth=0.4)
    ax.legend(fontsize=8)
    ax.set_title(f"Vergleichsrahmen + eigenes Schloss: {row.get('name', '')}")
    fig.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)
    return out_png


def _set_label_image(label: tk.Label, png: Path | None, max_size: tuple[int, int] = (560, 360)):
    if png is None or not png.exists() or not PIL_AVAILABLE:
        label.configure(image="", text="Keine Vorschau")
        label.image = None
        return
    try:
        img = Image.open(png)
        img.thumbnail(max_size, Image.LANCZOS)
        tk_img = ImageTk.PhotoImage(img)
        label.configure(image=tk_img, text="")
        label.image = tk_img
    except Exception:
        label.configure(image="", text="Vorschau konnte nicht geladen werden")
        label.image = None


def _show_frame_compare_dialog(ref_path: Path, ref_metrics: dict[str, float], rows: list[dict]):
    if root is None or not rows:
        return
    dialog = tk.Toplevel(root)
    dialog.title("Rahmenvergleich")
    dialog.geometry("1180x760")
    dialog.minsize(980, 620)
    dialog.grid_rowconfigure(1, weight=1)
    dialog.grid_columnconfigure(0, weight=0)
    dialog.grid_columnconfigure(1, weight=1)

    header = tk.Label(
        dialog,
        text=(
            f"Neuer Rahmen: {float(ref_metrics.get('breite_mm', 0.0)):.1f} x "
            f"{float(ref_metrics.get('hoehe_mm', 0.0)):.1f} mm   "
            f"Gut = Breite/Höhe max. 7 mm und lokaler Rahmenabstand max. {FRAME_COMPARE_MAX_GAP_GOOD_MM:.0f} mm"
        ),
        anchor="w",
        font=("Helvetica", 10, "bold"),
    )
    header.grid(row=0, column=0, columnspan=2, sticky="ew", padx=10, pady=(10, 6))

    left = tk.Frame(dialog)
    left.grid(row=1, column=0, sticky="nsw", padx=(10, 6), pady=6)
    right = tk.Frame(dialog)
    right.grid(row=1, column=1, sticky="nsew", padx=(6, 10), pady=6)
    right.grid_rowconfigure(0, weight=1)
    right.grid_rowconfigure(1, weight=1)
    right.grid_columnconfigure(0, weight=1)

    only_good_var = tk.BooleanVar(value=True)
    tk.Checkbutton(left, text="Nur gute Treffer", variable=only_good_var).pack(anchor="w", pady=(0, 6))

    listbox = tk.Listbox(left, width=78, height=26, exportselection=False, font=("Menlo", 10))
    scrollbar = tk.Scrollbar(left, command=listbox.yview)
    listbox.configure(yscrollcommand=scrollbar.set)
    listbox.pack(side="left", fill="y", expand=False)
    scrollbar.pack(side="left", fill="y")

    frame_box = tk.LabelFrame(right, text="Geladener Rahmen + offenes/geschlossenes Treffer-Schloss")
    frame_box.grid(row=0, column=0, sticky="nsew", pady=(0, 6))
    lock_box = tk.LabelFrame(right, text="Vergleichsrahmen + offenes/geschlossenes Schloss")
    lock_box.grid(row=1, column=0, sticky="nsew", pady=(6, 0))
    frame_label = tk.Label(frame_box, anchor="center")
    frame_label.pack(fill="both", expand=True, padx=6, pady=6)
    lock_label = tk.Label(lock_box, anchor="center")
    lock_label.pack(fill="both", expand=True, padx=6, pady=6)

    state = {"visible": [], "selected": 0}
    preview_dir = Path(OUTPUT_ROOT) / "rahmenvergleich" / "preview"

    def visible_rows() -> list[dict]:
        if only_good_var.get():
            good = [r for r in rows if r.get("bewertung") == "gut"]
            return good if good else rows[:10]
        return rows

    def fill_list(selected_idx: int = 0):
        state["visible"] = visible_rows()
        listbox.delete(0, "end")
        for r in state["visible"]:
            text = (
                f"{str(r.get('bewertung', '')).upper():6} "
                f"{str(r.get('name', ''))[:18]:18} "
                f"ΔB={float(r.get('delta_breite_mm', 0.0)):+5.1f} "
                f"ΔH={float(r.get('delta_hoehe_mm', 0.0)):+5.1f} "
                f"Max={float(r.get('max_abstand_mm', 0.0)):4.1f} "
                f"A={float(r.get('spaltflaeche_mm2', 0.0)):7.0f} "
                f"{'Schloss' if r.get('geschlossen_dxf') else '-'}"
            )
            listbox.insert("end", text)
        if state["visible"]:
            selected_idx = max(0, min(selected_idx, len(state["visible"]) - 1))
            listbox.selection_set(selected_idx)
            listbox.see(selected_idx)
            show_selected(selected_idx)

    def show_selected(idx: int | None = None):
        if idx is None:
            sel = listbox.curselection()
            if not sel:
                return
            idx = int(sel[0])
        if not state["visible"]:
            return
        idx = max(0, min(int(idx), len(state["visible"]) - 1))
        state["selected"] = idx
        row = state["visible"][idx]
        safe_name = re.sub(r"[^A-Za-z0-9_.-]+", "_", str(row.get("name", "match")))
        frame_png_path = preview_dir / f"{safe_name}_frame.png"
        lock_png_path = preview_dir / f"{safe_name}_lock.png"
        frame_png = frame_png_path if frame_png_path.exists() else _render_frame_match_preview(frame_png_path, ref_path, row, ref_metrics)
        lock_png = lock_png_path if lock_png_path.exists() else _render_lock_match_preview(lock_png_path, ref_path, row)
        _set_label_image(frame_label, frame_png)
        _set_label_image(lock_label, lock_png)

    def step(delta: int):
        if not state["visible"]:
            return
        idx = (state["selected"] + delta) % len(state["visible"])
        listbox.selection_clear(0, "end")
        listbox.selection_set(idx)
        listbox.see(idx)
        show_selected(idx)

    def use_selected():
        if not state["visible"]:
            return
        row = state["visible"][state["selected"]]
        append_log(
            f"✅ Rahmenvergleich Treffer gewählt: {row.get('name')} | "
            f"ΔB={float(row.get('delta_breite_mm', 0.0)):+.1f}, "
            f"ΔH={float(row.get('delta_hoehe_mm', 0.0)):+.1f}, "
            f"Max-Abstand={float(row.get('max_abstand_mm', 0.0)):.1f} mm, "
            f"Spaltfläche={float(row.get('spaltflaeche_mm2', 0.0)):.0f} mm²\n"
        )
        closed = row.get("geschlossen_dxf")
        if closed:
            append_log(f"   Schloss: {closed}\n")

    def show_analysis_popup(png_path: Path):
        if root is None or png_path is None or not png_path.exists():
            return
        win = tk.Toplevel(dialog)
        win.title("Passungsanalyse")
        win.geometry("920x720")
        win.minsize(720, 520)
        lbl = tk.Label(win, anchor="center")
        lbl.pack(fill="both", expand=True, padx=8, pady=8)
        _set_label_image(lbl, png_path, max_size=(880, 660))

    def run_selected_fit_analysis():
        if not state["visible"]:
            return
        row = state["visible"][state["selected"]]
        append_log(f"🔎 Passungsanalyse gestartet: {row.get('name')}\n")
        results = _run_top3_closed_lock_fit_analysis(ref_path, [row], show_preview=False)
        if not results:
            messagebox.showinfo("Passungsanalyse", "Für diesen Treffer konnte keine Passungsanalyse erzeugt werden.", parent=dialog)
            return
        analysis = results[0].get("analysis") if isinstance(results[0], dict) else {}
        measurement_png = Path(str((analysis or {}).get("measurement_png") or ""))
        profile_png = Path(str((analysis or {}).get("pivot_profile_png") or ""))
        popup_png = None
        if measurement_png.exists() and profile_png.exists():
            popup_png = _stack_preview_pngs(
                measurement_png,
                profile_png,
                Path(OUTPUT_ROOT) / "rahmenvergleich" / "preview" / f"{_sanitize_output_name(str(row.get('name') or 'treffer'))}_passungsanalyse.png",
            )
        if popup_png is None or not Path(popup_png).exists():
            popup_png = measurement_png if measurement_png.exists() else profile_png
        if popup_png is not None and Path(popup_png).exists():
            show_analysis_popup(Path(popup_png))
        else:
            messagebox.showinfo("Passungsanalyse", "Analyse wurde gespeichert, aber keine PNG-Vorschau gefunden.", parent=dialog)

    only_good_var.trace_add("write", lambda *_: fill_list(0))
    listbox.bind("<<ListboxSelect>>", lambda _e: show_selected())

    def _prerender_all_previews():
        preview_dir.mkdir(parents=True, exist_ok=True)
        for row in list(state["visible"]):
            try:
                sn = re.sub(r"[^A-Za-z0-9_.-]+", "_", str(row.get("name", "match")))
                fp = preview_dir / f"{sn}_frame.png"
                lp = preview_dir / f"{sn}_lock.png"
                if not fp.exists():
                    _render_frame_match_preview(fp, ref_path, row, ref_metrics)
                if not lp.exists():
                    _render_lock_match_preview(lp, ref_path, row)
            except Exception:
                pass

    threading.Thread(target=_prerender_all_previews, daemon=True).start()

    bottom = tk.Frame(dialog)
    bottom.grid(row=2, column=0, columnspan=2, sticky="ew", padx=10, pady=(4, 10))
    tk.Button(bottom, text="Vorheriger Treffer", command=lambda: step(-1)).pack(side="left", padx=(0, 6))
    tk.Button(bottom, text="Nächster Treffer", command=lambda: step(1)).pack(side="left", padx=(0, 12))
    tk.Button(bottom, text="Treffer übernehmen", command=use_selected).pack(side="left", padx=(0, 6))
    tk.Button(bottom, text="Passungsanalyse", command=run_selected_fit_analysis).pack(side="left", padx=(0, 6))
    tk.Button(bottom, text="Schließen", command=dialog.destroy).pack(side="right")

    fill_list(0)


def run_auto_frame_lock_compare(ref_path: Path | None) -> list[dict]:
    """Vergleicht den aktuellen Rahmen automatisch mit allen Projekten im Index."""
    if ref_path is None or not Path(ref_path).exists():
        append_log("⚠️ Auto-Vergleich: Kein gültiger Rahmen vorhanden.\n")
        return []
    if preselected_axis not in ("vertical", "horizontal") or preselected_side not in ("u", "o"):
        if not select_axis_and_side_for_frame(Path(ref_path)):
            append_log("⏹ Rahmenvergleich abgebrochen (Achsen-/Seitenauswahl fehlt).\n")
            return []

    index_path, projects = _load_projects_index_for_compare()
    export_projects = _load_txt_rahmen_fem_export_projects_for_compare()
    projects = list(projects) + export_projects
    if not projects:
        append_log("ℹ️ Auto-Vergleich: Noch kein Projektindex mit Vergleichsrahmen vorhanden.\n")
        return []

    ref_frame_pts_raw = _load_compare_frame_contour(ref_path)
    ref_frame_pts = _normalize_frame_points_for_selected_compare(ref_frame_pts_raw) or ref_frame_pts_raw
    if not ref_frame_pts:
        append_log("⚠️ Auto-Vergleich: Kontur des aktuellen Rahmens konnte nicht gelesen werden.\n")
        return []
    ref_metrics = _frame_metrics_from_points(ref_frame_pts)
    if not ref_metrics:
        append_log("⚠️ Auto-Vergleich: Maße des ausgerichteten aktuellen Rahmens konnten nicht gelesen werden.\n")
        return []
    append_log(
        f"ℹ️ Auto-Vergleich: Referenzrahmen mit Achse={preselected_axis}, Seite={preselected_side} ausgerichtet.\n"
    )

    try:
        current_root = Path(OUTPUT_ROOT).expanduser().resolve()
    except Exception:
        current_root = Path(OUTPUT_ROOT)

    rows: list[dict] = []
    for entry in projects:
        try:
            entry_root = Path(str(entry.get("path") or "")).expanduser().resolve()
            if entry_root == current_root:
                continue
        except Exception:
            entry_root = None

        frame_file = _resolve_index_file_path(entry, "frame_aligned", "rahmen")
        if frame_file is None:
            continue
        metrics = entry.get("rahmen") if isinstance(entry.get("rahmen"), dict) else None
        if not metrics or "breite_mm" not in metrics or "hoehe_mm" not in metrics:
            metrics = _frame_metrics_from_dxf(frame_file)
        if not metrics:
            continue
        try:
            width = float(metrics["breite_mm"])
            height = float(metrics["hoehe_mm"])
        except Exception:
            continue
        dw = width - float(ref_metrics["breite_mm"])
        dh = height - float(ref_metrics["hoehe_mm"])
        closed_dxf = _resolve_index_file_path(entry, "geschlossen_dxf")
        open_dxf = _resolve_index_file_path(entry, "offenes_schloss")
        fit_summary = _resolve_index_file_path(entry, "fit_summary")

        gap_metrics = None
        cmp_frame_pts = _load_compare_frame_contour(frame_file)
        if cmp_frame_pts:
            try:
                dx_align, dy_align = _alignment_delta_to_reference(ref_frame_pts, cmp_frame_pts)
                cmp_aligned = _translate_pts(cmp_frame_pts, dx_align, dy_align)
                gap_metrics = _frame_gap_metrics(ref_frame_pts, cmp_aligned)
            except Exception:
                gap_metrics = None
        max_gap = float(gap_metrics.get("max_abstand_mm", float("inf"))) if gap_metrics else float("inf")
        mean_gap = float(gap_metrics.get("mittel_abstand_mm", float("inf"))) if gap_metrics else float("inf")
        p95_gap = float(gap_metrics.get("p95_abstand_mm", float("inf"))) if gap_metrics else float("inf")
        gap_area = float(gap_metrics.get("spaltflaeche_mm2", float("inf"))) if gap_metrics else float("inf")

        dim_bucket = 2
        if abs(dw) <= 7.0 and abs(dh) <= 7.0:
            dim_bucket = 0
        elif abs(dw) <= 15.0 and abs(dh) <= 15.0:
            dim_bucket = 1

        if dim_bucket == 0 and max_gap <= FRAME_COMPARE_MAX_GAP_GOOD_MM:
            rating = "gut"
        elif dim_bucket == 1 and max_gap <= FRAME_COMPARE_MAX_GAP_GOOD_MM:
            rating = "mittel"
        else:
            rating = "schlecht"
        score = abs(dw) + abs(dh) + min(gap_area, 1e9) / 1000.0 + min(max_gap, 1e9)
        rows.append({
            "name": str(entry.get("name") or frame_file.stem),
            "path": str(entry.get("path") or ""),
            "frame": str(frame_file),
            "score_mm": float(score),
            "mass_bucket": int(dim_bucket),
            "breite_mm": width,
            "hoehe_mm": height,
            "delta_breite_mm": float(dw),
            "delta_hoehe_mm": float(dh),
            "max_abstand_mm": max_gap if math.isfinite(max_gap) else 999999.0,
            "mittel_abstand_mm": mean_gap if math.isfinite(mean_gap) else 999999.0,
            "p95_abstand_mm": p95_gap if math.isfinite(p95_gap) else 999999.0,
            "spaltflaeche_mm2": gap_area if math.isfinite(gap_area) else 999999999.0,
            "abstand_sample_step_mm": float(gap_metrics.get("sample_step_mm", FRAME_COMPARE_SAMPLE_STEP_MM)) if gap_metrics else FRAME_COMPARE_SAMPLE_STEP_MM,
            "abstand_samples": int(gap_metrics.get("sample_count", 0)) if gap_metrics else 0,
            "bewertung": rating,
            "offenes_schloss": str(open_dxf) if open_dxf is not None else "",
            "geschlossen_dxf": str(closed_dxf) if closed_dxf is not None else "",
            "fit_summary": str(fit_summary) if fit_summary is not None else "",
        })

    rating_order = {"gut": 0, "mittel": 1, "schlecht": 2}
    rows.sort(
        key=lambda r: (
            rating_order.get(str(r.get("bewertung", "")), 9),
            int(r.get("mass_bucket", 9)),
            float(r.get("spaltflaeche_mm2", float("inf"))),
            float(r.get("max_abstand_mm", float("inf"))),
            float(r.get("mittel_abstand_mm", float("inf"))),
        )
    )
    out_dir = Path(OUTPUT_ROOT) / "rahmenvergleich"
    out_dir.mkdir(parents=True, exist_ok=True)
    out_json = out_dir / f"{_make_output_stem(Path(ref_path).stem)}_auto_vergleich.json"
    out_csv = out_dir / f"{_make_output_stem(Path(ref_path).stem)}_auto_vergleich.csv"
    payload = {
        "index": str(index_path) if index_path is not None else None,
        "referenz": str(ref_path),
        "referenz_metrik": ref_metrics,
        "vergleich": {
            "abstand_sample_step_mm": float(FRAME_COMPARE_SAMPLE_STEP_MM),
            "max_abstand_gut_mm": float(FRAME_COMPARE_MAX_GAP_GOOD_MM),
            "ranking": "Breite/Höhe-Bewertung, dann Spaltfläche, dann Max-/Mittelabstand",
        },
        "results": rows,
    }
    out_json.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    try:
        with open(out_csv, "w", newline="", encoding="utf-8") as f:
            fieldnames = [
                "name", "path", "frame", "score_mm", "mass_bucket", "breite_mm", "hoehe_mm",
                "delta_breite_mm", "delta_hoehe_mm", "bewertung", "offenes_schloss",
                "max_abstand_mm", "mittel_abstand_mm", "p95_abstand_mm", "spaltflaeche_mm2",
                "abstand_sample_step_mm", "abstand_samples", "geschlossen_dxf", "fit_summary",
            ]
            w = csv.DictWriter(f, fieldnames=fieldnames)
            w.writeheader()
            w.writerows(rows)
    except Exception:
        pass

    out_png = _write_auto_frame_compare_png(
        out_dir / f"{_make_output_stem(Path(ref_path).stem)}_auto_vergleich_top5.png",
        ref_metrics,
        rows,
    )
    append_log("\n====== Automatischer Rahmen-/Schlossvergleich ======\n")
    if export_projects:
        append_log(f"ℹ️ TXT/FEM-Exportpaare im Vergleich: {len(export_projects)}\n")
    append_log(
        f"Referenz: Breite={ref_metrics['breite_mm']:.1f} mm, "
        f"Höhe={ref_metrics['hoehe_mm']:.1f} mm | "
        f"Kontur-Sampling={FRAME_COMPARE_SAMPLE_STEP_MM:.1f} mm, "
        f"Max-Abstand gut<={FRAME_COMPARE_MAX_GAP_GOOD_MM:.1f} mm\n"
    )
    if rows:
        for i, r in enumerate(rows[:5], start=1):
            append_log(
                f"{i}. {r['name']} | {r.get('bewertung', '')} | "
                f"ΔB={r['delta_breite_mm']:+.1f}, ΔH={r['delta_hoehe_mm']:+.1f} | "
                f"Max={float(r.get('max_abstand_mm', 0.0)):.1f} mm, "
                f"Spaltfläche={float(r.get('spaltflaeche_mm2', 0.0)):.0f} mm² | "
                f"geschlossenes Schloss={'ja' if r.get('geschlossen_dxf') else 'nein'}\n"
            )
    else:
        append_log("ℹ️ Auto-Vergleich: Keine passenden Vergleichsrahmen im Index gefunden.\n")
    append_log(f"✅ Vergleich gespeichert: {out_json}\n")
    if rows:
        _show_frame_compare_dialog(Path(ref_path), ref_metrics, rows)
    return rows


def on_open_frame_compare():
    if selected_frame_path is None or not Path(selected_frame_path).exists():
        messagebox.showerror("Fehler", "Bitte zuerst einen gültigen Rahmen-DXF auswählen.")
        return
    run_auto_frame_lock_compare(selected_frame_path)


def on_save_project():
    """Speichert den kompletten aktuellen Arbeitsstand als wiederöffnbares Projekt."""
    if polygonfirst_state is None:
        messagebox.showinfo("Projekt speichern", "Bitte erst 'Schloss erstellen' ausführen oder einen Arbeitsstand laden.")
        return
    if _is_test_mode():
        messagebox.showinfo("Projekt speichern", "Testmodus ist aktiv. Es wird nichts dauerhaft gespeichert.")
        append_log("🧪 Projekt speichern übersprungen: Testmodus aktiv.\n")
        return

    initial_name = _auto_prefix_output_name(_sanitize_output_name(project_name_var.get() if project_name_var else "")) or (
        selected_frame_path.stem if selected_frame_path is not None else "polygonfirst_projekt"
    )
    project_root = Path(OUTPUT_ROOT).expanduser()
    try:
        project_root.mkdir(parents=True, exist_ok=True)
        (project_root / "state").mkdir(parents=True, exist_ok=True)
        source_refs = _copy_current_sources_to_project(project_root)

        ws_state = _workspace_state_snapshot(project_root)
        runtime_state = _runtime_parameters_snapshot()
        if ws_state is not None and "selected_frame_path" in source_refs:
            ws_state["frame_path"] = source_refs["selected_frame_path"]

        (project_root / "state" / "workspace_state.json").write_text(
            json.dumps(ws_state or {}, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        (project_root / "state" / "runtime_parameters.json").write_text(
            json.dumps(runtime_state, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        manifest = {
            "format": "polygonfirst_project",
            "version": 1,
            "name": initial_name,
            "created_with": "GUI_Fusion_PolygonFirst.py",
            "symmetry_enabled": bool(ENFORCE_OPEN_SYMMETRY),
            "workspace_state": "state/workspace_state.json",
            "runtime_parameters": "state/runtime_parameters.json",
            "output": ".",
            "sources": source_refs,
        }
        (project_root / "projekt.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
        index_path = _update_projects_index(project_root, initial_name, source_refs)
        append_log(f"💾 Projekt gespeichert: {project_root}\n")
        if index_path is not None:
            append_log(f"📋 Projektindex aktualisiert: {index_path}\n")
            append_log(f"📊 Projektindex Excel aktualisiert: {index_path.with_suffix('.xlsx')}\n")
        messagebox.showinfo("Projekt speichern", f"Projekt gespeichert:\n{project_root}")
    except Exception as e:
        append_log(f"❌ Projekt speichern fehlgeschlagen: {e}\n")
        messagebox.showerror("Projekt speichern", str(e))


def on_open_project():
    """Lädt einen gespeicherten PolygonFirst-Projektordner."""
    global polygonfirst_state, selected_frame_path, preselected_axis, preselected_side, preselected_montageart
    global last_open_dxf, last_frame_dxf, last_open_overlay_png, last_preview_png
    global _poly_edit_model, _poly_edit_base_points, _workspace_undo_stack
    global last_querschnitt_lock_side_point, last_querschnitt_preview_png
    global last_querschnitt_mossgummi_points, last_querschnitt_kante_points
    global current_input_is_querschnitt

    project_dir_raw = filedialog.askdirectory(
        title="Projektordner öffnen",
        initialdir=str(PERSIST_OUTPUT_ROOT if PERSIST_OUTPUT_ROOT.exists() else Path.home()),
        mustexist=True,
    )
    if not project_dir_raw:
        return
    project_root = Path(project_dir_raw).expanduser()
    manifest_path = project_root / "projekt.json"
    if not manifest_path.exists():
        messagebox.showerror("Projekt öffnen", "In diesem Ordner wurde keine projekt.json gefunden.")
        return
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        original_project_root = project_root
        version_root = _next_project_version_dir(original_project_root)
        version_root.mkdir(parents=True, exist_ok=False)
        _copy_tree_merge(original_project_root, version_root)
        append_log(f"🧾 Neue Projektversion erstellt: {version_root}\n")
        project_root = version_root
        manifest_path = project_root / "projekt.json"
        manifest = json.loads(manifest_path.read_text(encoding="utf-8")) if manifest_path.exists() else manifest
        runtime_path = _resolve_project_path(project_root, manifest.get("runtime_parameters")) or (project_root / "state" / "runtime_parameters.json")
        workspace_path = _resolve_project_path(project_root, manifest.get("workspace_state")) or (project_root / "state" / "workspace_state.json")
        runtime_state = json.loads(runtime_path.read_text(encoding="utf-8")) if runtime_path.exists() else {}
        ws = json.loads(workspace_path.read_text(encoding="utf-8")) if workspace_path.exists() else {}
        _apply_runtime_parameters_snapshot(runtime_state)
        sources = manifest.get("sources") if isinstance(manifest.get("sources"), dict) else {}

        frame_path = _resolve_project_path(project_root, ws.get("frame_path"))
        axis_obj = _axis_from_json(ws.get("axis"))
        if axis_obj is None:
            frame_pts_tmp = [(float(x), float(y)) for (x, y) in (ws.get("frame_pts") or [])]
            if frame_pts_tmp:
                try:
                    arr = np.asarray(frame_pts_tmp, dtype=float)
                    axis_x = float(roc.estimate_vertical_symmetry_axis_x(frame_pts_tmp))
                    axis_obj = rp.Axis(np.asarray([axis_x, float(np.min(arr[:, 1]))]), np.asarray([axis_x, float(np.max(arr[:, 1]))]))
                except Exception:
                    axis_obj = None
        if axis_obj is None:
            raise RuntimeError("Projekt enthält keine gültige Achse.")

        frame_aligned = _resolve_project_path(project_root, ws.get("frame_aligned")) or (project_root / "output" / "DXF" / "open" / "rahmen_aligned.dxf")
        open_dxf = _resolve_project_path(project_root, ws.get("open_dxf")) or (project_root / "output" / "DXF" / "open" / "offen_polygon.dxf")
        polygon_dxf = _resolve_project_path(project_root, ws.get("polygon_dxf")) or (project_root / "output" / "DXF" / "open" / "polygon_closed.dxf")
        open_overlay_png = _resolve_project_path(project_root, ws.get("open_overlay_png")) or (project_root / "output" / "PNG" / "overlay_offen.png")

        polygonfirst_state = PolygonFirstWorkspaceState(
            frame_path=frame_path or frame_aligned,
            frame_pts=[(float(x), float(y)) for (x, y) in (ws.get("frame_pts") or [])],
            axis_choice=str(ws.get("axis_choice") or "vertical"),
            side_flag=str(ws.get("side_flag") or "u"),
            axis=axis_obj,
            polygon_pts=[(float(x), float(y)) for (x, y) in (ws.get("polygon_pts") or [])],
            reference_closed_polygon_pts=[(float(x), float(y)) for (x, y) in (ws.get("reference_closed_polygon_pts") or [])],
            closed_polygon_pts=[(float(x), float(y)) for (x, y) in (ws.get("closed_polygon_pts") or [])],
            open_pts=[(float(x), float(y)) for (x, y) in (ws.get("open_pts") or [])],
            open_pts_axis_only=[(float(x), float(y)) for (x, y) in (ws.get("open_pts_axis_only") or [])],
            laser_segment_index=(int(ws["laser_segment_index"]) if ws.get("laser_segment_index") is not None else None),
            laser_position_mm=float(ws.get("laser_position_mm", 0.0)),
            mossgummi_segment_index=(int(ws["mossgummi_segment_index"]) if ws.get("mossgummi_segment_index") is not None else None),
            mossgummi_position_mm=float(ws.get("mossgummi_position_mm", 0.0)),
            scan_mossgummi_points=_normalize_querschnitt_marker_points(ws.get("scan_mossgummi_points")),
            scan_kante_points=_normalize_querschnitt_marker_points(ws.get("scan_kante_points")),
            montageart=_normalize_montageart(ws.get("montageart")),
            laser_segment_info=None,
            collapse_min_bend_deg=(
                float(ws["collapse_min_bend_deg"])
                if ws.get("collapse_min_bend_deg") is not None
                else POLY_COLLAPSE_MIN_BEND_DEG
            ),
            frame_aligned=frame_aligned,
            open_dxf=open_dxf,
            polygon_dxf=polygon_dxf,
            open_overlay_png=open_overlay_png,
        )
        polygonfirst_state.laser_entries = _normalize_feature_entries(
            polygonfirst_state.open_pts,
            ws.get("laser_entries") or [{
                "segment_index": polygonfirst_state.laser_segment_index,
                "position_mm": polygonfirst_state.laser_position_mm,
            }],
        )
        polygonfirst_state.mossgummi_entries = _normalize_feature_entries(
            polygonfirst_state.open_pts,
            ws.get("mossgummi_entries") or [{
                "segment_index": polygonfirst_state.mossgummi_segment_index,
                "position_mm": polygonfirst_state.mossgummi_position_mm,
            }],
            mossgummi=True,
        )
        polygonfirst_state.klebegummi_start_mm = float(
            ws.get("klebegummi_start_mm", MOSSGUMMI_EXTRA_START_MM)
        )
        _sync_legacy_feature_fields(polygonfirst_state)
        selected_frame_path = polygonfirst_state.frame_path
        preselected_axis = polygonfirst_state.axis_choice
        preselected_side = polygonfirst_state.side_flag
        preselected_montageart = polygonfirst_state.montageart
        current_input_is_querschnitt = bool(
            sources.get("last_querschnitt_export") or sources.get("last_querschnitt_dxf")
        )
        last_querschnitt_lock_side_point = None
        last_querschnitt_preview_png = None
        last_querschnitt_mossgummi_points = list(polygonfirst_state.scan_mossgummi_points)
        last_querschnitt_kante_points = list(polygonfirst_state.scan_kante_points)
        last_open_dxf = polygonfirst_state.open_dxf
        last_frame_dxf = polygonfirst_state.frame_aligned
        last_open_overlay_png = polygonfirst_state.open_overlay_png
        _poly_edit_base_points = list(polygonfirst_state.open_pts)
        _poly_edit_model = _build_full_segment_edit_model(_poly_edit_base_points)
        _workspace_undo_stack = []
        base_name = _sanitize_output_name(str(manifest.get("name") or original_project_root.name))
        if base_name.lower().startswith(OUTPUT_NAME_AUTO_PREFIX.lower()):
            base_name = base_name[len(OUTPUT_NAME_AUTO_PREFIX):].strip("_") or base_name
        _clear_output_preview_browser()
        _set_output_root_override(project_root)
        if project_name_var is not None:
            project_name_var.set(base_name)
        _set_base_output_root(project_root.parent, log_change=False, context="Projekt")
        _set_persist_output_root(original_project_root.parent, log_change=False)
        _apply_output_namespace(base_name, log_change=False, force_refresh=True)
        if frame_var is not None:
            frame_var.set(str(selected_frame_path))
        _refresh_polygonfirst_workspace_outputs(show_preview=True)
        _open_polygon_edit_panel(polygonfirst_state.open_dxf, polygonfirst_state.frame_aligned, polygonfirst_state.open_overlay_png)
        _refresh_output_preview_browser()
        append_log(f"📂 Projekt geöffnet als neue Version: {project_root}\n")
    except Exception as e:
        append_log(f"❌ Projekt öffnen fehlgeschlagen: {e}\n")
        messagebox.showerror("Projekt öffnen", str(e))


def on_start_pipeline():
    """Startet FEM/CalculiX-Biegung auf dem aktuell erstellten offenen Schloss."""
    global selected_frame_path, axis_dialog_count, preselected_axis, preselected_side, last_preview_png, fem_preview_attempted
    global last_open_dxf, last_frame_dxf, last_open_overlay_png

    if _is_test_mode():
        _activate_test_output_context("FEM", reset=False)
    else:
        _ensure_output_namespace(log_change=True)
    if selected_frame_path is None or not selected_frame_path.exists():
        messagebox.showerror("Fehler", "Bitte zuerst einen gültigen Rahmen-DXF auswählen.")
        return

    if last_open_dxf is None or not last_open_dxf.exists() or last_frame_dxf is None or not last_frame_dxf.exists():
        messagebox.showerror("Fehler", "Bitte zuerst 'Schloss erstellen' ausführen.")
        append_log("⚠️ FEM: Keine offene DXF vorhanden. Bitte erst Schloss erstellen.\n")
        return

    append_log("\n====== Starte FEM ======\n")

    # stdout/stderr umleiten
    old_stdout, old_stderr = sys.stdout, sys.stderr
    redirector = TextRedirector(log_text)
    sys.stdout = sys.stderr = redirector

    try:
        last_preview_png = None
        fem_preview_attempted = False

        open_dxf = last_open_dxf
        frame_aligned = last_frame_dxf
        append_log("ℹ️ Verwende aktuelles offenes Schloss.\n")
        if polygonfirst_state is not None:
            _refresh_polygonfirst_workspace_outputs(show_preview=True)
        elif last_open_overlay_png is not None and last_open_overlay_png.exists():
            last_preview_png = last_open_overlay_png
            show_image_in_gui(last_open_overlay_png)

        run_gerade_biegung(open_dxf, frame_dxf=frame_aligned)

        show_latest_png_after_run()
        append_log("\n✅ FEM fertig.\n")
    except Exception as e:
        # Fehler auch im Log zeigen
        append_log(f"\n❌ Fehler: {e}\n")
        messagebox.showerror("Fehler", f"Es ist ein Fehler aufgetreten:\n{e}")
    finally:
        sys.stdout, sys.stderr = old_stdout, old_stderr


# --------- GUI-Aufbau --------- #

def build_gui():
    global root, log_text, frame_var, image_canvas, edit_panel_frame, output_preview_listbox
    global open_scale_x_var, open_scale_y_var, project_name_var, test_mode_var, closing_model_var

    _reset_output_staging(log_change=False, context="Start")
    _ensure_polygonfirst_output_dirs()

    root = tk.Tk()
    root.title("Rahmen ↔ Schloss Generator (GUI)")
    root.geometry("1400x820")
    root.minsize(1200, 700)
    root.grid_rowconfigure(0, weight=1)
    root.grid_columnconfigure(0, weight=1)
    root.grid_columnconfigure(1, weight=1)

    small_font = ("Helvetica", 9)
    tiny_font = ("Helvetica", 8)

    # Layout: links Steuerung + Log, rechts Vorschau
    left = tk.Frame(root)
    right = tk.Frame(root)
    left.grid(row=0, column=0, sticky="nsew", padx=10, pady=10)
    right.grid(row=0, column=1, sticky="nsew", padx=(0, 10), pady=10)
    left.grid_rowconfigure(4, weight=0)
    left.grid_rowconfigure(5, weight=1)
    right.grid_rowconfigure(0, weight=1)
    right.grid_columnconfigure(0, weight=1)

    # Oben: Beschreibung
    desc = (
        "GUI (Polygon-First): Rahmen wählen → Vergleich prüfen → Schloss erzeugen → FEM/CalculiX biegt es\n\n"
        "1. Rahmen einladen (direkt oder aus 3D-Modell)\n"
        "2. Achse und Seite wählen\n"
        "3. Automatischer Rahmenvergleich\n"
        "4. 'Schloss erstellen' erzeugt das offene Schloss und öffnet den Editor\n"
        "5. 'FEM' startet die Biegung auf dem aktuellen Schloss\n"
        "6. 'Fertigungsdatei' erzeugt die TXT aus dem aktuellen offenen Schloss\n"
        "7. 'Projekt speichern' schreibt den Arbeitsstand in den gewählten Projektordner"
    )
    tk.Label(left, text=desc, justify="left", font=tiny_font).pack(pady=(0, 6), anchor="w")
    top_button_frame = tk.Frame(left)
    top_button_frame.pack(anchor="w", pady=(0, 6))
    tk.Button(top_button_frame, text="Parameter...", command=on_open_parameter_dialog).pack(side="left", padx=(0, 6))
    tk.Button(top_button_frame, text="3D-Scan ansehen", command=on_reopen_querschnitt_tool).pack(side="left")
    test_mode_var = tk.BooleanVar(value=False)
    tk.Checkbutton(
        top_button_frame,
        text="Testmodus (nichts dauerhaft speichern)",
        variable=test_mode_var,
        command=_on_test_mode_toggle,
    ).pack(side="left", padx=(10, 0))
    tk.Label(top_button_frame, text="Schließmodell:", font=small_font).pack(side="left", padx=(12, 3))
    closing_model_var = tk.StringVar(value="FEM Fläche")
    tk.OptionMenu(
        top_button_frame,
        closing_model_var,
        "FEM Fläche",
        "Balkenmodell",
        command=lambda _value: _on_closing_model_change(),
    ).pack(side="left")

    # Rahmen-Auswahl
    frame_frame = tk.Frame(left)
    frame_frame.pack(fill="x", pady=5)
    frame_frame.grid_columnconfigure(1, weight=1)

    tk.Label(frame_frame, text="Rahmen-DXF:", font=small_font).grid(row=0, column=0, sticky="w")

    frame_var = tk.StringVar()
    entry = tk.Entry(frame_frame, textvariable=frame_var, state="readonly")
    entry.grid(row=0, column=1, sticky="ew", padx=4)

    tk.Button(frame_frame, text="Auswählen...", command=on_select_frame).grid(row=0, column=2, padx=(0, 4))
    tk.Button(frame_frame, text="3D-Import", command=on_run_querschnitt_tool).grid(row=0, column=3, padx=(0, 2))

    name_frame = tk.Frame(left)
    name_frame.pack(fill="x", pady=(0, 5))
    tk.Label(name_frame, text="Output-Name:", font=small_font).pack(side="left")
    project_name_var = tk.StringVar(value="")
    tk.Entry(name_frame, textvariable=project_name_var, width=24, font=small_font).pack(side="left", padx=4)
    tk.Label(
        name_frame,
        text="wird vor die Output-Dateien gesetzt; automatisch mit 'kattfix_'",
        font=tiny_font,
        justify="left",
    ).pack(side="left", padx=(4, 0))

    # Werte-Container für X/Y-Skalierung (Eingabefelder sind im "Schloss aktualisieren"-Kasten)
    open_scale_x_var = tk.StringVar(value=f"{OPEN_SCALE_DEFAULT_X:.1f}")
    open_scale_y_var = tk.StringVar(value=f"{OPEN_SCALE_DEFAULT_Y:.1f}")

    # Buttons Schloss / FEM / Log löschen
    btn_frame = tk.Frame(left)
    btn_frame.pack(fill="x", pady=5)

    tk.Button(btn_frame, text="Schloss erstellen", command=on_open_preview).pack(side="left", padx=5)
    tk.Button(btn_frame, text="FEM", command=on_start_pipeline).pack(side="left", padx=5)
    tk.Button(btn_frame, text="Fertigungsdatei", command=on_create_fertigungsdatei).pack(side="left", padx=5)
    tk.Button(btn_frame, text="Projekt speichern", command=on_save_project).pack(side="left", padx=5)
    tk.Button(btn_frame, text="Projekt öffnen", command=on_open_project).pack(side="left", padx=5)
    tk.Button(btn_frame, text="Log löschen", command=on_clear_log).pack(side="left", padx=5)

    # Log + Outputs (aktueller Rahmen) nebeneinander
    log_outputs_row = tk.Frame(left, height=180)
    log_outputs_row.pack(fill="x", expand=False, pady=(8, 6))
    log_outputs_row.pack_propagate(False)
    log_outputs_row.grid_rowconfigure(0, weight=1)
    log_outputs_row.grid_columnconfigure(0, weight=5)
    log_outputs_row.grid_columnconfigure(1, weight=1)

    log_frame = tk.LabelFrame(log_outputs_row, text="Ausgabe", font=small_font)
    log_frame.grid(row=0, column=0, sticky="nsew", padx=(0, 8))

    log_text_local = tk.Text(log_frame, height=7, width=80, font=tiny_font)
    scrollbar = tk.Scrollbar(log_frame, command=log_text_local.yview)
    log_text_local.configure(yscrollcommand=scrollbar.set)

    log_text_local.pack(side="left", fill="both", expand=True)
    scrollbar.pack(side="right", fill="y")

    output_frame = tk.LabelFrame(log_outputs_row, text="Outputs (aktueller Rahmen)", font=small_font)
    output_frame.grid(row=0, column=1, sticky="nsew")
    output_frame.grid_rowconfigure(0, weight=1)
    output_frame.grid_columnconfigure(0, weight=1)

    output_preview_listbox = tk.Listbox(output_frame, font=tiny_font, exportselection=False, width=20, height=7)
    output_preview_scroll = tk.Scrollbar(output_frame, command=output_preview_listbox.yview)
    output_preview_listbox.configure(yscrollcommand=output_preview_scroll.set)
    output_preview_listbox.grid(row=0, column=0, sticky="nsew", padx=(6, 0), pady=6)
    output_preview_scroll.grid(row=0, column=1, sticky="ns", padx=(0, 6), pady=6)
    output_preview_listbox.bind("<<ListboxSelect>>", _on_output_preview_select)
    tk.Label(
        output_frame,
        text="Nur PNGs vom aktuellen Rahmen.",
        justify="left",
        font=tiny_font,
    ).grid(row=1, column=0, columnspan=2, sticky="w", padx=6, pady=(0, 6))

    # Editor unter Ausgabe
    edit_panel = tk.LabelFrame(left, text="Schloss bearbeiten (Skalierung + Segmente + Biegungen)", font=small_font)
    edit_panel.pack(fill="both", expand=True, pady=(0, 10))
    edit_panel_frame = edit_panel

    preview_area = tk.Frame(right)
    preview_area.grid(row=0, column=0, sticky="nsew")
    preview_area.grid_rowconfigure(0, weight=1)
    preview_area.grid_columnconfigure(0, weight=1)

    # Bild-Vorschau
    img_frame = tk.LabelFrame(preview_area, text="PNG-Vorschau", font=small_font)
    img_frame.grid(row=0, column=0, sticky="nsew")

    preview_toolbar = tk.Frame(img_frame)
    preview_toolbar.pack(fill="x", padx=6, pady=4)

    zoom_in_btn = tk.Button(preview_toolbar, text="Zoom +", command=lambda: image_canvas.zoom(1.2))
    zoom_out_btn = tk.Button(preview_toolbar, text="Zoom -", command=lambda: image_canvas.zoom(0.85))
    reset_btn = tk.Button(preview_toolbar, text="Reset", command=lambda: image_canvas.reset_view())
    zoom_in_btn.pack(side="left", padx=(0, 6))
    zoom_out_btn.pack(side="left", padx=(0, 6))
    reset_btn.pack(side="left", padx=(0, 12))

    measure_var = tk.BooleanVar(value=False)
    measure_btn = tk.Checkbutton(
        preview_toolbar,
        text="Messen",
        variable=measure_var,
        command=lambda: image_canvas.set_measure_mode(measure_var.get()),
    )
    clear_measure_btn = tk.Button(
        preview_toolbar, text="Messungen löschen", command=lambda: image_canvas.clear_measurements()
    )
    measure_btn.pack(side="left", padx=(0, 6))
    clear_measure_btn.pack(side="left", padx=(0, 12))

    tk.Label(preview_toolbar, text="mm/px:", font=small_font).pack(side="left")
    global mm_var
    mm_var = tk.StringVar(value="")
    mm_entry = tk.Entry(preview_toolbar, textvariable=mm_var, width=8)
    mm_entry.pack(side="left", padx=(4, 0))
    mm_entry.bind("<Return>", lambda _e: image_canvas.set_mm_per_px(mm_var.get()))
    mm_entry.bind("<FocusOut>", lambda _e: image_canvas.set_mm_per_px(mm_var.get()))

    image_canvas_widget = tk.Canvas(img_frame, bg="#1e1e1e", highlightthickness=0, width=860)
    image_canvas_widget.pack(fill="both", expand=True)

    image_canvas = ImagePreviewCanvas(image_canvas_widget, append_log)

    # global speichern
    global log_text
    log_text = log_text_local

    _refresh_output_preview_browser()
    append_log("💡 Bereit. Bitte Rahmen-DXF auswählen.\n")

    return root


if __name__ == "__main__":
    gui_root = build_gui()
    gui_root.mainloop()
