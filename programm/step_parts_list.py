#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
List parts/instances from a STEP file (assembly tree) using OCP (CadQuery backend) or pythonOCC.

Usage:
  python3 ki_Training/Daten_Vorbereitung/Final/step_parts_list.py path/to/file.step
  python3 ki_Training/Daten_Vorbereitung/Final/step_parts_list.py --dir /path/to/folder
  python3 ki_Training/Daten_Vorbereitung/Final/step_parts_list.py  # opens folder picker
  python3 ki_Training/Daten_Vorbereitung/Final/step_parts_list.py --solids  # count bodies per part
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path


_BACKEND = None


def _detect_backend() -> str | None:
    try:
        import OCC  # noqa: F401

        return "OCC"
    except Exception:
        pass
    try:
        import OCP  # noqa: F401

        return "OCP"
    except Exception:
        return None


def _import_module(mod_name: str):
    import importlib

    if _BACKEND == "OCC":
        return importlib.import_module(f"OCC.Core.{mod_name}")
    if _BACKEND == "OCP":
        return importlib.import_module(f"OCP.{mod_name}")
    raise RuntimeError("No OCC/OCP backend selected")


def _shape_tool(doc_main):
    XCAFDoc = _import_module("XCAFDoc")
    if _BACKEND == "OCP":
        return XCAFDoc.XCAFDoc_DocumentTool.ShapeTool_s(doc_main)
    return XCAFDoc.XCAFDoc_DocumentTool.ShapeTool(doc_main)


def _shape_tool_call(shape_tool, base_name: str, *args):
    if _BACKEND == "OCP":
        meth = getattr(shape_tool, f"{base_name}_s", None)
        if meth is None:
            meth = getattr(shape_tool, base_name, None)
        if meth is None:
            raise AttributeError(f"{type(shape_tool).__name__} has no {base_name} or {base_name}_s")
        return meth(*args)
    return getattr(shape_tool, base_name)(*args)


def _shape_tool_is_assembly(shape_tool, label) -> bool:
    return bool(_shape_tool_call(shape_tool, "IsAssembly", label))


def _shape_tool_is_reference(shape_tool, label) -> bool:
    return bool(_shape_tool_call(shape_tool, "IsReference", label))


def _shape_tool_is_simple(shape_tool, label) -> bool:
    return bool(_shape_tool_call(shape_tool, "IsSimpleShape", label))


def _shape_tool_get_components(shape_tool, label, seq):
    return _shape_tool_call(shape_tool, "GetComponents", label, seq)


def _shape_tool_get_referred(shape_tool, label, ref):
    return _shape_tool_call(shape_tool, "GetReferredShape", label, ref)


def _shape_tool_get_free_shapes(shape_tool, seq):
    return _shape_tool_call(shape_tool, "GetFreeShapes", seq)


def _shape_tool_get_shape(shape_tool, label):
    try:
        return _shape_tool_call(shape_tool, "GetShape", label)
    except Exception:
        try:
            return _shape_tool_call(shape_tool, "GetOneShape", label)
        except Exception:
            return None


def _count_solids(shape) -> int:
    if shape is None:
        return 0
    TopAbs = _import_module("TopAbs")
    TopExp = _import_module("TopExp")

    exp = TopExp.TopExp_Explorer(shape, TopAbs.TopAbs_SOLID)
    count = 0
    while exp.More():
        count += 1
        exp.Next()
    return count


def _tdf_entry(label, ascii_str):
    TDF = _import_module("TDF")
    if _BACKEND == "OCP":
        return TDF.TDF_Tool.Entry_s(label, ascii_str)
    return TDF.TDF_Tool.Entry(label, ascii_str)


def _tdata_name_getid():
    TDataStd = _import_module("TDataStd")
    if _BACKEND == "OCP":
        return TDataStd.TDataStd_Name.GetID_s()
    return TDataStd.TDataStd_Name.GetID()


def _load_step(path: Path):
    IFSelect = _import_module("IFSelect")
    STEPCAFControl = _import_module("STEPCAFControl")
    TCollection = _import_module("TCollection")
    TDocStd = _import_module("TDocStd")
    doc = TDocStd.TDocStd_Document(TCollection.TCollection_ExtendedString("step-doc"))
    reader = STEPCAFControl.STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(True)
    reader.SetLayerMode(True)

    status = reader.ReadFile(str(path))
    if status != IFSelect.IFSelect_RetDone:
        raise RuntimeError(f"STEP read failed: {path}")
    if not reader.Transfer(doc):
        raise RuntimeError(f"STEP transfer failed: {path}")

    shape_tool = _shape_tool(doc.Main())
    return doc, shape_tool


def _label_name(label) -> str:
    TDataStd = _import_module("TDataStd")

    name_attr = TDataStd.TDataStd_Name()
    if label.FindAttribute(_tdata_name_getid(), name_attr):
        try:
            return name_attr.Get().ToExtString()
        except Exception:
            return name_attr.Get().ToCString()
    return ""


def _label_key(label) -> str:
    TCollection = _import_module("TCollection")

    s = TCollection.TCollection_AsciiString()
    _tdf_entry(label, s)
    return s.ToCString()


def _iter_seq(seq):
    for i in range(1, seq.Length() + 1):
        yield seq.Value(i)


def _pick_directory() -> Path | None:
    try:
        import tkinter as tk
        from tkinter import filedialog

        root = tk.Tk()
        root.withdraw()
        try:
            root.attributes("-topmost", True)
        except Exception:
            pass
        folder = filedialog.askdirectory(title="Select STEP import folder")
        root.destroy()
        if not folder:
            return None
        return Path(folder)
    except Exception:
        return None


def _collect_step_files_from_dir(folder: Path, recursive: bool) -> list[Path]:
    exts = {".step", ".stp"}
    files = []
    if recursive:
        for p in folder.rglob("*"):
            if p.is_file() and p.suffix.lower() in exts:
                files.append(p)
    else:
        for p in folder.iterdir():
            if p.is_file() and p.suffix.lower() in exts:
                files.append(p)
    return files


def _walk_tree(shape_tool, label, depth: int, stack, stats, lines, show_solids: bool):
    name = _label_name(label) or "<unnamed>"
    indent = "  " * depth

    is_asm = _shape_tool_is_assembly(shape_tool, label)
    is_ref = _shape_tool_is_reference(shape_tool, label)
    is_simple = _shape_tool_is_simple(shape_tool, label)

    if is_asm:
        lines.append(f"{indent}[ASM]  {name}")
        stats["assemblies"] += 1
        key = _label_key(label)
        if key in stack:
            lines.append(f"{indent}  [cycle detected, skipping]")
            return
        stack.add(key)

        TDF = _import_module("TDF")

        comps = TDF.TDF_LabelSequence()
        _shape_tool_get_components(shape_tool, label, comps)
        for comp in _iter_seq(comps):
            comp_name = _label_name(comp) or "<unnamed>"
            ref = TDF.TDF_Label()
            if _shape_tool_get_referred(shape_tool, comp, ref):
                ref_name = _label_name(ref) or "<unnamed>"
                lines.append(f"{indent}  [INST] {comp_name} -> {ref_name}")
                stats["instances"] += 1
                _walk_tree(shape_tool, ref, depth + 2, stack, stats, lines, show_solids)
            else:
                lines.append(f"{indent}  [INST] {comp_name} -> <no ref>")
                stats["instances"] += 1

        stack.remove(key)
        return

    if is_ref:
        TDF = _import_module("TDF")

        ref = TDF.TDF_Label()
        if _shape_tool_get_referred(shape_tool, label, ref):
            ref_name = _label_name(ref) or "<unnamed>"
            lines.append(f"{indent}[INST] {name} -> {ref_name}")
            stats["instances"] += 1
            _walk_tree(shape_tool, ref, depth + 1, stack, stats, lines, show_solids)
        else:
            lines.append(f"{indent}[INST] {name} -> <no ref>")
            stats["instances"] += 1
        return

    if is_simple:
        suffix = ""
        if show_solids:
            shape = _shape_tool_get_shape(shape_tool, label)
            solids = _count_solids(shape)
            suffix = f"  (solids: {solids})"
        lines.append(f"{indent}[PART] {name}{suffix}")
        stats["parts"] += 1
        return

    suffix = ""
    if show_solids:
        shape = _shape_tool_get_shape(shape_tool, label)
        solids = _count_solids(shape)
        suffix = f"  (solids: {solids})"
    lines.append(f"{indent}[SHAPE] {name}{suffix}")
    stats["parts"] += 1


def _collect_instance_counts(shape_tool, roots):
    TDF = _import_module("TDF")

    counts = {}
    stack = set()

    def add_part(label):
        if not _shape_tool_is_simple(shape_tool, label):
            return
        key = _label_key(label)
        name = _label_name(label) or "<unnamed>"
        if key in counts:
            counts[key]["count"] += 1
        else:
            counts[key] = {"name": name, "count": 1}

    def visit(label):
        key = _label_key(label)
        if key in stack:
            return
        if _shape_tool_is_assembly(shape_tool, label):
            stack.add(key)
            comps = TDF.TDF_LabelSequence()
            _shape_tool_get_components(shape_tool, label, comps)
            for comp in _iter_seq(comps):
                ref = TDF.TDF_Label()
                if _shape_tool_get_referred(shape_tool, comp, ref):
                    add_part(ref)
                    visit(ref)
            stack.remove(key)
        else:
            add_part(label)

    for r in roots:
        visit(r)
    return counts


def main() -> int:
    parser = argparse.ArgumentParser(description="List parts/instances from STEP assemblies.")
    parser.add_argument("step_files", nargs="*", help="STEP file(s) to analyze")
    parser.add_argument("--dir", help="Folder to scan for .step/.stp files")
    parser.add_argument("--recursive", action="store_true", help="Scan folders recursively (with --dir or folder picker)")
    parser.add_argument("--flat", action="store_true", help="Also print a flat list of part definitions with instance counts")
    parser.add_argument("--solids", action="store_true", help="Show number of solids/bodies per part")
    args = parser.parse_args()

    global _BACKEND
    _BACKEND = _detect_backend()
    if _BACKEND is None:
        print("OCC/OCP not found. Install with:")
        print("  pip install OCP")
        return 2

    step_paths: list[Path] = []
    if args.dir:
        step_paths.extend(_collect_step_files_from_dir(Path(args.dir), args.recursive))
    if args.step_files:
        step_paths.extend(Path(p) for p in args.step_files)
    if not step_paths:
        folder = _pick_directory()
        if folder is None:
            print("No folder selected and no STEP files provided.")
            return 1
        step_paths = _collect_step_files_from_dir(folder, args.recursive)
        if not step_paths:
            print(f"No .step/.stp files found in: {folder}")
            return 1

    seen = set()
    unique_paths = []
    for p in step_paths:
        key = str(p)
        if key not in seen:
            seen.add(key)
            unique_paths.append(p)

    for path in unique_paths:
        if not path.exists():
            print(f"ERROR: Not found: {path}")
            continue

        try:
            _, shape_tool = _load_step(path)
        except Exception as exc:
            print(f"ERROR: Failed to read {path}: {exc}")
            continue

        TDF = _import_module("TDF")

        roots = TDF.TDF_LabelSequence()
        _shape_tool_get_free_shapes(shape_tool, roots)

        print(f"\n=== {path} ===")
        stats = {"assemblies": 0, "parts": 0, "instances": 0}
        lines = []
        stack = set()
        for root in _iter_seq(roots):
            _walk_tree(shape_tool, root, 0, stack, stats, lines, args.solids)

        if not lines:
            print("(no shapes found)")
        else:
            for line in lines:
                print(line)

        print(f"\nSummary: assemblies={stats['assemblies']}, parts={stats['parts']}, instances={stats['instances']}")

        if args.flat:
            counts = _collect_instance_counts(shape_tool, list(_iter_seq(roots)))
            if counts:
                print("\nFlat definitions (by label):")
                for key, data in sorted(counts.items(), key=lambda kv: (-kv[1]["count"], kv[1]["name"], kv[0])):
                    print(f"  {data['count']}x  {data['name']}  ({key})")
            else:
                print("\nFlat definitions: none")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
