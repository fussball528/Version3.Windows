# -*- mode: python ; coding: utf-8 -*-

from pathlib import Path


WINDOWS_INSTALLATION_DIR = Path(SPECPATH).resolve().parent.parent
PROJECT_ROOT = WINDOWS_INSTALLATION_DIR.parent


def add_dir_if_exists(relative_path: str, target: str):
    source = PROJECT_ROOT / relative_path
    if source.exists():
        return [(str(source), target)]
    return []


datas = []
datas += add_dir_if_exists("Rahmen", "Rahmen")
datas += add_dir_if_exists("Modelle", "Modelle")
datas += add_dir_if_exists("programm/tests", "programm/tests")
datas += add_dir_if_exists("programm/tests", "tests")
datas += add_dir_if_exists("3D-Scan", "3D-Scan")
datas += add_dir_if_exists("ki_Training/Daten_Vorbereitung/Final", "ki_Training/Daten_Vorbereitung/Final")


a = Analysis(
    [str(PROJECT_ROOT / "programm" / "GUI_Fusion_PolygonFirst.py")],
    pathex=[
        str(PROJECT_ROOT),
        str(PROJECT_ROOT / "programm"),
        str(PROJECT_ROOT / "3D-Scan" / "gui"),
    ],
    binaries=[],
    datas=datas,
    hiddenimports=[
        "PIL.Image",
        "PIL.ImageTk",
        "matplotlib.backends.backend_tkagg",
        "meshio.calculix",
        "gmsh",
        "cadquery",
        "pyvista",
        "trimesh",
        "scipy.optimize",
    ],
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[],
    noarchive=False,
    optimize=0,
)

pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    [],
    exclude_binaries=True,
    name="GUI_Fusion_PolygonFirst",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    console=True,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
)

coll = COLLECT(
    exe,
    a.binaries,
    a.datas,
    strip=False,
    upx=True,
    upx_exclude=[],
    name="GUI_Fusion_PolygonFirst",
)
