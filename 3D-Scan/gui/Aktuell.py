import os
import sys
import numpy as np
import shlex
import pyvista as pv
import tkinter as tk
from tkinter import filedialog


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


class PVPickTool:
    """
    PyVista Tool:
    - Left click: pick surface point
    - Measure mode: 2 clicks -> one distance
    - Plane mode: 3 clicks -> plane normal
    - Apply scale: uses mean distance -> known length
    - Align plane: rotate mesh so plane normal -> +Z
    """

    MODE_MEASURE = "measure"
    MODE_PLANE = "plane"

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

        # settings
        self.known_length_mm = 100.0
        self.point_size = 12
        self.line_width = 4
        self.point_actors = []
        self.line_actors = []
        self.plane_actor = None
        self.key_observer_id = None

        # plotter
        self.pl = pv.Plotter(window_size=(1400, 900))
        self._build_ui_text()
        self._build_ui_widgets()
        self._bind_keys()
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
        self.pl.add_text(
            "SHIFT + Left Click: Punkt wählen",
            position="upper_left",
            font_size=12,
        )
        self.hud_id = self.pl.add_text("", position="lower_left", font_size=12)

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

        # Mode buttons (exclusive) - place at top-left
        win_w, win_h = self.pl.window_size
        x = 10
        y = win_h - 30

        self.pl.add_text("Modus:", position=(x, y), font_size=12)
        y -= 26

        self.mode_measure_btn = self.pl.add_checkbox_button_widget(
            callback=self._on_mode_measure_btn,
            value=(self.mode == self.MODE_MEASURE),
            position=(x, y),
            size=22,
            color_on="green",
            color_off="grey",
        )
        self.pl.add_text("Messung", position=(x + 30, y + 2), font_size=12)
        y -= 26

        self.mode_plane_btn = self.pl.add_checkbox_button_widget(
            callback=self._on_mode_plane_btn,
            value=(self.mode == self.MODE_PLANE),
            position=(x, y),
            size=22,
            color_on="green",
            color_off="grey",
        )
        self.pl.add_text("Ebene", position=(x + 30, y + 2), font_size=12)
        y -= 32

        # Actions
        self.pl.add_text("Aktionen:", position=(x, y), font_size=12)
        y -= 26

        self.scale_btn = self.pl.add_checkbox_button_widget(
            callback=self._on_apply_scale_btn,
            value=False,
            position=(x, y),
            size=22,
            color_on="orange",
            color_off="grey",
        )
        self.pl.add_text("Skalierung anwenden", position=(x + 30, y + 2), font_size=12)
        y -= 26

        self.pl.add_text("Bekanntes Maß (mm)", position=(x, y - 6), font_size=12)

        def on_known(val):
            try:
                self.known_length_mm = float(val)
                self._update_hud("Known length updated.")
            except Exception:
                pass

        # Slider (0-150, default 100)
        self.pl.add_slider_widget(
            on_known,
            rng=(0.0, 150.0),
            value=float(self.known_length_mm),
            title="",
            pointa=(0.02, 0.72),
            pointb=(0.25, 0.72),
            fmt="%.1f",
        )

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
        if extra:
            lines.append("")
            lines.append(extra)

        self.pl.remove_actor(self.hud_id, reset_camera=False)
        self.hud_id = self.pl.add_text("\n".join(lines), position="lower_left", font_size=12)

    # ---------- Mesh IO ----------
    def load(self, path: str):
        if not os.path.isfile(path):
            raise FileNotFoundError(path)

        mesh = pv.read(path)
        if mesh.n_points == 0:
            raise ValueError("Mesh has 0 points")

        # ensure triangulated (helps with some OBJ)
        try:
            mesh = mesh.triangulate()
        except Exception:
            pass

        self.mesh = mesh
        self.path = path
        self.point_actors = []
        self.line_actors = []
        self.plane_actor = None

        self.pl.clear()  # clears plotter scene but keeps key events? we re-add quickly
        self.pl = pv.Plotter(window_size=(1400, 900))
        self._build_ui_text()
        self._build_ui_widgets()

        texture = None
        if path.lower().endswith(".obj"):
            texture = self._find_obj_texture(path)

        self.texture = texture if (texture is not None and self._mesh_has_tcoords(self.mesh)) else None

        if self.texture is not None:
            self.actor = self.pl.add_mesh(self.mesh, show_edges=False, texture=self.texture)
        else:
            self.actor = self.pl.add_mesh(self.mesh, show_edges=False)
        self.pl.show_axes()

        # re-enable picking (Plotter reset)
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
        self.pending.append(p)
        self._draw_measure_points()

        if self.mode == self.MODE_MEASURE:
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
            if len(self.pending) < 3:
                self._update_hud(f"Ebene: Punkt {len(self.pending)}/3 gesetzt.")
                return
            if len(self.pending) == 3:
                pts = np.array(self.pending, dtype=float)
                self.pending = []
                self._set_plane(pts)

    def _draw_measure_lines(self):
        # Draw measurement lines without clearing the scene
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
        self._draw_measure_lines()  # redraw including plane
        self._update_hud("Plane set. Press [r] to align to +Z.")

    def _draw_plane_vis(self):
        if self.plane_actor is not None:
            try:
                self.pl.remove_actor(self.plane_actor, reset_camera=False)
            except Exception:
                pass
            self.plane_actor = None

        if self.plane_points is None or self.plane_normal is None:
            return

        # draw a translucent plane quad centered at plane points
        pts = self.plane_points
        n = self.plane_normal
        c = pts.mean(axis=0)

        u = normalize(pts[1] - pts[0])
        v = normalize(np.cross(n, u))

        # size based on mesh bounds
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

    # ---------- Actions ----------
    def _set_mode_measure(self):
        self.mode = self.MODE_MEASURE
        self.pending = []
        try:
            self.mode_measure_btn.GetRepresentation().SetState(1)
            self.mode_plane_btn.GetRepresentation().SetState(0)
        except Exception:
            pass
        self._update_hud("Mode set: MEASURE (2 points).")

    def _set_mode_plane(self):
        self.mode = self.MODE_PLANE
        self.pending = []
        try:
            self.mode_measure_btn.GetRepresentation().SetState(0)
            self.mode_plane_btn.GetRepresentation().SetState(1)
        except Exception:
            pass
        self._update_hud("Mode set: PLANE (3 points).")

    def _clear_measurements(self):
        self.pending = []
        self.measurements = []
        self.measure_pairs = []
        self._draw_measure_lines()
        self._update_hud("Measurements cleared.")

    def _clear_plane(self):
        self.pending = []
        self.plane_points = None
        self.plane_normal = None
        if self.plane_actor is not None:
            try:
                self.pl.remove_actor(self.plane_actor, reset_camera=False)
            except Exception:
                pass
            self.plane_actor = None
        self._draw_measure_lines()
        self._update_hud("Plane cleared.")

    def _clear_all(self):
        self.pending = []
        self.measurements = []
        self.measure_pairs = []
        self.plane_points = None
        self.plane_normal = None
        if self.plane_actor is not None:
            try:
                self.pl.remove_actor(self.plane_actor, reset_camera=False)
            except Exception:
                pass
            self.plane_actor = None
        self._draw_measure_lines()
        self._update_hud("All cleared.")

    # ---------- UI callbacks ----------
    def _on_mode_measure_btn(self, state):
        if state:
            self._set_mode_measure()
            try:
                self.mode_plane_btn.GetRepresentation().SetState(0)
            except Exception:
                pass

    def _on_mode_plane_btn(self, state):
        if state:
            self._set_mode_plane()
            try:
                self.mode_measure_btn.GetRepresentation().SetState(0)
            except Exception:
                pass

    def _on_apply_scale_btn(self, state):
        if state:
            self._apply_scale()
            try:
                self.scale_btn.GetRepresentation().SetState(0)
            except Exception:
                pass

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

    def _bind_keys(self):
        # key bindings
        self.pl.add_key_event("m", self._set_mode_measure)
        self.pl.add_key_event("p", self._set_mode_plane)
        self.pl.add_key_event("c", self._clear_all)
        self.pl.add_key_event("x", self._clear_measurements)
        self.pl.add_key_event("z", self._clear_plane)
        self.pl.add_key_event("a", self._apply_scale)
        self.pl.add_key_event("r", self._align_plane_to_z)
        self.pl.add_key_event("e", self._export_obj)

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

    def _apply_scale(self):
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

        # Scale about mesh center
        center = np.asarray(self.mesh.center)
        pts = self.mesh.points.copy()
        pts = (pts - center) * factor + center
        self.mesh.points = pts

        # reset measurements after scaling (since they change)
        self._clear_measurements()
        self._update_hud(f"Scaled mesh by factor {factor:.8f}. Measurements reset.")

    def _align_plane_to_z(self):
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

        # rotate plane points & normal too
        plane_pts = (self.plane_points - pivot) @ R.T + pivot
        self.plane_points = plane_pts
        self.plane_normal = normalize(R @ self.plane_normal)

        self._draw_measure_lines()
        self._update_hud("Aligned plane normal to +Z.")

    def _export_obj(self):
        if self.mesh is None:
            self._update_hud("No mesh loaded.")
            return

        base = "export_scaled"
        if self.path:
            base = os.path.splitext(os.path.basename(self.path))[0] + "_edited"

        out = os.path.join(os.path.dirname(self.path) if self.path else os.getcwd(), base + ".obj")
        # avoid overwrite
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

    def _set_known_length_prompt(self):
        # Simple terminal prompt (reliable). You can also hardcode it.
        try:
            val = input(f"Known length in mm (current {self.known_length_mm}): ").strip()
            if val:
                self.known_length_mm = float(val)
                self._update_hud("Known length updated.")
        except Exception:
            self._update_hud("Could not read input (terminal).")

    # ---------- Run ----------
    def show(self):
        self._update_hud("Ready.")
        self.pl.show()


def main():
    path = None
    if len(sys.argv) >= 2:
        path = sys.argv[1]
    else:
        root = tk.Tk()
        root.withdraw()
        path = filedialog.askopenfilename(
            title="OBJ auswählen",
            filetypes=[
                ("Wavefront OBJ", "*.obj"),
                ("Alle Dateien", "*.*"),
            ],
        )
        root.destroy()
        if not path:
            print("Kein File ausgewählt. Beende.")
            return

    tool = PVPickTool(path=path)
    tool.show()


if __name__ == "__main__":
    main()
