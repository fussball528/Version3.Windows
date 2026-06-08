import os
import sys
import numpy as np
import open3d as o3d
import open3d.visualization.gui as gui
import open3d.visualization.rendering as rendering

try:
    import tkinter as tk
    from tkinter import filedialog
    HAS_TK = True
except Exception:
    HAS_TK = False

if sys.platform == "darwin":
    # Tk on macOS can crash with certain Python/Tk builds (NSApplication macOSVersion selector).
    HAS_TK = False


def _normalize(v: np.ndarray, eps=1e-12) -> np.ndarray:
    n = np.linalg.norm(v)
    if not np.isfinite(n) or n < eps:
        return v
    return v / n


def rotation_matrix_from_vectors(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Returns R such that R @ a = b (both 3D)."""
    a = _normalize(a)
    b = _normalize(b)
    v = np.cross(a, b)
    c = float(np.dot(a, b))
    s = float(np.linalg.norm(v))

    if s < 1e-12:
        if c > 0:
            return np.eye(3)
        axis = np.array([1.0, 0.0, 0.0])
        if abs(a[0]) > 0.9:
            axis = np.array([0.0, 1.0, 0.0])
        axis = _normalize(np.cross(a, axis))
        K = np.array([[0, -axis[2], axis[1]],
                      [axis[2], 0, -axis[0]],
                      [-axis[1], axis[0], 0]])
        return np.eye(3) + 2.0 * (K @ K)

    K = np.array([[0, -v[2], v[1]],
                  [v[2], 0, -v[0]],
                  [-v[1], v[0], 0]])
    R = np.eye(3) + K + (K @ K) * ((1.0 - c) / (s * s))
    return R


class MeshToolApp:
    MODE_MEASURE = "measure"
    MODE_PLANE = "plane"

    def __init__(self):
        self.app = gui.Application.instance
        self.app.initialize()
        self.window = self.app.create_window("OBJ Skalierung + Ebene (Open3D 0.19)", 1280, 800)

        # --- State ---
        self.mesh_path = None
        self.mesh = None  # o3d.geometry.TriangleMesh
        self.model = None  # o3d.visualization.rendering.TriangleMeshModel
        self.model_name = "__model__"

        self.last_dir = os.path.expanduser("~")
        self.bounds_diag = None

        self.scene = rendering.Open3DScene(self.window.renderer)

        # Raycasting
        self.tmesh = None
        self.raycast_scene = None
        self.mesh_geo_id = None

        # Geometry names
        self.lines_name = "__measure_lines__"
        self.plane_vis_name = "__plane_vis__"
        self.ray_name = "__pick_ray__"
        self.points_prefix = "__pick_point__"
        self.point_names = []

        # Modes + picks
        self.mode = self.MODE_MEASURE
        self.pending_points = []
        self.measurements = []
        self.measure_pairs = []
        self.plane_points = None
        self.plane_normal = None

        # Picking behavior
        # Erstmal ohne SHIFT, damit du sicher picken kannst.
        # Wenn es läuft: True -> False, dann nur SHIFT+Klick.
        self.PICK_ALLOW_WITHOUT_SHIFT = True

        # Debug ray immer anzeigen (hilft bei "kein Treffer")
        self.PICK_DEBUG_RAY = True

        # Y-Flip wird automatisch getestet (siehe _hit_test), hier nichts nötig.
        # Diese Option bleibt nur für andere Stellen.
        self.PICK_FLIP_Y = False

        # Material
        self.mesh_material = rendering.MaterialRecord()
        self.mesh_material.shader = "defaultLit"
        self.mesh_material.base_color = [1.0, 1.0, 1.0, 1.0]

        self._build_ui()
        self._bind_events()
        self._set_status("Lade ein OBJ. Klick setzt Punkte. (Debug-Ray ist an)")

    # ---------------- UI ----------------
    def _build_ui(self):
        self.scene_widget = gui.SceneWidget()
        self.scene_widget.scene = self.scene
        self.scene_widget.set_view_controls(gui.SceneWidget.Controls.ROTATE_CAMERA)

        self.panel = gui.Vert(0, gui.Margins(10, 10, 10, 10))

        btn_row = gui.Horiz(8)
        self.btn_load = gui.Button("OBJ laden")
        self.btn_export = gui.Button("OBJ exportieren")
        btn_row.add_child(self.btn_load)
        btn_row.add_child(self.btn_export)
        self.panel.add_child(btn_row)

        self.panel.add_child(gui.Label(""))

        self.panel.add_child(gui.Label("Modus"))
        mode_row = gui.Horiz(8)
        self.btn_mode_measure = gui.Button("Strecken messen (2 Klicks)")
        self.btn_mode_plane = gui.Button("Ebene wählen (3 Klicks)")
        mode_row.add_child(self.btn_mode_measure)
        mode_row.add_child(self.btn_mode_plane)
        self.panel.add_child(mode_row)

        self.panel.add_child(gui.Label(""))

        self.panel.add_child(gui.Label("Skalierung"))
        self.known_len = gui.NumberEdit(gui.NumberEdit.DOUBLE)
        self.known_len.set_value(100.0)
        self.known_len.set_limits(0.000001, 1e12)
        if hasattr(self.known_len, "set_precision"):
            self.known_len.set_precision(6)

        known_row = gui.Horiz(8)
        known_row.add_child(gui.Label("Bekanntes Maß (mm):"))
        known_row.add_stretch()
        known_row.add_child(self.known_len)
        self.panel.add_child(known_row)

        self.lbl_mean = gui.Label("Mittelwert Messungen: –")
        self.lbl_factor = gui.Label("Skalierungsfaktor: –")
        self.panel.add_child(self.lbl_mean)
        self.panel.add_child(self.lbl_factor)

        scale_row = gui.Horiz(8)
        self.btn_apply_scale = gui.Button("Skalierung anwenden")
        self.btn_clear_meas = gui.Button("Messungen löschen")
        scale_row.add_child(self.btn_apply_scale)
        scale_row.add_child(self.btn_clear_meas)
        self.panel.add_child(scale_row)

        self.panel.add_child(gui.Label(""))

        self.panel.add_child(gui.Label("Ebene (3 Punkte)"))
        self.lbl_plane = gui.Label("Ebene: –")
        self.panel.add_child(self.lbl_plane)

        plane_row = gui.Horiz(8)
        self.btn_align_plane = gui.Button("Ebene -> +Z ausrichten")
        self.btn_clear_plane = gui.Button("Ebene löschen")
        plane_row.add_child(self.btn_align_plane)
        plane_row.add_child(self.btn_clear_plane)
        self.panel.add_child(plane_row)

        self.panel.add_child(gui.Label(""))

        self.panel.add_child(gui.Label("Messungen (Mesh-Einheit)"))
        self.meas_text = gui.TextEdit()
        self.meas_text.text_value = ""
        self.meas_text.enabled = False
        self.panel.add_child(self.meas_text)

        self.panel.add_child(gui.Label(""))

        self.status = gui.Label("Status: –")
        self.panel.add_child(self.status)

        self.panel_width = 720
        self.window.add_child(self.scene_widget)
        self.window.add_child(self.panel)
        self.window.set_on_layout(self._on_layout)

        self.scene.set_background([0.07, 0.07, 0.08, 1.0])
        self.scene.set_lighting(rendering.Open3DScene.LightingProfile.NO_SHADOWS, [0.577, -0.577, -0.577])
        self.scene.scene.enable_sun_light(True)
        self.scene.show_axes(True)

    def _bind_events(self):
        self.btn_load.set_on_clicked(self._on_load_clicked)
        self.btn_export.set_on_clicked(self._on_export_clicked)

        self.btn_mode_measure.set_on_clicked(lambda: self._set_mode(self.MODE_MEASURE))
        self.btn_mode_plane.set_on_clicked(lambda: self._set_mode(self.MODE_PLANE))

        self.btn_apply_scale.set_on_clicked(self._on_apply_scale)
        self.btn_clear_meas.set_on_clicked(self._clear_measurements)

        self.btn_align_plane.set_on_clicked(self._on_align_plane_to_z)
        self.btn_clear_plane.set_on_clicked(self._clear_plane)

        self.scene_widget.set_on_mouse(self._on_mouse)

    def _on_layout(self, layout_context):
        r = self.window.content_rect
        min_scene = 220
        panel_w = min(self.panel_width, max(440, r.width - min_scene))
        scene_w = max(min_scene, r.width - panel_w)
        self.scene_widget.frame = gui.Rect(r.x, r.y, scene_w, r.height)
        self.panel.frame = gui.Rect(r.x + scene_w, r.y, panel_w, r.height)

    def _set_status(self, txt: str):
        self.status.text = f"Status: {txt}"

    def _set_mode(self, mode: str):
        self.mode = mode
        self.pending_points = []
        self._draw_pick_points()
        if mode == self.MODE_MEASURE:
            self._set_status("Streckenmodus: 2 Klicks pro Messung.")
        else:
            self._set_status("Ebenenmodus: 3 Klicks setzen eine Ebene.")

    # ---------------- Load / Export ----------------
    def _on_load_clicked(self):
        if HAS_TK:
            filename = self._pick_file_os_dialog()
            if filename:
                self._load_mesh(filename)
            return

        dlg = gui.FileDialog(gui.FileDialog.OPEN, "Datei auswählen", self.window.theme)
        dlg.add_filter(".obj", "Wavefront OBJ")
        dlg.add_filter(".glb", "glTF Binary (.glb)")
        dlg.add_filter(".gltf", "glTF (.gltf)")
        dlg.add_filter("", "Alle Dateien")
        dlg.set_on_cancel(self._on_dialog_cancel)
        dlg.set_on_done(self._on_dialog_load_done)
        self.window.show_dialog(dlg)

    def _on_dialog_cancel(self):
        self.window.close_dialog()

    def _on_dialog_load_done(self, filename):
        self.window.close_dialog()
        self._load_mesh(filename)

    def _pick_file_os_dialog(self):
        if not HAS_TK:
            return None
        root = tk.Tk()
        root.withdraw()
        file_path = filedialog.askopenfilename(
            title="Datei auswählen",
            initialdir=self.last_dir if self.last_dir else None,
            filetypes=[
                ("Wavefront OBJ", "*.obj"),
                ("glTF Binary", "*.glb"),
                ("glTF", "*.gltf"),
                ("Alle Dateien", "*.*"),
            ],
        )
        root.destroy()
        return file_path if file_path else None

    def _load_mesh(self, path: str):
        if not os.path.isfile(path):
            self._set_status("Datei nicht gefunden.")
            return

        model = None
        try:
            model = o3d.io.read_triangle_model(path)
        except Exception:
            model = None

        mesh = None
        if model is not None and hasattr(model, "meshes") and len(model.meshes) > 0:
            mesh = self._model_to_mesh(model)

        if mesh is None:
            mesh = o3d.io.read_triangle_mesh(path)

        if mesh is None or len(mesh.vertices) == 0:
            self._set_status("Konnte Mesh nicht laden (keine Vertices).")
            return

        mesh.compute_vertex_normals()
        self.mesh = mesh
        self.model = model
        self.mesh_path = path
        self.last_dir = os.path.dirname(path)

        self._clear_measurements()
        self._clear_plane()

        self._reset_scene()
        self._prepare_raycast()

        bounds = self.mesh.get_axis_aligned_bounding_box()
        extent = bounds.get_extent()
        tri_count = len(self.mesh.triangles)
        vert_count = len(self.mesh.vertices)
        surf_note = "Texturen" if self.model is not None else "Grau"
        self._set_status(
            f"Geladen: {os.path.basename(path)} | V={vert_count} T={tri_count} "
            f"| Extent=({extent[0]:.3g}, {extent[1]:.3g}, {extent[2]:.3g}) | Oberfläche: {surf_note}"
        )

    def _on_export_clicked(self):
        if self.mesh is None:
            self._set_status("Kein Mesh geladen.")
            return

        export_path = self._get_default_export_path()
        if export_path is None:
            dlg = gui.FileDialog(gui.FileDialog.SAVE, "OBJ speichern", self.window.theme)
            dlg.add_filter(".obj", "Wavefront OBJ")
            dlg.set_on_cancel(self._on_dialog_cancel)
            dlg.set_on_done(self._on_dialog_save_done)
            self.window.show_dialog(dlg)
            return

        ok = o3d.io.write_triangle_mesh(export_path, self.mesh, write_triangle_uvs=True)
        name = os.path.basename(export_path)
        self._set_status(f"Export OK: {name}" if ok else "Export fehlgeschlagen.")

    def _on_dialog_save_done(self, filename):
        self.window.close_dialog()
        if not filename.lower().endswith(".obj"):
            filename += ".obj"
        ok = o3d.io.write_triangle_mesh(filename, self.mesh, write_triangle_uvs=True)
        self._set_status("Export OK." if ok else "Export fehlgeschlagen.")

    def _get_default_export_path(self):
        if not self.mesh_path:
            return None
        folder = os.path.dirname(self.mesh_path)
        base = os.path.splitext(os.path.basename(self.mesh_path))[0]
        candidate = os.path.join(folder, f"{base}_scaled.obj")
        if not os.path.exists(candidate):
            return candidate
        idx = 2
        while True:
            candidate = os.path.join(folder, f"{base}_scaled_{idx}.obj")
            if not os.path.exists(candidate):
                return candidate
            idx += 1

    def _model_to_mesh(self, model) -> o3d.geometry.TriangleMesh | None:
        verts_list = []
        tris_list = []
        v_offset = 0
        for info in model.meshes:
            m = info.mesh
            v = np.asarray(m.vertices)
            t = np.asarray(m.triangles)
            if v.size == 0 or t.size == 0:
                continue
            verts_list.append(v)
            tris_list.append(t + v_offset)
            v_offset += v.shape[0]
        if len(verts_list) == 0:
            return None
        verts = np.vstack(verts_list)
        tris = np.vstack(tris_list) if len(tris_list) > 0 else np.zeros((0, 3), dtype=np.int32)
        mesh = o3d.geometry.TriangleMesh()
        mesh.vertices = o3d.utility.Vector3dVector(verts)
        mesh.triangles = o3d.utility.Vector3iVector(tris)
        return mesh

    # ---------------- Scene / Camera ----------------
    def _reset_scene(self):
        self.scene.clear_geometry()
        self._remove_measure_lines()
        self._remove_plane_vis()
        self._remove_pick_ray()
        self._remove_pick_points()

        if self.mesh is None:
            return

        if self.model is not None:
            self.scene.add_model(self.model_name, self.model)
        else:
            self.scene.add_geometry("mesh", self.mesh, self.mesh_material)

        bounds = self.mesh.get_axis_aligned_bounding_box()
        extent = bounds.get_extent()
        self.bounds_diag = float(np.linalg.norm(extent))

        if np.max(extent) < 1e-6:
            center = bounds.get_center()
            eps = 1.0
            bounds = o3d.geometry.AxisAlignedBoundingBox(center - [eps, eps, eps], center + [eps, eps, eps])

        center = bounds.get_center()
        self.scene_widget.setup_camera(60.0, bounds, center)

        diag = float(np.linalg.norm(bounds.get_extent()))
        dist = max(diag * 2.0, 1.0)
        eye = np.array(center, dtype=np.float32) + np.array([0.0, 0.0, dist], dtype=np.float32)
        self.scene_widget.look_at(np.array(center, dtype=np.float32), eye, np.array([0.0, 1.0, 0.0], dtype=np.float32))
        self.scene_widget.force_redraw()

        self._draw_measure_lines()
        self._draw_plane_vis()
        self._draw_pick_points()

    def _prepare_raycast(self):
        if self.mesh is None:
            self.tmesh = None
            self.raycast_scene = None
            self.mesh_geo_id = None
            return
        self.tmesh = o3d.t.geometry.TriangleMesh.from_legacy(self.mesh)
        self.raycast_scene = o3d.t.geometry.RaycastingScene()
        self.mesh_geo_id = self.raycast_scene.add_triangles(self.tmesh)

    # ---------------- Picking (Raycast-only, robust) ----------------
    def _on_mouse(self, event):
        if self.mesh is None:
            return gui.Widget.EventCallbackResult.IGNORED

        if event.type != gui.MouseEvent.Type.BUTTON_DOWN:
            return gui.Widget.EventCallbackResult.IGNORED

        # SHIFT optional
        is_shift = False
        if hasattr(event, "is_shift_down"):
            is_shift = bool(event.is_shift_down)
        elif hasattr(event, "modifiers"):
            try:
                is_shift = bool(event.modifiers & gui.KeyModifier.SHIFT)
            except Exception:
                is_shift = False

        if (not self.PICK_ALLOW_WITHOUT_SHIFT) and (not is_shift):
            return gui.Widget.EventCallbackResult.IGNORED

        # In Open3D 0.19/mac sind event.x/y häufig WINDOW coords -> convert to widget-local.
        fx, fy = self.scene_widget.frame.x, self.scene_widget.frame.y
        local_x = event.x - fx
        local_y = event.y - fy

        # Only when inside widget
        if (local_x < 0 or local_y < 0 or
                local_x >= self.scene_widget.frame.width or local_y >= self.scene_widget.frame.height):
            return gui.Widget.EventCallbackResult.IGNORED

        hit = self._hit_test(local_x, local_y)
        if hit is None:
            self._set_status("Kein Treffer. (Debug-Ray sollte sichtbar sein)")
            return gui.Widget.EventCallbackResult.HANDLED

        self._handle_pick(hit)
        return gui.Widget.EventCallbackResult.HANDLED

    def _hit_test(self, x, y):
        """
        Robust raycast pick for Open3D 0.19 on macOS:
        - x,y must be SceneWidget-local coords (logical units)
        - uses window.scaling for HiDPI framebuffer pixels
        - tries both Y directions (flip/no flip)
        - draws debug ray each attempt (if PICK_DEBUG_RAY)
        """
        if self.raycast_scene is None or self.mesh is None:
            return None

        w_log = int(self.scene_widget.frame.width)
        h_log = int(self.scene_widget.frame.height)
        if w_log <= 2 or h_log <= 2:
            return None

        s = float(getattr(self.window, "scaling", 1.0))
        w_px = max(2, int(round(w_log * s)))
        h_px = max(2, int(round(h_log * s)))

        cam = self.scene_widget.scene.camera

        def cast(px, py):
            px = min(max(px, 0.0), w_px - 1.0)
            py = min(max(py, 0.0), h_px - 1.0)

            p_near = np.asarray(cam.unproject(px, py, 0.0, w_px, h_px), dtype=np.float32)
            p_far = np.asarray(cam.unproject(px, py, 1.0, w_px, h_px), dtype=np.float32)

            origin = p_near
            direction = p_far - p_near
            n = float(np.linalg.norm(direction))
            if not np.isfinite(n) or n < 1e-12:
                return None, origin, direction

            direction = (direction / n).astype(np.float32)

            rays = o3d.core.Tensor(
                np.hstack([origin, direction]).reshape((1, 6)),
                dtype=o3d.core.Dtype.Float32,
            )
            ans = self.raycast_scene.cast_rays(rays)
            t_hit = float(ans["t_hit"].numpy()[0])

            if not np.isfinite(t_hit):
                return None, origin, direction

            hit = (origin + direction * t_hit).astype(np.float64)
            return hit, origin, direction

        px = float(x) * s
        py = float(y) * s

        candidates = [
            (px, py),
            (px, (h_px - 1.0) - py),
        ]

        for (pxc, pyc) in candidates:
            hit, origin, direction = cast(pxc, pyc)

            if self.PICK_DEBUG_RAY:
                self._draw_pick_ray(origin.astype(np.float64), direction.astype(np.float64), hit)

            if hit is not None:
                return hit

        return None

    def _draw_pick_ray(self, origin: np.ndarray, direction: np.ndarray, hit: np.ndarray | None):
        self._remove_pick_ray()
        length = self.bounds_diag if (self.bounds_diag and self.bounds_diag > 0) else 1.0
        end = hit if hit is not None else (origin + direction * length)

        ls = o3d.geometry.LineSet(
            points=o3d.utility.Vector3dVector(np.array([origin, end], dtype=np.float64)),
            lines=o3d.utility.Vector2iVector(np.array([[0, 1]], dtype=np.int32)),
        )
        mat = rendering.MaterialRecord()
        mat.shader = "unlitLine"
        mat.line_width = 2.0
        mat.base_color = [1.0, 0.2, 0.2, 1.0]
        self.scene.add_geometry(self.ray_name, ls, mat)

    def _remove_pick_ray(self):
        try:
            self.scene.remove_geometry(self.ray_name)
        except Exception:
            pass

    # ---------------- Visualization helpers ----------------
    def _remove_pick_points(self):
        for name in self.point_names:
            try:
                self.scene.remove_geometry(name)
            except Exception:
                pass
        self.point_names = []

    def _draw_pick_points(self):
        self._remove_pick_points()
        if self.mesh is None:
            return

        pts = []
        for (p0, p1) in self.measure_pairs:
            pts.append(p0)
            pts.append(p1)
        pts.extend(self.pending_points)

        if self.plane_points is not None:
            for p in self.plane_points:
                pts.append(np.asarray(p, dtype=np.float64))

        if len(pts) == 0:
            return

        diag = self.bounds_diag if (self.bounds_diag and self.bounds_diag > 0) else 1.0
        radius = max(diag * 0.001, 0.0007)

        mat = rendering.MaterialRecord()
        mat.shader = "defaultUnlit"
        mat.base_color = [1.0, 0.2, 0.2, 1.0]

        for i, p in enumerate(pts):
            sphere = o3d.geometry.TriangleMesh.create_sphere(radius=radius)
            sphere.compute_vertex_normals()
            sphere.translate(np.asarray(p), relative=False)
            name = f"{self.points_prefix}_{i}"
            self.scene.add_geometry(name, sphere, mat)
            self.point_names.append(name)

    # ---------------- Measurement / Plane logic ----------------
    def _handle_pick(self, p: np.ndarray):
        self.pending_points.append(p)

        if self.mode == self.MODE_MEASURE:
            if len(self.pending_points) == 1:
                self._set_status("Messung: Punkt A gesetzt. Wähle Punkt B.")
            elif len(self.pending_points) == 2:
                p0, p1 = self.pending_points
                d = float(np.linalg.norm(p1 - p0))
                self.measurements.append(d)
                self.measure_pairs.append((p0, p1))
                self.pending_points = []
                self._update_measure_ui()
                self._draw_measure_lines()
                self._set_status(f"Messung hinzugefügt: {d:.6f} (Mesh-Einheit).")
            self._draw_pick_points()
        else:
            if len(self.pending_points) < 3:
                self._set_status(f"Ebene: Punkt {len(self.pending_points)}/3 gesetzt.")
            if len(self.pending_points) == 3:
                pts = np.array(self.pending_points, dtype=np.float64)
                self.pending_points = []
                self._set_plane_from_points(pts)
            self._draw_pick_points()

    def _update_measure_ui(self):
        if len(self.measurements) == 0:
            self.meas_text.text_value = ""
            self.lbl_mean.text = "Mittelwert Messungen: –"
            self.lbl_factor.text = "Skalierungsfaktor: –"
            return

        mean_val = float(np.mean(self.measurements))
        known = float(self._get_number_value(self.known_len))
        factor = known / mean_val if mean_val > 0 else float("nan")

        lines = [f"{i}) {d:.6f}" for i, d in enumerate(self.measurements, 1)]
        lines += ["—" * 24,
                  f"Mittelwert: {mean_val:.6f}",
                  f"Bekannt:   {known:.6f}",
                  f"Faktor:    {factor:.8f}"]
        self.meas_text.text_value = "\n".join(lines)

        self.lbl_mean.text = f"Mittelwert Messungen: {mean_val:.6f}"
        self.lbl_factor.text = f"Skalierungsfaktor: {factor:.8f}"

    def _get_number_value(self, num_edit: gui.NumberEdit) -> float:
        if hasattr(num_edit, "get_value"):
            return float(num_edit.get_value())
        if hasattr(num_edit, "double_value"):
            return float(num_edit.double_value)
        if hasattr(num_edit, "int_value"):
            return float(num_edit.int_value)
        return float("nan")

    def _clear_measurements(self):
        self.pending_points = []
        self.measurements = []
        self.measure_pairs = []
        self._update_measure_ui()
        self._remove_measure_lines()
        self._draw_pick_points()

    def _draw_measure_lines(self):
        self._remove_measure_lines()
        if len(self.measure_pairs) == 0:
            return

        points = []
        lines = []
        idx = 0
        for (p0, p1) in self.measure_pairs:
            points.append(p0)
            points.append(p1)
            lines.append([idx, idx + 1])
            idx += 2

        ls = o3d.geometry.LineSet(
            points=o3d.utility.Vector3dVector(np.array(points)),
            lines=o3d.utility.Vector2iVector(np.array(lines, dtype=np.int32)),
        )
        mat = rendering.MaterialRecord()
        mat.shader = "unlitLine"
        mat.line_width = 2.0
        self.scene.add_geometry(self.lines_name, ls, mat)

    def _remove_measure_lines(self):
        try:
            self.scene.remove_geometry(self.lines_name)
        except Exception:
            pass

    def _set_plane_from_points(self, pts: np.ndarray):
        v1 = pts[1] - pts[0]
        v2 = pts[2] - pts[0]
        n = np.cross(v1, v2)
        if np.linalg.norm(n) < 1e-9:
            self._set_status("Ebene ungültig: Punkte sind (fast) kollinear.")
            return
        n = _normalize(n)

        self.plane_points = pts
        self.plane_normal = n
        self.lbl_plane.text = f"Ebene gesetzt. Normal: [{n[0]:.4f}, {n[1]:.4f}, {n[2]:.4f}]"
        self._draw_plane_vis()
        self._set_status("Ebene gesetzt. Optional: 'Ebene -> +Z ausrichten'.")

    def _draw_plane_vis(self):
        self._remove_plane_vis()
        if self.plane_points is None or self.mesh is None:
            return

        p0, p1, p2 = self.plane_points
        center = (p0 + p1 + p2) / 3.0
        u = _normalize(p1 - p0)
        n = self.plane_normal
        v = _normalize(np.cross(n, u))

        bb = self.mesh.get_axis_aligned_bounding_box()
        diag = np.linalg.norm(bb.get_extent())
        size = max(diag * 0.15, 10.0)

        corners = np.array([
            center + (u + v) * size,
            center + (u - v) * size,
            center + (-u - v) * size,
            center + (-u + v) * size,
        ], dtype=np.float64)

        plane = o3d.geometry.TriangleMesh()
        plane.vertices = o3d.utility.Vector3dVector(corners)
        plane.triangles = o3d.utility.Vector3iVector(np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int32))
        plane.compute_vertex_normals()

        mat = rendering.MaterialRecord()
        mat.shader = "defaultLitTransparency"
        mat.base_color = [0.2, 0.6, 1.0, 0.25]
        self.scene.add_geometry(self.plane_vis_name, plane, mat)

    def _remove_plane_vis(self):
        try:
            self.scene.remove_geometry(self.plane_vis_name)
        except Exception:
            pass

    def _clear_plane(self):
        self.pending_points = []
        self.plane_points = None
        self.plane_normal = None
        self.lbl_plane.text = "Ebene: –"
        self._remove_plane_vis()
        self._draw_pick_points()

    def _on_align_plane_to_z(self):
        if self.mesh is None:
            self._set_status("Kein Mesh geladen.")
            return
        if self.plane_points is None or self.plane_normal is None:
            self._set_status("Keine Ebene gesetzt (3 Punkte klicken).")
            return

        target = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        R = rotation_matrix_from_vectors(self.plane_normal, target)

        pivot = self.plane_points[0].copy()
        verts = np.asarray(self.mesh.vertices)
        verts = (verts - pivot) @ R.T + pivot
        self.mesh.vertices = o3d.utility.Vector3dVector(verts)
        self.mesh.compute_vertex_normals()

        pts_rot = (self.plane_points - pivot) @ R.T + pivot
        self.plane_points = pts_rot
        self.plane_normal = _normalize((R @ self.plane_normal.reshape(3, 1)).reshape(3))

        self._prepare_raycast()
        self._reset_scene()

        self.lbl_plane.text = (
            f"Ebene ausgerichtet. Normal: [{self.plane_normal[0]:.4f}, "
            f"{self.plane_normal[1]:.4f}, {self.plane_normal[2]:.4f}]"
        )
        self._set_status("Mesh rotiert: Ebenennormale ist jetzt +Z.")

    def _on_apply_scale(self):
        if self.mesh is None:
            self._set_status("Kein Mesh geladen.")
            return
        if len(self.measurements) == 0:
            self._set_status("Keine Messungen vorhanden (2 Punkte klicken).")
            return

        mean_val = float(np.mean(self.measurements))
        if mean_val <= 0:
            self._set_status("Ungültiger Mittelwert.")
            return

        known = float(self._get_number_value(self.known_len))
        factor = known / mean_val

        center = self.mesh.get_center()
        self.mesh.scale(factor, center=center)
        self.mesh.compute_vertex_normals()

        self._prepare_raycast()
        self._reset_scene()

        self._clear_measurements()
        self._set_status(f"Skalierung angewendet: Faktor {factor:.8f}. (Messungen zurückgesetzt)")

    def run(self):
        self.app.run()


if __name__ == "__main__":
    MeshToolApp().run()
