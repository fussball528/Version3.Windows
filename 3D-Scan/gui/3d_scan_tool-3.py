#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
3D OBJ Scanner Tool
Lädt OBJ-Dateien mit Textur, ermöglicht Skalierung über bekannte Distanzen
und Ebenenbestimmung durch Punktauswahl
"""

import open3d as o3d
import numpy as np
import tkinter as tk
from tkinter import filedialog
import copy


class CustomPointPicker:
    """Benutzerdefinierter Point Picker mit Maus-Interaktion"""
    
    def __init__(self, mesh):
        self.mesh = mesh
        self.picked_points = []
        self.vis = None
        self.markers = []
        self.num_points_needed = 0
        
    def pick_points(self, num_points, instruction):
        """Wähle Punkte durch Klicken auf das Mesh"""
        print(f"\n{'='*60}")
        print(f"{instruction}")
        print(f"{'='*60}")
        print(f"WICHTIG - NEUE METHODE:")
        print(f"  1. Klicke DOPPELT auf eine Stelle im Mesh")
        print(f"  2. Ein roter Marker erscheint")
        print(f"  3. Wiederhole für {num_points} Punkte")
        print(f"  4. Drücke Q wenn fertig (oder schließe Fenster)")
        print(f"")
        print(f"Aktuell: 0/{num_points} Punkte ausgewählt")
        print(f"{'='*60}\n")
        
        self.picked_points = []
        self.markers = []
        self.num_points_needed = num_points
        
        # Erstelle benutzerdefinierten Visualizer
        self.vis = o3d.visualization.VisualizerWithEditing()
        self.vis.create_window(window_name=instruction, width=1200, height=800)
        self.vis.add_geometry(self.mesh)
        
        # Render-Optionen
        opt = self.vis.get_render_option()
        opt.mesh_show_back_face = True
        opt.mesh_show_wireframe = False
        
        # Starte interaktive Schleife
        print("Warte auf Punktauswahl...")
        self.vis.run()
        
        # Hole ausgewählte Punkte vom Editing Mode
        picked_indices = self.vis.get_picked_points()
        self.vis.destroy_window()
        
        if len(picked_indices) > 0:
            vertices = np.asarray(self.mesh.vertices)
            self.picked_points = [vertices[idx] for idx in picked_indices]
            print(f"\n✓ {len(self.picked_points)} Punkte ausgewählt")
            for i, p in enumerate(self.picked_points):
                print(f"  Punkt {i+1}: [{p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}]")
        else:
            print(f"\n⚠ Keine Punkte ausgewählt")
        
        return self.picked_points


class ManualPointPicker:
    """Manuelle Punkt-Eingabe als Fallback"""
    
    def __init__(self, mesh):
        self.mesh = mesh
        self.picked_points = []
        
    def pick_points(self, num_points, instruction):
        """Manuelle Eingabe von Punktkoordinaten"""
        print(f"\n{'='*60}")
        print(f"{instruction}")
        print(f"{'='*60}")
        print(f"MANUELLE EINGABE")
        print(f"Bitte gib die Koordinaten für {num_points} Punkte ein")
        print(f"{'='*60}\n")
        
        # Zeige Mesh zur Orientierung
        print("Zeige Mesh zur Orientierung...")
        o3d.visualization.draw_geometries(
            [self.mesh],
            window_name="Mesh-Ansicht (zum Orientieren)",
            mesh_show_back_face=True
        )
        
        # Zeige Bounding Box Info
        bbox = self.mesh.get_axis_aligned_bounding_box()
        min_bound = bbox.min_bound
        max_bound = bbox.max_bound
        
        print(f"\nModell-Grenzen:")
        print(f"  X: {min_bound[0]:.2f} bis {max_bound[0]:.2f}")
        print(f"  Y: {min_bound[1]:.2f} bis {max_bound[1]:.2f}")
        print(f"  Z: {min_bound[2]:.2f} bis {max_bound[2]:.2f}")
        
        self.picked_points = []
        
        for i in range(num_points):
            print(f"\n--- Punkt {i+1}/{num_points} ---")
            try:
                x = float(input(f"X-Koordinate: "))
                y = float(input(f"Y-Koordinate: "))
                z = float(input(f"Z-Koordinate: "))
                
                point = np.array([x, y, z])
                self.picked_points.append(point)
                print(f"✓ Punkt {i+1} hinzugefügt: [{x:.2f}, {y:.2f}, {z:.2f}]")
                
            except ValueError:
                print("⚠ Ungültige Eingabe - überspringe Punkt")
        
        return self.picked_points


class InteractivePicker:
    """Verbesserte interaktive Punktauswahl mit mehreren Methoden"""
    
    def __init__(self, mesh):
        self.mesh = mesh
        self.picked_points = []
        
    def pick_points(self, num_points, instruction):
        """Wähle Punkte mit verbessertem VisualizerWithEditing"""
        print(f"\n{'='*60}")
        print(f"{instruction}")
        print(f"{'='*60}")
        
        # Frage nach Methode
        print("\nWie möchtest du Punkte auswählen?")
        print("  1 = Interaktiv (Doppelklick auf Mesh)")
        print("  2 = Manuell (Koordinaten eingeben)")
        
        choice = input("Wahl (1 oder 2, Enter für 1): ").strip() or "1"
        
        if choice == "2":
            picker = ManualPointPicker(self.mesh)
            return picker.pick_points(num_points, instruction)
        
        # Interaktive Methode
        print(f"\nINTERAKTIVE AUSWAHL:")
        print(f"{'='*60}")
        print(f"ANLEITUNG:")
        print(f"")
        print(f"  Open3D Point Picking Modus:")
        print(f"  ────────────────────────────────────")
        print(f"  1. Halte SHIFT gedrückt")
        print(f"  2. Klicke auf einen sichtbaren Punkt")
        print(f"  3. Der Punkt wird in der Konsole angezeigt")
        print(f"  4. Wiederhole für {num_points} Punkte")
        print(f"  5. Drücke Q oder schließe das Fenster")
        print(f"")
        print(f"  TIPP: Wenn Picking nicht funktioniert:")
        print(f"        - Starte das Programm neu und wähle Option 2")
        print(f"        - Oder drücke jetzt Strg+C und starte neu")
        print(f"")
        print(f"{'='*60}\n")
        
        # Erstelle dichten Punktwolke für besseres Picking
        print("Erstelle Punktwolke für besseres Picking...")
        
        # Sample Punkte vom Mesh
        pcd = self.mesh.sample_points_uniformly(number_of_points=50000)
        
        if self.mesh.has_vertex_colors():
            # Behalte Farben wenn vorhanden
            pass
        else:
            pcd.paint_uniform_color([0.5, 0.5, 0.5])
        
        print(f"✓ {len(pcd.points)} Punkte generiert")
        
        # Erstelle Visualizer mit Editing
        vis = o3d.visualization.VisualizerWithEditing()
        vis.create_window(window_name=instruction, width=1400, height=900)
        
        # Füge BEIDE hinzu - Mesh UND Punktwolke
        vis.add_geometry(self.mesh)
        vis.add_geometry(pcd)
        
        # Setze Render-Optionen
        opt = vis.get_render_option()
        opt.mesh_show_back_face = True
        opt.point_size = 8.0
        opt.mesh_show_wireframe = False
        opt.background_color = np.array([0.1, 0.1, 0.1])
        
        print(f"\n{'='*60}")
        print(f"Warte auf {num_points} Punkte...")
        print(f"SHIFT + Linksklick zum Auswählen")
        print(f"{'='*60}\n")
        
        # Starte Visualizer
        vis.run()
        
        # Hole ausgewählte Punkte
        picked_indices = vis.get_picked_points()
        vis.destroy_window()
        
        if len(picked_indices) == 0:
            print(f"\n⚠ Keine Punkte ausgewählt!")
            print(f"Möchtest du es manuell versuchen? (j/n): ", end="")
            if input().lower() in ['j', 'ja', 'y', 'yes']:
                picker = ManualPointPicker(self.mesh)
                return picker.pick_points(num_points, instruction)
            return []
        
        if len(picked_indices) != num_points:
            print(f"\n⚠ Warnung: {len(picked_indices)} Punkte ausgewählt, {num_points} erwartet")
        else:
            print(f"\n✓ {num_points} Punkte erfolgreich ausgewählt")
        
        # Konvertiere Indices zu 3D-Koordinaten (von der Punktwolke)
        points_array = np.asarray(pcd.points)
        self.picked_points = [points_array[idx] for idx in picked_indices]
        
        # Zeige ausgewählte Punkte
        for i, point in enumerate(self.picked_points):
            print(f"  Punkt {i+1}: [{point[0]:.2f}, {point[1]:.2f}, {point[2]:.2f}]")
        
        return self.picked_points


class OBJScanner:
    """Hauptklasse für 3D-Scan-Verarbeitung"""
    
    def __init__(self):
        self.mesh = None
        self.original_mesh = None
        self.scale_factor = 1.0
        self.reference_distance = 90.0  # mm
        
    def load_obj(self, filepath=None):
        """Lade OBJ-Datei mit Textur"""
        if filepath is None:
            root = tk.Tk()
            root.withdraw()
            filepath = filedialog.askopenfilename(
                title="Wähle OBJ-Datei",
                filetypes=[("OBJ files", "*.obj"), ("All files", "*.*")]
            )
            root.destroy()
        
        if not filepath:
            print("Keine Datei ausgewählt")
            return False
        
        print(f"Lade Datei: {filepath}")
        
        # Lade Mesh mit Textur
        self.mesh = o3d.io.read_triangle_mesh(filepath)
        
        if not self.mesh.has_vertices():
            print("Fehler: Konnte keine Vertices laden")
            return False
        
        # Berechne Normalen für bessere Visualisierung
        self.mesh.compute_vertex_normals()
        
        # Speichere Original
        self.original_mesh = copy.deepcopy(self.mesh)
        
        print(f"✓ Mesh geladen: {len(self.mesh.vertices)} Vertices, {len(self.mesh.triangles)} Triangles")
        
        if self.mesh.has_textures():
            print("✓ Texturen gefunden")
        
        return True
    
    def show_mesh(self, title="3D Mesh"):
        """Zeige das Mesh an"""
        if self.mesh is None:
            print("Kein Mesh geladen")
            return
        
        print(f"\nZeige Mesh: {title}")
        o3d.visualization.draw_geometries(
            [self.mesh],
            window_name=title,
            mesh_show_back_face=True
        )
    
    def calibrate_scale(self, num_measurements=1):
        """Skaliere das Modell basierend auf bekannten Distanzen"""
        if self.mesh is None:
            print("Kein Mesh geladen")
            return
        
        print(f"\n{'='*60}")
        print("SKALIERUNGS-KALIBRIERUNG")
        print(f"{'='*60}")
        print(f"Referenzdistanz: {self.reference_distance} mm")
        print(f"Anzahl Messungen: {num_measurements}")
        
        scale_factors = []
        
        for i in range(num_measurements):
            print(f"\n{'='*60}")
            print(f"Messung {i+1}/{num_measurements}")
            print(f"{'='*60}")
            
            picker = InteractivePicker(self.mesh)
            points = picker.pick_points(
                2, 
                f"Messung {i+1}: Wähle 2 Punkte mit {self.reference_distance}mm Abstand"
            )
            
            if len(points) != 2:
                print(f"⚠ Überspringe Messung {i+1} - nicht genug Punkte ausgewählt")
                continue
            
            # Berechne Distanz
            p1, p2 = np.array(points[0]), np.array(points[1])
            measured_distance = np.linalg.norm(p2 - p1)
            
            # Berechne Skalierungsfaktor
            scale = self.reference_distance / measured_distance
            scale_factors.append(scale)
            
            print(f"\n  Punkt 1: [{p1[0]:.2f}, {p1[1]:.2f}, {p1[2]:.2f}]")
            print(f"  Punkt 2: [{p2[0]:.2f}, {p2[1]:.2f}, {p2[2]:.2f}]")
            print(f"  Gemessene Distanz: {measured_distance:.4f} Einheiten")
            print(f"  Skalierungsfaktor: {scale:.6f}")
            print(f"  → Nach Skalierung: {measured_distance * scale:.2f} mm")
        
        if not scale_factors:
            print("\n⚠ Keine gültigen Messungen durchgeführt")
            return None
        
        # Mittelwert der Skalierungsfaktoren
        self.scale_factor = np.mean(scale_factors)
        std_dev = np.std(scale_factors) if len(scale_factors) > 1 else 0
        
        print(f"\n{'='*60}")
        print(f"ERGEBNIS:")
        print(f"{'='*60}")
        print(f"  Anzahl Messungen: {len(scale_factors)}")
        print(f"  Durchschnittlicher Skalierungsfaktor: {self.scale_factor:.6f}")
        if len(scale_factors) > 1:
            print(f"  Standardabweichung: {std_dev:.6f}")
            print(f"  Min: {min(scale_factors):.6f}")
            print(f"  Max: {max(scale_factors):.6f}")
        print(f"{'='*60}")
        
        # Wende Skalierung an
        self.mesh.scale(self.scale_factor, center=self.mesh.get_center())
        
        print("\n✓ Mesh wurde skaliert")
        
        return self.scale_factor
    
    def measure_distance(self):
        """Messe die Distanz zwischen zwei Punkten (zur Verifikation)"""
        if self.mesh is None:
            print("Kein Mesh geladen")
            return None
        
        print(f"\n{'='*60}")
        print("DISTANZ-MESSUNG")
        print(f"{'='*60}")
        print("Wähle 2 Punkte um die Distanz zu messen")
        
        picker = InteractivePicker(self.mesh)
        points = picker.pick_points(2, "Distanz-Messung: Wähle 2 Punkte")
        
        if len(points) != 2:
            print("⚠ Fehler: Genau 2 Punkte benötigt")
            return None
        
        # Berechne Distanz
        p1, p2 = np.array(points[0]), np.array(points[1])
        distance = np.linalg.norm(p2 - p1)
        
        print(f"\n{'='*60}")
        print(f"MESSERGEBNIS:")
        print(f"{'='*60}")
        print(f"  Punkt 1: [{p1[0]:.2f}, {p1[1]:.2f}, {p1[2]:.2f}]")
        print(f"  Punkt 2: [{p2[0]:.2f}, {p2[1]:.2f}, {p2[2]:.2f}]")
        print(f"  Distanz: {distance:.2f} mm")
        print(f"{'='*60}")
        
        # Visualisiere die Messpunkte
        self._visualize_measurement(points, distance)
        
        return distance
    
    def _visualize_measurement(self, points, distance):
        """Visualisiere die Messpunkte und Verbindungslinie"""
        # Erstelle Punktwolke für die 2 Punkte
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        pcd.paint_uniform_color([1, 0, 0])  # Rot
        
        # Erstelle Kugeln für die Punkte
        spheres = []
        for point in points:
            sphere = o3d.geometry.TriangleMesh.create_sphere(radius=2.0)
            sphere.translate(point)
            sphere.paint_uniform_color([1, 0, 0])  # Rot
            sphere.compute_vertex_normals()
            spheres.append(sphere)
        
        # Erstelle Linie zwischen Punkten
        line_set = o3d.geometry.LineSet()
        line_set.points = o3d.utility.Vector3dVector(points)
        line_set.lines = o3d.utility.Vector2iVector([[0, 1]])
        line_set.colors = o3d.utility.Vector3dVector([[0, 1, 0]])  # Grün
        
        # Zeige alles
        print(f"\nVisualisiere Messung: {distance:.2f} mm")
        geometries = [self.mesh, pcd, line_set] + spheres
        o3d.visualization.draw_geometries(
            geometries,
            window_name=f"Messung: {distance:.2f} mm",
            mesh_show_back_face=True
        )
    
    def define_plane(self):
        """Definiere eine Ebene durch 3 Punkte"""
        if self.mesh is None:
            print("Kein Mesh geladen")
            return None
        
        print(f"\n{'='*60}")
        print("EBENEN-DEFINITION")
        print(f"{'='*60}")
        
        picker = InteractivePicker(self.mesh)
        points = picker.pick_points(3, "Wähle 3 Punkte zur Ebenen-Definition")
        
        if len(points) != 3:
            print("⚠ Fehler: Genau 3 Punkte benötigt")
            return None
        
        # Konvertiere zu numpy arrays
        p1, p2, p3 = [np.array(p) for p in points]
        
        # Berechne Vektoren in der Ebene
        v1 = p2 - p1
        v2 = p3 - p1
        
        # Normalenvektor = Kreuzprodukt
        normal = np.cross(v1, v2)
        normal = normal / np.linalg.norm(normal)  # Normalisieren
        
        # Ebenengleichung: normal · (x - p1) = 0
        # oder: normal · x = d, wobei d = normal · p1
        d = np.dot(normal, p1)
        
        print(f"\n{'='*60}")
        print(f"EBENEN-INFORMATIONEN:")
        print(f"{'='*60}")
        print(f"  Punkt 1: [{p1[0]:.2f}, {p1[1]:.2f}, {p1[2]:.2f}]")
        print(f"  Punkt 2: [{p2[0]:.2f}, {p2[1]:.2f}, {p2[2]:.2f}]")
        print(f"  Punkt 3: [{p3[0]:.2f}, {p3[1]:.2f}, {p3[2]:.2f}]")
        print(f"")
        print(f"  Normalenvektor: [{normal[0]:.4f}, {normal[1]:.4f}, {normal[2]:.4f}]")
        print(f"")
        print(f"  Ebenengleichung:")
        print(f"  {normal[0]:.4f}·x + {normal[1]:.4f}·y + {normal[2]:.4f}·z = {d:.4f}")
        print(f"{'='*60}")
        
        # Visualisiere Ebene
        self._visualize_plane(points, normal, p1)
        
        return {
            'points': points,
            'normal': normal,
            'd': d,
            'equation': f"{normal[0]:.4f}x + {normal[1]:.4f}y + {normal[2]:.4f}z = {d:.4f}"
        }
    
    def _visualize_plane(self, points, normal, center):
        """Visualisiere die definierte Ebene"""
        # Erstelle Punktwolke für die 3 Punkte
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        pcd.paint_uniform_color([1, 0, 0])  # Rot
        
        # Erstelle Ebenen-Mesh (einfaches Rechteck)
        size = 100  # Größe der visualisierten Ebene
        
        # Finde zwei orthogonale Vektoren in der Ebene
        if abs(normal[2]) < 0.9:
            v1 = np.cross(normal, [0, 0, 1])
        else:
            v1 = np.cross(normal, [1, 0, 0])
        v1 = v1 / np.linalg.norm(v1) * size
        
        v2 = np.cross(normal, v1)
        v2 = v2 / np.linalg.norm(v2) * size
        
        # Erstelle Rechteck
        corners = [
            center + v1 + v2,
            center + v1 - v2,
            center - v1 - v2,
            center - v1 + v2
        ]
        
        plane_mesh = o3d.geometry.TriangleMesh()
        plane_mesh.vertices = o3d.utility.Vector3dVector(corners)
        plane_mesh.triangles = o3d.utility.Vector3iVector([[0, 1, 2], [0, 2, 3]])
        plane_mesh.paint_uniform_color([0, 1, 0])  # Grün
        plane_mesh.compute_vertex_normals()
        
        # Zeige Mesh + Ebene + Punkte
        print("\nVisualisiere Ebene (grün) und ausgewählte Punkte (rot)...")
        o3d.visualization.draw_geometries(
            [self.mesh, plane_mesh, pcd],
            window_name="Definierte Ebene",
            mesh_show_back_face=True
        )
    
    def save_mesh(self, filepath=None):
        """Speichere das skalierte Mesh"""
        if self.mesh is None:
            print("Kein Mesh geladen")
            return
        
        if filepath is None:
            root = tk.Tk()
            root.withdraw()
            filepath = filedialog.asksaveasfilename(
                title="Speichere OBJ-Datei",
                defaultextension=".obj",
                filetypes=[("OBJ files", "*.obj"), ("All files", "*.*")]
            )
            root.destroy()
        
        if not filepath:
            print("Speichern abgebrochen")
            return
        
        o3d.io.write_triangle_mesh(filepath, self.mesh)
        print(f"✓ Mesh gespeichert: {filepath}")


def main():
    """Hauptprogramm"""
    print("="*60)
    print("3D OBJ SCANNER TOOL")
    print("="*60)
    
    scanner = OBJScanner()
    
    # 1. Lade OBJ
    if not scanner.load_obj():
        return
    
    # 2. Zeige Original
    scanner.show_mesh("Original Mesh")
    
    # 3. Skalierung
    print("\n" + "="*60)
    print("SKALIERUNG")
    print("="*60)
    print("Möchtest du das Mesh skalieren?")
    num_measurements_input = input("Anzahl der Messungen (0 = überspringen, empfohlen: 2-3): ")
    
    try:
        num_measurements = int(num_measurements_input)
        if num_measurements > 0:
            scanner.calibrate_scale(num_measurements)
            # Zeige skaliertes Mesh
            scanner.show_mesh("Skaliertes Mesh")
    except ValueError:
        print("⚠ Ungültige Eingabe - überspringe Skalierung")
    
    # 4. Zusätzliche Messungen (optional)
    while True:
        print("\n" + "="*60)
        print("Möchtest du eine Distanz messen? (j/n): ", end="")
        if input().lower() not in ['j', 'ja', 'y', 'yes']:
            break
        scanner.measure_distance()
    
    # 5. Ebenen-Definition
    print("\n" + "="*60)
    print("Möchtest du eine Ebene definieren? (j/n): ", end="")
    if input().lower() in ['j', 'ja', 'y', 'yes']:
        plane_info = scanner.define_plane()
        if plane_info:
            print("\n✓ Ebene erfolgreich definiert")
    
    # 6. Speichern
    print("\n" + "="*60)
    print("Möchtest du das Mesh speichern? (j/n): ", end="")
    if input().lower() in ['j', 'ja', 'y', 'yes']:
        scanner.save_mesh()
    
    print("\n" + "="*60)
    print("✓ FERTIG!")
    print("="*60)


if __name__ == "__main__":
    main()
