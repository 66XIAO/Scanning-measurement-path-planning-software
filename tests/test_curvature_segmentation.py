import math
from dataclasses import replace
from pathlib import Path
import tempfile
import unittest
from unittest import mock

from OCC.Core.BRep import BRep_Builder, BRep_Tool
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_Transform
from OCC.Core.BRepClass import BRepClass_FaceClassifier
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeSphere
from OCC.Core.BRepMesh import BRepMesh_IncrementalMesh
from OCC.Core.Geom import Geom_BezierSurface
from OCC.Core.TColgp import TColgp_Array2OfPnt
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_IN, TopAbs_ON, TopAbs_WIRE
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopLoc import TopLoc_Location
from OCC.Core.gp import gp_Ax1, gp_Ax2, gp_Ax3, gp_Cylinder, gp_Dir, gp_Pln, gp_Pnt, gp_Trsf

from curvature_segmentation import (
    CurvatureConfig, SegmentationCancelled, _FaceGeometry,
    recommend_curvature_config, segment_curvature_adaptive,
)
from geometry import calculate_face_normal, generate_face_obb
from renderer import (_build_adaptive_boundary_compound, _display_adaptive_boundaries,
                      _clear_adaptive_boundary_cache)
from state import AppState
from viewpoint_sampling import TrimmedSurface
from viewpoints import build_candidate_viewpoints, build_center_viewpoints
from workstation_io import capture_workstation, load_workstation, save_workstation


def plane():
    return BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(), gp_Dir(0, 0, 1)), 0, 100, 0, 80).Face()


class CurvatureSegmentationTests(unittest.TestCase):
    def assert_valid(self, patches, diagnostics, config):
        self.assertTrue(patches)
        self.assertEqual(diagnostics["status"], "complete")
        self.assertAlmostEqual(diagnostics["area_ratio"], 1, places=6)
        self.assertLessEqual(diagnostics["max_sampled_deviation"], config.deviation * 1.00001)
        self.assertLessEqual(diagnostics["max_sampled_normal_angle_deg"], config.normal_angle_deg * 1.00001)
        for patch in patches:
            self.assertAlmostEqual(patch.normal.Magnitude(), 1, places=7)
            classifier = BRepClass_FaceClassifier(patch.source_face, patch.center, 1e-6)
            self.assertIn(classifier.State(), (TopAbs_IN, TopAbs_ON))
            self.assertTrue(patch.boundary_segments)

    def test_plane_partition_preserves_input_and_has_no_curvature(self):
        face = plane()
        location = TopLoc_Location()
        before = BRep_Tool.Triangulation(face, location)
        before_count = 0 if before is None else before.NbTriangles()
        config = CurvatureConfig(45, .2, min_size=.01)
        patches, diagnostics = segment_curvature_adaptive(face, config)
        self.assert_valid(patches, diagnostics, config)
        self.assertAlmostEqual(sum(p.area for p in patches), 8000, places=5)
        self.assertTrue(all(p.curvature_max == 0 for p in patches))
        after = BRep_Tool.Triangulation(face, location)
        self.assertEqual(before_count, 0 if after is None else after.NbTriangles())
        compound, count = _build_adaptive_boundary_compound(patches)
        self.assertGreater(count, 0)
        self.assertFalse(compound.IsNull())

    def test_saddle_uses_absolute_principal_curvature(self):
        points = TColgp_Array2OfPnt(1, 2, 1, 2)
        for i, x in enumerate((-10, 10), 1):
            for j, y in enumerate((-10, 10), 1):
                points.SetValue(i, j, gp_Pnt(x, y, x * y / 20))
        face = BRepBuilderAPI_MakeFace(Geom_BezierSurface(points), 1e-7).Face()
        geometry = _FaceGeometry(face, 1, 1e-7, None)
        _, _, kappa = geometry.evaluate((.5, .5))
        self.assertAlmostEqual(kappa, .05, places=6)

    def test_tighter_thresholds_refine_cylinder_and_rotated_surface(self):
        face = BRepBuilderAPI_MakeFace(gp_Cylinder(gp_Ax3(), 100), 0, math.pi / 2, 0, 80).Face()
        loose = CurvatureConfig(200, 3, 30, .01)
        tight = CurvatureConfig(200, .7, 15, .01)
        a, da = segment_curvature_adaptive(face, loose)
        b, db = segment_curvature_adaptive(face, tight)
        self.assert_valid(a, da, loose)
        self.assert_valid(b, db, tight)
        self.assertGreater(len(b), len(a))
        self.assertLess(db["max_sampled_deviation"], da["max_sampled_deviation"])
        self.assertTrue(all(abs(p.curvature_max - .01) < 1e-7 for p in b))
        rotation = gp_Trsf()
        rotation.SetRotation(gp_Ax1(gp_Pnt(), gp_Dir(1, 1, 0)), .8)
        rotated = BRepBuilderAPI_Transform(face, rotation, True).Shape()
        c, dc = segment_curvature_adaptive(rotated, tight)
        self.assert_valid(c, dc, tight)
        self.assertAlmostEqual(sum(p.area for p in b), sum(p.area for p in c), delta=10)

    def test_hole_and_viewpoint_round_trip(self):
        plate = BRepPrimAPI_MakeBox(100, 80, 2).Shape()
        cutter = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(50, 40, -1), gp_Dir(0, 0, 1)), 12, 4).Shape()
        shape = BRepAlgoAPI_Cut(plate, cutter).Shape()
        explorer = TopExp_Explorer(shape, TopAbs_FACE)
        face = None
        while explorer.More():
            wires = TopExp_Explorer(explorer.Current(), TopAbs_WIRE)
            count = 0
            while wires.More():
                count += 1
                wires.Next()
            if count == 2:
                face = explorer.Current()
                break
            explorer.Next()
        self.assertIsNotNone(face)
        config = CurvatureConfig(35, .2, min_size=.01)
        patches, diagnostics = segment_curvature_adaptive(face, config)
        self.assert_valid(patches, diagnostics, config)
        for patch in patches:
            self.assertGreaterEqual(math.hypot(patch.center.X() - 50, patch.center.Y() - 40), 12 - 1e-5)
        centers = [p.center for p in patches]
        normals = [calculate_face_normal(p) for p in patches]
        central = build_center_viewpoints(None, patches, centers, normals, render=False)
        candidates = build_candidate_viewpoints(None, patches, centers, normals, render=False)
        self.assertEqual(len(central[0]), len(patches))
        self.assertEqual(len(candidates[0]), 7 * len(patches))
        self.assertIsNotNone(generate_face_obb(patches[0])[0])
        state = AppState(current_shape=shape, current_faces=patches, surface_patches=patches)
        state.segmentation_parameters = {"strategy": "curvature_adaptive"}
        state.curvature_segmentation_parameters = {"target": -1, "values": config.__dict__}
        with tempfile.TemporaryDirectory() as directory:
            archive, manifest = save_workstation(Path(directory) / "adaptive.swstation", capture_workstation(state))
            restored = load_workstation(archive)
            legacy_faces = [replace(patch, viewpoint_samples=None) for patch in patches]
            legacy = AppState(current_shape=shape, current_faces=legacy_faces, surface_patches=legacy_faces)
            legacy_archive, legacy_manifest = save_workstation(
                Path(directory) / "adaptive_v2.swstation", capture_workstation(legacy))
            legacy_restored = load_workstation(legacy_archive).state
        self.assertEqual(manifest["format_version"], 3)
        self.assertEqual(restored.state.curvature_segmentation_parameters, state.curvature_segmentation_parameters)
        self.assertEqual(len(restored.state.current_faces), len(patches))
        self.assertEqual(legacy_manifest["format_version"], 2)
        self.assertTrue(all(patch.viewpoint_samples is None for patch in legacy_restored.current_faces))
        for patch in legacy_restored.current_faces:
            point, normal = TrimmedSurface(patch.source_face).site(patch.representative_uv, patch.normal)
            self.assertLess(point.Distance(patch.center), 1e-6)
            self.assertGreater(normal.Dot(patch.normal), 0.999999)
        for patch, loaded in zip(patches, restored.state.current_faces):
            self.assertEqual(len(patch.viewpoint_samples), 9)
            self.assertEqual(loaded.viewpoint_samples, patch.viewpoint_samples)
            self.assertTrue(all(math.hypot(x - 50, y - 40) >= 12 - 1e-5
                                for x, y, _ in loaded.viewpoint_samples))
        for original, loaded in zip(patches, restored.state.current_faces):
            self.assertLess(original.center.Distance(loaded.center), 1e-8)
            self.assertEqual(original.boundary_segments, loaded.boundary_segments)
            self.assertEqual(original.termination, loaded.termination)

    def test_limits_cancellation_and_invalid_settings(self):
        face = plane()
        patches, diagnostics = segment_curvature_adaptive(face, CurvatureConfig(1, .1, min_size=.01, max_regions=1))
        self.assertEqual(len(patches), 1)
        self.assertEqual(diagnostics["status"], "partial")
        self.assertEqual(patches[0].termination, "region_limit")
        self.assertAlmostEqual(diagnostics["area_ratio"], 1)
        with self.assertRaises(SegmentationCancelled):
            segment_curvature_adaptive(face, cancelled=lambda: True)
        with self.assertRaises(ValueError):
            segment_curvature_adaptive(face, CurvatureConfig(10, float("nan")))
        recommended = recommend_curvature_config(face)
        self.assertAlmostEqual(recommended.max_size, math.hypot(100, 80) / 10, places=4)

    def test_sphere_representatives_and_outward_normals(self):
        shape = BRepPrimAPI_MakeSphere(30).Shape()
        config = CurvatureConfig(100, .8, 30, .01)
        patches, diagnostics = segment_curvature_adaptive(shape, config)
        self.assert_valid(patches, diagnostics, config)
        for patch in patches:
            radius = math.sqrt(patch.center.X() ** 2 + patch.center.Y() ** 2 + patch.center.Z() ** 2)
            self.assertAlmostEqual(radius, 30, places=6)
            self.assertGreater(patch.center.X() * patch.normal.X() + patch.center.Y() * patch.normal.Y()
                               + patch.center.Z() * patch.normal.Z(), 29.9)

    def test_missing_curvature_still_refines_a_bent_face(self):
        face = BRepBuilderAPI_MakeFace(gp_Cylinder(gp_Ax3(), 100), 0, math.pi / 2, 0, 30).Face()
        config = CurvatureConfig(1000, 1, 20, .01)
        with mock.patch("curvature_segmentation.BRepLProp_SLProps", side_effect=RuntimeError("undefined")):
            patches, diagnostics = segment_curvature_adaptive(face, config)
        self.assert_valid(patches, diagnostics, config)
        self.assertGreater(len(patches), 1)
        self.assertGreater(diagnostics["undefined_curvature_probes"], 0)

    def test_viewer_mesh_does_not_change_defaults_or_control_mesh(self):
        face = BRepBuilderAPI_MakeFace(gp_Cylinder(gp_Ax3(), 100), 0, math.pi / 2, 0, 30).Face()
        recommended = recommend_curvature_config(face)
        BRepMesh_IncrementalMesh(face, .02, False, .03, True).Perform()
        after_display = recommend_curvature_config(face)
        self.assertEqual(recommended, after_display)
        location = TopLoc_Location()
        count = BRep_Tool.Triangulation(face, location).NbTriangles()
        _, diagnostics = segment_curvature_adaptive(face, CurvatureConfig(100, 2, 25, .01))
        self.assertEqual(count, BRep_Tool.Triangulation(face, location).NbTriangles())
        self.assertLess(diagnostics["mesh_triangle_count"], count)

    def test_boundary_redraw_reuses_native_handles_and_releases_old_geometry(self):
        display = mock.Mock()
        display._adaptive_boundary_cache = None
        handle, compound = object(), object()
        display.DisplayShape.return_value = [handle]
        patches = []
        with mock.patch("renderer._build_adaptive_boundary_compound", return_value=(compound, 1)) as build:
            _display_adaptive_boundaries(display, patches)
            _display_adaptive_boundaries(display, patches)
            self.assertEqual(build.call_count, 1)
            display.Context.Display.assert_called_once_with(handle, False)
            self.assertIs(display._adaptive_boundary_cache[1], compound)
            _clear_adaptive_boundary_cache(display)
            display.Context.Remove.assert_called_once_with(handle, False)
            self.assertIsNone(display._adaptive_boundary_cache)


if __name__ == "__main__":
    unittest.main()
