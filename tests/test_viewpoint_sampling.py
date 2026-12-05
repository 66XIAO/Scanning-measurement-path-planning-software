import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakePolygon
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCC.Core.TopAbs import TopAbs_FACE
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.gp import gp_Ax2, gp_Ax3, gp_Cylinder, gp_Dir, gp_Pln, gp_Pnt, gp_Vec

from config import ViewpointParameters
from geometry import segment_model
from pose_transform import quaternion_to_rotation
from reachability_repair import build_viewpoint_records, candidate_records_for_state
from state import AppState
from ui_viewpoints import relative_frame_pose, viewpoint_frame
import viewpoint_sampling
from viewpoint_sampling import TrimmedSurface, cad_face_target, tangent_x
from viewpoints import build_candidate_viewpoints, calculate_viewpoint_pose, group_viewpoint_records, rank_viewpoints
from workstation_io import capture_workstation, load_workstation, save_workstation


def plane():
    return BRepBuilderAPI_MakeFace(gp_Pln(), 0, 90, 0, 90).Face()


def plate_with_hole():
    plate = BRepPrimAPI_MakeBox(100, 80, 2).Shape()
    tool_axis = gp_Ax2(gp_Pnt(50, 40, -1), gp_Dir(0, 0, 1))
    return BRepAlgoAPI_Cut(plate, BRepPrimAPI_MakeCylinder(tool_axis, 12, 4).Shape()).Shape()


class ViewpointSamplingTests(unittest.TestCase):
    def test_rectangular_face_uses_cell_centers(self):
        center, normal, samples = cad_face_target(plane())
        np.testing.assert_allclose(center.Coord(), (45, 45, 0), atol=1e-6)
        np.testing.assert_allclose(normal.Coord(), (0, 0, 1), atol=1e-6)
        expected = [(x, y, 0) for x in (15, 45, 75) for y in (15, 45, 75)]
        np.testing.assert_allclose(samples, expected, atol=1e-6)

    def test_complex_face_sampling_filters_trim_edges_by_bounds(self):
        maker = BRepBuilderAPI_MakeFace(gp_Pln(), 0, 90, 0, 90)
        hole = BRepBuilderAPI_MakePolygon()
        for index in range(12):
            angle = -math.tau * index / 12
            hole.Add(gp_Pnt(45 + 10 * math.cos(angle), 45 + 10 * math.sin(angle), 0))
        hole.Close()
        maker.Add(hole.Wire())
        surface = TrimmedSurface(maker.Face())

        with patch.object(viewpoint_sampling, "BRepClass_FaceClassifier",
                          wraps=viewpoint_sampling.BRepClass_FaceClassifier) as classify:
            self.assertEqual(tuple(surface.point((10, 10)).Coord()), (10, 10, 0))
            with self.assertRaises(ValueError):
                surface.point((45, 45))

        self.assertEqual(classify.call_args_list[0].args[3:], (True,))

    def test_cylinder_center_and_scoring_points_are_on_surface(self):
        face = BRepBuilderAPI_MakeFace(gp_Cylinder(gp_Ax3(), 100), 0, math.pi / 2, 0, 80).Face()
        center, normal, samples = cad_face_target(face)
        self.assertEqual(len(samples), 9)
        for x, y, z in (center.Coord(), *samples):
            self.assertAlmostEqual(math.hypot(x, y), 100)
            self.assertTrue(x > 0 and y > 0 and 0 < z < 80)
        np.testing.assert_allclose(normal.Coord(), (2 ** -0.5, 2 ** -0.5, 0))

    def test_trimmed_face_and_mesh_grid_samples_avoid_hole(self):
        model = plate_with_hole()
        explorer = TopExp_Explorer(model, TopAbs_FACE)
        while explorer.More():
            face = explorer.Current()
            center, _, points = cad_face_target(face)
            if math.isclose(center.Z(), 2):
                break
            explorer.Next()
        self.assertTrue(explorer.More())
        self.assertEqual(len(points), 9)
        for x, y, z in (center.Coord(), *points):
            self.assertGreaterEqual(math.hypot(x - 50, y - 40), 12 - 1e-6)
            self.assertAlmostEqual(z, 2)
        patches, _ = segment_model(face, 3, 3, strategy="mesh_grid", return_diagnostics=True)
        for patch in patches:
            self.assertEqual(len(patch.viewpoint_samples), 9)
            for x, y, z in patch.viewpoint_samples:
                self.assertGreaterEqual(math.hypot(x - 50, y - 40), 12 - 1e-6)
                self.assertAlmostEqual(z, 2)
                self.assertGreaterEqual(x, patch.bounds[0] - 1e-6)
                self.assertLessEqual(x, patch.bounds[3] + 1e-6)
                self.assertGreaterEqual(y, patch.bounds[1] - 1e-6)
                self.assertLessEqual(y, patch.bounds[4] + 1e-6)

    def test_sampling_uses_face_frame_and_explicit_count(self):
        center = gp_Pnt(5, -2, 7)
        normal = gp_Vec(1, 2, 3).Normalized()
        x = tangent_x(normal)
        y = normal.Crossed(x)
        for count in (0, 1, 6, 11, 36):
            _, pairs, _, _, _ = build_candidate_viewpoints(
                None, [object()], [center], [normal], num_candidates=count,
                zenith_deg=15, azimuth_start_deg=90, render=False)
            self.assertEqual(len(pairs), count + 1)
            for i, (point, quaternion) in enumerate(pairs):
                offset = gp_Vec(center, point).Normalized()
                self.assertAlmostEqual(point.Distance(center), 300)
                if i:
                    self.assertAlmostEqual(offset.Angle(normal), math.radians(15))
                    angle = math.radians(90 + (i - 1) * 360 / count)
                    self.assertAlmostEqual(offset.Dot(x), math.sin(math.radians(15)) * math.cos(angle))
                    self.assertAlmostEqual(offset.Dot(y), math.sin(math.radians(15)) * math.sin(angle))
                np.testing.assert_allclose(quaternion_to_rotation(quaternion)[:, 2],
                                           -np.asarray(offset.Coord()), atol=1e-12)

    def test_nine_absolute_deviations_can_prefer_tilt_and_center_wins_ties(self):
        center, normal = gp_Pnt(), gp_Vec(0, 0, 1)
        _, pairs, _, _, _ = build_candidate_viewpoints(
            None, [object()], [center], [normal], num_candidates=1, render=False)
        records = build_viewpoint_records(pairs, 1, 1)
        points = [(x, y, 0) for x in (50, 75, 100) for y in (-5, 0, 5)]
        scores = rank_viewpoints(records, points)
        self.assertEqual(scores[0].record.candidate_index, 1)
        expected = [abs(math.dist(scores[0].record.point.Coord(), p) - 300) for p in points]
        np.testing.assert_allclose(scores[0].deviations, expected)
        self.assertAlmostEqual(scores[0].total, sum(expected))
        self.assertEqual(rank_viewpoints(records[::-1], [(0, 0, 0)] * 9)[0].record.candidate_index, 0)

    def test_relative_transform_and_explicit_provenance_round_trip(self):
        face = plane()
        center, normal, samples = cad_face_target(face)
        parameters = ViewpointParameters(3, 23, 45)
        _, pairs, _, _, _ = build_candidate_viewpoints(
            None, [face], [center], [normal], num_candidates=3,
            zenith_deg=23, azimuth_start_deg=45, render=False)
        reference = viewpoint_frame("Center", center, calculate_viewpoint_pose(center, normal))
        target = viewpoint_frame("P0", *pairs[0])
        transform = relative_frame_pose(reference, target)
        np.testing.assert_allclose(transform[:3, 3], [0, 0, 300], atol=1e-12)
        np.testing.assert_allclose(transform[:3, :3], np.diag([1, -1, -1]), atol=1e-12)
        np.testing.assert_allclose(transform @ relative_frame_pose(target, reference), np.eye(4), atol=1e-12)

        state = AppState(current_shape=face, current_faces=[face], face_centers=[center], face_normals=[normal],
                         face_viewpoint_samples=[samples], viewpoint_parameters=parameters,
                         viewpoint_batch_parameters=parameters, view_points_with_pose=pairs,
                         viewpoint_records=build_viewpoint_records(pairs, 1, 3)[::-1])
        with tempfile.TemporaryDirectory() as folder:
            archive, manifest = save_workstation(Path(folder) / "sampled.swstation", capture_workstation(state))
            reopened = load_workstation(archive).state
        self.assertEqual(manifest["format_version"], 3)
        self.assertEqual(reopened.viewpoint_parameters, parameters)
        self.assertEqual(reopened.viewpoint_batch_parameters, parameters)
        self.assertEqual(reopened.face_viewpoint_samples, [samples])
        self.assertEqual([record.candidate_index for record in group_viewpoint_records(
            candidate_records_for_state(reopened))[0]], [0, 1, 2, 3])
