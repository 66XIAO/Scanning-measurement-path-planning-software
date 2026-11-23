"""Count guarantees, topology and curvature density on real CAD surfaces."""
from dataclasses import asdict
from pathlib import Path
import math
import tempfile
import unittest
from unittest import mock

import numpy as np
from OCC.Core.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCC.Core.BRepClass import BRepClass_FaceClassifier
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeSphere
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_IN, TopAbs_ON, TopAbs_WIRE
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.gp import gp_Ax2, gp_Ax3, gp_Cylinder, gp_Dir, gp_Pln, gp_Pnt

from cad_io import combine_shapes
from curvature_segmentation import (
    CurvatureConfig, SegmentationCancelled, recommend_curvature_config, segment_curvature_adaptive,
)
from curvature_count import _Partition
from state import AppState
from viewpoints import build_center_viewpoints
from workstation_io import capture_workstation, load_workstation, save_workstation


def plane():
    return BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(), gp_Dir(0, 0, 1)), 0, 100, 0, 80).Face()


class CountSegmentationTests(unittest.TestCase):
    def assert_valid(self, patches, diagnostics, target, exact, boundary_required=True):
        self.assertEqual(diagnostics['status'], 'complete')
        self.assertTrue(diagnostics['count_achieved'])
        self.assertLessEqual(abs(len(patches) - target), 0 if exact else max(1, int(.05 * target)))
        self.assertAlmostEqual(diagnostics['area_ratio'], 1, places=6)
        self.assertEqual([p.region_id for p in patches], list(range(len(patches))))
        for patch in patches:
            self.assertGreater(patch.area, 0)
            if boundary_required:
                self.assertTrue(patch.boundary_segments)
            self.assertAlmostEqual(patch.normal.Magnitude(), 1)
            self.assertIn(BRepClass_FaceClassifier(patch.source_face, patch.center, 1e-6).State(),
                          (TopAbs_IN, TopAbs_ON))

    def test_exact_odd_counts_and_single_region_on_plane(self):
        for target in (1, 7, 25):
            with self.subTest(target=target):
                patches, diagnostics = segment_curvature_adaptive(plane(), target_region_count=target, exact_count=True)
                self.assert_valid(patches, diagnostics, target, True)
                self.assertAlmostEqual(sum(p.area for p in patches), 8000, places=5)

    def test_ordinary_count_band_and_one_control_mesh_for_all_trials(self):
        import curvature_segmentation as core
        with mock.patch.object(core, '_copy_without_mesh', wraps=core._copy_without_mesh) as copy:
            # Supply config to exclude the independent OBB recommendation copy.
            patches, diagnostics = segment_curvature_adaptive(
                plane(), CurvatureConfig(15, .1), target_region_count=31)
        self.assertEqual(copy.call_count, 1)
        self.assert_valid(patches, diagnostics, 31, False)
        self.assertLessEqual(len(diagnostics['search_trials']), 24)

    def test_holes_keep_valid_representatives_at_exact_count(self):
        plate = BRepPrimAPI_MakeBox(100, 80, 2).Shape()
        cutter = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(50, 40, -1), gp_Dir(0, 0, 1)), 12, 4).Shape()
        shape = BRepAlgoAPI_Cut(plate, cutter).Shape()
        explorer = TopExp_Explorer(shape, TopAbs_FACE)
        while explorer.More():
            face = explorer.Current()
            wires = TopExp_Explorer(face, TopAbs_WIRE)
            count = 0
            while wires.More():
                count += 1
                wires.Next()
            if count == 2:
                break
            explorer.Next()
        for target in (1, 7, 25):
            patches, diagnostics = segment_curvature_adaptive(face, target_region_count=target, exact_count=True)
            self.assert_valid(patches, diagnostics, target, True)
            for p in patches:
                self.assertGreaterEqual(math.hypot(p.center.X() - 50, p.center.Y() - 40), 12 - 1e-5)

    def test_curved_area_receives_higher_sampling_density(self):
        curved = BRepBuilderAPI_MakeFace(
            gp_Cylinder(gp_Ax3(gp_Pnt(200, 0, 0), gp_Dir(0, 0, 1)), 30),
            0, math.pi / 2, 0, 80).Face()
        patches, diagnostics = segment_curvature_adaptive(
            combine_shapes([plane(), curved]), target_region_count=30, exact_count=True)
        self.assert_valid(patches, diagnostics, 30, True)
        flat = [p for p in patches if p.curvature_max < 1e-10]
        bent = [p for p in patches if p.curvature_max > .01]
        self.assertTrue(flat and bent)
        self.assertGreater(len(bent) / sum(p.area for p in bent),
                           1.5 * len(flat) / sum(p.area for p in flat))

    def test_minimum_count_invalid_inputs_and_cancel(self):
        box = BRepPrimAPI_MakeBox(100, 80, 20).Shape()
        with self.assertRaisesRegex(ValueError, 'minimum 6'):
            segment_curvature_adaptive(box, target_region_count=5, exact_count=True)
        for target in (0, -1, True, 1.5, 5001):
            with self.subTest(target=target), self.assertRaises(ValueError):
                segment_curvature_adaptive(plane(), target_region_count=target)
        with self.assertRaises(SegmentationCancelled):
            segment_curvature_adaptive(plane(), target_region_count=7, cancelled=lambda: True)

    def test_count_priority_on_sphere_does_not_hide_geometric_limits(self):
        patches, diagnostics = segment_curvature_adaptive(
            BRepPrimAPI_MakeSphere(30).Shape(), target_region_count=1, exact_count=True)
        # A whole closed sphere has no material boundary or segmentation edge.
        self.assert_valid(patches, diagnostics, 1, True, boundary_required=False)
        self.assertGreater(diagnostics['max_sampled_normal_angle_deg'], 90)
        self.assertEqual(diagnostics['unmet_region_count'], 1)

    def test_partial_edge_overlap_is_adjacent_but_point_contact_is_not(self):
        partition = _Partition(CurvatureConfig(1, .1), 1e-8, None)
        face = object()
        a = partition.new(np.zeros((1, 3, 5)), face, 0)
        b = partition.new(np.zeros((1, 3, 5)), face, 0)
        a.boundaries = np.array([[[0., 0, 0], [2, 0, 0]]])
        b.boundaries = np.array([[[.5, 0., 0], [1, 0, 0]]])
        self.assertTrue(partition.shared_boundary(a, b))
        b.boundaries = np.array([[[2., 0, 0], [3, 0, 0]]])
        self.assertFalse(partition.shared_boundary(a, b))

    def test_count_settings_round_trip_and_center_viewpoints(self):
        shape = plane()
        patches, diagnostics = segment_curvature_adaptive(shape, target_region_count=7, exact_count=True)
        state = AppState(current_shape=shape, current_faces=patches, surface_patches=patches)
        state.curvature_segmentation_parameters = {
            'target': -1, 'mode': 'target_count', 'target_region_count': 7, 'exact_count': True,
            'values': asdict(recommend_curvature_config(shape)), 'auto_values': diagnostics['parameters']}
        state.last_segmentation_diagnostics = diagnostics
        with tempfile.TemporaryDirectory() as directory:
            archive, _ = save_workstation(Path(directory) / 'count.swstation', capture_workstation(state))
            restored = load_workstation(archive).state
        self.assertEqual(restored.curvature_segmentation_parameters, state.curvature_segmentation_parameters)
        self.assertEqual(restored.last_segmentation_diagnostics['target_region_count'], 7)
        self.assertEqual(len(build_center_viewpoints(None, restored.current_faces,
            [p.center for p in restored.current_faces], [p.normal for p in restored.current_faces], render=False)[0]), 7)


if __name__ == '__main__':
    unittest.main()
