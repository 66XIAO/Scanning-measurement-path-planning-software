import unittest

from OCC.Core.gp import gp_Pnt

from export_utils import build_path_pose_rows
from path_point_edit import apply_path_point_pose, fixed_xyz_angles, fixed_xyz_quaternion, path_point_pose
from reachability_repair import build_ordered_path_records
from state import AppState, MANUAL_VIEWPOINT, ViewpointRecord


class PathPointEditTests(unittest.TestCase):
    def setUp(self):
        self.orientation = fixed_xyz_quaternion((14.523678, -23.12899, 85.123456))
        points = [gp_Pnt(0, 0, 0), gp_Pnt(10, 0, 0), gp_Pnt(20, 0, 0)]
        records = [ViewpointRecord(point, self.orientation, i, "candidate", global_index=i)
                   for i, point in enumerate(points)]
        self.state = AppState(optimal_viewpoints=points,
                              optimal_viewpoints_with_pose=[(point, self.orientation) for point in points],
                              optimal_viewpoint_records=list(records), viewpoint_records=records,
                              optimal_path=[2, 0, 1], last_path_length=30.0)

    def test_position_changes_canonical_pose_and_invalidates_derived_results(self):
        state = self.state
        state.speed_plan_result = object()
        state.last_reachability_report = {"old": True}
        state.last_robodk_import = {"old": True}
        state.last_speed_csv_path = "old.csv"
        state.sensor_volumes_created = state.collision_detection_executed = True
        state.sensor_volumes_list = [object()]
        state.collision_results = [True]
        state.path_algorithm_diagnostics = {"best_length": 30.0}
        state.face_obbs = [object()]

        self.assertTrue(apply_path_point_pose(state, 0, (1.0, 0.0, 0.0), self.orientation))
        self.assertEqual(state.optimal_path, [2, 0, 1])
        self.assertEqual(state.last_path_length, 28.0)
        self.assertEqual(state.optimal_viewpoint_records[0].kind, MANUAL_VIEWPOINT)
        self.assertEqual(state.viewpoint_records[0].kind, "candidate")
        self.assertEqual(state.viewpoint_records[0].point.X(), 0.0)
        self.assertEqual(state.optimal_viewpoints_with_pose[0][1], self.orientation)
        self.assertIsNone(state.speed_plan_result)
        self.assertFalse(state.last_reachability_report or state.last_robodk_import or state.last_speed_csv_path)
        self.assertFalse(state.sensor_volumes_created or state.collision_detection_executed)
        self.assertFalse(state.sensor_volumes_list or state.collision_results or state.path_algorithm_diagnostics)
        self.assertEqual(len(state.face_obbs), 1)

        csv_rows = build_path_pose_rows(state.optimal_viewpoints_with_pose, state.optimal_path)
        poses = build_ordered_path_records(
            state.optimal_path, state.optimal_viewpoints_with_pose, state.optimal_viewpoint_records)
        self.assertEqual(csv_rows[1][1:], [1.0, 0.0, 0.0, *self.orientation])
        self.assertEqual(poses[1]["x"], 1.0)
        self.assertEqual(poses[1]["kind"], MANUAL_VIEWPOINT)

    def test_collocated_position_and_missing_pose_leave_state_unchanged(self):
        state = self.state
        original = state.optimal_viewpoints[0]
        with self.assertRaises(ValueError):
            apply_path_point_pose(state, 0, (20.0, 0.0, 0.0), self.orientation)
        self.assertIs(state.optimal_viewpoints[0], original)
        state.optimal_viewpoints_with_pose[0] = original, None
        self.assertEqual(path_point_pose(state, 0), ((0.0, 0.0, 0.0), None))
        with self.assertRaises(ValueError):
            apply_path_point_pose(state, 0, (1.0, 0.0, 0.0), self.orientation)
        self.assertEqual(state.last_path_length, 30.0)

    def test_orientation_only_edit_round_trips_fixed_axes_and_keeps_length(self):
        state = self.state
        original = state.optimal_viewpoints[1]
        angles = (10.0, -20.0, 35.0)
        orientation = fixed_xyz_quaternion(angles)
        self.assertTrue(apply_path_point_pose(state, 1, (10.0, 0.0, 0.0), orientation))
        self.assertIs(state.optimal_viewpoints[1], original)
        self.assertEqual(state.last_path_length, 30.0)
        for expected, actual in zip(angles, fixed_xyz_angles(orientation)):
            self.assertAlmostEqual(actual, expected)
