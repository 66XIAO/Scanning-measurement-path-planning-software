import math
import unittest

from OCC.Core.AIS import AIS_Shape
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCC.Core.gp import gp_Pnt, gp_Vec

from curvature_segmentation import AdaptivePatch
from geometry import (
    calculate_workpiece_coordinate_size,
    display_workpiece_coordinate_system,
)
from renderer import LayerVisibility, clear_scene_safely, render_scene
from state import AppState


class _FakeContext:
    def __init__(self, events=None):
        self.events = events if events is not None else []
        self.displayed = []
        self.deactivated = []

    def Display(self, obj, update):
        self.displayed.append((obj, update))
        self.events.append("display_workpiece_frame")

    def Deactivate(self, obj):
        self.deactivated.append(obj)
        self.events.append("deactivate_workpiece_frame")

    def SetAutoActivateSelection(self, enabled):
        raise AssertionError("The workpiece frame must not change global selection")

    def RemoveAll(self, update):
        self.events.append("remove_all")


class _FakeDisplay:
    def __init__(self):
        self.events = []
        self.Context = _FakeContext(self.events)

    def FitAll(self):
        self.events.append("fit_all")

    def Repaint(self):
        self.events.append("repaint")


class _SelectionContext:
    def __init__(self, events):
        self.events = events

    def Deactivate(self):
        self.events.append("deactivate")

    def UnhilightSelected(self, update):
        self.events.append(("unhilight_selected", update))

    def ClearSelected(self, update):
        self.events.append(("clear_selected", update))

    def ClearDetected(self, update):
        self.events.append(("clear_detected", update))

    def RemoveAll(self, update):
        self.events.append("remove_all")


class _SelectionDisplay:
    def __init__(self):
        self.events = []
        self.selected_shapes = [object()]
        self.Context = _SelectionContext(self.events)

class _SceneContext(_FakeContext):
    """Track the visible and retained objects separately, as OCCT does."""

    def __init__(self, events):
        super().__init__(events)
        self.registered = []
        self.visible = []

    def Display(self, obj, update):
        if obj not in self.registered:
            self.registered.append(obj)
        if obj not in self.visible:
            self.visible.append(obj)

    def Deactivate(self, obj=None):
        pass

    def Remove(self, obj, update):
        self.Erase(obj, update)
        self.registered.remove(obj)

    def RemoveAll(self, update):
        self.visible.clear()
        self.registered.clear()

    def Erase(self, obj, update):
        if obj in self.visible:
            self.visible.remove(obj)

    def ObjectsInside(self, objects):
        for item in self.registered:
            objects.Append(item)


class _SceneDisplay(_FakeDisplay):
    def __init__(self):
        super().__init__()
        self.Context = _SceneContext(self.events)

    def DisplayShape(self, shape, **kwargs):
        if isinstance(shape, gp_Pnt):
            shape = BRepBuilderAPI_MakeVertex(shape).Shape()
        handle = AIS_Shape(shape)
        self.Context.Display(handle, False)
        return [handle]

class WorkpieceCoordinateSystemTests(unittest.TestCase):
    def test_scene_clear_releases_selection_owners_first(self):
        display = _SelectionDisplay()

        clear_scene_safely(display)

        self.assertEqual(display.selected_shapes, [])
        self.assertEqual(display.events, [
            "deactivate",
            ("unhilight_selected", False),
            ("clear_selected", False),
            ("clear_detected", False),
            "remove_all",
        ])

    def test_axis_size_tracks_model_bounding_box(self):
        shape = BRepPrimAPI_MakeBox(100.0, 200.0, 300.0).Shape()
        actual = calculate_workpiece_coordinate_size(shape)
        expected = math.sqrt(100.0 ** 2 + 200.0 ** 2 + 300.0 ** 2) * 0.08
        self.assertAlmostEqual(actual, expected, places=5)

    def test_frame_is_cad_origin_xyz_infinite_and_not_selectable(self):
        display = _FakeDisplay()
        trihedron = display_workpiece_coordinate_system(display, size=25.0)

        self.assertIsNotNone(trihedron)
        self.assertEqual(display.Context.displayed, [(trihedron, False)])
        self.assertEqual(display.Context.deactivated, [trihedron])
        self.assertTrue(trihedron.IsInfinite())
        self.assertAlmostEqual(trihedron.Size(), 25.0)

        placement = trihedron.Component()
        origin = placement.Location()
        z_axis = placement.Direction()
        x_axis = placement.XDirection()
        self.assertEqual((origin.X(), origin.Y(), origin.Z()), (0.0, 0.0, 0.0))
        self.assertEqual((x_axis.X(), x_axis.Y(), x_axis.Z()), (1.0, 0.0, 0.0))
        self.assertEqual((z_axis.X(), z_axis.Y(), z_axis.Z()), (0.0, 0.0, 1.0))

    def test_reset_clears_handle_without_changing_visibility_preference(self):
        app_state = AppState()
        app_state.show_workpiece_coordinate_system = False
        app_state.workpiece_coordinate_system_size = 25.0
        app_state.workpiece_coordinate_system_objects.append(object())

        app_state.reset_all()

        self.assertEqual(app_state.workpiece_coordinate_system_objects, [])
        self.assertEqual(app_state.workpiece_coordinate_system_size, 0.0)
        self.assertFalse(app_state.show_workpiece_coordinate_system)

    def test_scene_draws_frame_after_fit_all_and_tracks_handle(self):
        display = _FakeDisplay()
        shape = BRepPrimAPI_MakeBox(10.0, 20.0, 30.0).Shape()
        workpiece_handles = []

        render_scene(
            display=display,
            vis=LayerVisibility(model=False, workpiece_coordinate_system=True),
            current_shape=shape,
            current_faces=[],
            face_centers=[],
            face_normals=[],
            center_view_points=[],
            view_points=[],
            optimal_viewpoints=[],
            optimal_path=[],
            sensor_volumes_list=[],
            face_obbs=[],
            workpiece_coordinate_system_size=12.0,
            workpiece_coordinate_system_objects=workpiece_handles,
            coordinate_systems=[],
            optimal_path_objects=[],
            sensor_volume_objects=[],
            obb_visualizations=[],
            fit_all=True,
        )

        self.assertEqual(len(workpiece_handles), 1)
        self.assertLess(
            display.events.index("fit_all"),
            display.events.index("display_workpiece_frame"))
        self.assertEqual(display.events[-1], "repaint")

    def redraw(self, display, shape, patches, show_model=True):
        render_scene(
            display, LayerVisibility(model=show_model), shape, patches,
            [], [], [], [], [], [], [], [], 12.0, [], [], [], [], [],
            fit_all=False)

    def test_repeated_redraws_release_old_model_and_frame(self):
        display = _SceneDisplay()
        shape = BRepPrimAPI_MakeBox(10.0, 20.0, 30.0).Shape()
        for _ in range(3):
            self.redraw(display, shape, [])
        self.assertEqual(len(display.Context.registered), 2)
        self.assertEqual(len(display.Context.visible), 2)

    def test_redraw_preserves_only_current_adaptive_boundary(self):
        display = _SceneDisplay()
        shape = BRepPrimAPI_MakeBox(10.0, 20.0, 30.0).Shape()
        patch = AdaptivePatch(
            None, 1, 1, gp_Pnt(1, 1, 0), gp_Vec(0, 0, 1), 2.0, 1,
            (0, 0, 2, 2), (1, 1), [((0, 0, 0), (2, 0, 0))],
            0.0, 0.0, 0.0, 2.0, 0)
        patches = [patch]
        self.redraw(display, shape, patches)
        boundary = display._adaptive_boundary_cache[2][0]

        self.redraw(display, shape, patches, show_model=False)
        self.assertIn(boundary, display.Context.registered)
        self.assertNotIn(boundary, display.Context.visible)
        self.assertEqual(len(display.Context.registered), 2)

        self.redraw(display, shape, patches)
        self.assertIn(boundary, display.Context.visible)
        self.assertEqual(len(display.Context.registered), 4)

        self.redraw(display, shape, list(patches))
        self.assertNotIn(boundary, display.Context.registered)
        self.assertEqual(len(display.Context.registered), 4)


if __name__ == "__main__":
    unittest.main()
