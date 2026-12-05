"""Scene rendering: unified redraw based on visibility flags.

Centralises the ``render_scene`` logic so that every toggle action goes
through one code-path instead of duplicating the display calls.
"""

from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCC.Core.BRep import BRep_Builder
from OCC.Core.AIS import AIS_ListOfInteractive, AIS_Point, AIS_Shape, AIS_Trihedron
from OCC.Core.Aspect import Aspect_TOM_O_PLUS
from OCC.Core.Geom import Geom_Axis2Placement, Geom_CartesianPoint
from OCC.Core.Prs3d import Prs3d_PointAspect
from OCC.Core.gp import gp_Ax2, gp_Dir, gp_Pnt
from OCC.Core.TopoDS import TopoDS_Compound
from OCC.Display.OCCViewer import rgb_color
from OCC.Core.Graphic3d import Graphic3d_NOM_SATIN, Graphic3d_ZLayerId_Topmost
from scene_style import MODEL, PATCHES, SELECTED, CENTER, CANDIDATE, OPTIMAL, PATH, SENSOR
from OCC.Extend.TopologyUtils import TopologyExplorer
from dataclasses import dataclass
import OCC

from geometry import (
    ConvertBndToShape,
    calculate_face_normal,
    display_coordinate_system,
    display_workpiece_coordinate_system,
)
from patch_geometry import is_patch_record as is_surface_patch
from curvature_segmentation import is_adaptive_patch
from workers import supports_background_occ_objects
from pose_transform import quaternion_to_rotation
from viewpoints import calculate_viewpoint_pose


LEGACY_OCC_SAFE_RENDERING = not supports_background_occ_objects(
    getattr(OCC, "VERSION", "unknown"))


# ---------------------------------------------------------------------------
# Data structures
# ---------------------------------------------------------------------------

@dataclass
class LayerVisibility:
    model: bool = True
    workpiece_coordinate_system: bool = True
    face_centers: bool = True
    normal_lines: bool = True
    all_viewpoints: bool = True
    optimal_viewpoints: bool = True
    planned_path: bool = True
    sensor_volumes: bool = True
    obb_boxes: bool = True
    hidden_path_points: frozenset = frozenset()


def clear_interactive_selection(display):
    """Release AIS selection owners before changing the displayed scene.

    pythonOCC 7.4 keeps the owner produced by ``Display3d.Select`` in the
    interactive context. Erasing that owner while it is still selected can
    access-violate inside ``AIS_InteractiveContext.EraseAll``.
    """
    context = display.Context
    try:
        context.Deactivate()
    except Exception:
        pass
    try:
        context.UnhilightSelected(False)
    except Exception:
        pass
    try:
        context.ClearSelected(False)
    except Exception:
        pass
    try:
        context.ClearDetected(False)
    except Exception:
        pass
    # OCCViewer also retains the TopoDS wrappers returned by Select().
    if hasattr(display, "selected_shapes"):
        display.selected_shapes = []


def clear_scene_safely(display, preserve_boundaries_for=None):
    """Release old AIS objects, keeping only the current adaptive boundaries."""
    clear_interactive_selection(display)
    context = display.Context
    cached = getattr(display, "_adaptive_boundary_cache", None)
    if cached is None or cached[0] is not preserve_boundaries_for:
        context.RemoveAll(False)
        display._adaptive_boundary_cache = None
        return

    # Erasing an AIS object hides its presentation without releasing it.
    # Only the adaptive boundary presentation will be reused after redraw.
    boundaries = cached[2]
    objects = AIS_ListOfInteractive()
    context.ObjectsInside(objects)
    while objects.Size():
        handle = objects.First()
        if handle in boundaries:
            context.Erase(handle, False)
        else:
            context.Remove(handle, False)
        objects.RemoveFirst()


def _build_patch_edge_compound(patches):
    """Build one wireframe shape without asking the viewer to mesh each face."""
    compound = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(compound)
    edge_count = 0
    for patch in patches:
        for edge in TopologyExplorer(patch).edges():
            builder.Add(compound, edge)
            edge_count += 1
    return compound, edge_count


def _build_adaptive_boundary_compound(patches):
    compound = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(compound)
    seen = set()
    for patch in patches:
        if not is_adaptive_patch(patch):
            continue
        for first, second in patch.boundary_segments:
            key = tuple(sorted((tuple(round(x, 8) for x in first),
                                tuple(round(x, 8) for x in second))))
            if key in seen:
                continue
            seen.add(key)
            p, q = gp_Pnt(*first), gp_Pnt(*second)
            if p.Distance(q) > 1e-9:
                builder.Add(compound, BRepBuilderAPI_MakeEdge(p, q).Edge())
    return compound, len(seen)


def _clear_adaptive_boundary_cache(display):
    cached = getattr(display, "_adaptive_boundary_cache", None)
    if cached is not None:
        for handle in cached[2]:
            display.Context.Remove(handle, False)
        display._adaptive_boundary_cache = None


def _display_adaptive_boundaries(display, patches):
    # Reuse the boundary presentation and its geometry for the same patch batch.
    cached = getattr(display, "_adaptive_boundary_cache", None)
    if cached is not None and cached[0] is patches:
        for handle in cached[2]:
            display.Context.Display(handle, False)
        return
    _clear_adaptive_boundary_cache(display)
    boundaries, count = _build_adaptive_boundary_compound(patches)
    handles = display.DisplayShape(boundaries, color=CANDIDATE, update=False) if count else []
    display._adaptive_boundary_cache = (patches, boundaries, handles)


# ---------------------------------------------------------------------------
# Scene rendering
# ---------------------------------------------------------------------------

def render_scene(display, vis, current_shape, current_faces,
                 face_centers, face_normals, center_view_points,
                 view_points, optimal_viewpoints, optimal_path,
                 sensor_volumes_list, face_obbs,
                 workpiece_coordinate_system_size,
                 workpiece_coordinate_system_objects, coordinate_systems,
                 optimal_path_objects,
                 sensor_volume_objects, obb_visualizations,
                 fit_all=True, selected_face=None, local_frame_style=None,
                 viewpoint_records=(), *, raise_on_error=False):
    """Redraw the entire scene from current state and visibility flags.

    All mutable collection handles are cleared and re-populated in-place so
    that the caller's references remain valid.

    Returns
    -------
    Display-handle collections are updated in place.
    """
    try:
        clear_scene_safely(display, preserve_boundaries_for=current_faces)
        workpiece_coordinate_system_objects.clear()
        coordinate_systems.clear()
        optimal_path_objects.clear()
        sensor_volume_objects.clear()
        obb_visualizations.clear()

        # --- model / patches ---
        if vis.model and current_shape is not None:
            if current_faces:
                colors = PATCHES
                if any(is_surface_patch(face) for face in current_faces):
                    display.DisplayShape(
                        current_shape, color=MODEL, material=Graphic3d_NOM_SATIN,
                        transparency=0.35, update=False)
                    for i, patch in enumerate(current_faces):
                        if is_surface_patch(patch):
                            display.DisplayShape(
                                patch.center, color=colors[i % len(colors)], update=False)
                    if any(is_adaptive_patch(patch) for patch in current_faces):
                        _display_adaptive_boundaries(display, current_faces)
                elif LEGACY_OCC_SAFE_RENDERING:
                    # OCCT 7.4 can calculate valid BOP faces but may access-
                    # violate in TKV3d while the viewer triangulates dozens of
                    # those faces individually. Keep the exact patches in
                    # application state and render their shared boundaries over
                    # the stable imported shape instead.
                    display.DisplayShape(
                        current_shape, color=MODEL,
                        material=Graphic3d_NOM_SATIN,
                        transparency=0.25, update=False)
                    boundary_shape, edge_count = _build_patch_edge_compound(
                        current_faces)
                    if edge_count:
                        display.DisplayShape(
                            boundary_shape, color=CANDIDATE,
                            update=False)
                else:
                    for i, face in enumerate(current_faces):
                        display.DisplayShape(face, color=colors[i % len(colors)],
                                             material=Graphic3d_NOM_SATIN, update=False)
            else:
                display.DisplayShape(current_shape, color=MODEL,
                                     material=Graphic3d_NOM_SATIN, update=False)

            if selected_face is not None:
                display.DisplayShape(selected_face, color=SELECTED,
                                     material=Graphic3d_NOM_SATIN,
                                     transparency=0.15, update=False)

        # --- face centres ---
        if vis.face_centers:
            for i, center in enumerate(face_centers):
                display.DisplayShape(center, color=CENTER, update=False)
                if i < len(current_faces):
                    normal = face_normals[i] if i < len(face_normals) else calculate_face_normal(current_faces[i])
                    tri = display_coordinate_system(
                        display, center,
                        size=local_frame_style["face_center_size"] if local_frame_style else 10.0,
                        update=False, style=local_frame_style,
                        orientation=calculate_viewpoint_pose(center, normal))
                    if tri:
                        coordinate_systems.append(tri)

        # --- normal lines ---
        if vis.normal_lines:
            if viewpoint_records:
                pairs = ((face_centers[record.face_index], record.point) for record in viewpoint_records
                         if record.candidate_index == 0 and 0 <= record.face_index < len(face_centers))
            else:
                pairs = zip(face_centers, center_view_points)
            for center, view in pairs:
                edge = BRepBuilderAPI_MakeEdge(center, view)
                if edge.IsDone():
                    display.DisplayShape(edge.Edge(), color=CANDIDATE, update=False)

        # --- viewpoints ---
        if vis.all_viewpoints:
            for record in viewpoint_records:
                center = record.candidate_index == 0
                display.DisplayShape(record.point, color=CANDIDATE if center else SENSOR, update=False)
                size_key = "center_view_size" if center else "candidate_view_size"
                size = local_frame_style[size_key] if local_frame_style else (8.0 if center else 6.0)
                tri = display_coordinate_system(display, record.point, size=size, update=False,
                                                style=local_frame_style, orientation=record.pose)
                if tri:
                    coordinate_systems.append(tri)
            if not viewpoint_records:
                for point in view_points or center_view_points:
                    display.DisplayShape(point, color=CANDIDATE, update=False)
        # --- optimal viewpoints (always drawn on top when flag set) ---
        if vis.optimal_viewpoints:
            for index, vp in enumerate(optimal_viewpoints):
                if index not in vis.hidden_path_points:
                    display.DisplayShape(vp, color=OPTIMAL, update=False)

        # --- sensor volumes ---
        if vis.sensor_volumes:
            for box, _, color in sensor_volumes_list:
                obj = display.DisplayShape(box, color=color, transparency=0.3, update=False)
                if obj:
                    sensor_volume_objects.append(obj)

        # --- OBB boxes ---
        if vis.obb_boxes:
            for obb in face_obbs:
                shape = ConvertBndToShape(obb)
                if shape:
                    obj = display.DisplayShape(shape, color=CANDIDATE,
                                               transparency=0.7, update=False)
                    if obj:
                        obb_visualizations.append(obj)

        # --- planned path ---
        if vis.planned_path and optimal_path:
            _draw_path_edges(display, optimal_path, optimal_viewpoints, optimal_path_objects)

        if fit_all:
            display.FitAll()

        # Draw the CAD-global frame after fitting the model. Combined with
        # InfiniteState this prevents a distant CAD origin from changing the
        # model's automatic zoom range.
        if vis.workpiece_coordinate_system and current_shape is not None:
            trihedron = display_workpiece_coordinate_system(
                display, shape=current_shape,
                size=(workpiece_coordinate_system_size or None))
            if trihedron is not None:
                workpiece_coordinate_system_objects.append(trihedron)
        display.Repaint()

    except Exception as e:
        if raise_on_error:
            raise
        print("Error rendering scene: {}".format(str(e)))
        import traceback
        traceback.print_exc()


# ---------------------------------------------------------------------------
# Path edge drawing
# ---------------------------------------------------------------------------

def draw_path_edges(display, path, points, path_objects):
    """Draw path edges and append handles to *path_objects*."""
    _draw_path_edges(display, path, points, path_objects)


def _draw_path_edges(display, path, points, path_objects):
    for i in range(len(path) - 1):
        start = points[path[i]]
        end = points[path[i + 1]]

        if isinstance(start, tuple) and isinstance(end, tuple):
            p1 = gp_Pnt(start[0], start[1], start[2])
            p2 = gp_Pnt(end[0], end[1], end[2])
        else:
            p1, p2 = start, end

        edge = BRepBuilderAPI_MakeEdge(p1, p2)
        if not edge.IsDone():
            continue
        obj = display.DisplayShape(edge.Edge(), color=PATH, update=False)
        if obj:
            path_objects.append(obj)


class PathPointOverlay:
    """Keep only the selected point and its proposed pose in a separate overlay."""

    def __init__(self, display):
        self.display = display
        self.objects = []

    def clear(self):
        for item in self.objects:
            self.display.Context.Remove(item, False)
        self.objects.clear()

    def show(self, state, index, draft):
        self.clear()
        context = self.display.Context
        if index in state.optimal_path and state.show_optimal_viewpoints and index not in state.hidden_path_points:
            point = state.optimal_viewpoints[index] if draft is None else gp_Pnt(*draft[0])
            ink = CANDIDATE if draft is not None else CENTER
            marker = AIS_Point(Geom_CartesianPoint(point))
            marker.SetMarker(Aspect_TOM_O_PLUS)
            marker.Attributes().SetPointAspect(Prs3d_PointAspect(Aspect_TOM_O_PLUS, ink, 4.0))
            marker.SetZLayer(Graphic3d_ZLayerId_Topmost)
            self.objects.append(marker)
            if draft is not None:
                rotation = quaternion_to_rotation(draft[1])
                frame = gp_Ax2(point, gp_Dir(*rotation[:, 2]), gp_Dir(*rotation[:, 0]))
                axes = AIS_Trihedron(Geom_Axis2Placement(frame))
                axes.SetSize(max(4.0, state.workpiece_coordinate_system_size * 0.3))
                self.objects.append(axes)
                if state.show_planned_path:
                    route = state.optimal_path
                    position = route.index(index)
                    for adjacent in (position - 1, position + 1):
                        if 0 <= adjacent < len(route):
                            neighbor = state.optimal_viewpoints[route[adjacent]]
                            edge = BRepBuilderAPI_MakeEdge(point, neighbor)
                            if edge.IsDone():
                                segment = AIS_Shape(edge.Edge())
                                segment.SetColor(ink)
                                segment.SetWidth(2.0)
                                self.objects.append(segment)
            for item in self.objects:
                context.Display(item, False)
                context.Deactivate(item)
        self.display.Repaint()


class ViewpointInspectionOverlay:
    def __init__(self, display):
        self.display = display
        self.objects = []

    def clear(self):
        for item in self.objects:
            self.display.Context.Remove(item, False)
        self.objects.clear()

    def show(self, frames, samples, frame_size):
        if not self.objects and not any(frames) and not samples:
            return
        self.clear()

        def marker(point, color, size):
            item = AIS_Point(Geom_CartesianPoint(point))
            item.SetMarker(Aspect_TOM_O_PLUS)
            item.Attributes().SetPointAspect(Prs3d_PointAspect(Aspect_TOM_O_PLUS, color, size))
            return item

        for frame, color in zip(frames, (CENTER, SELECTED)):
            if frame is None:
                continue
            point = gp_Pnt(*frame.point)
            rotation = quaternion_to_rotation(frame.orientation)
            placement = gp_Ax2(point, gp_Dir(*rotation[:, 2]), gp_Dir(*rotation[:, 0]))
            axes = AIS_Trihedron(Geom_Axis2Placement(placement))
            axes.SetSize(max(12.0, frame_size * 0.45))
            axes.SetInfiniteState(True)
            axes.SetTextColor(color)
            self.objects.extend((axes, marker(point, color, 5.0)))

        for coordinate in samples:
            self.objects.append(marker(gp_Pnt(*coordinate), SENSOR, 4.0))
        for item in self.objects:
            item.SetZLayer(Graphic3d_ZLayerId_Topmost)
            self.display.Context.Display(item, False)
            self.display.Context.Deactivate(item)
        self.display.Repaint()
