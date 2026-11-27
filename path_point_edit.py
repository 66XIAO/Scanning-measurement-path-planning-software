"""Scanner pose editing in the CAD workpiece frame."""

from dataclasses import replace
from math import degrees, dist, hypot, isfinite, radians

from OCC.Core.gp import gp_Extrinsic_XYZ, gp_Pnt, gp_Quaternion
from OCC.Core.Precision import precision

from i18n import tr
from pose_transform import EPS as QUATERNION_EPS
from state import MANUAL_VIEWPOINT, ViewpointRecord


def point_coordinates(point):
    return point.X(), point.Y(), point.Z()


def valid_orientation(pose):
    if pose is None or len(pose) != 4 or not all(isfinite(v) for v in pose):
        return False
    return QUATERNION_EPS <= hypot(*pose) < float("inf")


def fixed_xyz_angles(pose):
    magnitude = hypot(*pose)
    w, x, y, z = (value / magnitude for value in pose)
    rotation = gp_Quaternion(x, y, z, w)
    return tuple(map(degrees, rotation.GetEulerAngles(gp_Extrinsic_XYZ)))


def fixed_xyz_quaternion(angles):
    rotation = gp_Quaternion()
    rotation.SetEulerAngles(gp_Extrinsic_XYZ, *map(radians, angles))
    return rotation.W(), rotation.X(), rotation.Y(), rotation.Z()


def path_point_pose(state, index):
    point = state.optimal_viewpoints[index]
    pairs = state.optimal_viewpoints_with_pose
    pose = pairs[index][1] if index < len(pairs) else None
    return point_coordinates(point), tuple(pose) if valid_orientation(pose) else None


def open_path_length(points, order):
    return sum(points[first].Distance(points[second])
               for first, second in zip(order, order[1:]))


def apply_path_point_pose(state, index, position, orientation):
    """Validate before updating the three canonical representations together."""
    if index not in state.optimal_path:
        raise ValueError(tr("scene.pose.stale"))
    original_position, original_orientation = path_point_pose(state, index)
    if original_orientation is None:
        raise ValueError(tr("scene.pose.missing"))
    if len(position) != 3 or not all(isfinite(v) for v in position) or not valid_orientation(orientation):
        raise ValueError(tr("scene.pose.invalid"))
    if position == original_position and orientation == original_orientation:
        return False

    points = state.optimal_viewpoints
    moved = position != original_position
    if moved:
        for other, point in enumerate(points):
            if other != index and dist(position, point_coordinates(point)) <= precision.Confusion():
                raise ValueError(tr("scene.pose.coincident", number=other + 1))
    updated = gp_Pnt(*position) if moved else points[index]
    original_records = state.optimal_viewpoint_records
    pairs = state.optimal_viewpoints_with_pose
    records = list(original_records[:len(pairs)])
    for number in range(len(records), len(pairs)):
        point, pose = pairs[number]
        records.append(ViewpointRecord(point, pose, number, "optimal", global_index=number))
    records[index] = replace(records[index], point=updated, pose=orientation,
                             kind=MANUAL_VIEWPOINT, collision=False)
    if moved:
        path_points = list(points)
        path_points[index] = updated
        length = open_path_length(path_points, state.optimal_path)

    points[index] = updated
    pairs[index] = updated, orientation
    original_records[:] = records
    if moved:
        state.last_path_length = length
        state.path_algorithm_diagnostics.clear()
    state.invalidate_after_path_edit()
    return True
