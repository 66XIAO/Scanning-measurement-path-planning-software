"""Generate, group and score scanner viewpoints."""

import math
from dataclasses import dataclass
from OCC.Core.gp import (
    gp_Pnt, gp_Vec, gp_Dir, gp_Ax3, gp_Trsf,
)
from OCC.Display.OCCViewer import rgb_color

from geometry import generate_viewpoint, calculate_face_normal, display_coordinate_system
from config import VIEWPOINT_DISTANCE, NUM_CANDIDATES_PER_FACE, ZENITH_ANGLE_DEG, ViewpointParameters
from viewpoint_sampling import SAMPLES_PER_FACE, tangent_x


# ---------------------------------------------------------------------------
# Pose (quaternion) calculation
# ---------------------------------------------------------------------------

def calculate_viewpoint_pose(viewpoint, normal, center=None):
    """Compute the quaternion (w, x, y, z) for *viewpoint*.

    The local Z axis points from *viewpoint* towards *center* (if given),
    otherwise along *normal*.  X is derived via Gram-Schmidt.

    Returns
    -------
    tuple of (w, x, y, z)
    """
    try:
        z_vec = _pose_z_axis(viewpoint, normal, center)
        x_vec = tangent_x(z_vec)

        local_cs = gp_Ax3(viewpoint, gp_Dir(z_vec), gp_Dir(x_vec))
        world_cs = gp_Ax3(gp_Pnt(), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0))

        tr = gp_Trsf()
        tr.SetTransformation(local_cs, world_cs)
        q = tr.GetRotation()
        return (q.W(), q.X(), q.Y(), q.Z())
    except Exception as e:
        print("Error calculating viewpoint pose: {}".format(str(e)))
        return (1.0, 0.0, 0.0, 0.0)


def _pose_z_axis(viewpoint, normal, center):
    if center is not None:
        z = gp_Vec(viewpoint, center)
        if z.Magnitude() > 0:
            z.Normalize()
            return z
    if isinstance(normal, gp_Vec):
        return normal.Normalized()
    if hasattr(normal, 'X'):
        return gp_Vec(normal.X(), normal.Y(), normal.Z()).Normalized()
    try:
        x, y, z = normal
        return gp_Vec(x, y, z).Normalized()
    except Exception:
        return gp_Vec(0, 0, 1).Normalized()


# ---------------------------------------------------------------------------
# Center viewpoint generation
# ---------------------------------------------------------------------------

def build_center_viewpoints(display, faces, centers, normals,
                            distance=VIEWPOINT_DISTANCE, render=True):
    """Generate one center viewpoint per face.

    Parameters
    ----------
    display : OCC viewer
    faces, centers, normals : lists of equal length

    Returns
    -------
    (center_vps, center_vps_with_pose, normal_line_objects)
        center_vps : list of gp_Pnt
        center_vps_with_pose : list of (gp_Pnt, (w,x,y,z))
        normal_line_objects : list of display handles for the centre-to-vp lines
    """
    center_vps = []
    center_vps_with_pose = []
    normal_line_objects = []

    count = min(len(faces), len(centers))

    for i in range(count):
        center = centers[i]
        normal = normals[i] if i < len(normals) else calculate_face_normal(faces[i])

        vp = generate_viewpoint(center, normal, distance)
        center_vps.append(vp)

        pose = calculate_viewpoint_pose(vp, normal, center)
        center_vps_with_pose.append((vp, pose))

        if render:
            # Compatibility mode for non-orchestrated callers. The main GUI
            # passes render=False and performs one unified state render.
            display.DisplayShape(vp, color=rgb_color(0, 0, 1), update=False)
            from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
            edge = BRepBuilderAPI_MakeEdge(center, vp)
            line_obj = display.DisplayShape(
                edge.Edge(), color=rgb_color(0.5, 0.5, 1.0), update=False)
            if line_obj:
                normal_line_objects.append(line_obj)
            display_coordinate_system(
                display, vp, normal, size=50, center=center)

    return center_vps, center_vps_with_pose, normal_line_objects


# ---------------------------------------------------------------------------
# Candidate viewpoint generation (center + N tilted per face)
# ---------------------------------------------------------------------------

def build_candidate_viewpoints(display, faces, centers, normals,
                               distance=VIEWPOINT_DISTANCE,
                               num_candidates=NUM_CANDIDATES_PER_FACE,
                               zenith_deg=ZENITH_ANGLE_DEG,
                               render=True, azimuth_start_deg=0.0):
    """Generate center + *num_candidates* tilted viewpoints per face.

    Returns
    -------
    (all_vps, all_vps_with_pose, center_vps, normal_line_objects, coordinate_systems)
    """
    all_center_vps = []
    center_poses = []
    all_non_center_vps = []
    non_center_poses = []
    normal_line_objects = []
    coord_systems = []

    count = min(len(faces), len(centers))
    ViewpointParameters(num_candidates, zenith_deg, azimuth_start_deg)
    zenith_rad = math.radians(zenith_deg)

    for i in range(count):
        center = centers[i]
        main_normal = normals[i] if i < len(normals) else calculate_face_normal(faces[i])
        main_normal = main_normal.Normalized()

        # --- centre viewpoint ---
        cv = generate_viewpoint(center, main_normal, distance)
        all_center_vps.append(cv)
        cp = calculate_viewpoint_pose(cv, main_normal, center)
        center_poses.append(cp)

        if render:
            display.DisplayShape(cv, color=rgb_color(0, 0, 1), update=False)
            tri = display_coordinate_system(
                display, cv, main_normal, size=8.0, center=center)
            if tri:
                coord_systems.append(tri)

            # --- normal line (centre -> centre viewpoint) ---
            from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
            edge = BRepBuilderAPI_MakeEdge(center, cv)
            lo = display.DisplayShape(
                edge.Edge(), color=rgb_color(0.5, 0.5, 1.0), update=False)
            if lo:
                normal_line_objects.append(lo)

        # --- tilted candidates ---
        x_vec = tangent_x(main_normal)
        y_vec = main_normal.Crossed(x_vec)
        axial = main_normal.Multiplied(math.cos(zenith_rad))
        radial = math.sin(zenith_rad)

        for az_idx in range(num_candidates):
            az_deg = azimuth_start_deg + 360.0 / num_candidates * az_idx
            az_rad = math.radians(az_deg)
            rot_normal = (axial + x_vec.Multiplied(radial * math.cos(az_rad))
                          + y_vec.Multiplied(radial * math.sin(az_rad)))
            cand = generate_viewpoint(center, rot_normal, distance)
            all_non_center_vps.append(cand)
            non_center_poses.append(calculate_viewpoint_pose(cand, rot_normal, center))
            if render:
                display.DisplayShape(cand, color=rgb_color(0, 0.5, 0.5), update=False)
                tri2 = display_coordinate_system(display, cand, rot_normal, size=6.0, center=center)
                if tri2:
                    coord_systems.append(tri2)

    # Merge: centres first, then non-centres
    all_vps = list(all_center_vps) + list(all_non_center_vps)
    all_poses = list(center_poses) + list(non_center_poses)
    all_with_pose = list(zip(all_vps, all_poses))

    return all_vps, all_with_pose, all_center_vps, normal_line_objects, coord_systems


def group_viewpoint_records(records):
    groups = {}
    for record in records:
        groups.setdefault(record.face_index, []).append(record)
    for group in groups.values():
        group.sort(key=lambda record: record.candidate_index)
    return groups


@dataclass(frozen=True)
class ViewpointScore:
    record: object
    distances: tuple
    deviations: tuple
    total: float


def rank_viewpoints(records, samples):
    if samples is None or len(samples) != SAMPLES_PER_FACE:
        raise ValueError("Nine valid face samples are required")
    scores = []
    for record in records:
        distances = tuple(math.dist(record.point.Coord(), sample) for sample in samples)
        deviations = tuple(abs(distance - VIEWPOINT_DISTANCE) for distance in distances)
        scores.append(ViewpointScore(record, distances, deviations, math.fsum(deviations)))
    scores.sort(key=lambda score: score.total)
    ranked = []
    start = 0
    while start < len(scores):
        end = start + 1
        while end < len(scores) and scores[end].total - scores[start].total <= 1e-6:
            end += 1
        ranked.extend(sorted(scores[start:end], key=lambda score: score.record.candidate_index))
        start = end
    return ranked
