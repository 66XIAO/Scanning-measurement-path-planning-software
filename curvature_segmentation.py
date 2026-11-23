"""Independent curvature-adaptive partitioning of trimmed CAD surfaces.

The mesh describes material and connectivity; CAD differential properties drive
refinement and supply the actual representative points. No Boolean face splits
or global projection grid are used. Diagnostics describe sampled geometric
checks, not a proof of a continuous error bound.
"""
from dataclasses import asdict, dataclass, field
import math
import time

import numpy as np
from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
from OCC.Core.BRepBndLib import brepbndlib
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Copy
from OCC.Core.BRepClass import BRepClass_FaceClassifier
from OCC.Core.BRepLProp import BRepLProp_SLProps
from OCC.Core.BRepMesh import BRepMesh_IncrementalMesh
from OCC.Core.BRepTools import breptools
from OCC.Core.Bnd import Bnd_OBB
from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_IN, TopAbs_ON, TopAbs_REVERSED
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopLoc import TopLoc_Location
from OCC.Core.gp import gp_Pnt, gp_Vec


class SegmentationCancelled(RuntimeError):
    pass


@dataclass
class CurvatureConfig:
    max_size: float
    deviation: float
    normal_angle_deg: float = 10.0
    min_size: float = 0.01
    max_regions: int = 5000

    def validate(self):
        for name in ("max_size", "deviation", "normal_angle_deg", "min_size"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError("{} must be positive and finite".format(name))
        if self.min_size > self.max_size:
            raise ValueError("Minimum size exceeds maximum size")
        if self.normal_angle_deg >= 90:
            raise ValueError("Normal angle must be less than 90 degrees")
        if isinstance(self.max_regions, bool) or int(self.max_regions) != self.max_regions or self.max_regions < 1:
            raise ValueError("Region limit must be a positive integer")
        return self


@dataclass
class CurvatureRequest:
    config: CurvatureConfig
    mode: str = "target_count"
    target_region_count: int = 100
    exact_count: bool = False


@dataclass
class AdaptivePatch:
    source_face: object
    source_face_index: int
    region_id: int
    center: object
    normal: object
    area: float
    triangle_count: int
    bounds: tuple
    representative_uv: tuple
    boundary_segments: list
    curvature_max: float
    sampled_deviation: float
    sampled_normal_angle_deg: float
    size: float
    depth: int
    termination: str = "satisfied"
    violations: list = field(default_factory=list)
    strategy: str = "curvature_adaptive"


def is_adaptive_patch(value):
    return isinstance(value, AdaptivePatch)


def recommend_curvature_config(shape):
    box = Bnd_OBB()
    # Ignore display triangulations: automatic parameters must not change just
    # because the viewer has meshed the same CAD object at another resolution.
    brepbndlib.AddOBB(_copy_without_mesh(shape), box, False, False, True)
    if box.IsVoid():
        raise ValueError("Cannot determine the model size")
    diagonal = 2 * math.sqrt(sum(value ** 2 for value in (
        box.XHSize(), box.YHSize(), box.ZHSize())))
    if not math.isfinite(diagonal) or diagonal <= 1e-9:
        raise ValueError("Model has zero or invalid extent")
    return CurvatureConfig(diagonal / 10, diagonal / 1000,
                           min_size=diagonal / 10000)


def _copy_without_mesh(shape):
    copied = BRepBuilderAPI_Copy(shape, True, False).Shape()
    try:
        breptools.Clean(copied, True)
    except TypeError:
        breptools.Clean(copied)
    return copied


def _check_cancel(cancelled):
    if cancelled is not None and cancelled():
        raise SegmentationCancelled("Curvature segmentation cancelled")


def _key(point, tolerance):
    return tuple(np.rint(np.asarray(point[:3]) / tolerance).astype(np.int64))


def _edge_map(triangles, tolerance):
    edges = {}
    for index, triangle in enumerate(triangles):
        keys = [_key(vertex, tolerance) for vertex in triangle]
        for a, b in ((0, 1), (1, 2), (2, 0)):
            edge = tuple(sorted((keys[a], keys[b])))
            edges.setdefault(edge, []).append((index, triangle[a, :3], triangle[b, :3]))
    return edges


def _components(triangles, tolerance):
    if len(triangles) <= 1:
        return [triangles] if len(triangles) else []
    parent = list(range(len(triangles)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for owners in _edge_map(triangles, tolerance).values():
        first = find(owners[0][0])
        for other in owners[1:]:
            parent[find(other[0])] = first
    groups = {}
    for i in range(len(triangles)):
        groups.setdefault(find(i), []).append(i)
    return [triangles[indices] for indices in groups.values()]


def _areas(triangles):
    return np.linalg.norm(np.cross(triangles[:, 1, :3] - triangles[:, 0, :3],
                                   triangles[:, 2, :3] - triangles[:, 0, :3]), axis=1) / 2


class _FaceGeometry:
    def __init__(self, face, index, tolerance, reference_normal):
        self.face, self.index, self.tolerance = face, index, tolerance
        self.adaptor = BRepAdaptor_Surface(face)
        self.sign = -1 if face.Orientation() == TopAbs_REVERSED else 1
        self.reference = reference_normal
        self.reference_aligned = False
        self.cache = {}
        self.undefined_curvatures = 0

    def evaluate(self, uv):
        key = tuple(round(float(value), 13) for value in uv)
        if key in self.cache:
            return self.cache[key]
        u, v = map(float, uv)
        point, du, dv = gp_Pnt(), gp_Vec(), gp_Vec()
        self.adaptor.D1(u, v, point, du, dv)
        if not all(math.isfinite(value) for value in (
                point.X(), point.Y(), point.Z(), du.X(), du.Y(), du.Z(), dv.X(), dv.Y(), dv.Z())):
            raise ValueError("Non-finite CAD differential geometry at UV {}".format(key))
        normal = du.Crossed(dv)
        derivative_scale = max(du.Magnitude(), dv.Magnitude(), 1e-12)
        if (min(du.Magnitude(), dv.Magnitude()) <= derivative_scale * 1e-10
                or normal.Magnitude() <= du.Magnitude() * dv.Magnitude() * 1e-12):
            raise ValueError("Undefined CAD normal at UV {}".format(key))
        normal.Normalize()
        if self.reference is not None and not self.reference_aligned:
            if normal.Dot(self.reference) * self.sign < 0:
                self.sign *= -1
            self.reference_aligned = True
        if self.sign < 0:
            normal.Reverse()
        curvature = None
        try:
            props = BRepLProp_SLProps(self.adaptor, u, v, 2, 1e-9)
            if props.IsCurvatureDefined():
                curvature = max(abs(props.MaxCurvature()), abs(props.MinCurvature()))
                if not math.isfinite(curvature):
                    curvature = None
        except (RuntimeError, ValueError):
            pass
        if curvature is None:
            self.undefined_curvatures += 1
        result = (np.array((point.X(), point.Y(), point.Z())),
                  np.array((normal.X(), normal.Y(), normal.Z())), curvature)
        self.cache[key] = result
        return result

    def contains(self, point):
        try:
            classifier = BRepClass_FaceClassifier(self.face, gp_Pnt(*point), self.tolerance, True)
        except TypeError:
            classifier = BRepClass_FaceClassifier(self.face, gp_Pnt(*point), self.tolerance)
        return classifier.State() in (TopAbs_IN, TopAbs_ON)


def _metrics(triangles, face, config, cancelled):
    weights = _areas(triangles)
    area = float(weights.sum())
    centroids = triangles[:, :, :3].mean(axis=1)
    weighted_center = np.average(centroids, axis=0, weights=weights)
    # Prefer an interior CAD point near the area centroid, not the 3D centroid.
    order = np.argsort(np.linalg.norm(centroids - weighted_center, axis=1))
    representative = None
    for index in order:
        _check_cancel(cancelled)
        uv = triangles[index, :, 3:].mean(axis=0)
        try:
            point, normal, _ = face.evaluate(uv)
            if face.contains(point):
                representative = (uv, point, normal)
                break
        except (RuntimeError, ValueError):
            continue
    if representative is None:
        raise ValueError("No valid interior representative on CAD face {}".format(face.index))
    uv, center, normal = representative
    # Each triangle contributes vertices, three edge midpoints and its centroid.
    probes = np.concatenate((triangles[:, 0, 3:], triangles[:, 1, 3:],
                             triangles[:, 2, 3:],
                             (triangles[:, 0, 3:] + triangles[:, 1, 3:]) / 2,
                             (triangles[:, 1, 3:] + triangles[:, 2, 3:]) / 2,
                             (triangles[:, 2, 3:] + triangles[:, 0, 3:]) / 2,
                             triangles[:, :, 3:].mean(axis=1)))
    # Never round the UV coordinates used for CAD evaluation: at sphere poles
    # rounding across a parameter endpoint can reverse a tiny derivative.
    probes = np.unique(probes, axis=0)
    points, normals, curvatures = [], [], []
    for i, probe in enumerate(probes):
        if i % 128 == 0:
            _check_cancel(cancelled)
        try:
            p, n, k = face.evaluate(probe)
        except (RuntimeError, ValueError):
            # Singular endpoints are checked by interior probes. An entirely
            # singular region cannot produce the representative above.
            continue
        points.append(p)
        normals.append(n)
        if k is not None:
            curvatures.append(k)
    points, normals = np.asarray(points), np.asarray(normals)
    if len(points) == 0:
        raise ValueError("No valid CAD geometry probes")
    displacement = points - center
    size = 2 * float(np.max(np.linalg.norm(displacement, axis=1)))
    deviation = float(np.max(np.abs(displacement @ normal)))
    angle = math.degrees(math.acos(float(np.clip(np.min(normals @ normal), -1, 1))))
    kappa = max(curvatures) if curvatures else None
    target = config.max_size
    if kappa is not None and kappa > 1e-12:
        target = min(target, math.sqrt(8 * config.deviation / kappa),
                     2 * math.radians(config.normal_angle_deg) / kappa)
    violations = []
    if size > target * (1 + 1e-8):
        violations.append("size_or_curvature")
    if deviation > config.deviation * (1 + 1e-8):
        violations.append("deviation")
    if angle > config.normal_angle_deg * (1 + 1e-8):
        violations.append("normal_angle")
    # Undefined curvature is not treated as flat: actual deviation and normal
    # checks still drive refinement and the diagnostic records the fallback.
    bounds = tuple(np.min(points, axis=0)) + tuple(np.max(points, axis=0))
    return dict(area=area, center=center, normal=normal, uv=uv, size=size,
                deviation=deviation, angle=angle, kappa=kappa or 0.0,
                bounds=bounds, violations=violations)


def _clip(triangle, axis, offset, positive):
    values = triangle[:, :3] @ axis - offset
    if not positive:
        values = -values
    output = []
    for i in range(3):
        previous, current = triangle[i - 1], triangle[i]
        a, b = values[i - 1], values[i]
        if (a >= 0) != (b >= 0):
            ratio = a / (a - b)
            output.append(previous + ratio * (current - previous))
        if b >= 0:
            output.append(current)
    return [np.array((output[0], output[i], output[i + 1]))
            for i in range(1, len(output) - 1)]


def _split(triangles, tolerance):
    points = triangles[:, :, :3].reshape(-1, 3)
    centered = points - points.mean(axis=0)
    _, vectors = np.linalg.eigh(centered.T @ centered)
    axis = vectors[:, -1]
    # Canonical direction keeps traversal deterministic for a fixed input.
    if axis[np.argmax(np.abs(axis))] < 0:
        axis = -axis
    projected = points @ axis
    offset = float((projected.min() + projected.max()) / 2)
    children = []
    for positive in (False, True):
        fragments = [piece for triangle in triangles for piece in _clip(triangle, axis, offset, positive)]
        if fragments:
            fragments = np.asarray(fragments)
            fragments = fragments[_areas(fragments) > tolerance ** 2 * 1e-3]
            children.extend(_components(fragments, tolerance))
    return children


def _prepare_control_mesh(shape, config, cancelled, reference_normal):
    _check_cancel(cancelled)
    # Meshing a private copy prevents worker meshing from changing the viewer's
    # cached triangulation or the two other segmentation algorithms' input.
    copied = _copy_without_mesh(shape)
    linear_deflection = config.deviation / 4
    mesher = BRepMesh_IncrementalMesh(copied, linear_deflection, False,
                                     math.radians(config.normal_angle_deg) / 3, True)
    mesher.Perform()
    if not mesher.IsDone():
        raise RuntimeError("Control mesh generation failed")
    _check_cancel(cancelled)
    tolerance = max(config.min_size * 1e-5, 1e-9)
    pending, contexts = [], []
    source_area, triangle_count = 0.0, 0
    explorer = TopExp_Explorer(copied, TopAbs_FACE)
    while explorer.More():
        _check_cancel(cancelled)
        face = explorer.Current()
        context = _FaceGeometry(face, len(contexts) + 1, tolerance * 10, reference_normal)
        contexts.append(context)
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation(face, location)
        if mesh is None or mesh.NbTriangles() == 0 or not mesh.HasUVNodes():
            raise ValueError("Face {} has no usable UV triangulation".format(context.index))
        nodes = []
        for i in range(1, mesh.NbNodes() + 1):
            p = mesh.Node(i).Transformed(location.Transformation())
            uv = mesh.UVNode(i)
            nodes.append((p.X(), p.Y(), p.Z(), uv.X(), uv.Y()))
        nodes = np.asarray(nodes)
        triangles = np.asarray([nodes[np.asarray(mesh.Triangle(i).Get()) - 1]
                                for i in range(1, mesh.NbTriangles() + 1)])
        triangles = triangles[_areas(triangles) > tolerance ** 2 * 1e-3]
        if not len(triangles):
            raise ValueError("Face {} has zero mesh area".format(context.index))
        source_area += float(_areas(triangles).sum())
        triangle_count += len(triangles)
        pending.extend((part, context, 0) for part in _components(triangles, tolerance))
        explorer.Next()
    if not pending:
        raise ValueError("Shape contains no usable faces")
    if len(pending) > config.max_regions:
        raise ValueError("Region limit is smaller than the number of source components")
    if triangle_count > 300000:
        raise ValueError("Control mesh exceeds 300000 triangles; increase the deviation tolerance")
    return pending, contexts, source_area, triangle_count, linear_deflection, tolerance


def _make_patch(triangles, face, depth, metric, tolerance, region_id,
                termination="satisfied", violations=None):
    boundaries = [tuple(tuple(float(x) for x in p) for p in owners[0][1:])
                  for owners in _edge_map(triangles, tolerance).values() if len(owners) == 1]
    return AdaptivePatch(
        source_face=face.face, source_face_index=face.index, region_id=region_id,
        center=gp_Pnt(*metric["center"]), normal=gp_Vec(*metric["normal"]),
        area=metric["area"], triangle_count=len(triangles), bounds=metric["bounds"],
        representative_uv=tuple(metric["uv"]), boundary_segments=boundaries,
        curvature_max=metric["kappa"], sampled_deviation=metric["deviation"],
        sampled_normal_angle_deg=metric["angle"], size=metric["size"], depth=depth,
        termination=termination, violations=list(metric["violations"] if violations is None else violations))


def segment_curvature_adaptive(shape, config=None, cancelled=None, reference_normal=None,
                               *, target_region_count=None, exact_count=False):
    """Return patches and diagnostics; optional count control preserves the old API."""
    started = time.perf_counter()
    config = config or recommend_curvature_config(shape)
    if isinstance(config, dict):
        config = CurvatureConfig(**config)
    config.validate()
    if target_region_count is not None:
        from curvature_count import segment_to_count
        return segment_to_count(shape, config, target_region_count, exact_count,
                                cancelled, reference_normal, started)
    if exact_count:
        raise ValueError("Exact count requires a target region count")
    pending, contexts, source_area, triangle_count, linear_deflection, tolerance = (
        _prepare_control_mesh(shape, config, cancelled, reference_normal))
    patches = []
    while pending:
        _check_cancel(cancelled)
        triangles, face, depth = pending.pop()
        metric = _metrics(triangles, face, config, cancelled)
        termination = "satisfied"
        if metric["violations"]:
            if metric["size"] <= config.min_size or depth >= 40:
                termination = "minimum_size" if depth < 40 else "depth_limit"
            elif len(patches) + len(pending) + 2 > config.max_regions:
                termination = "region_limit"
            else:
                children = _split(triangles, tolerance)
                if len(children) >= 2 and len(patches) + len(pending) + len(children) <= config.max_regions:
                    pending.extend((part, face, depth + 1) for part in reversed(children))
                    continue
                termination = "unsplittable" if len(children) < 2 else "region_limit"
        patches.append(_make_patch(triangles, face, depth, metric, tolerance,
                                   len(patches), termination))
    total_area = sum(patch.area for patch in patches)
    ratio = total_area / source_area
    if abs(ratio - 1) > 1e-6:
        raise RuntimeError("Adaptive partition failed mesh area conservation: {}".format(ratio))
    incomplete = sum(bool(patch.violations) for patch in patches)
    undefined = sum(context.undefined_curvatures for context in contexts)
    warnings = []
    if incomplete:
        warnings.append("{} regions retain unmet geometric thresholds".format(incomplete))
    if undefined:
        warnings.append("Curvature unavailable at {} probes; direct geometry checks used".format(undefined))
    return patches, {
        "strategy": "curvature_adaptive", "parameters": asdict(config),
        "original_face_count": len(contexts), "patch_count": len(patches),
        "source_mesh_area": source_area, "patch_area_sum": total_area, "area_ratio": ratio,
        "mesh_triangle_count": triangle_count, "mesh_linear_deflection": linear_deflection,
        "max_sampled_deviation": max(p.sampled_deviation for p in patches),
        "max_sampled_normal_angle_deg": max(p.sampled_normal_angle_deg for p in patches),
        "unmet_region_count": incomplete, "undefined_curvature_probes": undefined,
        "status": "partial" if incomplete else "complete", "warnings": warnings,
        "seconds": time.perf_counter() - started,
    }
