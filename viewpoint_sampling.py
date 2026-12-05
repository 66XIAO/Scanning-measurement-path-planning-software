"""Representative points on trimmed CAD faces and their scoring regions."""

import numpy as np
from OCC.Core.BRep import BRep_Tool
from OCC.Core.BRepAdaptor import BRepAdaptor_Surface
from OCC.Core.BRepBuilderAPI import BRepBuilderAPI_Copy
from OCC.Core.BRepClass import BRepClass_FaceClassifier
from OCC.Core.BRepGProp import brepgprop
from OCC.Core.BRepMesh import BRepMesh_IncrementalMesh
from OCC.Core.GeomAPI import GeomAPI_ProjectPointOnSurf
from OCC.Core.GProp import GProp_GProps
from OCC.Core.TopAbs import TopAbs_EDGE, TopAbs_IN, TopAbs_ON
from OCC.Core.TopExp import TopExp_Explorer
from OCC.Core.TopLoc import TopLoc_Location
from OCC.Core.TopoDS import topods
from OCC.Core.gp import gp_Pnt, gp_Pnt2d, gp_Vec

SAMPLES_PER_FACE = 9


def tangent_x(normal):
    ref = gp_Vec(1, 0, 0)
    if abs(ref.Dot(normal)) > 0.999:
        ref = gp_Vec(0, 1, 0)
    return (ref - normal.Multiplied(ref.Dot(normal))).Normalized()


class TrimmedSurface:
    def __init__(self, face):
        self.face = topods.Face(face)
        self.surface = BRepAdaptor_Surface(self.face)
        self.tolerance = max(BRep_Tool.Tolerance(self.face), 1e-9)
        # OCC's bounding-box filter pays off for faces with many trim edges.
        edges = TopExp_Explorer(self.face, TopAbs_EDGE)
        for _ in range(10):
            if not edges.More():
                break
            edges.Next()
        self._use_trim_bounds = edges.More()

    def point(self, uv):
        u, v = map(float, uv)
        query = gp_Pnt2d(u, v)
        if self._use_trim_bounds:
            try:
                classifier = BRepClass_FaceClassifier(self.face, query, self.tolerance, True)
            except TypeError:
                # Older pythonOCC bindings only expose the three-argument overload.
                self._use_trim_bounds = False
        if not self._use_trim_bounds:
            classifier = BRepClass_FaceClassifier(self.face, query, self.tolerance)
        if classifier.State() not in (TopAbs_IN, TopAbs_ON):
            raise ValueError("Sampling coordinate is outside the trimmed face")
        point = self.surface.Value(u, v)
        if not np.all(np.isfinite(point.Coord())):
            raise ValueError("Non-finite point on the trimmed face")
        return point

    def site(self, uv, reference=None):
        point = self.point(uv)
        du, dv = gp_Vec(), gp_Vec()
        self.surface.D1(float(uv[0]), float(uv[1]), gp_Pnt(), du, dv)
        normal = du.Crossed(dv).Normalized()
        if normal.Dot(reference if reference is not None else gp_Vec(0, 0, 1)) < 0:
            normal.Reverse()
        return point, normal


def _mesh_areas(triangles):
    xyz = triangles[:, :, :3]
    return 0.5 * np.linalg.norm(np.cross(xyz[:, 1] - xyz[:, 0], xyz[:, 2] - xyz[:, 0]), axis=1)


def representative(triangles, evaluate, target=None):
    xyz = triangles[:, :, :3].mean(axis=1)
    if target is None:
        areas = _mesh_areas(triangles)
        target = np.average(xyz, weights=areas, axis=0)
        uv_triangles = triangles[:, :, 3:]
        uv = np.average(uv_triangles.mean(axis=1), weights=areas, axis=0)

        def cross2(a, b):
            return a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]

        a, b, c = uv_triangles.transpose(1, 0, 2)
        signs = np.stack((cross2(b - a, uv - a), cross2(c - b, uv - b), cross2(a - c, uv - c)))
        inside = np.any((np.all(signs >= 0, axis=0) | np.all(signs <= 0, axis=0)) &
                        (cross2(b - a, c - a) != 0))
        if inside:
            try:
                return evaluate(uv)
            except (RuntimeError, ValueError):
                pass
    order = np.argsort(np.sum((xyz - target) ** 2, axis=1), kind="stable")
    for index in order:
        try:
            return evaluate(triangles[index, :, 3:].mean(axis=0))
        except (RuntimeError, ValueError):
            continue
    raise ValueError("No valid representative within the trimmed region")


def clip_triangle(triangle, axis, offset, positive):
    values = triangle[:, :3] @ axis - offset
    if not positive:
        values = -values
    output = []
    for i in range(3):
        previous, current = triangle[i - 1], triangle[i]
        a, b = values[i - 1], values[i]
        if (a >= 0) != (b >= 0):
            output.append(previous + (a / (a - b)) * (current - previous))
        if b >= 0:
            output.append(current)
    return [np.array((output[0], output[i], output[i + 1]))
            for i in range(1, len(output) - 1)]


def _area_thirds(triangles, axis):
    projected = np.sort(triangles[:, :, :3] @ axis, axis=1)
    low, middle, high = projected.T
    areas = _mesh_areas(triangles)
    lo, hi = float(low.min()), float(high.max())
    if hi - lo <= 1e-12:
        raise ValueError("Region has no span along a scoring axis")

    def quantile(target):
        left, right = lo, hi
        for _ in range(28):
            cut = (left + right) / 2
            # Cross-sections of a triangle grow linearly. Its clipped area
            # fraction is quadratic on either side of the middle vertex.
            fraction = np.where(high <= cut, 1.0, 0.0)
            leading = (low < cut) & (cut < middle)
            trailing = (middle <= cut) & (cut < high)
            fraction[leading] = ((cut - low[leading]) ** 2 /
                                 ((middle[leading] - low[leading]) * (high[leading] - low[leading])))
            fraction[trailing] = (1 - (high[trailing] - cut) ** 2 /
                                  ((high[trailing] - middle[trailing]) * (high[trailing] - low[trailing])))
            if float(areas @ fraction) < target:
                left = cut
            else:
                right = cut
        return (left + right) / 2

    def split(pieces, cut):
        projected = pieces[:, :, :3] @ axis
        before = (projected <= cut).all(axis=1)
        after = (projected >= cut).all(axis=1) & ~before
        intersected = pieces[~(before | after)]
        result = []
        for positive, mask in ((False, before), (True, after)):
            fragments = [part for tri in intersected for part in clip_triangle(tri, axis, cut, positive)]
            part = np.concatenate((pieces[mask], np.asarray(fragments))) if fragments else pieces[mask]
            part = part[_mesh_areas(part) > 0.0]
            if not len(part):
                raise ValueError("An equal-area scoring region is empty")
            result.append(part)
        return result

    third = float(areas.sum()) / 3
    first, remainder = split(triangles, quantile(third))
    second, last = split(remainder, quantile(2 * third))
    return first, second, last


def scoring_points(triangles, surface, normal):
    """Return nine surface points as XYZ tuples, or an empty tuple for invalid geometry."""
    try:
        x = tangent_x(normal.Normalized())
        y = normal.Normalized().Crossed(x)
        bands = _area_thirds(np.asarray(triangles, dtype=float), np.asarray(x.Coord()))
        return tuple(tuple(representative(cell, surface.point).Coord())
                     for band in bands for cell in _area_thirds(band, np.asarray(y.Coord())))
    except (ArithmeticError, RuntimeError, ValueError):
        return ()


def cad_face_target(face):
    """Get a valid on-face center, normal and nine samples without meshing the live model."""
    face = topods.Face(face)
    props = GProp_GProps()
    brepgprop.SurfaceProperties(face, props)
    centroid = props.CentreOfMass()
    copy = topods.Face(BRepBuilderAPI_Copy(face, True, False).Shape())
    mesher = BRepMesh_IncrementalMesh(copy, max(np.sqrt(props.Mass()) / 300, 1e-5), False, 0.18, True)
    location = TopLoc_Location()
    mesh = BRep_Tool.Triangulation(copy, location)
    if not mesher.IsDone() or mesh is None or not mesh.NbTriangles() or not mesh.HasUVNodes():
        raise ValueError("CAD face has no usable UV triangles")
    transform = location.Transformation()
    nodes = np.array([(*mesh.Node(i).Transformed(transform).Coord(), *mesh.UVNode(i).Coord())
                      for i in range(1, mesh.NbNodes() + 1)])
    triangles = nodes[np.asarray([mesh.Triangle(i).Get() for i in range(1, mesh.NbTriangles() + 1)]) - 1]
    triangles = triangles[_mesh_areas(triangles) > 0.0]
    if not len(triangles):
        raise ValueError("CAD face has no positive-area triangles")
    surface = TrimmedSurface(copy)
    try:
        projection = GeomAPI_ProjectPointOnSurf(centroid, BRep_Tool.Surface(copy))
        center, normal = surface.site(projection.LowerDistanceParameters())
    except (RuntimeError, ValueError):
        center, normal = representative(triangles, surface.site, np.asarray(centroid.Coord()))
    return center, normal, scoring_points(triangles, surface, normal)
