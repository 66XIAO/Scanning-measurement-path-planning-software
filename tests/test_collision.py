import math
import unittest
from itertools import product

try:
    from OCC.Core.Bnd import Bnd_OBB
    from OCC.Core.gp import gp_Dir, gp_Pnt
    from collision import check_collision_sweep
except ImportError:
    Bnd_OBB = None


def box_vertices(x, y, z, angle=0.0):
    cosine, sine = math.cos(angle), math.sin(angle)
    return [gp_Pnt(x + u * cosine - v * sine, y + u * sine + v * cosine, z + w)
            for u, v, w in product((-1, 1), repeat=3)]


def make_obb(vertices):
    box = Bnd_OBB()
    for vertex in vertices:
        box.Add(vertex)
    return box


@unittest.skipIf(Bnd_OBB is None, "PythonOCC is required")
class CollisionTests(unittest.TestCase):
    def test_sweep_matches_native_obb_comparisons_on_mixed_geometry(self):
        faces = []
        for i in range(64):
            c, s = math.cos(i * 0.13), math.sin(i * 0.13)
            faces.append(Bnd_OBB(gp_Pnt(i * 10, i % 4 * 8, 0),
                                 gp_Dir(c, s, 0), gp_Dir(-s, c, 0), gp_Dir(0, 0, 1),
                                 1.5, 0.5, 1))
        sensors = [box_vertices(i * 10 + dx, i % 4 * 8 + dy, dz, i * 0.11)
                   for i in range(8, 64, 4)
                   for dx, dy, dz in ((0, 0, 0), (2, 0, 0), (6, 4, 4))]
        expected = [any(not face.IsOut(sensor) for face in faces)
                    for sensor in map(make_obb, sensors)]
        self.assertIn(True, expected)
        self.assertIn(False, expected)
        self.assertEqual(check_collision_sweep(faces, [(None, v, None) for v in sensors]),
                         expected)

    def test_touching_face_is_a_collision(self):
        vertices = box_vertices(0, 0, 0)
        faces = [make_obb(box_vertices(i * 10 + 10, 0, 0)) for i in range(32)]
        faces.append(make_obb(box_vertices(2, 0, 0)))
        self.assertEqual(check_collision_sweep(faces, [(None, vertices, None)]), [True])

    def test_missing_sensor_geometry_cannot_report_clearance(self):
        face = make_obb(box_vertices(0, 0, 0))
        with self.assertRaises(ValueError):
            check_collision_sweep([face], [(None, [], None)])

    def test_nonfinite_sensor_geometry_cannot_report_clearance(self):
        face = make_obb(box_vertices(0, 0, 0))
        with self.assertRaises(ValueError):
            check_collision_sweep([face], [(None, [gp_Pnt(float("nan"), 0, 0)], None)])

    def test_empty_batches_are_well_defined(self):
        self.assertEqual(check_collision_sweep([], [(None, box_vertices(0, 0, 0), None)]),
                         [False])
        self.assertEqual(check_collision_sweep([make_obb(box_vertices(0, 0, 0))], []), [])
