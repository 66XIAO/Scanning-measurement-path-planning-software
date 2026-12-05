import unittest
from collections import namedtuple
from dataclasses import replace
from threading import Event

import numpy as np

from config import MSCGAConfig
from planning import _mscga_two_opt, run_mscga_solver, solve_greedy_open_path


Point = namedtuple("Point", ["X", "Y", "Z"])


def point(x, y, z):
    return Point(lambda: x, lambda: y, lambda: z)


class PlanningTests(unittest.TestCase):
    def test_greedy_keeps_lowest_index_ties_and_true_euclidean_distances(self):
        points = [point(1e12, 0, 0), point(1e12 + 3, 4, 0), point(1e12 - 3, 0, 4)]
        path, distances = solve_greedy_open_path(points)
        self.assertEqual(path, [0, 1, 2])
        np.testing.assert_allclose(distances, [[0, 5, 5], [5, 0, np.sqrt(68)], [5, np.sqrt(68), 0]])

    def test_greedy_rejects_nonfinite_points_instead_of_returning_partial_path(self):
        with self.assertRaises(ValueError):
            solve_greedy_open_path([point(0, 0, 0), point(float("nan"), 0, 0)])

    def test_mscga_handles_one_point_and_small_population(self):
        cfg = replace(MSCGAConfig(), pop_size=2, generations=5, show_progress=False)
        result = run_mscga_solver(np.zeros((1, 3)), cfg, closed_tour=True)
        np.testing.assert_array_equal(result["best_tour"], [0])
        self.assertEqual(result["best_length"], 0)
        result = run_mscga_solver(np.array([[0., 0., 0.], [3., 4., 0.]]), cfg, closed_tour=True)
        self.assertEqual(sorted(result["best_tour"]), [0, 1])
        self.assertEqual(result["best_length"], 10)

    def test_mscga_validates_points_and_generation_budget(self):
        cfg = replace(MSCGAConfig(), generations=2, show_progress=False)
        for coordinates in (np.empty((0, 3)), np.array([[0, 1]]), np.array([[0, np.inf, 0]])):
            with self.subTest(coordinates=coordinates), self.assertRaises(ValueError):
                run_mscga_solver(coordinates, cfg)
        with self.assertRaises(ValueError):
            run_mscga_solver(np.zeros((2, 3)), replace(cfg, generations=0))

    def test_mscga_honors_already_requested_cancellation(self):
        cancelled = Event()
        cancelled.set()
        self.assertIsNone(run_mscga_solver(np.zeros((2, 3)), cancel_event=cancelled))

    def test_two_opt_reorders_crossed_interior_edges_without_moving_endpoints(self):
        # Two diagonals can be replaced by the shorter sides of the square.
        diagonal = np.sqrt(2)
        distances = np.array([[0, diagonal, 1, 1], [diagonal, 0, 1, 1],
                              [1, 1, 0, diagonal], [1, 1, diagonal, 0]])
        original = [0, 1, 2, 3]
        self.assertEqual(_mscga_two_opt(original, distances), [0, 2, 1, 3])
        self.assertEqual(original, [0, 1, 2, 3])
