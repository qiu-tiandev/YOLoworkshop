"""Offline tests for the dependency-free A* planner.

Run with::

    python3 -m unittest discover -s tests -v
"""

from __future__ import annotations

import math
import os
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPTS = os.path.join(ROOT, "src", "tb3_yolo_pc", "scripts")
sys.path.insert(0, SCRIPTS)

from astar import OccupancyMap, densify_path  # noqa: E402

MAP_FILES = {
    "map": os.path.join(ROOT, "map.yaml"),
    "walls": os.path.join(ROOT, "map_walls.yaml"),
    "updated": os.path.join(ROOT, "map_updated.yaml"),
}

WORKSHOP_GOALS = {
    "sign1": (0.0, 0.6),
    "sign2": (1.7, 0.9),
    "sign3": (0.0, 1.8),
    "end": (1.5, 2.5),
}


def densify(points, step):
    """Yield points along a polyline, at most ``step`` metres apart."""
    for first, second in zip(points, points[1:]):
        distance = math.dist(first, second)
        count = max(1, int(math.ceil(distance / step)))
        for index in range(count + 1):
            t = index / count
            yield (
                first[0] + (second[0] - first[0]) * t,
                first[1] + (second[1] - first[1]) * t,
            )


class MapLoadingTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.map = OccupancyMap(MAP_FILES["walls"])

    def test_metadata(self):
        self.assertEqual(self.map.width, 193)
        self.assertEqual(self.map.height, 224)
        self.assertAlmostEqual(self.map.resolution, 0.020)
        self.assertAlmostEqual(self.map.origin_x, -1.189, places=6)
        self.assertAlmostEqual(self.map.origin_y, -0.514, places=6)
        self.assertGreater(self.map.allowed_cells, 5000)

    def test_trinary_classification(self):
        # Start cell, a known wall and a known unknown region.
        self.assertTrue(self.map.is_free(0.0, 0.0))
        cell = self.map.world_to_cell(0.8, 2.67)
        self.assertIsNotNone(cell)
        self.assertEqual(self.map.occ[cell[1] * self.map.width + cell[0]], 100)
        cell = self.map.world_to_cell(1.9, 0.0)
        self.assertIsNotNone(cell)
        self.assertEqual(self.map.occ[cell[1] * self.map.width + cell[0]], -1)

    def test_round_trip_coordinates(self):
        for cell in ((0, 0), (59, 198), (144, 153), (192, 223)):
            world = self.map.cell_to_world(*cell)
            self.assertEqual(self.map.world_to_cell(*world), cell)

    def test_costmap_shape_and_range(self):
        data = self.map.to_occupancy_grid()
        self.assertEqual(len(data), self.map.width * self.map.height)
        self.assertTrue(all(value == -1 or 0 <= value <= 100 for value in data))
        cell = self.map.world_to_cell(0.0, 0.0)
        self.assertLessEqual(data[cell[1] * self.map.width + cell[0]], 100)


class PlanningTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.map = OccupancyMap(MAP_FILES["walls"])

    def assert_valid_path(self, result, start, goal, *, radius=0.10, relax=0.30):
        self.assertTrue(result.reached, result.message)
        self.assertGreater(len(result.path), 0)
        self.assertLess(math.dist(result.path[0], start), 0.03)
        self.assertLess(math.dist(result.path[-1], goal), 0.03)

        for x, y in densify(result.path, self.map.resolution * 0.1):
            cell = self.map.world_to_cell(x, y)
            self.assertIsNotNone(cell)
            index = cell[1] * self.map.width + cell[0]
            self.assertNotEqual(self.map.occ[index], -1, f"path crosses unknown at {(x, y)}")
            clearance = self.map.clearance[index]
            if clearance >= radius - 1e-9:
                continue
            near_start = math.dist((x, y), start) <= relax + 2 * self.map.resolution
            near_goal = math.dist((x, y), goal) <= relax + 2 * self.map.resolution
            self.assertTrue(near_start or near_goal, f"low clearance {clearance:.3f} at {(x, y)}")

        # Every raw A* step must be on allowed cells and must not cut corners.
        width = self.map.width
        for first, second in zip(result.raw_cells, result.raw_cells[1:]):
            dx = second[0] - first[0]
            dy = second[1] - first[1]
            self.assertLessEqual(max(abs(dx), abs(dy)), 1)
            if dx and dy:
                self.assertTrue(self.map.hard_allowed[first[1] * width + second[0]])
                self.assertTrue(self.map.hard_allowed[second[1] * width + first[0]])

    def test_all_workshop_goals_on_all_maps(self):
        for name, path in MAP_FILES.items():
            occupancy = OccupancyMap(path)
            for label, goal in WORKSHOP_GOALS.items():
                with self.subTest(map=name, goal=label):
                    result = occupancy.plan((0.0, 0.0), goal)
                    self.assertTrue(result.reached, f"{name}/{label}: {result.message}")
                    self.assertGreater(result.length_m, 0.0)
                    self.assertLess(result.goal_shift_m, 0.11)

    def test_smoothed_path_is_shorter_than_grid_path(self):
        result = self.map.plan((0.0, 0.0), (0.0, 1.8))
        grid_length = sum(
            math.dist(self.map.cell_to_world(*a), self.map.cell_to_world(*b))
            for a, b in zip(result.raw_cells, result.raw_cells[1:])
        )
        self.assertLess(result.length_m, grid_length)
        self.assertGreaterEqual(len(result.path), 2)

    def test_densified_path_preserves_shape_and_spacing(self):
        result = self.map.plan((0.0, 0.0), (1.5, 2.5))
        spacing = 0.05
        dense = densify_path(result.path, spacing)
        self.assertEqual(dense[0], result.path[0])
        self.assertEqual(dense[-1], result.path[-1])
        self.assertGreaterEqual(len(dense), len(result.path))

        for first, second in zip(dense, dense[1:]):
            self.assertLessEqual(math.dist(first, second), spacing + 1e-9)
            self.assertGreater(math.dist(first, second), 0.0)

        dense_length = sum(
            math.dist(first, second) for first, second in zip(dense, dense[1:])
        )
        self.assertAlmostEqual(dense_length, result.length_m, places=6)

    def test_same_start_and_goal_returns_single_pose(self):
        result = self.map.plan((0.0, 0.0), (0.0, 0.001))
        self.assertTrue(result.reached)
        self.assertEqual(len(result.path), 1)
        self.assertLess(result.length_m, 0.01)

    def test_goal_inside_thick_wall_fails(self):
        result = self.map.plan((0.0, 0.0), (0.8, 2.67))
        self.assertFalse(result.reached)
        self.assertIn("traversable", result.message)

    def test_goal_in_unknown_region_fails(self):
        result = self.map.plan((0.0, 0.0), (1.9, 0.0))
        self.assertFalse(result.reached)

    def test_goal_outside_map_fails(self):
        result = self.map.plan((0.0, 0.0), (5.0, 5.0))
        self.assertFalse(result.reached)

    def test_synthetic_narrow_doorway(self):
        def doorway_rows(gap):
            height, width = 15, 40
            first = (height - gap) // 2
            rows = []
            for y in range(height):
                row = []
                for x in range(width):
                    if y in (0, height - 1) or x in (0, width - 1):
                        row.append("#")
                    elif x == 20 and not (first <= y < first + gap):
                        row.append("#")
                    else:
                        row.append(".")
                rows.append("".join(row))
            return rows

        def doorway(gap):
            return OccupancyMap.from_ascii(
                doorway_rows(gap), resolution=0.02, robot_radius=0.10
            )

        start = (2, 7)
        goal = (37, 7)

        wide = doorway(10)  # 0.20 m gap, centre clearance 0.10 m
        result = wide.plan(wide.cell_to_world(*start), wide.cell_to_world(*goal))
        self.assertTrue(result.reached, result.message)

        narrow = doorway(8)  # 0.16 m gap, centre clearance 0.08 m
        result = narrow.plan(narrow.cell_to_world(*start), narrow.cell_to_world(*goal))
        self.assertFalse(result.reached)
        self.assertIn("unreachable", result.message)

    def test_tight_spiral_needs_a_small_robot(self):
        # sign3 sits past the narrow spiral doorway; a 0.18 m radius cannot
        # pass it, while the wider routes remain available.
        big = OccupancyMap(MAP_FILES["walls"], robot_radius=0.18)
        self.assertFalse(big.plan((0.0, 0.0), (0.0, 1.8)).reached)
        self.assertTrue(big.plan((0.0, 0.0), (1.5, 2.5)).reached)

    def test_starting_next_to_a_wall_is_relaxed(self):
        # (0, 0) only has 0.08 m clearance in map_walls.pgm.
        self.assertLess(self.map.clearance_at(0.0, 0.0), 0.10)
        result = self.map.plan((0.0, 0.0), (1.5, 2.5))
        self.assertTrue(result.reached)

    def test_planning_is_fast(self):
        for _ in range(3):
            result = self.map.plan((0.0, 0.0), (1.5, 2.5))
            self.assertTrue(result.reached)
            self.assertLess(result.elapsed_s, 1.0)
            self.assertLess(result.elapsed_s, 2.0)


class NoCornerCuttingTest(unittest.TestCase):
    def test_diagonal_gap_is_not_cut(self):
        occupancy = OccupancyMap.from_ascii(
            [
                "#######",
                "#.....#",
                "#.#...#",
                "#..#..#",
                "#.....#",
                "#######",
            ],
            resolution=1.0,
            robot_radius=0.0,
        )
        start = occupancy.cell_to_world(1, 4)
        goal = occupancy.cell_to_world(5, 1)
        result = occupancy.plan(start, goal)
        self.assertTrue(result.reached, result.message)

        width = occupancy.width
        for first, second in zip(result.raw_cells, result.raw_cells[1:]):
            dx = second[0] - first[0]
            dy = second[1] - first[1]
            if dx and dy:
                self.assertTrue(occupancy.hard_allowed[first[1] * width + second[0]])
                self.assertTrue(occupancy.hard_allowed[second[1] * width + first[0]])

        for x, y in densify(result.path, 0.05):
            cell = occupancy.world_to_cell(x, y)
            self.assertIsNotNone(cell)
            self.assertNotEqual(occupancy.occ[cell[1] * width + cell[0]], 100)

    def test_wall_between_start_and_goal_is_detoured(self):
        occupancy = OccupancyMap.from_ascii(
            [
                "#####",
                "#...#",
                "#####",
                "#...#",
                "#####",
            ],
            resolution=1.0,
            robot_radius=0.0,
        )
        result = occupancy.plan(occupancy.cell_to_world(1, 3), occupancy.cell_to_world(3, 1))
        self.assertFalse(result.reached)


class MapEndsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.map = OccupancyMap(MAP_FILES["walls"])
        cls.ends = cls.map.find_ends((0.0, 0.0))

    def test_finds_expected_extremities(self):
        self.assertGreaterEqual(len(self.ends), 3)
        expected = [
            (0.281, 1.696),   # left spiral
            (1.681, 2.556),   # top-right room
            (1.761, 0.336),   # bottom-right alcove
        ]
        for point in expected:
            self.assertTrue(
                any(math.dist(point, end) < 0.35 for end in self.ends),
                f"missing end near {point}; got {self.ends}",
            )

    def test_ends_are_spread_out(self):
        for i, first in enumerate(self.ends):
            for second in self.ends[i + 1:]:
                self.assertGreaterEqual(math.dist(first, second), 0.55 - 1e-6)

    def test_every_end_is_reachable(self):
        for end in self.ends:
            result = self.map.plan((0.0, 0.0), end)
            self.assertTrue(result.reached, f"{end}: {result.message}")

    def test_tour_visits_every_end(self):
        tour = self.map.plan_tour((0.0, 0.0), ends=self.ends)
        self.assertEqual(len(tour.order), len(self.ends))
        self.assertEqual(tour.failed, [])
        self.assertGreater(tour.length_m, 0.0)
        self.assertLess(math.dist(tour.path[0], (0.0, 0.0)), 0.03)
        for end in tour.order:
            self.assertTrue(any(math.dist(end, leg.path[-1]) < 0.03 for leg in tour.legs))
        self.assertTrue(tour.path)

    def test_ends_are_deterministic(self):
        again = self.map.find_ends((0.0, 0.0))
        self.assertEqual(len(again), len(self.ends))
        for first, second in zip(again, self.ends):
            self.assertAlmostEqual(math.dist(first, second), 0.0)

    def test_safety_margin_still_reaches_every_end(self):
        # planner.py plans with robot_radius + safety_margin = 0.12 m.
        safe = OccupancyMap(MAP_FILES["walls"], robot_radius=0.12)
        ends = safe.find_ends((0.0, 0.0))
        self.assertEqual(len(ends), 3)
        tour = safe.plan_tour((0.0, 0.0), ends=ends, relax_radius=0.06)
        self.assertEqual(tour.failed, [])
        self.assertTrue(all(leg.reached for leg in tour.legs))


class VisualisationTest(unittest.TestCase):
    def test_svg_is_written(self):
        occupancy = OccupancyMap(MAP_FILES["walls"])
        result = occupancy.plan((0.0, 0.0), (1.5, 2.5))
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "plan.svg")
            occupancy.render_svg(path, paths=[result.path], start=(0.0, 0.0), goal=(1.5, 2.5))
            self.assertTrue(os.path.isfile(path))
            with open(path, "r", encoding="utf-8") as handle:
                content = handle.read()
            self.assertIn("<svg", content)
            self.assertIn("polyline", content)
            self.assertGreater(len(content), 1000)


if __name__ == "__main__":
    unittest.main()
