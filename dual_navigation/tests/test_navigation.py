import math
import tempfile
import unittest
from pathlib import Path

from navigation import GridMap


class MappingTests(unittest.TestCase):
    def test_measurement_clears_ray_but_not_behind_obstacle(self):
        grid = GridMap.empty(0, 0, 6, 3, 1)
        grid.observe((0.5, 1.5, 0), [3.0], 0, 1, 8)
        self.assertEqual(grid.occupancy()[1].tolist(), [0, 0, 0, 100, -1, -1])
        with self.assertRaises(ValueError):
            grid.plan((0.5, 1.5), (4.5, 1.5), radius=0)

    def test_invalid_beams_do_not_clear_obstacles_and_no_return_clears_to_limit(self):
        grid = GridMap.empty(0, 0, 6, 3, 1)
        for beam in [math.nan, -math.inf, 0, -0.1]:
            grid.observe((0.5, 1.5, 0), [beam], 0, 1, 8)
        self.assertTrue((grid.occupancy() == -1).all())
        grid.observe((0.5, 1.5, 0), [math.inf], 0, 1, 3)
        self.assertEqual(grid.occupancy()[1].tolist(), [0, 0, 0, 0, -1, -1])

    def test_route_around_hit_and_footprint_rejects_thin_gap(self):
        grid = GridMap.empty(0, 0, 7, 5, 1)
        for row in range(5):
            grid.observe((0.5, row + 0.5, 0), [math.inf], 0, 1, 8)
        for _ in range(3):
            grid.observe((0.5, 2.5, 0), [3], 0, 1, 8)
        path = grid.plan((1.5, 2.5), (5.5, 2.5), radius=0)
        self.assertEqual((path[0], path[-1]), ((1.5, 2.5), (5.5, 2.5)))
        self.assertNotIn((3.5, 2.5), path)
        with self.assertRaises(ValueError):
            grid.plan((1.5, 2.5), (5.5, 2.5), radius=1.51)

    def test_frontier_route_uses_known_free_space_and_skips_disconnected_frontier(self):
        grid = GridMap.empty(0, 0, 6, 4, 1)
        grid.evidence[:] = [
            [0, -4, 0, 0, 0, 0],
            [4, 4, 4, 4, 4, 4],
            [-4, -4, -4, -4, -4, 0],
            [4, 4, 4, 4, 4, 4],
        ]
        route = grid.frontier_route((.5, 2.5))
        self.assertEqual(route, [(x + .5, 2.5) for x in range(5)])

    def test_frontier_route_rejects_a_gap_too_narrow_for_the_robot(self):
        grid = GridMap.empty(0, 0, 8, 7, 1)
        grid.evidence[:] = 4
        grid.evidence[1:6, 1:4] = -4
        grid.evidence[3, 4:7] = -4
        grid.evidence[3, 7] = 0
        self.assertEqual(grid.frontier_route((2.5, 3.5))[-1], (6.5, 3.5))
        self.assertIsNone(grid.frontier_route((2.5, 3.5), radius=.75))

    def test_frontier_route_ends_when_map_is_known(self):
        grid = GridMap.empty(0, 0, 5, 5, 1)
        grid.evidence[:] = -4
        self.assertIsNone(grid.frontier_route((2.5, 2.5)))

    def test_nav2_export_origin_row_order_and_roundtrip(self):
        grid = GridMap.empty(-1, -1, 3, 2, 1)
        grid.observe((-0.5, -0.5, 0), [1], 0, 1, 5)
        with tempfile.TemporaryDirectory() as tmp:
            name = Path(tmp) / "room"
            grid.save(name)
            pixels = name.with_suffix(".pgm").read_bytes().split(b"\n", 3)[3]
            self.assertEqual(list(pixels), [205, 205, 205, 254, 0, 205])
            loaded = GridMap.load(name.with_suffix(".yaml"))
            self.assertEqual(loaded.occupancy().tolist(), grid.occupancy().tolist())
            self.assertEqual(loaded.xmin, -1)
