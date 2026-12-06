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
