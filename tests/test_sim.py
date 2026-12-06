import math
import tempfile
import unittest
from pathlib import Path

import numpy as np


class LidarGateTests(unittest.TestCase):
    def test_obstacle_and_stale_scan_stop_wheels(self):
        from sim.navigation import gate_velocity

        scan = np.full(360, 4.0)
        def command(v, w, age=0):
            return gate_velocity(v, w, scan, -math.pi, math.pi / 180, age)

        self.assertEqual(command(.2, 0), (.2, 0))
        self.assertEqual(command(.2, 0, .5), (0, 0))
        scan[180] = .3
        self.assertEqual(command(.2, 0), (0, 0))
        self.assertEqual(command(-.2, 0), (-.2, 0))
        self.assertEqual(command(0, .5), (0, 0))


class DemoTests(unittest.TestCase):
    def test_physical_delivery_and_recording(self):
        from sim.demo import run

        with tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parents[1] / "sim") as directory:
            path = Path(directory) / "capture.npz"
            report = run(seed=7, record=path)
            self.assertTrue(report["success"], report)
            self.assertTrue(report["evaluation"]["bilateral_lift"])
            self.assertTrue(report["evaluation"]["resting_on_B"])
            with np.load(path) as frame:
                self.assertEqual(frame["rgb"].dtype, np.uint8)
                self.assertEqual(frame["depth"].shape, frame["rgb"].shape[:2])
                self.assertEqual(frame["intrinsics"].shape, (4,))
                self.assertEqual(frame["camera_to_base"].shape, (4, 4))
                self.assertAlmostEqual(float(frame["angle_increment"]) * len(frame["scan"]), 2 * math.pi)
def test_lidar_allows_small_rotation_in_clear_space():
    import numpy as np
    from sim.navigation import gate_velocity
    assert gate_velocity(0.0, 0.03, np.ones(8), -np.pi, np.pi / 4, 0.1) == (0.0, 0.03)

