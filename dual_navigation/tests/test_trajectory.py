import math
from contextlib import nullcontext

import mujoco
import numpy as np

from sim.navigation import VisualDrive
from sim.robot import Robot
from sim.trajectory import predict


def test_straight_arc_and_stop():
    p = predict((1., 2., math.pi/2), .4, 0.)
    assert abs(p[-1][0] - 1.) < 1e-9 and abs(p[-1][1] - 2.7) < 1e-9
    a = predict((0., 0., 0.), .4, .5)
    assert a[-1][1] > 0
    assert len(predict((0., 0., 0.), 0., 0.)) == 0


def test_viewer_shows_guarded_motion_and_clears_after_navigation():
    robot = Robot(seed=1)

    class SceneViewer:
        user_scn = mujoco.MjvScene(robot.model, maxgeom=32)
        synced = []

        def is_running(self):
            return True

        def lock(self):
            return nullcontext()

        def sync(self):
            self.synced.append([(geom.type, geom.pos.copy(), geom.rgba.copy())
                                for geom in self.user_scn.geoms[:self.user_scn.ngeom]])

    robot.viewer = viewer = SceneViewer()
    drive = VisualDrive(robot, renderer=None, policy=None)
    drive.scan_disabled = True
    drive.stamp = robot.data.time
    drive.ranges = np.full(360, 4.)
    goal = (.5, 1.2)

    drive.guarded_step((.3, .3), .04, goal=goal)

    active = viewer.synced[-1]
    trace = [rgba for kind, _, rgba in active if kind == mujoco.mjtGeom.mjGEOM_CAPSULE]
    assert any(rgba[2] > rgba[1] > rgba[0] for rgba in trace)
    assert sum(rgba[1] > .65 for rgba in trace) == 2  # Two arms form the arrowhead.

    drive.stamp = -1.
    drive.guarded_step((.3, .3), .04, goal=goal)

    [(kind, position, _)] = viewer.synced[-1]
    assert kind == mujoco.mjtGeom.mjGEOM_SPHERE
    np.testing.assert_allclose(position[:2], goal)

    robot.wheels(0., 0.)
    robot.advance(.04)

    assert viewer.synced[-1] == []
