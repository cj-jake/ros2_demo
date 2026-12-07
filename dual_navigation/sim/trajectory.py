"""Short predicted-path overlay for the visual mode (viewer only, no physics effect)."""

import math

import mujoco
import numpy as np

HORIZON = 1.0
POINTS = 12
MIN_SPEED = 1e-3
Z = .05
FRONT = .30  # start beyond the chassis so the line is not hidden under the robot
RADIUS = .022
PATH_COLOR = (.03, .40, 1., .95)
ARROW_COLOR = (.12, .78, 1., 1.)


def predict(pose, v, w, horizon=HORIZON, points=POINTS):
    """Unicycle roll-out of the guarded (v, w) command; world-frame (N, 2) or empty when stopped."""
    if abs(v) < MIN_SPEED and abs(w) < MIN_SPEED:
        return np.empty((0, 2))
    x, y, yaw = pose
    x, y = x + FRONT * math.cos(yaw), y + FRONT * math.sin(yaw)
    if abs(v) < MIN_SPEED:  # turning in place: show where the nose will swing to
        end = yaw + w * horizon
        return np.array([[x, y], [x + .4 * math.cos(end), y + .4 * math.sin(end)]])
    ts = np.linspace(0., horizon, points + 1)
    if abs(w) < 1e-6:
        return np.stack([x + v * ts * math.cos(yaw), y + v * ts * math.sin(yaw)], 1)
    heading = yaw + w * ts
    return np.stack([x + v / w * (np.sin(heading) - math.sin(yaw)),
                     y - v / w * (np.cos(heading) - math.cos(yaw))], 1)


def draw(viewer, path, goal=None):
    """Replace the viewer's blue motion trace, direction arrow and orange goal."""
    if viewer is None:
        return
    scn = viewer.user_scn
    count = 0
    eye = np.eye(3).flatten()

    def add(kind, size, pos, rgba):
        nonlocal count
        if count >= scn.maxgeom:
            return None
        geom = scn.geoms[count]
        mujoco.mjv_initGeom(geom, kind, np.asarray(size, float), np.asarray(pos, float), eye,
                            np.asarray(rgba, np.float32))
        count += 1
        return geom

    def connector(a, b, radius, color, height):
        kind = mujoco.mjtGeom.mjGEOM_CAPSULE
        geom = add(kind, [radius, 0, 0], [0, 0, 0], color)
        if geom is not None:
            mujoco.mjv_connector(geom, kind, radius, [*a, height], [*b, height])

    for a, b in zip(path[:-1], path[1:]):
        connector(a, b, RADIUS, PATH_COLOR, Z)
    if len(path) > 1:
        tip = path[-1]
        direction = np.subtract(tip, path[-2])
        length = np.linalg.norm(direction)
        if length > 0.:
            forward = direction / length
            tail = tip - .12 * forward
            side = .07 * np.array([-forward[1], forward[0]])
            connector(tail + side, tip, .018, ARROW_COLOR, Z + .03)
            connector(tail - side, tip, .018, ARROW_COLOR, Z + .03)
    if goal is not None:
        add(mujoco.mjtGeom.mjGEOM_SPHERE, [.05, 0, 0], [goal[0], goal[1], .06], [1., .5, 0., .85])
    scn.ngeom = count
