"""Differential drive waypoint tracking with an independent scan veto."""

import math

import numpy as np

from .sensors import ANGLE_INCREMENT, ANGLE_MIN, MAX_RANGE, scan


def gate_velocity(v, w, ranges, angle_min, angle_increment, age):
    """Fail closed if scan is absent/stale; veto occupied swept footprint."""
    if ranges is None or not 0 <= age <= .25:
        return 0., 0.
    ranges = np.asarray(ranges)
    if ranges.ndim != 1 or len(ranges) < 3:
        return 0., 0.
    angles = angle_min + np.arange(len(ranges)) * angle_increment
    sector = np.ones(len(ranges), dtype=bool) if abs(w) > .05 or v == 0 else np.cos(angles) * np.sign(v) > .35
    distances = ranges[sector]
    if not len(distances) or not np.isfinite(distances).all() or np.min(distances) < .37 + .18*abs(v):
        return 0., 0.
    return v, w


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def pose(data):
    base = data.body("base_link")
    return (*base.xpos[:2], math.atan2(base.xmat[3], base.xmat[0]))


class Drive:
    def __init__(self, robot, grid=None):
        self.robot = robot
        self.grid = grid
        self.ranges = None
        self.stamp = -1.
        self.scan_disabled = False
        self.travel = 0.
        self.vetoes = 0

    def waypoint(self, x, y, yaw=None):
        robot = self.robot
        if not robot.stowed():
            raise RuntimeError("arm outside travel pose")
        start = robot.data.time
        while robot.data.time - start < 28:
            px, py, heading = pose(robot.data)
            dx, dy = x - px, y - py
            distance = math.hypot(dx, dy)
            if distance < .017:
                if yaw is None or abs(wrap(yaw-heading)) < .018:
                    robot.wheels(0., 0.)
                    robot.advance(.20)
                    return
                error = wrap(yaw-heading)
                v = 0.
            else:
                error = wrap(math.atan2(dy, dx)-heading)
                v = min(.42, distance * 1.6) * max(0., math.cos(error)) if abs(error) < .65 else 0.
            w = float(np.clip(error * 2.5, -.95, .95))
            if not self.scan_disabled and robot.data.time - self.stamp >= .10:
                self.ranges = scan(robot.model, robot.data)
                self.stamp = robot.data.time
                if self.grid is not None:
                    self.grid.observe((px, py, heading), self.ranges, ANGLE_MIN, ANGLE_INCREMENT, MAX_RANGE)
            allowed = gate_velocity(v, w, self.ranges, ANGLE_MIN, ANGLE_INCREMENT, robot.data.time-self.stamp)
            self.vetoes += int(allowed != (v, w))
            robot.wheels(*allowed)
            robot.advance(.04)
            bx, by, _ = pose(robot.data)
            self.travel += math.hypot(bx-px, by-py)
        robot.wheels(0., 0.)
        raise RuntimeError(f"navigation timeout at ({px:.2f}, {py:.2f}) heading {heading:.2f}, goal ({x}, {y})")
