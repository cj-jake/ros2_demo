"""Differential drive waypoint tracking with an independent scan veto."""

import math

import numpy as np

from .sensors import ANGLE_INCREMENT, ANGLE_MIN, observe_depth_map, scan
from .trajectory import predict


def gate_velocity(v, w, ranges, angle_min, angle_increment, age):
    """Fail closed if scan is absent/stale; veto occupied swept footprint."""
    if ranges is None or not 0 <= age <= .25 or not all(map(math.isfinite, (v, w, angle_min, angle_increment))):
        return 0., 0.
    ranges = np.asarray(ranges)
    if ranges.ndim != 1 or len(ranges) < 3 or not np.isfinite(ranges).all() or (ranges <= 0).any():
        return 0., 0.
    angles = angle_min + np.arange(len(ranges)) * angle_increment
    xs, ys = ranges * np.cos(angles), ranges * np.sin(angles)
    for t in (0., .16, .32, .48, .64):
        c, s = math.cos(w*t), math.sin(w*t)
        dx = v * t if abs(w) < 1e-6 else v * s / w
        dy = 0. if abs(w) < 1e-6 else v * (1-c) / w
        rx = (xs-dx)*c + (ys-dy)*s
        ry = -(xs-dx)*s + (ys-dy)*c
        if np.any((np.abs(rx) <= .29) & (np.abs(ry) <= .28)):
            return 0., 0.
    return v, w


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def pose(data):
    base = data.body("base_link")
    return (*base.xpos[:2], math.atan2(base.xmat[3], base.xmat[0]))


class Drive:
    show_trajectory = False

    def __init__(self, robot, grid=None, renderer=None):
        self.robot = robot
        self.grid = grid
        self.renderer = renderer
        self.ranges = None
        self.stamp = -1.
        self.scan_disabled = False
        self.travel = 0.
        self.vetoes = 0
        self.policy_steps = 0
        self.map_stamp = -1.
        self.drive_contacts = 0
        self.floor = robot.model.geom("floor").id

    def guarded_step(self, candidate, step, *, goal=None):
        robot = self.robot
        start_pose = pose(robot.data)
        if not self.scan_disabled and robot.data.time - self.stamp >= .10:
            self.ranges = scan(robot.model, robot.data)
            self.stamp = robot.data.time
        allowed = gate_velocity(*candidate, self.ranges, ANGLE_MIN, ANGLE_INCREMENT,
                                robot.data.time-self.stamp)
        self.vetoes += int(allowed != candidate)
        robot.wheels(*allowed)
        if self.show_trajectory and robot.viewer is not None:
            path = predict(start_pose, *allowed)
            robot.advance(step, navigation_path=path, navigation_goal=goal)
        else:
            robot.advance(step)
        groups = robot.model.geom_group
        for a, b in robot.data.contact.geom:
            if self.floor not in (a, b) and {groups[a], groups[b]} == {0, 1}:
                self.drive_contacts += 1
                break
        bx, by, _ = pose(robot.data)
        self.travel += math.hypot(bx-start_pose[0], by-start_pose[1])

    def waypoint(self, x, y, yaw=None, *, deadline=None, check_step=None, turn_only=False):
        robot = self.robot
        if not robot.stowed():
            raise RuntimeError("arm outside travel pose")
        start = robot.data.time
        local_deadline = start + 28
        end = local_deadline if deadline is None else min(local_deadline, deadline)
        tick = robot.model.opt.timestep
        heading_limit = .10 if check_step is not None else .65
        while True:
            remaining = math.floor((end - robot.data.time) / tick + 1e-9) * tick
            if remaining < tick:
                break
            px, py, heading = pose(robot.data)
            dx, dy = x - px, y - py
            distance = math.hypot(dx, dy)
            if turn_only or distance < .017:
                if yaw is None or abs(wrap(yaw-heading)) < .018:
                    robot.wheels(0., 0.)
                    robot.advance(min(.20, remaining))
                    return
                error = wrap(yaw-heading)
                v = 0.
            else:
                error = wrap(math.atan2(dy, dx)-heading)
                v = min(.42, distance * 1.6) * max(0., math.cos(error)) if abs(error) < heading_limit else 0.
            w = float(np.clip(error * 2.5, -.95, .95))
            map_updated = self.grid is not None and robot.data.time - self.map_stamp >= .28
            if map_updated:
                observe_depth_map(self.renderer, robot.model, robot.data, self.grid)
                self.map_stamp = robot.data.time
            step = min(.04, remaining)
            if check_step is not None:
                check_step((v, w), step, map_updated)
            self.guarded_step((v, w), step)
            if check_step is not None and self.drive_contacts:
                robot.wheels(0., 0.)
                raise RuntimeError("base contact during exploration")
        robot.wheels(0., 0.)
        if deadline is not None and deadline <= local_deadline:
            raise TimeoutError("exploration time limit reached")
        px, py, heading = pose(robot.data)
        raise RuntimeError(f"navigation timeout at ({px:.2f}, {py:.2f}) heading {heading:.2f}, goal ({x}, {y})")


class VisualDrive(Drive):
    show_trajectory = True

    def __init__(self, robot, renderer, policy, camera_disabled=False):
        super().__init__(robot, renderer=renderer)
        self.policy = policy
        self.camera_disabled = camera_disabled

    def depth(self):
        if self.camera_disabled:
            raise RuntimeError("navigation camera unavailable")
        self.renderer.update_scene(self.robot.data, camera="drive_depth")
        return self.renderer.render()

    def guarded_step(self, candidate, step, *, goal=None):
        super().guarded_step(candidate, step, goal=goal)
        if self.drive_contacts:
            self.robot.wheels(0., 0.)
            raise RuntimeError("base contact during visual navigation")

    def policy_step(self, relative, step, *, depth=None, goal=None):
        candidate = self.policy.command(self.depth() if depth is None else depth, relative)
        self.policy_steps += 1
        if math.hypot(*relative[:2]) < .045:
            # Final in-place alignment uses the measured dock heading.
            candidate = (0., float(np.clip(relative[2] * 2.5, -.55, .55)))
        self.guarded_step(candidate, step, goal=goal)

    def waypoint(self, x, y, yaw=0.):
        from visual_nav.geometry import body_goal
        robot = self.robot
        if not robot.stowed():
            raise RuntimeError("arm outside travel pose")
        start = robot.data.time
        while robot.data.time - start < 34:
            relative = body_goal(pose(robot.data), (x, y, yaw))
            landed = math.hypot(*relative[:2]) < .045
            if landed and abs(relative[2]) < .085:
                robot.wheels(0., 0.)
                robot.advance(.20)
                return
            self.policy_step(relative, .08, goal=(x, y))
        robot.wheels(0., 0.)
        px, py, heading = pose(robot.data)
        raise RuntimeError(f"visual policy timeout at ({px:.2f}, {py:.2f}) heading {heading:.2f}, goal ({x}, {y})")
