"""Mapless search and docking for the visual text task."""

import math

from visual_nav.geometry import body_goal, forward_clearance

from .navigation import pose, wrap


STEP = .08
DOCK_DISTANCE = .76
REACQUIRE_DISTANCE = .25


def _look_ahead(position, heading, distance):
    x, y = position
    return (x + distance * math.cos(heading), y + distance * math.sin(heading), heading)


class VisualTaskNavigation:
    def __init__(self, drive, observe):
        self.drive = drive
        self.observe = observe
        self.robot = drive.robot
        camera = self.robot.model.camera("drive_depth")
        self.camera_forward = float(camera.pos[0])
        self.vertical_fov = math.radians(float(camera.fovy.item()))

    def _turn(self, heading, deadline, *, goal=None):
        end = min(deadline, self.robot.data.time + 6.)
        while self.robot.data.time + STEP <= end:
            error = wrap(heading - pose(self.robot.data)[2])
            if abs(error) < .085:
                return
            self.drive.guarded_step((0., max(-.9, min(.9, 2.5 * error))), STEP, goal=goal)
        self.robot.wheels(0., 0.)
        raise RuntimeError("visual search could not turn to inspect the next direction")

    def _clearance(self, depth):
        return forward_clearance(depth, self.vertical_fov, self.camera_forward)

    def _sweep(self, target, seen, visited, deadline):
        """Scan from the current viewpoint; keep only this sweep's open directions."""
        heading = pose(self.robot.data)[2]
        candidates = []
        for index in range(8):
            if index:
                self._turn(heading + index * math.pi / 4, deadline)
            x, y, current_heading = pose(self.robot.data)
            observed = self.observe(target)
            if observed is not None and (
                seen is None or math.dist(observed[:2], seen[:2]) > REACQUIRE_DISTANCE
            ):
                return observed, None
            clearance = min(.95, self._clearance(self.drive.depth()))
            if clearance < .40:
                continue
            goal = _look_ahead((x, y), current_heading, clearance)
            novelty = min(math.dist(goal[:2], previous) for previous in visited)
            if novelty < .32:
                continue
            score = clearance + .8 * min(novelty, 1.5)
            if seen is not None:
                score -= .5 * math.dist(goal[:2], seen[:2])
            candidates.append((score, goal))
        if not candidates:
            return seen, None
        return seen, max(candidates)[1]

    def _travel(self, goal, target, deadline, *, seen=None, docking=False):
        """Follow a goal continuously, checking for the object along the way."""
        x, y, heading = pose(self.robot.data)
        if math.dist((x, y), goal[:2]) > .045:
            travel_heading = math.atan2(goal[1] - y, goal[0] - x)
            if abs(wrap(travel_heading - heading)) > .15:
                self._turn(travel_heading, deadline, goal=goal)
        end = min(deadline, self.robot.data.time + 28.)
        best = math.inf
        last_progress = self.robot.data.time
        next_view = last_progress
        while self.robot.data.time + STEP <= end:
            base = pose(self.robot.data)
            relative = body_goal(base, goal)
            distance = math.hypot(*relative[:2])
            if self.robot.data.time >= next_view and (not docking or distance < .60):
                next_view = self.robot.data.time + .55
                observed = self.observe(target)
                if observed is not None:
                    if seen is None or math.dist(observed[:2], seen[:2]) > REACQUIRE_DISTANCE:
                        return False, observed
                    if docking:
                        seen = observed
                        goal = _look_ahead(observed[:2], goal[2], -DOCK_DISTANCE)
                        relative = body_goal(base, goal)
                        distance = math.hypot(*relative[:2])
            if distance < .045 and abs(relative[2]) < .085:
                return True, seen
            if distance < best - .04 or distance < .045:
                best = distance
                last_progress = self.robot.data.time
            if self.robot.data.time - last_progress >= 7.:
                break
            depth = self.drive.depth()
            if distance >= .045 and self._clearance(depth) < min(.10, distance - .045):
                break
            forward, left, final_heading = relative
            travel_heading = math.atan2(left, forward) if distance >= .045 else final_heading
            self.drive.policy_step((forward, left, travel_heading), STEP, depth=depth, goal=goal)
        self.robot.wheels(0., 0.)
        return False, seen

    def find_and_dock(self, target, deadline):
        if not self.robot.stowed():
            raise RuntimeError("arm outside travel pose")
        seen = self.observe(target)
        visited = []
        for _ in range(10):
            if self.robot.data.time + STEP > deadline:
                raise TimeoutError("visual task navigation time limit reached")
            x, y, _ = pose(self.robot.data)
            visited.append((x, y))
            if seen is not None:
                heading = math.atan2(seen[1] - y, seen[0] - x)
                goal = _look_ahead(seen[:2], heading, -DOCK_DISTANCE)
                previous = seen
                arrived, seen = self._travel(goal, target, deadline, seen=seen, docking=True)
                if arrived:
                    self.robot.wheels(0., 0.)
                    self.robot.advance(.20)
                    seen = self.observe(target)
                    if seen is not None:
                        forward, left, _ = body_goal(pose(self.robot.data), (*seen[:2], 0.))
                        if .40 < forward < .91 and abs(left) < .25:
                            return seen
                elif math.dist(seen[:2], previous[:2]) > REACQUIRE_DISTANCE:
                    continue
                visited.append(pose(self.robot.data)[:2])
            previous = seen
            seen, goal = self._sweep(target, seen, visited, deadline)
            if goal is None:
                if seen != previous:
                    continue
                break
            visited.append(goal[:2])
            _, seen = self._travel(goal, target, deadline, seen=seen)
        raise RuntimeError(f"could not find a reachable {target} using visual navigation")
