"""Explore an unknown occupancy grid in MuJoCo and export a map."""

import argparse
import json
import math
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np

from navigation import GridMap

from .navigation import Drive, pose
from .robot import Robot
from .sensors import MAPPING_CAMERAS, observe_depth_map


FOOTPRINT_RADIUS = .42


class _RouteChanged(Exception):
    """New depth observations invalidated the current exploration route."""


def _seed_robot_footprint(robot, grid):
    # Outward-facing cameras cannot see under the chassis. Seed only unknown
    # cells intersecting the chassis and connect to the camera origins.
    x, y, yaw = pose(robot.data)
    rows, cols = np.indices(grid.evidence.shape)
    dx = grid.xmin + (cols + .5) * grid.resolution - x
    dy = grid.ymin + (rows + .5) * grid.resolution - y
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    half_x, half_y = robot.model.geom("chassis").size[:2]
    half_cell = grid.resolution / 2
    padding = half_cell * (abs(cos_yaw) + abs(sin_yaw))
    half_world_x = abs(cos_yaw) * half_x + abs(sin_yaw) * half_y
    half_world_y = abs(sin_yaw) * half_x + abs(cos_yaw) * half_y
    under_chassis = ((abs(dx * cos_yaw + dy * sin_yaw) <= half_x + padding)
                     & (abs(-dx * sin_yaw + dy * cos_yaw) <= half_y + padding)
                     & (abs(dx) <= half_world_x + half_cell)
                     & (abs(dy) <= half_world_y + half_cell))
    grid.evidence[under_chassis & (grid.evidence == 0)] = -1
    for name in MAPPING_CAMERAS:
        cx, cy = robot.data.camera(name).xpos[:2]
        dx, dy = cx - x, cy - y
        grid.observe((x, y, math.atan2(dy, dx)), [math.inf], 0., 1., math.hypot(dx, dy))


def _turn_indices(route):
    for index, (before, point, after) in enumerate(zip(route, route[1:], route[2:]), 1):
        if any(not math.isclose(b - a, c - b, abs_tol=1e-9)
               for a, b, c in zip(before, point, after)):
            yield index
    yield len(route) - 1


def _follow_route(drive, route, deadline, yaw=None):
    grid = drive.grid
    blocked = grid.frontier_blocked(FOOTPRINT_RADIUS)
    turn_only = len(route) == 1
    first = 0

    def check_step(candidate, step, map_updated):
        nonlocal blocked
        x, y, heading = pose(drive.robot.data)
        position = (x, y)
        if map_updated:
            blocked = grid.frontier_blocked(FOOTPRINT_RADIUS)
            if not turn_only:
                sx, sy = route[first]
                tx, ty = route[index]
                dx, dy = tx - sx, ty - sy
                progress = ((x - sx) * dx + (y - sy) * dy) / (dx * dx + dy * dy)
                next_cell = first + max(1, min(index - first, math.ceil(progress * (index - first))))
                if not grid.frontier_route_is_clear([position, *route[next_cell:]], blocked):
                    raise _RouteChanged
        v, w = candidate
        middle_heading = heading + w * step / 2
        predicted = (x + v * step * math.cos(middle_heading),
                     y + v * step * math.sin(middle_heading))
        if not grid.frontier_route_is_clear((position, predicted), blocked):
            raise _RouteChanged

    for index in _turn_indices(route):
        final_heading = yaw if index == len(route) - 1 else None
        drive.waypoint(*route[index], yaw=final_heading, deadline=deadline,
                       check_step=check_step, turn_only=turn_only)
        first = index


def run(map_path, *, seed=1, time_limit=60., max_goals=12):
    if max_goals < 1 or not math.isfinite(time_limit) or time_limit <= 0:
        raise ValueError("exploration needs a positive time limit and at least one goal")
    robot = Robot(seed)
    grid = GridMap.empty(-3., -2., 6., 6., .05)
    map_path = Path(map_path)
    started = robot.data.time
    deadline = started + time_limit
    reached = []
    initial_mapped = replans = 0
    error = None
    reason = "goal_limit"
    with mujoco.Renderer(robot.model, height=32, width=48) as renderer:
        renderer.enable_depth_rendering()
        drive = Drive(robot, grid, renderer)
        try:
            observe_depth_map(renderer, robot.model, robot.data, grid)
            _seed_robot_footprint(robot, grid)
            initial_mapped = int((grid.evidence != 0).sum())
            for _ in range(max_goals):
                if robot.data.time + robot.model.opt.timestep > deadline:
                    reason = "time_limit"
                    break
                route = grid.frontier_route(pose(robot.data)[:2],
                                            radius=FOOTPRINT_RADIUS, min_distance=.55)
                if route is None:
                    reason = "no_reachable_frontiers"
                    break
                try:
                    _follow_route(drive, route, deadline)
                except _RouteChanged:
                    robot.wheels(0., 0.)
                    replans += 1
                    continue
                reached.append(route[-1])
                observe_depth_map(renderer, robot.model, robot.data, grid)
        except TimeoutError:
            reason = "time_limit"
        except RuntimeError as exc:
            reason, error = "navigation_failed", str(exc)
        finally:
            robot.wheels(0., 0.)
            map_path.parent.mkdir(parents=True, exist_ok=True)
            grid.save(map_path)
    return dict(success=error is None and drive.drive_contacts == 0,
                stop_reason=reason, error=error, goals_reached=reached, replans=replans,
                initial_mapped_cells=initial_mapped, mapped_cells=int((grid.evidence != 0).sum()),
                distance_m=drive.travel, base_collision_samples=drive.drive_contacts,
                velocity_vetoes=drive.vetoes, simulation_s=robot.data.time - started)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", dest="map_path", type=Path, required=True, help="output map stem")
    parser.add_argument("--report", type=Path, help="output JSON summary")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--time-limit", type=float, default=60., help="maximum simulated seconds")
    parser.add_argument("--max-goals", type=int, default=12)
    args = parser.parse_args()
    if args.report and args.report.resolve() in {
        args.map_path.with_suffix(suffix).resolve() for suffix in (".pgm", ".yaml")
    }:
        parser.error("--report must differ from the map outputs")
    try:
        report = run(args.map_path, seed=args.seed, time_limit=args.time_limit, max_goals=args.max_goals)
    except ValueError as exc:
        parser.error(str(exc))
    text = json.dumps(report, indent=2)
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(text + "\n")
    print(text)
    return 0 if report["success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
