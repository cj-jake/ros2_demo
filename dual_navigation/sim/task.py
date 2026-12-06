"""Execute the text task 把蓝盒放进托盘 using observations in MuJoCo."""

import argparse
from contextlib import nullcontext
import json
import math
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np

from navigation import GridMap
from vision import detect
from visual_nav.policy import LOCAL_WEIGHTS, Policy

from .evaluation import Evaluation
from .explore import FOOTPRINT_RADIUS, _RouteChanged, _follow_route, _seed_robot_footprint
from .navigation import Drive, VisualDrive, pose
from .sensors import camera_frame, estimate_pick, mask_points, observe_depth_map, rgbd_frame
from .task_scene import make_task_scene
from .task_visual import VisualTaskNavigation


TASK = "把蓝盒放进托盘"


def _blue_box_mask(rgb):
    try:
        return detect(rgb, "blue box")
    except (OSError, ValueError, ImportError, KeyError, RuntimeError) as exc:
        raise RuntimeError(f"blue box detector failed: {exc}") from exc


def _target_points(frame, target):
    rgb = frame["rgb"]
    if target == "blue_box":
        mask = _blue_box_mask(rgb)
    else:
        red, green, blue = np.moveaxis(rgb, -1, 0)
        mask = (green > 50) & (red < .6 * green) & (blue < .6 * green)
    points = mask_points(frame, mask)
    return points[(points[:, 0] > .35) & (points[:, 2] > .42) & (points[:, 2] < .55)]


def _locate(frame, target):
    points = _target_points(frame, target)
    if len(points) < 12:
        return None
    if target == "tray":
        surface = np.median(points[:, 2])
        points = points[abs(points[:, 2] - surface) < .006]
        if len(points) < 12 or np.max(np.ptp(points[:, :2], axis=0)) > .36:
            return None
    return np.median(points, axis=0)


def _world_point(base, point):
    x, y, yaw = base
    forward, left, z = point
    c, s = math.cos(yaw), math.sin(yaw)
    return (float(x + c * forward - s * left), float(y + s * forward + c * left), float(z))


def _dock(drive, target, deadline):
    """Choose a reachable stance looking toward the observed target."""
    x, y = target[:2]
    for _ in range(5):
        start = pose(drive.robot.data)[:2]
        candidates = []
        for index in range(8):
            heading = index * math.pi / 4
            for distance in (.72, .77, .82):
                goal = (x - distance * math.cos(heading), y - distance * math.sin(heading))
                candidates.append((math.dist(start, goal) + 2 * abs(distance - .72), goal, heading))
        for _, goal, heading in sorted(candidates):
            try:
                route = drive.grid.plan_observed(start, goal, FOOTPRINT_RADIUS)
            except ValueError:
                continue
            try:
                _follow_route(drive, route, deadline, yaw=heading)
            except _RouteChanged:
                drive.robot.wheels(0., 0.)
                break
            return True
        else:
            return False
    return False


def _find_and_dock(drive, target, deadline):
    robot, grid = drive.robot, drive.grid
    for attempt in range(7):
        _, _, initial_heading = pose(robot.data)
        for index in range(8):
            base = pose(robot.data)
            if index:
                try:
                    _follow_route(drive, [base[:2]], deadline, yaw=initial_heading + index * math.pi / 4)
                except _RouteChanged:
                    robot.wheels(0., 0.)
                    break
            frame = camera_frame(robot.model, robot.data)
            local = _locate(frame, target)
            if local is not None:
                observed = _world_point(pose(robot.data), local)
                if _dock(drive, observed, deadline):
                    return observed
        if attempt == 6:
            break
        route = grid.frontier_route(pose(robot.data)[:2], radius=FOOTPRINT_RADIUS, min_distance=.55)
        if route is None:
            break
        try:
            _follow_route(drive, route, deadline)
        except _RouteChanged:
            robot.wheels(0., 0.)
        observe_depth_map(drive.renderer, robot.model, robot.data, grid)
    raise RuntimeError(f"could not find a reachable {target} from camera observations")


def _execute(robot, drive, evaluator, navigation_mode, find_and_dock, capture):
    deadline = robot.data.time + 160.
    stage, error = "find_blue_box", None
    observed = {}
    try:
        if drive.grid is not None:
            observe_depth_map(drive.renderer, robot.model, robot.data, drive.grid)
            _seed_robot_footprint(robot, drive.grid)
        observed["blue_box"] = find_and_dock("blue_box", deadline)

        stage = "grasp"
        frame = capture()
        pick = estimate_pick(frame, _blue_box_mask(frame["rgb"]))
        above = np.array([0., 0., .145])
        robot.move(pick + above)
        robot.move(pick)
        robot.grip(True)
        robot.move(pick + above)
        if robot.pad_contacts() != {"left", "right"}:
            raise RuntimeError("both gripper pads did not confirm contact")
        evaluator.sample()
        robot.stow()

        stage = "find_tray"
        observed["tray"] = find_and_dock("tray", deadline)

        stage = "place"
        tray = _locate(capture(), "tray")
        if tray is None or not (.40 < tray[0] < .91 and abs(tray[1]) < .25):
            raise RuntimeError("tray was not visible in the dock workspace")
        drop = tray + [0., 0., .051]
        robot.move(drop + above)
        evaluator.sample()
        robot.move(drop)
        robot.grip(False)
        robot.move(drop + above)
        robot.stow()

        stage = "verify_placement"
        robot.advance(.60)
        checks = evaluator.result()
        if not (checks["bilateral_lift"] and checks["resting_on_B"]):
            raise RuntimeError("the box did not finish at rest inside the tray")
        stage = "complete"
    except (RuntimeError, TimeoutError) as exc:
        error = str(exc)
    except KeyboardInterrupt:
        error = "task cancelled"
    finally:
        robot.wheels(0., 0.)
    return dict(task=TASK, navigation=navigation_mode, policy_steps=drive.policy_steps,
                success=stage == "complete", stage=stage, error=error,
                observations=observed, evaluation=evaluator.result(),
                base_collision_samples=drive.drive_contacts, simulation_s=robot.data.time)


def run(text, *, seed=1, viewer=False, navigation_mode="classic"):
    if "".join(text.split()).rstrip("。.!！") != TASK:
        raise ValueError(f"目前支持的任务：{TASK}")
    if navigation_mode not in ("classic", "visual"):
        raise ValueError("navigation must be classic or visual")
    robot = make_task_scene(seed)
    evaluator = Evaluation(robot)
    window = nullcontext()
    if viewer:
        from mujoco.viewer import launch_passive
        window = launch_passive(robot.model, robot.data)
    with window as robot.viewer:
        with mujoco.Renderer(robot.model, height=32, width=48) as renderer:
            renderer.enable_depth_rendering()
            if navigation_mode == "visual":
                with mujoco.Renderer(robot.model, height=360, width=480) as rgbd:
                    drive = VisualDrive(robot, renderer, Policy.load(LOCAL_WEIGHTS))

                    def capture():
                        return rgbd_frame(robot.model, robot.data, rgbd)

                    def observe(target):
                        local = _locate(capture(), target)
                        if local is not None:
                            return _world_point(pose(robot.data), local)
                        return None

                    controller = VisualTaskNavigation(drive, observe)
                    return _execute(robot, drive, evaluator, navigation_mode,
                                    controller.find_and_dock, capture)
            grid = GridMap.empty(-3., -2., 6., 6., .05)
            drive = Drive(robot, grid, renderer)
            return _execute(robot, drive, evaluator, navigation_mode,
                            lambda target, deadline: _find_and_dock(drive, target, deadline),
                            lambda: camera_frame(robot.model, robot.data))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", required=True, help=TASK)
    parser.add_argument("--navigation", choices=("classic", "visual"), default="classic")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--viewer", action="store_true", help="watch live physics on a desktop")
    parser.add_argument("--report", type=Path, help="output JSON report")
    args = parser.parse_args()
    try:
        result = run(args.task, seed=args.seed, viewer=args.viewer, navigation_mode=args.navigation)
    except ValueError as exc:
        parser.error(str(exc))
    text = json.dumps(result, ensure_ascii=False, indent=2)
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(text + "\n")
    print(text)
    return 0 if result["success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
