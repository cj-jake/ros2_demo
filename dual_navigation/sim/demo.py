"""Run a headless mobile pick, carry and place: python -m sim.demo --help."""

import argparse
import json
import os
from contextlib import nullcontext
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import numpy as np
import mujoco

from .evaluation import Evaluation
from .navigation import Drive, VisualDrive, pose
from .robot import Robot
from .sensors import camera_frame, estimate_pick
from navigation import GridMap


def run(seed=1, record=None, model=None, map_path=None, fault=None, viewer=False,
        navigation_mode="classic", policy_path=None):
    if navigation_mode not in ("classic", "visual"):
        raise ValueError("navigation_mode must be classic or visual")
    if navigation_mode == "visual" and map_path is not None:
        raise ValueError("visual navigation does not build or export a map")
    robot = Robot(seed)
    if fault == "obstacle":
        robot.model.geom("test_block").pos[:] = [-.88, -.25, .3]
        mujoco.mj_setConst(robot.model, robot.kinematics)
        mujoco.mj_forward(robot.model, robot.data)
    if viewer:
        from mujoco.viewer import launch_passive
        window = launch_passive(robot.model, robot.data)
    else:
        window = nullcontext()
    with window as robot.viewer:
        with mujoco.Renderer(robot.model, height=32, width=48) as renderer:
            renderer.enable_depth_rendering()
            if navigation_mode == "visual":
                from visual_nav.policy import Policy, WEIGHTS
                drive = VisualDrive(robot, renderer, Policy.load(policy_path or WEIGHTS),
                                    camera_disabled=fault == "lost_nav_camera")
            else:
                drive = Drive(robot, GridMap.empty(-3., -2., 6., 6., .05), renderer)
            return perform(robot, seed, record, model, map_path, fault, drive, navigation_mode)


def perform(robot, seed, record, model, map_path, fault, drive, navigation_mode):
    from vision import detect

    grid = drive.grid
    evaluator = Evaluation(robot)
    events = []

    def mark(action):
        events.append(dict(action=action, time_s=round(robot.data.time, 3),
                           base_xyyaw=list(pose(robot.data))))
        evaluator.sample()

    error = None
    stage = "approach_a"
    try:
        if fault == "stale_scan":
            drive.scan_disabled = True
        drive.waypoint(0., 0., 0.)
        mark("docked_A")
        stage = "perception"
        frame = camera_frame(robot.model, robot.data)
        if record is not None:
            with Path(record).open("wb") as out:
                np.savez_compressed(out, **frame)
        if fault == "invalid_depth":
            frame["depth"].fill(np.nan)
        mask = detect(frame["rgb"], "blue box", model=model) if fault != "lost_camera" else np.zeros(
            frame["depth"].shape, dtype=bool)
        pick = estimate_pick(frame, mask)
        mark("detected")
        events[-1]["pick_base_xyz_m"] = pick.tolist()
        stage = "grasp"
        above = np.array([0., 0., .145])
        robot.move(pick + above)
        robot.move(pick)
        robot.grip(True)
        if len(robot.pad_contacts()) != 2:
            raise RuntimeError("missing bilateral fingertip contact")
        robot.move(pick + above)
        mark("lifted")
        robot.stow()
        mark("stowed_for_transport")
        stage = "transport"
        if grid is None:
            drive.waypoint(0., 1.8, yaw=0.)
        else:
            route = grid.plan(pose(robot.data)[:2], (-.17, 1.8), radius=.42, allow_unknown=True)
            mark("route_planned")
            events[-1]["waypoints"] = route
            for index in range(1, len(route) - 1):
                incoming = np.subtract(route[index], route[index - 1])
                outgoing = np.subtract(route[index + 1], route[index])
                if not np.allclose(incoming, outgoing):
                    drive.waypoint(*route[index])
            drive.waypoint(*route[-1], yaw=0.)
            # The final approach is a straight, supervised docking segment.
            drive.waypoint(0., 1.8, yaw=0.)
        mark("docked_B")
        stage = "place"
        # B is a surveyed drop station. Express its top center in base_link.
        base = robot.data.body("base_link")
        drop = base.xmat.reshape(3, 3).T @ (np.array([.70, 1.8, .501]) - base.xpos)
        robot.move(drop + above)
        robot.move(drop)
        robot.grip(False)
        robot.move(drop + above)
        robot.stow()
        mark("released_and_stowed")
        stage = "complete"
    except (RuntimeError, ValueError) as exc:
        error = str(exc)
    finally:
        robot.wheels(0., 0.)
        robot.advance(.6)
        if map_path is not None:
            grid.save(map_path)
    evaluation = evaluator.result()
    success = error is None and drive.drive_contacts == 0 and all(
        evaluation[k] for k in ("bilateral_lift", "carried_to_B", "resting_on_B"))
    return dict(seed=seed, fault=fault, stage=stage, navigation=navigation_mode,
                policy_steps=drive.policy_steps, success=success, error=error, events=events, evaluation=evaluation,
                distance_m=drive.travel, velocity_vetoes=drive.vetoes,
                base_collision_samples=drive.drive_contacts, simulation_s=robot.data.time)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--report", type=Path, help="write the evaluation JSON")
    parser.add_argument("--record", type=Path, help="save synchronized RGB-D and lidar at A (.npz)")
    parser.add_argument("--map", dest="map_path", type=Path, help="export classic camera-depth occupancy map")
    parser.add_argument("--navigation", choices=("classic", "visual"), default="classic")
    parser.add_argument("--policy", type=Path, help="visual navigation checkpoint")
    parser.add_argument("--model", help="detector model path (default: vision's offline detector)")
    parser.add_argument("--fault", choices=("lost_camera", "lost_nav_camera", "invalid_depth", "stale_scan", "obstacle"))
    parser.add_argument("--viewer", action="store_true", help="watch live physics on a desktop")
    args = parser.parse_args()
    try:
        report = run(seed=args.seed, record=args.record, model=args.model, map_path=args.map_path,
                     fault=args.fault, viewer=args.viewer, navigation_mode=args.navigation, policy_path=args.policy)
    except KeyboardInterrupt:
        return 130
    text = json.dumps(report, indent=2)
    if args.report:
        args.report.write_text(text + "\n", encoding="utf-8")
    print(text)
    return 0 if report["success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
