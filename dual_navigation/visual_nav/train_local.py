"""Imitate short, camera-clear approach and exploration moves."""

import argparse
import math
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np

from sim.robot import Robot

from .geometry import forward_clearance
from .policy import LOCAL_WEIGHTS, SPEED, TURN, Policy, features
from .train import fit


def demonstrations(layouts, samples, seed):
    """Render random viewpoints, then label several local goals per image."""
    robot = Robot(seed)
    model, data = robot.model, robot.data
    camera = model.camera("drive_depth")
    fov = math.radians(float(camera.fovy.item()))
    offset = float(camera.pos[0])
    poses, commands = [], []
    with mujoco.Renderer(model, height=32, width=48) as renderer:
        renderer.enable_depth_rendering()
        for layout in layouts:
            rng = np.random.default_rng([seed, layout])
            model.geom("column").pos[:2] = rng.uniform([-.50, .55], [.25, 1.25])
            mujoco.mj_setConst(model, robot.kinematics)
            for _ in range(samples):
                x, y = rng.uniform([-2., -1.4], [.90, 3.3])
                yaw = rng.uniform(-math.pi, math.pi)
                data.joint("platform").qpos[:] = [x, y, .001, math.cos(yaw/2), 0., 0., math.sin(yaw/2)]
                data.qpos[robot.qids] = robot.travel_pose
                mujoco.mj_forward(model, data)
                renderer.update_scene(data, camera="drive_depth")
                depth = renderer.render()
                clearance = forward_clearance(depth, fov, offset)
                distances = np.r_[rng.uniform(.045, .25, 5), rng.uniform(.25, 1.9, 5)]
                bearings = np.r_[rng.uniform(0., .18, 5), rng.uniform(.18, .65, 3),
                                 rng.uniform(.65, math.pi, 2)]
                # Include long goals already aligned with the camera, as
                # occurs after the search controller turns toward a new leg.
                goals = [*zip(distances, bearings), *zip(distances[5:], bearings[:5])]
                for distance, angle in goals:
                    linear = min(.34, 1.55 * distance, 1.1 * clearance)
                    linear *= max(0., math.cos(angle))**5 if angle < .70 else 0.
                    for bearing in (angle, -angle):
                        goal = (distance * math.cos(bearing), distance * math.sin(bearing), bearing)
                        turn = max(-TURN, min(TURN, 2.8 * bearing))
                        poses.append(features(depth, goal))
                        commands.append((linear / SPEED, turn / TURN))
    return np.asarray(poses), np.asarray(commands)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--weights", type=Path, default=LOCAL_WEIGHTS)
    parser.add_argument("--samples", type=int, default=36, help="camera views per layout")
    parser.add_argument("--epochs", type=int, default=210)
    parser.add_argument("--seed", type=int, default=317)
    args = parser.parse_args()
    if min(args.samples, args.epochs) < 1 or args.seed < 0:
        parser.error("samples and epochs must be positive and seed must be nonnegative")
    inputs, actions = demonstrations(range(16), args.samples, args.seed)
    validation, expected = demonstrations(range(16, 20), args.samples, args.seed)
    policy = fit(inputs, actions, args.seed, args.epochs)
    policy.save(args.weights)
    absolute = abs(Policy.load(args.weights).predict(validation) - expected) * [SPEED, TURN]
    linear, angular = absolute.mean(axis=0)
    print(f"held-out MAE: {linear:.4f} m/s, {angular:.4f} rad/s")


if __name__ == "__main__":
    main()
