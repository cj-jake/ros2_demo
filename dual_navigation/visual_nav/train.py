"""Render training observations and imitate an offline expert in MuJoCo."""

import argparse
import json
import math
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import numpy as np

from navigation import GridMap
from sim.robot import Robot
from .geometry import body_goal, wrap
from .policy import HIDDEN, INPUTS, SPEED, TURN, WEIGHTS, Policy, features

GOALS = ((0., 0.), (0., 1.8))
STARTS = ((-1.25, -.25), (0., 0.))


def course(cx, cy, start, goal):
    grid = GridMap.empty(-2, -1, 3.5, 4, .05)
    rows, cols = np.indices(grid.evidence.shape)
    x = grid.xmin + grid.resolution*(cols+.5)
    y = grid.ymin + grid.resolution*(rows+.5)
    # Surveyed layout is used exclusively as the imitation teacher.
    occupied = ((x-cx)**2 + (y-cy)**2 < .13**2) | (x > 1.24)
    occupied |= (x >= .46) & (x <= .94) & ((abs(y) <= .29) | (abs(y-1.8) <= .29))
    grid.evidence[:] = np.where(occupied, 4, -4)
    return np.asarray(grid.plan(start, goal, radius=.42))


def demonstrations(scene_ids, samples, seed, write_frames=False):
    robot = Robot(seed)
    model, data = robot.model, robot.data
    poses, commands, states, scene_labels = [], [], [], []
    with mujoco.Renderer(model, height=32, width=48) as renderer:
        renderer.enable_depth_rendering()
        for scene in scene_ids:
            rng = np.random.default_rng([seed, scene])
            column = model.geom("column")
            cx = (-.38, -.21, 0., .12)[scene % 4] + rng.uniform(-.045, .045)
            cy = .9 + rng.uniform(-.09, .09)
            column.pos[:2] = [cx, cy]
            mujoco.mj_setConst(model, data)
            for task, (start, goal) in enumerate(zip(STARTS, GOALS)):
                path = course(cx, cy, start, goal)
                distances = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
                for step in range(samples):
                    t = rng.uniform(0., distances[-1])
                    if step % 5 == 0:
                        t = max(0., distances[-1] - rng.uniform(0., .3))
                    if step % 9 == 0:
                        t = rng.uniform(0., .12)
                    point = np.array([np.interp(t, distances, path[:, k]) for k in range(2)])
                    jitter = np.clip(rng.normal(0, .085, 2), -.18, .18)
                    point += jitter * (.4 if distances[-1] - t < .25 else 1.)
                    look = min(t + .34, distances[-1])
                    aim = np.array([np.interp(look, distances, path[:, k]) for k in range(2)])
                    want = math.atan2(*(aim-point)[::-1])
                    yaw = wrap(want + rng.normal(0, .55))
                    if step % 7 == 0:
                        yaw = rng.uniform(-math.pi, math.pi)
                    dist = math.dist(point, goal)
                    if dist < .04:
                        ang, linear = wrap(-yaw), 0.
                    else:
                        ang = wrap(want-yaw)
                        linear = min(.30, 1.55*dist) * max(0., math.cos(ang))**3
                    turn = float(np.clip(2.25*ang, -TURN, TURN))
                    base = data.joint("platform")
                    base.qpos[:] = [*point, .001, math.cos(yaw/2), 0., 0., math.sin(yaw/2)]
                    data.qpos[robot.qids] = robot.travel_pose
                    mujoco.mj_forward(model, data)
                    renderer.update_scene(data, camera="drive_depth")
                    depth = renderer.render()
                    relative = body_goal((*point, yaw), (*goal, 0.))
                    poses.append(depth.copy() if write_frames else features(depth, relative))
                    states.append(relative)
                    commands.append((linear/SPEED, turn/TURN))
                    scene_labels.append(scene)
    values = np.asarray(poses)
    return values, np.asarray(states), np.asarray(commands), np.asarray(scene_labels)


def fit(x, y, seed, epochs):
    rng = np.random.default_rng(seed)
    w1 = rng.normal(0, 1/np.sqrt(INPUTS), (INPUTS, HIDDEN))
    b1 = np.zeros(HIDDEN)
    w2 = rng.normal(0, .1, (HIDDEN, 2))
    b2 = np.zeros(2)
    net = Policy(w1, b1, w2, b2)
    params = [w1, b1, w2, b2]
    first = [np.zeros_like(p) for p in params]
    second = [np.zeros_like(p) for p in params]
    iteration = 0
    for _ in range(epochs):
        permutation = rng.permutation(len(x))
        for start in range(0, len(x), 128):
            ids = permutation[start:start+128]
            a, labels = x[ids], y[ids]
            h = np.tanh(a@w1+b1)
            error = (h@w2+b2-labels) / len(ids)
            hidden_grad = (error@w2.T)*(1-h*h)
            grads = [a.T@hidden_grad, hidden_grad.sum(0), h.T@error, error.sum(0)]
            iteration += 1
            for p, g, m, s in zip(params, grads, first, second):
                m[:] = .9*m + .1*g
                s[:] = .999*s + .001*g*g
                p -= .002 * (m/(1-.9**iteration)) / (np.sqrt(s/(1-.999**iteration)) + 1e-8)
    return net


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenes", type=int, default=24)
    parser.add_argument("--samples", type=int, default=85, help="per scene and destination")
    parser.add_argument("--seed", type=int, default=143)
    parser.add_argument("--epochs", type=int, default=150)
    parser.add_argument("--weights", type=Path, default=WEIGHTS)
    parser.add_argument("--report", type=Path, default=WEIGHTS.with_name("training.json"))
    parser.add_argument("--dataset", type=Path, help="optionally export training depth frames and labels")
    args = parser.parse_args()
    if min(args.samples, args.epochs) < 1 or args.scenes < 8:
        parser.error("use at least 8 scenes and positive sample and epoch counts")
    ids = list(range(args.scenes))
    train_ids = [i for i in ids if i % 5 != 4]
    test_ids = [i for i in ids if i % 5 == 4]
    data, goals, y, scene = demonstrations(train_ids, args.samples, args.seed, args.dataset is not None)
    if args.dataset:
        args.dataset.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(args.dataset, depth=data, goal=goals, action=y * [SPEED, TURN], scene=scene)
        data = np.asarray([features(depth, target) for depth, target in zip(data, goals)])
    test, _, target, _ = demonstrations(test_ids, args.samples, args.seed)
    model = fit(data, y, args.seed, args.epochs)
    model.save(args.weights)
    # Evaluate the exported model, with held-out scenes grouped by layout ID.
    net = Policy.load(args.weights)
    error = abs(net.predict(test) - target) * [SPEED, TURN]
    metrics = dict(seed=args.seed, train_scenes=train_ids, held_out_scenes=test_ids, train_frames=len(data),
                   held_out_frames=len(test), mae_linear_mps=float(error[:, 0].mean()),
                   mae_angular_radps=float(error[:, 1].mean()))
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(metrics, indent=2) + "\n")
    print(json.dumps(metrics, indent=2))


if __name__ == "__main__":
    main()
