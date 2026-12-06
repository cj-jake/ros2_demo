"""Vary the text-task simulation fixtures without exposing their poses to control."""

import mujoco
import numpy as np

from .robot import Robot


def make_task_scene(seed):
    robot = Robot(seed)
    model, data = robot.model, robot.data
    source_shift, destination_shift = np.random.default_rng(seed).uniform(-.18, .18, 2)
    model.geom("A").pos[1] += source_shift
    data.joint("box_free").qpos[1] += source_shift
    for name in ("B_table", "B", "tray_west", "tray_east", "tray_south", "tray_north"):
        model.geom(name).pos[1] += destination_shift
    model.geom("B").rgba[:3] = (.14, .76, .18)
    mujoco.mj_setConst(model, robot.kinematics)
    mujoco.mj_forward(model, data)
    robot.advance(.25)
    return robot
