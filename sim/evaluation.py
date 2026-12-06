"""Independent benchmark instrumentation; never supplies targets to the task."""

import numpy as np


class Evaluation:
    def __init__(self, robot):
        self.robot = robot
        self.initial = robot.data.body("box").xpos.copy()
        self.lift = False
        self.carried = False

    def contacts(self):
        robot = self.robot
        parcel = robot.model.geom("parcel").id
        return {robot.model.geom(b if a == parcel else a).name for a, b in robot.data.contact.geom
                if parcel in (a, b)}

    def sample(self):
        p = self.robot.data.body("box").xpos
        contacts = self.contacts()
        bilateral = all(any(name and name.startswith(f"ur_hand_{side}_pad") for name in contacts)
                        for side in ("left", "right"))
        airborne = p[2] > self.initial[2] + .07 and bilateral
        self.lift |= bool(airborne)
        self.carried |= bool(airborne and p[1] - self.initial[1] > 1.25)

    def result(self):
        robot = self.robot
        p = robot.data.body("box").xpos
        contacts = self.contacts()
        surface = robot.data.geom("B").xpos
        halfsize = robot.model.geom("B").size
        supported = (np.all(np.abs(p[:2]-surface[:2]) + .036 < halfsize[:2])
                     and "B" in contacts and not any(n and n.startswith("ur_") for n in contacts)
                     and np.linalg.norm(robot.data.joint("box_free").qvel) < .02)
        return dict(initial_xyz_m=self.initial.tolist(), final_xyz_m=p.tolist(),
                    bilateral_lift=self.lift, carried_to_B=self.carried, resting_on_B=bool(supported))
