"""Robot state, damped Jacobian IK and actuator-space motion."""

from pathlib import Path
import time

import mujoco
import numpy as np

from .trajectory import draw


ARM = ("shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3")
APPROACH_ORIENTATION = np.diag([1., -1., -1.])


class Robot:
    def __init__(self, seed):
        self.model = model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("scene.xml")))
        self.data = data = mujoco.MjData(model)
        self.viewer = None
        self.kinematics = mujoco.MjData(model)
        self.qids = [model.joint(f"ur_{name}_joint").qposadr.item() for name in ARM]
        self.dofs = [model.joint(f"ur_{name}_joint").dofadr.item() for name in ARM]
        self.servos = [model.actuator("ur_"+name).id for name in ARM]
        self.pinch = model.site("ur_hand_pinch").id
        # Gravity compensation on the six industrial arm links and their tool.
        # The free parcel and the wheel-supported platform retain normal gravity.
        for i in range(model.nbody):
            if model.body(i).name.startswith("ur_"):
                model.body_gravcomp[i] = 1.
        data.qpos[self.qids] = [-3.14, -1.6, 2., -1.97, -1.57, 0.]
        rng = np.random.default_rng(seed)
        data.joint("box_free").qpos[:2] += rng.uniform(-.045, .045, 2)
        mujoco.mj_forward(model, data)
        self.travel_pose = self.ik(np.array([.29, .17, .59]))
        data.qpos[self.qids] = self.travel_pose
        data.ctrl[self.servos] = self.travel_pose
        mujoco.mj_forward(model, data)
        self.advance(.45)

    def advance(self, seconds, *, navigation_path=(), navigation_goal=None):
        start = time.monotonic()
        mujoco.mj_step(self.model, self.data, nstep=round(seconds/self.model.opt.timestep))
        if self.viewer is not None:
            if not self.viewer.is_running():
                raise KeyboardInterrupt
            with self.viewer.lock():
                draw(self.viewer, navigation_path, navigation_goal)
            self.viewer.sync()
            time.sleep(max(0., seconds - (time.monotonic() - start)))

    def wheels(self, linear, angular):
        self.data.actuator("left_motor").ctrl = (linear - .228*angular) / .095
        self.data.actuator("right_motor").ctrl = (linear + .228*angular) / .095

    def ik(self, target):
        model, kin = self.model, self.kinematics
        # IK runs on an independent, stationary robot at the origin. Only the
        # measured arm angles seed it; all target poses are in base_link.
        kin.joint("platform").qpos[:] = [0, 0, 0, 1, 0, 0, 0]
        kin.qpos[self.qids] = self.data.qpos[self.qids]
        jacp = np.zeros((3, model.nv))
        jacr = np.zeros_like(jacp)
        desired = np.empty(4)
        mujoco.mju_mat2Quat(desired, APPROACH_ORIENTATION.ravel())
        for _ in range(100):
            mujoco.mj_kinematics(model, kin)
            mujoco.mj_comPos(model, kin)
            current = np.empty(4)
            mujoco.mju_mat2Quat(current, kin.site_xmat[self.pinch])
            # mju_subQuat returns the error in local axes, whereas mj_jacSite
            # returns world angular velocities.
            local = np.empty(3)
            mujoco.mju_subQuat(local, desired, current)
            rotational = kin.site_xmat[self.pinch].reshape(3, 3) @ local
            error = np.r_[target - kin.site_xpos[self.pinch], rotational]
            if np.linalg.norm(error) < .0006:
                return kin.qpos[self.qids].copy()
            mujoco.mj_jacSite(model, kin, jacp, jacr, self.pinch)
            jac = np.vstack((jacp[:, self.dofs], jacr[:, self.dofs]))
            delta = jac.T @ np.linalg.solve(jac @ jac.T + .00025*np.eye(6), error)
            kin.qpos[self.qids] += delta / max(1., np.max(np.abs(delta))/.16)
        raise RuntimeError(f"unreachable IK target {target}")

    def move_joints(self, goal):
        start = self.data.qpos[self.qids].copy()
        count = max(30, int(np.max(np.abs(goal-start)) / .022))
        for fraction in np.linspace(0., 1., count):
            blend = fraction**2 * (3 - 2*fraction)
            self.data.ctrl[self.servos] = start + blend * (goal-start)
            self.advance(.02)
        self.advance(.70)

    def move(self, target):
        self.move_joints(self.ik(np.asarray(target)))
        base = self.data.body("base_link")
        actual = base.xmat.reshape(3, 3).T @ (self.data.site_xpos[self.pinch] - base.xpos)
        if np.linalg.norm(target - actual) > .021:
            raise RuntimeError(f"arm tracking error: requested {target}, measured {actual}")

    def stow(self):
        self.move_joints(self.travel_pose)
        if not self.stowed():
            raise RuntimeError("stow did not converge")

    def stowed(self):
        return np.max(np.abs(self.data.qpos[self.qids] - self.travel_pose)) < .045

    def grip(self, closed):
        self.data.actuator("ur_hand_fingers_actuator").ctrl = 225 if closed else 0
        self.advance(.60)

    def pad_contacts(self):
        """External contacts sensed at each fingertip, without object identity."""
        sides = set()
        for c in self.data.contact:
            for pad, other in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if self.model.geom_group[other] != 0:
                    continue
                name = self.model.geom(pad).name or ""
                for side in ("left", "right"):
                    if name.startswith("ur_hand_"+side+"_pad"):
                        sides.add(side)
        return sides
