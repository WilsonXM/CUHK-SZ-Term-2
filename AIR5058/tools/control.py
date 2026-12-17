"""UR5e task-space servo and Robotiq contact sensing."""

import mink
import mujoco
import numpy as np


HOME = {
    "shoulder_pan": -np.pi / 2,
    "shoulder_lift": -np.pi / 2,
    "elbow": np.pi / 2,
    "wrist_1": -np.pi / 2,
    "wrist_2": -np.pi / 2,
    "wrist_3": 0.0,
}


def yaw_matrix(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def yaw_of(rotation):
    return np.arctan2(rotation[1, 0], rotation[0, 0])


class Arm:
    def __init__(self, model, data, side):
        self.data = data
        prefix = side + "_"
        self.pinch = data.site(prefix + "gripper_pinch")
        self.target = mink.FrameTask(prefix + "gripper_pinch", "site",
                                     position_cost=1.0, orientation_cost=1.0,
                                     lm_damping=0.01)
        joints = [model.joint(prefix + name + "_joint").id for name in HOME]
        self.qpos = model.jnt_qposadr[joints]
        self.dofs = model.jnt_dofadr[joints]
        self.act = [model.actuator(prefix + name).id for name in HOME]
        self.kp = model.actuator_gainprm[self.act, 0]
        data.qpos[self.qpos] = data.ctrl[self.act] = list(HOME.values())
        self.fingers = data.actuator(prefix + "gripper_fingers_actuator")
        self.fingers.ctrl[0] = 0
        self.pads = {
            model.geom(f"{prefix}gripper_{finger}_pad{n}").id: finger
            for finger in ("left", "right") for n in (1, 2)
        }
        self.block = model.geom("object_geom").id

    def pose(self):
        return self.pinch.xpos.copy(), self.pinch.xmat.reshape(3, 3).copy()

    def contacts(self):
        """Number of distinct fingers touching the block, regardless of pad count."""
        fingers = set()
        for contact in self.data.contact:
            a, b = contact.geom
            if self.block in (a, b) and contact.efc_address >= 0:
                other = b if a == self.block else a
                if other in self.pads:
                    fingers.add(self.pads[other])
        return len(fingers)

    def command(self, goal, close, ramp=1.0):
        self.fingers.ctrl[0] = 255 if close else 0
        pos, rot = self.pose()
        target, orientation = goal
        delta = target - pos
        distance = np.linalg.norm(delta)
        # Bound the Cartesian setpoint change on long approaches.
        waypoint = pos + ramp * delta * min(1.0, 0.055 / max(distance, 1e-9))
        goal_rot = mink.SO3.from_matrix(orientation)
        if ramp < 1.0:
            current = mink.SO3.from_matrix(rot)
            goal_rot = current @ mink.SO3.exp(ramp * (current.inverse() @ goal_rot).log())
        self.target.set_target(mink.SE3.from_rotation_and_translation(goal_rot, waypoint))
        angle = np.arccos(np.clip((np.trace(rot.T @ orientation) - 1) / 2, -1, 1))
        return distance, angle

    def actuate(self, q):
        # Feed forward the arm's bias torque through its position actuators.
        self.data.ctrl[self.act] = q[self.qpos] + self.data.qfrc_bias[self.dofs] / self.kp


class Servo:
    def __init__(self, model, data):
        self.model = model
        self.data = data
        self.left = Arm(model, data, "left")
        self.right = Arm(model, data, "right")
        mujoco.mj_forward(model, data)
        self.configuration = mink.Configuration(model, data.qpos.copy())
        self.limits = [mink.ConfigurationLimit(model)]

    def step(self):
        dt = self.model.opt.timestep
        self.configuration.update(self.data.qpos)
        velocity = mink.solve_ik(self.configuration, [self.left.target, self.right.target],
                                 dt, solver="daqp", limits=self.limits)
        self.configuration.integrate_inplace(velocity, dt)
        self.left.actuate(self.configuration.q)
        self.right.actuate(self.configuration.q)
        mujoco.mj_step(self.model, self.data)
