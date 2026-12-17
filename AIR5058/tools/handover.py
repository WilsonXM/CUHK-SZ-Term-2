"""Contact-gated pick, in-air handover and placement."""

import mujoco
import numpy as np

from control import yaw_matrix


def above(pose, height):
    pos, rot = pose
    return pos + np.array([0, 0, height]), rot


def relative(frame, pose):
    p, r = frame
    return r.T @ (pose[0] - p), r.T @ pose[1]


def compose(frame, pose):
    p, r = frame
    return p + r @ pose[0], r @ pose[1]


def site_pose(model, name):
    site = model.site(name)
    rotation = np.empty(9)
    mujoco.mju_quat2Mat(rotation, site.quat)
    return site.pos.copy(), rotation.reshape(3, 3)


class Transfer:
    def __init__(self, servo, target, log):
        self.left, self.right = servo.left, servo.right
        self.data = servo.data
        self.dt = servo.model.opt.timestep
        self.target = target
        self.log = log
        self.left_site = site_pose(servo.model, "object_left_grasp")
        self.right_site = site_pose(servo.model, "object_right_grasp")
        self.left_home = np.array([-0.29, -0.02, 1.055]), self.left_site[1]
        self.right_home = np.array([0.29, -0.02, 1.055]), self.right_site[1]
        self.left_goal = self.left_home
        self.right_goal = self.right_home
        self.left_closed = self.right_closed = False
        self.acquired = False
        self.shared_time = 0.0
        self.weak_time = 0.0
        self.max_weak_time = 0.0
        self.release_height = None
        self.change("PREGRASP")

    def change(self, phase):
        self.phase = phase
        self.elapsed = 0.
        self.stable = 0.
        self.log(f"{self.data.time:6.2f}s {phase}  object={self.data.body('object').xpos.round(4)}")

    def held(self, ok, duration=0.08):
        self.stable = self.stable + self.dt if ok else 0.
        return self.stable >= duration

    def update(self, block, lc, rc, fault):
        phase = self.phase
        speed = np.linalg.norm(self.data.joint("object_joint").qvel[:3])
        if self.elapsed > 6.0:
            self.change("FAILED_" + phase)
            return

        if phase in ("PREGRASP", "APPROACH"):
            self.left_goal = compose(block, self.left_site)
            if phase == "PREGRASP":
                self.left_goal = above(self.left_goal, 0.14)
        elif phase == "CLOSE_LEFT":
            self.left_closed = True
        elif phase in ("RIGHT_APPROACH", "RIGHT_DESCEND"):
            self.right_goal = compose(block, self.right_site)
            if phase == "RIGHT_APPROACH":
                self.right_goal = above(self.right_goal, 0.10)
        elif phase == "CLOSE_RIGHT":
            self.right_closed = True
        elif phase == "OPEN_LEFT":
            self.left_closed = False
        elif phase == "OPEN_RIGHT":
            self.right_closed = False

        if fault:
            if phase == "PLACE":
                self.right_closed = False
            else:
                self.left_closed = False

        # Ramp the pose correction under load to prevent a grip impulse at lift-off.
        u = min(self.elapsed / 0.25, 1.0)
        ramp = u * u * (3 - 2 * u)
        le, la = self.left.command(self.left_goal, self.left_closed,
                                   ramp if phase in ("PICK_UP", "HANDOVER") else 1.0)
        re, ra = self.right.command(self.right_goal, self.right_closed,
                                    ramp if phase in ("PRE_PLACE", "PLACE") else 1.0)
        self.errors = le, re
        self.elapsed += self.dt
        left_ready = le < 0.005 and la < 0.05
        right_ready = re < 0.005 and ra < 0.05
        if fault:
            if (rc if phase == "PLACE" else lc) == 0:
                self.change("FAILED_GRASP_FAULT")
            return

        # A brief single-pad separation can occur during acceleration. Stop on
        # complete loss immediately or if one finger stays off for 40 ms.
        carrier = None
        if phase in ("PICK_UP", "HANDOVER", "RIGHT_APPROACH", "RIGHT_DESCEND", "CLOSE_RIGHT"):
            carrier = "LEFT"
        elif phase in ("OPEN_LEFT", "RETRACT_LEFT", "RETURN_LEFT", "PRE_PLACE", "PLACE"):
            carrier = "RIGHT"
        if carrier:
            contacts = lc if carrier == "LEFT" else rc
            self.weak_time = self.weak_time + self.dt if contacts < 2 else 0.0
            self.max_weak_time = max(self.max_weak_time, self.weak_time)
            if contacts == 0 or self.weak_time >= 0.04:
                self.change(f"FAILED_{carrier}_GRASP")
                return

        if phase == "PREGRASP":
            if self.held(left_ready):
                self.change("APPROACH")
        elif phase == "APPROACH":
            if self.held(left_ready):
                self.change("CLOSE_LEFT")
        elif phase == "CLOSE_LEFT":
            if self.held(lc == 2 and speed < 0.025, 0.16):
                self.acquired = True
                self.pick_height = block[0][2]
                self.left_goal = above(self.left.pose(), 0.15)
                self.change("PICK_UP")
        elif phase == "PICK_UP":
            if self.held(left_ready and block[0][2] > self.pick_height + 0.10):
                # Keep both grasp sites within reach and clear of the table.
                center = np.array([0., -0.12, self.pick_height + 0.15])
                self.left_goal = compose((center, yaw_matrix(0.)), relative(block, self.left.pose()))
                self.change("HANDOVER")
        elif phase == "HANDOVER":
            if self.held(left_ready and speed < 0.02):
                self.change("RIGHT_APPROACH")
        elif phase == "RIGHT_APPROACH":
            if self.held(right_ready):
                self.change("RIGHT_DESCEND")
        elif phase == "RIGHT_DESCEND":
            if self.held(right_ready):
                self.change("CLOSE_RIGHT")
        elif phase == "CLOSE_RIGHT":
            # Both fingers of BOTH grippers must continuously carry the block.
            if self.held(lc == rc == 2 and speed < 0.025 and block[0][2] > self.pick_height + 0.08, 0.20):
                self.shared_time = self.stable
                self.release_height = float(block[0][2])
                self.change("OPEN_LEFT")
        elif phase == "OPEN_LEFT":
            if self.held(lc == 0 and rc == 2 and speed < 0.025, 0.18):
                self.left_goal = above(self.left.pose(), 0.11)
                self.change("RETRACT_LEFT")
        elif phase == "RETRACT_LEFT":
            if self.held(left_ready):
                self.left_goal = self.left_home
                self.change("RETURN_LEFT")
        elif phase == "RETURN_LEFT":
            if self.held(left_ready and rc == 2 and speed < 0.025):
                self.grasp = relative(block, self.right.pose())
                self.right_goal = above(compose(self.target, self.grasp), 0.13)
                self.change("PRE_PLACE")
        elif phase == "PRE_PLACE":
            if self.held(right_ready):
                self.right_goal = compose(self.target, self.grasp)
                self.change("PLACE")
        elif phase == "PLACE":
            if self.held(right_ready and speed < 0.02 and
                         np.linalg.norm(block[0] - self.target[0]) < 0.015):
                self.change("OPEN_RIGHT")
        elif phase == "OPEN_RIGHT":
            if self.held(rc == 0 and speed < 0.02, 0.18):
                self.right_goal = above(self.right.pose(), 0.12)
                self.change("RETRACT_RIGHT")
        elif phase == "RETRACT_RIGHT":
            if self.held(right_ready):
                self.right_goal = self.right_home
                self.change("RETURN_RIGHT")
        elif phase == "RETURN_RIGHT":
            if self.held(right_ready and speed < 0.01, 0.25):
                error = np.linalg.norm(self.data.body("object").xpos - self.target[0])
                self.change("FINISH" if error < 0.025 and lc == rc == 0 else "FAILED_PLACEMENT")
