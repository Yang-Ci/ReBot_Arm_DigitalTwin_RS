"""Moving joint references for the six simulated RS arm motors."""

import mujoco
import numpy as np


ARM_KP = (80.0, 100.0, 100.0, 35.0, 25.0, 80.0)
ARM_KD = (8.0, 10.0, 10.0, 4.0, 3.0, 2.5)


class ArmTracker:
    """Follow sampled targets with bounded motion and inverse dynamics."""

    # Match the web IK rate limit. A discontinuous ROS update must still
    # accelerate and brake, even if several pointer samples were skipped.
    MAX_SPEED = 2.8  # rad/s
    MAX_ACCELERATION = 40.0  # rad/s²

    def __init__(self, model, data, joint_ids, kp, kd):
        self.model = model
        self.qpos = model.jnt_qposadr[joint_ids]
        self.dofs = model.jnt_dofadr[joint_ids]
        self.kp = np.asarray(kp)
        self.kd = np.asarray(kd)
        self.damping = model.dof_damping[self.dofs]
        self.acceleration = np.zeros(model.nv)
        self.inertia_force = np.empty(model.nv)
        self.reset(data)

    def reset(self, data):
        self.position = data.qpos[self.qpos].copy()
        self.velocity = data.qvel[self.dofs].copy()

    def torque(self, data, target):
        dt = self.model.opt.timestep
        # Critically damp the reference near the endpoint. Farther away,
        # reserve braking distance before limiting acceleration in either direction.
        omega = min(120.0, 0.4 / dt)
        error = target - self.position
        # Scale the six axes together. Clipping each joint separately makes
        # the smaller moves finish first, briefly reversing the TCP at a step.
        distance = max(np.abs(error).max(), 1e-12)
        gain = min(
            0.5 * omega, self.MAX_SPEED / distance, np.sqrt(self.MAX_ACCELERATION / distance)
        )
        acceleration = 2.0 * omega * (gain * error - self.velocity)
        peak = np.abs(acceleration).max()
        if peak > self.MAX_ACCELERATION:
            acceleration *= self.MAX_ACCELERATION / peak
        # Use the coupled inertia of the current pose. Only the arm has a
        # reference acceleration. Contacts and the gripper stay in mj_step.
        self.acceleration[self.dofs] = acceleration
        mujoco.mj_mulM(self.model, data, self.inertia_force, self.acceleration)
        feedback = (
            self.kp * (self.position - data.qpos[self.qpos])
            + self.kd * (self.velocity - data.qvel[self.dofs])
        )
        # MuJoCo's Euler integrator applies passive damping implicitly at v(t+dt).
        self.velocity += dt * acceleration
        self.position += dt * self.velocity
        return (
            data.qfrc_bias[self.dofs] + self.inertia_force[self.dofs]
            + self.damping * self.velocity + feedback
        )
