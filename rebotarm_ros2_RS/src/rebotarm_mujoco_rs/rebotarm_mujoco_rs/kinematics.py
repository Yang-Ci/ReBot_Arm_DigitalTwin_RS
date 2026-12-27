"""B601-RS task-space kinematics, independent of ROS callbacks and messages."""
from __future__ import annotations

import threading

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


ARM_JOINTS = tuple(f"joint{index}" for index in range(1, 7))


def _rotation_derivative(error):
    """Inverse right Jacobian of log(R_target R_current.T), in world axes."""
    x, y, z = error
    skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    angle = np.linalg.norm(error)
    # The half-angle form stays finite near pi. Use the series near zero.
    factor = (1.0 / 12.0 if angle < 1e-4 else
              (1.0 - 0.5 * angle / np.tan(0.5 * angle)) / angle**2)
    return np.eye(3) + 0.5 * skew + factor * (skew @ skew)


class ArmKinematics:
    def __init__(self, model, body_name, offset, *, tolerance, orientation_tolerance,
                 orientation_weight, max_nfev):
        self.model = model
        ids = [model.joint(name).id for name in ARM_JOINTS]
        self.qpos_indices = model.jnt_qposadr[ids]
        self.dof_indices = model.jnt_dofadr[ids]
        self.lower, self.upper = model.jnt_range[ids].T
        self.body_id = model.body(body_name).id
        self.offset = np.asarray(offset, dtype=np.float64)
        if self.offset.shape != (3,):
            raise ValueError("tcp_offset must contain three values")
        self.tolerance = tolerance
        self.orientation_tolerance = orientation_tolerance
        self.orientation_weight = orientation_weight
        self.max_nfev = max_nfev
        # Action feedback and IK callbacks can run on separate executor threads.
        self._local = threading.local()

    def _evaluate(self, q):
        if not hasattr(self._local, "data"):
            self._local.data = mujoco.MjData(self.model)
        data = self._local.data
        data.qpos[self.qpos_indices] = q
        mujoco.mj_kinematics(self.model, data)
        rotation = data.xmat[self.body_id].reshape(3, 3)
        position = data.xpos[self.body_id] + rotation @ self.offset
        return data, position, rotation

    def forward(self, q):
        _, position, rotation = self._evaluate(q)
        return position, rotation.copy()

    def residual(self, q, target, target_mat):
        _, position, rotation = self._evaluate(q)
        if target_mat is None or self.orientation_weight <= 0.0:
            return target - position
        error = Rotation.from_matrix(target_mat @ rotation.T).as_rotvec()
        return np.concatenate((target - position, self.orientation_weight * error))

    def jacobian(self, q, target, target_mat):
        data, position, rotation = self._evaluate(q)
        mujoco.mj_comPos(self.model, data)
        linear = np.empty((3, self.model.nv))
        angular = np.empty_like(linear)
        # mj_jac takes a world point. The grasp TCP is offset from the body origin.
        mujoco.mj_jac(self.model, data, linear, angular, position, self.body_id)
        translation = -linear[:, self.dof_indices]
        if target_mat is None or self.orientation_weight <= 0.0:
            return translation
        error = Rotation.from_matrix(target_mat @ rotation.T).as_rotvec()
        orientation = -_rotation_derivative(error) @ angular[:, self.dof_indices]
        return np.vstack((translation, self.orientation_weight * orientation))

    def reached(self, position_error, orientation_error):
        return (position_error <= self.tolerance
                and orientation_error <= self.orientation_tolerance)

    def solve(self, target, start, target_mat=None):
        best = None
        for seed in self._ik_seeds(start, target):
            try:
                solved = least_squares(
                    self.residual, seed, jac=self.jacobian, args=(target, target_mat),
                    bounds=(self.lower, self.upper), max_nfev=self.max_nfev,
                    xtol=1e-9, ftol=1e-9, gtol=1e-9,
                )
            except (ValueError, np.linalg.LinAlgError):
                continue
            q = solved.x
            position, rotation = self.forward(q)
            pos_error = float(np.linalg.norm(target - position))
            angle_error = (0.0 if target_mat is None else
                           float(Rotation.from_matrix(target_mat @ rotation.T).magnitude()))
            distance = float(np.linalg.norm((q - start) / np.maximum(self.upper - self.lower, 0.1)))
            # A close but out-of-tolerance seed must never outrank a valid one.
            reached = self.reached(pos_error, angle_error)
            rank = (not reached, pos_error + 0.25 * angle_error + 0.002 * distance)
            if best is None or rank < best[0]:
                best = (rank, q, pos_error, angle_error)
            if reached and distance < 0.8:
                break
        if best is None:
            return start.copy(), float("inf"), float("inf")
        return best[1:]

    def _ik_seeds(self, start: np.ndarray, target: np.ndarray) -> list[np.ndarray]:
        seeds = [
            start.copy(),
            np.array([0.0, 1.6, 1.2, -0.8, 0.0, 0.0]),
            np.array([0.2, 1.2, 0.5, 0.0, 0.5, -2.5]),
            np.array([-0.2, 1.2, 0.5, 0.0, -0.5, 2.5]),
            np.array([0.0, 2.0, 1.7, -1.3, 0.0, 0.0]),
        ]
        seed_value = int(abs(float(target[0] * 997 + target[1] * 577 + target[2] * 313)) * 1e6)
        rng = np.random.default_rng(seed_value)
        for _ in range(3):
            seeds.append(self.lower + rng.random(6) * (self.upper - self.lower))
        epsilon = 1e-5
        return [np.clip(seed, self.lower + epsilon, self.upper - epsilon) for seed in seeds]
