from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from rebotarm_mujoco_rs.kinematics import ArmKinematics

RS = Path(__file__).resolve().parents[4] / "Rebot_Arm_description/RS"


@pytest.fixture(scope="module")
def arm():
    path = RS / "mjcf/rs_grasp_scene.xml"
    model = mujoco.MjModel.from_xml_path(str(path))
    return ArmKinematics(
        model, "gripper_end", [-0.04, 0, 0], tolerance=0.006,
        orientation_tolerance=0.06, orientation_weight=0.6, max_nfev=600,
    )


@pytest.mark.parametrize("angle", [None, 0.0, 1e-7, 1.7, np.pi - 1e-4])
def test_jacobian_matches_residual_finite_difference(arm, angle):
    q = np.array([0.2, 1.3, 1.5, -0.4, 0.6, -1.1])
    target, rotation = arm.forward(q)
    goal = None
    if angle is not None:
        axis = np.array([2.0, -2.0, 1.0]) / 3
        goal = Rotation.from_rotvec(angle * axis).as_matrix() @ rotation
    analytical = arm.jacobian(q, target, goal)
    numerical = np.column_stack([
        (arm.residual(q + dq, target, goal) - arm.residual(q - dq, target, goal)) / 2e-6
        for dq in np.eye(6) * 1e-6
    ])
    np.testing.assert_allclose(analytical, numerical, atol=2e-8)


def test_forward_matches_full_dynamics_across_concurrent_callbacks(arm):
    data = mujoco.MjData(arm.model)
    qs = np.random.default_rng(37).uniform(arm.lower, arm.upper, (100, 6))
    with ThreadPoolExecutor(max_workers=4) as pool:
        poses = list(pool.map(arm.forward, qs))
    for q, (position, rotation) in zip(qs, poses):
        data.qpos[arm.qpos_indices] = q
        mujoco.mj_forward(arm.model, data)
        R = data.xmat[arm.body_id].reshape(3, 3)
        np.testing.assert_allclose(rotation, R, atol=1e-12)
        np.testing.assert_allclose(position, data.xpos[arm.body_id] + R @ arm.offset, atol=1e-12)


def test_position_and_pose_ik_round_trip(arm):
    start = np.array([0.2, 1.3, 1.5, -0.4, 0.6, -1.1])
    target, rotation = arm.forward(start + 0.12)
    for orientation in (None, rotation):
        q, distance, angle = arm.solve(target, start, orientation)
        assert arm.reached(distance, angle)
        assert np.all((q >= arm.lower) & (q <= arm.upper))
        np.testing.assert_allclose(arm.forward(q)[0], target, atol=1e-6)


def test_half_turn_is_not_mistaken_for_a_matched_pose(arm):
    q = np.zeros(6)
    target, rotation = arm.forward(q)
    goal = Rotation.from_rotvec([0.0, 0.0, np.pi]).as_matrix() @ rotation
    residual = arm.residual(q, target, goal)
    np.testing.assert_allclose(np.linalg.norm(residual[3:]), arm.orientation_weight * np.pi)
    assert np.isfinite(arm.jacobian(q, target, goal)).all()


def test_tcp_matches_bringup_urdf_at_zero_limits_and_random_poses(arm):
    urdf = ET.parse(RS / "urdf/ReBot_Arm_RS.urdf")
    joints = [urdf.find(f"./joint[@name='joint{i}']") for i in range(1, 7)]
    joints.append(urdf.find("./joint[@name='j_gripper_end']"))
    chain = []
    for joint in joints:
        xyz = np.fromstring(joint.find("origin").get("xyz"), sep=" ")
        rpy = np.fromstring(joint.find("origin").get("rpy"), sep=" ")
        axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
        chain.append((xyz, Rotation.from_euler("xyz", rpy), axis))

    random_poses = np.random.default_rng(11).uniform(arm.lower, arm.upper, (100, 6))
    for q in [np.zeros(6), arm.lower, arm.upper, *random_poses]:
        position = np.zeros(3)
        rotation = Rotation.identity()
        for (xyz, base, axis), angle in zip(chain, [*q, 0.0]):
            position += rotation.apply(xyz)
            rotation = rotation * base * Rotation.from_rotvec(axis * angle)
        tcp, matrix = arm.forward(q)
        # The MJCF stores rounded quaternions and link origins.
        np.testing.assert_allclose(tcp, position + rotation.apply(arm.offset), atol=1e-7, rtol=0)
        np.testing.assert_allclose(matrix, rotation.as_matrix(), atol=1e-7, rtol=0)

def test_step_jaws_follow_rs_axes_and_racks():
    model = mujoco.MjModel.from_xml_path(str(RS / "mjcf/rs_arm.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    # Check the STEP solids in the palm frame. A swapped rack would have
    # its short end attached to the opposite slider at the closed pose.
    for side, sign in (("left", -1), ("right", 1)):
        for finish, offset in (("pla_black", 0.01576), ("anodized_silver", -0.0136)):
            mid = model.mesh(f"step_gripper_{side}_{finish}").id
            gid, = np.flatnonzero(model.geom_dataid == mid)
            start = model.mesh_vertadr[mid]
            verts = model.mesh_vert[start:start + model.mesh_vertnum[mid]]
            world = verts @ data.geom_xmat[gid].reshape(3, 3).T + data.geom_xpos[gid]
            palm = data.body("gripper_end")
            y = (world - palm.xpos) @ palm.xmat.reshape(3, 3)[:, 1]
            assert (y.min() + y.max()) / 2 == pytest.approx(sign * offset, abs=0.0001)
    before = data.geom_xpos.copy()
    for joint in ("joint7", "joint_left", "joint_right"):
        data.joint(joint).qpos[0] = 0.05
    mujoco.mj_forward(model, data)
    axis = data.body("gripper_end").xmat.reshape(3, 3)[:, 1]
    for side, sign in (("left", -1), ("right", 1)):
        body = model.body("gripper_" + side).id
        delta = data.geom_xpos[model.geom_bodyid == body] - before[model.geom_bodyid == body]
        assert np.allclose(delta, sign * 0.05 * axis, atol=1e-6)
