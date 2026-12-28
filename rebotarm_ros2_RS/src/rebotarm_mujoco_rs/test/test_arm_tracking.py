"""Deterministic checks of the physics loop at the web command cadence."""

import json
from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import Mock

import mujoco as mj
import numpy as np
import pytest

from rebotarm_mujoco_rs.arm_tracking import ARM_KD, ARM_KP, ArmTracker
from rebotarm_mujoco_rs.gripper import Pinion
from rebotarm_mujoco_rs.contacts import SceneContacts
from rebotarm_mujoco_rs.mujoco_sync import RsMujocoSync, find_default_model


@pytest.fixture(scope="module")
def model():
    return mj.MjModel.from_xml_path(str(find_default_model()))


@pytest.fixture
def arm(model):
    data = mj.MjData(model)
    joints = np.array([model.joint(f"joint{i}").id for i in range(1, 7)])
    actuators = np.array([model.actuator(f"joint{i}_motor").id for i in range(1, 7)])
    home = np.deg2rad([0, 45, 60, -40, 0, 0])
    data.qpos[model.jnt_qposadr[joints]] = home
    mj.mj_forward(model, data)
    return SimpleNamespace(
        model=model, data=data, update_rate=250.0, target_arm=home, target_gripper=0.0,
        arm_tracker=ArmTracker(model, data, joints, ARM_KP, ARM_KD),
        contacts=SceneContacts(model, [model.body("red_cube").id]),
        wrist_cameras=SimpleNamespace(active="d405"),
        arm_actuator_ids=actuators, arm_tau_limit=model.actuator_ctrlrange[actuators, 1],
        gripper_qpos_addr=model.joint("joint7").qposadr[0],
        gripper_dof_addr=model.joint("joint7").dofadr[0],
        gripper_actuator_id=model.actuator("joint7_motor").id,
        gripper_kp=1800.0, gripper_kd=18.0, gripper_tau_limit=64.0,
    )


def test_all_axes_follow_together_and_settle_after_a_reversal(arm):
    home = arm.target_arm.copy()
    rate = np.deg2rad([20, 25, 16, -15, 12, 25])
    for direction in (1, -1):
        start = arm.target_arm.copy()
        lag = []
        for tick in range(250):
            # Sample the same ramp at 60 Hz, then hold each command between ticks.
            elapsed = tick / arm.update_rate
            arm.target_arm = start + direction * rate * (int(elapsed * 60) / 60)
            RsMujocoSync._update_physics(arm)
            measured = arm.data.qpos[arm.arm_tracker.qpos]
            if elapsed > 0.3:
                lag.append(elapsed - (measured - start) / (direction * rate))
        mean_lag = np.mean(lag, axis=0)
        assert np.max(np.abs(mean_lag)) < 0.045
        assert np.ptp(mean_lag) < 0.010
        arm.target_arm = start + direction * rate

    for tick in range(100):
        RsMujocoSync._update_physics(arm)
        error = arm.data.qpos[arm.arm_tracker.qpos] - home
        assert np.max(-np.sign(rate) * error) < 0.001  # overshoot
        if tick >= 25:
            assert np.max(np.abs(error)) < 0.001


def test_sparse_tcp_step_does_not_reverse_while_joints_accelerate(arm):
    # One Z-handle step from the web IK. J2, J3 and J4 must rotate by different
    # amounts at the same time to move the TCP by about 8 mm along the handle.
    q = np.array([0.195595, 0.883368, 1.135255, -0.547471, -0.116989, 0.0])
    arm.data.qpos[arm.arm_tracker.qpos] = q
    mj.mj_forward(arm.model, arm.data)
    arm.arm_tracker.reset(arm.data)
    arm.target_arm = q + [0, -0.016862, -0.044848, 0.02794, 0, 0]
    tcp = arm.data.body("gripper_end")
    path = [tcp.xpos.copy()]
    for _ in range(50):
        RsMujocoSync._update_physics(arm)
        path.append(tcp.xpos.copy())
    movement = path[-1] - path[0]
    length = np.linalg.norm(movement)
    assert length == pytest.approx(0.0083, abs=0.0002)
    progress = (np.array(path) - path[0]) @ (movement / length)
    assert np.max(np.maximum.accumulate(progress) - progress) < 0.00005


def test_skipped_commands_are_bounded_and_reset_discards_the_moving_reference(arm):
    arm.target_arm += np.array([1.8, 1.1, 0.9, 1.3, -1, -2])
    tracker = arm.arm_tracker
    for _ in range(40):
        before = tracker.velocity.copy()
        RsMujocoSync._update_physics(arm)
        assert np.max(np.abs(tracker.velocity)) <= 2.8
        assert np.max(np.abs(tracker.velocity - before)) <= 40 / arm.update_rate + 1e-10
        assert np.all(np.abs(arm.data.ctrl[arm.arm_actuator_ids]) <= arm.arm_tau_limit)
    assert np.max(np.abs(tracker.velocity)) > 2.0
    RsMujocoSync._reset(arm, None, SimpleNamespace())
    np.testing.assert_array_equal(tracker.position, np.zeros(6))
    np.testing.assert_array_equal(tracker.velocity, np.zeros(6))
    RsMujocoSync._update_physics(arm)
    np.testing.assert_allclose(arm.data.qpos[tracker.qpos], 0, atol=1e-5)


def test_table_contact_allows_sliding_and_clears_on_lift(arm):
    # Start 36 mm above the work surface with the jaws open.
    start = np.deg2rad([-30, 112, 106, -67, 0, 0])
    arm.target_arm = start.copy()
    arm.data.qpos[arm.arm_tracker.qpos] = start
    arm.target_gripper = 0.045
    for name in ("joint7", "joint_left", "joint_right"):
        arm.data.joint(name).qpos[0] = arm.target_gripper
    Pinion(arm.model).sync(arm.data, arm.target_gripper)
    mj.mj_forward(arm.model, arm.data)
    arm.arm_tracker.reset(arm.data)
    arm.object_body_ids = {"red_cube": arm.model.body("red_cube").id}
    arm.last_object_publish_time = arm.object_publish_period = 0.0
    arm.simulation_mode = "physics"
    arm.object_publisher = Mock()

    def sample():
        RsMujocoSync._publish_object_states(arm)
        return json.loads(arm.object_publisher.publish.call_args.args[0].data)

    for _ in range(100):
        RsMujocoSync._update_physics(arm)
    resting = sample()
    assert resting["objects"][0]["table_contact"]
    assert resting["arm_table_contact"] is None
    arm.target_arm[1] = np.deg2rad(119)
    for _ in range(80):
        RsMujocoSync._update_physics(arm)
    first = arm.data.body("gripper_end").xpos.copy()
    for tick in range(1, 101):
        arm.target_arm[0] = start[0] - 0.14 * tick / 100
        RsMujocoSync._update_physics(arm)
        # Leave the last 10 ticks in the window that also covers liftoff.
        if tick % 10 == 0 and tick < 100:
            contact = sample()["arm_table_contact"]
            assert contact is not None
            assert contact["link"] in ("gripper_left", "gripper_right")
            assert contact["normal_force_n"] > 0
            assert contact["position"][2] == pytest.approx(0.10, abs=0.001)
    assert np.linalg.norm(arm.data.body("gripper_end").xpos - first) > 0.02
    arm.target_arm[1] = start[1]
    for _ in range(20):
        RsMujocoSync._update_physics(arm)
    # A brief impact must survive even if the arm has already lifted.
    assert sample()["arm_table_contact"] is not None
    for _ in range(100):
        RsMujocoSync._update_physics(arm)
    assert sample()["arm_table_contact"] is None
    assert arm.data.body("gripper_end").xpos[2] > 0.13


def test_viewer_uses_state_sync_except_when_the_model_changes(arm):
    arm.viewer = Mock()
    arm.viewer.lock = nullcontext
    arm._pending_tcp_toggle = arm._pending_camera_cycle = 0
    arm.stale_timeout = 0
    arm.last_input_time = 1
    arm.simulation_mode = "physics"
    arm._update_physics = lambda: RsMujocoSync._update_physics(arm)
    arm._publish_state = arm._publish_object_states = lambda: None
    arm._target_visible = False
    arm._apply_target_pose_locked = lambda: False
    RsMujocoSync._update(arm)
    arm.viewer.sync.assert_called_once_with(state_only=True)

    def show_target():
        arm._target_visible = True
        return True

    arm._apply_target_pose_locked = show_target
    RsMujocoSync._update(arm)
    arm.viewer.sync.assert_called_with(state_only=False)
    RsMujocoSync._update(arm)
    arm.viewer.sync.assert_called_with(state_only=True)
