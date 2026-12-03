from pathlib import Path
import sys

import numpy as np
import pinocchio as pin
import pytest

from rebotarmcontroller.gravity_model import load_gravity_model

SDK_ROOT = Path(__file__).resolve().parents[3] / "third_party" / "reBotArm_control_py"
sys.path.insert(0, str(SDK_ROOT))
from reBotArm_control_py.kinematics.robot_model import load_robot_model


def test_removed_gripper_changes_gravity_but_preserves_kinematics():
    full = load_robot_model()
    stripped = load_gravity_model(
        load_robot_model, ["gripper_end", "gripper_left", "gripper_right"]
    )
    assert full.nq == stripped.nq == 8
    assert np.isclose(sum(i.mass for i in full.inertias) -
                      sum(i.mass for i in stripped.inertias), 0.5796)
    for q in (np.zeros(8), np.array([0.0, 0.2, -0.5, 0.3, 0.4, -0.2, 0., 0.])):
        full_data, stripped_data = full.createData(), stripped.createData()
        full_tau = pin.computeGeneralizedGravity(full, full_data, q)
        stripped_tau = pin.computeGeneralizedGravity(stripped, stripped_data, q)
        assert np.linalg.norm(full_tau[:6] - stripped_tau[:6]) > 0.1
        pin.framesForwardKinematics(full, full_data, q)
        pin.framesForwardKinematics(stripped, stripped_data, q)
        full_pose = full_data.oMf[full.getFrameId("gripper_end")]
        stripped_pose = stripped_data.oMf[stripped.getFrameId("gripper_end")]
        np.testing.assert_allclose(full_pose.homogeneous, stripped_pose.homogeneous)


def test_invalid_excluded_link_fails_closed():
    with pytest.raises(ValueError, match="missing or has no inertia"):
        load_gravity_model(load_robot_model, ["missing_link"])


def test_no_exclusions_loads_original_model():
    model = load_gravity_model(load_robot_model, [])
    assert np.isclose(sum(i.mass for i in model.inertias), 6.5503)


def test_payload_changes_mass_and_gravity_without_moving_frames():
    removed = ["gripper_end", "gripper_left", "gripper_right"]
    bare = load_gravity_model(load_robot_model, removed)
    loaded = load_gravity_model(load_robot_model, removed, {
        "frame": "link6", "mass_kg": 0.2, "com_m": [0, 0, 0]
    })
    assert np.isclose(sum(i.mass for i in loaded.inertias) - sum(i.mass for i in bare.inertias), 0.2)
    q = np.zeros(8)
    difference = pin.computeGeneralizedGravity(loaded, loaded.createData(), q) - pin.computeGeneralizedGravity(bare, bare.createData(), q)
    assert abs(difference[3]) > 0.01
    assert loaded.frames[loaded.getFrameId("gripper_end")].placement == bare.frames[bare.getFrameId("gripper_end")].placement


@pytest.mark.parametrize('payload', [
    {'frame': 'missing', 'mass_kg': .2, 'com_m': [0, 0, 0]},
    {'frame': 'link6', 'mass_kg': -1, 'com_m': [0, 0, 0]},
    {'frame': 'link6', 'mass_kg': .2, 'com_m': [0, 0]},
])
def test_bad_payload_fails_closed(payload):
    with pytest.raises(ValueError):
        load_gravity_model(load_robot_model, [], payload)
