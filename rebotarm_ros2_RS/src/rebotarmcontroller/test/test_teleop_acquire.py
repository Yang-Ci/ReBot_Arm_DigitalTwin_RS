"""Exercise lease acquisition with real constructor state and no CAN IO."""
import time
from unittest.mock import patch

import numpy as np
import pytest
import yaml

from rebotarmcontroller.hardware_config import resolve_hardware_config
from rebotarmcontroller.hardware_manager import HardwareManager


@pytest.fixture
def hardware(request, tmp_path):
    _, sdk_config = resolve_hardware_config(None, 'rs', 'can0')
    from reBotArm_control_py.actuator import RebotArm

    hardware_config = None
    if request.param:
        sdk_config['groups']['gripper'] = {'joints': ['gripper']}
        sdk_config['joints'].append({
            'name': 'gripper', 'motor_id': 0x07, 'feedback_id': 0xFD,
            'model': 'rs-00', 'vendor': 'robstride',
        })
        sdk_config.pop('gravity_compensation', None)
        sdk_path = tmp_path / 'sdk_hardware.yaml'
        sdk_path.write_text(yaml.safe_dump(sdk_config))
        hardware_path = tmp_path / 'ros_hardware.yaml'
        hardware_path.write_text(yaml.safe_dump({'models': {'rs': {'sdk_config': str(sdk_path)}}}))
        hardware_config = str(hardware_path)

    with patch.object(RebotArm, 'connect', side_effect=AssertionError('no CAN in tests')), \
            patch.object(RebotArm, '_setup_motors', side_effect=AssertionError('no motor IO in tests')):
        manager = HardwareManager(hardware_config=hardware_config, model='rs', channel='can0')
        assert manager.has_gripper == request.param
        manager._enabled = True
        manager._feedback_refreshed_at = time.monotonic()
        with patch.object(manager, '_begin_lowlevel_streaming') as arm_mode, \
                patch.object(manager, '_begin_gripper_lowlevel') as gripper_mode:
            yield manager, arm_mode, gripper_mode


@pytest.mark.parametrize('hardware', [False, True], indirect=True, ids=['six-axis', 'with-gripper'])
def test_constructor_state_allows_leader_acquisition_and_release(hardware):
    manager, arm_mode, gripper_mode = hardware
    token = manager.teleop_acquire()
    assert token and manager.teleop_owned
    arm_mode.assert_called_once_with('mit')
    if manager.has_gripper:
        gripper_mode.assert_called_once_with('mit')
    else:
        gripper_mode.assert_not_called()
    np.testing.assert_allclose(manager._mit_stream_target, manager._cached_arm_position)
    manager.teleop_stop(token)
    assert not manager.teleop_owned
    assert manager._mit_stream_target is None and manager._mit_gripper_target is None


@pytest.mark.parametrize('hardware', [True], indirect=True, ids=['with-gripper'])
def test_assisted_gripper_still_blocks_acquisition_before_mode_entry(hardware):
    manager, arm_mode, gripper_mode = hardware
    manager._gripper_assist_active = True
    with pytest.raises(RuntimeError, match='position hold'):
        manager.teleop_acquire()
    assert not manager.teleop_owned
    arm_mode.assert_not_called()
    gripper_mode.assert_not_called()
