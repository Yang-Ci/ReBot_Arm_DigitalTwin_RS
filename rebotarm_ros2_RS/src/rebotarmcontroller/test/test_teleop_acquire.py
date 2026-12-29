"""Exercise lease acquisition with real constructor state and no CAN IO."""
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest
from rebotarmcontroller.hardware_config import resolve_hardware_config
from rebotarmcontroller.hardware_manager import HardwareManager
from rebotarmcontroller.leader_policy import TeleopLease


@pytest.fixture
def hardware():
    resolve_hardware_config(None, 'rs', 'can0')
    from reBotArm_control_py.actuator import RebotArm

    with patch.object(RebotArm, 'connect', side_effect=AssertionError('no CAN in tests')), \
            patch.object(RebotArm, '_setup_motors', side_effect=AssertionError('no motor IO in tests')):
        manager = HardwareManager(model='rs', channel='can0')
        manager._enabled = True
        manager._feedback_refreshed_at = time.monotonic()
        with patch.object(manager, '_begin_lowlevel_streaming') as arm_mode, \
                patch.object(manager, '_begin_gripper_lowlevel') as gripper_mode:
            yield manager, arm_mode, gripper_mode


def test_constructor_state_allows_leader_acquisition_and_release(hardware):
    manager, arm_mode, gripper_mode = hardware
    token = manager.teleop_acquire()
    assert token and manager.teleop_owned
    arm_mode.assert_called_once_with('mit')
    gripper_mode.assert_called_once_with('mit')
    np.testing.assert_allclose(manager._mit_stream_target, manager._cached_arm_position)
    manager.teleop_stop(token)
    assert not manager.teleop_owned
    assert manager._mit_stream_target is None and manager._mit_gripper_target is None


def test_assisted_gripper_still_blocks_acquisition_before_mode_entry(hardware):
    manager, arm_mode, gripper_mode = hardware
    manager._gripper_assist_active = True
    with pytest.raises(RuntimeError, match='position hold'):
        manager.teleop_acquire()
    assert not manager.teleop_owned
    arm_mode.assert_not_called()
    gripper_mode.assert_not_called()


@pytest.fixture
def sender(hardware):
    """Drive the real control callback with a manual clock and no motor IO."""
    manager, _, _ = hardware
    now = [10.0]
    manager._teleop_lease = TeleopLease(lambda: now[0])
    manager._feedback_refreshed_at = manager._mit_stream_last_time = now[0]
    manager._control_output_enabled = True
    for name, motor_id in manager._direct_motor_ids.items():
        state = SimpleNamespace(can_id=motor_id, status_code=0, pos=0., vel=0., torq=0.)
        manager._robot._motor_map[name] = SimpleNamespace(get_state=Mock(return_value=state))
    with patch('rebotarmcontroller.hardware_manager.time') as clock, \
            patch.object(manager._arm_group, 'send_mit') as arm, \
            patch.object(manager._gripper_group, 'send_mit') as gripper:
        clock.monotonic.side_effect = clock.perf_counter.side_effect = lambda: now[0]

        def tick(dt=0.008):
            now[0] += dt
            manager._endpos_loop_cb(manager._robot, dt)
            return arm.call_args.args[0].copy()

        yield manager, now, tick, arm, gripper


def test_direct_reference_uses_latest_whole_pose_reverses_and_stops_without_a_tail(sender):
    manager, now, tick, arm, grip = sender
    token = manager.teleop_acquire(direct=True)
    first = np.array([.04, .02, .03, -.02, .04, -.05])
    last = np.array([.08, .03, .05, -.03, .06, -.08])
    manager.teleop_send(token, 1, now[0], first, 3.0, 0.0)
    now[0] += .002
    manager.teleop_send(token, 2, now[0], last, 3.0, 0.0)
    np.testing.assert_array_equal(tick(.006), last)
    np.testing.assert_array_equal(arm.call_args.kwargs['vel'], np.zeros(6))
    np.testing.assert_array_equal(arm.call_args.kwargs['kp'], manager._leader_mit_kp)
    np.testing.assert_array_equal(arm.call_args.kwargs['kd'], manager._leader_mit_kd)
    assert grip.call_args.args[0][0] == pytest.approx(.008 * 3.0)
    np.testing.assert_array_equal(tick(), last)
    np.testing.assert_array_equal(manager.get_control_reference()[2], np.zeros(6))
    manager.teleop_send(token, 3, now[0], first, 1.0, 0.0)
    np.testing.assert_array_equal(tick(), first)
    manager.teleop_pause(token)
    np.testing.assert_array_equal(tick(), manager._cached_arm_position)
    assert manager._mit_gripper_target is None
    manager.teleop_stop(token)
    assert not manager._teleop_lease.direct
    limited = manager.teleop_acquire()
    with pytest.raises(ValueError):
        manager.teleop_send(limited, 1, now[0], last, None, 0.0)
    manager.teleop_send(limited, 1, now[0], last, None, 0.1)
    np.testing.assert_allclose(tick(), np.sign(last) * .0008)


@pytest.mark.parametrize('direct', [True, False])
def test_rapid_input_stops_at_the_one_to_one_endpoint(sender, direct):
    """A 2 rad/s ramp for 200 ms with 100 Hz samples and 125 Hz sends."""
    manager, now, tick, _, _ = sender
    token = manager.teleop_acquire(direct=direct)
    seq = 0
    for ms in range(425):
        now[0] = 10 + ms / 1000
        if ms % 10 == 0:
            seq += 1
            goal = min(.4, .002 * ms)
            manager.teleop_send(token, seq, now[0], [goal] + [0] * 5, None, 0 if direct else 1.0)
        if ms % 8 == 0:
            # A one-tick feedback model isolates reference generation.
            manager._cached_arm_position = manager._endpos_ctrl._q_target.copy()
            manager._feedback_refreshed_at = now[0]
            q = tick(0)[0]
            if direct:
                assert q == goal
            if ms == 200:
                assert q == pytest.approx(.4 if direct else .192)
    assert q == .4


@pytest.mark.parametrize('enhanced', [False, True])
@pytest.mark.parametrize('failure', ['sample', 'feedback', 'motor_fault'])
def test_direct_fault_holds_feedback_and_clears_both_targets(sender, failure, enhanced):
    manager, now, tick, arm, _ = sender
    token = manager.teleop_acquire(direct=True, enhanced=enhanced)
    manager._robot._motor_map['joint1'].get_state.return_value.vel = 1.
    for seq in range(1, 4):
        manager._robot._motor_map['joint1'].get_state.return_value.pos = .01 * seq
        manager._cached_arm_position[0] = .01 * seq
        manager.teleop_send(token, seq, now[0], [.03 * seq] + [0] * 5, 1.0, 0.0)
        tick(.01)
    assert bool(arm.call_args.kwargs['vel'][0]) == enhanced
    if failure == 'sample':
        now[0] += .101
    elif failure == 'feedback':
        manager._feedback_refreshed_at -= .21
    else:
        manager._robot._motor_map['joint1'].get_state.return_value.status_code = 16
    np.testing.assert_array_equal(tick(), manager._cached_arm_position)
    assert not manager.teleop_owned and manager._teleop_lease.reason
    assert manager._leader_assist is None
    assert manager._mit_stream_target is None and manager._mit_gripper_target is None
    np.testing.assert_array_equal(arm.call_args.kwargs['vel'], np.zeros(6))
    with pytest.raises(RuntimeError):
        manager.teleop_send(token, 4, now[0], [0] * 6, None, 0.0)


def test_enhanced_send_preserves_mapped_positions_gains_and_gripper_and_resets_on_hold(sender):
    manager, now, tick, arm, grip = sender
    motor = manager._robot._motor_map['joint3'].get_state.return_value
    motor.vel = 1.5
    token = manager.teleop_acquire(direct=True, enhanced=True)
    q = np.zeros(6)
    for seq in range(7):
        now[0] = 10 + .01 * seq
        motor.pos = .42 + .015 * seq
        q[2] = .6 + .02 * seq
        manager.teleop_send(token, seq, now[0], q, 1.0, 0.)
        np.testing.assert_array_equal(tick(.003), q)
        cmd = arm.call_args.kwargs
        np.testing.assert_array_equal(cmd['kp'], manager._leader_mit_kp)
        np.testing.assert_array_equal(cmd['kd'], manager._leader_mit_kd)
        np.testing.assert_array_equal(np.delete(cmd['vel'], 2), np.zeros(5))
        assert cmd['vel'][2] == pytest.approx(min(.45, max(0, seq - 1) * .12))
        assert grip.call_args.args[0][0] == pytest.approx((now[0] - 10) * 3)
    # Same UART sample on a second motor tick must not generate a new slope.
    np.testing.assert_array_equal(tick(), q)
    assert arm.call_args.kwargs['vel'][2] == pytest.approx(.45)
    np.testing.assert_array_equal(tick(.010), q)
    np.testing.assert_array_equal(arm.call_args.kwargs['vel'], np.zeros(6))
    assert manager.teleop_owned
    manager.teleop_pause(token)
    assert tick()[2] == motor.pos
    np.testing.assert_array_equal(arm.call_args.kwargs['vel'], np.zeros(6))
    manager.teleop_resume(token)
    for seq in range(7, 10):
        motor.pos += .012
        q[2] += .02
        manager.teleop_send(token, seq, now[0], q, None, 0.)
        np.testing.assert_array_equal(tick(), q)
        assert bool(arm.call_args.kwargs['vel'][2]) == (seq == 9)
    manager.teleop_stop(token)
    assert manager._leader_assist is None
    tick()
    np.testing.assert_array_equal(arm.call_args.kwargs['vel'], np.zeros(6))
    normal = manager.teleop_acquire(direct=True)
    for seq in range(4):
        motor.pos += .012
        q[2] += .02
        manager.teleop_send(normal, seq, now[0], q, None, 0.)
        np.testing.assert_array_equal(tick(), q)
        np.testing.assert_array_equal(arm.call_args.kwargs['vel'], np.zeros(6))


def test_enhancement_cannot_change_legacy_follow_or_unknown_hardware(hardware):
    manager, arm_mode, gripper_mode = hardware
    with pytest.raises(RuntimeError, match='RS MIT follower'):
        manager.teleop_acquire(enhanced=True)
    with patch.object(manager._robot, '_all_joints', []), pytest.raises(RuntimeError, match='RS MIT follower'):
        manager.teleop_acquire(direct=True, enhanced=True)
    assert not manager.teleop_owned
    arm_mode.assert_not_called()
    gripper_mode.assert_not_called()


@pytest.mark.parametrize('send_middle', [True, False])
def test_direct_j3_receives_two_successive_samples_before_a_sender_tick(sender, send_middle):
    """Recorded positions. Both 5.8° and 4.5° changes were valid at the UART."""
    manager, now, tick, arm, _ = sender
    poses = np.deg2rad([
        [-18.4, 35.2, 43.8, -1.7, -11.4, 0.6],
        [-18.4, 32.8, 38.0,  3.4, -11.8, -0.4],
        [-18.4, 30.9, 33.5,  7.8, -12.0, -1.4],
    ])
    manager._cached_arm_position[:] = poses[0]
    token = manager.teleop_acquire(direct=True)
    for seq, pose in enumerate(poses):
        now[0] = 10. + seq * .010
        manager.teleop_send(token, seq, now[0] - .005, pose, None, 0.)
        assert manager.teleop_watchdog() == ''
        if seq != 1 or send_middle:
            np.testing.assert_array_equal(tick(.001), pose)
    assert manager.teleop_owned
    manager.teleop_heartbeat(token)
    np.testing.assert_array_equal(tick(), poses[-1])
    np.testing.assert_array_equal(arm.call_args.kwargs['vel'], np.zeros(6))
    assert not np.any(manager._mit_stream_velocity)
    manager.teleop_stop(token)


@pytest.mark.parametrize('recheck', [None, 1.7, 5.2])
def test_direct_j4_crossing_does_not_end_the_session_on_a_valid_input(sender, recheck):
    """The two sides of the original J4 crossing are 11.4° apart."""
    manager, now, tick, _, _ = sender
    manager._cached_arm_position[3] = np.deg2rad(-6.3)
    token = manager.teleop_acquire(direct=True)
    target = np.zeros(6)
    for seq, angle in enumerate([-6.3, -6.3 if recheck is None else recheck, 5.1]):
        target[3] = np.deg2rad(angle)
        manager.teleop_send(token, seq, now[0], target, None, 0.)
        sent = tick()
        assert manager.teleop_owned
        np.testing.assert_array_equal(sent, target)
    manager.teleop_stop(token)


@pytest.mark.parametrize('start,goal,actual', [(35.1, 37.7, 11.9), (66.1, 67.4, 41.6)])
def test_direct_follower_lag_is_not_a_leader_jump(sender, start, goal, actual):
    """Both recorded J3 stops had a normal 1–3° input step and a 25.8° lag."""
    manager, now, tick, arm, _ = sender
    q = np.zeros(6)
    q[2] = np.deg2rad(start)
    manager._cached_arm_position[:] = q
    token = manager.teleop_acquire(direct=True)
    manager._cached_arm_position[2] = np.deg2rad(actual)
    motor = manager._robot._motor_map['joint3'].get_state.return_value
    motor.pos = np.deg2rad(actual)
    q[2] = np.deg2rad(goal)
    for seq in range(20):
        manager._feedback_refreshed_at = now[0]
        manager.teleop_send(token, seq, now[0], q, None, 0.)
        np.testing.assert_array_equal(tick(), q)
        assert manager.teleop_owned and manager.teleop_watchdog() == ''
        assert (arm.call_args.kwargs['vel'] == 0).all()
        motor.pos += .002
    assert manager.get_joint_state(request_feedback=False)[0][2] == pytest.approx(motor.pos - .002)
    manager.teleop_pause(token)
    assert manager._endpos_ctrl._q_target[2] == pytest.approx(motor.pos - .002)
    assert manager._direct_feedback is None


@pytest.mark.parametrize('bad', ['missing', 'motor_id', 'nonfinite', 'error'])
def test_direct_feedback_is_passive_and_holds_last_complete_pose_on_motor_error(sender, bad):
    manager, now, tick, _, _ = sender
    token = manager.teleop_acquire(direct=True)
    previous_poll = manager._feedback_refreshed_at
    motors = manager._robot._motor_map
    motors['joint3'].get_state.return_value.pos = .08
    motors['gripper'].get_state.return_value.pos = .4
    with patch.object(manager, '_robot_get_state', side_effect=AssertionError('no active polling')):
        manager.teleop_send(token, 1, now[0], [.05] + [0] * 5, .2, 0.)
        tick()
        assert manager.teleop_owned
        assert manager._feedback_refreshed_at == previous_poll
        assert manager.get_gripper_state(False)[0] == .4
        motors['joint3'].get_state.return_value.pos = .12
        query = motors['joint5'].get_state
        if bad == 'missing':
            query.return_value = None
        elif bad == 'motor_id':
            query.return_value.can_id = 2
        elif bad == 'nonfinite':
            query.return_value.pos = np.nan
        else:
            query.side_effect = RuntimeError('disconnected')
        assert tick()[2] == .08
    assert not manager.teleop_owned
    assert 'feedback unavailable' in manager._teleop_lease.reason
    assert manager._endpos_ctrl._gripper_target == .4
    assert manager._direct_feedback is None
