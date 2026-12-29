"""Exercise the real action callback with simulated motors and a deterministic clock."""
from threading import RLock
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from control_msgs.action import FollowJointTrajectory
from builtin_interfaces.msg import Time

from rebotarmcontroller import ros_actions, trajectory_profiles


@pytest.fixture
def action(monkeypatch):
    clock = Mock()
    clock.now = 0.0
    clock.monotonic = lambda: clock.now
    clock.sleep = lambda seconds: setattr(clock, "now", clock.now + seconds)
    monkeypatch.setattr(ros_actions, "time", clock)
    monkeypatch.setattr(trajectory_profiles, "time", clock)
    server = object.__new__(ros_actions.ArmActions)
    server._node = Mock()
    server._node.get_clock().now().to_msg.return_value = Time()
    hw = server._hardware = Mock(teleop_owned=False, assistant_active=False, state_machine="TRAJ_RUNNING")
    hw.joint_names = ["joint1"]
    hw._cmd_lock = RLock()
    hw.get_joint_positions.return_value = np.zeros(1)
    hw.get_joint_velocities.return_value = np.zeros(1)
    goal = Mock(is_cancel_requested=False)
    point = SimpleNamespace(positions=[0.1], time_from_start=Time(sec=1))
    goal.request.trajectory = SimpleNamespace(
        points=[point], joint_names=hw.joint_names, header=SimpleNamespace(frame_id="")
    )
    return server, hw, goal


def test_feedback_timeout_does_not_claim_success(action):
    server, hw, goal = action
    result = server.execute_follow_joint_trajectory(goal)
    assert result.error_code == FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
    goal.abort.assert_called_once()
    goal.succeed.assert_not_called()
    hw.hold_current_position.assert_called_once()


def test_feedback_reaches_goal_and_final_reference_is_sent_once(action):
    server, hw, goal = action
    hw.update_trajectory_reference.side_effect = lambda q, v: setattr(
        hw.get_joint_positions, "return_value", q.copy()
    )
    result = server.execute_follow_joint_trajectory(goal)
    assert result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
    goal.succeed.assert_called_once()
    refs = hw.update_trajectory_reference.call_args_list
    assert len(refs) == 101
    np.testing.assert_allclose(refs[-1].args, [[0.1], [0.0]])


def test_cancel_before_first_tick_never_sends_a_new_reference(action):
    server, hw, goal = action
    goal.is_cancel_requested = True
    server.execute_follow_joint_trajectory(goal)
    goal.canceled.assert_called_once()
    hw.update_trajectory_reference.assert_not_called()
    hw.hold_current_position.assert_called_once()


def test_failed_acquisition_does_not_reset_another_stream(action):
    server, hw, goal = action
    hw.begin_trajectory_stream.side_effect = RuntimeError("busy")
    server.execute_follow_joint_trajectory(goal)
    goal.abort.assert_called_once()
    hw.hold_current_position.assert_not_called()
    hw.set_state_machine.assert_not_called()


def test_feedback_preserves_teaching_time_across_retiming_and_pause(action):
    server, hw, goal = action
    hw.update_trajectory_reference.side_effect = lambda q, v: setattr(
        hw.get_joint_positions, "return_value", q.copy()
    )
    trajectory = goal.request.trajectory
    trajectory.header.frame_id = "rebotarm_teaching_replay"
    trajectory.points = [
        SimpleNamespace(positions=[1.2], time_from_start=SimpleNamespace(sec=0, nanosec=500000000)),
        SimpleNamespace(positions=[1.2], time_from_start=Time(sec=1)),
    ]
    result = server.execute_follow_joint_trajectory(goal)
    assert result.error_code == FollowJointTrajectory.Result.SUCCESSFUL

    def seconds(stamp):
        return stamp.sec + stamp.nanosec / 1e9

    samples = [c.args[0] for c in goal.publish_feedback.call_args_list]
    for elapsed, source in [(0, 0), (0.75, 0.25), (1.5, 0.5), (2, 1)]:
        sample = samples[round(elapsed * 100)]
        assert seconds(sample.actual.time_from_start) == elapsed
        assert seconds(sample.desired.time_from_start) == source


def test_failed_older_move_does_not_release_or_hold_an_assistant_action(action):
    server, hw, _ = action
    hw.assistant_active = True
    server._hold_after_failure()
    server._release_action_state()
    hw.hold_current_position.assert_not_called()
    hw.set_state_machine.assert_not_called()
