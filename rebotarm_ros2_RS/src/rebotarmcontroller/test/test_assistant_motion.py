"""Test the supervised action and real reference buffers with no CAN or ROS graph."""
from types import SimpleNamespace
from unittest.mock import Mock, patch

from builtin_interfaces.msg import Time
from control_msgs.action import FollowJointTrajectory
import numpy as np
import pytest
from rclpy.action import GoalResponse
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

from rebotarmcontroller import assistant_motion, hardware_manager, trajectory_profiles
from rebotarmcontroller.assistant_motion import AssistantMotion, prepare
from rebotarmcontroller.hardware_config import resolve_hardware_config
from rebotarmcontroller.hardware_manager import HardwareManager
from rebotarmcontroller.leader_policy import JOINT_NAMES
from rebotarmcontroller.trajectory_profiles import maximum_cubic_hermite_speed


def request(names, *points):
    goal = Mock(is_cancel_requested=False, request=FollowJointTrajectory.Goal())
    path = goal.request.trajectory
    path.joint_names = list(names)
    for i, values in enumerate(points):
        point = JointTrajectoryPoint(positions=list(map(float, values)))
        point.time_from_start.nanosec = i * 100_000_000
        path.points.append(point)
    return goal


@pytest.fixture
def rig(monkeypatch):
    resolve_hardware_config(None, "rs", "can0")
    from reBotArm_control_py.actuator import RebotArm
    with patch.object(RebotArm, "connect", side_effect=AssertionError("no CAN")), \
            patch.object(RebotArm, "_setup_motors", side_effect=AssertionError("no motor IO")):
        hw = HardwareManager(model="rs", channel="can0")
    hw._enabled = hw._control_output_enabled = True
    hw._robot._ctrl_thread = Mock()
    hw._robot._ctrl_thread.is_alive.return_value = True
    hw._feedback_refreshed_at = 10.
    hw._cached_gripper_position = hw._endpos_ctrl._gripper_target = 2.
    hw._cached_arm_position[:] = [0., .7, 1., -.6, 0., 0.]
    hw._endpos_ctrl._q_target[:] = hw._cached_arm_position
    def state(i, name):
        pos, vel = (hw._cached_arm_position[i], hw._cached_arm_velocity[i]) if i < 6 else (
            hw._cached_gripper_position, hw._cached_gripper_velocity)
        return SimpleNamespace(pos=pos, vel=vel, torq=0., can_id=hw._direct_motor_ids[name], status_code=0)

    for i, name in enumerate([*hw.joint_names, hw._gripper_name]):
        hw._robot._motor_map[name] = SimpleNamespace(get_state=lambda i=i, name=name: state(i, name))
    node = Mock()
    node.get_clock().now().to_msg.return_value = Time()
    with patch.object(assistant_motion, "ActionServer"):
        server = AssistantMotion(node, hw, "offline")
    data = SimpleNamespace(now=10., hw=hw, server=server, reply=True, refresh=True, follow=True, writes=[], pulses=[])
    clock = SimpleNamespace(monotonic=lambda: data.now)
    for module in (hardware_manager, assistant_motion, trajectory_profiles):
        monkeypatch.setattr(module, "time", clock)

    def step(seconds):
        data.now += seconds
        if not data.refresh:
            return
        hw._feedback_refreshed_at = data.now
        if data.follow and hw._assistant_axes is not None:
            hw._cached_arm_position[:] = hw._endpos_ctrl._q_target
            if hw._mit_gripper_target is not None:
                hw._cached_gripper_position = hw._endpos_ctrl._gripper_target = hw._mit_gripper_target

    def pulse(feedback):
        data.pulses.append(feedback.header.frame_id)
        if data.reply:
            server.echo(String(data=feedback.header.frame_id))

    clock.sleep = step
    data.start = hw._cached_arm_position.tolist()
    data.goal = request(JOINT_NAMES, data.start, [.16, *data.start[1:]])
    data.goal.publish_feedback.side_effect = pulse
    original = hw.assistant_step

    def record(axes, q, v):
        result = original(axes, q, v)
        data.writes.append((data.now, q.copy(), v.copy()))
        return result

    hw.assistant_step = record
    data.pulse = pulse
    return data


@pytest.mark.parametrize("kind", ["arm", "gripper", "preset"])
def test_guarded_motion_and_independent_channel_selection(rig, kind):
    if kind == "gripper":
        rig.goal = request(["gripper"], [2.], [1.5])
    elif kind == "preset":
        rig.goal = request([*JOINT_NAMES, "gripper"], rig.start + [2.], [.15, *rig.start[1:], 2.5])
    rig.goal.publish_feedback.side_effect = rig.pulse
    assert rig.server.accept(rig.goal.request) == GoalResponse.ACCEPT
    result = rig.server.execute(rig.goal)
    assert result.error_code == result.SUCCESSFUL, result.error_string
    rig.goal.succeed.assert_called_once()
    assert rig.hw.state_machine == "IDLE" and rig.hw._assistant_axes is None
    assert len(rig.pulses) >= 3 and len(set(rig.pulses)) == len(rig.pulses)
    assert rig.writes and rig.writes[0][0] > 10.
    if kind != "arm":
        assert max(abs(v[-1]) for _, q, v in rig.writes) <= 1.00001
        assert rig.hw._mit_gripper_target == (1.5 if kind == "gripper" else 2.5)
    else:
        assert rig.hw._mit_gripper_target is None
    if kind != "gripper":
        assert max(abs(v[0]) for _, q, v in rig.writes) <= .25001
        assert rig.hw._endpos_ctrl._q_target[0] == (.16 if kind == "arm" else .15)
    else:
        np.testing.assert_equal(rig.hw._endpos_ctrl._q_target, rig.start)


@pytest.mark.parametrize("bad", ["arm", "gripper", "nan", "order", "timestamps", "jump", "unknown"])
def test_reject_before_acquisition(rig, bad):
    trajectory = rig.goal.request.trajectory
    if bad == "arm":
        trajectory.points[1].positions[1] = -.01
    elif bad == "gripper":
        rig.goal = request(["gripper"], [2.], [5.01])
    elif bad == "nan":
        trajectory.points[1].positions[3] = float("nan")
    elif bad == "order":
        trajectory.joint_names = list(reversed(JOINT_NAMES))
    elif bad == "timestamps":
        trajectory.points[1].time_from_start.nanosec = 0
    elif bad == "jump":
        rig.goal = request(JOINT_NAMES, rig.start, [.3, *rig.start[1:]], rig.start)
    else:
        rig.goal = request(["joint4"], [0], [1])
    result = rig.server.execute(rig.goal)
    assert result.error_code == result.INVALID_GOAL
    assert not rig.pulses and not rig.writes
    rig.goal.abort.assert_called_once()


def test_unacknowledged_or_old_challenge_cannot_start(rig):
    rig.reply = False
    result = rig.server.execute(rig.goal)
    assert result.error_string == "heartbeat" and not rig.writes
    old = rig.pulses[-1]
    rig.goal.publish_feedback.side_effect = lambda _: rig.server.echo(String(data=old))
    assert rig.server.execute(rig.goal).error_string == "heartbeat"
    assert not rig.writes and rig.hw.state_machine == "IDLE"


@pytest.mark.parametrize("fault", ["moved", "disabled", "gravity", "fault", "busy", "leader", "velocity"])
def test_checks_real_state_again_after_ack(rig, fault):
    def ack(feedback):
        rig.pulse(feedback)
        if fault == "moved":
            rig.hw._cached_arm_position[0] = .05
        elif fault == "disabled":
            rig.hw._enabled = False
        elif fault == "gravity":
            rig.hw._gravity_comp_active = True
        elif fault == "fault":
            rig.hw._error_codes = ["fault"]
        elif fault == "busy":
            rig.hw.set_state_machine("TRAJ_RUNNING")
        elif fault == "leader":
            rig.hw._teleop_lease.acquire()
        elif fault == "velocity":
            rig.hw._cached_arm_velocity[0] = .25

    rig.goal.publish_feedback.side_effect = ack
    # Refuse ownership without holding over the current owner's command.
    before = rig.hw._endpos_ctrl._q_target.copy()
    result = rig.server.execute(rig.goal)
    assert result.error_code < 0 and not rig.writes
    np.testing.assert_equal(rig.hw._endpos_ctrl._q_target, before)
    assert rig.hw.state_machine == ("TRAJ_RUNNING" if fault == "busy" else "IDLE")


@pytest.mark.parametrize("failure", ["heartbeat", "stale", "tracking", "cancelled", "preempted"])
def test_interruptions_do_not_run_to_the_endpoint(rig, failure):
    rig.goal = request([*JOINT_NAMES, "gripper"], rig.start + [2.], [.5, *rig.start[1:], 4.5])

    def interrupt(feedback):
        rig.pulse(feedback)
        if rig.now - 10. < .2:
            return
        if failure == "heartbeat":
            rig.reply = False
        elif failure == "stale":
            rig.refresh = False
        elif failure == "tracking":
            rig.follow = False
        elif failure == "cancelled":
            rig.goal.is_cancel_requested = True
        elif failure == "preempted":
            rig.hw.set_state_machine("SAFE_HOMING")

    rig.goal.publish_feedback.side_effect = interrupt
    result = rig.server.execute(rig.goal)
    assert result.error_string == failure
    assert rig.writes and rig.writes[-1][1][0] < .5
    if failure != "preempted":
        assert rig.hw.state_machine == "IDLE"
        assert rig.hw._mit_gripper_target is None
        assert not rig.hw._endpos_ctrl._qd_target.any()
        np.testing.assert_equal(rig.hw._endpos_ctrl._q_target, rig.hw._cached_arm_position)
    else:
        assert rig.hw.state_machine == "SAFE_HOMING"
    if failure == "cancelled":
        rig.goal.canceled.assert_called_once()
    else:
        rig.goal.abort.assert_called_once()


def test_trajectory_retiming_respects_joint_speed(rig):
    path = request(JOINT_NAMES, rig.start, [.1, *rig.start[1:]], [.17, *rig.start[1:]])
    _, targets, times, speeds = prepare(path.request.trajectory, rig.hw)
    assert maximum_cubic_hermite_speed(targets, times, speeds) <= .250001


def test_no_duplicate_goals_or_concurrent_gripper_streams(rig):
    def check_other(feedback):
        rig.pulse(feedback)
        assert rig.server.accept(rig.goal.request) == GoalResponse.REJECT
        if rig.writes:
            with pytest.raises(RuntimeError, match='assistant'):
                rig.hw.send_gripper_mit_cmd(1., 1., 0., 0., 0.)
    rig.goal.publish_feedback.side_effect = check_other
    assert rig.server.execute(rig.goal).error_code == 0


@pytest.mark.parametrize("condition", ["no_reply", "id_mismatch", "motor_fault", "gripper_fault",
                                        "arm_stream", "gripper_stream", "active_loop_off"])
def test_missing_or_invalid_motor_reply_and_competing_streams_are_blocked(rig, condition):
    hw = rig.hw
    motor = hw._robot._motor_map[hw._gripper_name if condition == "gripper_fault" else "joint2"]
    state = motor.get_state()
    if condition == "arm_stream":
        hw._mit_stream_target = hw._cached_arm_position + .2
    elif condition == "gripper_stream":
        hw._mit_gripper_target = 4.
    elif condition == "active_loop_off":
        hw._control_output_enabled = False
    else:
        if condition == "no_reply":
            state = None
        elif condition == "id_mismatch":
            state.can_id += 1
        else:
            state.status_code = 1
        motor.get_state = lambda: state
    result = rig.server.execute(rig.goal)
    assert result.error_code < 0 and not hw.assistant_active and not rig.writes


def test_missing_encoder_during_motion_holds_last_verified_pose(rig):
    def drop_feedback(feedback):
        rig.pulse(feedback)
        if rig.writes:
            rig.refresh = False
            rig.hw._cached_arm_position[:] = 0.
            rig.hw._robot._motor_map["joint2"].get_state = lambda: None

    rig.goal.publish_feedback.side_effect = drop_feedback
    result = rig.server.execute(rig.goal)
    assert result.error_code < 0 and not rig.hw.assistant_active
    assert rig.hw._endpos_ctrl._q_target[1] == rig.start[1]
    assert not rig.hw._endpos_ctrl._qd_target.any()
