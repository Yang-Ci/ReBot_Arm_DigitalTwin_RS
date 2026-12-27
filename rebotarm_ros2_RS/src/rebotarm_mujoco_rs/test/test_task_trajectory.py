from threading import Event, RLock
from types import SimpleNamespace
from unittest.mock import Mock, patch

from builtin_interfaces.msg import Time
import numpy as np

from rebotarmcontroller import trajectory_profiles
from rebotarm_mujoco_rs.task_server import RsTaskServer


def test_one_second_recording_keeps_its_clock_and_unrequested_axes(monkeypatch):
    clock = SimpleNamespace(now=0.0)
    clock.monotonic = lambda: clock.now
    clock.sleep = lambda seconds: setattr(clock, "now", clock.now + seconds)
    monkeypatch.setattr(trajectory_profiles, "time", clock)
    sent = []
    server = SimpleNamespace(
        _current_positions=lambda: np.array([0.0, 1, 1, 0, 0, 0]),
        kinematics=SimpleNamespace(lower=np.full(6, -2), upper=np.full(6, 2)),
        max_joint_speed=1.0, command_hz=60.0, _state_lock=RLock(),
        _publish_targets=lambda q: sent.append(q.copy()),
    )
    points = [
        SimpleNamespace(
            positions=[i * 0.01],
            time_from_start=SimpleNamespace(sec=i // 30, nanosec=round(i % 30 * 1e9 / 30)),
        )
        for i in range(31)
    ]
    path, times = RsTaskServer._expand_trajectory(server, ["joint1"], points)
    goal = SimpleNamespace(is_cancel_requested=False)
    assert RsTaskServer._run_path(server, path, times, goal_handle=goal)
    assert abs(clock.now - 1.0) < 1e-9
    assert len(sent) == 61
    np.testing.assert_allclose(sent[-1], [0.3, 1, 1, 0, 0, 0])
    np.testing.assert_allclose(np.asarray(sent)[:, 1:3], 1)
    assert np.max(np.abs(np.diff(sent, axis=0))) <= 1.0 / 60


def test_new_recording_replay_does_not_reactivate_the_previous_thread():
    samples = [
        dict(t=t, **{f"joint{i}": t for i in range(1, 7)}) for t in (0.0, 1.0)
    ]
    server = SimpleNamespace(
        _record_samples=samples, _state_lock=RLock(), _record_cancel=Event(),
        _current_positions=lambda: np.zeros(6), _run_path=RsTaskServer._run_path,
    )
    with patch("rebotarm_mujoco_rs.task_server.threading.Thread") as thread:
        assert RsTaskServer._record_replay(server, None, SimpleNamespace()).success
        previous = thread.call_args.kwargs["kwargs"]["cancel"]
        assert RsTaskServer._record_replay(server, None, SimpleNamespace()).success
        current = thread.call_args.kwargs["kwargs"]["cancel"]
        assert previous.is_set()
        assert not current.is_set()
        RsTaskServer._record_clear(server, None, SimpleNamespace())
        assert current.is_set()


def test_feedback_reports_driver_measurements_in_requested_order():
    actual = np.array([0.2, 0.8, 0.5, 0, 0, 0])
    server = SimpleNamespace(
        _state_lock=RLock(), _current_q=actual.copy(), _current_positions=lambda: actual.copy(),
        command_hz=60, max_joint_speed=1.0, _publish_targets=Mock(), get_clock=Mock(),
    )
    server.get_clock.return_value.now.return_value.to_msg.return_value = Time()
    goal = Mock(is_cancel_requested=False)
    assert RsTaskServer._run_path(
        server, [np.zeros(6)], [0.0], goal_handle=goal, joint_names=["joint3", "joint1"]
    )
    feedback = goal.publish_feedback.call_args.args[0]
    assert list(feedback.joint_names) == ["joint3", "joint1"]
    np.testing.assert_allclose(feedback.actual.positions, [0.5, 0.2])
    np.testing.assert_allclose(feedback.error.positions, [-0.5, -0.2])
    np.testing.assert_allclose(server._current_q, actual)


def test_slider_maps_six_joints_and_a_separate_gripper():
    from rebotarm_mujoco_rs import joint_slider_gui as gui

    assert [spec.name for spec in gui._ARM_SLIDERS] == [f"joint{i}" for i in range(1, 7)]
    assert gui._GRIPPER_SLIDER.name == "gripper_joint1"
    assert len(gui.SLIDERS) == 7
    server = SimpleNamespace(gripper_open_position=5.0)
    assert gui.JointSliderGui._visual_to_raw_gripper(server, gui._GRIPPER_SLIDER.upper / 2) == 2.5
