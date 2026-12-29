"""One supervised RS chat move, independent of MCP and ordinary trajectory clients."""
from __future__ import annotations

import secrets
import threading
import time

import numpy as np
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from std_msgs.msg import String

from .leader_policy import JOINT_NAMES
from .trajectory_profiles import retime_cubic_hermite, timed_references


def prepare(trajectory, hardware):
    """Accept one arm path, one J7 move, or a preset that includes J7.

    Positions are motor radians. Scale J7 while retiming so the common
    monotone cubic profiler respects 0.25 rad/s for J1–6 and 1 rad/s for J7.
    """
    names = tuple(trajectory.joint_names)
    if names not in (JOINT_NAMES, JOINT_NAMES + ("gripper",), ("gripper",)):
        raise ValueError("axes")
    if tuple(hardware.joint_names) != JOINT_NAMES or not 2 <= len(trajectory.points) <= 129:
        raise ValueError("path")
    axes = [6] if names == ("gripper",) else list(range(len(names)))
    if 6 in axes and (not hardware.has_gripper or hardware.gripper_close_position != 0.
                      or hardware.gripper_open_position != 5.):
        raise ValueError("gripper")
    limits = np.array([*hardware.teleop_limits, (0., 5.)])[axes]
    targets = np.array([point.positions for point in trajectory.points], dtype=float)
    requested = [p.time_from_start.sec + 1e-9*p.time_from_start.nanosec for p in trajectory.points]
    if (targets.shape != (len(requested), len(axes)) or not np.isfinite(targets).all()
            or np.any(targets < limits[:, 0]) or np.any(targets > limits[:, 1])
            or requested[0] != 0. or np.any(np.diff(requested) <= 0) or requested[-1] > 90):
        raise ValueError("limits")
    if len(targets) > 2 and (6 in axes or np.max(np.abs(np.diff(targets, axis=0))) > .12):
        raise ValueError("discontinuity")
    scale = np.array([1.]*6 + [4.])[axes]
    times, velocities = retime_cubic_hermite(targets / scale, requested, velocity_limit=.25)
    if times[-1] > 90:
        raise ValueError("duration")
    return axes, targets, times, np.asarray(velocities) * scale


class AssistantMotion:
    """Require a live round trip to the page that sent this exact action.

    A disconnected rosbridge can leave a ROS action running. Each feedback
    challenge expires on the controller's monotonic clock, even if a response
    was queued. No challenge is shared between goals or retained after stop.
    """
    def __init__(self, node, hardware, namespace):
        self.node = node
        self.hw = hardware
        self._owner = threading.Lock()
        self._lock = threading.Lock()
        self._pending = None
        self._last = None
        self._echo = node.create_subscription(
            String, f"/{namespace}/assistant/heartbeat", self.echo, 1,
            callback_group=node.reentrant_group,
        )
        self._server = ActionServer(
            node, FollowJointTrajectory, f"/{namespace}/assistant/follow_joint_trajectory",
            execute_callback=self.execute, goal_callback=self.accept,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=node.reentrant_group,
        )

    def accept(self, request):
        if (self._owner.locked() or not self.hw.enabled or self.hw.teleop_owned
                or self.hw.state_machine not in ("IDLE", "LOWLEVEL_STREAMING")
                or not 2 <= len(request.trajectory.points) <= 129):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def echo(self, msg):
        with self._lock:
            if self._pending and msg.data == self._pending[0]:
                self._last = self._pending[1]
                self._pending = None

    def _check(self, goal, elapsed=0.):
        if goal.is_cancel_requested:
            raise RuntimeError("cancelled")
        now = time.monotonic()
        with self._lock:
            if self._last is not None and now - self._last > .5:
                raise RuntimeError("heartbeat")
            ready = self._last is not None
            if now < self._next:
                return ready
            self._next = now + .08
            if self._pending is None or (not ready and now - self._pending[1] > .25):
                self._pending = (secrets.token_hex(12), now)
            token = self._pending[0]
        feedback = FollowJointTrajectory.Feedback()
        feedback.header.frame_id = token
        feedback.header.stamp = self.node.get_clock().now().to_msg()
        feedback.actual.time_from_start.sec, feedback.actual.time_from_start.nanosec = divmod(
            round(elapsed * 1e9), 1_000_000_000)
        goal.publish_feedback(feedback)
        return ready

    def _run(self, goal, axes, targets, times, velocities):
        self._next = 0.
        deadline = time.monotonic() + 2.
        while not self._check(goal):
            if time.monotonic() >= deadline:
                raise RuntimeError("heartbeat")
            time.sleep(.01)
        self.hw.assistant_begin(axes, targets[0])
        success = False
        try:
            self.node.publish_arm_status(read_hardware=False)
            for elapsed, target, speed in timed_references(targets, times, velocities, period=.01):
                self._check(goal, elapsed)
                self.hw.assistant_step(axes, target, speed)
            deadline = time.monotonic() + 2.
            tolerance = np.array([.012]*6 + [.075])[axes]
            rest = np.array([.10]*6 + [.16])[axes]
            settled = None
            while time.monotonic() < deadline:
                self._check(goal, times[-1])
                q, v = self.hw.assistant_step(axes, targets[-1], velocities[-1])
                if np.all(np.abs(targets[-1] - q) <= tolerance) and np.all(np.abs(v) <= rest):
                    if settled is None:
                        settled = time.monotonic()
                    if time.monotonic() - settled >= .15:
                        success = True
                        return
                else:
                    settled = None
                time.sleep(.02)
            raise RuntimeError("unsettled")
        finally:
            self.hw.assistant_finish(axes, success)
            self.node.publish_arm_status(read_hardware=False)

    def execute(self, goal):
        result = FollowJointTrajectory.Result()
        result.error_code = result.INVALID_GOAL
        if not self._owner.acquire(blocking=False):
            goal.abort()
            result.error_string = "busy"
            return result
        try:
            path = prepare(goal.request.trajectory, self.hw)
            result.error_code = result.PATH_TOLERANCE_VIOLATED
            self._run(goal, *path)
            result.error_code = result.SUCCESSFUL
            goal.succeed()
        except Exception as exc:
            result.error_string = str(exc)
            if goal.is_cancel_requested:
                goal.canceled()
            else:
                goal.abort()
        finally:
            with self._lock:
                self._pending = self._last = None
            self._owner.release()
        return result
