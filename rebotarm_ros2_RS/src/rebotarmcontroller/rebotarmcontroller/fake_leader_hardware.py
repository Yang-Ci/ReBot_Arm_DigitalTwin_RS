"""The same leader lifecycle/watchdog against FakeRsDriver, without CAN."""
from __future__ import annotations

import math
import time

from .leader_policy import DEFAULT_LIMITS, TeleopLease, finite_vector, validate_follow_speed


class FakeLeaderHardware:
    teleop_speed_max = 1.0

    def __init__(self, node):
        self.node = node
        self._cmd_lock = node._leader_lock
        self._teleop_lease = TeleopLease()
        self.teleop_limits = DEFAULT_LIMITS
        configured_speed = float(getattr(node, "max_joint_speed", 1.0))
        # The fake driver uses zero to disable its general joint speed limit.
        # Keep a finite ceiling for the optional limited mode in that case.
        self.teleop_speed_max = (1.0 if configured_speed <= 0.0
                                 else max(0.05, min(1.0, configured_speed)))
        self.gripper_close_position = 0.0
        self.gripper_open_position = node.gripper_open_position
        self.has_gripper = True
        self._previous_speeds = None

    @property
    def teleop_owned(self):
        return bool(self._teleop_lease.session_id)

    def get_joint_state(self, request_feedback=False):
        return list(self.node.positions), list(self.node.velocities), [0] * 6

    def get_gripper_state(self, request_feedback=False):
        return self.node.gripper_position, self.node.gripper_velocity, 0, 0

    def teleop_acquire(self, *, direct=False, enhanced=False):
        with self._cmd_lock:
            if enhanced:
                raise RuntimeError("enhanced follow requires an RS MIT follower")
            if self.teleop_owned or not self.node.enabled or self.node.state_machine != "IDLE":
                raise RuntimeError("fake follower is disabled or busy")
            self._hold()
            self._previous_speeds = (getattr(self.node, "max_joint_speed", 1.0),
                                     getattr(self.node, "max_gripper_speed", 5.0))
            return self._teleop_lease.acquire(direct=direct)

    def teleop_heartbeat(self, session):
        with self._cmd_lock:
            self.teleop_watchdog()
            self._teleop_lease.heartbeat(session)

    def teleop_send(self, session, seq, sampled_at, targets, gripper, speed):
        with self._cmd_lock:
            self.teleop_watchdog()
            targets = finite_vector(targets, 6)
            if any(not lo <= value <= hi for value, (lo, hi) in zip(targets, self.teleop_limits)):
                raise ValueError("target out of limits")
            direct = self._teleop_lease.direct
            validate_follow_speed(speed, self.teleop_speed_max, direct=direct)
            if gripper is not None and (not math.isfinite(gripper) or not 0 <= gripper <= self.gripper_open_position):
                raise ValueError("invalid gripper target")
            self._teleop_lease.sample(session, seq, sampled_at)
            self.node.targets = list(targets)
            # The fake driver's zero means direct positions. Only an
            # explicitly acquired direct lease can reach that value.
            self.node.max_joint_speed = speed
            if gripper is not None:
                self.node.gripper_target = gripper
                self.node.max_gripper_speed = 3.0 if direct else min(speed * 6, 3.0)
            self.node.state_machine = "LOWLEVEL_STREAMING"

    def _hold(self):
        self.node.targets = list(self.node.positions)
        self.node.gripper_target = self.node.gripper_position
        self.node.state_machine = "IDLE"

    def _release(self, reason):
        self._hold()
        if self._previous_speeds is not None:
            self.node.max_joint_speed, self.node.max_gripper_speed = self._previous_speeds
            self._previous_speeds = None
        self._teleop_lease.release(reason)

    def teleop_pause(self, session):
        with self._cmd_lock:
            self.teleop_watchdog()
            self._teleop_lease.require(session)
            self._hold()
            self._teleop_lease.paused = True

    def teleop_resume(self, session):
        with self._cmd_lock:
            self.teleop_watchdog()
            self._teleop_lease.require(session)
            self._teleop_lease.paused = False
            self._teleop_lease.last_sample = time.monotonic()
            self._teleop_lease.last_seq = -1

    def teleop_stop(self, session, reason="stopped"):
        with self._cmd_lock:
            self._teleop_lease.require(session)
            self._release(reason)

    def teleop_watchdog(self):
        with self._cmd_lock:
            reason = self._teleop_lease.expired()
            if reason:
                self._release(reason)
            return reason
