"""ROS-independent mapping and watchdog for the Wiki Arm102 / RS pairing."""
from __future__ import annotations

import math
import secrets
import time

JOINT_NAMES = tuple(f"joint{i}" for i in range(1, 7))
WIKI_DIRECTIONS = (1, 1, -1, -1, -1, 1)
DEFAULT_LIMITS = ((-2.8, 2.8), (0, 3.14), (0, 3.14),
                  (-1.57, 1.57), (-1.57, 1.57), (-3.14, 3.14))
LEADER_RANGES = ((-150, 150), (-1, 170), (-200, 1),
                 (-80, 90), (-90, 90), (-130, 130), (0, 270))
SAMPLE_MAX_AGE_S = 1.0
SAMPLE_CLOCK_SKEW_S = 0.1
# Direct mode has no reference ramp to absorb a delayed UART update. At
# 100 Hz, allow ten missing reads before ending the session, and never feed
# a backlog older than three periods to the motors.
DIRECT_SAMPLE_TIMEOUT_S = 0.100
DIRECT_FRAME_MAX_AGE_S = 0.030
DIRECT_FEEDBACK_TIMEOUT_S = 0.200
MAX_LEADER_JUMP_DEG = 25.0
MAX_ALIGNMENT_ERROR_RAD = 0.15


def validate_follow_speed(speed, maximum, *, direct):
    # An omitted ROS float defaults to zero. Only the explicit direct modes
    # may request that sentinel, never a legacy start request.
    if direct:
        if speed != 0.0:
            raise ValueError("direct follow requires speed=0")
    elif not math.isfinite(speed) or not 0.05 <= speed <= maximum:
        raise ValueError(f"leader speed must be 0.05..{maximum:g} rad/s")


def finite_vector(values, size):
    result = [float(v) for v in values]
    if len(result) != size or not all(math.isfinite(v) for v in result):
        raise ValueError(f"expected {size} finite values")
    return result


class LeaderSampler:
    """Separate lost replies from MotorBridge 0.0.4's per-axis zero filter."""

    # The SDK confirms angles within ±0.2° every 30 replies, even at rest.
    # In between it returns the last confirmed angle with reliable=False.
    ZERO_EPS_DEG = 0.2
    ZERO_CONFIRM_SAMPLES = 30

    def __init__(self, bus):
        self.bus = bus
        # Without this, a missing packet and a received but filtered angle
        # are indistinguishable. With it, a single missing ID raises before
        # sync_monitor can return cached telemetry for that ID.
        bus.set_loss_threshold(1)
        self.confirmed = [None] * 7
        self.held = [0] * 7
        self.approaching_zero = [False] * 7

    def _accept(self, servo_id, sample):
        if sample is None:
            raise RuntimeError(f"leader servo {servo_id}: missing sample")
        angle = float(sample.angle_deg)
        if not math.isfinite(angle):
            raise ValueError(f"leader servo {servo_id}: invalid angle")
        previous = self.confirmed[servo_id]
        if sample.reliable:
            self.approaching_zero[servo_id] = (
                previous is not None and previous * angle > 0
                and self.ZERO_EPS_DEG < abs(angle) < abs(previous)
            )
            self.confirmed[servo_id] = angle
            self.held[servo_id] = 0
        else:
            self.held[servo_id] += 1
            # Count every reply, including a recheck. Never invent an initial
            # zero or trust a change the SDK hasn't confirmed.
            if angle != previous or self.held[servo_id] >= self.ZERO_CONFIRM_SAMPLES:
                raise RuntimeError(f"leader servo {servo_id}: unconfirmed angle")
        return angle

    def read(self):
        monitors = self.bus.sync_monitor(list(range(7)))
        angles = [self._accept(i, monitors.get(i)) for i in range(7)]
        # At a fast crossing one filtered zero can combine two normal steps
        # into a single jump. Recheck only those moving arm axes once, in one
        # request. Keep the original batch timestamp and all jump checks.
        recheck = [i for i in range(6) if self.held[i] == 1 and self.approaching_zero[i]]
        if recheck:
            fresh = self.bus.sync_monitor(recheck)
            for i in recheck:
                angles[i] = self._accept(i, fresh.get(i))
        return angles


def unwrap_angles(values):
    values = finite_vector(values, 7)
    result = []
    for value, (lo, hi) in zip(values, LEADER_RANGES):
        center = (lo + hi) / 2
        result.append(value - round((value - center) / 360) * 360)
    return result


class LeaderMapping:
    def __init__(self, leader, follower, gripper, *, absolute=False,
                 limits=DEFAULT_LIMITS, directions=WIKI_DIRECTIONS,
                 gripper_close=0.0, gripper_open=5.0):
        self.leader = unwrap_angles(leader)
        self.follower = finite_vector(follower, 6)
        self.gripper = float(gripper)
        self.absolute = absolute
        self.directions = finite_vector(directions, 6)
        if not all(abs(d) == 1 for d in self.directions):
            raise ValueError("leader directions must be +1 or -1")
        self.limits = [finite_vector(pair, 2) for pair in limits]
        if len(self.limits) != 6 or any(lo >= hi for lo, hi in self.limits):
            raise ValueError("invalid follower joint limits")
        self.close, self.open = finite_vector([gripper_close, gripper_open], 2)
        if self.close >= self.open or not math.isfinite(self.gripper):
            raise ValueError("invalid gripper limits or feedback")
        self.previous = self.leader[:]

    def map(self, angles):
        values = unwrap_angles(angles)
        # Detect a reset, a turn discontinuity or an implausible per-frame step.
        if any(abs(a - b) > MAX_LEADER_JUMP_DEG for a, b in zip(values, self.previous)):
            raise ValueError("leader angle jumped >25 degrees; recheck zero and reconnect")
        self.previous = values[:]
        targets = []
        for i, (value, direction, (lo, hi)) in enumerate(zip(values, self.directions, self.limits)):
            delta = value if self.absolute else value - self.leader[i]
            target = math.radians(delta) * direction
            if not self.absolute:
                target += self.follower[i]
            targets.append(max(lo, min(hi, target)))
        grip = math.radians(values[6] * 6) if self.absolute else (
            self.gripper + math.radians((values[6] - self.leader[6]) * 6))
        return targets, max(self.close, min(self.open, grip))


class TeleopLease:
    """Call under the host's command lock; never refresh with cached frames."""
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.session_id = ""
        self.paused = False
        self.direct = False
        self.last_sample = 0.0
        self.last_heartbeat = 0.0
        self.last_seq = -1
        self.reason = ""

    def acquire(self, *, direct=False):
        if self.session_id:
            raise RuntimeError("leader control is already owned by another session")
        self.session_id = secrets.token_hex(16)
        self.direct = direct
        self.last_sample = self.last_heartbeat = self.clock()
        self.last_seq = -1
        self.paused = False
        self.reason = ""
        return self.session_id

    def require(self, session_id):
        if not self.session_id or session_id != self.session_id:
            raise RuntimeError("leader session expired or belongs to another page")

    def heartbeat(self, session_id):
        self.require(session_id)
        self.last_heartbeat = self.clock()

    def sample(self, session_id, seq, sampled_at):
        self.require(session_id)
        now = self.clock()
        if self.paused:
            raise RuntimeError("leader session is paused")
        age = now - sampled_at
        if self.direct and (not 0 <= age < DIRECT_FRAME_MAX_AGE_S or
                            (self.last_seq >= 0 and sampled_at <= self.last_sample)):
            raise RuntimeError("stale or out-of-order direct leader sample")
        if seq <= self.last_seq or not -SAMPLE_CLOCK_SKEW_S <= age < SAMPLE_MAX_AGE_S:
            raise RuntimeError("stale or out-of-order leader sample")
        self.last_seq = seq
        self.last_sample = sampled_at

    def expired(self):
        if not self.session_id:
            return ""
        now = self.clock()
        if now - self.last_heartbeat > 3.0:
            return "browser heartbeat timed out"
        timeout = DIRECT_SAMPLE_TIMEOUT_S if self.direct else SAMPLE_MAX_AGE_S
        if not self.paused and now - self.last_sample >= timeout:
            return "leader sample timed out"
        return ""

    def release(self, reason="stopped"):
        self.session_id = ""
        self.paused = False
        self.direct = False
        self.reason = reason
