"""Bounded velocity feedforward for the optional RS direct-follow mode."""
from __future__ import annotations

import numpy as np


class LeaderVelocityAssist:
    """Estimate motion on the UART clock, then gate it on measured motor motion.

    The position command always comes from the normal 1:1 mapping. Differencing
    positions on the faster motor clock would alternate zero and large pulses.
    """

    # Extra Kd * v_des term in N m, independent of the motor's torque limits.
    # Use less on the shoulder: its momentum at a quick reversal can
    # otherwise increase the following error on the return stroke.
    EXTRA_NM = (1.2, 0.6, 3.0, 0.9, 0.8, 0.8)
    FRACTION = 0.30
    MAX_AGE_S = 0.020
    NOISE_RAD_S = 0.15
    RISE_RAD_S2 = 12.0

    def __init__(self, kp, kd, limits):
        self.kp = np.asarray(kp, dtype=float)
        self.kd = np.asarray(kd, dtype=float)
        self.limits = np.asarray(limits, dtype=float)
        if (self.limits.shape != (6, 2) or not np.isfinite(self.limits).all()
                or np.any(self.limits[:, 0] >= self.limits[:, 1])
                or any(g.shape != (6,) or not np.isfinite(g).all() or np.any(g <= 0)
                       for g in (self.kp, self.kd))):
            raise ValueError("enhanced follow needs six valid joint limits and positive MIT gains")
        self.cap = np.minimum(np.asarray(self.EXTRA_NM) / self.kd, 0.6)
        self.error_gain = self.FRACTION * self.kp / self.kd
        self.reset()

    def reset(self):
        self.target = None
        self.seq = -1
        self.stamp = 0.0
        self.slope = np.zeros(6)
        self.speed = np.zeros(6)
        self.last_position = np.full(6, np.nan)
        self.changed_at = np.zeros(6)

    def observe(self, seq, stamp, target):
        """Accept one already validated six-axis position, after URDF clipping."""
        dt = stamp - self.stamp
        if self.target is None or seq != self.seq + 1 or not 0.005 <= dt < self.MAX_AGE_S:
            self.slope.fill(0)
            self.speed.fill(0)
        else:
            raw = (target - self.target) / dt
            # Smooth encoder quantisation only while motion is sustained.
            # A stop or reversal drops assistance on that very sample.
            raw = np.where(np.abs(raw) > self.NOISE_RAD_S, raw, 0.0)
            sustained = raw * self.slope > 0
            weight = dt / (0.030 + dt)
            self.slope = np.where(sustained, self.slope + weight * (raw - self.slope), raw)
            # Keep the deadband intact. Once there is sustained motion, fade
            # the noise allowance down to half instead of subtracting a full
            # encoder step from every slow movement.
            above = np.maximum(0.0, np.abs(self.slope) - self.NOISE_RAD_S)
            speed = np.minimum(np.abs(raw), above + 0.5 * np.minimum(above, self.NOISE_RAD_S))
            request = np.where(sustained, speed * self.FRACTION, 0.0)
            rising = np.abs(self.speed) + self.RISE_RAD_S2 * dt
            self.speed = np.sign(raw) * np.minimum(np.minimum(request, rising), self.cap)
        self.seq, self.stamp, self.target = seq, stamp, target.copy()

    def velocity(self, now, position, velocity):
        """Never assist a stationary, reversing, ahead or stale axis."""
        if self.target is None or not 0 <= now - self.stamp < self.MAX_AGE_S:
            self.speed.fill(0)
            self.slope.fill(0)
            return np.zeros(6)
        # The native feedback cache has no per-motor timestamp. A repeated
        # nonzero velocity alone is insufficient evidence of ongoing motion.
        self.changed_at[position != self.last_position] = now
        self.last_position[:] = position
        self.speed[now - self.changed_at >= self.MAX_AGE_S] = 0
        sign = np.sign(self.speed)
        # Keep the velocity term dissipative at the measured velocity. Taper
        # to zero as the motor catches up, or as the target nears a joint end.
        moving = sign * velocity * self.FRACTION
        behind = sign * (self.target - position) * self.error_gain
        # Equal speeds can still leave a persistent position lag. The old
        # taper alone allowed just 10% at equal speeds. Steepen it only for
        # smaller errors, where the error-based term is below the axis cap.
        # Keep the original response for large excursions and restore full
        # damping at 1.2 times the leader speed in both cases.
        margin = np.maximum(0.0, sign * (1.2 * self.slope - velocity))
        reserve = np.maximum(0.0, self.cap - behind)
        closing = 0.5 * margin + np.minimum(margin, reserve)
        remaining = np.where(sign > 0, self.limits[:, 1] - self.target,
                             self.target - self.limits[:, 0])
        taper = np.clip((remaining - 0.03) / 0.12, 0.0, 1.0)
        available = np.minimum(np.minimum(np.abs(self.speed), closing), np.minimum(moving, behind))
        return sign * np.maximum(0.0, available) * taper
