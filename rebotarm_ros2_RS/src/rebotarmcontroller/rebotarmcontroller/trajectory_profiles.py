from __future__ import annotations

from bisect import bisect_right
import time

import numpy as np


def monotone_waypoint_velocities(
    targets: list[np.ndarray],
    point_times: list[float],
    *,
    velocity_limit: float,
) -> list[np.ndarray]:
    """Build shared waypoint velocities without overshooting a segment.

    Interior velocities use the weighted harmonic mean from monotone cubic
    interpolation.  A direction reversal receives zero velocity, while the
    trajectory starts and ends at rest.
    """
    if len(targets) != len(point_times):
        raise ValueError("targets and point_times must have equal lengths")
    if len(targets) == 0:
        return []

    values = np.asarray(targets, dtype=np.float64)
    durations = np.diff(np.asarray(point_times, dtype=np.float64))
    if np.any(durations <= 0.0):
        raise ValueError("point_times must be strictly increasing")
    velocities = _waypoint_velocities(values, durations, abs(velocity_limit))
    return [row.copy() for row in velocities]


def _waypoint_velocities(values, durations, limit):
    """Compute all joints and waypoints together, leaving stops at zero."""
    velocities = np.zeros_like(values)
    if len(values) < 3:
        return velocities

    slopes = np.diff(values, axis=0) / durations[:, None]
    left, right = slopes[:-1], slopes[1:]
    same_direction = left * right > 0.0
    before, after = durations[:-1, None], durations[1:, None]
    # Multiply the weighted harmonic mean by left * right to avoid dividing
    # by zero at a pause. Opposite slopes do not participate in the division.
    np.divide(
        3.0 * (before + after) * left * right,
        (2.0 * after + before) * right + (after + 2.0 * before) * left,
        out=velocities[1:-1],
        where=same_direction,
    )
    return np.clip(velocities, -limit, limit, out=velocities)


def sample_cubic_hermite(
    q0: np.ndarray,
    q1: np.ndarray,
    v0: np.ndarray,
    v1: np.ndarray,
    duration: float,
    ratio: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Return continuous position and velocity for one trajectory segment."""
    dt = float(duration)
    if dt <= 1e-9:
        return np.asarray(q1, dtype=np.float64).copy(), np.zeros_like(q1)

    u = float(np.clip(ratio, 0.0, 1.0))
    u2 = u * u
    u3 = u2 * u
    q0 = np.asarray(q0, dtype=np.float64)
    q1 = np.asarray(q1, dtype=np.float64)
    v0 = np.asarray(v0, dtype=np.float64)
    v1 = np.asarray(v1, dtype=np.float64)

    position = (
        (2.0 * u3 - 3.0 * u2 + 1.0) * q0
        + (u3 - 2.0 * u2 + u) * dt * v0
        + (-2.0 * u3 + 3.0 * u2) * q1
        + (u3 - u2) * dt * v1
    )
    velocity = (
        ((6.0 * u2 - 6.0 * u) / dt) * q0
        + (3.0 * u2 - 4.0 * u + 1.0) * v0
        + ((-6.0 * u2 + 6.0 * u) / dt) * q1
        + (3.0 * u2 - 2.0 * u) * v1
    )
    return position, velocity


def maximum_cubic_hermite_speed(
    targets: list[np.ndarray],
    point_times: list[float],
    waypoint_velocities: list[np.ndarray],
) -> float:
    """Return the exact largest absolute velocity over all cubic segments."""
    if len(targets) < 2:
        return 0.0
    durations = np.diff(np.asarray(point_times, dtype=np.float64))
    deltas = np.diff(np.asarray(targets, dtype=np.float64), axis=0)
    velocities = np.asarray(waypoint_velocities, dtype=np.float64)
    return float(np.max(_segment_peaks(deltas, durations, velocities)))


def _segment_peaks(deltas, durations, velocities):
    """Exact peak per segment from endpoints and each joint's quadratic vertex."""
    dt = durations[:, None]
    valid = dt > 1e-9
    slope = np.divide(deltas, dt, out=np.zeros_like(deltas), where=valid)
    v0, v1 = velocities[:-1], velocities[1:]
    # v(u) = a*u^2 + b*u + v0 for 0 <= u <= 1.
    a = 3.0 * (v0 + v1 - 2.0 * slope)
    b = 6.0 * slope - 4.0 * v0 - 2.0 * v1
    interior = (a != 0.0) & (np.abs(b) < 2.0 * np.abs(a)) & (a * b < 0.0)
    u = np.divide(-b, 2.0 * a, out=np.zeros_like(a), where=interior)
    peak = np.maximum(np.abs(v0), np.abs(v1))
    np.maximum(peak, np.abs(v0 + u * (b + u * a)), out=peak)
    return np.max(np.where(valid, peak, 0.0), axis=1)


def retime_cubic_hermite(
    targets: list[np.ndarray],
    requested_times: list[float],
    *,
    velocity_limit: float,
    max_iterations: int = 12,
) -> tuple[list[float], list[np.ndarray]]:
    """Retimes only unsafe Hermite segments while preserving recorded pauses.

    ``requested_times`` is an absolute playback clock.  If one segment needs
    more time, every following timestamp must shift, but the durations of the
    already-safe following segments must not be multiplied as well.
    """
    if len(targets) != len(requested_times):
        raise ValueError("targets and requested_times must have equal lengths")
    if len(targets) == 0:
        return [], []
    limit = abs(float(velocity_limit))
    if limit <= 0.0:
        raise ValueError("velocity_limit must be positive")

    start = max(float(requested_times[0]), 0.0)
    values = np.asarray(targets, dtype=np.float64)
    if len(values) == 1:
        return [start], [np.zeros_like(values[0])]

    deltas = np.diff(values, axis=0)
    requested = np.diff(np.asarray(requested_times, dtype=np.float64))
    minimum = np.max(np.abs(deltas), axis=1) / limit
    durations = np.maximum(np.maximum(requested, 0.001), minimum)

    iterations = max(1, int(max_iterations))
    # Changing a shared tangent can make a neighbour too fast. After the
    # refinement budget, each fallback pass settles at least one segment.
    for iteration in range(iterations + len(durations) + 1):
        velocities = _waypoint_velocities(values, durations, limit)
        peaks = _segment_peaks(deltas, durations, velocities)
        unsafe = peaks > limit * (1.0 + 1e-9)
        if not np.any(unsafe):
            break
        if iteration < iterations:
            durations[unsafe] *= peaks[unsafe] / limit
        else:
            # For monotone Hermite, |slope| <= 2/3 limit and endpoint speeds
            # <= limit bound the entire quadratic velocity by the limit.
            durations[unsafe] = 1.5 * minimum[unsafe]

    times = start + np.cumsum(np.r_[0.0, durations])
    return times.tolist(), [row.copy() for row in velocities]


def timed_references(targets, times, velocities, *, period):
    """Yield (elapsed, position, velocity) on one clock, including the endpoint.

    A late callback samples the current segment directly. Never burst through
    stale endpoints or accumulate the cost of publishing in the next deadline.
    """
    start = time.monotonic()
    total = times[-1]
    elapsed = 0.0
    tick = 0
    # ROS timestamps resolve to nanoseconds. An accumulated rounding residue
    # smaller than that must not create a duplicate sample at the endpoint.
    while len(targets) > 1 and total - elapsed > 1e-9:
        index = max(0, bisect_right(times, elapsed) - 1)
        duration = times[index + 1] - times[index]
        q, qd = sample_cubic_hermite(
            targets[index], targets[index + 1], velocities[index], velocities[index + 1],
            duration, (elapsed - times[index]) / duration,
        )
        yield elapsed, q, qd
        now = time.monotonic() - start
        tick = max(tick + 1, int(now / period) + 1)
        deadline = min(total, tick * period)
        if deadline > now:
            time.sleep(deadline - now)
        elapsed = max(deadline, time.monotonic() - start)

    yield total, targets[-1].copy(), velocities[-1].copy()
