import numpy as np

from rebotarmcontroller.trajectory_profiles import (
    maximum_cubic_hermite_speed,
    monotone_waypoint_velocities,
    retime_cubic_hermite,
    sample_cubic_hermite,
)


def test_monotone_velocities_stop_at_ends_and_direction_reversal():
    targets = [
        np.array([0.0, 0.0]),
        np.array([0.2, 0.2]),
        np.array([0.4, -0.1]),
        np.array([0.6, -0.2]),
    ]
    velocities = monotone_waypoint_velocities(
        targets, [0.0, 0.5, 1.0, 1.5], velocity_limit=0.6
    )
    np.testing.assert_allclose(velocities[0], 0.0)
    np.testing.assert_allclose(velocities[-1], 0.0)
    assert 0.0 < velocities[1][0] <= 0.6
    assert velocities[1][1] == 0.0


def test_hermite_is_position_and_velocity_continuous_at_waypoint():
    q0 = np.array([0.0])
    q1 = np.array([0.2])
    q2 = np.array([0.35])
    velocities = monotone_waypoint_velocities(
        [q0, q1, q2], [0.0, 0.5, 1.0], velocity_limit=0.6
    )
    left_q, left_v = sample_cubic_hermite(
        q0, q1, velocities[0], velocities[1], 0.5, 1.0
    )
    right_q, right_v = sample_cubic_hermite(
        q1, q2, velocities[1], velocities[2], 0.5, 0.0
    )
    np.testing.assert_allclose(left_q, right_q, atol=1e-12)
    np.testing.assert_allclose(left_v, right_v, atol=1e-12)


def test_monotone_hermite_does_not_overshoot_segment_bounds():
    targets = [np.array([0.0]), np.array([0.2]), np.array([0.25])]
    times = [0.0, 0.5, 1.0]
    velocities = monotone_waypoint_velocities(
        targets, times, velocity_limit=0.6
    )
    samples = [
        sample_cubic_hermite(
            targets[0], targets[1], velocities[0], velocities[1], 0.5, ratio
        )[0][0]
        for ratio in np.linspace(0.0, 1.0, 101)
    ]
    assert min(samples) >= targets[0][0] - 1e-12
    assert max(samples) <= targets[1][0] + 1e-12


def test_peak_speed_detects_cubic_start_stop_peak():
    targets = [np.array([0.0]), np.array([0.3])]
    times = [0.0, 0.5]
    velocities = monotone_waypoint_velocities(
        targets, times, velocity_limit=0.6
    )
    peak = maximum_cubic_hermite_speed(targets, times, velocities)
    assert abs(peak - 0.9) < 1e-12

    scale = peak / 0.6
    scaled_times = [value * scale for value in times]
    scaled_velocities = monotone_waypoint_velocities(
        targets, scaled_times, velocity_limit=0.6
    )
    scaled_peak = maximum_cubic_hermite_speed(
        targets, scaled_times, scaled_velocities
    )
    assert scaled_peak <= 0.6 + 1e-12


def test_retime_extends_only_the_unsafe_segment():
    targets = [np.array([0.0]), np.array([0.4]), np.array([0.5])]
    requested = [0.0, 0.25, 1.25]

    times, velocities = retime_cubic_hermite(
        targets, requested, velocity_limit=1.2
    )

    assert times[1] > requested[1]
    assert abs((times[2] - times[1]) - 1.0) < 1e-12
    assert maximum_cubic_hermite_speed(targets, times, velocities) <= 1.2 + 1e-9


def test_single_point_is_a_hold_even_when_start_time_is_zero():
    q = np.array([0.5, -0.3])
    times, velocities = retime_cubic_hermite([q], [0.0], velocity_limit=0.6)
    assert times == [0.0]
    np.testing.assert_array_equal(velocities, [[0.0, 0.0]])


def test_retiming_rechecks_neighbouring_peaks_and_preserves_pauses():
    targets = [np.array([x, -x]) for x in (0, 0.2, 0.4, 0.6, 0.6, 0.5)]
    times, velocities = retime_cubic_hermite(
        targets, [0.25, 0.3, 0.35, 0.4, 2.4, 3.4], velocity_limit=1, max_iterations=1
    )
    assert times[0] == 0.25
    np.testing.assert_allclose(np.diff(times)[-2:], [2.0, 1.0])
    np.testing.assert_array_equal(velocities[3:5], np.zeros((2, 2)))
    assert maximum_cubic_hermite_speed(targets, times, velocities) <= 1 + 1e-9


def test_peak_matches_independent_dense_samples_for_six_axes():
    rng = np.random.default_rng(46)
    for _ in range(10):
        q0, q1, v0, v1 = rng.normal(size=(4, 6))
        duration = rng.uniform(0.1, 2.0)
        peak = maximum_cubic_hermite_speed([q0, q1], [0, duration], [v0, v1])
        # Sample the derivative through the public interpolator, including
        # endpoint maxima and interior extrema at different times per axis.
        sampled = max(
            np.max(np.abs(sample_cubic_hermite(q0, q1, v0, v1, duration, u)[1]))
            for u in np.linspace(0, 1, 501)
        )
        assert sampled <= peak + 1e-12
        np.testing.assert_allclose(peak, sampled, rtol=1e-5)


def test_nonuniform_time_weights_and_zero_slopes():
    targets = [np.array([x, y]) for x, y in [(0, 0), (0.2, 0), (0.6, 0.3)]]
    with np.errstate(all="raise"):
        velocities = monotone_waypoint_velocities(
            targets, [0.0, 0.2, 1.0], velocity_limit=2.0
        )
    np.testing.assert_allclose(velocities[1], [3 / (1.8 / 1.0 + 1.2 / 0.5), 0])


def test_timed_references_skip_stale_waypoints_and_send_endpoint_once(monkeypatch):
    from rebotarmcontroller import trajectory_profiles as profiles
    from types import SimpleNamespace

    clock = [0.0]

    def sleep(dt):
        clock[0] += dt

    monkeypatch.setattr(profiles, "time", SimpleNamespace(monotonic=lambda: clock[0], sleep=sleep))
    q = [np.array([i * 0.001]) for i in range(101)]
    times, velocities = retime_cubic_hermite(
        q, [i / 1000 for i in range(101)], velocity_limit=2
    )
    samples = profiles.timed_references(q, times, velocities, period=0.01)
    assert next(samples)[0] == 0
    clock[0] += 0.036
    remaining = list(samples)
    np.testing.assert_allclose([t for t, _, _ in remaining], np.arange(4, 11) / 100)
    np.testing.assert_allclose(remaining[0][1], [0.04])
    np.testing.assert_array_equal(remaining[-1][1], q[-1])
    np.testing.assert_array_equal(remaining[-1][2], [0])


def test_single_point_stream_has_exactly_one_sample():
    from rebotarmcontroller.trajectory_profiles import timed_references

    q = [np.array([0.21, -0.3])]
    samples = list(timed_references(q, [0.0], [np.zeros(2)], period=0.01))
    assert len(samples) == 1
    np.testing.assert_array_equal(samples[0][1], q[0])
