"""The optional feedforward never changes the mapped leader positions."""

from pathlib import Path

import numpy as np
import pytest
from rebotarmcontroller.leader_policy import DEFAULT_LIMITS
from rebotarmcontroller.leader_response import LeaderVelocityAssist

KP = np.array([50., 50., 50., 30., 50., 50.])
KD = np.array([3., 5., 5., 3., 4., 4.])
HOME = np.array([0., .6, .7, 0., 0., 0.])


def moving(rate=3., end=HOME, kd=KD):
    assist = LeaderVelocityAssist(KP, kd, DEFAULT_LIMITS)
    for seq in range(8):
        assist.observe(seq, seq * .01, end + (seq - 7) * .01 * rate)
    return assist


@pytest.mark.parametrize('direction', [1, -1])
@pytest.mark.parametrize('kd', [KD, 2 * KD, .25 * KD])
def test_term_limited_in_velocity_and_torque_in_both_directions(direction, kd):
    assist = moving(rate=direction * 8., kd=kd)
    velocity = np.full(6, direction * 5.)
    extra = assist.velocity(.074, HOME - direction * .5, velocity)
    np.testing.assert_allclose(extra, direction * np.minimum(.6, np.array(assist.EXTRA_NM) / kd))
    assert np.all(kd * (extra - velocity) * velocity <= 0.)


def test_only_assist_lagging_axes_moving_in_the_right_direction():
    assist = moving(rate=2.)
    actual = HOME - np.array([.1, .1, .1, .1, -.1, .001])
    velocity = np.array([0., -1., 1., 2.5, 1., 1.])
    # Stationary, reversing, behind, closing fast, ahead and nearly there.
    np.testing.assert_allclose(assist.velocity(.073, actual, velocity),
                               [0., 0., .3, 0., 0., .3 * KP[5] / KD[5] * .001])
    np.testing.assert_array_equal(assist.velocity(.073, HOME, velocity), 0.)
    np.testing.assert_array_equal(assist.velocity(.095, actual, velocity), 0.)


@pytest.mark.parametrize('direction', [1, -1])
def test_equal_speeds_still_get_assistance_while_j3_lags(direction):
    assist = moving(rate=direction)

    def follow(gap, speed):
        return direction * assist.velocity(
            .074, HOME - direction * gap, np.full(6, direction * speed))[2]

    # With both arms moving at 1 rad/s the old taper left only 0.10 rad/s.
    assert follow(.1, 1.) == pytest.approx(.2775)
    assert follow(.01, 1.) == pytest.approx(.03)
    assert follow(.25, 1.) == pytest.approx(.10)  # large error, unchanged
    assert follow(.10, 1.15) == pytest.approx(.075)
    assert follow(.10, 1.20) == pytest.approx(0.)
    assert follow(.10, 1.30) == 0.


@pytest.mark.parametrize('speed,expected', [(.14, 0.), (.16, .0045), (.25, .045), (.35, .0825)])
def test_slow_j3_motion_fades_in_only_above_the_noise_threshold(speed, expected):
    assist = moving(rate=speed)
    value = assist.velocity(.074, HOME - speed * .1, np.full(6, speed))
    assert value[2] == pytest.approx(expected)


def test_noise_is_ignored_and_a_stop_or_reversal_drops_the_term_immediately():
    velocity = np.ones(6)
    assist = moving(rate=.1)
    np.testing.assert_array_equal(assist.velocity(.072, HOME - .1, velocity), 0.)
    assist = moving()
    step = np.array([0., -.01, .02, .001, 0., -.01])
    assist.observe(8, .08, HOME + step)
    np.testing.assert_allclose(assist.velocity(.081, HOME - .1, velocity), [0., 0., .3, 0., 0., 0.])
    np.testing.assert_array_equal(assist.velocity(.081, HOME + .1, -velocity), 0.)
    assist.observe(9, .09, HOME + 2 * step)
    assert assist.velocity(.091, HOME + .1, -velocity)[1] < 0
    assist.reset()
    np.testing.assert_array_equal(assist.velocity(.091, HOME + .1, -velocity), 0.)


def test_frozen_motor_cache_drops_assist_only_on_the_affected_axis():
    assist = moving()
    actual = HOME - .2
    for seq in range(7, 12):
        if seq > 7:
            assist.observe(seq, .01 * seq, HOME + .03 * (seq - 7))
        actual[1] += .01
        v = assist.velocity(.01 * seq + .001, actual, np.ones(6))
        assert v[1] > 0.
        if seq == 7:
            assert v[2] > 0.
        if seq == 11:
            assert v[2] == 0.
    assist.observe(12, .12, HOME + .15)
    actual[2] += .01
    assert assist.velocity(.121, actual, np.ones(6))[2] == pytest.approx(.12)


@pytest.mark.parametrize('seq,stamp', [(9, .08), (8, .074), (8, .095)])
def test_sample_gaps_require_two_more_consistent_steps(seq, stamp):
    assist = moving()
    for n in range(3):
        assist.observe(seq + n, stamp + n * .01, HOME + (n + 1) * .04)
        extra = assist.velocity(stamp + n * .01 + .001, HOME + n * .01, np.ones(6))
        np.testing.assert_allclose(extra, .12 if n == 2 else 0.)


def test_delayed_delivery_does_not_reuse_previous_rate_when_uart_resumes():
    assist = moving()
    velocity = np.ones(6)
    assert assist.velocity(.074, HOME - .1, velocity)[2] > 0
    # Motor sender kept running, but two UART packets queued in the pipe.
    np.testing.assert_array_equal(assist.velocity(.092, HOME - .08, velocity), 0.)
    assist.observe(8, .080, HOME + .03)
    np.testing.assert_array_equal(assist.velocity(.093, HOME - .07, velocity), 0.)
    assist.observe(9, .090, HOME + .06)
    np.testing.assert_allclose(assist.velocity(.094, HOME - .06, velocity), .12)


@pytest.mark.parametrize('direction', [1, -1])
def test_taper_at_either_end_of_travel(direction):
    limit = np.array(DEFAULT_LIMITS)[:, int(direction > 0)]
    for distance, scale in ((.02, 0.), (.09, .5), (.16, 1.)):
        goal = limit - direction * distance
        extra = moving(direction * 3., goal).velocity(.071, goal - direction * .3, direction * np.ones(6))
        np.testing.assert_allclose(extra, direction * scale * np.minimum(.3, np.array(LeaderVelocityAssist.EXTRA_NM) / KD))


@pytest.mark.parametrize('kp,kd,limits', [(KP[:5], KD, DEFAULT_LIMITS), (KP, KD * 0, DEFAULT_LIMITS),
                                          (KP, KD * np.nan, DEFAULT_LIMITS), (KP, KD, [(1, 0)] * 6)])
def test_invalid_follower_settings_are_rejected(kp, kd, limits):
    with pytest.raises(ValueError):
        LeaderVelocityAssist(kp, kd, limits)


@pytest.mark.parametrize('travel,delayed_feedback', [(.5, False), (.25, True)])
def test_mujoco_j3_ramp_and_return(travel, delayed_feedback):
    """Offline free-space comparison at 100 Hz UART and 125 Hz MIT."""
    mj = pytest.importorskip('mujoco')
    xml = Path(__file__).resolve().parents[4] / 'reBot_Arm_description/RS/mjcf/rs_arm.xml'
    if not xml.is_file():
        pytest.skip('requires the RS description checkout')
    m = mj.MjModel.from_xml_path(str(xml))
    m.opt.disableflags |= mj.mjtDisableBit.mjDSBL_CONTACT
    m.opt.timestep = .0005
    m.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
    # Apply Kp*(q_des-q) + Kd*(v_des-v) + gravity at physics rate, clipping
    # the resulting torque to the original MJCF motor limits.
    m.actuator_forcelimited[:6] = True
    m.actuator_forcerange[:6] = m.actuator_ctrlrange[:6]
    m.actuator_ctrllimited[:6] = False
    m.actuator_biastype[:6] = mj.mjtBias.mjBIAS_AFFINE
    m.actuator_biasprm[:6, 1] = -KP
    m.actuator_biasprm[:6, 2] = -KD
    targets = np.tile(HOME, (290, 1))
    # Travel for 0.5 s each way, with 0.1 degree encoder resolution.
    targets[:, 2] += np.interp(np.arange(290), [50, 100, 170, 220], [0., travel, travel, 0.])
    targets[:, 2] = np.radians(np.round(np.degrees(targets[:, 2]), 1))
    time_ms = np.arange(1, 2900, 8)

    def simulate(enhanced):
        data, gravity = mj.MjData(m), mj.MjData(m)
        data.qpos[:6] = targets[0]
        assist = LeaderVelocityAssist(KP, KD, DEFAULT_LIMITS)
        error = []
        seq = -1
        measured, rate = data.qpos.copy(), data.qvel.copy()
        for ms in time_ms:
            if seq != ms // 10:
                seq = ms // 10
                assist.observe(seq, seq * .01 - .005, targets[seq])
            error.append(targets[seq, 2] - data.qpos[2])
            # A CAN reply in the cache can be from the previous send tick.
            if not delayed_feedback:
                measured, rate = data.qpos, data.qvel
            velocity = assist.velocity(ms * .001, measured[:6], rate[:6]) if enhanced else 0.
            gravity.qpos[:] = measured
            if delayed_feedback:
                measured[:], rate[:] = data.qpos, data.qvel
            mj.mj_fwdPosition(m, gravity)
            mj.mj_fwdVelocity(m, gravity)
            data.ctrl[:6] = KP * targets[seq] + KD * velocity + gravity.qfrc_bias[:6]
            mj.mj_step(m, data, nstep=16)
        return np.degrees(error)

    def fit_lag_ms(error):
        reference = np.degrees(targets[time_ms // 10, 2])
        actual = reference - error
        return np.argmin([np.mean((np.interp(time_ms - lag, time_ms, reference) - actual) ** 2)
                          for lag in range(201)])

    original, enhanced = simulate(False), simulate(True)
    assert fit_lag_ms(enhanced) <= fit_lag_ms(original) - 15
    for start, end, sign in [(500, 1000, 1), (1700, 2200, -1)]:
        motion = (time_ms >= start) & (time_ms < end)
        hold = (time_ms >= end) & (time_ms < end + 700)
        assert np.mean(abs(enhanced[motion])) < .90 * np.mean(abs(original[motion]))
        assert max(abs(enhanced[motion])) < max(abs(original[motion]))
        assert max(-sign * enhanced[hold]) <= max(-sign * original[hold]) + .1
        assert abs(enhanced[hold][-1]) < .1
