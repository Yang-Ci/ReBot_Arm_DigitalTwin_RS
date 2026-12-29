"""A rendered metric target and an independently generated eye-in-hand dataset."""
import math

import cv2
import numpy as np
import pytest

from rebotarmcontroller.wrist.calibration import (
    Calibration, Rejected, Sample, board_points, check_stationary, corners, distinct, pose_coverage,
    separation, solve, transform,
)


K = np.array([[525., 0, 323], [0, 523., 236], [0, 0, 1]])
DIST = np.array([-0.07, 0.018, -0.001, 0.0005, 0.0])
MOUNT = transform([0.08, -0.14, 0.05], [0.027, -0.068, -0.097])
BOARD = transform(np.diag([1., -1., -1.]), [0.31, -0.037, 0.102])


def observations():
    rng = np.random.default_rng(675)
    for i in range(17):
        pose = transform(rng.uniform([-.37, -.4, -.45], [.37, .4, .45]),
                         rng.uniform([-.04, -.025, .335], [.04, .025, .46]))
        tcp = BOARD @ np.linalg.inv(pose) @ np.linalg.inv(MOUNT)
        pts = cv2.projectPoints(board_points(20), cv2.Rodrigues(pose[:3, :3])[0],
                                pose[:3, 3], K, DIST)[0].reshape(-1, 2)
        noisy = (pts + rng.normal(0, .14, pts.shape)).astype(np.float32)
        yield Sample(tcp, noisy)


@pytest.mark.parametrize('reverse', [False, True])
def test_a4_board_corner_orientation(reverse):
    grid = (np.indices((7, 10)).sum(0) % 2 * 255).astype(np.uint8)
    image = np.full((480, 640), 255, np.uint8)
    image[90:370, 120:520] = cv2.resize(grid, (400, 280), interpolation=cv2.INTER_NEAREST)
    if reverse:
        image = image[::-1, ::-1]
    pts = corners(cv2.cvtColor(image, cv2.COLOR_GRAY2BGR))
    assert np.allclose(pts[0], [479.5, 349.5] if reverse else [159.5, 129.5], atol=0.2)


def test_oblique_board_below_bright_window_with_gripper_at_side():
    # Keep the complete 10 x 7 print in the lower part of a 640 x 480 frame.
    grid = (45 + np.indices((7, 10)).sum(0) % 2 * 115).astype(np.uint8)
    board = cv2.resize(grid, (400, 280), interpolation=cv2.INTER_NEAREST)
    warp = cv2.getPerspectiveTransform(
        np.float32([[0, 0], [400, 0], [400, 280], [0, 280]]),
        np.float32([[140, 305], [383, 308], [397, 448], [77, 445]]))
    gray = cv2.warpPerspective(board, warp, (640, 480), borderValue=160)
    gray[:268] = 235
    cv2.fillConvexPoly(gray, np.int32([[422, 342], [466, 337], [497, 349], [630, 479], [431, 479]]), 20)
    image = cv2.cvtColor(cv2.GaussianBlur(gray, (0, 0), 1.), cv2.COLOR_GRAY2BGR)

    xy = np.mgrid[1:10, 1:7].T.reshape(-1, 2).astype(np.float32) * 40 - .5
    expected = cv2.perspectiveTransform(xy[:, None, :], warp)[:, 0]
    np.testing.assert_allclose(corners(image), expected, atol=.6)

    # An actual obstruction across the grid must still fail.
    image[325:420, 221:308] = 24
    with pytest.raises(Rejected, match='no_board'):
        corners(image)


def test_normalised_search_still_checks_contrast_in_the_original_image():
    grid = (160 + np.indices((7, 10)).sum(0) % 2 * 20).astype(np.uint8)
    gray = np.full((480, 640), 180, np.uint8)
    gray[130:354, 110:430] = cv2.resize(grid, (320, 224), interpolation=cv2.INTER_NEAREST)
    with pytest.raises(Rejected, match='contrast'):
        corners(cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR))


def test_handeye_recovers_camera_and_rejects_moved_board():
    samples = list(observations())
    result = solve(samples[:-1], (640, 480), 20., 2.)
    t, a = separation(result.tcp_camera, MOUNT)
    assert t < .001 and a < math.radians(.15)
    assert abs(result.table_z(.33, .1) - .100) < .001
    assert np.allclose(result.intrinsic, K, atol=2)
    with pytest.raises(Rejected, match='unverified'):
        Calibration.restore({**result.export(), 'metrics': {**result.metrics, 'verify_mm': 5}})
    result.verify(samples[-1])
    assert Calibration.restore(result.export()).metrics['verify_mm'] < 2
    samples[-1].base_tcp[0, 3] += .012
    with pytest.raises(Rejected, match='verification'):
        result.verify(samples[-1])
    with pytest.raises(Rejected, match='consistency'):
        solve(samples, (640, 480), 20., 2.)


def test_duplicates_and_degenerate_motion_are_not_calibration():
    samples = list(observations())
    with pytest.raises(Rejected, match='no_board'):
        corners(np.zeros((480, 640, 3), np.uint8))
    with pytest.raises(Rejected, match='duplicate'):
        distinct(samples, samples[3].base_tcp.copy())
    with pytest.raises(Rejected, match='samples'):
        solve(samples[:6], (640, 480), 20., 0.)
    for i, sample in enumerate(samples):
        sample.base_tcp = transform([0, 0, .05*i], [i*.02, 0, 0])
    with pytest.raises(Rejected, match='angles'):
        solve(samples, (640, 480), 20., 0.)


def test_sdk_lens_is_fixed_and_each_pose_is_predicted_without_it(monkeypatch):
    samples = list(observations())
    monkeypatch.setattr(cv2, 'calibrateCamera', lambda *a, **kw: pytest.fail('SDK lens refit'))
    calls = []
    real_init = cv2.calibrateHandEye

    def initialise(r, t, *args, **kwargs):
        calls.append(np.array(t))
        return real_init(r, t, *args, **kwargs)

    monkeypatch.setattr(cv2, 'calibrateHandEye', initialise)
    result = solve(samples[:12], (640, 480), 20., 2., lens=(K, DIST))
    assert len(calls) == 13
    for i, train in enumerate(calls[1:]):
        np.testing.assert_array_equal(train, np.delete(calls[0], i, axis=0))
    np.testing.assert_array_equal(result.intrinsic, K)
    np.testing.assert_array_equal(result.distortion, DIST)
    assert result.metrics['lens_source'] == 'sdk'
    assert result.metrics['loo_median_mm'] < result.metrics['loo_max_mm'] < 1.5
    t, a = separation(result.tcp_camera, MOUNT)
    assert t < .001 and a < math.radians(.15)
    result.verify(samples[-1], samples[:12])
    assert Calibration.restore(result.export()).metrics['verify_mm'] < 1.5
    for field, excess in [('loo_median_mm', 4.1), ('loo_max_mm', 6.1), ('source', 'urdf')]:
        doc = result.export()
        doc['metrics'] = dict(result.metrics, **{field: excess})
        with pytest.raises(Rejected, match='unverified'):
            Calibration.restore(doc)


def test_held_out_error_can_reject_an_apparently_consistent_fit():
    samples = list(observations())[:-1]
    samples[2].base_tcp[0, 3] += .00613
    with pytest.raises(Rejected, match='unstable') as exc:
        solve(samples, (640, 480), 20., 2., lens=(K, DIST))
    metrics = exc.value.details
    assert metrics['max_mm'] < 6 < metrics['loo_max_mm']
    assert metrics['loo_worst'] == 3


def test_movement_in_same_pose_cannot_be_explained_by_an_unknown_mount():
    samples = list(observations())
    for i, sample in enumerate(samples):
        check_stationary(samples[:i], sample, 20., (K, DIST))
    near = Sample(samples[0].base_tcp.copy(), samples[0].pixels.copy())
    near.base_tcp[0, 3] += .0002
    check_stationary([samples[0]], near, 20., (K, DIST))
    near.pixels[:, 0] += 27
    with pytest.raises(Rejected, match='board_shift') as exc:
        check_stationary([samples[0]], near, 20., (K, DIST))
    assert exc.value.details['reference'] == 1 and exc.value.details['change_mm'] > 14
    assert pose_coverage([near], (640, 480))['axis_deg'] == 0
    with pytest.raises(Rejected, match='depth_lens'):
        solve(samples, (640, 480), 20., 2., lens=(K, np.full(5, np.nan)))
