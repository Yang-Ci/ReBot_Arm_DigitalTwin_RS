"""Oblique monocular views with known geometry and no simulated depth."""
import math
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from rebotarmcontroller.wrist.blocks import Block, detect, same_target
from rebotarmcontroller.wrist.calibration import Calibration, Rejected, transform
from rebotarmcontroller.wrist.planning import Arm


def make_calibration():
    lens = np.array([[508., 0., 322.], [0., 511., 237.], [0., 0., 1.]])
    mount = transform(np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]]), [-.11, 0., .073])
    mount[:3, :3] = transform([0., .45, 0.], [0., 0., 0.])[:3, :3] @ mount[:3, :3]
    return Calibration((640, 480), 20., 0., lens, np.array([-.08, .02, .0003, 0., 0.]), mount,
                       transform(np.diag([1., -1., -1.]), [.30, .0, 0.]), {})


def draw(image, model, base_camera, block, xyz, yaw, bgr):
    pose = np.linalg.inv(base_camera) @ transform([0., 0., yaw], xyz)
    points, _ = cv2.projectPoints(block.vertices(), cv2.Rodrigues(pose[:3, :3])[0],
                                  pose[:3, 3], model.intrinsic, model.distortion)
    cv2.fillConvexPoly(image, cv2.convexHull(points.round().astype(np.int32)), bgr)


@pytest.mark.parametrize('block, bgr, yaw', [
    (Block('red', 'box', .047, .047, .026), (13, 25, 203), .38),
    (Block('blue', 'box', .069, .031, .048), (205, 52, 34), -1.05),
    (Block('green', 'box', .06, .035, .055), (41, 165, 52), .18),
    (Block('yellow', 'cylinder', .035, .035, .038), (38, 194, 247), .64),
    (Block('orange', 'box', .048, .03, .025), (21, 132, 238), -.57),
    (Block('purple', 'cylinder', .052, .052, .067), (168, 45, 143), .0),
])
def test_fit_oblique_silhouettes(block, bgr, yaw):
    cal = make_calibration()
    tcp = transform([0., .58, 0.], [.205, -.04, .21])
    image = np.full((480, 640, 3), 180, np.uint8)
    draw(image, cal, tcp @ cal.tcp_camera, block, [.328, -.023, .0], yaw, bgr)
    targets, _ = detect(image, cal, tcp, block)
    assert len(targets) == 1
    assert same_target(dict(x=.328, y=-.023, yaw=yaw), targets[0], block)
    assert abs(targets[0]['z'] - block.height/2) < 1e-5
    assert not same_target(dict(x=.318, y=-.023, yaw=yaw), targets[0], block)


def test_no_matching_size_or_colour_and_bad_frames():
    block = Block('blue', 'box', .064, .032, .034)
    cal = make_calibration()
    tcp = transform([0., .92, 0.], [.233, -.04, .21])
    frame = np.full((480, 640, 3), 128, np.uint8)
    draw(frame, cal, tcp @ cal.tcp_camera, block, [.306, -.023, .0], 0., (197, 52, 27))
    assert detect(frame, cal, tcp, Block('red', 'box', .064, .032, .034))[0] == []
    assert detect(frame, cal, tcp, Block('blue', 'box', .045, .041, .034))[0] == []
    with pytest.raises(Rejected, match='resolution'):
        detect(frame[:240], cal, tcp, block)
    with pytest.raises(Rejected, match='look_down'):
        detect(frame, cal, np.eye(4), block)
    with pytest.raises(Rejected, match='dimensions'):
        Block.read(SimpleNamespace(length_mm=56, width_mm=90, height_mm=35, color='red', shape='box'))


def test_rs_kinematics_and_checked_return_path():
    arm = Arm()
    np.testing.assert_allclose(arm.fk(np.zeros(6))[:3, 3], [.30171, 0., .217746134], atol=1e-6)
    cal = make_calibration()
    start = np.array([0., 1.1, 1.2, -1.32, 0., 0.])
    block = Block('red', 'box', .058, .035, .04)
    with pytest.raises(Rejected, match='workspace'):
        arm.plan(start, cal, dict(x=.65, y=0., table_z=0., yaw=0.), block)
    for table in (0., .10):
        cal.base_board[2, 3] = table
        start = arm.inverse(start, transform([0., .88, 0.], [.24, .0, .193 + table]))
        target = dict(x=.30, y=0., table_z=table, yaw=.17)
        plan = arm.plan(start, cal, target, block)
        poses = np.array([arm.fk(np.array(q)) for q in plan['down']])
        assert np.max(abs(poses[:, :2, 3] - [.30, 0.])) < .00025
        assert np.all(np.diff(poses[:, 2, 3]) < 0)
        assert poses[-1, 2, 3] >= table + .012
        lifted = poses[plan['lift_index']:]
        assert lifted[0, 2, 3] - lifted[-1, 2, 3] >= .021
        assert np.max(abs(lifted[:, 2, 0]+1)) < 1e-5
