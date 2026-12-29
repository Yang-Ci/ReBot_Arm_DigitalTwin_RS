"""Offline D435i sweeps with real URDF kinematics and ray-cast frames."""
from dataclasses import replace

import numpy as np
import pytest
from sensor_msgs.msg import JointState

from rebotarmcontroller.wrist.calibration import transform
from rebotarmcontroller.wrist.planning import Arm
from test_wrist_depth import DepthRig, choose
from test_wrist_storage import RED, START, VIEW


@pytest.fixture(scope='module')
def arm():
    return Arm()


@pytest.fixture
def rig(arm, tmp_path):
    rig = DepthRig(arm, tmp_path)
    rig.service.profiles.path(rig.camera.device.key).unlink()
    rig.req.mount = 'urdf'
    rig.cal = replace(rig.cal, tcp_camera=arm.d435i_optical)
    rig.objects = [(RED, START[0])]
    rig.gap = .06
    record = rig.service.feedback.record

    # The shared fixture publishes six joints. Supply both measured fingers
    # at the identical timestamp through the production feedback matcher.
    def fingers(msg):
        if rig.gap is not None:
            msg = JointState(header=msg.header, name=[*msg.name, 'gripper_joint1', 'gripper_joint2'],
                             position=[*msg.position, rig.gap/2, rig.gap/2])
        record(msg)

    rig.service.feedback.record = fingers
    yield rig
    assert not rig.service.hub.create_client.called
    assert not rig.service.hub.create_publisher.called
    assert not list(rig.service.profiles.root.glob('*.json'))


def assert_preview(data):
    view = data['depth']
    assert data['targets'] == [] and 'plan' not in data
    assert view['mount'] == 'urdf' and view['frame'] == 'base'
    assert view['preview_only'] and not view['objects']
    assert 300 <= view['cloud']['count'] <= 19200
    assert view['cloud']['format'] == 'xyz16le-rgb8-mm'


def test_five_distinct_views_aim_at_the_same_point_and_never_authorize_picking(rig, arm):
    assert rig.request('status')['sweep']
    choose(rig, rig.request('depth_scene'))
    old_plan = rig.request('plan')
    assert old_plan['plan']['down']
    preview = rig.request('sweep_preview')
    assert_preview(preview)
    assert preview['offsets_mm'] == [[0, 0], [0, 25], [0, -25], [25, 0], [-25, 0]]
    route = np.array(preview['route'])
    assert route.shape == (5, 6)
    np.testing.assert_allclose(route[0], VIEW)
    assert np.max(abs(route-VIEW)) <= .30
    rig.req.revision = old_plan['revision']
    rig.request('confirm', 'expired')
    rig.req.revision = preview['revision']
    rig.request('plan', 'expired')

    origins, focus, tokens = [], [], set()
    for i, q in enumerate(route):
        rig.req.target_index = i
        assert rig.req.revision and rig.req.revision not in tokens
        tokens.add(rig.req.revision)
        sample = rig.request('sweep_capture', q=q)
        assert sample['index'] == i
        assert_preview(sample)
        origins.append(sample['depth']['origin_mm'])
        camera = rig.cal.camera_pose(arm.fk(q))
        axis, origin = camera[:3, 2], camera[:3, 3]
        np.testing.assert_allclose(origins[-1], origin*1000, atol=.01)
        focus.append(origin - axis*origin[2]/axis[2])
        if i == 2:
            rig.request('plan', 'expired', q=q)
    offsets = np.array(origins)-origins[0]
    np.testing.assert_allclose(offsets[:, :2], preview['offsets_mm'], atol=.3)
    np.testing.assert_allclose(offsets[:, 2], 0., atol=.3)
    np.testing.assert_allclose(np.ptp(focus, axis=0), 0., atol=.5e-3)
    assert not rig.req.revision
    rig.req.target_index = 0
    rig.req.revision = preview['revision']
    rig.request('plan', 'expired')
    rig.request('sweep_capture', 'expired')
    choose(rig, rig.request('depth_scene'))
    assert rig.request('plan')['plan']['down']


def test_slight_mount_error_can_be_inspected_but_does_not_relax_pick_checks(rig):
    rig.cal = replace(rig.cal, tcp_camera=rig.cal.tcp_camera @ transform([0., .077, 0.], [0.]*3))
    assert rig.request('depth_scene')['depth']['issues'] == ['depth_table']
    preview = rig.request('sweep_preview')
    assert_preview(preview)
    assert preview['depth']['tilt_deg'] == pytest.approx(4.4, abs=.1)
    assert_preview(rig.request('sweep_capture'))
    scene = rig.request('depth_scene')
    assert scene['depth']['issues'] == ['depth_table']
    assert not scene['revision'] and not scene['targets']


@pytest.mark.parametrize('fault, error', [
    ('order', 'expired'), ('replay', 'expired'), ('timeout', 'expired'),
    ('same_frame', 'frame'), ('moving', 'moving'),
    ('joint', 'position'), ('gap', 'position'), ('no_fingers', 'no_joints'),
    ('no_feedback', 'no_joints'), ('lens', 'depth_lens'), ('obstacle', 'sweep_obstacle'),
])
def test_failed_capture_retires_the_remaining_route(rig, fault, error):
    preview = rig.request('sweep_preview')
    rig.request('sweep_capture')
    rig.req.target_index = 1
    revision = rig.req.revision
    q = np.array(preview['route'][1])
    if fault == 'order':
        rig.req.target_index = 2
    elif fault == 'replay':
        rig.req.revision = preview['revision']
    elif fault == 'timeout':
        key = (rig.camera.instance_id, rig.req.session_id, rig.req.mount)
        rig.service.sessions[key].sweep.deadline = 0.
    elif fault == 'joint':
        q[0] += .01
    elif fault == 'gap':
        rig.gap += .01
    elif fault == 'no_fingers':
        rig.gap = None
    elif fault == 'obstacle':
        rig.objects = [(replace(RED, height=.13), (.34, .10))]
    if fault != 'same_frame':
        rig.capture(q)
    if fault == 'no_feedback':
        rig.service.feedback.rows.clear()
    elif fault == 'moving':
        # Even when the joint sample closest to the image is on target,
        # movement in the pre-exposure stability window invalidates the shot.
        rig.service.feedback.rows[-10][1][3] += .01
    elif fault == 'lens':
        lens = rig.pair.intrinsic.copy()
        lens[0, 0] += 2.
        rig.camera.latest_frame = (*rig.camera.latest_frame[:3], replace(rig.pair, intrinsic=lens))
    rig.request('sweep_capture', error, q=None)
    rig.req.target_index = 1
    rig.req.revision = revision
    rig.gap = .06
    rig.objects = []
    rig.request('sweep_capture', 'expired', q=preview['route'][1])


def test_camera_reconnect_does_not_inherit_a_route(rig):
    rig.request('sweep_preview')
    rig.camera.instance_id += 1
    rig.request('sweep_capture', 'expired')
    rig.camera.device = replace(rig.camera.device, name='RealSense D435')
    rig.service.hub.devices = [rig.camera.device]
    rig.request('sweep_preview', 'urdf_camera')


def test_unusable_start_or_visible_high_obstacle_blocks_preview(rig):
    rig.gap = None
    rig.request('sweep_preview', 'no_joints')
    rig.gap = .06
    rig.objects = [(replace(RED, height=.13), (.34, .10))]
    rig.request('sweep_preview', 'sweep_obstacle')
    rig.objects = []
    rig.table = .06
    rig.request('sweep_preview', 'sweep_table')
    rig.table = 0.
    low = VIEW.copy()
    low[1] += .3
    rig.request('sweep_preview', 'sweep_view', q=low)
    low[1] -= .1
    rig.request('sweep_preview', 'clearance', q=low)
