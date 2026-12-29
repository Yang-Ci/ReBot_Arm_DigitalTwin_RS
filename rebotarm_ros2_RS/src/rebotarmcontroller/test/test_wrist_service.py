"""Exercise the real service handler without hardware or a running ROS graph."""
from dataclasses import replace
import json
import time
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
from rebotarm_msgs.srv import WristVision
from sensor_msgs.msg import JointState

from rebotarmcontroller.usb_camera import Device
from rebotarmcontroller.wrist.calibration import Calibration, Rejected, transform
from rebotarmcontroller.wrist.service import Feedback, Profiles, WristService


def deliver(history, end=10, *, moving=False, incomplete=False):
    for i in range(50):
        sample = JointState()
        sample.header.stamp.sec = end-1
        sample.header.stamp.nanosec = (i + 50)*10_000_000
        sample.name = [f'joint{j}' for j in range(6 if not incomplete else 5, 0, -1)]
        sample.position = [float(i*.001 if moving else j*.1) for j in range(len(sample.name))]
        history.record(sample)


@pytest.mark.parametrize('moving, incomplete, issue', [(False, True, 'sync'), (True, False, 'moving')])
def test_sample_refuses_partial_or_moving_feedback(moving, incomplete, issue):
    f = Feedback()
    deliver(f, moving=moving, incomplete=incomplete)
    with pytest.raises(Rejected, match=issue):
        f.match(9.9, 10.)


def test_feedback_reorders_and_requires_recent_measurements():
    f = Feedback()
    with pytest.raises(Rejected, match='no_joints'):
        f.match(10., 10.)
    deliver(f)
    np.testing.assert_allclose(f.match(9.9, 10.), [.5, .4, .3, .2, .1, 0])
    with pytest.raises(Rejected, match='no_joints'):
        f.match(9.9, 10.2)
    with pytest.raises(Rejected, match='sync'):
        f.match(10.06, 10.08)


@pytest.fixture
def wrist(tmp_path):
    device = Device('/dev/video12', 'UVC', 'd1', False)
    camera = Mock(device=device, instance_id=1)
    camera.latest_frame = (9.95, time.monotonic(), np.zeros((480, 640, 3), np.uint8))
    hub = Mock(prefix='/rebot_arm_rs', devices=[device], cameras={device.key: camera})
    hub.get_clock.return_value.now.return_value.nanoseconds = 10**10
    service = WristService(hub)
    service.arm = Mock(version='rs_urdf')
    service.arm.fk.return_value = transform(np.diag([1., -1., -1.]), [.30, 0., .30])
    service.arm.plan.return_value = dict(start=[.5, .4, .3, .2, .1, 0], down=[[.1]*6])
    service.profiles = Profiles(hub.prefix, tmp_path)
    request = WristVision.Request(operation='status', session_id='tab', square_mm=20.,
                                  camera_topic='/rebot_arm_rs/cameras/usb_d1/image_raw/compressed',
                                  length_mm=50., width_mm=30., height_mm=40., shape='box', color='red')
    return service, camera, request


def call(wrist, op, expected='ok'):
    service, _, request = wrist
    request.operation = op
    response = service.handle(request, WristVision.Response())
    assert response.message == expected
    assert response.success == (expected == 'ok')
    assert not service.hub.create_publisher.called
    return json.loads(response.data_json) if response.success else {}


def profile(wrist):
    service, cam, _ = wrist
    lens = np.array([[500., 0., 320.], [0., 500., 240.], [0., 0., 1.]])
    result = Calibration((640, 480), 20., 0., lens, np.zeros(5), np.eye(4),
                         transform(np.diag([1., -1., -1.]), [.30, 0., 0.]),
                         dict(count=12, rms_px=.19, max_mm=1.5, fit_px=.40, verify_mm=.7, verify_px=.16))
    return service.profiles.save(cam.device, service.arm.version, result)


def test_profiles_reject_wrong_model_and_cannot_cross_cameras(wrist):
    service, cam, req = wrist
    assert call(wrist, 'status')['saved'] is None
    call(wrist, 'detect', 'unverified')
    profile(wrist)
    assert call(wrist, 'status')['saved']['metrics']['verify_mm'] == .7
    assert service.profiles.load(replace(cam.device, key='d2'), service.arm.version) == (None, '')
    service.arm.version = 'different_urdf'
    assert call(wrist, 'status')['incompatible']
    call(wrist, 'detect', 'profile')
    req.camera_topic = '/rebot_arm_rs/camera/image_raw/compressed'
    call(wrist, 'sample', 'camera')


def test_on_demand_check_needs_no_joint_feedback(wrist):
    service, cam, request = wrist
    img = cam.latest_frame[-1]
    img[:] = 255
    grid = (np.indices((7, 10)).sum(0) % 2 * 255).astype(np.uint8)
    img[100:380, 120:520] = cv2.cvtColor(cv2.resize(grid, (400, 280), interpolation=0), cv2.COLOR_GRAY2BGR)
    assert call(wrist, 'check')['count'] == 0
    call(wrist, 'sample', 'no_joints')
    deliver(service.feedback)
    assert call(wrist, 'sample')['count'] == 1
    call(wrist, 'sample', 'duplicate')
    request.square_mm = 19.
    call(wrist, 'sample', 'board_changed')
    assert call(wrist, 'undo')['count'] == 0
    cam.latest_frame = (8., time.monotonic(), img)
    call(wrist, 'sample', 'frame')
    cam.latest_frame = None
    call(wrist, 'check', 'frame')


@pytest.fixture
def sample_at(wrist, monkeypatch):
    service, camera, req = wrist
    points = np.mgrid[1:10, 1:7].T.reshape(-1, 2).astype(np.float32) * 30.125
    monkeypatch.setattr('rebotarmcontroller.wrist.service.corners', lambda image: points)
    deliver(service.feedback)
    req.square_mm, req.board_height_mm = 19.75, 2.5

    def sample(i, expected='ok', size=(640, 480)):
        image = np.zeros((size[1], size[0], 3), np.uint8)
        camera.latest_frame = 9.95, time.monotonic(), image
        if camera.device.rgbd:
            camera.latest_frame += (Mock(metres=image[:, :, 0],
                                         intrinsic=np.array([[600., 0, 320], [0, 600., 240], [0, 0, 1]]),
                                         distortion=np.zeros(5)),)
        service.arm.fk.return_value = transform([0, 0, .1*i], [.3, .02*i, .3])
        return call(wrist, 'sample', expected)

    return sample


def test_resume_preserves_board_and_deduplicates_without_changing_verified_profile(wrist, sample_at):
    service, camera, req = wrist
    original = profile(wrist)
    assert sample_at(1)['count'] == 1
    state = sample_at(2)
    assert state['count'] == 2
    path, = service.profiles.root.glob('*.samples.json')
    raw = path.read_bytes()
    for n in range(16):  # evict the in-memory session
        req.session_id = f'page-{n}'
        assert call(wrist, 'status') == state
    sample_at(2, 'duplicate')
    sample_at(3, 'board_changed', size=(800, 600))
    req.board_height_mm = 3.
    sample_at(3, 'board_changed')
    assert path.read_bytes() == raw
    req.board_height_mm = 2.5
    assert call(wrist, 'undo')['count'] == 1
    service.sessions.clear()
    assert call(wrist, 'status')['board'] == [19.75, 2.5]
    assert sample_at(2)['count'] == 2
    assert call(wrist, 'reset')['board'] is None
    service.sessions.clear()
    assert call(wrist, 'status')['count'] == 0 and not path.exists()
    assert service.profiles.load(camera.device, service.arm.version)[1] == original
    assert sample_at(3)['count'] == 1
    assert call(wrist, 'undo')['count'] == 0 and not path.exists()


def test_progress_follows_rgbd_serial_but_never_another_camera_mount_or_namespace(wrist, sample_at):
    service, camera, req = wrist

    def plug(key, serial):
        camera.instance_id += 1
        camera.device = replace(camera.device, key=key, path=f'/dev/video{camera.instance_id}',
                                rgbd=True, serial=serial)
        service.hub.devices = [camera.device]
        service.hub.cameras = {key: camera}
        req.camera_topic = f'{service.hub.prefix}/cameras/usb_{key}/image_raw/compressed'

    plug('d1', '101')
    original = sample_at(1)
    req.mount = 'fixed'
    assert call(wrist, 'status')['count'] == call(wrist, 'reset')['count'] == 0
    req.mount = 'wrist'
    plug('d2', '101')
    assert call(wrist, 'status') == original
    plug('d2', '202')
    assert call(wrist, 'status')['count'] == 0
    sample_at(2)
    plug('d1', '101')
    assert call(wrist, 'status') == original
    saved = service.profiles
    service.profiles = Profiles('/another_robot', saved.root.parent)
    assert call(wrist, 'status')['count'] == 0
    service.profiles = saved
    assert call(wrist, 'status') == original


def test_stale_tabs_cannot_revert_or_erase_progress(wrist, sample_at):
    _, _, req = wrist
    before = sample_at(1)
    req.session_id = 'other'
    assert call(wrist, 'status') == before
    req.revision = before['sample_revision']
    after = sample_at(2)
    req.session_id = 'tab'
    for op in ('sample', 'undo', 'reset', 'solve', 'verify'):
        call(wrist, op, 'samples_changed')
    req.revision = ''
    call(wrist, 'reset', 'samples_changed')
    assert call(wrist, 'status') == after
    req.revision = after['sample_revision']
    assert call(wrist, 'undo')['count'] == 1


def test_failed_write_keeps_last_committed_samples(wrist, sample_at, monkeypatch):
    service, _, _ = wrist
    sample_at(1)
    before = sample_at(2)
    path, = service.profiles.root.glob('*.samples.json')
    raw = path.read_bytes()
    with monkeypatch.context() as patch:
        patch.setattr(type(path), 'replace', Mock(side_effect=OSError('disk full')))
        sample_at(3, 'samples_io')
        call(wrist, 'undo', 'samples_io')
    assert path.read_bytes() == raw and not list(path.parent.glob('*.tmp'))
    assert call(wrist, 'status') == before
    assert sample_at(3)['count'] == 3


def test_sdk_model_persists_and_a_changed_lens_or_moved_board_cannot_be_appended(wrist, monkeypatch):
    from test_wrist_calibration import K, DIST, observations
    from rebotarmcontroller.realsense import AlignedDepth
    service, camera, request = wrist
    camera.device = replace(camera.device, name='RealSense D435i', rgbd=True, serial='sdk')
    service.hub.devices = [camera.device]
    samples = list(observations())
    deliver(service.feedback)

    def frame(i, shift=0, k=K):
        camera.latest_frame = (9.95, time.monotonic(), np.zeros((480, 640, 3), np.uint8),
                               AlignedDepth(np.ones((480, 640)), k, DIST))
        service.arm.fk.return_value = samples[i].base_tcp
        monkeypatch.setattr('rebotarmcontroller.wrist.service.corners',
                            lambda _: samples[i].pixels + np.float32([shift, 0]))

    for i in range(12):
        frame(i)
        call(wrist, 'sample')
    path, = service.profiles.root.glob('*.samples.json')
    raw = path.read_bytes()
    assert json.loads(raw)['colour_lens']['distortion'] == DIST.tolist()
    service.sessions.clear()
    state = call(wrist, 'status')
    assert state['coverage']['axis_deg'] > 5
    changed = K.copy()
    changed[0, 2] += 2
    frame(12, k=changed)
    call(wrist, 'sample', 'depth_lens')
    call(wrist, 'solve', 'depth_lens')
    frame(0, shift=28)
    call(wrist, 'sample', 'board_shift')
    frame(12)
    draft = call(wrist, 'solve')['draft']
    assert draft['metrics']['lens_source'] == 'sdk'
    frame(12, k=changed)
    call(wrist, 'verify', 'depth_lens')
    frame(12, shift=30)
    request.operation = 'verify'
    failure = service.handle(request, WristVision.Response())
    assert not failure.success and failure.message == 'verification'
    details = json.loads(failure.data_json)['diagnostics']
    assert details['verify_mm'] > 4 and details['nearest_deg'] > 0
    assert call(wrist, 'status')['draft'] == draft and path.read_bytes() == raw
    assert not service.profiles.path(camera.device.key).exists()
    frame(12)
    assert call(wrist, 'verify')['saved']['metrics']['verify_mm'] < 1.5
    assert not path.exists()


def test_resume_full_set_allows_undo_and_never_wraps_around(wrist, sample_at):
    service, _, _ = wrist
    for i in range(36):
        assert sample_at(i)['count'] == i+1
    service.sessions.clear()
    sample_at(36, 'full')
    assert call(wrist, 'status')['count'] == 36
    assert call(wrist, 'undo')['count'] == 35
    assert sample_at(36)['count'] == 36


@pytest.mark.parametrize('corruption', ['json', 'model', 'device', 'pattern', 'pixels', 'pose', 'size',
                                        'duplicate', 'nonfinite', 'oversized'])
def test_corrupt_progress_is_preserved_until_explicit_reset(wrist, sample_at, corruption):
    service, _, req = wrist
    sample_at(1)
    path, = service.profiles.root.glob('*.samples.json')
    doc = json.loads(path.read_text())
    row = doc['samples'][0]
    if corruption == 'pixels':
        row['pixels'].pop()
    elif corruption == 'pose':
        row['base_tcp'][0][0] = -1.
    elif corruption == 'nonfinite':
        row['pixels'][0][0] = float('nan')
    elif corruption == 'duplicate':
        doc['samples'].append(row)
    elif corruption in ('model', 'device', 'pattern', 'size'):
        doc[corruption] = 'wrong'
    raw = {'json': '{', 'oversized': ' ' * 530000}.get(corruption, json.dumps(doc))
    path.write_text(raw)
    state = call(wrist, 'status')
    assert state['samples_invalid'] and state['count'] == 0
    sample_at(2, 'samples_invalid')
    call(wrist, 'detect', 'samples_invalid')
    assert path.read_text() == raw
    req.revision = state['sample_revision']
    assert not call(wrist, 'reset')['samples_invalid']
    assert not path.exists()


def setup_plan(wrist):
    service, camera, request = wrist
    profile(wrist)
    deliver(service.feedback)
    frame = np.full((480, 640, 3), 192, np.uint8)
    cv2.rectangle(frame, (272, 211), (368, 269), (0, 0, 190), -1)
    camera.latest_frame = (9.94, time.monotonic(), frame)
    detection = call(wrist, 'detect')
    assert len(detection['targets']) == 1
    request.revision = detection['revision']
    call(wrist, 'plan', 'frame')
    camera.latest_frame = (9.95, time.monotonic(), frame)
    plan = call(wrist, 'plan')
    request.revision = plan['revision']
    camera.latest_frame = (9.96, time.monotonic(), frame)
    return plan


def test_checked_plan_requires_new_frame_and_is_single_use(wrist):
    service, camera, req = wrist
    plan = setup_plan(wrist)
    call(wrist, 'recheck', 'expired')
    approval = call(wrist, 'confirm')
    assert approval['plan'] == plan['plan']
    call(wrist, 'confirm', 'expired')
    req.revision = approval['revision']
    call(wrist, 'recheck', 'frame')
    camera.latest_frame = (9.97, time.monotonic(), camera.latest_frame[-1])
    assert call(wrist, 'recheck')['plan'] == plan['plan']
    call(wrist, 'recheck', 'expired')
    service.arm.plan.assert_called_once()


@pytest.mark.parametrize('change, code', [('size', 'expired'), ('image', 'shift'), ('calibration', 'expired'),
                                          ('session', 'expired'), ('unplug', 'camera'), ('resolution', 'resolution'),
                                          ('pose', 'moved'), ('age', 'expired')])
def test_invalidated_plan_is_not_returned(wrist, change, code):
    service, camera, req = wrist
    setup_plan(wrist)
    if change == 'size':
        req.height_mm += 2
    if change == 'image':
        camera.latest_frame[-1][:] = 0
    if change == 'calibration':
        profile(wrist)
    if change == 'session':
        req.session_id = 'other'
    if change == 'unplug':
        service.hub.devices = []
    if change == 'resolution':
        camera.latest_frame = (9.96, time.monotonic(), np.zeros((240, 320, 3), np.uint8))
    if change == 'pose':
        service.feedback.match = lambda *_: np.ones(6)
    if change == 'age':
        next(iter(service.sessions.values())).observed_at -= 60.
    call(wrist, 'confirm', code)


@pytest.mark.parametrize('field, invalid', [
    ('metrics', {'verify_px': 0, 'rms_px': 0, 'verify_mm': 0}),
    ('metrics', {'count': 12, 'rms_px': 0, 'verify_px': 0, 'verify_mm': 0, 'max_mm': 8, 'fit_px': 1}),
    ('distortion', [0, 0, 0, 0, float('nan')]),
    ('intrinsic', [[500, 0, 320], [0, 0, 240], [0, 0, 1]]),
    ('size', [640, 480, 3]),
    ('tcp_camera', [[10**400]]),
])
def test_corrupt_profiles_do_not_allow_motion_or_break_preview(wrist, field, invalid):
    service, camera, _ = wrist
    profile(wrist)
    path = service.profiles.path(camera.device.key)
    saved = json.loads(path.read_text())
    saved['calibration'][field] = invalid
    path.write_text(json.dumps(saved))
    assert call(wrist, 'status')['incompatible']
    call(wrist, 'detect', 'profile')
    assert call(wrist, 'reset')['saved'] is None
    profile(wrist)
    assert call(wrist, 'status')['saved']['metrics']['count'] == 12


def test_failed_processing_is_isolated_to_the_request(wrist):
    service, _, _ = wrist
    service.profiles.load = Mock(side_effect=[AttributeError('bad model'), (None, '')])
    call(wrist, 'status', 'processing')
    assert call(wrist, 'status')['saved'] is None
    service.hub.get_logger.return_value.warning.assert_called_once()


@pytest.mark.parametrize('interrupt', [False, True], ids=['continuous', 'resumed'])
def test_usb_pixels_to_reviewed_rs_grasp_with_no_motion_publishers(wrist, interrupt, monkeypatch):
    """Render measured poses through a known lens; give the service only BGR and J1–6."""
    from rebotarmcontroller.wrist.planning import Arm

    service, camera, request = wrist
    arm = service.arm = Arm()
    k = np.array([[482., 0, 322.], [0, 483., 237.], [0, 0, 1.]])
    dist = np.array([-.08, .02, .0003, 0., 0.])
    mount = transform([0., .56, 0.], [-.11, 0., .073])
    mount[:3, :3] = mount[:3, :3] @ np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
    board = transform(np.diag([1., -1., -1.]), [.29, -.018, 0.])
    poses = [
        [-.261, 1.216, 1.301, -1.209, .015, 1.094],
        [.158, 1.181, 1.122, -1.121, .384, 1.593],
        [.035, 1.289, 1.484, -1.376, .279, 1.155],
        [.170, 1.283, 1.424, -1.423, .424, 1.628],
        [.471, 1.376, 1.331, -1.356, .517, 1.598],
        [.423, 1.251, 1.322, -1.429, .578, 1.894],
        [.288, 1.412, 1.316, -1.460, .376, 2.281],
        [.543, 1.302, 1.224, -1.392, .543, 1.973],
        [.352, 1.429, 1.382, -1.481, .474, 1.640],
        [.604, 1.012, 1.007, -1.321, .693, 1.723],
        [-.149, 1.311, 1.485, -1.335, .150, 1.207],
        [.271, 1.328, 1.410, -1.361, .378, 1.481],
        [.363, 1.218, 1.163, -1.306, .399, 1.780],
    ]

    def capture(t, q, on_board=True):
        # Independent metric vertices, without using the corner or block models.
        cam = np.linalg.inv(arm.fk(np.array(q)) @ mount)
        image = np.full((1440, 1920, 3), 215, np.uint8)

        def polygon(pose, xyz, colour):
            r, tr = cv2.Rodrigues(pose[:3, :3])[0], pose[:3, 3]
            uv = cv2.projectPoints(np.array(xyz, float), r, tr, k, dist)[0]
            hull = cv2.convexHull(np.rint(3*uv).astype(np.int32))
            cv2.fillConvexPoly(image, hull, colour, cv2.LINE_AA)

        if on_board:
            for i in range(10):
                for j in range(i % 2, 7, 2):
                    polygon(cam @ board, [[(i+a-5)*.02, (j+b-3.5)*.02, 0]
                                          for a in range(2) for b in range(2)], (16, 18, 20))
        else:
            polygon(cam @ transform([0, 0, .17], [.30, -.012, 0.]),
                    [[x, y, z] for x in (-.029, .029) for y in (-.0175, .0175)
                     for z in (0., .04)], (45, 46, 215))
        frame = cv2.resize(image, (640, 480), interpolation=cv2.INTER_AREA)
        camera.latest_frame = t-.05, time.monotonic(), frame
        service.hub.get_clock.return_value.now.return_value.nanoseconds = t*10**9
        msg = JointState(name=[f'joint{i}' for i in range(1, 7)], position=q)
        msg.header.stamp.sec = t-1
        for i in range(50, 100):
            msg.header.stamp.nanosec = i*10_000_000
            service.feedback.record(msg)

    for i, q in enumerate(poses[:12]):
        capture(10+i, q)
        assert call(wrist, 'sample')['count'] == i+1
        if interrupt and i == 6:
            request.session_id = 'refreshed'
            state = call(wrist, 'status')
            assert state['count'] == 7 and state['board'] == [20., 0.]
            service.hub.devices = []
            call(wrist, 'status', 'camera')
            camera.instance_id += 1
            service.hub.devices = [camera.device]
            assert call(wrist, 'status') == state
            previous = service
            service = WristService(previous.hub)
            service.arm = arm
            service.profiles = previous.profiles
            wrist = service, camera, request
            assert call(wrist, 'status') == state
    assert call(wrist, 'solve')['draft']['metrics']['rms_px'] < .5
    if interrupt:
        # The measurements can be reused. A new session must fit them again
        # and independently verify the fit before the first profile is saved.
        request.session_id = 'after_fit'
        state = call(wrist, 'status')
        assert state['count'] == 12 and state['draft'] is None and state['saved'] is None
        capture(22, poses[-1])
        call(wrist, 'verify', 'unverified')
        call(wrist, 'solve')
        capture(22, poses[1])
        call(wrist, 'verify', 'duplicate')
        assert call(wrist, 'status')['count'] == 12
        # A failed verified-profile write must leave a retryable, unverified fit.
        with monkeypatch.context() as patch:
            patch.setattr('rebotarmcontroller.wrist.service.atomic_json', Mock(side_effect=OSError('full')))
            capture(22, poses[-1])
            call(wrist, 'verify', 'processing')
        state = call(wrist, 'status')
        assert state['count'] == 12 and state['saved'] is None
        assert 'verify_mm' not in state['draft']['metrics']
    call(wrist, 'detect', 'unverified')
    capture(22, poses[-1])
    checked = call(wrist, 'verify')['saved']
    np.testing.assert_allclose(checked['tcp_camera'], mount, atol=.005)
    request.session_id = 'next_browser'
    assert not list(service.profiles.root.glob('*.samples.json'))
    assert call(wrist, 'status')['count'] == 0
    request.length_mm, request.width_mm = 58., 35.
    observation_pose = [0., .73315, .91773, -1.06458, 0., 0.]
    for t, op in enumerate(['detect', 'plan', 'confirm', 'recheck'], 23):
        capture(t, observation_pose, False)
        data = call(wrist, op)
        request.revision = data['revision']
        assert len(data['targets']) == 1
        obj = data['targets'][0]
        np.testing.assert_allclose([obj['x'], obj['y'], obj['z']], [.30, -.012, .02], atol=.0015)
    goal = arm.fk(np.array(data['plan']['down'][-1]))
    np.testing.assert_allclose(goal[:3, 3], [.30, -.012, .016], atol=.0015)
    assert data['revision'] == ''
