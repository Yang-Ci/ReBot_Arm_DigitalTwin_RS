"""Offline wrist-store transactions. No node, camera, websocket or action server."""
import json
import time
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
from rebotarm_msgs.srv import WristVision
from sensor_msgs.msg import JointState

from rebotarmcontroller.usb_camera import Device
from rebotarmcontroller.wrist.blocks import Block
from rebotarmcontroller.wrist.calibration import Calibration, Rejected, transform
from rebotarmcontroller.wrist.planning import Arm
from rebotarmcontroller.wrist.service import Profiles, WristService
from rebotarmcontroller.wrist.storage import Layout, assign


VIEW = np.array([0., .73315, .91773, -1.06458, 0., 0.])
RED = Block('red', 'box', .05, .035, .04)
BLUE = Block('blue', 'box', .032, .032, .045)
YELLOW = Block('yellow', 'cylinder', .036, .036, .035)
BLOCKS = [RED, BLUE, YELLOW]
START = [(.213, -.12), (.210, 0.), (.208, .12)]
DEST = [(.33, -.12), (.33, 0.), (.33, .12)]


@pytest.fixture(scope='module')
def arm():
    return Arm()


class Rig:
    def __init__(self, arm, root):
        device = Device('/dev/video12', 'UVC', 'd1', False)
        self.camera = Mock(device=device, instance_id=1)
        hub = Mock(prefix='/rebot_arm_rs', devices=[device], cameras={'d1': self.camera})
        self.service = WristService(hub)
        self.service.arm = arm
        self.service.profiles = Profiles(hub.prefix, root)
        self.req = WristVision.Request(camera_topic=hub.prefix+'/cameras/usb_d1/image_raw/compressed',
                                       session_id='web')
        mount = transform([0., .56, 0.], [-.11, 0., .073])
        mount[:3, :3] = mount[:3, :3] @ np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
        self.cal = Calibration(
            (640, 480), 20., 0., np.array([[482., 0, 322.], [0, 483., 237.], [0, 0, 1.]]),
            np.array([-.08, .02, .0003, 0., 0.]), mount,
            transform(np.diag([1., -1., -1.]), [.29, -.018, 0.]),
            dict(count=12, rms_px=.19, max_mm=1.5, fit_px=.40, verify_mm=.7, verify_px=.16))
        self.profile = self.service.profiles.save(device, arm.version, self.cal)
        self.t = 10
        self.objects = []
        self.call('status', q=None)

    def render(self, q):
        cam = np.linalg.inv(self.service.arm.fk(q) @ self.cal.tcp_camera)
        frame = np.full((1440, 1920, 3), 204, np.uint8)
        for block, (x, y) in self.objects:
            if block.shape == 'box':
                rim = np.array([(i*block.length/2, j*block.width/2) for i in (-1, 1) for j in (-1, 1)])
            else:
                t = np.arange(96)*np.pi/48
                rim = np.c_[np.sin(t), np.cos(t)] * block.width/2
            pts = np.array([(a, b, c) for a, b in rim for c in (0., block.height)])
            pose = cam @ transform([0., 0., .11], [x, y, self.cal.table_z(x, y)])
            uv = cv2.projectPoints(pts, cv2.Rodrigues(pose[:3, :3])[0], pose[:3, 3],
                                   self.cal.intrinsic, self.cal.distortion)[0]
            colour = dict(red=(30, 30, 212), blue=(190, 75, 52), yellow=(32, 224, 232))[block.color]
            cv2.fillConvexPoly(frame, cv2.convexHull(np.rint(uv*3).astype(np.int32)), colour, cv2.LINE_AA)
        return cv2.resize(frame, (640, 480), interpolation=cv2.INTER_AREA)

    def capture(self, q):
        self.t += 1
        self.camera.latest_frame = self.t-.05, time.monotonic(), self.render(q)
        self.service.hub.get_clock.return_value.now.return_value.nanoseconds = self.t * 10**9
        msg = JointState(name=[f'joint{i}' for i in range(1, 7)], position=list(q))
        msg.header.stamp.sec = self.t-1
        for i in range(50, 100):
            msg.header.stamp.nanosec = i*10_000_000
            self.service.feedback.record(msg)

    def call(self, op, expected='ok', q=VIEW):
        if q is not None:
            self.capture(q)
        self.req.operation = op if op == 'status' else 'storage_' + op
        result = self.service.handle(self.req, WristVision.Response())
        assert result.message == expected, self.service.hub.get_logger().warning.call_args
        assert result.success == (expected == 'ok')
        assert not self.service.hub.create_publisher.called
        assert not self.service.hub.create_client.called
        if result.success:
            data = json.loads(result.data_json)
            self.req.revision = data.get('storage', data)['revision']
            return data

    def slot(self, i=0, block=RED, expected='ok', xy=None):
        self.req.color = block.color
        self.req.shape = block.shape
        self.req.length_mm = block.length*1000.
        self.req.width_mm = block.width*1000.
        self.req.height_mm = block.height*1000.
        q = self.service.arm.inverse(VIEW, transform([0., np.pi/2, 0.], [*(xy or DEST[i]), .058]))
        return self.call('slot', expected, q=q)

    def setup(self, blocks=(RED,)):
        self.call('observe')
        for i, block in enumerate(blocks):
            self.slot(i, block)
        self.objects = list(zip(blocks, START))

    def pick(self):
        self.call('begin')
        plan = self.call('scan')['plan']
        self.call('confirm')
        self.call('recheck')
        return plan


@pytest.fixture
def rig(arm, tmp_path):
    return Rig(arm, tmp_path)


def test_three_colours_from_measured_joints_and_pixels_to_verified_storage(rig, arm):
    rig.setup(BLOCKS)
    rig.req.session_id = 'reloaded'
    layout = rig.call('status')['storage']
    np.testing.assert_allclose(layout['xyz'], arm.fk(VIEW)[:3, 3])
    assert len(layout['slots']) == 3
    preview = rig.call('preview')
    assert len(preview['jobs']) == 3
    assert {part['number'] for part in preview['targets']} == {1, 2, 3}
    start = VIEW.copy()
    start[0] = .13
    path = rig.call('begin', q=start)['transit']
    np.testing.assert_allclose(path, [start, VIEW])
    for i, block in enumerate(BLOCKS):
        scan = rig.call('scan')
        assert scan['completed'] == scan['placed'] == i
        assert len(scan['jobs']) == 3-i
        assert scan['jobs'][0]['slot'] == i
        plan = scan['plan']
        assert plan['width_m'] == block.width and plan['lift_index'] == 0
        assert plan['down'][0] == plan['transfer'][0]
        assert plan['transfer'][-1] == plan['place'][0]
        pick = arm.fk(plan['down'][-1])
        drop = arm.fk(plan['place'][-1])
        np.testing.assert_allclose(pick[:2, 3], START[i], atol=.001)
        np.testing.assert_allclose(drop[:2, 3], DEST[i], atol=.0003)
        assert drop[2, 3] - pick[2, 3] == pytest.approx(.002, abs=.0001)
        for q in plan['transfer']:
            tcp = arm.fk(q)
            assert tcp[2, 3] - pick[2, 3] > .065
            np.testing.assert_allclose(tcp[:3, :3], pick[:3, :3], atol=.0005)
        rig.call('confirm')
        rig.call('recheck')
        rig.call('release', q=plan['place'][-1])
        rig.objects[i] = block, DEST[i]
        result = rig.call('verify')
        assert result['completed'] == result['placed'] == i+1
    assert result['revision'] == '' and result['jobs'] == []
    rig.call('scan', 'expired')
    rig.call('status')
    rig.call('begin')
    done = rig.call('scan')
    assert done['placed'] == 3 and not done['jobs'] and 'plan' not in done


def test_layout_is_bound_to_camera_calibration_and_prevents_lost_edits(rig):
    rig.call('begin', 'no_observation')
    rig.call('observe')
    old = rig.req.revision
    saved = rig.slot()['storage']
    rig.req.revision = old
    rig.call('remove', 'layout_changed')
    rig.req.revision = saved['revision']
    rig.slot(0, RED, 'slot_close')
    rig.slot(1, Block('red', 'box', .05, .032, .04), 'slot_size')
    rig.slot(0, RED, 'slot_view', (.23, -.21))
    assert len(rig.call('status')['storage']['slots']) == 1
    rig.call('remove')
    assert rig.call('status')['storage']['slots'] == []
    rig.slot()
    rig.service.profiles.save(rig.camera.device, rig.service.arm.version, rig.cal)
    rig.call('begin', 'layout_changed')
    assert rig.call('status')['storage']['xyz'] is None
    rig.call('begin', 'no_observation')


def test_corrupt_teaching_cannot_move_and_can_be_replaced(rig):
    rig.setup()
    path = rig.service.profiles.layout_path(rig.camera.device)
    path.write_text('{"observation": [1,2,3], "profile_id": "' + rig.profile + '"}')
    rig.call('begin', 'layout_invalid')
    assert rig.call('status')['storage']['invalid']
    assert rig.call('observe')['storage']['slots'] == []


def test_return_to_view_checks_clearance_and_cannot_start_a_batch(rig, arm):
    rig.setup()
    low = arm.inverse(VIEW, transform([0., np.pi/2, 0.], [.29, 0., .025]))
    rig.call('view', 'clearance', q=low)
    rig.call('begin', 'clearance', q=low)
    start = VIEW.copy()
    start[0] = .18
    np.testing.assert_allclose(rig.call('view', q=start)['transit'], [start, VIEW])
    rig.call('scan', 'expired')
    assert len(rig.call('preview')['jobs']) == 1


def test_empty_view_and_occupied_or_ambiguous_destinations(rig):
    rig.setup()
    rig.objects.clear()
    rig.call('begin')
    empty = rig.call('scan')
    assert empty['targets'] == empty['jobs'] == [] and not empty['revision']
    rig.call('status')
    rig.objects = [(RED, START[0]), (RED, DEST[0])]
    rig.call('preview', 'no_slot')
    rig.objects = [(RED, (.31, -.12))]
    rig.call('preview', 'slot_occupied')
    rig.objects = [(BLUE, DEST[0])]
    rig.call('preview', 'unknown_part')
    rig.objects = [(Block('red', 'box', .078, .052, .04), START[0])]
    rig.call('preview', 'uncertain')
    rig.slot(1, BLUE)
    rig.objects = [(BLUE, DEST[0])]
    rig.call('preview', 'slot_occupied')
    moved = VIEW.copy()
    moved[0] += .02
    rig.call('preview', 'not_at_view', q=moved)


def test_multiple_same_colour_parts_need_distinct_clear_positions(rig):
    rig.setup([RED, RED])
    preview = rig.call('preview')
    assert sorted(job['slot'] for job in preview['jobs']) == [0, 1]
    rig.objects[1] = RED, DEST[1]
    preview = rig.call('preview')
    assert len(preview['jobs']) == preview['placed'] == 1
    assert preview['jobs'][0]['slot'] == 0
    with pytest.raises(Rejected, match='parts_close'):
        assign([dict(x=.2, y=0., color='red'), dict(x=.2, y=.065, color='red')],
               [dict(x=x, y=y, color='red') for x, y in DEST[:2]], [RED, RED], [RED, RED])


@pytest.mark.parametrize('issue, result', [
    ('moved', 'shift'), ('missing', 'shift'), ('new', 'no_slot'), ('stale', 'frame'),
    ('source', 'expired'), ('other_page', 'expired'), ('edited', 'layout_changed'),
    ('replay', 'expired'), ('timeout', 'expired'), ('pose', 'moved')])
def test_second_frame_must_match_the_exact_batch_and_pose(rig, issue, result):
    rig.setup()
    rig.call('begin')
    rig.call('scan')
    revision = rig.req.revision
    rig.call('confirm')
    q = VIEW.copy()
    if issue == 'moved':
        rig.objects[0] = RED, (.225, -.12)
    if issue == 'missing':
        rig.objects.clear()
    if issue == 'new':
        rig.objects.append((RED, START[1]))
    if issue == 'stale':
        q = None
    if issue == 'source':
        rig.camera.instance_id += 1
    if issue == 'other_page':
        rig.req.session_id = 'new tab'
    if issue == 'edited':
        path = rig.service.profiles.layout_path(rig.camera.device)
        Layout.load(path, rig.profile).save(path)
    if issue == 'replay':
        rig.req.revision = revision
    if issue == 'timeout':
        next(iter(rig.service.sessions.values())).batch.deadline = 0.
    if issue == 'pose':
        q[0] = .006
    rig.call('recheck', result, q=q)
    rig.call('release', 'expired')


def test_auto_scan_preflights_later_destinations_even_without_preview(rig, monkeypatch):
    rig.setup([RED, BLUE])
    original = rig.service.arm.storage_plan

    def unreachable(start, cal, target, block, slot, tallest):
        if block.color == 'blue':
            raise Rejected('unreachable')
        return original(start, cal, target, block, slot, tallest)

    monkeypatch.setattr(rig.service.arm, 'storage_plan', unreachable)
    rig.call('begin')
    rig.call('scan', 'unreachable')
    rig.call('confirm', 'expired')


@pytest.mark.parametrize('issue', ['wrong_pose', 'tip_error', 'absent', 'unchanged', 'wrong_location', 'other_moved'])
def test_no_release_away_from_slot_or_false_success(rig, issue):
    rig.setup([RED, BLUE])
    plan = rig.pick()
    if issue == 'wrong_pose':
        rig.call('release', 'position')
    elif issue == 'tip_error':
        # Each joint is inside the 5 mrad limit but combined TCP error is too large.
        off = np.array(plan['place'][-1]) + .0048 * np.array([1, 1, -1, -1, -1, -1])
        rig.call('release', 'position', q=off)
    else:
        rig.call('release', q=plan['place'][-1])
        if issue == 'absent':
            rig.objects.pop(0)
        if issue == 'wrong_location':
            rig.objects[0] = RED, (.235, -.12)
        if issue == 'other_moved':
            rig.objects = [(RED, DEST[0]), (BLUE, (.209, .022))]
        rig.call('verify', 'release_failed')
    rig.call('scan', 'expired')
