"""Ray-cast RGB-D fixtures for both mounts. No device, ROS graph or motors."""
from base64 import b64decode
from dataclasses import replace
import json
import time

import cv2
import numpy as np
import pytest

from rebotarm_msgs.srv import WristVision
from rebotarmcontroller.realsense import AlignedDepth
from rebotarmcontroller.wrist.calibration import Rejected, transform
from rebotarmcontroller.wrist.depth import reconstruct
from rebotarmcontroller.wrist.planning import Arm
from test_wrist_storage import BLOCKS, DEST, RED, Rig, START, VIEW


FIXED = transform([.08, -.12, -.20], [.268, -.045, .535]) @ transform(np.diag([1., -1., -1.]), [0]*3)
COLOURS = dict(red=(30, 30, 212), blue=(190, 75, 52), yellow=(32, 224, 232), grey=(110, 110, 110))
REFERENCE = [210., 32., 370., 32., 210., -68.]


def raycast(cal, pose, objects, *, yaw=.11, noise=.0004, table=0., board=False, seed=42):
    """Analytic ray/box and ray/cylinder intersections, including visible sides."""
    width, height = cal.size
    v, u = np.indices((height, width), dtype=np.float32)
    xy = cv2.undistortPoints(np.stack((u, v), axis=-1).reshape(-1, 2), cal.intrinsic, cal.distortion)
    rays = np.c_[xy.reshape(-1, 2), np.ones(u.size, np.float32)] @ pose[:3, :3].T.astype('f')
    origin = pose[:3, 3].astype('f')
    z = (table-origin[2])/rays[:, 2]
    bgr = np.full((len(z), 3), [175, 185, 197], np.uint8)
    for block, center in objects:
        rotation = transform([0, 0, yaw], [0]*3)[:3, :3].astype('f')
        start = (origin - np.array([*center, table], 'f')) @ rotation
        dx, dy, dz = (rays @ rotation).T
        if block.shape == 'box':
            with np.errstate(divide='ignore'):
                x1, x2 = (-block.length/2-start[0])/dx, (block.length/2-start[0])/dx
                y1, y2 = (-block.width/2-start[1])/dy, (block.width/2-start[1])/dy
            enter = np.maximum(np.minimum(x1, x2), np.minimum(y1, y2))
            leave = np.minimum(np.maximum(x1, x2), np.maximum(y1, y2))
        else:
            a = dx*dx + dy*dy
            b = dx*start[0]+dy*start[1]
            c = start[0]**2 + start[1]**2 - (block.width/2)**2
            with np.errstate(invalid='ignore', divide='ignore'):
                disc = np.sqrt(b*b - a*c)
                enter, leave = (-b-disc)/a, (-b+disc)/a
        hit = np.maximum(enter, (block.height-start[2])/dz)
        show = (hit < leave) & (hit < z) & (hit > 0.)
        bgr[show] = COLOURS[block.color]
        z[show] = hit[show]
    frame = bgr.reshape(height, width, 3)
    if board:
        canvas = np.full((height*3, width*3, 3), 236, np.uint8)
        board_cam = np.linalg.inv(pose) @ cal.base_board
        for i in range(10):
            for j in range(i % 2, 7, 2):
                vertices = np.array([[(i-5+x)*.02, (j-3.5+y)*.02, 0.] for x in (0, 1) for y in (0, 1)])
                uv = cv2.projectPoints(vertices, cv2.Rodrigues(board_cam[:3, :3])[0], board_cam[:3, 3],
                                       cal.intrinsic, cal.distortion)[0]
                cv2.fillConvexPoly(canvas, cv2.convexHull(np.rint(uv*3+1).astype(np.int32)), (18, 18, 18))
        frame = cv2.resize(canvas, cal.size, interpolation=cv2.INTER_AREA)
    if noise:
        z += np.random.default_rng(seed).normal(0., noise, z.shape)
    z = (np.round(z.reshape(height, width)*1000)*.001).astype(np.float32)
    return frame, AlignedDepth(z, cal.intrinsic, cal.distortion)


class DepthRig(Rig):
    def __init__(self, arm, root, *, fixed=False):
        super().__init__(arm, root)
        self.camera.device = replace(self.camera.device, rgbd=True, serial='offline', name='RealSense D435i')
        self.service.hub.devices = [self.camera.device]
        self.req.mount = 'fixed' if fixed else 'wrist'
        self.req.square_mm = 20.
        self.req.reference_xy_mm = REFERENCE
        self.board = False
        self.table = 0.
        self.modify = None
        self.fixed = fixed
        if fixed:
            self.cal = replace(self.cal, tcp_camera=None, base_camera=FIXED,
                               metrics=dict(self.cal.metrics, count=2, reference_xy_mm=REFERENCE))
            self.profile = self.service.profiles.save(self.camera.device, arm.version, self.cal)
        self.call('status')

    def render(self, q):
        pose = FIXED if self.fixed else self.service.arm.fk(q) @ self.cal.tcp_camera
        self.rgb, self.pair = raycast(self.cal, pose, self.objects, table=self.table, board=self.board, seed=self.t)
        if self.modify:
            self.modify(self.rgb, self.pair)
        return self.rgb

    def capture(self, q):
        super().capture(q)
        self.camera.latest_frame = self.t-.05, time.monotonic(), self.rgb, self.pair

    def request(self, op, expected='ok', q=VIEW):
        if q is not None:
            self.capture(q)
        self.req.operation = op
        response = self.service.handle(self.req, WristVision.Response())
        assert response.message == expected, self.service.hub.get_logger().warning.call_args
        assert response.success == (expected == 'ok')
        if response.success:
            data = json.loads(response.data_json)
            if 'revision' in data:
                self.req.revision = data['revision']
            return data


@pytest.fixture(scope='module')
def arm():
    return Arm()


@pytest.fixture(params=[False, True], ids=['wrist', 'fixed'])
def rig(arm, tmp_path, request):
    return DepthRig(arm, tmp_path, fixed=request.param)


def test_coloured_cloud_and_measured_boxes_and_cylinder(rig):
    rig.objects = list(zip(BLOCKS, START))
    data = rig.request('depth_scene')
    geo = data['depth']
    assert geo['issues'] == [] and len(data['targets']) == 3
    assert geo['mount'] == rig.req.mount
    cloud = geo['cloud']
    raw = b64decode(cloud['data'])
    assert 1000 < cloud['count'] <= 19200 and len(raw) == 9*cloud['count']
    records = np.frombuffer(raw, dtype=[('xyz', '<i2', 3), ('rgb', 'u1', 3)])
    assert np.max(abs(np.median(records['xyz'][:, 2]))) <= 1
    for block, xy in zip(BLOCKS, START):
        obj, = [t for t in data['targets'] if t['color'] == block.color]
        assert obj['shape'] == block.shape
        np.testing.assert_allclose([obj['x'], obj['y'], obj['z']], [*xy, block.height/2], atol=.001)
        np.testing.assert_allclose([obj[k+'_mm'] for k in ['length', 'width', 'height']],
                                   np.array([block.length, block.width, block.height])*1000, atol=1.8)
        if block.period:
            assert obj['yaw'] == pytest.approx(.11, abs=.035)
        points = records['xyz'][np.all(records['rgb'] == COLOURS[block.color][::-1], axis=1)]
        assert len(points) > 10 and abs(np.max(points[:, 2])-block.height*1000) <= 2.


def choose(rig, data, color='red'):
    index, = [i for i, item in enumerate(data['targets']) if item['color'] == color]
    selected = data['targets'][index]
    rig.req.target_index = index
    for key in ('color', 'shape', 'width_mm', 'length_mm', 'height_mm'):
        setattr(rig.req, key, selected[key])


@pytest.fixture
def nominal(arm, tmp_path):
    rig = DepthRig(arm, tmp_path, fixed=False)
    rig.service.profiles.path(rig.camera.device.key).unlink()
    rig.req.mount = 'urdf'
    rig.cal = replace(rig.cal, tcp_camera=arm.d435i_optical)
    rig.objects = [(RED, START[0])]
    return rig


def test_urdf_uses_colour_optical_frame_and_requires_an_independent_pick_reference(nominal, arm):
    rig = nominal
    # Independent of the ray caster. The stored attachment uses ROS optical axes.
    np.testing.assert_allclose(arm.d435i_optical[:3, 3], [-.112765, .032472, .094367], atol=.00001)
    np.testing.assert_allclose(arm.d435i_optical[:3, 2], [.86044, -.03144, -.50859], atol=.00001)
    status = rig.request('status')
    assert status['nominal'] and not status['saved'] and not status['draft']
    for op in ('sample', 'solve', 'verify', 'reset', 'storage_observe', 'storage_begin'):
        rig.request(op, 'operation')
    first = rig.request('depth_scene')
    assert first['depth']['mount'] == 'urdf' and not first['depth']['preview_only']
    choose(rig, first)
    plan = rig.request('plan')['plan']
    assert len(plan['down']) > 1
    for values in ([], [100., 0.], [np.nan, 0.]):
        rig.req.reference_xy_mm = values
        rig.request('confirm', 'urdf_reference')
    rig.req.reference_xy_mm = [213., -120.]
    assert rig.request('confirm')['plan'] == plan
    rig.req.reference_xy_mm = [213., -119.]
    rig.request('recheck', 'urdf_reference')
    rig.req.reference_xy_mm = [213., -120.]
    assert rig.request('recheck')['plan'] == plan
    rig.request('recheck', 'expired')
    rig.req.mount = 'wrist'
    rig.request('depth_scene', 'unverified')
    assert not list(rig.service.profiles.root.glob('*.json'))
    assert not rig.service.hub.create_publisher.called and not rig.service.hub.create_client.called


def test_urdf_display_fallback_returns_no_target_or_revision(nominal):
    rig = nominal
    first = rig.request('depth_scene')
    choose(rig, first)
    old = first['revision']
    rig.table = .025
    view = rig.request('depth_scene')
    assert view['depth']['preview_only'] and view['depth']['issues'] == ['depth_table']
    assert abs(view['depth']['table_mm']-25) < 1
    assert not view['targets'] and not view['revision'] and not view['depth']['objects']
    rig.req.revision = old
    rig.request('plan', 'expired')
    rig.capture(VIEW)
    rig.service.feedback.rows.clear()
    local = rig.request('depth_scene', q=None)
    assert local['depth']['frame'] == 'table' and local['depth']['preview_only']
    assert not local['targets'] and not local['revision']
    assert 1000 < local['depth']['cloud']['count'] <= 76800
    rig.request('confirm', 'expired')
    rig.camera.device = replace(rig.camera.device, name='RealSense D435')
    rig.service.hub.devices = [rig.camera.device]
    rig.request('depth_scene', 'urdf_camera')


def test_d435i_housing_collides_even_when_the_bare_arm_does_not(nominal, arm):
    import pinocchio as pin

    # Offline FK fixture. The camera case intersects the base, independent
    # of table height. The nominal geometry must not alter the bare model.
    q = np.array([-1.826082, 2.975879, .887568, -.819814, .639892, -2.961795])
    cal = replace(nominal.cal, metrics={'source': 'urdf'})
    with pytest.raises(Rejected, match='collision'):
        arm.check_clearance(q, .052, cal, .008)
    assert not pin.computeCollisions(arm.model, arm.data, arm.geometry, arm.geom_data,
                                     arm.qpos(q, .052), True)
    arm.check_clearance(VIEW, .052, cal, .008)


def test_urdf_without_a_nearby_plane_shows_raw_ranges_only(nominal):
    rig = nominal
    rig.capture(VIEW)
    rig.service.feedback.rows.clear()
    rig.pair.metres.fill(1.1)
    view = rig.request('depth_scene', q=None)
    geo = view['depth']
    assert geo['frame'] == 'camera' and geo['preview_only'] and geo['issues'] == ['local_view']
    assert not view['targets'] and not view['revision'] and geo['rms_mm'] is None
    records = np.frombuffer(b64decode(geo['cloud']['data']), dtype=[('xyz', '<i2', 3), ('rgb', 'u1', 3)])
    assert len(records) and (records['xyz'][:, 1] == 1100).all()
    rig.pair.metres.fill(0.)
    rig.request('depth_scene', 'depth_sparse', q=None)


def test_urdf_preview_cannot_cross_lenses_or_mounts(nominal):
    rig = nominal
    first = rig.request('depth_scene')
    choose(rig, first)
    rig.req.mount = 'fixed'
    rig.request('plan', 'unverified')
    rig.req.mount = 'urdf'
    rig.capture(VIEW)
    k = rig.pair.intrinsic.copy()
    k[0, 0] += 2
    rig.camera.latest_frame = (*rig.camera.latest_frame[:3], replace(rig.pair, intrinsic=k))
    rig.request('plan', 'depth_lens', q=None)


def test_scene_selection_direct_to_review_and_fresh_rechecks(rig, arm):
    rig.objects = list(zip(BLOCKS, START))
    first = rig.request('depth_scene')
    choose(rig, first)
    rig.request('plan', 'frame', q=None)
    preview = rig.request('plan')
    plan = preview['plan']
    assert 'depth' in preview and len(preview['targets']) == 1
    assert plan['above_z'] >= .089 and plan['width_m'] == pytest.approx(.035, abs=.002)
    tcp = arm.fk(plan['down'][-1])
    np.testing.assert_allclose(tcp[:2, 3], START[0], atol=.001)
    rig.req.target_index = 0
    for op in ('confirm', 'recheck'):
        fresh = rig.request(op)
        assert 'depth' not in fresh and fresh['plan'] == plan
    rig.request('recheck', 'expired')
    assert not rig.service.hub.create_publisher.called


def test_depth_reconstructs_every_storage_phase_and_drop(rig, arm):
    rig.setup(BLOCKS)
    preview = rig.call('preview')
    assert preview['depth']['cloud']['count'] > 1000
    assert len(preview['jobs']) == 3
    rig.call('begin')
    for i, block in enumerate(BLOCKS):
        scan = rig.call('scan')
        assert scan['depth']['mount'] == rig.req.mount and scan['jobs'][0]['slot'] == i
        plan = scan['plan']
        np.testing.assert_allclose(arm.fk(plan['down'][-1])[:2, 3], START[i], atol=.001)
        rig.call('confirm')
        rig.call('recheck')
        rig.call('release', q=plan['place'][-1])
        rig.objects[i] = block, DEST[i]
        result = rig.call('verify')
        assert result['completed'] == result['placed'] == i+1
    assert not result['jobs'] and not result['revision']


def test_fixed_board_registration_without_moving_the_arm(arm, tmp_path):
    rig = DepthRig(arm, tmp_path, fixed=True)
    rig.board = True
    rig.service.profiles.path(rig.camera.device.key).unlink()
    rig.service.feedback.rows.clear()
    rig.service.feedback.record = lambda _: None
    assert rig.request('check')['saved'] is None
    draft = rig.request('fixed_solve')['draft']
    assert draft['tcp_camera'] is None
    np.testing.assert_allclose(draft['base_camera'], FIXED, atol=.004)
    rig.request('fixed_verify', 'frame', q=None)
    verified = rig.request('fixed_verify')['saved']
    assert verified['metrics']['verify_mm'] < 2
    rig.board = False
    rig.objects = list(zip(BLOCKS, START))
    scene = rig.request('depth_scene')
    assert len(scene['targets']) == 3
    for t in scene['targets']:
        idx = [b.color for b in BLOCKS].index(t['color'])
        np.testing.assert_allclose([t['x'], t['y']], START[idx], atol=.002)


def test_reference_wrong_corner_or_changed_board_does_not_overwrite(arm, tmp_path):
    rig = DepthRig(arm, tmp_path, fixed=True)
    rig.board = True
    rig.req.reference_xy_mm = REFERENCE[:4] + [210., 132.]
    rig.request('fixed_solve', 'fixed_check')
    rig.req.reference_xy_mm = REFERENCE
    rig.request('fixed_solve')
    rig.cal.base_board[0, 3] += .015
    rig.request('fixed_verify', 'verification')
    rig.request('depth_scene', 'unverified')
    assert rig.request('reset')['saved'] is not None
    assert rig.service.profiles.load(rig.camera.device, arm.version)[1] == rig.profile


def test_one_device_never_uses_the_other_mounts_profile(rig):
    rig.req.mount = 'wrist' if rig.fixed else 'fixed'
    assert not rig.request('status')['saved']
    rig.request('depth_scene', 'mount')
    rig.call('begin', 'mount')


def test_blank_depth_and_missing_frame_never_fall_back(rig):
    rig.objects = [(RED, START[0])]
    rig.capture(VIEW)
    rig.camera.latest_frame = rig.camera.latest_frame[:3]
    rig.request('depth_scene', 'depth_frame', q=None)
    rig.modify = lambda _, pair: pair.metres.fill(0.)
    rig.request('depth_scene', 'depth_sparse')
    rig.modify = None
    rig.table = .015
    rig.request('depth_scene', 'depth_table')


def test_blank_depth_blocks_the_first_move_to_observation(rig):
    rig.setup()
    rig.modify = lambda _, pair: pair.metres.fill(0.)
    rig.call('view', 'depth_sparse')
    rig.call('begin', 'depth_sparse')


def test_changed_colour_profile_invalidates_scene_and_start(rig):
    rig.setup()
    # A small change is already inconsistent for the fixed camera's exact
    # SDK profile. For the wrist test a cropped, incompatible stream.
    rig.capture(VIEW)
    changed = rig.pair.intrinsic.copy()
    changed[0, 2] += 3. if rig.fixed else 44.
    rig.camera.latest_frame = (*rig.camera.latest_frame[:3], replace(rig.pair, intrinsic=changed))
    rig.request('depth_scene', 'depth_lens', q=None)
    rig.call('begin', 'depth_lens', q=None)


def test_moved_target_unknown_neighbour_and_missing_depth(rig):
    rig.objects = [(RED, START[0])]
    choose(rig, rig.request('depth_scene'))
    rig.objects[0] = RED, (.225, -.12)
    rig.request('plan', 'shift')
    rig.objects.append((replace(RED, color='grey'), START[1]))
    data = rig.request('depth_scene')
    assert 'unknown_part' in data['depth']['issues']
    choose(rig, data)
    rig.request('plan', 'unknown_part')
    rig.objects.pop()

    def blank(rgb, pair):
        pair.metres[rgb[:, :, 2] > 200] = 0.

    rig.modify = blank
    data = rig.request('depth_scene')
    assert not data['targets'] and data['depth']['issues'] == ['depth_missing']
    rig.request('detect', 'depth_missing')


def test_depth_checks_actual_slot_support_and_dimensions(rig):
    rig.setup()
    rig.objects[0] = replace(RED, height=.052), START[0]
    rig.call('preview', 'depth_size')
    rig.objects[0] = RED, START[0]
    camera = rig.cal.camera_pose(rig.service.arm.fk(VIEW))
    center = (np.r_[DEST[0], 0.] - camera[:3, 3]) @ camera[:3, :3]
    uv = cv2.projectPoints(center, np.zeros(3), np.zeros(3), rig.cal.intrinsic, rig.cal.distortion)[0]
    rig.modify = lambda _, depth: cv2.circle(depth.metres, tuple(np.rint(uv.ravel()).astype(int)), 28, 0., -1)
    rig.call('preview', 'depth_slot')


def test_same_colour_different_sizes_are_assigned_by_measurement(rig):
    small = replace(BLOCKS[1], color='red')
    rig.setup([RED, small])
    rig.objects = [(small, START[0]), (RED, START[1])]
    scene = rig.call('preview')
    assert [scene['targets'][j['target']]['width_mm'] for j in scene['jobs']] == pytest.approx([35, 32], abs=2)
    rig.call('begin')
    command = rig.call('scan')
    assert command['plan']['width_m'] == .035
    assert command['jobs'][0]['slot'] == 0
    rig.call('confirm')
    rig.call('recheck')
    rig.call('release', q=command['plan']['place'][-1])
    rig.objects[1] = RED, DEST[0]
    rig.call('verify')
    assert rig.call('scan')['plan']['width_m'] == .032
    rig.call('status')
    rig.objects = [(small, DEST[0])]
    rig.call('preview', 'slot_occupied')


def test_nearly_identical_specs_cannot_be_confused(rig):
    rig.setup()
    rig.slot(1, replace(RED, width=.033), 'depth_ambiguous')


def test_noisy_scene_with_holes_stays_metric_and_rejects_truncated_colour(rig):
    tcp = rig.service.arm.fk(VIEW)
    camera = rig.cal.camera_pose(tcp)
    frame, depth = raycast(rig.cal, camera, list(zip(BLOCKS, START)), yaw=.68, noise=.0015)
    depth.metres[np.random.default_rng(523).random(depth.metres.shape) < .05] = 0.
    scene = reconstruct(frame, depth, rig.cal, tcp)
    assert not scene.issues
    for b, center in zip(BLOCKS, START):
        target, = scene.matching(b)
        np.testing.assert_allclose([target['x'], target['y']], center, atol=.0015)
        np.testing.assert_allclose(target['height_mm'], b.height*1000, atol=.8)
    # The remaining half has a plausible rectangular top. The colour
    # outline still spans the whole original, so it must not be picked.
    frame, depth = raycast(rig.cal, camera, [(RED, START[0])])
    v, u = np.nonzero(frame[:, :, 2] > 200)
    cut = u < np.median(u)
    depth.metres[v[cut], u[cut]] = 0.
    scene = reconstruct(frame, depth, rig.cal, tcp)
    assert not scene.targets and scene.issues
    with pytest.raises(Rejected):
        scene.matching(RED)


def test_arm_returns_are_never_treated_as_clear_table(rig):
    arm = rig.service.arm
    actual = arm.robot_returns(VIEW, .09, np.array([[.24, -.048, .20], [.43, .22, .19]]))
    assert actual.tolist() == [True, False]
    tcp = arm.fk(VIEW)
    grey = replace(RED, height=.13, color='grey')
    frame, depth = raycast(rig.cal, rig.cal.camera_pose(tcp), [(grey, (.27, 0.))])
    unsafe = reconstruct(frame, depth, rig.cal, tcp)
    assert unsafe.issues

    def mask_high(points):
        return np.ones(len(points), bool)

    # Even if the high return matched a link, the visible sides of this
    # object extend down to the table. They must still block the scene.
    assert reconstruct(frame, depth, rig.cal, tcp, robot_returns=mask_high).issues
    # A suspended gripper, on the other hand, has no sides below 100 mm.
    plane, background = raycast(rig.cal, rig.cal.camera_pose(tcp), [])
    overhead, raised = raycast(rig.cal, rig.cal.camera_pose(tcp), [], table=.14)
    patch = np.s_[185:217, 280:318]
    plane[patch] = overhead[patch]
    background.metres[patch] = raised.metres[patch]
    filtered = reconstruct(plane, background, rig.cal, tcp, robot_returns=mask_high)
    assert not filtered.targets and not filtered.issues
    assert not filtered.flat[patch].any()
