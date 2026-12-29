"""CameraHub's hand-eye service. No publishers or action clients for motion."""
from base64 import b64encode
from collections import OrderedDict, deque
from dataclasses import dataclass, field, replace
from datetime import datetime, timezone
import json
import os
from pathlib import Path
from threading import Lock
import time
from uuid import uuid4

import cv2
import numpy as np
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import qos_profile_sensor_data
from rebotarm_msgs.srv import WristVision
from sensor_msgs.msg import JointState

from .blocks import Block, detect, same_target
from .calibration import (Calibration, MAX_SAMPLES, PATTERN, VERIFY_MM, Rejected, Sample,
                          check_stationary, checked_lens, corners, distinct, match_lens,
                          pose_coverage, require, solve, transform)
from .depth import check_lens, local_tabletop, reconstruct, urdf_preview, valid_ranges
from .fixed import draw_anchors, solve_fixed, verify_fixed
from .planning import Arm
from .samples import WristSamples
from .storage import Layout, Scene, atomic_json, scan
from .sweep import OFFSETS_MM, Sweep, observation_route, observe


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Feedback:
    """Match full camera frames to measured joints while the wrist is still."""
    def __init__(self):
        self.rows = deque(maxlen=180)
        self.lock = Lock()

    def record(self, msg):
        angles = dict(zip(msg.name, msg.position))
        q = [angles.get(f'joint{i}', float('nan')) for i in range(1, 7)]
        gap = angles.get('gripper_joint1', np.nan) + angles.get('gripper_joint2', np.nan)
        stamp = stamp_s(msg.header.stamp)
        with self.lock:
            if self.rows and self.rows[-1][0] >= stamp:
                self.rows.clear()
            self.rows.append((stamp, q, gap))

    def opening(self, stamp):
        with self.lock:
            row = min(self.rows, key=lambda row: abs(row[0]-stamp), default=None)
        if row and abs(row[0]-stamp) <= .045 and 0. <= row[2] <= .101:
            return row[2]
        return None

    def match(self, stamp, now):
        with self.lock:
            rows = [(t, q) for t, q, _ in self.rows if t >= stamp-.45]
        require(len(rows) >= 5 and -.02 <= now-rows[-1][0] < .12, 'no_joints')
        times, values = map(np.asarray, zip(*rows))
        index = np.argmin(abs(times-stamp))
        require(times[0] <= stamp-.30 and abs(times[index]-stamp) <= .045
                and np.diff(times).max() < .10 and np.isfinite(values).all(), 'sync')
        require(np.ptp(values, axis=0).max() <= .003, 'moving')
        return values[index]


@dataclass
class Batch:
    layout: str
    revision: str = ''
    next_op: str = ''
    stamp: float = 0.
    deadline: float = 0.
    scene: Scene | None = None
    plan: dict | None = None
    completed: int = 0

    def advance(self, operation, stamp, data):
        self.next_op = operation
        self.revision = uuid4().hex if operation else ''
        self.stamp = stamp
        # The transit to the observation pose may itself take over 45 s at
        # the lowest web speed. Only the two stationary checks have short TTLs.
        self.deadline = time.monotonic() + (45 if operation in ('storage_confirm', 'storage_recheck') else 180)
        data.update(revision=self.revision, completed=self.completed)


@dataclass
class Session:
    sample_revision: str | None = None
    draft: Calibration | None = None
    targets: list = field(default_factory=list)
    plan: dict | None = None
    block: Block | None = None
    revision: str = ''
    profile_id: str = ''
    observed_at: float = 0.
    image_stamp: float = 0.
    confirmed: bool = False
    batch: Batch | None = None
    sweep: Sweep | None = None
    depth_targets: list | None = None
    nominal_lens: tuple | None = None
    reference: tuple | None = None

    def invalidate(self):
        self.batch = None
        self.sweep = None
        self.revision = ''
        self.targets = []
        self.plan = None
        self.confirmed = False
        self.block = None
        self.depth_targets = None
        self.nominal_lens = None
        self.reference = None


class Profiles:
    def __init__(self, prefix, root=None):
        home = Path(os.getenv('ROS_HOME') or Path.home()/'.ros')
        self.root = (root or home/'rebotarm'/'handeye') / prefix.strip('/')

    def path(self, key):
        require(key.isalnum(), 'camera')
        return self.root / f'usb_{key}.json'

    def load(self, camera, version):
        path = self.path(camera.key)
        if not path.exists():
            return None, ''
        try:
            doc = json.loads(path.read_text())
            require(doc['device'] == camera.key and doc['model'] == version and
                    doc['schema'] == 1 and isinstance(doc['id'], str) and doc['id'], 'profile')
            return Calibration.restore(doc['calibration']), doc['id']
        except (OSError, ValueError, KeyError, TypeError, IndexError, OverflowError,
                RecursionError, np.linalg.LinAlgError) as exc:
            raise Rejected('profile') from exc

    def save(self, camera, version, calibration):
        path = self.path(camera.key)
        cal = calibration.export()
        Calibration.restore(cal)
        data = dict(schema=1, id=uuid4().hex, device=camera.key, name=camera.name, model=version,
                    saved_at=datetime.now(timezone.utc).isoformat(), calibration=cal)
        atomic_json(path, data)
        return data['id']

    def layout_path(self, camera):
        return self.path(camera.key).with_suffix('.storage.json')


class WristService:
    def __init__(self, hub):
        self.hub = hub
        self.feedback = Feedback()
        self.profiles = Profiles(hub.prefix)
        self.sessions = OrderedDict()
        self.arm = None
        self.group = MutuallyExclusiveCallbackGroup()
        hub.create_subscription(JointState, hub.prefix + '/joint_states', self.feedback.record,
                                qos_profile_sensor_data)
        hub.create_service(WristVision, hub.prefix + '/vision/wrist', self.handle,
                           callback_group=self.group)

    def camera(self, topic):
        devices = self.hub.devices
        device = next((d for d in devices if not d.internal and topic ==
                       f'{self.hub.prefix}/cameras/usb_{d.key}/image_raw/compressed'), None)
        camera = self.hub.cameras.get(device.key) if device else None
        require(camera and camera.device == device, 'camera')
        return camera

    def snapshot(self, camera, joints=True):
        captured = camera.latest_frame
        now = self.hub.get_clock().now().nanoseconds * 1e-9
        require(captured and 0 <= now-captured[0] < .36 and time.monotonic()-captured[1] < .36, 'frame')
        stamp, _, frame = captured[:3]
        depth = captured[3] if len(captured) == 4 else None
        if camera.device.rgbd:
            require(depth is not None and depth.metres.shape == frame.shape[:2], 'depth_frame')
        else:
            require(depth is None, 'camera')
        q = self.feedback.match(stamp, now) if joints else None
        return frame, stamp, q, depth

    def depth_scene(self, frame, stamp, depth, cal, angles, display):
        # Overhead scanning works even with the controller off. Use feedback
        # for self-filtering only when it is available and stationary.
        if angles is None:
            try:
                angles = self.feedback.match(stamp, self.hub.get_clock().now().nanoseconds*1e-9)
            except Rejected as exc:
                if str(exc) != 'no_joints':
                    raise
        gap = self.feedback.opening(stamp)
        return reconstruct(frame, depth, cal, self.arm.fk(angles) if angles is not None else None,
                           display=display, robot_returns=None if angles is None else
                           lambda points: self.arm.robot_returns(angles, gap, points))

    def handle(self, request, response):
        data = {}
        try:
            camera = self.camera(request.camera_topic)
            require(0 < len(request.session_id) <= 80, 'session')
            require(request.mount in ('', 'wrist', 'fixed', 'urdf'), 'mount')
            key = (camera.instance_id, request.session_id, request.mount or 'wrist')
            session = self.sessions.setdefault(key, Session())
            self.sessions.move_to_end(key)
            if len(self.sessions) > 12:
                self.sessions.popitem(last=False)
            if self.arm is None:
                self.arm = Arm()
            self.process(request, camera, session, data, response)
            require(self.camera(request.camera_topic) is camera, 'camera')
            response.data_json = json.dumps(data, allow_nan=False)
            response.success = True
            response.message = 'ok'
        except Rejected as exc:
            response.message = str(exc)
            if exc.details:
                # Expose only numerical diagnostics, never a rejected draft or plan.
                try:
                    response.data_json = json.dumps({'diagnostics': exc.details}, allow_nan=False)
                except (ValueError, TypeError):
                    pass
        except Exception as exc:
            # An exception escaping an rclpy service callback tears down the
            # executor, including both camera streams. Fail this request only.
            self.hub.get_logger().warning(f'Wrist vision {request.operation}: {exc!r}')
            response.message = 'processing'
        return response

    def process(self, req, camera, session, data, response):
        op = req.operation
        device = camera.device
        mount = req.mount or 'wrist'
        require(mount == 'wrist' or device.rgbd, 'depth_required')
        if mount == 'urdf':
            # A separate, explicitly selected session. Do not load, create, or
            # replace any calibration, sample set, storage layout or batch.
            require(device.serial and '435i' in device.name.lower(), 'urdf_camera')
            if op == 'status':
                data.update(rgbd=True, count=0, saved=None, draft=None, nominal=True, sweep=True)
                return
            if op in ('sweep_preview', 'sweep_capture'):
                self.sweep(req, camera, session, data)
                return
            require(op in ('depth_scene', 'detect', 'plan', 'confirm', 'recheck'), 'operation')
            self.targets(req, camera, session, None, 'urdf', data, response)
            return
        # Only measurements survive page reloads and device re-enumeration.
        # A fit, target, reviewed plan or confirmation belongs to this session.
        progress = None
        if mount == 'wrist':
            progress = WristSamples(self.profiles.root, device, self.arm.version)
            if progress.revision != session.sample_revision:
                session.draft = None
                session.invalidate()
            if op in ('sample', 'undo', 'reset', 'solve', 'verify'):
                expected = req.revision or session.sample_revision
                require(expected is None or expected == progress.revision, 'samples_changed')
            if op not in ('status', 'reset', 'check'):
                require(not progress.invalid, 'samples_invalid')
            session.sample_revision = progress.revision
        if op == 'read_tcp':
            require(mount == 'fixed', 'mount')
            _, _, q, _ = self.snapshot(camera)
            data['xyz'] = self.arm.fk(q)[:3, 3].tolist()
            return
        if op == 'reset':
            if progress:
                progress.save([])
            session.draft = None
            session.invalidate()
        if op == 'undo':
            require(progress and progress.samples, 'samples')
            progress.save(progress.samples[:-1], progress.board, lens=progress.lens)
            session.draft = None
            session.invalidate()

        if op in ('fixed_solve', 'fixed_verify'):
            require(mount == 'fixed', 'mount')
            session.invalidate()
            image, stamp, _, depth = self.snapshot(camera, False)
            pixels = corners(image)
            preview = image.copy()
            draw_anchors(preview, pixels)
            self.annotate(response, preview)
            current = solve_fixed(req, pixels, depth)
            if op == 'fixed_solve':
                session.draft = current
                session.image_stamp = stamp
            else:
                require(session.draft and stamp > session.image_stamp, 'frame')
                verify_fixed(session.draft, current, pixels)
                require(self.camera(req.camera_topic) is camera, 'camera')
                self.profiles.save(device, self.arm.version, session.draft)
                session.draft = None
        elif op in ('sample', 'verify', 'check'):
            require(mount == 'wrist' or op == 'check', 'mount')
            image, _, angles, depth = self.snapshot(camera, op != 'check')
            points = corners(image)
            preview = image.copy()
            cv2.drawChessboardCorners(preview, PATTERN, points.reshape(-1, 1, 2), True)
            if mount == 'fixed':
                draw_anchors(preview, points)
            self.annotate(response, preview)
            if op != 'check':
                config = (image.shape[1::-1], req.square_mm, req.board_height_mm)
                require(15 <= req.square_mm <= 22 and 0 <= req.board_height_mm <= 40, 'square')
                require(not progress.samples or progress.board == config, 'board_changed')
                sample = Sample(self.arm.fk(angles), points)
                lens = None
                if device.rgbd:
                    lens = checked_lens(config[0], depth.intrinsic, depth.distortion)
                    if progress.lens is not None:
                        match_lens(lens, progress.lens)
                    if op == 'sample':
                        check_stationary(progress.samples, sample, req.square_mm, lens)
                distinct(progress.samples, sample.base_tcp)
                if op == 'sample':
                    require(len(progress.samples) < MAX_SAMPLES, 'full')
                    progress.save([*progress.samples, sample], config, lens=lens)
                    session.draft = None
                else:
                    require(session.draft and progress.samples, 'unverified')
                    checked = replace(session.draft, metrics=session.draft.metrics.copy())
                    if device.rgbd:
                        check_lens(depth, checked)
                    checked.verify(sample, progress.samples)
                    require(self.camera(req.camera_topic) is camera, 'camera')
                    self.profiles.save(device, self.arm.version, checked)
                    progress.save([])
                    session.draft = None
            session.invalidate()
        elif op == 'solve':
            require(mount == 'wrist', 'mount')
            require(progress.samples and progress.board[1:] == (req.square_mm, req.board_height_mm),
                    'board_changed')
            session.invalidate()
            session.draft = None
            lens = None
            if device.rgbd:
                image, _, _, depth = self.snapshot(camera, False)
                require(image.shape[1::-1] == progress.board[0], 'resolution')
                lens = checked_lens(progress.board[0], depth.intrinsic, depth.distortion)
                if progress.lens is not None:
                    match_lens(lens, progress.lens)
            session.draft = solve(progress.samples, *progress.board, lens=lens)
        elif op.startswith('storage_') or op in ('depth_scene', 'detect', 'plan', 'confirm', 'recheck'):
            require(not (progress and progress.samples) and not session.draft, 'unverified')
            saved, profile_id = self.profiles.load(device, self.arm.version)
            require(saved, 'unverified')
            require(saved.mount == mount, 'mount')
            if op.startswith('storage_'):
                self.storage(req, camera, session, saved, profile_id, data, response)
                return
            self.targets(req, camera, session, saved, profile_id, data, response)
            return
        else:
            require(op in ('status', 'undo', 'reset'), 'operation')

        if progress:
            session.sample_revision = progress.revision
            data['sample_revision'] = progress.revision
            data['samples_invalid'] = progress.invalid
        data['count'] = len(progress.samples) if progress else 0
        data['rgbd'] = device.rgbd
        data['board'] = progress.board[1:] if data['count'] else None
        if data['count']:
            data['coverage'] = pose_coverage(progress.samples, progress.board[0])
        data['draft'] = session.draft.export() if session.draft else None
        try:
            saved, profile_id = self.profiles.load(device, self.arm.version)
            data['saved_mount'] = saved.mount if saved else None
            data['saved'] = saved.export() if saved and saved.mount == mount else None
        except Rejected:
            data.update(saved=None, incompatible=True)
        if data['saved'] and not data['count'] and not session.draft and not data.get('samples_invalid'):
            try:
                layout = Layout.load(self.profiles.layout_path(device), profile_id)
                data['storage'] = layout.summary(self.arm, saved)
            except Rejected:
                data['storage'] = dict(invalid=True, revision=profile_id, slots=[], xyz=None)

    def storage(self, req, camera, session, cal, profile_id, data, response):
        """Only read measurements, save teaching points and calculate checked paths."""
        op = req.operation
        require(self.hub.prefix == '/rebot_arm_rs', 'camera')
        path = self.profiles.layout_path(camera.device)
        try:
            layout = Layout.load(path, profile_id)
        except Rejected:
            if op != 'storage_observe' or req.revision != profile_id:
                raise
            layout = Layout(profile_id, profile_id)
        if op in ('storage_observe', 'storage_slot', 'storage_remove', 'storage_begin',
                  'storage_view', 'storage_preview'):
            session.invalidate()
            require(req.revision == layout.revision, 'layout_changed')
        else:
            batch = session.batch
            require(batch and batch.next_op == op and batch.revision and req.revision == batch.revision
                    and time.monotonic() < batch.deadline, 'expired')
            # A rejected or interrupted transition cannot be replayed.
            session.batch = None
            require(layout.revision == batch.layout, 'layout_changed')

        if op == 'storage_remove':
            require(0 <= req.target_index < len(layout.slots), 'layout_changed')
            layout.slots.pop(req.target_index)
        else:
            frame, stamp, q, depth = self.snapshot(camera)
            require(cal.size == frame.shape[1::-1], 'resolution')
            if op == 'storage_observe':
                layout.observation = q.tolist()
            elif op == 'storage_slot':
                self.arm.check_clearance(q, .10, cal, .012)
                layout.add_slot(self.arm, q, req)
        if op in ('storage_observe', 'storage_slot', 'storage_remove'):
            layout.validate(self.arm, cal, rgbd=camera.device.rgbd)
            require(self.camera(req.camera_topic) is camera, 'camera')
            layout.save(path)
            data['storage'] = layout.summary(self.arm, cal)
            return

        blocks = layout.validate(self.arm, cal, rgbd=camera.device.rgbd)
        require(blocks, 'no_slot')
        view = np.array(layout.observation)
        if op in ('storage_view', 'storage_begin'):
            if depth is not None:
                check_lens(depth, cal)
                valid_ranges(depth)
            data['transit'] = self.arm.transit(q, view, cal, layout.tallest, (0., .10))
            if op == 'storage_view':
                data['revision'] = layout.revision
                return
            batch = Batch(layout.revision)
            batch.advance('storage_scan', stamp, data)
            session.batch = batch
            return
        if op != 'storage_preview':
            require(stamp > batch.stamp, 'frame')
        if op == 'storage_release':
            # Only permit opening at the end of the exact, previously checked placement.
            require(np.max(abs(q-batch.plan['place'][-1])) < .005, 'position')
            slot = layout.slots[batch.scene.jobs[0]['slot']]
            tcp = self.arm.fk(q)[:3, 3]
            require(np.linalg.norm(tcp[:2]-[slot['x'], slot['y']]) <= .003
                    and abs(tcp[2]-batch.plan['release_z']) <= .002, 'position')
            batch.advance('storage_verify', stamp, data)
            session.batch = batch
            return

        require(np.max(abs(q-view)) <= .008, 'not_at_view')
        tallest = layout.tallest
        if depth is not None:
            measured = self.depth_scene(frame, stamp, depth, cal, q,
                                        op in ('storage_preview', 'storage_scan', 'storage_verify'))
            scene = measured.storage(layout, blocks)
            cal, preview = measured.cal, measured.preview
            if measured.geometry:
                data['depth'] = measured.geometry
            tallest = max([tallest] + [t['height_mm']*.001 for t in scene.targets])
        else:
            scene, preview = scan(frame, cal, self.arm.fk(q), layout, blocks)
        if op in ('storage_preview', 'storage_scan', 'storage_verify'):
            data.update(scene.summary())
            self.annotate(response, preview)

        def plan(job):
            target = scene.targets[job['target']]
            return self.arm.storage_plan(q, cal, target, scene.parts[job['target']],
                                         layout.slots[job['slot']], tallest)

        if op == 'storage_preview':
            for job in scene.jobs:
                plan(job)
            data['revision'] = layout.revision
            return
        if batch.scene is not None:
            batch.scene.compare(scene, layout.slots, released=op == 'storage_verify')
        if op == 'storage_scan':
            # Preflight the whole initial scene even when the optional preview
            # was skipped. Never reuse those speculative paths for later picks.
            if batch.scene is None:
                for job in scene.jobs[1:]:
                    plan(job)
            batch.scene = scene
            if scene.jobs:
                batch.plan = data['plan'] = plan(scene.jobs[0])
            next_op = 'storage_confirm' if scene.jobs else ''
        elif op == 'storage_verify':
            batch.completed += 1
            batch.scene = scene
            batch.plan = None
            next_op = 'storage_scan' if scene.jobs else ''
        else:
            require(np.max(abs(q-batch.plan['start'])) < .005, 'moved')
            require(self.hub.get_clock().now().nanoseconds*1e-9 - stamp < .5, 'frame')
            next_op = 'storage_recheck' if op == 'storage_confirm' else 'storage_release'
        batch.advance(next_op, stamp, data)
        if next_op:
            session.batch = batch

    def nominal_calibration(self, size, lens):
        # Use the mounting surface at base Z=0, never a plane inferred from a preview.
        plane = transform(np.diag([1., -1., -1.]), [.35, 0., 0.])
        cal = Calibration(size, 20., 0., *lens, self.arm.d435i_optical, plane,
                          dict(source='urdf', lens_source='sdk'))
        cal.validate()
        return cal

    def sweep(self, req, camera, session, data):
        # One-shot revisions bind the route to this camera instance, lens,
        # measured starting pose and capture order. Failure retires the run.
        sweep = session.sweep
        session.invalidate()
        frame, stamp, q, depth = self.snapshot(camera)
        gap = self.feedback.opening(stamp)
        require(gap is not None, 'no_joints')
        if req.operation == 'sweep_preview':
            size = frame.shape[1::-1]
            lens = checked_lens(size, depth.intrinsic, depth.distortion)
            cal = self.nominal_calibration(size, lens)
            view = observe(self.arm, frame, depth, cal, q, gap)
            route = observation_route(self.arm, cal, q, gap)
            sweep = Sweep(route, cal, gap, stamp)
            data.update(route=route, offsets_mm=OFFSETS_MM, depth=view)
        else:
            require(sweep is not None, 'expired')
            sweep.validate(req, stamp, q, gap)
            view = observe(self.arm, frame, depth, sweep.cal, q, gap)
            require(self.hub.get_clock().now().nanoseconds*1e-9 - stamp < .65, 'frame')
            data.update(index=sweep.index, depth=view)
            if sweep.index == 0:
                data['route'] = sweep.route
            sweep.index += 1
            sweep.stamp = stamp
        sweep.advance(data)
        if sweep.revision:
            session.sweep = sweep

    def targets(self, req, camera, session, cal, profile_id, data, response):
        op = req.operation
        nominal = req.mount == 'urdf'
        initial = op in ('detect', 'depth_scene')
        block = None if op == 'depth_scene' else Block.read(req)
        if initial:
            session.invalidate()
            require(block or camera.device.rgbd, 'depth_required')
        else:
            require(req.revision and req.revision == session.revision
                    and session.profile_id == profile_id and time.monotonic()-session.observed_at < 45,
                    'expired')
            require(session.confirmed == (op == 'recheck'), 'expired')
            require(0 <= req.target_index < len(session.targets), 'expired')
            if session.block is None:
                require(op == 'plan' and session.depth_targets is not None
                        and block.matches(session.targets[req.target_index]), 'depth_size')
            else:
                require(session.block == block, 'expired')
        need_joints = nominal or cal.mount != 'fixed' or op != 'depth_scene'
        try:
            frame, stamp, angles, depth = self.snapshot(camera, need_joints)
        except Rejected as exc:
            if not (nominal and op == 'depth_scene' and str(exc) == 'no_joints'):
                raise
            frame, _, _, depth = self.snapshot(camera, False)
            geometry = local_tabletop(frame, depth, self.arm.d435i_optical)
            data.update(depth=geometry, targets=[], revision='')
            self.annotate(response, frame)
            return
        if nominal:
            size = frame.shape[1::-1]
            lens = checked_lens(size, depth.intrinsic, depth.distortion)
            if initial:
                session.nominal_lens = lens
            else:
                require(session.nominal_lens is not None, 'expired')
                match_lens(lens, session.nominal_lens)
            cal = self.nominal_calibration(size, lens)
        if depth is not None:
            try:
                measured = self.depth_scene(frame, stamp, depth, cal, angles, initial or op == 'plan')
            except Rejected as exc:
                if not (nominal and op == 'depth_scene' and str(exc) in
                        ('depth_plane', 'depth_sparse', 'look_down', 'depth_table', 'uncertain')):
                    raise
                session.invalidate()
                geometry = urdf_preview(frame, depth, cal, self.arm.fk(angles), str(exc))
                data.update(depth=geometry, targets=[], revision='')
                self.annotate(response, frame)
                return
            cal, preview = measured.cal, measured.preview
            targets = measured.targets if block is None else measured.matching(block)
            if initial:
                session.depth_targets = measured.targets
            else:
                measured.compare(session.depth_targets)
            if measured.geometry:
                data['depth'] = measured.geometry
                if nominal:
                    data['depth'].update(mount='urdf', preview_only=False)
        else:
            targets, preview = detect(frame, cal, self.arm.fk(angles), block)
        if initial or op == 'plan':
            self.annotate(response, preview)
        if initial:
            session.block = block
            session.profile_id = profile_id
            session.targets = targets
        else:
            require(stamp > session.image_stamp, 'frame')
            target = session.targets[req.target_index]
            matches = [t for t in targets if same_target(target, t, block)]
            require(len(matches) == 1, 'shift')
            if op == 'plan':
                session.block = block
                options = {}
                if depth is not None:
                    options['tallest'] = max(t['height_mm'] for t in measured.targets)*.001
                session.plan = self.arm.plan(angles, cal, matches[0], block, **options)
                session.targets = [matches[0]]
            else:
                require(session.plan and np.max(abs(angles - session.plan['start'])) < .005, 'moved')
                if nominal:
                    # Check the independently measured centre at both execution
                    # gates. Never turn a nominal camera transform into a profile.
                    reference = tuple(req.reference_xy_mm)
                    require(len(reference) == 2 and (op == 'confirm' or reference == session.reference),
                            'urdf_reference')
                    for part in (target, matches[0]):
                        error = np.array([part['x'], part['y'], part['table_z']])*1000 - (*reference, 0.)
                        require(np.linalg.norm(error) <= VERIFY_MM, 'urdf_reference')
                    session.reference = reference
                # Execute exactly the reviewed path. No automatic re-planning.
                require(self.hub.get_clock().now().nanoseconds*1e-9 - stamp < .5, 'frame')
            data['plan'] = session.plan
        session.image_stamp = stamp
        session.observed_at = time.monotonic()
        session.confirmed = op == 'confirm'
        session.revision = uuid4().hex if op != 'recheck' else ''
        data.update(targets=session.targets, revision=session.revision)

    @staticmethod
    def annotate(response, preview):
        success, jpeg = cv2.imencode('.jpg', preview, [cv2.IMWRITE_JPEG_QUALITY, 87])
        require(success, 'frame')
        response.image_jpeg_base64 = b64encode(jpeg).decode('ascii')
