"""Read-only RS kinematics. Do not call the controller's target-setting IK service."""
import hashlib
import math
from functools import cached_property
from pathlib import Path

import numpy as np

from .calibration import Rejected, require, transform


def check_workspace(x, y):
    require(.14 <= x <= .52 and abs(y) <= .40 and math.hypot(x, y) <= .54, 'workspace')


def tip_offset(block):
    # gripper_end is at the tips in the installed RS URDF.
    return max(.012, min(.025, block.height * .4))


def grasp_rotations(target, block):
    period = block.period or math.pi/2
    for i in range(round(2*math.pi/period)):
        a = target['yaw'] + i * period
        c, s = math.cos(a), math.sin(a)
        yield np.array([[0., -s, c], [0., c, s], [-1., 0., 0.]])


class Arm:
    def __init__(self):
        import pinocchio as pin
        from ament_index_python.packages import get_package_share_directory

        self.share = Path(get_package_share_directory('rebotarm_description'))
        self.path = self.share / 'RS/urdf/ReBot_Arm_RS.urdf'
        self.version = hashlib.sha256(self.path.read_bytes()).hexdigest()
        self.model = pin.buildModelFromUrdf(str(self.path))
        self.frame = self.model.getFrameId('gripper_end')
        self.data = self.model.createData()
        require(self.model.names.tolist()[1:9] == [f'joint{i}' for i in range(1, 7)]
                + ['gripper_joint1', 'gripper_joint2'] and self.frame < self.model.nframes, 'model')
        self.lower = self.model.lowerPositionLimit[:6]
        self.upper = self.model.upperPositionLimit[:6]
        self.geometry = None

    def qpos(self, angles, gap=0.):
        require(np.shape(angles) == (6,) and np.isfinite(angles).all() and
                np.all(angles >= self.lower-.01) and np.all(angles <= self.upper+.01), 'limits')
        q = np.zeros(self.model.nq)
        q[:6] = angles
        q[6:8] = gap/2
        return q

    def fk(self, angles):
        import pinocchio as pin

        pin.framesForwardKinematics(self.model, self.data, self.qpos(angles))
        return self.data.oMf[self.frame].homogeneous.copy()

    @cached_property
    def _d435i_mount(self):
        """Use the same fixed model for the optical transform and the housing."""
        import pinocchio as pin

        path = self.share / 'RS/cameras/urdf/d435i.urdf'
        require(path.is_file(), 'urdf_camera')
        model = pin.buildModelFromUrdf(str(path))
        root = model.getFrameId('gripper_end')
        optical = model.getFrameId('camera_color_optical_frame')
        require(model.nq == 0 and max(root, optical) < model.nframes, 'urdf_camera')
        root_inv = model.frames[root].placement.inverse()
        return model, path, root_inv, (root_inv * model.frames[optical].placement).homogeneous.copy()

    @property
    def d435i_optical(self):
        """Fixed gripper_end_T_colour, in ROS optical axes, from the mount URDF."""
        return self._d435i_mount[3]

    @cached_property
    def _d435i_geometry(self):
        """Check the D435i housing against the whole arm and the measured table."""
        import pinocchio as pin

        if self.geometry is None:
            self.load_geometry()
        model, path, root_inv, _ = self._d435i_mount
        camera = pin.buildGeomFromUrdf(model, str(path), pin.GeometryType.COLLISION)
        require(len(camera.geometryObjects) > 0, 'urdf_camera')
        tip = self.model.frames[self.frame]
        geom = pin.GeometryModel(self.geometry)
        boxes = list(self.boxes)
        for body in camera.geometryObjects:
            item = body.copy()
            item.parentJoint, item.parentFrame = tip.parentJoint, self.frame
            item.placement = tip.placement * root_inv * body.placement
            index = geom.addGeometryObject(item)
            for other in range(len(self.geometry.geometryObjects)):
                geom.addCollisionPair(pin.CollisionPair(other, index))
            item.geometry.computeLocalAABB()
            aabb = item.geometry.aabb_local
            boxes.append((index, (aabb.min_ + aabb.max_)/2, (aabb.max_ - aabb.min_)/2))
        return geom, geom.createData(), boxes

    def inverse(self, start, target):
        import pinocchio as pin
        from scipy.optimize import least_squares

        def error(q):
            pose = self.fk(q)
            return np.r_[pose[:3, 3] - target[:3, 3],
                         pin.log3(target[:3, :3].T @ pose[:3, :3]) * .14]

        lower, upper = self.lower + .015, self.upper - .015
        sol = least_squares(error, np.clip(start, lower, upper), bounds=(lower, upper),
                            max_nfev=50, gtol=1e-10)
        require(sol.success and np.linalg.norm(sol.fun) < .00025, 'unreachable')
        return sol.x

    def load_geometry(self):
        import pinocchio as pin

        geom = pin.buildGeomFromUrdf(self.model, str(self.path), pin.GeometryType.COLLISION,
                                     package_dirs=[str(self.share.parent)])
        # Adjacent bodies share joint housings. Check non-adjacent links,
        # including each finger against the rest of the arm.
        boxes = []
        for i, part in enumerate(geom.geometryObjects):
            joint = min(7, part.parentJoint)
            for j in range(i):
                if abs(joint - min(7, geom.geometryObjects[j].parentJoint)) > 1:
                    geom.addCollisionPair(pin.CollisionPair(j, i))
            if joint >= 3:
                part.geometry.computeLocalAABB()
                box = part.geometry.aabb_local
                boxes.append((i, (box.min_ + box.max_)/2, (box.max_ - box.min_)/2))
        self.boxes = boxes
        self.geom_data = pin.GeometryData(geom)
        self.geometry = geom

    def check_clearance(self, angles, gap, cal, clearance):
        import pinocchio as pin

        if self.geometry is None:
            self.load_geometry()
        geometry, data, boxes = self.geometry, self.geom_data, self.boxes
        if cal.metrics.get('source') == 'urdf':
            geometry, data, boxes = self._d435i_geometry
        q = self.qpos(angles, gap)
        require(not pin.computeCollisions(self.model, self.data, geometry, data, q, True), 'collision')
        normal = -cal.base_board[:3, 2]
        center = cal.base_board[:3, 3]
        for i, offset, half in boxes:
            pose = data.oMg[i]
            distance = normal @ (pose.act(offset) - center) + cal.board_height_mm/1000
            projection = np.abs(normal @ pose.rotation) @ half
            require(distance - projection >= clearance, 'clearance')
        camera = cal.camera_pose(self.fk(angles))
        require(normal @ (camera[:3, 3] - center) > 0.045, 'clearance')

    def robot_returns(self, angles, gap, points):
        """Identify high range returns inside the measured RS link envelopes.

        Called only above the supported part heights. A masked pixel stays
        unobserved, never a free placement surface.
        """
        import pinocchio as pin

        if self.geometry is None:
            self.load_geometry()
        pin.updateGeometryPlacements(self.model, self.data, self.geometry, self.geom_data,
                                     self.qpos(angles, gap or 0.))
        mask = np.zeros(len(points), bool)
        for i, offset, half in self.boxes:
            if gap is None and self.geometry.geometryObjects[i].parentJoint > 6:
                continue
            pose = self.geom_data.oMg[i]
            local = (points - pose.act(offset)) @ pose.rotation
            mask |= np.all(abs(local) <= half+.005, axis=1)
        return mask

    def plan(self, start, cal, target, block, *, tallest=0.):
        x, y, table = target['x'], target['y'], target['table_z']
        check_workspace(x, y)
        bottom = table + tip_offset(block)
        top = table + max(tallest, block.height) + .045
        gap = block.width + .018
        require(self.fk(start)[2, 3] >= top-.015, 'clearance')
        # Both jaw directions give the same grasp. Prefer the nearer branch.
        options = []
        for rotation in grasp_rotations(target, block):
            # A vertical tool can exceed J4 at transfer height. If necessary
            # incline it at clearance only, keeping the closing axis horizontal.
            for tilt in (0., math.radians(12), math.radians(24)):
                try:
                    high = rotation @ transform([0., -tilt, 0.], np.zeros(3))[:3, :3]
                    above = self.inverse(start, transform(high, [x, y, top]))
                    options.append((np.max(np.abs(above - start)), tilt, rotation, above))
                except Rejected:
                    continue
        problem = 'unreachable'
        for change, tilt, rotation, above in sorted(options, key=lambda v: v[0] + 2*v[1]):
            if change > 1.8:
                continue
            try:
                for q in np.linspace(start, above, 2 + math.ceil(change/.025)):
                    self.check_clearance(q, gap, cal, max(.020, tallest+.015))
                    require(self.fk(q)[2, 3] > top-.022, 'clearance')
                down = [above]
                # Keep the last 22 mm vertical. On a tilted approach the
                # return path ends here, before any rotation of a held part.
                lift_index = 0
                vertical = bottom + .022 if tilt else top
                heights = np.r_[np.linspace(top, vertical, 1 + math.ceil((top-vertical)/.004)),
                                np.linspace(vertical, bottom, 1 + math.ceil((vertical-bottom)/.004))[1:]]
                for z in heights[1:]:
                    angle = tilt*max(0., z-vertical)/(top-vertical) if tilt else 0.
                    if z == vertical:
                        lift_index = len(down)
                    wrist = rotation @ transform([0., -angle, 0.], np.zeros(3))[:3, :3]
                    q = self.inverse(down[-1], transform(wrist, [x, y, z]))
                    require(np.max(np.abs(q - down[-1])) < .12, 'unreachable')
                    self.check_clearance(q, gap, cal, .008)
                    self.check_clearance(q, block.width - .004, cal, .008)
                    down.append(q)
                return dict(start=start.tolist(), down=np.array(down).tolist(),
                            above_z=top, grasp_z=bottom, open_m=gap, width_m=block.width,
                            lift_index=lift_index, lift_z=vertical)
            except Rejected as exc:
                problem = str(exc)
        raise Rejected(problem)

    def transit(self, start, end, cal, tallest, gaps):
        """Empty approach or return, above all configured parts, in joint space."""
        change = np.max(abs(start-end))
        require(change <= 1.8, 'unreachable')
        for q in np.linspace(start, end, 2 + math.ceil(change/.025)):
            require(np.all(q >= self.lower) and np.all(q <= self.upper), 'limits')
            for gap in gaps:
                self.check_clearance(q, gap, cal, tallest + .015)
        return [start.tolist(), end.tolist()]

    def storage_plan(self, start, cal, target, block, slot, tallest):
        """Compute the entire round trip before allowing a grasp.

        Unlike a standalone pick, a carry cannot use an inclined approach.
        Keep the original grasp orientation during both descents and transit.
        The unobstructed return retraces the checked path with the fingers open.
        """
        x, y, table = target['x'], target['y'], target['table_z']
        dx, dy = slot['x'], slot['y']
        check_workspace(x, y)
        check_workspace(dx, dy)
        dz = cal.table_z(dx, dy)
        offset = tip_offset(block)
        top = max(table, dz) + tallest + offset + .028
        bottom = table + offset
        release = dz + offset + .002
        gap = block.width + .018
        options = []
        for rotation in grasp_rotations(target, block):
            try:
                above = self.inverse(start, transform(rotation, [x, y, top]))
                options.append((np.max(abs(above-start)), rotation, above))
            except Rejected:
                continue

        def line(first, orientation, goal, spacing, clearance):
            path = [first]
            origin = self.fk(first)[:3, 3]
            count = math.ceil(np.linalg.norm(goal-origin)/spacing)
            for xyz in np.linspace(origin, goal, count+1)[1:]:
                q = self.inverse(path[-1], transform(orientation, xyz))
                require(np.max(abs(q - path[-1])) < .12, 'unreachable')
                path.append(q)
            for q in path:
                for opening in (gap, block.width - .004):
                    self.check_clearance(q, opening, cal, clearance)
            return np.asarray(path)

        problem = 'unreachable'
        for _, rotation, above in sorted(options, key=lambda item: item[0]):
            try:
                self.transit(start, above, cal, tallest, (gap,))
                down = line(above, rotation, [x, y, bottom], .004, .008)
                transfer = line(above, rotation, [dx, dy, top], .008, tallest + offset + .015)
                place = line(transfer[-1], rotation, [dx, dy, release], .004, .008)
                return dict(start=start.tolist(), down=down.tolist(), lift_index=0,
                            transfer=transfer.tolist(), place=place.tolist(), open_m=gap,
                            width_m=block.width, above_z=top, grasp_z=bottom, release_z=release)
            except Rejected as exc:
                problem = str(exc)
        raise Rejected(problem)
