"""Five high observation poses for the standard D435i. No motor commands."""
from dataclasses import dataclass
import math
import time
from uuid import uuid4

import cv2
import numpy as np

from .calibration import Calibration, Rejected, require, transform
from .depth import _plane, cloud, pack_cloud, workspace


# Centre, base +Y, -Y, +X, -X. Every leg is out from or back to centre.
OFFSETS_MM = ((0, 0), (0, 25), (0, -25), (25, 0), (-25, 0))


def observation_route(arm, cal, start, gap):
    """Translate the camera without dropping it, keeping the same aim point."""
    camera = cal.camera_pose(arm.fk(start))
    axis = camera[:3, 2]
    require(axis[2] < -.70 and .28 <= camera[2, 3] <= .70, 'sweep_view')
    focus = camera[:3, 3] - axis*camera[2, 3]/axis[2]
    require(workspace(*focus[:2]), 'sweep_view')
    route = [start.tolist()]
    optical_inv = np.linalg.inv(cal.tcp_camera)
    for dx, dy in OFFSETS_MM[1:]:
        origin = camera[:3, 3] + np.array([dx, dy, 0])*.001
        ray = focus-origin
        ray /= np.linalg.norm(ray)
        rotation = np.cross(axis, ray)
        sine = np.linalg.norm(rotation)
        target = transform(rotation*(math.asin(sine)/sine), origin)
        target[:3, :3] = target[:3, :3] @ camera[:3, :3]
        q = arm.inverse(start, target @ optical_inv)
        require(np.max(abs(q-start)) <= .30 and ray[2] < -.70, 'sweep_view')
        # Allow for 50 mm plane error and 100 mm parts above it. transit
        # adds another 15 mm of clearance and includes the camera housing.
        arm.transit(start, q, cal, .150, (0., gap, .10))
        route.append(q.tolist())
    return route


def observe(arm, image, depth, cal, q, gap):
    """Inspect the elevated scan envelope. Never report a grasp or a free path."""
    pose = cal.camera_pose(arm.fk(q))
    world, valid = cloud(image, depth, cal, pose)
    x, y, z = np.moveaxis(world, 2, 0)
    inside = valid & workspace(x, y)
    plane, rim, rms = _plane(world, inside, preview=True)
    tilt = math.degrees(math.atan(np.linalg.norm(plane[:2])))
    heights = rim @ plane[:2] + plane[2]
    require(len(rim) >= 3 and tilt <= 6 and np.max(abs(heights)) <= .050 and rms < .0023,
            'sweep_table')
    height = z - (plane[0]*x + plane[1]*y + plane[2])
    high = inside & (height > .10)
    if high.any():
        high[high] = ~arm.robot_returns(q, gap, world[high])
        # Reject visible tall obstacles, ignoring isolated depth speckles.
        solid = cv2.erode(high.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        if solid.any():
            ys, xs = np.nonzero(solid)
            raise Rejected('sweep_obstacle', tilt_deg=round(tilt, 2),
                           pixels=len(xs), max_height_mm=round(float(height[solid].max())*1000),
                           image_box=[int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())])
    keep = inside & (height >= -.015) & (height <= .100)
    packed = pack_cloud(world, image, keep, np.zeros_like(keep))
    require(packed['count'] >= 300, 'depth_sparse')
    return dict(mount='urdf', frame='base', preview_only=True, cloud=packed, objects=[],
                issues=[], rim=np.column_stack((rim, heights)).round(5).tolist(),
                coverage=round(float(valid.mean())*100, 1), rms_mm=round(float(rms*1000), 2),
                tilt_deg=round(tilt, 2), table_mm=round(float(heights.mean()*1000), 1),
                origin_mm=(pose[:3, 3]*1000).round(2).tolist())


@dataclass
class Sweep:
    route: list
    cal: Calibration
    gap: float
    stamp: float
    index: int = 0
    revision: str = ''
    deadline: float = 0.

    def advance(self, data):
        self.revision = uuid4().hex if self.index < len(self.route) else ''
        self.deadline = time.monotonic() + (45 if not self.index else 90)
        data.update(revision=self.revision, targets=[])

    def validate(self, request, stamp, q, gap):
        require(self.revision and request.revision == self.revision and
                self.index == request.target_index and time.monotonic() < self.deadline, 'expired')
        require(stamp > self.stamp, 'frame')
        require(abs(self.gap-gap) <= .003 and np.max(abs(q-self.route[self.index])) <= .006,
                'position')
