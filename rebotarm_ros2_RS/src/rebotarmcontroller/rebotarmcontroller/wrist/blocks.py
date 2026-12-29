"""Fit known-size coloured solids to their full monocular silhouette.

A tilted wrist sees the sides as well as the top. Project both rims into the
undistorted image, so the centre is not biased towards the visible side.
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np

from .calibration import require


HUES = {'red': [(0, 9), (170, 179)], 'orange': [(10, 20)], 'yellow': [(21, 36)],
        'green': [(37, 86)], 'blue': [(92, 132)], 'purple': [(133, 163)]}
ANGLES = np.arange(32) * (math.pi/16)
DIRECTIONS = np.array([np.cos(ANGLES), np.sin(ANGLES)])
# RGB-D acceptance bands for a taught physical specification, millimetres.
SIZE_TOLERANCE_MM = dict(length=4., width=3., height=3.)


@dataclass(frozen=True)
class Block:
    color: str
    shape: str
    length: float
    width: float
    height: float

    @classmethod
    def read(cls, request):
        length, width, height = request.length_mm, request.width_mm, request.height_mm
        require(request.color in HUES and request.shape in ('box', 'cylinder')
                and 16 <= width <= 78 and width <= length <= 130 and 20 <= height <= 90
                and (request.shape == 'box' or length == width), 'dimensions')
        return cls(request.color, request.shape, length/1000, width/1000, height/1000)

    @property
    def period(self):
        if self.shape == 'cylinder':
            return 0.
        return math.pi/2 if self.width == self.length else math.pi

    def matches(self, item):
        return (item['color'] == self.color and item['shape'] == self.shape and
                all(abs(item[key+'_mm'] - getattr(self, key)*1000) <= tolerance + 1e-6
                    for key, tolerance in SIZE_TOLERANCE_MM.items()))

    def overlaps(self, other):
        return (self.color == other.color and self.shape == other.shape and
                all(abs(getattr(self, key)-getattr(other, key))*1000 <= 2*tolerance + 1e-6
                    for key, tolerance in SIZE_TOLERANCE_MM.items()))

    def vertices(self):
        if self.period:
            rim = np.array([[-1, -1], [-1, 1], [1, -1], [1, 1]]) * [self.length/2, self.width/2]
        else:
            rim = DIRECTIONS.T * self.width/2
        return np.vstack([np.c_[rim, np.full(len(rim), z)] for z in (0., self.height)])


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def fit(contour, block, cal, base_camera):
    from scipy.optimize import least_squares

    uv = cv2.undistortPoints(contour.astype(np.float64), cal.intrinsic, cal.distortion).reshape(-1, 2)
    # An initial centre from the silhouette at half-height. The fit below
    # recovers the actual centre and yaw, including perspective foreshortening.
    rays = np.c_[uv, np.ones(len(uv))] @ base_camera[:3, :3].T
    origin = base_camera[:3, 3]
    normal = cal.base_board[:3, 2]
    if np.min(rays @ normal) < 0.38:
        return None
    distances = (cal.board_height_mm/1000 + (cal.base_board[:3, 3] - origin) @ normal
                 + block.height*0.5*normal[2]) / (rays @ normal)
    if not 0.08 < np.min(distances) <= np.max(distances) < 0.85:
        return None
    xy = np.ascontiguousarray(origin[:2] + distances[:, None]*rays[:, :2], dtype=np.float32)
    center, sides, _ = cv2.minAreaRect(xy)
    if min(sides) < block.width*.68 or max(sides) > block.length + 2*block.height:
        return None
    observed = (uv @ DIRECTIONS).max(axis=0)
    vertices = block.vertices()

    def projected(p):
        x, y = p[:2]
        world = vertices.copy()
        if block.period:
            world[:, :2] = vertices[:, :2] @ rotation(p[2]).T
        camera = (world + (x, y, cal.table_z(x, y)) - origin) @ base_camera[:3, :3]
        return camera[:, :2] / camera[:, 2:]

    def residual(p):
        return ((projected(p) @ DIRECTIONS).max(axis=0) - observed) * cal.intrinsic[0, 0]

    guesses = [[*center, a] for a in np.arange(0., block.period, math.pi/24)] if block.period else [center]
    seed = min(guesses, key=lambda p: np.linalg.norm(residual(p)))
    result = least_squares(residual, seed, max_nfev=35, loss='soft_l1')
    rms = float(np.sqrt(np.mean(result.fun**2)))
    span = min(cv2.minAreaRect(uv.astype(np.float32))[1]) * cal.intrinsic[0, 0]
    if not result.success or span < 20 or rms > min(4., span*0.045) or max(abs(result.fun)) > span*0.115:
        return None
    expected_area = cv2.contourArea(cv2.convexHull(projected(result.x).astype(np.float32)))
    area = cv2.contourArea(uv.astype(np.float32))
    if expected_area <= 0 or not .82 < area/expected_area < 1.15:
        return None
    x, y = map(float, result.x[:2])
    if np.linalg.norm(cal.base_board[:2, 3] - [x, y]) > .42:
        return None
    z = cal.table_z(x, y)
    yaw = math.remainder(result.x[2], block.period) if block.period else 0.
    return dict(x=x, y=y, z=z + block.height/2, table_z=z, yaw=yaw, fit_px=rms)


def colour_contours(hsv, color, min_area=340, min_span=20):
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in HUES[color]:
        mask |= cv2.inRange(hsv, (lo, 88, 45), (hi, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return [c for c in sorted(contours, key=cv2.contourArea, reverse=True)
            if cv2.contourArea(c) >= min_area and min(cv2.boundingRect(c)[2:]) >= min_span]


def detect_colour(hsv, cal, base_camera, block, preview, *, strict=False, offset=0):
    contours = colour_contours(hsv, block.color)
    require(not strict or len(contours) <= 12, 'uncertain')
    targets = []
    for contour in contours[:12]:
        x, y, w, h = cv2.boundingRect(contour)
        if min(x, y) < 6 or x + w > cal.size[0] - 6 or y + h > cal.size[1] - 6:
            require(not strict, 'uncertain')
            continue
        target = fit(contour, block, cal, base_camera)
        if target is None:
            require(not strict, 'uncertain')
            continue
        target['number'] = offset + len(targets) + 1
        targets.append(target)
        cv2.drawContours(preview, [contour], -1, (255, 255, 255), 2, cv2.LINE_AA)
        center = np.array([[target['x'], target['y'], target['z']]])
        camera = (center - base_camera[:3, 3]) @ base_camera[:3, :3]
        uv = cv2.projectPoints(camera, np.zeros(3), np.zeros(3), cal.intrinsic, cal.distortion)[0]
        u, v = uv.reshape(2).round().astype(int)
        for col, thickness in [((22, 25, 33), 4), ((255, 255, 255), 2)]:
            cv2.drawMarker(preview, (u, v), col, cv2.MARKER_CROSS, 20, thickness)
            cv2.putText(preview, f"#{target['number']}", (x, max(24, y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, .65, col, thickness, cv2.LINE_AA)
    return targets


def detect(image, cal, base_tcp, block):
    base_camera = cal.camera_pose(base_tcp)
    require(base_camera[2, 2] < -0.5, 'look_down')
    require(cal.size == (image.shape[1], image.shape[0]), 'resolution')
    preview = image.copy()
    targets = detect_colour(cv2.cvtColor(image, cv2.COLOR_BGR2HSV), cal, base_camera, block, preview)
    return targets, preview


def same_target(before, after, block):
    angle = math.remainder(before['yaw'] - after['yaw'], block.period) if block.period else 0.
    return (math.hypot(before['x'] - after['x'], before['y'] - after['y']) <= 0.003
            and all(k not in before or (k in after and abs(before[k] - after[k]) <= .003)
                    for k in ('z', 'table_z'))
            and abs(angle) <= math.radians(6))
