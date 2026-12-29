"""Eye-in-hand calibration for a fixed, horizontal 10 by 7 square board.

A_T_B maps B coordinates into A. Distances are metres except for the form
fields and displayed metrics. The camera frame is OpenCV optical (right/down/Z).
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np


PATTERN = (9, 6)
MIN_SAMPLES = 12
MAX_SAMPLES = 36


class Rejected(ValueError):
    """A recoverable precondition failure, with a localisable code."""


def require(condition, code):
    if not condition:
        raise Rejected(code)


def transform(r, t):
    out = np.eye(4)
    out[:3, :3] = r if np.shape(r) == (3, 3) else cv2.Rodrigues(np.asarray(r, float))[0]
    out[:3, 3] = np.asarray(t).reshape(3)
    return out


def rvec(matrix):
    return cv2.Rodrigues(matrix[:3, :3])[0].ravel()


def separation(a, b):
    return (np.linalg.norm(a[:3, 3] - b[:3, 3]),
            np.linalg.norm(rvec(a[:3, :3].T @ b[:3, :3])))


def board_points(square_mm):
    require(15 <= square_mm <= 22, 'square')
    points = np.zeros((54, 3), np.float32)
    points[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2) - (4, 2.5)
    return points * (float(square_mm) / 1000)


def corners(image):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    # Whole-frame equalisation can suppress a backlit board below a bright
    # window. Try the original intensities first, then the normalised image.
    flags = cv2.CALIB_CB_EXHAUSTIVE
    ok, found = cv2.findChessboardCornersSB(gray, PATTERN, flags=flags)
    if not ok:
        ok, found = cv2.findChessboardCornersSB(
            gray, PATTERN, flags=flags | cv2.CALIB_CB_NORMALIZE_IMAGE)
    require(ok, 'no_board')
    pts = found.reshape(-1, 2)
    h, w = gray.shape
    # The origin is next to a black *outer* corner. A 180 degree reversal
    # changes its colour because the numbers of rows and columns differ in parity.
    grid = pts.reshape(6, 9, 2)
    dx, dy = np.diff(grid, axis=1), np.diff(grid, axis=0)
    require(min(np.linalg.norm(d, axis=2).min() for d in (dx, dy)) > 9, 'small_board')
    require(np.all((pts > 6) & (pts < [w - 6, h - 6])), 'small_board')
    # Sample interior cells only. Cell [0,0] has the same colour as the origin.
    centers = ((grid[:-1, :-1] + grid[1:, :-1] + grid[1:, 1:] + grid[:-1, 1:]) / 4).round().astype(int)
    values = gray[centers[..., 1], centers[..., 0]]
    black = np.indices(values.shape).sum(0) % 2 == 0
    contrast = np.median(values[~black]) - np.median(values[black])
    require(abs(contrast) > 40, 'contrast')
    return pts.copy() if contrast > 0 else pts[::-1].copy()


@dataclass
class Sample:
    base_tcp: np.ndarray
    pixels: np.ndarray


def distinct(samples, base_tcp):
    for sample in samples:
        distance, angle = separation(sample.base_tcp, base_tcp)
        require(distance > 0.012 or angle > math.radians(5), 'duplicate')


@dataclass
class Calibration:
    size: tuple
    square_mm: float
    board_height_mm: float
    intrinsic: np.ndarray
    distortion: np.ndarray
    tcp_camera: np.ndarray | None
    base_board: np.ndarray
    metrics: dict
    base_camera: np.ndarray | None = None

    @property
    def mount(self):
        return 'fixed' if self.base_camera is not None else 'wrist'

    def camera_pose(self, base_tcp):
        return self.base_camera if self.base_camera is not None else base_tcp @ self.tcp_camera

    def validate(self):
        w, h = self.size
        k = self.intrinsic
        require(all(type(dim) is int and dim > 0 for dim in self.size)
                and k.shape == (3, 3) and self.distortion.shape == (5,)
                and np.isfinite(k).all() and np.isfinite(self.distortion).all()
                and k[1, 1] > 0 and 0.35*w < k[0, 0] < 3*w and 0.9 < k[0, 0]/k[1, 1] < 1.1
                and k[0, 1] == k[1, 0] == 0
                and abs(k[0, 2] - w/2) < 0.18*w and abs(k[1, 2] - h/2) < 0.18*h
                and np.allclose(k[2], [0, 0, 1]) and max(abs(self.distortion)) < 3, 'intrinsic')
        require((self.tcp_camera is None) != (self.base_camera is None), 'extrinsic')
        for pose in (self.tcp_camera if self.mount == 'wrist' else self.base_camera, self.base_board):
            require(pose.shape == (4, 4) and np.isfinite(pose).all()
                    and np.allclose(pose[3], [0, 0, 0, 1])
                    and np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=1e-6)
                    and np.linalg.det(pose[:3, :3]) > 0.999, 'extrinsic')
        if self.mount == 'wrist':
            require(np.linalg.norm(self.tcp_camera[:3, 3]) < 0.32, 'extrinsic')
        else:
            require(self.base_camera[2, 2] < -.65 and
                    .20 < self.base_camera[2, 3]-self.base_board[2, 3] < 1.25, 'extrinsic')
        # The printed board's +Z goes into the table. This workflow plans
        # upright grasps only, not picking from angled shelves or walls.
        require(self.base_board[2, 2] < -math.cos(math.radians(2))
                and 0 <= self.board_height_mm <= 40 and 15 <= self.square_mm <= 22
                and -0.20 <= self.table_z(*self.base_board[:2, 3]) <= 0.25, 'table')

    def table_z(self, x, y):
        n = self.base_board[:3, 2]
        center = self.base_board[:3, 3]
        return float(center[2] + (self.board_height_mm * 0.001 + n[:2] @ (center[:2] - [x, y])) / n[2])

    def export(self):
        return {name: value.tolist() if isinstance(value, np.ndarray) else value
                for name, value in vars(self).items()}

    @classmethod
    def restore(cls, data):
        result = cls(tuple(data['size']), data['square_mm'], data['board_height_mm'],
                     np.asarray(data['intrinsic'], float), np.asarray(data['distortion'], float),
                     None if data['tcp_camera'] is None else np.asarray(data['tcp_camera'], float),
                     np.asarray(data['base_board'], float), data['metrics'],
                     None if data.get('base_camera') is None else np.asarray(data['base_camera'], float))
        result.validate()
        m = result.metrics
        require(isinstance(m, dict) and type(m.get('count')) is int
                and (m['count'] == 2 if result.mount == 'fixed' else
                     MIN_SAMPLES <= m['count'] <= MAX_SAMPLES), 'unverified')
        if result.mount == 'fixed':
            xy = m.get('reference_xy_mm')
            require(isinstance(xy, list) and len(xy) == 6 and
                    all(type(n) in (int, float) and abs(n) <= 800 for n in xy), 'fixed_reference')
            actual = board_points(result.square_mm)[[0, 8, 45]] @ result.base_board[:3, :3].T
            errors = actual[:, :2] + result.base_board[:2, 3] - np.reshape(xy, (3, 2))*.001
            require(np.max(np.linalg.norm(errors, axis=1)) <= .00401, 'fixed_check')
        for key, limit in (('verify_mm', 4), ('verify_px', 1), ('rms_px', .85),
                           ('max_mm', 6), ('fit_px', 2.5)):
            require(type(m.get(key)) in (int, float) and 0 <= m[key] <= limit, 'unverified')
        return result

    def measure(self, sample):
        points = board_points(self.square_mm)
        ok, rotation, translation = cv2.solvePnP(points, sample.pixels, self.intrinsic, self.distortion)
        require(ok and translation[2, 0] > 0, 'extrinsic')
        camera_board = transform(rotation, translation)
        estimated = self.camera_pose(sample.base_tcp) @ camera_board
        # Check the whole board, not just its centre. This catches angle errors
        # that would otherwise bias positions near the edge of the image.
        delta = estimated - self.base_board
        mm = np.linalg.norm(points @ delta[:3, :3].T + delta[:3, 3], axis=1).max()*1000
        projected = cv2.projectPoints(points, rotation, translation, self.intrinsic, self.distortion)[0]
        px = np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - sample.pixels)**2, axis=1)))
        return float(mm), float(px)

    def verify(self, sample):
        mm, px = self.measure(sample)
        require(mm <= 4 and px <= 1, 'verification')
        self.metrics.update(verify_mm=mm, verify_px=px)


def solve(samples, size, square_mm, board_height_mm):
    """Estimate lens and hand-eye transforms, then fit one stationary board."""
    from scipy.optimize import least_squares

    require(MIN_SAMPLES <= len(samples) <= MAX_SAMPLES, 'samples')
    points = board_points(square_mm)
    tcp = np.array([sample.base_tcp for sample in samples])
    pixels = np.array([sample.pixels for sample in samples], dtype=np.float32)
    rotations = np.array([rvec(pose[:3, :3] @ tcp[0, :3, :3].T) for pose in tcp])
    span = np.linalg.svd(rotations - rotations.mean(axis=0), compute_uv=False) / math.sqrt(len(tcp))
    require(span[1] > math.radians(5), 'angles')
    require(np.all(np.ptp(pixels.reshape(-1, 2), axis=0) > np.array(size) * 0.48), 'coverage')
    _, k, dist, rv, tv = cv2.calibrateCamera(
        [points]*len(samples), list(pixels), size, None, None, flags=cv2.CALIB_FIX_K3)
    cam_board = np.array([transform(r, t) for r, t in zip(rv, tv)])
    normals = cam_board[:, :2, 2]
    require(np.linalg.svd(normals - normals.mean(axis=0), compute_uv=False)[1] >
            0.07*math.sqrt(len(tcp)), 'angles')
    r, t = cv2.calibrateHandEye(list(tcp[:, :3, :3]), list(tcp[:, :3, 3]),
                                list(cam_board[:, :3, :3]), list(cam_board[:, :3, 3]),
                                method=cv2.CALIB_HAND_EYE_PARK)
    require(np.isfinite(r).all() and np.isfinite(t).all() and np.linalg.det(r) > 0.99, 'extrinsic')
    tcp_camera = transform(r, t)
    board = tcp[0] @ tcp_camera @ cam_board[0]
    tcp_inv = np.linalg.inv(tcp)
    initial = np.r_[rvec(tcp_camera), t.ravel(), rvec(board), board[:3, 3],
                    k[0, 0], k[1, 1], k[0, 2], k[1, 2], dist.ravel()[:4]]

    def unpack(x):
        lens = np.array([[x[12], 0, x[14]], [0, x[13], x[15]], [0, 0, 1]])
        return (transform(x[:3], x[3:6]), transform(x[6:9], x[9:12]), lens, np.r_[x[16:20], 0.])

    def residual(x):
        mount, target, lens, d = unpack(x)
        poses = np.linalg.inv(mount) @ tcp_inv @ target
        xyz = points @ poses[:, :3, :3].transpose(0, 2, 1) + poses[:, None, :3, 3]
        uv = cv2.projectPoints(xyz.reshape(-1, 3), np.zeros(3), np.zeros(3), lens, d)[0]
        return (uv.reshape(pixels.shape) - pixels).ravel()

    fit = least_squares(residual, initial, x_scale='jac', loss='soft_l1', max_nfev=80)
    require(fit.success and np.isfinite(fit.x).all() and np.isfinite(fit.fun).all(), 'extrinsic')
    mount, target, lens, distortion = unpack(fit.x)
    result = Calibration(size, square_mm, board_height_mm, lens, distortion, mount, target, {})
    result.validate()
    errors = np.array([result.measure(s) for s in samples])
    rms = np.sqrt(np.mean(errors[:, 1]**2))
    result.metrics.update(count=len(tcp), rms_px=float(rms), max_mm=float(max(errors[:, 0])),
                          fit_px=float(np.sqrt(np.mean(np.sum(fit.fun.reshape(-1, 2)**2, axis=1)))))
    require(rms <= 0.85 and max(errors[:, 1]) <= 1.25, 'reprojection')
    require(result.metrics['fit_px'] <= 2.5 and result.metrics['max_mm'] <= 6, 'consistency')
    return result
