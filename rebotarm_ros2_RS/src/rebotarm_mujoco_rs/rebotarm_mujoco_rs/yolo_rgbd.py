"""Prompted YOLOE inference and metric tabletop measurements, independent of ROS."""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import math
from pathlib import Path

import cv2
import numpy as np


MODEL_SHA256 = "d171223b05174f4171ce9f734925987e5227fbdc86bbd30c6a7234884afbfe4e"
SOURCE = "yolo-rgbd"
WIDTH, HEIGHT = 640, 480
PAD = (WIDTH - HEIGHT) // 2
TABLE_Z = 0.100


@dataclass(frozen=True)
class Shape:
    color: str
    name: str
    length: float
    width: float
    height: float
    round: bool = False


# Class order is baked into the visual prompts in objects.onnx.
SHAPES = (
    Shape("red", "red_cube", 0.045, 0.045, 0.045),
    Shape("blue", "blue_block", 0.052, 0.032, 0.038),
    Shape("yellow", "yellow_cylinder", 0.040, 0.040, 0.052, True),
)


@dataclass(frozen=True)
class OverheadCamera:
    """Calibrated vertical pinhole camera. Optical axes are right, down, forward."""

    fx: float
    fy: float
    cx: float
    cy: float
    origin: np.ndarray
    rotation: np.ndarray

    def __post_init__(self):
        if (not np.isfinite([self.fx, self.fy, self.cx, self.cy]).all()
                or min(self.fx, self.fy) <= 0 or self.origin.shape != (3,)
                or not np.isfinite(self.origin).all() or self.origin[2] <= TABLE_Z
                or self.rotation.shape != (3, 3)
                or not np.allclose(self.rotation.T @ self.rotation, np.eye(3), atol=1e-6)
                or not np.isclose(np.linalg.det(self.rotation), 1., atol=1e-6)
                or not np.allclose(self.rotation[2], [0, 0, -1], atol=1e-6)):
            raise ValueError("Expected calibrated, vertically downward overhead camera")

    def unproject(self, u, v, depth):
        rays = np.stack(((u - self.cx) / self.fx, (v - self.cy) / self.fy,
                         np.ones_like(u)), axis=1)
        return self.origin + (rays * depth[:, None]) @ self.rotation.T


def default_weights() -> Path:
    relative = Path("models/yolo/objects.onnx")
    source = Path(__file__).resolve().parents[1] / relative
    if source.is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory("rebotarm_mujoco_rs")) / relative


def measure_top(camera, depth, shape, mask, left, top):
    """Fit a visible, contiguous top inside one YOLO segmentation mask."""
    roi = depth[top:top + mask.shape[0], left:left + mask.shape[1]]
    z = camera.origin[2] - roi
    visible = mask & (np.abs(z - (TABLE_Z + shape.height)) < 0.005)
    if np.count_nonzero(visible) < 35:
        return None
    # Reject side walls and disconnected fragments before measuring support area.
    visible &= np.abs(z - np.median(z[visible])) < 0.001
    count, labels, stats, _ = cv2.connectedComponentsWithStats(visible.astype(np.uint8))
    if count <= 1:
        return None
    v, u = np.nonzero(labels == 1 + stats[1:, cv2.CC_STAT_AREA].argmax())
    distances = roi[v, u]
    area = np.sum(np.square(distances)) / (camera.fx * camera.fy)
    expected = shape.length * shape.width * (math.pi / 4 if shape.round else 1)
    if len(u) < 35 or not 0.62 * expected <= area <= 1.16 * expected:
        return None
    points = camera.unproject(u + left, v + top, distances)
    xy = np.ascontiguousarray(points[:, :2], dtype=np.float32)
    (x, y), (a, b), angle = cv2.minAreaRect(xy)
    length, width = max(a, b), min(a, b)
    if (not 0.74 * shape.length <= length <= 1.15 * shape.length
            or not 0.74 * shape.width <= width <= 1.15 * shape.width
            or not 0.14 <= x <= 0.60 or abs(y) > 0.42 or math.hypot(x, y) > 0.54):
        return None
    if shape.round:
        (x, y), _ = cv2.minEnclosingCircle(xy)
        yaw = 0.0
    else:
        period = 90 if shape.length == shape.width else 180
        yaw = math.radians(math.remainder(angle + (90 if b > a else 0), period))
    center_z = float(np.median(points[:, 2])) - shape.height / 2
    return {
        "name": shape.name, "color": shape.color, "source": SOURCE,
        "x": round(x, 5), "y": round(y, 5), "z": round(center_z, 5),
        "grasp_yaw_rad": round(yaw, 5),
        # These existing API fields describe nominal *planar* dimensions.
        "width_m": shape.length, "height_m": shape.width,
        "longest_m": shape.length, "shortest_m": shape.width,
    }


def decode(predictions, prototypes, depth, camera, confidence, rotations=()):
    """Select boxes, then reconstruct mask logits only within the kept regions."""
    rows = predictions[0].T
    scores = rows[:, 4:7].max(axis=1)
    indices = np.flatnonzero((scores >= confidence) & (scores <= 1))
    if not indices.size:
        return []
    boxes = rows[indices, :4].copy()
    boxes[:, :2] -= boxes[:, 2:] * 0.5
    boxes[:, 1] -= PAD
    keep = cv2.dnn.NMSBoxes(boxes.tolist(), scores[indices].tolist(), 0.0, 0.5)
    results = []
    for index in np.asarray(keep).reshape(-1):
        row = rows[indices[index]]
        x, y, w, h = boxes[index].tolist()
        if not (0 < w <= 160 and 0 < h <= 160 and 0 <= x < WIDTH - w and 0 <= y < HEIGHT - h):
            continue
        shape = SHAPES[int(row[4:7].argmax())]
        left, top = math.ceil(x), math.ceil(y)
        right, bottom = math.floor(x + w), math.floor(y + h)
        # When a crop was straightened for a second pass, evaluate the logits
        # back in the original pixel grid. Never resample the metric depth.
        transform = None
        for proposal, center, matrix in rotations:
            if math.hypot(x + w / 2 - center[0], y + h / 2 - center[1]) < 8:
                if shape.color == proposal["color"]:
                    left, top, right, bottom = proposal["box"]
                    transform = matrix
                break
        if right <= left or bottom <= top:
            continue
        # NCHW mask prototypes have 1/4 resolution, including letterbox padding.
        logits = np.einsum("c,chw->hw", row[7:], prototypes[0])
        mx, my = np.meshgrid(np.arange(left, right + 1, dtype=np.float32),
                             np.arange(top, bottom + 1, dtype=np.float32))
        if transform is not None:
            mx, my = (transform[0, 0] * mx + transform[0, 1] * my + transform[0, 2],
                      transform[1, 0] * mx + transform[1, 1] * my + transform[1, 2])
        mask = cv2.remap(logits, (mx + 0.5) / 4 - 0.5, (my + PAD + 0.5) / 4 - 0.5,
                         cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE) > 0
        pose = measure_top(camera, depth, shape, mask, left, top)
        if pose is not None:
            pose.update(confidence=float(scores[indices[index]]),
                        box=[left, top, right, bottom])
            results.append(pose)
    return results


def straighten_proposals(rgb, proposals, confidence):
    """Match the upright visual prompts without changing the camera view."""
    retry = rgb.copy()
    rotations = []
    radius = 29
    for item in proposals:
        angle = math.degrees(item["grasp_yaw_rad"])
        if item["confidence"] >= confidence or abs(angle) < 5:
            continue
        x1, y1, x2, y2 = item["box"]
        x, y = (x1 + x2) // 2, (y1 + y2) // 2
        if min(x, y, WIDTH - x, HEIGHT - y) < radius:
            continue
        # Keep neighboring parts independent.
        if any(max(abs(x - u), abs(y - v)) < 2 * radius for _, (u, v), _ in rotations):
            continue
        matrix = cv2.getRotationMatrix2D((x, y), -angle, 1).astype(np.float32)
        local = matrix.copy()
        local[:, 2] += [radius - x, radius - y]
        retry[y-radius:y+radius, x-radius:x+radius] = cv2.warpAffine(rgb, local, (2*radius, 2*radius))
        rotations.append((item, (x, y), matrix))
    return retry, rotations


class YoloDetector:
    def __init__(self, weights: str = "", confidence: float = 0.35):
        import onnxruntime as ort

        if not 0 < confidence < 1:
            raise ValueError("confidence must be in (0, 1)")
        self.confidence = confidence
        self.path = Path(weights).expanduser() if weights else default_weights()
        if not self.path.is_file():
            raise FileNotFoundError(f"YOLOE model not found: {self.path}")
        if not weights and hashlib.sha256(self.path.read_bytes()).hexdigest() != MODEL_SHA256:
            raise ValueError(f"YOLOE weights failed SHA-256 verification: {self.path}")
        options = ort.SessionOptions()
        # Leave CPU time for physics, transport and control on the same host.
        options.intra_op_num_threads = 3
        options.add_session_config_entry("session.intra_op.allow_spinning", "0")
        self.session = ort.InferenceSession(str(self.path), options, providers=["CPUExecutionProvider"])
        inputs = self.session.get_inputs()
        if ([node.shape for node in inputs] != [[1, 3, WIDTH, WIDTH]] or
                [node.shape for node in self.session.get_outputs()] != [[1, 39, 8400], [1, 32, 160, 160]]):
            raise ValueError("Expected the prompted three-class YOLOE-11s segmentation model")
        self.input_name = inputs[0].name

    def _infer(self, rgb, depth, camera, confidence, rotations=()):
        image = np.full((1, 3, WIDTH, WIDTH), 114, dtype=np.float32)
        image[0, :, PAD:PAD + HEIGHT] = rgb.transpose(2, 0, 1)
        image /= 255
        predictions, prototypes = self.session.run(None, {self.input_name: image})
        return decode(predictions, prototypes, depth, camera, confidence, rotations)

    def detect(self, rgb, depth, camera):
        if (rgb.shape != (HEIGHT, WIDTH, 3) or rgb.dtype != np.uint8
                or depth.shape != (HEIGHT, WIDTH) or depth.dtype != np.float32):
            raise ValueError("Expected aligned 640x480 RGB8 and float32 depth in metres")
        # The colored outlines of storage zones can merge with a stored object.
        # Normalize only the table plane. Class, box and mask always come from YOLOE.
        normalized = rgb.copy()
        normalized[np.abs(camera.origin[2] - depth - TABLE_Z) < 0.005] = (125, 145, 170)
        # Low-scoring masks are only proposals for a rotation-aware retry.
        # Each published object must pass the configured model threshold.
        proposals = self._infer(normalized, depth, camera, min(0.05, self.confidence))
        candidates = [d for d in proposals if d["confidence"] >= self.confidence]
        if len({d["color"] for d in candidates}) < len(SHAPES):
            retry, rotations = straighten_proposals(rgb, proposals, self.confidence)
            candidates += self._infer(retry, depth, camera, self.confidence, rotations)
        results = []
        for shape in SHAPES:
            matches = [d for d in candidates if d["color"] == shape.color and d["confidence"] >= self.confidence]
            if not matches:
                continue
            best = max(matches, key=lambda d: d["confidence"])
            # Each class represents one part. Don't choose between distinct instances.
            if all(math.hypot(d["x"] - best["x"], d["y"] - best["y"]) < 0.01 for d in matches):
                results.append(best)
        return results
