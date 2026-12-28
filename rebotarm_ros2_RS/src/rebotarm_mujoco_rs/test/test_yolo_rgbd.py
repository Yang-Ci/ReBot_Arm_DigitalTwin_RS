"""Offline regression tests with the shipped YOLOE weights and the real RS scene."""
from collections import deque
import math
import os
from pathlib import Path
from types import SimpleNamespace

from builtin_interfaces.msg import Time
import mujoco
import numpy as np
import pytest

from rebotarm_mujoco_rs.overhead import OverheadRenderer, overhead_model
from rebotarm_mujoco_rs.scene_camera import RsSceneCamera
from rebotarm_mujoco_rs.scene_detector import RsSceneDetector, annotate, unpack_frame
from rebotarm_mujoco_rs.wrist_cameras import WristCameraAssemblies
from rebotarm_mujoco_rs.yolo_rgbd import (
    HEIGHT, SHAPES, TABLE_Z, WIDTH, OverheadCamera, YoloDetector,
)

SCENE = Path(__file__).resolve().parents[4] / "Rebot_Arm_description/RS/mjcf/rs_grasp_scene.xml"


@pytest.fixture(scope="module")
def detector():
    return YoloDetector()


@pytest.fixture(scope="module")
def camera():
    # Exercise production packing and calibration without starting a ROS node.
    node = object.__new__(RsSceneCamera)
    node.model = overhead_model(SCENE)
    WristCameraAssemblies(node.model, SCENE).select("d405")
    node.camera_id = node.model.cam("overhead_rgb").id
    node.data = mujoco.MjData(node.model)
    node.width, node.height = WIDTH, HEIGHT
    node.frame_id = "overhead_rgb_frame"
    mujoco.mj_forward(node.model, node.data)
    return node


@pytest.fixture(scope="module")
def renderer(camera):
    if not os.environ.get("DISPLAY") and not os.environ.get("MUJOCO_GL"):
        pytest.skip("Use MUJOCO_GL=egl for offscreen rendering without X11")
    renderer = OverheadRenderer(camera.model, camera.camera_id, WIDTH, HEIGHT)
    yield renderer
    renderer.close()


def frame_messages(camera, rgb, depth):
    stamp = Time(sec=3, nanosec=97)
    return (camera._image(stamp, rgb, "rgb8"), camera._image(stamp, depth, "32FC1"),
            camera._camera_info(stamp), camera._optical_transform(stamp))


def test_table_and_all_storage_zones_fit_in_overhead_image(camera):
    model, data = camera.model, camera.data
    info = camera._camera_info(Time())
    np.testing.assert_allclose(data.cam_xpos[camera.camera_id], [0.34, 0, 0.78])
    assert model.cam_fovy[camera.camera_id] == pytest.approx(70.0)
    table = model.geom("task_table_geom")
    center = data.geom_xpos[table.id]
    assert center[2] + table.size[2] == pytest.approx(TABLE_Z)
    for sx in (-1, 1):
        for sy in (-1, 1):
            corner = center + table.size * [sx, sy, 1]
            relative = corner - data.cam_xpos[camera.camera_id]
            x, y, z = data.cam_xmat[camera.camera_id].reshape(3, 3).T @ relative
            assert z < 0
            u = info.k[2] + info.k[0] * x / -z
            v = info.k[5] - info.k[4] * y / -z
            assert 8 < u < WIDTH - 8 and 8 < v < HEIGHT - 8


@pytest.mark.parametrize("layout", [
    [(0.24, -0.30, 0), (0.34, 0.06, 0), (0.33, -0.20, 0)],
    [(0.25, 0.21, 32), (0.39, -0.07, 27), (0.30, -0.19, 0)],
    [(0.24, -0.30, 20), (0.34, 0.06, -32), (0.33, -0.20, 0)],
    [(0.49, -0.16, 0), (0.49, 0.0, 0), (0.49, 0.16, 0)],
], ids=["default", "relocated", "opposite-rotations", "inside-zones"])
def test_model_recovers_metric_pose(camera, renderer, detector, layout):
    data = camera.data
    mujoco.mj_resetData(camera.model, data)
    for shape, (x, y, degrees) in zip(SHAPES, layout):
        qpos = data.joint(shape.name + "_freejoint").qpos
        qpos[:2] = x, y
        half = math.radians(degrees / 2)
        qpos[3:] = math.cos(half), 0, 0, math.sin(half)
    mujoco.mj_forward(camera.model, data)
    messages = frame_messages(camera, *renderer.render(data))
    rgb, depth, calibration = unpack_frame(*messages)
    detections = detector.detect(rgb, depth, calibration)
    assert len(detections) == 3
    for shape, (x, y, degrees), d in zip(SHAPES, layout, detections):
        assert d["color"] == shape.color and d["source"] == "yolo-rgbd"
        assert 0.35 <= d["confidence"] <= 1
        assert math.hypot(x - d["x"], y - d["y"]) < 0.003
        assert d["z"] == pytest.approx(TABLE_Z + shape.height / 2, abs=0.0005)
        assert math.degrees(d["grasp_yaw_rad"]) == pytest.approx(degrees, abs=3)
        assert RsSceneDetector._pose(d).orientation.z == pytest.approx(math.sin(d["grasp_yaw_rad"] / 2))
        x0, y0, x1, y1 = d["box"]
        assert 0 <= x0 < x1 < WIDTH and 0 <= y0 < y1 < HEIGHT
    assert annotate(rgb, detections).shape == (HEIGHT, WIDTH, 3)


def test_no_grasp_without_both_color_evidence_and_depth(camera, renderer, detector):
    mujoco.mj_resetData(camera.model, camera.data)
    mujoco.mj_forward(camera.model, camera.data)
    rgb, depth, calibration = unpack_frame(*frame_messages(camera, *renderer.render(camera.data)))
    assert not detector.detect(rgb, np.full_like(depth, 0.68), calibration)
    assert not detector.detect(np.zeros_like(rgb), depth, calibration)
    # Remove only the red top surface. The box can still be seen in RGB.
    depth[370:425, 240:300] = np.nan
    assert {d["color"] for d in detector.detect(rgb, depth, calibration)} == {"blue", "yellow"}
    for shape in SHAPES:
        camera.data.joint(shape.name + "_freejoint").qpos[2] = -1
    mujoco.mj_forward(camera.model, camera.data)
    empty = unpack_frame(*frame_messages(camera, *renderer.render(camera.data)))
    assert not detector.detect(*empty)  # three colored storage outlines remain


def test_mismatched_capture_calibration_or_units_are_rejected(camera):
    rgb = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
    depth = np.ones((HEIGHT, WIDTH), np.float32)
    image, depth_msg, info, transform = frame_messages(camera, rgb, depth)
    depth_msg.header.stamp = Time(sec=4)
    with pytest.raises(ValueError):
        unpack_frame(image, depth_msg, info, transform)
    depth_msg.header.stamp = image.header.stamp
    depth_msg.encoding = "16UC1"
    with pytest.raises(ValueError):
        unpack_frame(image, depth_msg, info, transform)
    depth_msg.encoding = "32FC1"
    transform.child_frame_id = "wrist_rgb_frame"
    with pytest.raises(ValueError):
        unpack_frame(image, depth_msg, info, transform)
    with pytest.raises(ValueError):
        OverheadCamera(300, 300, 320, 240, np.array([0., 0., 1.]), np.eye(3))
    with pytest.raises(ValueError):
        OverheadCamera(300, 300, 320, 240, np.array([0., 0., 1.]), np.diag([1., 1., -1.]))


def test_detector_discards_frames_that_expire_during_inference(camera):
    frame = frame_messages(camera, np.zeros((HEIGHT, WIDTH, 3), np.uint8),
                           np.full((HEIGHT, WIDTH), .68, np.float32))
    node = object.__new__(RsSceneDetector)
    node._last_stamp = 0
    node._pending = deque(maxlen=1)
    node._receive(*frame)
    statuses = []
    node._empty = statuses.append
    node._publish = lambda *args: pytest.fail("published an expired target")
    node.detector = SimpleNamespace(detect=lambda *args: [{"color": "red"}])
    ages = iter([.1, 1.6])
    node._age = lambda _: next(ages)
    node._process()
    assert statuses == ["stale_frame"]
    node._receive(*frame)
    node._process()
    assert statuses == ["stale_frame", "stale_frame"]


def test_missing_model_and_invalid_confidence_fail_closed(tmp_path):
    with pytest.raises(FileNotFoundError, match="missing.onnx"):
        YoloDetector(str(tmp_path / "missing.onnx"))
    with pytest.raises(ValueError):
        YoloDetector(confidence=0)


def test_real_model_runs_without_a_renderer(detector):
    assert detector.session.get_providers() == ["CPUExecutionProvider"]
    camera = OverheadCamera(343, 343, 319.5, 239.5, np.array([0.34, 0., .78]), np.diag([1., -1., -1.]))
    image = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
    depth = np.full((HEIGHT, WIDTH), .68, np.float32)
    assert detector.detect(image, depth, camera) == []
