"""Checks for the optional wrist stream, independent of any physical camera."""

from contextlib import nullcontext
import os
from pathlib import Path
from types import SimpleNamespace
import time
from unittest.mock import Mock

from builtin_interfaces.msg import Time
import cv2
import mujoco
import numpy as np
import pytest
from sensor_msgs.msg import JointState

from rebotarm_mujoco_rs.scene_camera import RsSceneCamera
from rebotarm_mujoco_rs.wrist_cameras import CAMERA_MODELS, WristCameraAssemblies, load_with_wrist_camera


SCENE = Path(__file__).resolve().parents[4] / "reBot_Arm_description/RS/mjcf/rs_grasp_scene.xml"


def preview(model):
    node = object.__new__(RsSceneCamera)
    node.camera_name = "wrist_rgb"
    node.wrist_cameras = SimpleNamespace(active="d405")
    node.frame_id = "wrist_rgb_frame"
    node.model, node.data = model, mujoco.MjData(model)
    node.camera_id = model.camera(node.camera_name).id
    node.width, node.height = 320, 240
    node._lock = nullcontext()
    node._renderer = Mock()
    node._renderer.scene.flags = {}
    node._renderer_error_reported = False
    node._joints_at = node._objects_at = time.monotonic()
    node.get_clock = Mock()
    node.get_clock().now().to_msg.return_value = Time(sec=17, nanosec=42)
    node.get_logger = Mock()
    node.depth_pub = None
    node.image_pub, node.compressed_pub, node.camera_info_pub = Mock(), Mock(), Mock()
    for pub in (node.image_pub, node.compressed_pub, node.camera_info_pub):
        pub.get_subscription_count.return_value = 0
    return node


@pytest.fixture
def camera():
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><camera name="wrist_rgb" pos="0 0 1"/></worldbody></mujoco>'
    )
    node = preview(model)
    node._renderer.render.return_value = np.full((240, 320, 3), [230, 55, 10], dtype=np.uint8)
    return node


def test_no_render_when_hidden_or_stale_or_only_intrinsics_are_requested(camera):
    camera._render()
    camera.camera_info_pub.get_subscription_count.return_value = 1
    camera._render()
    camera.camera_info_pub.publish.assert_called_once()
    camera.compressed_pub.get_subscription_count.return_value = 1
    camera._objects_at -= 1
    camera._render()
    camera._objects_at = time.monotonic()
    camera._joint_callback(JointState(name=["joint1"], position=[0.]))
    camera._render()
    camera._renderer.render.assert_not_called()
    camera.compressed_pub.publish.assert_not_called()


def test_compressed_only_keeps_rgb_colour_and_matches_camera_info(camera):
    camera.compressed_pub.get_subscription_count.return_value = 1
    camera._render()
    camera.image_pub.publish.assert_not_called()
    msg = camera.compressed_pub.publish.call_args.args[0]
    assert msg.header == camera.camera_info_pub.publish.call_args.args[0].header
    assert msg.header.frame_id == "wrist_rgb_frame"
    assert msg.format == "rgb8; jpeg compressed bgr8"
    decoded = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    assert decoded.shape == (240, 320, 3)
    np.testing.assert_allclose(decoded[100, 100], [10, 55, 230], atol=3)


def test_raw_output_survives_jpeg_error_and_recovers(camera, monkeypatch):
    camera.image_pub.get_subscription_count.return_value = 1
    camera.compressed_pub.get_subscription_count.return_value = 1
    with monkeypatch.context() as patch:
        patch.setattr(cv2, "imencode", lambda *args: (False, None))
        camera._render()
    camera.image_pub.publish.assert_called_once()
    camera.compressed_pub.publish.assert_not_called()
    camera._render()
    assert camera.image_pub.publish.call_count == 2
    jpeg = camera.compressed_pub.publish.call_args.args[0]
    assert jpeg.header == camera.image_pub.publish.call_args.args[0].header
    assert camera._renderer.render.call_count == 2


def test_wrist_visible_pixels_unchanged_by_mesh_culling():
    if not os.environ.get("DISPLAY") and not os.environ.get("MUJOCO_GL"):
        pytest.skip("Use MUJOCO_GL=egl for offscreen rendering without X11")
    model = load_with_wrist_camera(SCENE)
    node = preview(model)
    node.image_pub.get_subscription_count.return_value = 1
    cameras = WristCameraAssemblies(model, SCENE)
    node.data.qpos[:6] = np.deg2rad([0, 70, 105, -80, 0, 0])
    with mujoco.Renderer(model, height=node.height, width=node.width) as renderer:
        node._renderer = renderer
        for name in CAMERA_MODELS:
            cameras.select(name)
            groups = model.geom_group.copy()
            mujoco.mj_forward(model, node.data)
            renderer.update_scene(node.data, camera=node.camera_name)
            renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
            renderer.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
            expected = renderer.render().tobytes()
            node._objects_at = node._joints_at = time.monotonic()
            node._render()
            assert bytes(node.image_pub.publish.call_args.args[0].data) == expected, name
            np.testing.assert_array_equal(model.geom_group, groups)
