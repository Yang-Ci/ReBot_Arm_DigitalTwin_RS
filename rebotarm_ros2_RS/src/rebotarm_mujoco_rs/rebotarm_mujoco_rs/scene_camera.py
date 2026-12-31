from __future__ import annotations

import json
import math
from pathlib import Path
import threading
import time

import cv2
import mujoco
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState
from std_msgs.msg import String

from .gripper import Pinion
from .overhead import OverheadRenderer, overhead_model
from .wrist_cameras import WRIST_OPTIONS, WristCameraAssemblies, load_with_wrist_camera

from .mujoco_sync import find_default_model


_ARM_JOINTS = tuple(f"joint{index}" for index in range(1, 7))
_OBJECTS = ("red_cube", "blue_block", "yellow_cylinder")


def _outside_wrist_view(model, data, camera_id, aspect):
    """Find visual meshes whose bounding spheres lie outside the camera frustum."""
    # The optical axis points down local -Z. Each row is an inward-facing
    # plane normal, rotated into world space for the current wrist pose.
    y = math.tan(math.radians(model.cam_fovy[camera_id]) / 2)
    x = y * aspect
    planes = np.array([[1, 0, -x], [-1, 0, -x], [0, 1, -y], [0, -1, -y], [0, 0, -1]])
    planes /= np.linalg.norm(planes, axis=1, keepdims=True)
    planes = planes @ data.cam_xmat[camera_id].reshape(3, 3).T
    visuals = np.flatnonzero(model.geom_group == 1)
    distance = (data.geom_xpos[visuals] - data.cam_xpos[camera_id]) @ planes.T
    return visuals[np.any(distance < -model.geom_rbound[visuals, None] - .002, axis=1)]


class RsSceneCamera(Node):
    """Render the synchronized RS grasp scene through a named MuJoCo camera."""

    def __init__(self) -> None:
        super().__init__("rebotarm_rs_scene_camera")
        self.declare_parameter("arm_namespace", "rebot_arm_rs_sim")
        self.declare_parameter("model_path", "")
        self.declare_parameter("wrist_camera_model", "none")
        self.declare_parameter("joint_state_topic", "")
        self.declare_parameter("object_states_topic", "")
        self.declare_parameter("image_topic", "")
        self.declare_parameter("camera_info_topic", "")
        self.declare_parameter("camera_name", "overhead_rgb")
        self.declare_parameter("frame_id", "")
        self.camera_name = str(self.get_parameter("camera_name").value)
        overhead = self.camera_name == "overhead_rgb"
        self.declare_parameter("width", 640 if overhead else 320)
        self.declare_parameter("height", 480 if overhead else 240)
        self.declare_parameter("publish_hz", 5.0 if overhead else 8.0)

        namespace = str(self.get_parameter("arm_namespace").value).strip("/")
        requested_model = str(self.get_parameter("model_path").value).strip()
        self.model_path = (
            Path(requested_model).expanduser().resolve()
            if requested_model
            else find_default_model()
        )
        self.joint_state_topic = str(
            self.get_parameter("joint_state_topic").value
            or f"/{namespace}/mujoco/joint_states"
        )
        self.object_states_topic = str(
            self.get_parameter("object_states_topic").value
            or f"/{namespace}/mujoco/object_states"
        )
        self.image_topic = str(
            self.get_parameter("image_topic").value
            or f"/{namespace}/mujoco/{self.camera_name}/image_raw"
        )
        self.camera_info_topic = str(
            self.get_parameter("camera_info_topic").value
            or f"/{namespace}/mujoco/{self.camera_name}/camera_info"
        )
        self.frame_id = str(
            self.get_parameter("frame_id").value
            or f"{self.camera_name}_frame"
        )
        self.width = max(int(self.get_parameter("width").value), 64)
        self.height = max(int(self.get_parameter("height").value), 64)
        publish_hz = max(float(self.get_parameter("publish_hz").value), 0.5)

        self.model = (overhead_model(self.model_path) if overhead
                      else load_with_wrist_camera(self.model_path))
        self.data = mujoco.MjData(self.model)
        self.pinion = Pinion(self.model)
        self.wrist_cameras = WristCameraAssemblies(self.model, self.model_path)
        self.wrist_cameras.select(str(self.get_parameter("wrist_camera_model").value))
        self.joint_qpos = {
            name: self._joint_qpos_addr(name)
            for name in (*_ARM_JOINTS, "joint7", "joint_left", "joint_right")
        }
        self.object_qpos = {
            name: self._freejoint_qpos_addr(name) for name in _OBJECTS
        }
        self.camera_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_CAMERA, self.camera_name
        )
        if self.camera_id < 0:
            raise RuntimeError(f"MuJoCo camera {self.camera_name!r} was not found")

        self._lock = threading.RLock()
        self._renderer: mujoco.Renderer | OverheadRenderer | None = None
        self._renderer_error_reported = False
        self._joints_at = self._objects_at = 0.0
        self.create_subscription(
            String, f"/{namespace}/mujoco/wrist_camera_model", self._camera_model_callback,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE),
        )
        # Reliable, shallow queues keep large RGB and depth messages paired
        # even when the host is also handling rosbridge camera traffic.
        image_qos = 2 if overhead else qos_profile_sensor_data
        self.image_pub = self.create_publisher(Image, self.image_topic, image_qos)
        self.camera_info_pub = self.create_publisher(
            CameraInfo, self.camera_info_topic, image_qos
        )
        self.compressed_pub = None
        if self.camera_name == "wrist_rgb":
            self.compressed_pub = self.create_publisher(
                CompressedImage, f"{self.image_topic}/compressed", 1
            )
        self.depth_pub = None
        if overhead:
            prefix = f"/{namespace}/mujoco/{self.camera_name}"
            self.depth_pub = self.create_publisher(
                Image, f"{prefix}/depth", image_qos
            )
            self.transform_pub = self.create_publisher(
                TransformStamped, f"{prefix}/optical_transform", image_qos
            )
        # A wrist render can span several scene updates. Keep just the newest
        # sample of each input so motion doesn't accumulate a video backlog.
        joint_qos = qos_profile_sensor_data if overhead else QoSProfile(
            depth=1, reliability=ReliabilityPolicy.BEST_EFFORT
        )
        self.create_subscription(
            JointState,
            self.joint_state_topic,
            self._joint_callback,
            joint_qos,
        )
        self.create_subscription(
            String, self.object_states_topic, self._objects_callback, 10 if overhead else 1
        )
        self.create_timer(1.0 / publish_hz, self._render)
        self.get_logger().info(
            "RS scene camera ready: "
            f"camera={self.camera_name}, image={self.image_topic}, "
            f"size={self.width}x{self.height}@{publish_hz:g}Hz"
        )

    def _camera_model_callback(self, message):
        if message.data not in WRIST_OPTIONS:
            return
        with self._lock:
            self.wrist_cameras.select(message.data)
            mujoco.mj_forward(self.model, self.data)

    def _joint_qpos_addr(self, name: str) -> int:
        joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint_id < 0:
            raise RuntimeError(f"MuJoCo joint {name!r} was not found")
        return int(self.model.jnt_qposadr[joint_id])

    def _freejoint_qpos_addr(self, body_name: str) -> int:
        body_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, body_name
        )
        if body_id < 0:
            raise RuntimeError(f"MuJoCo body {body_name!r} was not found")
        first = int(self.model.body_jntadr[body_id])
        count = int(self.model.body_jntnum[body_id])
        for joint_id in range(first, first + count):
            if int(self.model.jnt_type[joint_id]) == int(mujoco.mjtJoint.mjJNT_FREE):
                return int(self.model.jnt_qposadr[joint_id])
        raise RuntimeError(f"MuJoCo body {body_name!r} has no freejoint")

    def _joint_callback(self, msg: JointState) -> None:
        values = dict(zip(msg.name, msg.position))
        with self._lock:
            if (not all(math.isfinite(values.get(name, math.nan)) for name in _ARM_JOINTS)
                    or not all(math.isfinite(v) for v in values.values())):
                self._joints_at = 0.0
                return
            self._joints_at = time.monotonic()
            for name in _ARM_JOINTS:
                value = values.get(name)
                if value is not None:
                    self.data.qpos[self.joint_qpos[name]] = float(value)
            left = values.get("gripper_joint1")
            right = values.get("gripper_joint2")
            if left is not None or right is not None:
                # A partial JointState still describes a coupled pair of racks.
                a = float(left if left is not None else right)
                b = float(right if right is not None else left)
                self.data.qpos[self.joint_qpos["joint_left"]] = a
                self.data.qpos[self.joint_qpos["joint_right"]] = b
                self.data.qpos[self.joint_qpos["joint7"]] = (a + b) / 2
                self.pinion.sync(self.data, a)

    def _objects_callback(self, msg: String) -> None:
        self._objects_at = 0.0
        try:
            payload = json.loads(msg.data or "{}")
        except (TypeError, ValueError):
            return
        if not isinstance(payload, dict) or not isinstance(payload.get("objects"), list):
            return
        with self._lock:
            updated = set()
            for item in payload["objects"]:
                if not isinstance(item, dict):
                    continue
                name = str(item.get("name", ""))
                position = item.get("position")
                quaternion = item.get("quaternion")
                if name not in self.object_qpos:
                    continue
                if not isinstance(position, list) or len(position) < 3:
                    continue
                if not isinstance(quaternion, list) or len(quaternion) < 4:
                    continue
                try:
                    xyz = np.asarray(position[:3], dtype=np.float64)
                    quat = np.asarray(quaternion[:4], dtype=np.float64)
                except (TypeError, ValueError):
                    continue
                norm = float(np.linalg.norm(quat))
                if (xyz.shape != (3,) or quat.shape != (4,) or not np.isfinite(xyz).all()
                        or not math.isfinite(norm) or norm < 1e-8):
                    continue
                address = self.object_qpos[name]
                self.data.qpos[address : address + 3] = xyz
                self.data.qpos[address + 3 : address + 7] = quat / norm
                updated.add(name)
            self._objects_at = time.monotonic() if updated == self.object_qpos.keys() else 0.0

    def _render(self) -> None:
        if self.camera_name == "wrist_rgb" and self.wrist_cameras.active == "none":
            return
        # The wrist is an optional preview. Leave the GPU free for the overhead
        # camera when no consumer has requested that feed.
        jpeg = self.compressed_pub is not None and self.compressed_pub.get_subscription_count() > 0
        raw = self.depth_pub is not None or self.image_pub.get_subscription_count() > 0
        if not (jpeg or raw or self.camera_info_pub.get_subscription_count()):
            return
        # Both views require live joints and objects. Do not relabel the last
        # scene as live video when the simulator pauses or restarts.
        if time.monotonic() - min(self._joints_at, self._objects_at) > 0.5:
            return
        if not (jpeg or raw):
            self.camera_info_pub.publish(self._camera_info(self.get_clock().now().to_msg()))
            return
        try:
            if self._renderer is None:
                self._renderer = (
                    OverheadRenderer(self.model, self.camera_id, self.width, self.height)
                    if self.depth_pub else
                    mujoco.Renderer(self.model, height=self.height, width=self.width)
                )
            with self._lock:
                stamp = self.get_clock().now().to_msg()
                mujoco.mj_forward(self.model, self.data)
                if self.depth_pub:
                    transform = self._optical_transform(stamp)
                    rgb, depth = self._renderer.render(self.data)
                else:
                    # This model is private to the camera. Skip off-screen STEP
                    # meshes only while constructing this frame's draw list.
                    hidden = _outside_wrist_view(
                        self.model, self.data, self.camera_id, self.width / self.height
                    )
                    self.model.geom_group[hidden] = 5
                    try:
                        self._renderer.update_scene(self.data, camera=self.camera_name)
                    finally:
                        self.model.geom_group[hidden] = 1
                    # Skip the extra 2048px shadow pass and floor reflection
                    # only for this close-up. Keep the actual finger meshes.
                    self._renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
                    self._renderer.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
                    rgb = self._renderer.render()
        except Exception as exc:
            if not self._renderer_error_reported:
                self.get_logger().error(f"RS {self.camera_name} camera rendering failed: {exc}")
                self._renderer_error_reported = True
            return

        if raw:
            self.image_pub.publish(self._image(stamp, rgb, "rgb8"))
        if jpeg:
            try:
                message = self._jpeg(stamp, rgb)
            except (cv2.error, RuntimeError) as exc:
                self.get_logger().error(f"Wrist JPEG encoding failed: {exc}", throttle_duration_sec=5.0)
            else:
                self.compressed_pub.publish(message)
        self.camera_info_pub.publish(self._camera_info(stamp))
        if self.depth_pub:
            self.depth_pub.publish(self._image(stamp, depth.astype("<f4", copy=False), "32FC1"))
            self.transform_pub.publish(transform)

    def _optical_transform(self, stamp) -> TransformStamped:
        msg = TransformStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = "base_link"
        msg.child_frame_id = self.frame_id
        t, q = msg.transform.translation, msg.transform.rotation
        t.x, t.y, t.z = self.data.cam_xpos[self.camera_id].tolist()
        # MuJoCo +Y up, -Z forward -> ROS optical +Y down, +Z forward.
        rotation = self.data.cam_xmat[self.camera_id].reshape(3, 3) @ np.diag([1., -1., -1.])
        quat = np.empty(4)
        mujoco.mju_mat2Quat(quat, rotation.ravel())
        q.w, q.x, q.y, q.z = quat.tolist()
        return msg

    def _jpeg(self, stamp, rgb) -> CompressedImage:
        image = CompressedImage()
        image.header.stamp = stamp
        image.header.frame_id = self.frame_id
        image.format = "rgb8; jpeg compressed bgr8"
        ok, encoded = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                                   [cv2.IMWRITE_JPEG_QUALITY, 88])
        if not ok:
            raise RuntimeError("OpenCV returned no image")
        image.data = encoded.tobytes()
        return image

    def _image(self, stamp, pixels, encoding) -> Image:
        image = Image()
        image.header.stamp = stamp
        image.header.frame_id = self.frame_id
        image.height = self.height
        image.width = self.width
        image.encoding = encoding
        image.is_bigendian = False
        image.step = pixels.nbytes // self.height
        image.data = pixels.tobytes()
        return image

    def _camera_info(self, stamp) -> CameraInfo:
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self.frame_id
        info.width = self.width
        info.height = self.height
        fovy = math.radians(float(self.model.cam_fovy[self.camera_id]))
        focal = 0.5 * self.height / math.tan(0.5 * fovy)
        cx = 0.5 * (self.width - 1)
        cy = 0.5 * (self.height - 1)
        info.k = [focal, 0.0, cx, 0.0, focal, cy, 0.0, 0.0, 1.0]
        info.p = [focal, 0.0, cx, 0.0, 0.0, focal, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def destroy_node(self):
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RsSceneCamera()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
