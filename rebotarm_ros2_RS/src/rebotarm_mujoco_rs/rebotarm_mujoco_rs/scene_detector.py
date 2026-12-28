"""ROS bridge for the fixed overhead YOLOE RGB-D detector."""
from __future__ import annotations

from collections import deque
import json
import math
import time

import cv2
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, TransformStamped
from message_filters import Subscriber, TimeSynchronizer
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String

from .yolo_rgbd import HEIGHT, SOURCE, WIDTH, OverheadCamera, YoloDetector


MAX_FRAME_AGE = 1.5


def unpack_frame(image, depth, info, optical):
    frame = image.header.frame_id
    if (not frame or depth.header.frame_id != frame or info.header.frame_id != frame
            or optical.child_frame_id != frame or optical.header.frame_id != "base_link"
            or any(msg.header.stamp != image.header.stamp for msg in (depth, info, optical))
            or any((msg.width, msg.height) != (WIDTH, HEIGHT) for msg in (image, depth, info))
            or image.encoding != "rgb8" or image.step != WIDTH * 3
            or depth.encoding != "32FC1" or depth.step != WIDTH * 4 or depth.is_bigendian):
        raise ValueError("Expected synchronized 640x480 RGB8, depth, intrinsics and optical transform")
    t = optical.transform.translation
    q = optical.transform.rotation
    camera = OverheadCamera(
        info.k[0], info.k[4], info.k[2], info.k[5], np.array([t.x, t.y, t.z]),
        Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix(),
    )
    rgb = np.frombuffer(image.data, np.uint8).reshape(HEIGHT, WIDTH, 3)
    metres = np.frombuffer(depth.data, "<f4").reshape(HEIGHT, WIDTH)
    return rgb, metres, camera


def annotate(rgb, detections):
    """Draw on the original full frame, never on the model's padded input."""
    preview = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    colors = {"red": (105, 115, 255), "blue": (255, 209, 74), "yellow": (73, 232, 255)}
    ink = (28, 25, 18)
    for item in detections:
        x1, y1, x2, y2 = item["box"]
        color = colors[item["color"]]
        a, b = (x1 - 3, y1 - 3), (x2 + 3, y2 + 3)
        cv2.rectangle(preview, a, b, ink, 4, cv2.LINE_AA)
        cv2.rectangle(preview, a, b, color, 2, cv2.LINE_AA)
        label = f'{item["confidence"]:.0%}'
        x = x1 - 66 if x1 >= 68 and x1 < WIDTH // 2 else min(WIDTH - 60, x2 + 10)
        y = max(12, min(HEIGHT - 13, (y1 + y2) // 2))
        cv2.rectangle(preview, (x, y - 12), (x + 56, y + 12), ink, -1)
        cv2.putText(preview, label, (x + 6, y + 6), cv2.FONT_HERSHEY_DUPLEX,
                    0.56, color, 1, cv2.LINE_AA)
    return preview


class RsSceneDetector(Node):
    """Consume only camera measurements. Physics feedback is separate from detection."""

    def __init__(self) -> None:
        super().__init__("rebotarm_rs_scene_detector")
        namespace = self.declare_parameter("arm_namespace", "rebot_arm_rs_sim").value.strip("/")
        prefix = f"/{namespace}/vision/color_blocks"
        camera = f"/{namespace}/mujoco/overhead_rgb"

        def topic(parameter, default):
            return self.declare_parameter(parameter, "").value or default

        self.target_color = self.declare_parameter("target_color", "red").value.lower()
        hz = max(1., float(self.declare_parameter("publish_hz", 5.).value))
        weights = self.declare_parameter("yolo_model_path", "").value
        confidence = self.declare_parameter("yolo_confidence", 0.35).value
        self.detections_pub = self.create_publisher(
            String, topic("detections_topic", f"{prefix}/detections"), 1)
        self.target_pub = self.create_publisher(
            PoseStamped, topic("target_pose_topic", f"{prefix}/target_pose"), 1)
        self.poses_pub = self.create_publisher(
            PoseArray, topic("poses_topic", f"{prefix}/poses"), 1)
        self.preview_pub = self.create_publisher(CompressedImage, f"{prefix}/image/compressed", 1)
        self._pending = deque(maxlen=1)
        self._last_received = self._last_empty = 0.
        self._last_stamp = 0
        try:
            self.detector = YoloDetector(weights, confidence)
        except Exception as exc:
            self.get_logger().error(f"YOLOE unavailable, no grasp targets will be published: {exc}")
            self.create_timer(1., lambda: self._empty("model_error"))
            return

        streams = [
            Subscriber(self, msg_type, f"{camera}/{suffix}", qos_profile=2)
            for msg_type, suffix in ((Image, "image_raw"), (Image, "depth"),
                                     (CameraInfo, "camera_info"), (TransformStamped, "optical_transform"))
        ]
        self._sync = TimeSynchronizer(streams, queue_size=3)
        self._sync.registerCallback(self._receive)
        # Drain subscriptions during inference and keep just the newest complete frame.
        self.create_timer(1. / hz, self._process, callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(
            f"YOLOE RGB-D ready: {self.detector.path}, confidence={confidence:g}, input={camera}"
        )

    def _receive(self, *messages):
        self._last_received = time.monotonic()
        self._pending.append(messages)

    def _age(self, stamp):
        return (self.get_clock().now().nanoseconds - stamp) / 1e9

    def _process(self):
        if not self._pending:
            if time.monotonic() - self._last_received > MAX_FRAME_AGE:
                self._empty("waiting_for_frame")
            return
        frame = self._pending.pop()
        image = frame[0]
        stamp = Time.from_msg(image.header.stamp).nanoseconds
        if stamp <= self._last_stamp or not 0 <= self._age(stamp) < MAX_FRAME_AGE:
            self._empty("stale_frame")
            return
        self._last_stamp = stamp
        try:
            rgb, depth, camera = unpack_frame(*frame)
            detections = self.detector.detect(rgb, depth, camera)
        except Exception as exc:
            self.get_logger().error(f"YOLOE RGB-D inference failed: {exc}", throttle_duration_sec=5.)
            self._empty("inference_error")
            return
        age = self._age(stamp)
        if not 0 <= age < MAX_FRAME_AGE:
            self._empty("stale_frame")
            return
        self._publish(detections, image.header.stamp, "ok", age)
        if self.preview_pub.get_subscription_count():
            ok, jpeg = cv2.imencode(".jpg", annotate(rgb, detections), [cv2.IMWRITE_JPEG_QUALITY, 90])
            if ok:
                preview = CompressedImage(header=image.header, format="jpeg", data=jpeg.tobytes())
                self.preview_pub.publish(preview)

    def _empty(self, status):
        now = time.monotonic()
        if now - self._last_empty >= 0.5:
            self._publish([], self.get_clock().now().to_msg(), status, 0.)
            self._last_empty = now

    def _publish(self, detections, stamp, status, age):
        target = next(
            (item for item in detections if item["color"] == self.target_color),
            detections[0] if detections else None,
        )
        payload = {
            "target_color": self.target_color, "count": len(detections),
            "target": target, "detections": detections, "source": SOURCE,
            "status": status, "age_sec": round(age, 4),
            "stamp_ms": stamp.sec * 1000 + stamp.nanosec // 1_000_000,
        }
        self.detections_pub.publish(String(data=json.dumps(payload, separators=(",", ":"))))
        poses = PoseArray()
        poses.header.stamp = stamp
        poses.header.frame_id = "base_link"
        poses.poses = [self._pose(item) for item in detections]
        self.poses_pub.publish(poses)
        if target is not None:
            self.target_pub.publish(PoseStamped(header=poses.header, pose=self._pose(target)))

    @staticmethod
    def _pose(item) -> Pose:
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = item["x"], item["y"], item["z"]
        pose.orientation.z = math.sin(item["grasp_yaw_rad"] / 2)
        pose.orientation.w = math.cos(item["grasp_yaw_rad"] / 2)
        return pose


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RsSceneDetector()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
