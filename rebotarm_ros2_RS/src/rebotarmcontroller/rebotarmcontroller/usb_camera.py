"""Discover USB colour cameras and publish requested ROS image transports."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import errno
import fcntl
from functools import lru_cache
import hashlib
import json
import os
from pathlib import Path
import struct
import time

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from .realsense import DepthError, RealSense


@lru_cache(maxsize=128)
def supports_color(path, generation):
    # The sysfs generation changes on replug, even when /dev/videoN is reused.
    # Query formats only. Never start capture to populate the picker.
    # Linux videodev2.h: VIDIOC_ENUM_FMT, v4l2_fmtdesc, VIDEO_CAPTURE.
    with open(path, "rb", buffering=0) as video:
        for index in range(128):
            try:
                fmt = fcntl.ioctl(video, 0xC0405602, struct.pack("II56x", index, 1))
            except OSError as exc:
                if exc.errno == errno.EINVAL:
                    break
                raise
            if fmt[44:48] in (b"MJPG", b"JPEG", b"YUYV", b"UYVY", b"NV12", b"YV12",
                              b"YU12", b"RGB3", b"BGR3", b"YVYU", b"NV21"):
                return True
    return False


@dataclass(frozen=True)
class Device:
    path: str
    name: str
    key: str
    internal: bool
    rgbd: bool = False
    serial: str = ''


def discover_devices(root=Path("/sys/class/video4linux")):
    devices = []
    for entry in sorted(root.glob("video[0-9]*"), key=lambda p: int(p.name[5:])):
        try:
            interface = (entry / "device").resolve()
            usb = interface.parent
            if not (usb / "idVendor").exists():
                continue
            # Some depth interfaces also advertise UYVY on an infrared input.
            description = interface / "interface"
            if description.exists():
                label = description.read_text().lower().strip()
                if label.endswith((" depth", " infrared", " ir")) or " ir camera" in label:
                    continue
            path = f"/dev/{entry.name}"
            info = entry.stat()
            if not supports_color(path, (info.st_ino, info.st_ctime_ns)):
                continue
            name = (usb / "product" if (usb / "product").exists() else entry / "name").read_text().strip()
            name = name.replace("Intel(R) RealSense(TM) Depth Camera ", "RealSense D")
            pid = (usb / "idProduct").read_text().strip().lower() if (usb / "idProduct").exists() else ""
            rgbd = ((usb / "idVendor").read_text().strip().lower() == "8086" and pid in ("0b07", "0b3a")
                    or ("realsense" in name.lower() and "435" in name))
            serial = (usb / "serial").read_text().strip() if rgbd and (usb / "serial").exists() else ""
            if rgbd and any(d.rgbd and d.serial == serial for d in devices):
                continue  # The SDK owns all streams from this physical D435(i).
            location = usb / "removable"
            internal = (location.exists() and location.read_text().strip() == "fixed") or any(
                tag in name.lower() for tag in ("integrated", "built-in", "facetime")
            )
            # Distinguish identical models and avoid binding a stale selection to
            # the next camera that happens to reuse the same /dev/video number.
            identity = [str(interface), (entry / "index").read_text(), name]
            for attr in ("idVendor", "idProduct", "serial"):
                if (usb / attr).exists():
                    identity.append((usb / attr).read_text())
            if rgbd:
                identity.append("aligned-rgbd")  # Never reuse a V4L2-only calibration.
            key = hashlib.sha256("\n".join(identity).encode()).hexdigest()[:16]
            devices.append(Device(path, name, key, internal, rgbd, serial))
        except OSError:  # Permissions, device busy, or removed during enumeration.
            continue
    return devices


def select_defaults(devices, primary, secondary):
    """Reserve explicit paths first. Only external devices qualify for auto."""
    paths = {device.path: device for device in devices}
    slots = {}
    for slot, value in (("camera", primary), ("camera2", secondary)):
        if value.startswith("/dev/"):
            path = str(Path(value).resolve())
            device = paths.pop(path, None)
            if device:
                slots[slot] = device
    for slot, value in (("camera", primary), ("camera2", secondary)):
        if value == "auto":
            device = next((d for d in paths.values() if not d.internal), None)
            if device:
                slots[slot] = paths.pop(device.path)
    return slots


def publish_jpeg(frame, stamp, frame_id, publishers, *, preview=False):
    if not publishers:
        return
    if preview:
        height, width = frame.shape[:2]
        scale = min(320 / width, 240 / height, 1.0)
        if scale < 1:
            size = (max(1, round(width * scale)), max(1, round(height * scale)))
            frame = cv2.resize(frame, size, interpolation=cv2.INTER_AREA)
    ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 50 if preview else 75])
    if not ok:
        return
    msg = CompressedImage()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.format = "bgr8; jpeg compressed bgr8"
    msg.data = encoded.tobytes()
    for publisher in publishers:
        publisher.publish(msg)


class ImageTopics:
    def __init__(self, node, base):
        self.raw = node.create_publisher(Image, f"{base}/image_raw", 1)
        self.jpeg = node.create_publisher(CompressedImage, f"{base}/image_raw/compressed", 1)
        self.preview = node.create_publisher(CompressedImage, f"{base}/image_preview/compressed", 1)

    def destroy(self, node):
        node.destroy_publisher(self.raw)
        node.destroy_publisher(self.jpeg)
        node.destroy_publisher(self.preview)


class UsbCamera:
    """One capture per physical video input, shared by device and default topics."""
    def __init__(self, node, device):
        self.node = node
        self.device = device
        self.instance_id = time.monotonic_ns()
        self.latest_frame = None
        self.depth_error = ''
        self.base = f"{node.prefix}/cameras/usb_{device.key}"
        self.topics = ImageTopics(node, self.base)
        self.capture = None
        self.next_scan = 0.0
        self.pending = None

    def release(self):
        self.latest_frame = None
        if self.capture is not None:
            self.capture.release()
            self.capture = None

    def tick(self, outputs, frame_id):
        raw = [out.raw for out in outputs if out.raw.get_subscription_count()]
        jpeg = [out.jpeg for out in outputs if out.jpeg.get_subscription_count()]
        preview = [out.preview for out in outputs if out.preview.get_subscription_count()]
        if not raw and not jpeg and not preview:
            self.release()
            return
        try:
            self.publish_frame(raw, jpeg, preview, frame_id)
        except (cv2.error, RuntimeError, OSError, ValueError) as exc:
            self.release()
            if self.device.rgbd:
                # librealsense wraps VIDIOC_S_FMT failures in RuntimeError.
                if isinstance(exc, DepthError):
                    self.depth_error = str(exc)
                elif (getattr(exc, 'errno', None) == errno.EBUSY or
                      'device or resource busy' in str(exc).lower()):
                    self.depth_error = 'depth_busy'
                else:
                    self.depth_error = 'depth_open'
            self.next_scan = time.monotonic() + 2
            self.node.get_logger().warning(f"Camera unavailable, retrying: {exc}", throttle_duration_sec=10)

    def publish_frame(self, raw_publishers, jpeg_publishers, preview_publishers, frame_id):
        if self.capture is None:
            if time.monotonic() < self.next_scan:
                return
            self.next_scan = time.monotonic() + 2
            if self.device.rgbd:
                self.capture = RealSense(self.device.serial)
            else:
                self.capture = cv2.VideoCapture(self.device.path, cv2.CAP_V4L2)
                if not self.capture.isOpened():
                    self.release()
                    return
                self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                self.capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        depth = None
        if self.device.rgbd:
            frame, depth, acquired = self.capture.read_pair()
            self.depth_error = ''
        else:
            ok, frame = self.capture.read()
            acquired = time.monotonic()
            if not ok or frame is None or frame.ndim != 3 or frame.shape[2] != 3:
                self.release()
                return
        stamp = self.node.get_clock().now().to_msg()
        if depth is not None:
            lag = max(0, round((time.monotonic()-acquired)*1e9))
            stamp.sec, stamp.nanosec = divmod(stamp.sec*10**9 + stamp.nanosec - lag, 10**9)
        # The service uses this same full frame even for a scaled preview.
        # Never open a second device, or keep an image after release.
        if not self.device.internal:
            # One atomic reference ensures the service never pairs frames across ticks.
            self.latest_frame = (stamp.sec + stamp.nanosec * 1e-9, acquired, frame, depth)
        if raw_publishers:
            raw = Image()
            raw.header.stamp = stamp
            raw.header.frame_id = frame_id
            raw.height, raw.width = frame.shape[:2]
            raw.encoding = "bgr8"
            raw.step = raw.width * 3
            raw.data = frame.tobytes()
            for publisher in raw_publishers:
                publisher.publish(raw)
        publish_jpeg(frame, stamp, frame_id, jpeg_publishers)
        publish_jpeg(frame, stamp, frame_id, preview_publishers, preview=True)


class CameraHub(Node):
    def __init__(self):
        super().__init__("rs_usb_camera")
        self.prefix = "/" + self.declare_parameter("arm_namespace", "rebot_arm_rs").value.strip("/")
        self.primary = os.getenv("REBOTARM_CAMERA_DEVICE", "auto")
        self.secondary = os.getenv("REBOTARM_CAMERA_DEVICE_2", "auto")
        self.catalog = self.create_publisher(String, f"{self.prefix}/cameras", 1)
        self.aliases = {}
        self.labels = {}
        self.cameras = {}
        self.pool = ThreadPoolExecutor(max_workers=4)
        self.scan()
        self.create_timer(2.0, self.scan)
        self.create_timer(0.125, self.tick)
        try:
            from .wrist.service import WristService
            self.wrist = WristService(self)
        except ImportError as exc:
            self.get_logger().warning(f'Wrist calibration unavailable. Rebuild rebotarm_msgs: {exc}')

    def scan(self):
        self.devices = discover_devices()
        # Only the ROS thread mutates publishers. A pending read may still own
        # a removed camera's publishers, so defer disposal until it finishes.
        for key, camera in list(self.cameras.items()):
            if camera.device not in self.devices and not self.busy(camera):
                camera.release()
                camera.topics.destroy(self)
                del self.cameras[key]
        for device in self.devices:
            if device.key not in self.cameras:
                self.cameras[device.key] = UsbCamera(self, device)
        self.defaults = select_defaults(self.devices, self.primary, self.secondary)
        for slot in self.defaults:
            if slot not in self.aliases:
                self.aliases[slot] = ImageTopics(self, f"{self.prefix}/{slot}")
                self.labels[slot] = self.create_publisher(String, f"{self.prefix}/{slot}/device", 1)
        for slot, label in self.labels.items():
            label.publish(String(data=self.defaults[slot].name if slot in self.defaults else ""))
        entries = [
            dict(name=d.name, device=d.path, internal=d.internal, preview=True,
                 topic=f"{self.cameras[d.key].base}/image_raw/compressed",
                 slot=next((s for s, dev in self.defaults.items() if dev == d), ""),
                 **(dict(rgbd=True, depth_error=self.cameras[d.key].depth_error) if d.rgbd else {}))
            for d in self.devices
        ]
        self.catalog.publish(String(data=json.dumps(entries, ensure_ascii=False)))

    def busy(self, camera):
        if camera.pending is None:
            return False
        if not camera.pending.done():
            return True
        camera.pending.result()
        camera.pending = None
        return False

    def tick(self):
        for camera in self.cameras.values():
            if self.busy(camera) or camera.device not in self.devices:
                continue
            outputs = [camera.topics]
            frame = f"usb_{camera.device.key}"
            for slot, device in self.defaults.items():
                if device == camera.device:
                    outputs.append(self.aliases[slot])
                    frame = slot
            camera.pending = self.pool.submit(camera.tick, outputs, f"{frame}_optical_frame")

    def close(self):
        self.pool.shutdown()
        for camera in self.cameras.values():
            camera.release()
        self.destroy_node()


def main():
    rclpy.init()
    hub = CameraHub()
    # Keep joint timestamps and video acquisition current during calibration.
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(hub)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        hub.close()
        rclpy.try_shutdown()
