"""On-demand USB camera preview for the RS hardware namespace."""
import os
from pathlib import Path
import time

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String


def camera_devices(device, root=Path("/sys/class/video4linux")):
    """Prefer external USB capture nodes. Explicit paths also allow built-in cameras."""
    if device != "auto":
        if device and device != "off" and Path(device).exists():
            yield device
        return
    for entry in sorted(root.glob("video*")):
        try:
            if (entry / "index").read_text().strip() != "0":
                continue
            usb = (entry / "device").resolve().parent
            if not (usb / "idVendor").exists():
                continue
            if (usb / "removable").read_text().strip() == "fixed":
                continue
            name = (entry / "name").read_text().lower()
            if any(tag in name for tag in ("integrated", "built-in", "facetime")):
                continue
        except OSError:  # Hot unplug during enumeration
            continue
        yield f"/dev/{entry.name}"


def device_label(path):
    if not path or path == "auto":
        return ""
    device = Path(path).resolve()
    try:
        product = (Path("/sys/class/video4linux") / device.name / "device/../product").read_text().strip()
    except OSError:
        return device.name
    return product.replace("Intel(R) RealSense(TM) Depth Camera ", "RealSense D")


class UsbCamera(Node):
    def __init__(self, device, suffix="", reserved=None):
        super().__init__(f"rs_usb_camera{suffix}")
        ns = self.declare_parameter("arm_namespace", "rebot_arm_rs").value.strip("/")
        self.device = device
        self.reserved = reserved
        self.active_device = None
        self.frame_id = f"camera{suffix}_optical_frame"
        base = f"/{ns}/camera{suffix}"
        self.raw_images = self.create_publisher(Image, f"{base}/image_raw", 1)
        self.images = self.create_publisher(
            CompressedImage, f"{base}/image_raw/compressed", 1
        )
        self.source = self.create_publisher(String, f"{base}/device", 1)
        self.create_timer(1.0, self.announce)
        self.capture = None
        self.next_scan = 0.0
        self.create_timer(0.125, self.tick)

    def announce(self):
        # The web console can discover a second stream without opening either device.
        if self.source.get_subscription_count():
            self.source.publish(String(data=device_label(self.active_device or self.device)))

    def release(self):
        if self.capture is not None:
            self.capture.release()
            self.capture = None
            self.active_device = None

    def tick(self):
        if not (self.images.get_subscription_count() or self.raw_images.get_subscription_count()):
            self.release()
            return
        try:
            self.publish_frame()
        except cv2.error as exc:
            # V4L2 can fail during a read if a USB device disappears.
            self.release()
            self.next_scan = time.monotonic() + 2
            self.get_logger().warning(f"Camera unavailable, retrying: {exc}", throttle_duration_sec=10)

    def publish_frame(self):
        if self.capture is None:
            if time.monotonic() < self.next_scan:
                return
            self.next_scan = time.monotonic() + 2
            for path in camera_devices(self.device):
                if self.reserved and Path(path).resolve() == Path(self.reserved).resolve():
                    continue
                self.capture = cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
                if cap.isOpened():
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                    ok, frame = cap.read()
                    if ok and frame is not None and frame.ndim == 3 and frame.shape[2] == 3:
                        self.active_device = path
                        self.get_logger().info(f"USB camera preview: {path}")
                        break
                self.release()
            else:
                return
        else:
            ok, frame = self.capture.read()
            if not ok or frame is None:
                self.release()
                return
        # One acquisition, one stamp. Convert only the transports in use.
        stamp = self.get_clock().now().to_msg()
        if self.raw_images.get_subscription_count():
            raw = Image()
            raw.header.stamp = stamp
            raw.header.frame_id = self.frame_id
            raw.height, raw.width = frame.shape[:2]
            raw.encoding = "bgr8"
            raw.step = raw.width * 3
            raw.data = frame.tobytes()
            self.raw_images.publish(raw)
        if not self.images.get_subscription_count():
            return
        msg = CompressedImage()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.format = "bgr8; jpeg compressed bgr8"
        ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok:
            msg.data = jpeg.tobytes()
            self.images.publish(msg)


def configured_cameras():
    primary = os.getenv("REBOTARM_CAMERA_DEVICE", "auto")
    secondary = os.getenv("REBOTARM_CAMERA_DEVICE_2", "off")
    # A second camera is opt-in. Never select a laptop camera implicitly.
    dual = secondary.startswith("/dev/") and Path(secondary).resolve() != Path(primary).resolve()
    cameras = [UsbCamera(primary, reserved=secondary if dual else None)]
    if dual:
        cameras.append(UsbCamera(secondary, suffix="2"))
    elif secondary not in ("", "off"):
        cameras[0].get_logger().warning("Camera 2 needs a distinct /dev/ path; using camera 1 only.")
    return cameras


def main():
    rclpy.init()
    cameras = configured_cameras()
    # A slow or disconnected USB device must not block the other capture loop.
    executor = MultiThreadedExecutor(num_threads=len(cameras))
    try:
        for camera in cameras:
            executor.add_node(camera)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        for camera in cameras:
            camera.release()
            camera.destroy_node()
        rclpy.try_shutdown()
