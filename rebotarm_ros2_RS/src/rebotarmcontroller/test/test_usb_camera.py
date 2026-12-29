import errno
import json
from unittest.mock import Mock
from concurrent.futures import Future

import numpy as np
from builtin_interfaces.msg import Time

from rebotarmcontroller import usb_camera as usb


def test_format_probe_rejects_depth_and_metadata(monkeypatch, tmp_path):
    path = tmp_path / "video0"
    path.touch()
    ioctl = Mock(side_effect=[bytes(44) + b"Z16 ", OSError(errno.EINVAL, "end")])
    monkeypatch.setattr(usb.fcntl, "ioctl", ioctl)
    assert not usb.supports_color(path, 1)
    ioctl.side_effect = [OSError(errno.EINVAL, "metadata")]
    assert not usb.supports_color(path, 2)
    ioctl.side_effect = [bytes(44) + b"GREY", bytes(44) + b"MJPG"]
    assert usb.supports_color(path, 3)
    assert usb.supports_color(path, 3)  # cached until the next replug
    assert ioctl.call_count == 5


def test_discovery_includes_internal_and_same_models_skips_depth_and_unreadable(monkeypatch, tmp_path):
    for i, label, removable in [
        (0, "Internal RGB", "fixed"),
        (1, "Internal IR Camera", "fixed"),
        (2, "USB Depth", "removable"),
        (3, "USB RGB", "removable"),
        (4, "USB RGB", "removable"),
        (5, "Busy", "removable"),
    ]:
        entry = tmp_path / f"video{i}"
        device = tmp_path / f"usb{i}"
        interface = device / "interface"
        interface.mkdir(parents=True)
        (device / "idVendor").write_text("1234")
        (device / "removable").write_text(removable)
        (device / "product").write_text("Webcam")
        (interface / "interface").write_text(label)
        entry.mkdir()
        (entry / "device").symlink_to(interface)
        (entry / "index").write_text("0")
    probe = Mock(side_effect=[True, True, True, PermissionError()])
    monkeypatch.setattr(usb, "supports_color", probe)
    devices = usb.discover_devices(tmp_path)
    assert [d.path for d in devices] == ["/dev/video0", "/dev/video3", "/dev/video4"]
    assert [d.internal for d in devices] == [True, False, False]
    assert len({d.key for d in devices}) == 3
    assert usb.select_defaults(devices, "auto", "auto") == {"camera": devices[1], "camera2": devices[2]}
    assert usb.select_defaults(devices[:1], "auto", "auto") == {}


def test_explicit_assignments_precede_auto_and_do_not_duplicate_devices():
    ext = usb.Device("/dev/video8", "External", "a", False)
    internal = usb.Device("/dev/video0", "Integrated", "b", True)
    devices = [internal, ext]
    assert usb.select_defaults(devices, "auto", internal.path) == {"camera": ext, "camera2": internal}
    assert usb.select_defaults(devices, ext.path, ext.path) == {"camera": ext}
    assert usb.select_defaults(devices, "auto", ext.path) == {"camera2": ext}
    assert usb.select_defaults(devices, "auto", "off") == {"camera": ext}


def test_camera_on_demand_unplug_reconnect_and_shared_topics(monkeypatch):
    camera = Mock()
    frame = np.full((48, 64, 3), 100, dtype=np.uint8)
    camera.read.side_effect = [(True, frame), (False, None), (True, frame)]
    open_camera = Mock(return_value=camera)
    monkeypatch.setattr(usb.cv2, "VideoCapture", open_camera)
    node = Mock()
    node.get_clock().now().to_msg.return_value = Time()
    node.create_publisher.side_effect = [Mock(), Mock(), Mock()]
    stream = usb.UsbCamera(node, usb.Device("/dev/video7", "USB", "a", False))
    alias = Mock()
    alias.preview.get_subscription_count.return_value = 0
    stream.topics.preview.get_subscription_count.return_value = 0
    alias.jpeg.get_subscription_count.return_value = 0
    alias.raw.get_subscription_count.return_value = 0
    raw_images, images = stream.topics.raw, stream.topics.jpeg

    def tick():
        stream.tick([stream.topics, alias], "camera_optical_frame")

    raw_images.get_subscription_count.return_value = 0
    images.get_subscription_count.return_value = 0
    tick()
    open_camera.assert_not_called()
    assert stream.latest_frame is None
    images.get_subscription_count.return_value = 1
    raw_images.get_subscription_count.return_value = 1
    alias.jpeg.get_subscription_count.return_value = 1
    tick()
    msg = images.publish.call_args.args[0]
    raw = raw_images.publish.call_args.args[0]
    alias.jpeg.publish.assert_called_once_with(msg)
    camera.read.assert_called_once()
    assert raw.header == msg.header
    assert (raw.width, raw.height, raw.encoding, raw.step) == (64, 48, "bgr8", 192)
    assert bytes(raw.data) == frame.tobytes()
    assert msg.format == "bgr8; jpeg compressed bgr8"
    assert bytes(msg.data).startswith(b"\xff\xd8")
    assert stream.latest_frame[2] is frame
    tick()
    camera.release.assert_called_once()
    assert stream.capture is None
    assert stream.latest_frame is None
    stream.next_scan = 0
    images.get_subscription_count.return_value = 0
    alias.jpeg.get_subscription_count.return_value = 0
    tick()
    assert images.publish.call_count == 1
    assert raw_images.publish.call_count == 2
    raw_images.get_subscription_count.return_value = 0
    tick()
    assert camera.release.call_count == 2
    assert stream.capture is None
    assert stream.latest_frame is None


def test_hub_hotplug_waits_for_pending_capture_before_destroying_topics(monkeypatch):
    old = usb.Device("/dev/video8", "One", "a", False)
    new = usb.Device("/dev/video8", "Two", "b", False)
    monkeypatch.setattr(usb, "discover_devices", Mock(side_effect=[[old], [], [new]]))
    hub = Mock(prefix="/arm", primary="auto", secondary="auto", cameras={}, aliases={}, labels={})
    hub.busy = lambda camera: usb.CameraHub.busy(hub, camera)
    usb.CameraHub.scan(hub)
    first = hub.cameras["a"]
    first.pending = Future()
    usb.CameraHub.scan(hub)
    assert json.loads(hub.catalog.publish.call_args.args[0].data) == []
    hub.destroy_publisher.assert_not_called()
    first.pending.set_result(None)
    usb.CameraHub.scan(hub)
    assert hub.destroy_publisher.call_count == 3
    assert list(hub.cameras) == ["b"]
    entries = json.loads(hub.catalog.publish.call_args.args[0].data)
    assert entries == [dict(name="Two", device="/dev/video8", internal=False, slot="camera", preview=True,
                            topic="/arm/cameras/usb_b/image_raw/compressed")]

def test_preview_only_and_simultaneous_full_resolution_share_capture(monkeypatch):
    frame = np.zeros((360, 640, 3), dtype=np.uint8)
    capture = Mock()
    capture.read.return_value = (True, frame)
    monkeypatch.setattr(usb.cv2, "VideoCapture", Mock(return_value=capture))
    node = Mock(prefix="/arm")
    node.get_clock().now().to_msg.return_value = Time(sec=7)
    node.create_publisher.side_effect = [Mock(), Mock(), Mock()]
    stream = usb.UsbCamera(node, usb.Device("/dev/video7", "USB", "abc", False))
    outputs = stream.topics
    node.create_publisher.assert_called_with(usb.CompressedImage, "/arm/cameras/usb_abc/image_preview/compressed", 1)
    outputs.raw.get_subscription_count.return_value = 0
    outputs.jpeg.get_subscription_count.return_value = 0
    outputs.preview.get_subscription_count.return_value = 1
    stream.tick([outputs], "optical")
    outputs.raw.publish.assert_not_called()
    outputs.jpeg.publish.assert_not_called()
    outputs.preview.publish.assert_called_once()
    assert stream.latest_frame[0] == 7.0
    assert stream.latest_frame[2] is frame  # Calibration never uses downscaled preview pixels.
    outputs.jpeg.get_subscription_count.return_value = 1
    stream.tick([outputs], "optical")
    assert capture.read.call_count == 2
    small = outputs.preview.publish.call_args.args[0]
    full = outputs.jpeg.publish.call_args.args[0]
    assert small.header == full.header
    assert usb.cv2.imdecode(np.frombuffer(small.data, np.uint8), 1).shape == (180, 320, 3)
    assert usb.cv2.imdecode(np.frombuffer(full.data, np.uint8), 1).shape == frame.shape
    assert len(small.data) < len(full.data)
