from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from builtin_interfaces.msg import Time

from rebotarmcontroller import usb_camera


def test_auto_ignores_fixed_and_metadata_devices(tmp_path):
    for i, name, index, removable in [
        (0, "Webcam", 0, "fixed"),
        (1, "Integrated RGB Camera", 0, "unknown"),
        (2, "USB camera", 0, "removable"),
        (3, "USB camera", 1, "removable"),
    ]:
        entry = tmp_path / f"video{i}"
        usb = tmp_path / f"usb{i}"
        (usb / "interface").mkdir(parents=True)
        (usb / "idVendor").write_text("1234")
        (usb / "removable").write_text(removable)
        entry.mkdir()
        (entry / "device").symlink_to(usb / "interface")
        (entry / "name").write_text(name)
        (entry / "index").write_text(str(index))
    assert list(usb_camera.camera_devices("auto", tmp_path)) == ["/dev/video2"]
    assert list(usb_camera.camera_devices("off", tmp_path)) == []
    explicit = str(tmp_path / "video0")
    assert list(usb_camera.camera_devices(explicit, tmp_path)) == [explicit]


def test_camera_on_demand_unplug_reconnect_and_release(monkeypatch):
    camera = Mock()
    frame = np.full((48, 64, 3), 100, dtype=np.uint8)
    camera.read.side_effect = [(True, frame), (False, None), (True, frame)]
    open_camera = Mock(return_value=camera)
    monkeypatch.setattr(usb_camera.cv2, "VideoCapture", open_camera)
    monkeypatch.setattr(usb_camera, "camera_devices", lambda device: ["/dev/video7"])
    node = SimpleNamespace(images=Mock(), raw_images=Mock(), capture=None, device="auto", next_scan=0,
                           reserved=None, frame_id="camera_optical_frame",
                           get_clock=Mock(), get_logger=Mock())
    node.get_clock().now().to_msg.return_value = Time()
    node.release = lambda: usb_camera.UsbCamera.release(node)
    node.publish_frame = lambda: usb_camera.UsbCamera.publish_frame(node)

    def tick():
        usb_camera.UsbCamera.tick(node)

    node.raw_images.get_subscription_count.return_value = 0
    node.images.get_subscription_count.return_value = 0
    tick()
    open_camera.assert_not_called()
    node.images.get_subscription_count.return_value = 1
    node.raw_images.get_subscription_count.return_value = 1
    tick()
    msg = node.images.publish.call_args.args[0]
    raw = node.raw_images.publish.call_args.args[0]
    assert raw.header == msg.header
    assert (raw.width, raw.height, raw.encoding, raw.step) == (64, 48, "bgr8", 192)
    assert bytes(raw.data) == frame.tobytes()
    assert msg.format == "bgr8; jpeg compressed bgr8"
    assert bytes(msg.data).startswith(b"\xff\xd8")
    tick()
    camera.release.assert_called_once()
    assert node.capture is None
    node.next_scan = 0
    node.images.get_subscription_count.return_value = 0
    tick()
    assert node.images.publish.call_count == 1
    assert node.raw_images.publish.call_count == 2
    node.raw_images.get_subscription_count.return_value = 0
    tick()
    assert camera.release.call_count == 2
    assert node.capture is None


def test_dual_camera_config_reserves_secondary_and_cleans_up_both(monkeypatch):
    monkeypatch.setenv("REBOTARM_CAMERA_DEVICE", "auto")
    monkeypatch.setenv("REBOTARM_CAMERA_DEVICE_2", "/dev/video7")
    nodes = [Mock(), Mock()]
    factory = Mock(side_effect=nodes)
    executor = Mock()
    monkeypatch.setattr(usb_camera, "UsbCamera", factory)
    monkeypatch.setattr(usb_camera, "MultiThreadedExecutor", executor)
    monkeypatch.setattr(usb_camera, "rclpy", Mock())
    usb_camera.main()
    assert factory.call_args_list[0].kwargs == {"reserved": "/dev/video7"}
    assert factory.call_args_list[1].args == ("/dev/video7",)
    assert factory.call_args_list[1].kwargs == {"suffix": "2"}
    executor.assert_called_once_with(num_threads=2)
    assert executor.return_value.add_node.call_count == 2
    for node in nodes:
        node.release.assert_called_once()
        node.destroy_node.assert_called_once()


def test_same_camera_is_not_opened_twice(monkeypatch):
    monkeypatch.setenv("REBOTARM_CAMERA_DEVICE", "/dev/video8")
    monkeypatch.setenv("REBOTARM_CAMERA_DEVICE_2", "/dev/video8")
    factory = Mock()
    monkeypatch.setattr(usb_camera, "UsbCamera", factory)
    monkeypatch.setattr(usb_camera, "MultiThreadedExecutor", Mock())
    monkeypatch.setattr(usb_camera, "rclpy", Mock())
    usb_camera.main()
    factory.assert_called_once_with("/dev/video8", reserved=None)
