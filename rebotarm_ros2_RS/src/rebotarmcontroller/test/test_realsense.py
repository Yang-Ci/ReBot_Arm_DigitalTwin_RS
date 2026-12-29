"""Camera transport tests. Never instantiate an SDK context or open hardware."""
from unittest.mock import Mock
import sys

from builtin_interfaces.msg import Time
import cv2
import numpy as np
import pytest

from rebotarmcontroller import usb_camera as usb
from rebotarmcontroller.realsense import AlignedDepth, DepthError, RealSense, colour_lens


def test_discovers_one_rgbd_input_per_camera_and_skips_ir(tmp_path, monkeypatch):
    for i, label in enumerate(['Camera Depth', 'Camera RGB', 'Camera RGB', 'Camera RGB']):
        entry = tmp_path/f'video{i}'
        device = tmp_path/f'bus{i//3}'
        interface = device/str(i)
        interface.mkdir(parents=True)
        entry.mkdir()
        (entry/'device').symlink_to(interface)
        (entry/'index').write_text('0')
        (interface/'interface').write_text(label)
        for key, value in dict(idVendor='8086', idProduct='0b3a', serial=f'123{i//3}',
                               product='Intel(R) RealSense(TM) Depth Camera 435i').items():
            (device/key).write_text(value)
    monkeypatch.setattr(usb, 'supports_color', lambda *_: True)
    devices = usb.discover_devices(tmp_path)
    assert [(d.path, d.rgbd, d.serial) for d in devices] == [
        ('/dev/video1', True, '1230'), ('/dev/video3', True, '1231')]


def test_only_the_sdk_opens_depth_device_and_its_pair_is_dropped_on_failure(monkeypatch):
    device = usb.Device('/dev/video4', 'D435i', '123', False, True, 'my-camera')
    node = Mock(prefix='/arm')
    node.get_clock().now().to_msg.return_value = Time(sec=12)
    node.create_publisher.side_effect = [Mock(), Mock(), Mock()]
    stream = usb.UsbCamera(node, device)
    out = stream.topics
    out.raw.get_subscription_count.return_value = out.jpeg.get_subscription_count.return_value = 0
    out.preview.get_subscription_count.return_value = 0
    sdk = Mock()
    monkeypatch.setattr(usb, 'RealSense', sdk)
    monkeypatch.setattr(usb.cv2, 'VideoCapture', lambda *_: pytest.fail('no V4L2 fallback'))
    stream.tick([out], 'optical')
    sdk.assert_not_called()
    out.preview.get_subscription_count.return_value = 1
    img = np.zeros((480, 640, 3), 'u1')
    depth = AlignedDepth(np.full((480, 640), .4), np.eye(3), np.zeros(5))
    sdk.return_value.read_pair.side_effect = [(img, depth, usb.time.monotonic()), DepthError('depth_sync')]
    stream.tick([out], 'optical')
    sdk.assert_called_once_with('my-camera')
    assert stream.latest_frame[2] is img and stream.latest_frame[3] is depth
    out.preview.publish.assert_called_once()
    stream.tick([out], 'optical')
    assert stream.latest_frame is None and stream.depth_error == 'depth_sync'
    sdk.return_value.release.assert_called_once()
    out.preview.publish.assert_called_once()
    # A competing process may briefly own the camera after a reconnect.
    sdk.side_effect = RuntimeError('xioctl(VIDIOC_S_FMT) failed, errno=16 Last Error: Device or resource busy')
    stream.next_scan = 0.
    stream.tick([out], 'optical')
    assert stream.latest_frame is None and stream.depth_error == 'depth_busy'
    sdk.side_effect = None
    sdk.return_value.read_pair.side_effect = [(img, depth, usb.time.monotonic())]
    stream.next_scan = 0.
    stream.tick([out], 'optical')
    assert stream.latest_frame[3] is depth and not stream.depth_error


def _sdk_device(sdk, serial, asic=None, update_id=None):
    info = {sdk.camera_info.serial_number: serial}
    if asic is not None:
        info[sdk.camera_info.asic_serial_number] = asic
    if update_id is not None:
        info[sdk.camera_info.firmware_update_id] = update_id
    device = Mock()
    device.supports.side_effect = info.__contains__
    device.get_info.side_effect = info.__getitem__
    return device


@pytest.mark.parametrize('usb_serial', ['module-b', 'asic-b', 'update-b'])
def test_resolves_selected_usb_serial_before_starting_sdk_pipeline(monkeypatch, usb_serial):
    sdk = Mock()
    monkeypatch.setitem(sys.modules, 'pyrealsense2', sdk)
    selected = _sdk_device(sdk, 'module-b', 'asic-b', 'update-b')
    sdk.context.return_value.query_devices.return_value = [
        _sdk_device(sdk, 'module-a'), selected]
    profile = sdk.pipeline.return_value.start.return_value
    profile.get_device.return_value = selected
    selected.first_depth_sensor.return_value.get_depth_scale.return_value = .001
    monkeypatch.setattr('rebotarmcontroller.realsense.colour_lens', lambda *_: (np.eye(3), np.zeros(5)))
    camera = RealSense(usb_serial)
    sdk.config.return_value.enable_device.assert_called_once_with('module-b')
    sdk.pipeline.return_value.start.assert_called_once_with(sdk.config.return_value)
    camera.release()
    sdk.pipeline.return_value.stop.assert_called_once()


@pytest.mark.parametrize('serials', [[], [('other', None)], [('a', 'usb'), ('b', 'usb')],
                                     [('usb', None), ('b', 'usb')]])
def test_unknown_or_ambiguous_usb_serial_never_opens_a_camera(monkeypatch, serials):
    sdk = Mock()
    monkeypatch.setitem(sys.modules, 'pyrealsense2', sdk)
    sdk.context.return_value.query_devices.return_value = [
        _sdk_device(sdk, *pair) for pair in serials]
    with pytest.raises(DepthError, match='depth_serial'):
        RealSense('usb')
    sdk.pipeline.return_value.start.assert_not_called()


def test_missing_serial_or_sdk_is_reported(monkeypatch):
    with pytest.raises(DepthError, match='depth_serial'):
        RealSense('')
    monkeypatch.setitem(sys.modules, 'pyrealsense2', None)
    with pytest.raises(DepthError, match='depth_sdk'):
        RealSense('123')


@pytest.mark.parametrize('actual', [('other', 'usb'), ('123', 'other')])
def test_rechecks_module_and_usb_identity_after_start(monkeypatch, actual):
    sdk = Mock()
    monkeypatch.setitem(sys.modules, 'pyrealsense2', sdk)
    sdk.context.return_value.query_devices.return_value = [_sdk_device(sdk, '123', 'usb')]
    sdk.pipeline.return_value.start.return_value.get_device.return_value = _sdk_device(sdk, *actual)
    with pytest.raises(DepthError, match='depth_serial'):
        RealSense('usb')
    sdk.config.return_value.enable_device.assert_called_once_with('123')
    sdk.pipeline.return_value.stop.assert_called_once()


def _frames(rgb, depth):
    frames = Mock()
    for frame, (number, stamp) in [(frames.get_color_frame(), rgb),
                                   (frames.get_depth_frame(), depth)]:
        frame.get_timestamp.return_value = stamp * 1000
        frame.get_frame_timestamp_domain.return_value = 1
        frame.get_frame_number.return_value = number
    return frames


@pytest.mark.parametrize('skew, number', [(.04, 4), (0., 3)])
def test_reject_mismatched_or_replayed_pair_before_processing(skew, number):
    reader = RealSense.__new__(RealSense)
    reader.last_numbers = (3, 3)
    reader.pipeline = Mock()
    frames = _frames((4, 10.), (number, 10.+skew))
    reader.pipeline.try_wait_for_frames.side_effect = [(True, frames), (False, None)]
    with pytest.raises(DepthError, match='depth_sync'):
        reader.read_pair()
    assert reader.last_numbers == (3, 3)


def test_startup_and_brief_skew_drop_bad_pairs_without_reopening(monkeypatch):
    clock = Mock()
    clock.monotonic.return_value = 20.
    clock.time.return_value = 10.
    monkeypatch.setattr('rebotarmcontroller.realsense.time', clock)
    reader = RealSense.__new__(RealSense)
    reader.last_numbers = None
    reader.hardware_clock = 2
    reader.pipeline, reader.align = Mock(), Mock()
    reader.k, reader.d, reader.scale = np.eye(3), np.zeros(5), .001
    aligned = reader.align.process.return_value
    aligned.get_color_frame.return_value.get_data.return_value = np.zeros((480, 640, 3), 'u1')
    aligned.get_depth_frame.return_value.get_data.return_value = np.full((480, 640), 300, 'u2')
    # A D435i can repeat the old depth counter before starting again at 1.
    reader.pipeline.try_wait_for_frames.side_effect = [
        (True, _frames((5, 9.9), (6, 9.63))),
        (True, _frames((6, 9.92), (6, 9.63))),
        (True, _frames((7, 9.7), (7, 9.7))),  # Aligned but stale.
        (True, _frames((35, 9.94), (1, 9.94))),
        (True, _frames((36, 9.97), (2, 9.937))),
        (True, _frames((37, 9.99), (3, 9.99))),
    ]
    assert reader.read_pair()[2] == pytest.approx(19.94)
    assert reader.last_numbers == (35, 1)
    assert reader.read_pair()[2] == pytest.approx(19.99)
    assert reader.last_numbers == (37, 3)
    reader.pipeline.stop.assert_not_called()


def test_continuous_bad_frames_cannot_extend_startup_deadline(monkeypatch):
    clock = Mock()
    clock.monotonic.side_effect = [1., 1., 5.5, 6.1]
    monkeypatch.setattr('rebotarmcontroller.realsense.time', clock)
    reader = RealSense.__new__(RealSense)
    reader.last_numbers = None
    reader.pipeline = Mock()
    wait = reader.pipeline.try_wait_for_frames
    wait.return_value = True, _frames((8, 10.), (7, 9.9))
    with pytest.raises(DepthError, match='depth_sync'):
        reader.read_pair()
    assert [call.args[0] for call in wait.call_args_list] == [5000, 500]
    assert reader.last_numbers is None


def test_inverse_brown_matches_sdk_rays_and_rejects_bad_intrinsics():
    rs = pytest.importorskip('pyrealsense2')
    intr = rs.intrinsics()
    intr.width, intr.height, intr.fx, intr.fy = 640, 480, 485., 484.
    intr.ppx, intr.ppy = 318., 238.
    intr.coeffs = [-.07, .014, .001, .0002, 0.]
    intr.model = rs.distortion.inverse_brown_conrady
    k, d = colour_lens(rs, intr)
    pixels = [[6., 41.], [119., 78.], [237., 371.], [489., 161.], [632., 463.]]
    rays = np.array([rs.rs2_deproject_pixel_to_point(intr, px, 1.) for px in pixels])
    projected = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), k, d)[0]
    np.testing.assert_allclose(projected[:, 0], pixels, atol=.15)
    intr.fx = 0.
    with pytest.raises(DepthError, match='depth_lens'):
        colour_lens(rs, intr)


def test_librealsense_aligns_software_frames_and_scales_z16():
    rs = pytest.importorskip('pyrealsense2')
    device = rs.software_device()
    sensors = []
    frames = rs.frame_queue(4)
    combined = rs.frame_queue(2)
    k = rs.intrinsics()
    k.width, k.height, k.fx, k.fy, k.ppx, k.ppy = 640, 480, 485., 485., 320., 240.
    k.coeffs, k.model = [0.]*5, rs.distortion.none
    streams = [('Depth', rs.stream.depth, rs.format.z16, 2), ('Color', rs.stream.color, rs.format.bgr8, 3)]
    try:
        for i, (name, channel, fmt, bpp) in enumerate(streams):
            sensor = device.add_sensor(name)
            st = rs.video_stream()
            st.type, st.index, st.uid, st.width, st.height = channel, 0, i+1, 640, 480
            st.fps, st.bpp, st.fmt, st.intrinsics = 30, bpp, fmt, k
            profile = sensor.add_video_stream(st).as_video_stream_profile()
            if i == 0:
                sensor.add_read_only_option(rs.option.depth_units, .0005)
            sensor.open(profile)
            sensor.start(frames)
            sensors.append((sensor, profile, bpp))
        extr = rs.extrinsics()
        extr.rotation, extr.translation = np.eye(3).ravel().tolist(), [.005, 0., 0.]
        sensors[0][1].register_extrinsics_to(sensors[1][1], extr)
        img = np.full((480, 640, 3), [27, 105, 201], np.uint8)
        dep = np.full((480, 640), 1000, np.uint16)
        dep[30:110, 70:130] = 700
        for (sensor, profile, bpp), pixels in zip(sensors, [dep, img]):
            f = rs.software_video_frame()
            f.pixels, f.stride, f.bpp, f.timestamp = pixels, 640*bpp, bpp, 1033.
            f.frame_number, f.domain, f.profile = 1, rs.timestamp_domain.hardware_clock, profile
            if bpp == 2:
                f.depth_units = .0005
            sensor.on_video_frame(f)
        first = frames.wait_for_frame(500)

        def join(frame, source):
            source.frame_ready(source.allocate_composite_frame([first, frame]))

        process = rs.processing_block(join)
        process.start(combined)
        process.invoke(frames.wait_for_frame(500))
        reader = RealSense.__new__(RealSense)
        reader.pipeline = Mock()
        reader.pipeline.try_wait_for_frames.return_value = True, combined.wait_for_frame(500).as_frameset()
        reader.k, reader.d = colour_lens(rs, k)
        reader.last_numbers = reader.offset = None
        reader.scale = .0005
        reader.hardware_clock = rs.timestamp_domain.hardware_clock
        reader.align = rs.align(rs.stream.color)
        bgr, depth, _ = reader.read_pair()
        np.testing.assert_array_equal(bgr, img)
        assert depth.metres[100, 100] == pytest.approx(.35)
        assert depth.metres[240, 320] == pytest.approx(.5)
        # The 5 mm baseline must translate the left edge by ~7 pixels.
        assert np.where(np.isclose(depth.metres[60], .35))[0][0] in range(75, 79)
    finally:
        for sensor, _, _ in sensors:
            sensor.stop()
            sensor.close()
