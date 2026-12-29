"""One serial-bound RealSense colour + aligned metric depth stream.

Importing this module does not load librealsense, enumerate devices or start a
pipeline. Only the subscribed CameraHub input owns the device.
"""
from dataclasses import dataclass
import time

import numpy as np


@dataclass(frozen=True)
class AlignedDepth:
    metres: np.ndarray
    intrinsic: np.ndarray
    distortion: np.ndarray


class DepthError(RuntimeError):
    """Errors have codes that the camera panel can display."""


def _matching_serial(rs, device, usb_serial):
    """Return the pipeline serial only for the camera selected in sysfs."""
    if not device.supports(rs.camera_info.serial_number):
        return None
    serial = device.get_info(rs.camera_info.serial_number)
    # Some D435i units expose the ASIC serial over USB. enable_device()
    # requires the module serial even when both IDs belong to the same unit.
    if serial == usb_serial:
        return serial
    for field in (rs.camera_info.asic_serial_number, rs.camera_info.firmware_update_id):
        if device.supports(field) and device.get_info(field) == usb_serial:
            return serial
    return None


def colour_lens(rs, intr):
    """Return the OpenCV model of the *colour* stream after depth alignment."""
    k = np.array([[intr.fx, 0., intr.ppx], [0., intr.fy, intr.ppy], [0., 0., 1.]])
    d = np.array(intr.coeffs, dtype=float)
    if (not np.isfinite(k).all() or not np.isfinite(d).all() or d.shape != (5,) or
            min(intr.fx, intr.fy) <= 0 or not 0 <= intr.ppx < intr.width or not 0 <= intr.ppy < intr.height):
        raise DepthError('depth_lens')
    if not np.any(d) or intr.model == rs.distortion.brown_conrady:
        return k, d
    if intr.model != rs.distortion.inverse_brown_conrady:
        raise DepthError('depth_lens')
    # Inverse Brown coefficients are NOT OpenCV forward distortion. Fit the
    # forward model to SDK rays and reject lenses it cannot represent.
    u, v = np.meshgrid(np.linspace(0, intr.width-1, 25), np.linspace(0, intr.height-1, 19))
    uv = np.stack((u.ravel(), v.ravel()), axis=1)
    x, y, _ = np.array([rs.rs2_deproject_pixel_to_point(intr, p.tolist(), 1.) for p in uv]).T
    r = x*x + y*y
    a = np.vstack((np.c_[x*r, x*r*r, 2*x*y, r+2*x*x, x*r**3],
                   np.c_[y*r, y*r*r, r+2*y*y, 2*x*y, y*r**3]))
    b = np.r_[(uv[:, 0]-intr.ppx)/intr.fx - x, (uv[:, 1]-intr.ppy)/intr.fy - y]
    d = np.linalg.lstsq(a, b, rcond=None)[0]
    if not np.isfinite(d).all() or np.max(abs(a@d-b))*max(intr.fx, intr.fy) > .15:
        raise DepthError('depth_lens')
    return k, d


class RealSense:
    def __init__(self, serial):
        if not serial:
            raise DepthError('depth_serial')
        try:
            import pyrealsense2 as rs
        except (ImportError, OSError) as exc:
            raise DepthError('depth_sdk') from exc
        context = rs.context()
        matches = [s for device in context.query_devices()
                   if (s := _matching_serial(rs, device, serial))]
        if len(matches) != 1:
            raise DepthError('depth_serial')
        sdk_serial = matches[0]
        config = rs.config()
        config.enable_device(sdk_serial)
        config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        self.align = rs.align(rs.stream.color)
        self.pipeline = rs.pipeline(context)
        self.last_numbers = None
        self.offset = None
        self.hardware_clock = rs.timestamp_domain.hardware_clock
        profile = self.pipeline.start(config)
        try:
            device = profile.get_device()
            if _matching_serial(rs, device, serial) != sdk_serial:
                raise DepthError('depth_serial')
            self.scale = device.first_depth_sensor().get_depth_scale()
            if not 1e-6 <= self.scale <= .005:
                raise DepthError('depth_frame')
            stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
            self.k, self.d = colour_lens(rs, stream.get_intrinsics())
        except Exception:
            self.release()
            raise

    def read_pair(self):
        # On some D435i units the SDK repeats a stale depth frame while the
        # sensors start, then restarts the depth counter. Reopening on the
        # first bad pair would keep the camera in this state indefinitely.
        deadline = time.monotonic() + (5.0 if self.last_numbers is None else 1.5)
        error = 'depth_frame'
        while (remaining := deadline - time.monotonic()) > 0:
            ok, frames = self.pipeline.try_wait_for_frames(max(1, int(remaining * 1000)))
            if not ok:
                break
            try:
                return self._decode_pair(frames)
            except DepthError as exc:
                error = str(exc)  # Drop the whole pair, never relax the sync checks.
        raise DepthError(error)

    def _decode_pair(self, frames):
        rgb, depth = frames.get_color_frame(), frames.get_depth_frame()
        if not rgb or not depth:
            raise DepthError('depth_frame')
        domain = rgb.get_frame_timestamp_domain()
        t, z = rgb.get_timestamp()*.001, depth.get_timestamp()*.001
        numbers = rgb.get_frame_number(), depth.get_frame_number()
        if (domain != depth.get_frame_timestamp_domain() or not abs(t-z) <= .025 or
                (self.last_numbers and any(a <= b for a, b in zip(numbers, self.last_numbers)))):
            raise DepthError('depth_sync')
        # System/global timestamps are Unix milliseconds. On the device clock
        # track the smallest observed offset, not the current delivery time.
        if domain == self.hardware_clock:
            delta = time.monotonic() - min(t, z)
            self.offset = min(delta, self.offset) if self.offset is not None else delta
            captured = min(t, z) + self.offset
        else:
            captured = time.monotonic() - (time.time()-min(t, z))
        aligned = self.align.process(frames)
        color, registered = aligned.get_color_frame(), aligned.get_depth_frame()
        if not color or not registered or not -.025 <= time.monotonic()-captured <= .20:
            raise DepthError('depth_sync')
        bgr = np.asanyarray(color.get_data()).copy()
        raw = np.asanyarray(registered.get_data())
        if bgr.shape != (480, 640, 3) or raw.shape != bgr.shape[:2] or raw.dtype != np.uint16:
            raise DepthError('depth_frame')
        metres = raw.astype(np.float32) * np.float32(self.scale)
        self.last_numbers = numbers
        return bgr, AlignedDepth(metres, self.k, self.d), captured

    def release(self):
        try:
            self.pipeline.stop()
        except RuntimeError:
            pass  # An unplug may have already stopped both sensors.
