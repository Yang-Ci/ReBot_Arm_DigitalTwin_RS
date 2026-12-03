"""Only the read-status, read-version and single-shutter K19 commands are exposed."""
from dataclasses import asdict, dataclass
import ipaddress
import math
import socket
import struct
import threading
import time

STATUS_REQUEST = b"FDWN\x00\x00\x01\x00\x00\x00"
VERSION_REQUEST = b"FDWN\x20\x00\x09\x00\x00\x00"
SHUTTER_REQUEST = b"JHCM\x44\x00\x01"


class CaptureUnknown(RuntimeError):
    """The shutter may have been delivered; another shutter must not be sent."""


@dataclass(frozen=True)
class CameraStatus:
    mode: int
    sd_flags: int
    photos: int

    @property
    def sd_ready(self):
        return not bool(self.sd_flags & 1)

    def snapshot(self):
        return {**asdict(self), "sd_ready": self.sd_ready}


def decode_reply(packet, main, sub):
    if len(packet) < 10 or packet[:4] != b"FDWN":
        return None
    got_main, got_sub, length = struct.unpack_from("<HHH", packet, 4)
    if (got_main, got_sub) != (main, sub) or len(packet) != length + 10:
        return None
    return packet[10:]


def decode_status(packet):
    payload = decode_reply(packet, 0, 1)
    if payload is None or len(payload) < 14:
        return None
    return CameraStatus(payload[0], payload[1], struct.unpack_from("<I", payload, 10)[0])


class K19Camera:
    def __init__(self, host="192.168.33.1", *, local_port=20001,
                 status_port=20001, shutter_port=20000,
                 request_timeout=.6, capture_timeout=5.):
        self.host = str(ipaddress.IPv4Address(host))
        if any(isinstance(p, bool) or not isinstance(p, int) or not 0 <= p <= 65535
               for p in (local_port, status_port, shutter_port)):
            raise ValueError("invalid UDP port")
        for timeout in (request_timeout, capture_timeout):
            if not isinstance(timeout, (int, float)) or not math.isfinite(timeout) or timeout <= 0:
                raise ValueError("timeouts must be positive and finite")
        self.status_port, self.shutter_port = status_port, shutter_port
        self.request_timeout, self.capture_timeout = request_timeout, capture_timeout
        self.lock = threading.RLock()
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            # Exclusive bind: do not compete with JoyPrt Pro or another bridge.
            self.socket.bind(("0.0.0.0", local_port))
        except BaseException:
            self.socket.close()
            raise

    def close(self):
        with self.lock:
            self.socket.close()

    def _query(self, request, decode, timeout=None):
        # Protocol has no transaction ID. Drain already queued replies before
        # querying; one serialized reader owns this socket throughout capture.
        self.socket.setblocking(False)
        while True:
            try:
                self.socket.recvfrom(65535)
            except BlockingIOError:
                break
        self.socket.sendto(request, (self.host, self.status_port))
        deadline = time.monotonic() + (self.request_timeout if timeout is None else timeout)
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                raise TimeoutError("K19 未响应，请检查相机热点和路由")
            self.socket.settimeout(left)
            try:
                packet, source = self.socket.recvfrom(65535)
            except TimeoutError as exc:
                raise TimeoutError("K19 未响应，请检查相机热点和路由") from exc
            if source != (self.host, self.status_port):
                continue
            result = decode(packet)
            if result is not None:
                return result

    def status(self, timeout=None):
        with self.lock:
            return self._query(STATUS_REQUEST, decode_status, timeout)

    def version(self):
        with self.lock:
            payload = self._query(VERSION_REQUEST, lambda p: decode_reply(p, 0x20, 9))
            return payload.rstrip(b"\0").decode("utf-8", "replace")[:128]

    def capture(self, on_status=lambda s: None):
        with self.lock:
            before = self.status()
            on_status(before)
            if not before.sd_ready:
                raise RuntimeError("相机存储卡未就绪，未发送快门")
            # Do not send mode changes, print commands or shutter retries.
            # Even a send error is ambiguous at this boundary.
            try:
                count = self.socket.sendto(SHUTTER_REQUEST, (self.host, self.shutter_port))
                if count != len(SHUTTER_REQUEST):
                    raise OSError("incomplete UDP send")
                deadline = time.monotonic() + self.capture_timeout
                while time.monotonic() < deadline:
                    time.sleep(min(.15, max(0., deadline - time.monotonic())))
                    left = deadline - time.monotonic()
                    if left <= 0:
                        break
                    try:
                        after = self.status(timeout=min(self.request_timeout, left))
                    except TimeoutError:
                        continue
                    on_status(after)
                    if not after.sd_ready:
                        raise CaptureUnknown("快门发送后存储卡状态改变，结果未知；未重试")
                    if after.photos == before.photos + 1:
                        return {"photos_before": before.photos, "photos_after": after.photos,
                                "verification": "photo_count_increment", "printed": None}
                    if after.photos != before.photos:
                        raise CaptureUnknown("相机照片计数发生非预期变化，结果未知；未重试")
                raise CaptureUnknown("快门已发送但未确认新增照片，结果未知；未重试")
            except CaptureUnknown:
                raise
            except Exception as exc:
                raise CaptureUnknown("快门发送或确认异常，结果未知；未重试") from exc
