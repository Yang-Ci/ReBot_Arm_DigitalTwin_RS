"""Exercise the user's real K19 client against an in-process UDP camera."""
import importlib.util
import socket
import struct
import threading
import unittest
from contextlib import closing
from pathlib import Path

spec = importlib.util.spec_from_file_location("k19_camera", Path("/home/robot/k19-camera-control/k19_camera.py"))
k19 = importlib.util.module_from_spec(spec)
import sys
sys.modules[spec.name] = k19
spec.loader.exec_module(k19)


class CameraProtocolTest(unittest.TestCase):
    def test_single_shutter_and_photo_count_confirmation(self):
        with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as status, \
             closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as shutter:
            status.bind(("127.0.0.1", 0)); shutter.bind(("127.0.0.1", 0))
            status.settimeout(.05); shutter.settimeout(.05)
            stop = threading.Event()
            shots = []
            def device():
                while not stop.is_set():
                    try:
                        packet, addr = status.recvfrom(128)
                        if packet == k19.STATUS_REQUEST:
                            payload = bytearray(14)
                            struct.pack_into('<I', payload, 10, 13 + len(shots))
                            status.sendto(b'FDWN' + struct.pack('<HHH', 0, 1, len(payload)) + payload, addr)
                    except TimeoutError:
                        pass
                    try:
                        packet, _ = shutter.recvfrom(128)
                        shots.append(packet)
                    except TimeoutError:
                        pass
            thread = threading.Thread(target=device, daemon=True); thread.start()
            try:
                with closing(k19.K19Camera('127.0.0.1', local_port=0,
                        status_port=status.getsockname()[1], shutter_port=shutter.getsockname()[1],
                        request_timeout=.5, capture_timeout=2)) as camera:
                    result = camera.capture()
                self.assertEqual(result['photos_after'], 14)
                self.assertEqual(shots, [k19.SHUTTER_REQUEST])
            finally:
                stop.set(); thread.join(timeout=1)


if __name__ == '__main__':
    unittest.main()
