"""Unfinished wrist calibration measurements, separate from verified profiles."""
import hashlib
import json
from datetime import datetime, timezone
from uuid import uuid4

import numpy as np

from .calibration import MAX_SAMPLES, PATTERN, Rejected, Sample, checked_lens, distinct, require
from .storage import atomic_json


MAX_FILE_BYTES = 512 * 1024  # Includes room for 36 full sets of subpixel coordinates.


class WristSamples:
    """A snapshot for one request. The camera service serialises all edits."""

    def __init__(self, root, device, model):
        """Read one complete set for the selected camera and robot model."""
        # RealSense has a USB serial even when the /dev node and port change.
        # For other cameras retain the hub's port/interface-specific identity.
        key = device.key
        if device.rgbd and device.serial:
            key = 'rs' + hashlib.sha256(device.serial.encode()).hexdigest()[:16]
        require(key.isalnum(), 'camera')
        self.path = root / f'usb_{key}.samples.json'
        self.device = key
        self.model = model
        self.samples = []
        self.board = ()
        self.lens = None
        self.revision = 'empty'
        self.invalid = False
        try:
            with self.path.open('rb') as stream:
                raw = stream.read(MAX_FILE_BYTES + 1)
        except FileNotFoundError:
            return
        except OSError as exc:
            raise Rejected('samples_io') from exc

        try:
            require(len(raw) <= MAX_FILE_BYTES, 'samples_invalid')
            self._restore(json.loads(raw))
        except (ValueError, TypeError, KeyError, IndexError, OverflowError, RecursionError,
                np.linalg.LinAlgError):
            # Leave unreadable data intact until an explicit reset.
            self.invalid = True
            self.revision = 'invalid-' + hashlib.sha256(raw).hexdigest()

    def _restore(self, doc):
        require(doc['schema'] == 1 and doc['device'] == self.device and doc['model'] == self.model
                and doc['mount'] == 'wrist' and doc['pattern'] == list(PATTERN)
                and isinstance(doc['revision'], str) and len(doc['revision']) == 32
                and isinstance(doc['samples'], list) and 1 <= len(doc['samples']) <= MAX_SAMPLES,
                'samples_invalid')
        size = tuple(doc['size'])
        square, height = doc['square_mm'], doc['board_height_mm']
        require(len(size) == 2 and all(type(d) is int and 0 < d <= 65536 for d in size)
                and type(square) in (float, int) and 15 <= square <= 22
                and type(height) in (float, int) and 0 <= height <= 40, 'samples_invalid')
        samples = []
        for row in doc['samples']:
            pose = np.asarray(row['base_tcp'], dtype=float)
            pixels = np.asarray(row['pixels'], dtype=np.float32)
            require(pose.shape == (4, 4) and np.isfinite(pose).all()
                    and np.allclose(pose[3], [0, 0, 0, 1])
                    and np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=1e-6)
                    and np.linalg.det(pose[:3, :3]) > .999
                    and pixels.shape == (PATTERN[0]*PATTERN[1], 2)
                    and np.all((pixels > 6) & (pixels < np.array(size)-6)), 'samples_invalid')
            distinct(samples, pose)
            samples.append(Sample(pose, pixels))
        # Legacy snapshots have no colour model. Use the matching camera's
        # current SDK model at solve time, without rewriting them on load.
        if 'colour_lens' in doc:
            model = doc['colour_lens']
            self.lens = checked_lens(size, model['intrinsic'], model['distortion'], 'samples_invalid')
        self.samples = samples
        self.board = (size, square, height)
        self.revision = doc['revision']

    def save(self, samples, board=(), *, lens=None):
        """Commit first. A failed write must not advance the displayed count."""
        revision = uuid4().hex if samples else 'empty'
        try:
            if samples:
                size, square, height = board
                doc = {
                    'schema': 1, 'device': self.device, 'model': self.model, 'mount': 'wrist',
                    'pattern': PATTERN, 'revision': revision,
                    'saved_at': datetime.now(timezone.utc).isoformat(),
                    'size': size, 'square_mm': square, 'board_height_mm': height,
                    'samples': [{'base_tcp': s.base_tcp.tolist(), 'pixels': s.pixels.tolist()}
                                for s in samples],
                }
                if lens is not None:
                    k, d = checked_lens(size, *lens)
                    doc['colour_lens'] = dict(intrinsic=k.tolist(), distortion=d.tolist())
                atomic_json(self.path, doc)
            else:
                self.path.unlink(missing_ok=True)
        except (OSError, ValueError) as exc:
            raise Rejected('samples_io') from exc
        self.samples = samples
        self.board = board if samples else ()
        self.lens = lens if samples else None
        self.revision = revision
        self.invalid = False
