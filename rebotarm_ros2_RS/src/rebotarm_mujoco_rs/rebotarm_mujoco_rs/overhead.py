"""Full-frame RGB-D capture for the fixed MuJoCo overhead camera."""
from __future__ import annotations

from pathlib import Path
import struct

import mujoco
import numpy as np

from .wrist_cameras import load_with_wrist_camera


def overhead_model(path: Path) -> mujoco.MjModel:
    """Reduce subpixel STEP detail only in the overhead camera's private model."""
    # At the table one pixel covers ~2 mm. Cluster arm vertices on a 1 mm grid
    # before GL upload. Keep the original object, table and collision geometry.
    triangle = np.dtype([("normal", "<f4", 3), ("xyz", "<f4", (3, 3)), ("attribute", "<u2")])
    assets = {}
    for file in (path.parent.parent / "meshes/visual").glob("step_*.stl"):
        if file.stat().st_size < 100_000:
            continue
        raw = file.read_bytes()
        count, = struct.unpack_from("<I", raw, 80)
        if len(raw) != 84 + count * triangle.itemsize:
            continue
        mesh = np.frombuffer(raw, dtype=triangle, offset=84).copy()
        points = mesh["xyz"]
        points[:] = np.rint(points * 1000) / 1000
        normals = np.cross(points[:, 1] - points[:, 0], points[:, 2] - points[:, 0])
        sizes = np.linalg.norm(normals, axis=1)
        keep = sizes > 1e-7
        mesh = mesh[keep]
        if len(mesh) < 16:
            continue
        mesh["normal"] = normals[keep] / sizes[keep, None]
        assets[file.name] = raw[:80] + struct.pack("<I", len(mesh)) + mesh.tobytes()
    return load_with_wrist_camera(path, assets=assets)


class OverheadRenderer:
    """Read both buffers from one perspective render, including arm occlusions."""

    def __init__(self, model, camera_id, width, height):
        self.model = model
        self.camera = mujoco.MjvCamera()
        self.camera.type = mujoco.mjtCamera.mjCAMERA_FIXED
        self.camera.fixedcamid = camera_id
        self.options = mujoco.MjvOption()
        self.scene = mujoco.MjvScene(model, maxgeom=10000)
        self.rect = mujoco.MjrRect(0, 0, width, height)
        self.gl = mujoco.GLContext(width, height)
        self.gl.make_current()
        self.context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_100.value)
        mujoco.mjr_setBuffer(mujoco.mjtFramebuffer.mjFB_OFFSCREEN, self.context)
        self.context.readDepthMap = mujoco.mjtDepthMap.mjDEPTH_ZEROFAR
        self.rgb = np.empty((height, width, 3), dtype=np.uint8)
        self.depth = np.empty((height, width), dtype=np.float32)

    def render(self, data):
        self.gl.make_current()
        mujoco.mjv_updateScene(self.model, data, self.options, None, self.camera,
                               mujoco.mjtCatBit.mjCAT_ALL, self.scene)
        self.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
        mujoco.mjr_render(self.rect, self.scene, self.context)
        mujoco.mjr_readPixels(self.rgb, self.depth, self.rect, self.context)
        # Invert the perspective projection for reverse Z (near=1, far=0).
        near = self.model.stat.extent * self.model.vis.map.znear
        far = self.model.stat.extent * self.model.vis.map.zfar
        metres = near * far / (near + self.depth[::-1] * (far - near))
        return self.rgb[::-1], metres

    def close(self):
        self.context.free()
        self.gl.free()
