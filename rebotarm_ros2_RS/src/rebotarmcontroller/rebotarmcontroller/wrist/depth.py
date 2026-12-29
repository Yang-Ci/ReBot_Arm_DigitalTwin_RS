"""Metric tabletop reconstruction. No motion, no fallback to RGB-only positions.

All grasp measurements are in the robot base frame in metres. Local clouds
are display-only and never carry targets. Fitting uses the full depth map.
"""
from base64 import b64encode
from dataclasses import dataclass, replace
from functools import lru_cache
import math
from types import SimpleNamespace

import cv2
import numpy as np

from .blocks import Block, HUES, colour_contours, rotation, same_target
from .calibration import Calibration, Rejected, checked_lens, match_lens, require, transform
from .storage import assign, draw_slots, project_slot, room_for_fingers, separation


@lru_cache(maxsize=4)
def rays(size, k, d):
    u, v = np.indices(size, dtype=np.float32)
    uv = np.stack((u, v), axis=-1).transpose(1, 0, 2).copy()
    xy = cv2.undistortPoints(uv.reshape(-1, 2), np.reshape(k, (3, 3)), np.array(d))
    return np.dstack((xy.reshape(uv.shape), np.ones(uv.shape[:2], np.float32)))


def valid_ranges(depth):
    """Reject empty or mostly unusable depth before a move to observation."""
    z = depth.metres
    valid = (z > .105) & (z < 1.35)
    require(np.count_nonzero(valid) > z.size*.25, 'depth_sparse')
    return valid


def check_lens(depth, cal):
    k, d = checked_lens(cal.size, depth.intrinsic, depth.distortion)
    if cal.mount == 'fixed' or cal.metrics.get('lens_source') == 'sdk':
        match_lens((k, d), (cal.intrinsic, cal.distortion))
        return
    # Previously verified wrist profiles used independently fitted intrinsics.
    require(k.shape == (3, 3) and np.isfinite(k).all() and
            np.all(abs(k[:2, 2] - cal.intrinsic[:2, 2]) < np.array(cal.size)*.04) and
            np.all(abs(k.diagonal()[:2]/cal.intrinsic.diagonal()[:2]-1) < .055), 'depth_lens')


def _project(image, depth, cal, camera, valid):
    require(cal.size == image.shape[1::-1], 'resolution')
    require(depth is not None and depth.metres.shape == image.shape[:2], 'depth_frame')
    check_lens(depth, cal)
    directions = rays(cal.size, tuple(cal.intrinsic.ravel()), tuple(cal.distortion))
    world = directions @ camera[:3, :3].T.astype(np.float32)
    world *= np.where(valid, depth.metres, 0.)[..., None]
    world += camera[:3, 3].astype(np.float32)
    return world, valid


def cloud(image, depth, cal, camera):
    require(camera[2, 2] < -.5, 'look_down')
    require(depth is not None, 'depth_frame')
    return _project(image, depth, cal, camera, valid_ranges(depth))


def workspace(x, y):
    # Include a border for fingers and partially visible obstacles.
    return (x >= .085) & (x <= .59) & (abs(y) <= .45) & (x*x + y*y < .61**2)


def _plane(world, valid, *, preview=False):
    """Fit Z as a function of XY. Loose fits are for display only."""
    pts = world[::5, ::5][valid[::5, ::5]].astype(float)
    require(len(pts) >= 450, 'depth_sparse')
    # Draw non-collinear triplets deterministically so identical frames yield
    # identical output. A few dozen hypotheses suffice for a visible tabletop.
    rng = np.random.default_rng(75)
    a, b, c = pts[rng.integers(len(pts), size=(3, 80))]
    normals = np.cross(b-a, c-a)
    slope_limit = .30 if preview else .06
    ok = (abs(normals[:, 2]) > .0008) & (np.linalg.norm(normals[:, :2], axis=1)
                                       < slope_limit*abs(normals[:, 2]))
    require(ok.any(), 'depth_plane')
    slopes = -normals[ok, :2] / normals[ok, 2:]
    intercept = a[ok, 2] - np.sum(slopes*a[ok, :2], axis=1)
    errors = pts[:, :2] @ slopes.T + intercept - pts[:, 2:]
    best = np.argmax((abs(errors) < .004).sum(axis=0))
    distance = errors[:, best]
    design = np.c_[pts[:, :2], np.ones(len(pts))]
    for band in ((.009, .006) if preview else (.005, .0035)):
        support = abs(distance) < band
        require(support.sum() >= max(400, (.25 if preview else .4)*len(pts)), 'depth_plane')
        plane = np.linalg.lstsq(design[support], pts[support, 2], rcond=None)[0]
        distance = design @ plane - pts[:, 2]
    support_xy = pts[support, :2]
    rms = np.sqrt(np.mean(distance[support]**2))
    require(rms < (.005 if preview else .0023) and np.linalg.eigvalsh(np.cov(support_xy.T))[0] > .023**2,
            'depth_plane')
    hull = cv2.convexHull(support_xy.astype(np.float32))
    rim = cv2.approxPolyDP(hull, .003, True).reshape(-1, 2)
    return plane, rim, rms


def fit_table(world, valid, cal):
    """Robust near-horizontal plane, independently checked against the board."""
    plane, rim, rms = _plane(world, valid)
    x, y, z = plane
    # Check the discrepancy across the covered table, not just at its centre.
    require(len(rim) >= 3 and math.hypot(x, y) <= math.tan(math.radians(2)) and
            all(abs(x*u + y*v + z - cal.table_z(u, v)) <= .005 for u, v in rim), 'depth_table')
    normal = np.array([x, y, -1.])
    normal /= np.linalg.norm(normal)
    axis = np.cross(cal.base_board[:3, 1], normal)
    axis /= np.linalg.norm(axis)
    centre = cal.base_board[:3, 3].copy()
    centre[2] = x*centre[0] + y*centre[1] + z - cal.board_height_mm*.001/normal[2]
    board = transform(np.column_stack((axis, np.cross(normal, axis), normal)), centre)
    measured = replace(cal, base_board=board)
    return measured, plane, np.c_[rim, rim @ plane[:2] + z].round(5).tolist(), float(rms*1000)


def urdf_preview(image, depth, cal, tcp, issue):
    """Partial scene after a failed nominal scan. No targets, plans or usable pose."""
    valid = (depth.metres > .105) & (depth.metres < 1.35)
    world, valid = _project(image, depth, cal, cal.camera_pose(tcp), valid)
    x, y, z = np.moveaxis(world, 2, 0)
    keep = valid & workspace(x, y) & (z > -.10) & (z < .50)
    if keep.sum() < 450:
        return local_tabletop(image, depth, cal.tcp_camera, 'outside_workspace')
    result = dict(mount='urdf', preview_only=True, issues=[issue], objects=[],
                  cloud=pack_cloud(world, image, keep, np.zeros_like(keep)),
                  coverage=round(float(valid.mean())*100, 1), rim=[], rms_mm=None)
    try:
        plane, rim, rms = _plane(world, keep, preview=True)
    except Rejected:
        return result
    result.update(rim=np.c_[rim, rim @ plane[:2] + plane[2]].round(5).tolist(),
                  rms_mm=round(float(rms*1000), 2),
                  tilt_deg=round(math.degrees(math.atan(np.linalg.norm(plane[:2]))), 2),
                  table_mm=round(float(np.mean(rim, axis=0) @ plane[:2] + plane[2])*1000, 1))
    return result


def _local_plane(wrist, valid, optical):
    """Estimate a display orientation only. Never use it for grasp poses."""
    pts = wrist[::6, ::6][valid[::6, ::6]]
    require(len(pts) >= 250, 'depth_sparse')
    # A camera-only view can be at any roll/pitch. Use perpendicular distances.
    rng = np.random.default_rng(435)
    a, b, c = pts[rng.integers(len(pts), size=(3, 128))]
    normals = np.cross(b-a, c-a)
    lengths = np.linalg.norm(normals, axis=1)
    good = lengths > .001
    require(good.any(), 'depth_plane')
    normals = normals[good]/lengths[good, None]
    residual = pts @ normals.T - (normals*a[good]).sum(axis=1)
    distance = residual[:, np.argmax((abs(residual) < .005).sum(axis=0))]
    for band in (.007, .004):
        support = pts[abs(distance) < band]
        require(len(support) >= max(200, .20*len(pts)), 'depth_plane')
        center = support.mean(axis=0)
        _, spread, basis = np.linalg.svd(support-center, full_matrices=False)
        require(spread[1]/math.sqrt(len(support)) > .02, 'depth_plane')
        normal = basis[-1]
        distance = (pts-center) @ normal
    if normal @ (optical[:3, 3]-center) < 0:
        normal = -normal
    forward = np.cross(normal, optical[:3, 0])
    require(np.linalg.norm(forward) > .20, 'depth_plane')
    forward /= np.linalg.norm(forward)
    axes = np.column_stack((np.cross(forward, normal), forward, normal))
    local = (wrist-center) @ axes
    xs, ys, zs = np.moveaxis(local, 2, 0)
    extent = (support-center) @ axes
    lo, hi = np.quantile(extent[:, :2], [.01, .99], axis=0)
    keep = (valid & (zs > -.015) & (zs < .30) & (xs > lo[0]-.045) & (xs < hi[0]+.045)
            & (ys > lo[1]-.045) & (ys < hi[1]+.045))
    return local, keep, round(float(np.mean(extent[:, 2]**2)**.5*1000), 2)


def local_tabletop(image, depth, optical, issue='local_table'):
    """Read-only scene with no assumption about the robot's base pose."""
    size = image.shape[1::-1]
    k, d = checked_lens(size, depth.intrinsic, depth.distortion)
    valid = (depth.metres > .105) & (depth.metres < 1.35)
    require(valid.sum() >= 450, 'depth_sparse')
    xyz = rays(size, tuple(k.ravel()), tuple(d)) * np.where(valid, depth.metres, 0.)[:, :, None]
    wrist = xyz @ optical[:3, :3].T + optical[:3, 3]
    try:
        local, keep, rms = _local_plane(wrist, valid & (depth.metres < .9), optical)
        frame = 'table'
    except Rejected:
        # A bare point cloud still helps the operator aim the lens. Show
        # right/forward/up in viewer coordinates, without inventing a table.
        local = np.stack((xyz[..., 0], xyz[..., 2], -xyz[..., 1]), axis=-1)
        keep, rms, frame, issue = valid, None, 'camera', 'local_view'
    cloud = pack_cloud(local, image, keep, np.zeros_like(keep), budget=76800)
    require(cloud['count'] > 0, 'depth_sparse')
    return dict(mount='urdf', frame=frame, preview_only=True, issues=[issue], objects=[],
                cloud=cloud, coverage=round(float(valid.mean())*100, 1), rim=[], rms_mm=rms)


def pack_cloud(world, image, keep, fitted, *, budget=19200):
    """xyz int16 millimetres little-endian and sRGB bytes."""
    step = max(1, math.ceil(math.sqrt(keep.size / budget)))
    use = keep[::step, ::step]
    xyz = np.rint(world[::step, ::step][use]*1000).astype('<i2')
    rgb = image[::step, ::step][use][:, ::-1]
    packed = np.column_stack((xyz.view(np.uint8), rgb))
    # One bit per sampled pixel preserves the organised cloud topology. The
    # browser can draw a surface without interpolating over missing ranges.
    mask = np.packbits(use, bitorder='little')
    solids = np.packbits(fitted[::step, ::step][use], bitorder='little')
    return dict(format='xyz16le-rgb8-mm', count=len(packed), data=b64encode(packed.tobytes()).decode('ascii'),
                grid=list(use.shape), mask=b64encode(mask.tobytes()).decode('ascii'),
                solids=b64encode(solids.tobytes()).decode('ascii'))


def top_colour(hsv):
    hue, s, v = hsv.T
    vivid = (s >= 88) & (v >= 45)
    for key, ranges in HUES.items():
        if sum(np.count_nonzero(vivid & (hue >= lo) & (hue <= hi)) for lo, hi in ranges) >= .75*len(hue):
            return key
    raise Rejected('unknown_part')


def measure(xyz, height, pixels, hsv, cal, camera):
    """Fit the horizontal top, excluding the visible sides of an oblique view."""
    h = float(np.quantile(height, .8))
    top = abs(height-h) <= .0035
    require(80 <= top.sum() and top.mean() >= .28, 'depth_top')
    h = float(np.median(height[top]))
    require(.018 <= h <= .093 and np.quantile(abs(height[top]-h), .9) < .003,
            'depth_top')
    uv = pixels[top]
    color = top_colour(hsv[uv[:, 1], uv[:, 0]])
    # Re-intersect the top rays with their measured plane. Taking extrema of
    # noisy raw XYZ would systematically enlarge the jaw width off-axis.
    origin = camera[:3, 3]
    above = origin[2] - cal.table_z(*origin[:2])
    require(above > h+.06, 'low_view')
    scale = (above-h)/(above-height[top])
    xy = np.ascontiguousarray(origin[:2] + (xyz[top, :2]-origin[:2])*scale[:, None], dtype=np.float32)
    center, (length, width), angle = cv2.minAreaRect(xy)
    area = cv2.contourArea(cv2.convexHull(xy))
    require(min(length, width) > .012 and length*width > 0., 'depth_top')
    if width > length:
        length, width, angle = width, length, angle+90.
    fill = area/(length*width)
    if fill >= .90:
        shape = 'box'
        if length-width <= .002:
            length = width = (length+width)*.5
        yaw = math.remainder(math.radians(angle), math.pi/2 if length == width else math.pi)
    else:
        center, radius = cv2.minEnclosingCircle(xy)
        require(.71 <= fill <= .855 and width/length > .91 and
                area/(math.pi*radius*radius) >= .87, 'depth_top')
        shape, yaw = 'cylinder', 0.
        length = width = radius*2.
    x, y = map(float, center)
    table_z = cal.table_z(x, y)
    # The top must have actual range samples throughout its projected area.
    # A hollow edge or truncated top is not sufficient for a grasp.
    predicted = abs(camera[2, 3]-table_z-h) * cal.intrinsic[0, 0]*cal.intrinsic[1, 1]
    distance = (np.array([x, y, table_z+h])-camera[:3, 3]) @ camera[:3, 2]
    require(distance > .10, 'depth_top')
    expected = predicted*area / distance**3
    require(len(xy) >= expected*.70 and
            np.linalg.norm(cal.base_board[:2, 3]-[x, y]) <= .42, 'depth_top')
    obj = dict(x=x, y=y, z=table_z + h/2, table_z=table_z, yaw=yaw, color=color,
               shape=shape, length_mm=round(length*1000, 1), width_mm=round(width*1000, 1),
               height_mm=round(h*1000, 1), top_mm=round(float(np.std(height[top])*1000), 2))
    return obj, np.rint(np.median(uv, axis=0)).astype(int)


def check_outline(item, center, contours, cal, camera):
    """Reject partial top depths that look like a smaller, off-centre part."""
    block = Block.read(SimpleNamespace(**item))
    vertices = block.vertices()
    vertices[:, :2] = vertices[:, :2] @ rotation(item['yaw']).T
    vertices += [item['x'], item['y'], item['table_z']]
    xyz = (vertices-camera[:3, 3]) @ camera[:3, :3]
    require(xyz[:, 2].min() > .10, 'uncertain')
    uv = cv2.projectPoints(xyz, np.zeros(3), np.zeros(3), cal.intrinsic, cal.distortion)[0]
    require(np.all((uv > 5) & (uv < np.array(cal.size)-5)), 'uncertain')
    expected = cv2.convexHull(uv.astype(np.float32))
    for outline in contours:
        if cv2.pointPolygonTest(outline, tuple(map(float, center)), False) < 0:
            continue
        actual = cv2.convexHull(outline.astype(np.float32))
        area = cv2.contourArea(actual)
        overlap = cv2.intersectConvexConvex(expected, actual)[0]
        require(overlap >= .80*max(area, cv2.contourArea(expected))
                and cv2.contourArea(outline) >= .83*area, 'depth_outline')
        return
    raise Rejected('depth_outline')


@dataclass
class DepthScene:
    cal: Calibration
    camera: np.ndarray
    preview: np.ndarray
    targets: list
    issues: list
    flat: np.ndarray
    geometry: dict

    def check(self):
        if self.issues:
            raise Rejected(self.issues[0])
        for target in self.targets:
            part = Block.read(SimpleNamespace(**target))
            for other in self.targets:
                if target is not other:
                    neighbour = Block.read(SimpleNamespace(**other))
                    require(separation(target, other) > room_for_fingers(part, neighbour), 'parts_close')

    def matching(self, block):
        self.check()
        same = [item for item in self.targets if item['color'] == block.color]
        selected = [item for item in same if block.matches(item)]
        require(not same or selected, 'depth_size')
        return selected

    def compare(self, previous):
        require(previous is not None and len(previous) == len(self.targets), 'shift')
        for item in previous:
            block = Block.read(SimpleNamespace(**item))
            require(sum(block.matches(t) and same_target(item, t, block)
                        for t in self.targets) == 1, 'shift')

    def storage(self, layout, blocks):
        self.check()
        parts = []
        for item in self.targets:
            same = {b for b in blocks if b.color == item['color']}
            require(same, 'unknown_part')
            matches = [b for b in same if b.matches(item)]
            require(matches, 'depth_size')
            require(len(matches) == 1, 'depth_ambiguous')
            parts.append(matches[0])
        scene = assign(self.targets, layout.slots, parts, blocks)
        for job in scene.jobs:
            slot = layout.slots[job['slot']]
            rim = project_slot(self.cal, self.camera, slot, blocks[job['slot']])
            mask = np.zeros(self.flat.shape, np.uint8)
            cv2.fillConvexPoly(mask, rim, 1)
            require(self.flat[mask != 0].mean() >= .9, 'depth_slot')
        draw_slots(self.preview, self.cal, self.camera, layout, blocks)
        return scene


def reconstruct(image, depth, cal, tcp, *, display=False, robot_returns=None):
    camera = cal.camera_pose(tcp)
    world, valid = cloud(image, depth, cal, camera)
    x, y, z = np.moveaxis(world, 2, 0)
    inside = workspace(x, y)
    measured, plane, rim, rms = fit_table(world, valid & inside, cal)
    height = z - (plane[0]*x + plane[1]*y + plane[2])
    flat = valid & (abs(height) <= .005)
    active = valid & inside & (height > .010)
    self_mask = np.zeros(valid.shape, bool)
    high = active & (height > .100)
    if robot_returns is not None and high.any():
        self_mask[high] = robot_returns(world[high])
        active &= ~self_mask
    # Close isolated range holes but never invent depth for a fitted point.
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(active.astype(np.uint8), cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    preview = image.copy()
    outlines = {color: colour_contours(hsv, color, min_area=65, min_span=8) for color in HUES}
    fitted = np.zeros_like(valid)
    targets, issues = [], []
    objects = [i for i in range(1, n) if stats[i, 4] >= 48]
    require(len(objects) <= 24, 'uncertain')
    for idx in objects:
        left, top, width, tall, _ = stats[idx]
        region = np.s_[top:top+tall, left:left+width]
        v, u = np.nonzero((labels[region] == idx) & active[region])
        v, u = v+top, u+left
        try:
            require(min(left, top) > 5 and left+width < image.shape[1]-5 and
                    top+tall < image.shape[0]-5 and len(u) >= 48, 'uncertain')
            item, center = measure(world[v, u], height[v, u], np.c_[u, v], hsv, measured, camera)
            check_outline(item, center, outlines[item['color']], measured, camera)
            fitted[v, u] = True
            item['number'] = len(targets)+1
            targets.append(item)
            label = '#' + str(item['number'])
            colour = (255, 255, 255)
        except Rejected as exc:
            issues.append(str(exc))
            center = (left + width//2, top + tall//2)
            label, colour = '?', (42, 166, 255)
        cv2.rectangle(preview, (left-2, top-2), (left+width+1, top+tall+1), colour, 2, cv2.LINE_AA)
        for c, thickness in [((22, 25, 33), 4), (colour, 2)]:
            cv2.drawMarker(preview, center, c, cv2.MARKER_CROSS, 16, thickness)
            cv2.putText(preview, label, (left, max(21, top-6)), cv2.FONT_HERSHEY_SIMPLEX, .62, c,
                        thickness, cv2.LINE_AA)
    # A colour silhouette can survive when a shiny part has no depth. It
    # must not be reported as an empty table or a successful transfer.
    for contours in outlines.values():
        for contour in contours:
            roi = np.zeros_like(mask)
            cv2.drawContours(roi, [contour], -1, 1, -1)
            relevant = (roi != 0) & ~self_mask & (~valid | inside)
            if relevant.sum() >= 85 and np.mean(active[relevant]) < .35:
                issues.append('depth_missing')
    geometry = {}
    if display:
        keep = valid & inside & ~self_mask & (height >= -.015) & (height <= .45)
        geometry = dict(cloud=pack_cloud(world, image, keep, fitted), rim=rim, rms_mm=round(rms, 2),
                        coverage=round(float(valid.mean())*100, 1), objects=targets, issues=issues,
                        mount=cal.mount)
    return DepthScene(measured, camera, preview, targets, issues, flat, geometry)
