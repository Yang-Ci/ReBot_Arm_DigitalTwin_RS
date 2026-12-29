"""Taught destinations and one bounded, visually verified wrist-camera batch.

This module only consumes measured poses and pictures. It has no motor client.
A slot is one clear position on the calibrated table, never a stacking target.
"""
from dataclasses import asdict, dataclass, field
import json
import math
from types import SimpleNamespace
from uuid import uuid4

import cv2
import numpy as np

from .blocks import Block, DIRECTIONS, HUES, colour_contours, detect_colour, same_target
from .calibration import Rejected, require
from .planning import check_workspace


MAX_SLOTS = 8
PLACED_TOLERANCE = .008


def radius(block):
    return math.hypot(block.length, block.width)/2 if block.period else block.width/2


def separation(a, b):
    return math.hypot(a['x']-b['x'], a['y']-b['y'])


def room_for_fingers(block, neighbour):
    # RS gripper: 9 mm opening margin per jaw, finger backs up to 35 mm
    # beyond that, and a wider palm when a neighbouring part is tall.
    envelope = math.hypot(block.width/2 + .044, .020)
    if neighbour.height >= .070:
        envelope = max(envelope, .10)
    return max(radius(block), envelope) + radius(neighbour) + .008


def project_slot(cal, camera, slot, block):
    """The complete part must stay visible from the taught observation pose."""
    x, y = slot['x'], slot['y']
    rim = DIRECTIONS.T * (radius(block) + PLACED_TOLERANCE)
    xyz = np.vstack([np.c_[rim, np.full(len(rim), z)] for z in (0., block.height)])
    points = (xyz + (x, y, cal.table_z(x, y)) - camera[:3, 3]) @ camera[:3, :3]
    require(np.min(points[:, 2]) > .08, 'slot_view')
    uv = cv2.projectPoints(points, np.zeros(3), np.zeros(3), cal.intrinsic, cal.distortion)[0]
    require(np.all((uv > 7) & (uv < np.array(cal.size)-7)), 'slot_view')
    return np.rint(uv[:len(rim)]).astype(np.int32).reshape(-1, 2)


def atomic_json(path, data):
    path.parent.mkdir(exist_ok=True, parents=True)
    tmp = path.with_suffix('.' + uuid4().hex + '.tmp')
    try:
        tmp.write_text(json.dumps(data, allow_nan=False, ensure_ascii=False, indent=2))
        tmp.replace(path)
    finally:
        tmp.unlink(missing_ok=True)


@dataclass
class Layout:
    profile_id: str
    revision: str
    observation: list | None = None
    slots: list = field(default_factory=list)

    @classmethod
    def load(cls, path, profile_id):
        empty = cls(profile_id, profile_id)
        if not path.exists():
            return empty
        try:
            doc = json.loads(path.read_text())
            if doc['profile_id'] != profile_id:
                return empty
            layout = cls(**doc)
            require(isinstance(layout.revision, str) and layout.revision
                    and isinstance(layout.slots, list) and len(layout.slots) <= MAX_SLOTS
                    and isinstance(layout.observation, list) and len(layout.observation) == 6
                    and all(type(a) in (int, float) and math.isfinite(a) for a in layout.observation),
                    'layout_invalid')
            for slot in layout.slots:
                require(all(type(slot[k]) in (int, float) and math.isfinite(slot[k])
                            for k in ('x', 'y', 'length_mm', 'width_mm', 'height_mm')), 'layout_invalid')
                Block.read(SimpleNamespace(**slot))
            return layout
        except (OSError, ValueError, TypeError, AttributeError, KeyError, OverflowError, RecursionError) as exc:
            raise Rejected('layout_invalid') from exc

    def save(self, path):
        self.revision = uuid4().hex
        atomic_json(path, asdict(self))

    def summary(self, arm, cal):
        pose = arm.fk(self.observation)[:3, 3].tolist() if self.observation is not None else None
        slots = [dict(slot, table_z=cal.table_z(slot['x'], slot['y'])) for slot in self.slots]
        return dict(revision=self.revision, xyz=pose, slots=slots, limit=MAX_SLOTS)

    def add_slot(self, arm, q, request):
        require(self.observation is not None, 'no_observation')
        require(len(self.slots) < MAX_SLOTS, 'slots_full')
        Block.read(request)
        x, y = arm.fk(q)[:2, 3]
        self.slots.append(dict(x=float(x), y=float(y), color=request.color, shape=request.shape,
                               length_mm=request.length_mm, width_mm=request.width_mm,
                               height_mm=request.height_mm))

    def validate(self, arm, cal, *, rgbd=False):
        require(self.observation is not None, 'no_observation')
        q = np.array(self.observation)
        require(np.all(q >= arm.lower) and np.all(q <= arm.upper), 'limits')
        tcp = arm.fk(q)
        camera = cal.camera_pose(tcp)
        require(camera[2, 2] < -.5, 'look_down')
        require(tcp[2, 3] >= cal.table_z(*tcp[:2, 3]) + .105, 'low_view')
        for gap in (0., .10):
            arm.check_clearance(q, gap, cal, max(.06, self.tallest + .015))
        blocks = []
        for i, slot in enumerate(self.slots):
            block = Block.read(SimpleNamespace(**slot))
            check_workspace(slot['x'], slot['y'])
            require(np.linalg.norm(cal.base_board[:2, 3]-[slot['x'], slot['y']]) <= .40, 'workspace')
            project_slot(cal, camera, slot, block)
            for other, neighbour in zip(self.slots[:i], blocks):
                if block.color == neighbour.color and block != neighbour:
                    require(rgbd, 'slot_size')
                    require(not block.overlaps(neighbour), 'depth_ambiguous')
                require(separation(slot, other) > max(room_for_fingers(block, neighbour),
                                                      room_for_fingers(neighbour, block)), 'slot_close')
            blocks.append(block)
        return blocks

    @property
    def tallest(self):
        return max((slot['height_mm'] * .001 for slot in self.slots), default=0.)


@dataclass
class Scene:
    targets: list
    jobs: list
    placed: int
    parts: list

    def summary(self):
        return dict(targets=self.targets, jobs=self.jobs, placed=self.placed)

    def compare(self, current, slots, *, released=False):
        """Require the same set, with exactly the selected part relocated on release."""
        remaining = list(zip(current.targets, current.parts))
        code = 'release_failed' if released else 'shift'
        require(len(remaining) == len(self.targets), code)
        job = self.jobs[0] if released else None
        for i, target in enumerate(self.targets):
            block = self.parts[i]
            candidates = [t for t, spec in remaining if spec == block]
            if job and i == job['target']:
                dest = slots[job['slot']]
                matches = [t for t in candidates if separation(t, dest) <= PLACED_TOLERANCE]
            else:
                matches = [t for t in candidates if same_target(target, t, block)]
            require(len(matches) == 1, code)
            remaining.remove((matches[0], block))
        require(current.placed == self.placed + int(released), code)


def assign(targets, slots, parts, slot_parts):
    """Assign a different free slot to every part before planning the first pick."""
    require(len(targets) == len(parts) and len(slots) == len(slot_parts), 'layout_invalid')
    free = list(range(len(slots)))
    waiting = []
    for i, target in enumerate(targets):
        check_workspace(target['x'], target['y'])
        matches = [j for j, slot in enumerate(slots)
                   if separation(target, slot) <= PLACED_TOLERANCE]
        if matches:
            j = matches[0]
            require(j in free and parts[i] == slot_parts[j], 'slot_occupied')
            free.remove(j)
        else:
            waiting.append(i)
    placed = len(targets) - len(waiting)
    jobs = []
    for i in waiting:
        obj = targets[i]
        block = parts[i]
        # Check against all measured neighbours, including previously placed
        # objects. A partially covered destination must never count as empty.
        for j, other in enumerate(targets):
            if j != i:
                require(separation(obj, other) > room_for_fingers(block, parts[j]),
                        'parts_close')
        candidates = [j for j in free if slot_parts[j] == block]
        require(candidates, 'no_slot')
        available = [j for j in candidates
                     if separation(obj, slots[j]) > 2*radius(block) + .01
                     and all(separation(slots[j], t) > room_for_fingers(block, parts[idx])
                             for idx, t in enumerate(targets) if idx != i)]
        require(available, 'slot_occupied')
        j = min(available, key=lambda k: separation(obj, slots[k]))
        free.remove(j)
        jobs.append(dict(target=i, slot=j))
    jobs.sort(key=lambda job: job['slot'])
    return Scene(targets, jobs, placed, parts)


def scan(image, cal, tcp, layout, slot_parts):
    require(cal.size == image.shape[1::-1], 'resolution')
    camera = cal.camera_pose(tcp)
    require(camera[2, 2] < -.5, 'look_down')
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    preview = image.copy()
    targets = []
    blocks = {part.color: part for part in slot_parts}
    for color in HUES:
        if color not in blocks:
            require(not colour_contours(hsv, color), 'unknown_part')
            continue
        for obj in detect_colour(hsv, cal, camera, blocks[color], preview, strict=True, offset=len(targets)):
            obj.update(color=color)
            targets.append(obj)
    scene = assign(targets, layout.slots, [blocks[t['color']] for t in targets], slot_parts)
    draw_slots(preview, cal, camera, layout, slot_parts)
    return scene, preview


def draw_slots(preview, cal, camera, layout, blocks):
    for number, (slot, block) in enumerate(zip(layout.slots, blocks), 1):
        rim = project_slot(cal, camera, slot, block)
        x, y = np.mean(rim, axis=0).astype(int)
        for colour, width in [((22, 25, 33), 4), ((96, 238, 186), 2)]:
            cv2.polylines(preview, [rim], True, colour, width, cv2.LINE_AA)
            cv2.putText(preview, f'S{number}', (x-12, y+6), cv2.FONT_HERSHEY_SIMPLEX,
                        .55, colour, width, cv2.LINE_AA)
