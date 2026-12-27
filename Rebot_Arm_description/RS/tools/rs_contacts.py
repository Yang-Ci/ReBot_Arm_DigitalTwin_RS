"""Convex contact geometry for the B601-RS STEP assembly. Cut planes are in mm."""
from collections import Counter
import re

import numpy as np
from scipy.spatial import ConvexHull


def cut(triangles, axis, bound, sign):
    """Clip triangles to one half-space, retaining intersections on the cut plane."""
    dist = sign * (triangles[:, :, axis] - bound)
    inside = dist >= 0
    result = [triangles[inside.all(1)]]
    for count in (1, 2):
        mask = inside.sum(1) == count
        if not mask.any():
            continue
        # A is the lone vertex on one side of the plane.
        idx = np.argmax(inside[mask] == (count == 1), axis=1)
        a, b, c = (triangles[mask][np.arange(len(idx)), (idx + k) % 3] for k in range(3))

        def intersect(v):
            u = (bound - a[:, axis]) / (v[:, axis] - a[:, axis])
            return a + (v - a) * u[:, None]

        ab, ac = intersect(b), intersect(c)
        if count == 1:
            result.append(np.stack((a, ab, ac), axis=1))
        else:
            result.extend([np.stack((ab, b, c), axis=1), np.stack((ab, c, ac), axis=1)])
    return np.concatenate(result)


def slab(triangles, axis, lo, hi):
    return cut(cut(triangles, axis, lo, 1), axis, hi, -1)


def hull(triangles):
    vertices = np.unique(triangles.reshape(-1, 3).round(5), axis=0)
    convex = ConvexHull(vertices)
    faces = vertices[convex.simplices]
    a, b, c = faces.transpose(1, 0, 2)
    flip = (np.cross(b - a, c - a) * convex.equations[:, :3]).sum(1) < 0
    faces[flip] = faces[flip, ::-1]
    return faces


def ring_sectors(triangles, center, count):
    """Clip around a Y-axis bore, preserving its inner rim in the convex pieces."""
    step = 2 * np.pi / count
    for i in range(count):
        angle = i * step
        c, s = np.cos(angle), np.sin(angle)
        rotation = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])
        local = cut((triangles - center) @ rotation, 2, 0., 1)
        # Shear the second radial edge onto Z = 0 for half-space clipping.
        slope = np.tan(step)
        local[:, :, 2] -= slope * local[:, :, 0]
        local = cut(local, 2, 0., -1)
        local[:, :, 2] += slope * local[:, :, 0]
        yield local @ rotation.T + center


def arm_pieces(link, parts):
    """Keep separate rails, motor housings, stops and sockets in their own hulls."""
    counts = Counter()
    for part in parts:
        # Model the projecting hub bolts, the six screws in open cheek slots
        # and J2 screw heads. Other fasteners remain inside the housing.
        bolt = link == "link1" and part.name == "7-HM4-16" and part.center[1] < 75.
        bolt |= link == "link1" and part.name == "7-HM4-8" and abs(part.center[2]) > 33
        bolt |= link == "link2" and part.name in {"7-HM3-8", "7-HM3-30"} and part.center[0] < 0
        # Six exposed screw heads on the J5 output flange.
        bolt |= link == "link5" and part.name == "7-HM3-8" and part.center[1] > 263.
        if not bolt and part.name.startswith(("7-", "6-BEARING-", "6-THRUST-BEARING-")):
            continue
        slug = re.sub("[^a-z0-9]+", "_", part.name.lower()).strip("_")
        counts[slug] += 1
        label = f"{slug}_{counts[slug]}"
        t = np.concatenate(part.solids)
        if part.name == "1-BASE-PLATE":
            # The four open mounting slots run from +/-85 mm to the plate edge.
            # Split the ears through empty space, leaving the openings clear.
            yield label, part, slab(t, 2, -85, 85)
            for sign, side in ((-1, "left"), (1, "right")):
                end = cut(t, 2, sign * 85, sign)
                for i, (lo, hi) in enumerate(((-70, -45), (-45, 45), (45, 70))):
                    yield f"{label}_{side}_{i}", part, slab(end, 0, lo, hi)
            continue
        if part.name == "1-RSM1-STATOR-1":
            # Separate the four raised wall details from the 93 mm shell.
            shell = cut(t, 1, 67., -1)
            for axis in (0, 2):
                for side in (-1, 1):
                    face = cut(shell, axis, side * 46.50001, side)
                    edge = 2 - axis
                    # End rims, two corner ribs and the centre connector pad.
                    wall = f"{label}_{axis}_{int(side > 0)}"
                    yield wall + "_bottom", part, cut(face, 1, 16.5, -1)
                    yield wall + "_top", part, cut(face, 1, 60.5, 1)
                    middle = slab(face, 1, 16.50001, 60.49999)
                    yield wall + "_pad", part, slab(middle, edge, -15, 15)
                    for sign in (-1, 1):
                        rib = cut(middle, edge, sign * 15.00001, sign)
                        yield f"{wall}_rib{int(sign > 0)}", part, rib
                shell = slab(shell, axis, -46.5, 46.5)
            yield label, part, shell
            # Above the motor shell only the mounting tabs reach 70 mm.
            tabs = cut(t, 1, 67.00001, 1)
            for x in (-1, 1):
                for z in (-1, 1):
                    tab = cut(cut(tabs, 0, 0., x), 2, 0., z)
                    yield f"{label}_tab_{int(x > 0)}_{int(z > 0)}", part, tab
            continue
        if part.name == "2-RSM1-STATOR-2":
            # Separate the 25 mm counterbore from the smaller hole below it.
            for section, count, faces in (("", 24, cut(t, 1, 72., -1)),
                                          ("_lip", 24, cut(t, 1, 72.00001, 1))):
                for i, sector in enumerate(ring_sectors(faces, [0., 0., 0.], count)):
                    yield label + section + (f"_{i}" if i else ""), part, sector
            continue
        if part.name.startswith("2-RSM2-STATOR-") and part.center[0] < 0:
            # Follow the J2 stator bore and the lobes around the bolt circle.
            for i, sector in enumerate(ring_sectors(t[:, :, [0, 2, 1]], [-20., 0., 145.], 24)):
                yield label if not i else f"{label}_{i}", part, sector[:, :, [0, 2, 1]]
            continue
        if part.name == "2-LINK-2_3":
            # Split off the J2 end at the web, leaving the 45 mm opening clear.
            edges = [13.5, 48.55, 65.207, 130.793, 147.45, 179, t[:, :, 0].max()]
            for i, (lo, hi) in enumerate(zip(edges, edges[1:])):
                yield label if not i else f"{label}_{i}", part, slab(t, 0, lo, hi)
            rim = cut(t, 0, 13.5, -1)[:, :, [0, 2, 1]]
            for i, sector in enumerate(ring_sectors(rim, [-20., 0., 145.], 12)):
                yield f"{label}_rim_{i}", part, sector[:, :, [0, 2, 1]]
            continue
        if part.name == "2-RSM5-STATOR":
            # The tip of the J2 connector can enter the 37 mm stator bore.
            for i, sector in enumerate(ring_sectors(t, [-99., 0., 0.], 24)):
                yield label if not i else f"{label}_{i}", part, sector
            continue
        if part.name in ("2-RSM-ROTOR-L", "2-RSM-ROTOR-R"):
            # Split the bearing boss from the flat inner face of each cheek.
            side = np.sign(part.center[2])
            cheek = cut(t, 2, side * 33.25, side)
            # Keep the wide foot out of the tapered section below the bearing.
            yield label, part, cut(cheek, 1, 110., 1)
            yield label + "_foot", part, slab(cheek, 1, 80., 110.)
            foot = cut(cheek, 1, 80., -1)
            yield label + "_web", part, cut(foot, 2, side * 35.25, -side)
            outer = cut(foot, 2, side * 35.25001, side)
            # Three open screw slots centred at -30, 0 and 30 mm.
            for i, (lo, hi) in enumerate(((-39, -30), (-30, 0), (0, 30), (30, 39))):
                yield f"{label}_toe_{i}", part, slab(outer, 0, lo, hi)
            yield label + "_boss", part, cut(t, 2, side * (33.25 - 1e-5), -side)
            continue
        if part.name in ("2-LINK-3_4-L", "2-LINK-3_4-R"):
            # A straight web between two flared ends, with an offset centre.
            edges = [-41, 12, 48.55, 65.207, 130.793, 147.45, 215, 241]
            for i, (lo, hi) in enumerate(zip(edges, edges[1:])):
                yield label if not i else f"{label}_{i}", part, slab(t, 0, lo, hi)
            continue
        if part.name == "1-O-CLIP" and link == "link3":
            # The clamp tabs stand out from the circular band on both sides.
            yield label, part, slab(t, 0, -39.248, 15.248)
            yield label + "_left", part, cut(t, 0, -39.248, -1)
            yield label + "_right", part, cut(t, 0, 15.248, 1)
            continue
        if part.name == "2-RSM1-ROTOR-1":
            # The round shoulder is only 0.5 mm tall. Keep it separate from
            # both the narrow spindle and the rectangular flange above it.
            yield label, part, cut(t, 1, 75.5, 1)
            yield label + "_shoulder", part, slab(t, 1, 75., 75.49999)
            # The key starts at Y=72.5. The three feet end at Y=68.6.
            yield label + "_key", part, slab(t, 1, 72.5, 74.99999)
            yield label + "_end", part, slab(t, 1, 68.6, 72.49999)
            yield label + "_feet", part, cut(t, 1, 68.59999, -1)
            continue
        elif part.name == "9-M-RS06" and link == "link2" and part.center[0] < 0:
            # Split at the relief behind the J2 connector boss. A single hull
            # bridges that relief and touches the wrist stop in the folded pose.
            plane = part.center[0] - 36.
            yield label + "_end", part, cut(t, 0, plane - 1e-5, -1)
            # Split at the inner edges of the screw bosses on the RS06 case.
            body = cut(t, 0, plane, 1)
            x = part.center[0]
            yield label, part, slab(body, 0, x - 12, x + 12)
            yield label + "_left", part, cut(body, 0, x - 12, -1)
            yield label + "_right", part, cut(body, 0, x + 12, 1)
            continue
        elif part.name in {"2-LINK-4_5-L", "2-LINK-4_5-R"}:
            # Separate the inner pivot boss from the flat wrist cheek.
            side = np.sign(part.center[2])
            yield label, part, cut(t, 2, side * 33.25, side)
            yield label + "_hub", part, cut(t, 2, side * 33.24999, -side)
            continue
        elif part.name == "9-XT30_2_2-V1" and link == "link2" and part.center[0] < 0:
            # The narrow plug projects 3.2 mm beyond its mounting ears.
            axis, plane = 0, t[:, :, 0].min() + 3.2
        elif part.name == "9-M-RS00" and link == "link5":
            axis, plane = 0, t[:, :, 0].min() + 1.
        else:
            yield label, part, t
            continue
        # Assign any face lying on the split plane only to the wider section.
        yield label, part, cut(t, axis, plane, 1)
        yield label + "_end", part, cut(t, axis, plane - 1e-5, -1)
