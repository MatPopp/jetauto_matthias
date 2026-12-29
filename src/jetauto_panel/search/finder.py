#!/usr/bin/env python3
# encoding: utf-8
"""Objects on the floor and open containers in one depth image. (No ROS and no robot motion in here.)

    view = View(depth_mm, K, servo_pulses)
    for find in find_things(view):
        find.kind, find.center, find.outline, find.height

propose() cuts the image into regions that stand on the floor, describe() measures a region and decides what it is.
describe() takes the region of any detector, so that all of them are measured in the same way
(scripts/compare_detectors.py). Lengths in mm, frame base_link, heights above the fitted floor.
"""
import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from jetauto_panel.search.floor import FAR

CONTAINER, OBJECT = 'container', 'object'

RAISED = 6.0             # mm above the floor: something. Further away more, the depth image is rougher there
RAISED_PER_MM = 0.004
TOO_HIGH = 330.0         # furniture; a container must be lower than the camera anyway
SAME_TOP = 45.0          # front and back of a container differ by less in height
DEEP = 450.0             # ... and are this far apart at most
MIN_PIXELS = 25

GRIPPABLE = 70.0         # narrow side of an object: 57 mm fit into the gripper, one image is not that exact,
BLUR = 0.02              # and less with every mm beyond 500 mm
LONGEST = 300.0
LOWEST = 5.0             # mm: what is lower is a floor joint, a stain or gloss, unless flat_thing() says otherwise
SHORTEST = 10.0          # a shorter one is a fleck
BELOW_FLOOR = -20.0      # lower is a wrong depth reading
OBJECT_TOP = 120.0
RIM = 25.0               # a lower rim is none
NARROWEST, WIDEST = 80.0, 700.0
LOWEST_BOX = 35.0        # a lower container is none: a patch of the floor 3 cm high was one. A real bowl of 21 x 20 cm: 38 - 47
LOW_BOX, FILLED = 60.0, 0.85      # a container lower than this fills so much of its convex outline in the image
BESIDE_WALL = 20.0       # looking through the opening counts this far inside of the outline
LID = 10.0               # within this height of the rim: a lid
OPEN = 0.12              # share of the views that have to go through the plane of the rim
FINER = (12.0, 6.0, 3.0) # mm: what is as high as furniture is cut again with smaller steps
CLOSE_UP, READINGS = 400.0, 0.5   # mm from the camera, share of its pixels with a reading: then its height is right
COLORED = 25.0           # difference in color (not in brightness: shadows, wood grain) to the floor around it. Pens 29 - 77, grain 23
COVERED = 60.0, 12, 0.04 # mm something is nearer to the camera beside a container, pixels from its edge, share of its edge
BEHIND = 40, 5, 0.5, 3, 0.03 # pixels around a container that are looked at, pixels its region grows, share of a surface inside of it,
                             # cm (cells) between parts that belong together, share of the points that counts
FAR_RAISED = 0.0105      # beyond 1 m, an object is higher than this share of its distance: unevenness is not


@dataclass
class Find:
    kind: str | None                     # CONTAINER, OBJECT or None: not to be noted, see `why`
    mask: np.ndarray                     # in the image
    center: tuple                        # x, y
    outline: list                        # footprint [[x, y], ...], seen part only
    size: tuple                          # long and narrow side of the footprint
    height: float
    distance: float
    openness: float | None = None        # share of the opening that is looked through, None = could not look inside
    cut_off: bool = False                # touches the edge of the depth image, `cut` says which
    why: str = ''
    score: float = 1.0
    label: str = ''
    extra: dict = field(default_factory=dict)


def junk(long, height):
    """Why something of this size (mm) cannot be a thing, '' if it can."""
    return 'too small' if long < SHORTEST else 'below the floor' if height < BELOW_FLOOR else ''


def measured_close(find, view):
    """Is the measured height of this thing to be trusted?"""
    seen = find.mask & view.valid
    count = np.count_nonzero(seen)
    return count > 0 and count >= READINGS * np.count_nonzero(find.mask) and float(np.median(view.depth[seen])) < CLOSE_UP


def flat_thing(find, view, rgb, holding=False):
    """Is it a thing, although it measures less than LOWEST? From afar pens do (2 - 5 mm), a transparent bag has hardly any
    readings: it counts if its color is clearly another one than that of the floor around it. rgb: the color image (BGR).
    holding: something is in the gripper, it has no readings either."""
    if measured_close(find, view) or holding and np.count_nonzero(find.mask & view.valid) < READINGS * np.count_nonzero(find.mask):
        return False
    mask = find.mask.astype(np.uint8)
    grown = lambda n: cv2.dilate(mask, np.ones((n, n), np.uint8)) > 0
    inner = cv2.erode(mask, np.ones((3, 3), np.uint8)) > 0
    inner, ring = inner if np.count_nonzero(inner) > 20 else find.mask, grown(17) & ~grown(5)
    if not ring.any():
        return False
    colors = [np.median(cv2.cvtColor(rgb[where][None], cv2.COLOR_BGR2LAB)[0, :, 1:].astype(float), axis=0) for where in (inner, ring)]
    return float(np.hypot(*(colors[0] - colors[1]))) > COLORED


def partly_covered(find, view):
    """Does something that stands on the floor hide a part of it? Seen on 2026-12-29: the end of a box, seen past another box, became
    a third box."""
    nearer, pixels, share = COVERED
    kernel = np.ones((2 * pixels + 1, 2 * pixels + 1), np.uint8)
    own = np.where(find.mask & view.valid, view.depth, 1e6).astype(np.float32)
    own = cv2.erode(own, kernel)                             # the nearest point of it around each pixel
    around = (own < 1e6) & ~find.mask & view.valid
    with np.errstate(invalid='ignore'):
        before = around & (view.height > RIM) & (view.depth < own - nearer)
    edge = find.mask & (cv2.erode(find.mask.astype(np.uint8), np.ones((3, 3), np.uint8)) == 0)
    return np.count_nonzero(edge & (cv2.dilate(before.astype(np.uint8), kernel) > 0)) > share * np.count_nonzero(edge)


def _raised(view):
    limit = np.maximum(RAISED, RAISED_PER_MM * view.distance)
    with np.errstate(invalid='ignore'):
        return view.valid & (view.height > limit) & (view.distance < FAR + 300)


def _split(view, raised, step):
    """Regions of raised pixels without a jump inside. A label image, 0 = none."""
    z = np.where(view.valid, view.depth, 0).astype(np.float32)
    z = np.where(view.valid, cv2.medianBlur(z, 3), 0)
    # On a level surface the depth changes by this much from one row to the next
    below = np.maximum(30.0, view.camera_height - np.nan_to_num(view.height))
    grazing = z * z / (view.K[1, 1] * below)
    across = z / view.K[0, 0]
    h, w = z.shape
    links = np.zeros((2 * h - 1, 2 * w - 1), np.uint8)
    links[::2, ::2] = raised
    links[::2, 1::2] = raised[:, 1:] & raised[:, :-1] & (np.abs(z[:, 1:] - z[:, :-1]) < np.maximum(step, 0.4 * step * across[:, 1:]))
    links[1::2, ::2] = raised[1:] & raised[:-1] & (np.abs(z[1:] - z[:-1]) < np.maximum(step, (1.1 + 0.04 * step) * grazing[1:]))
    return cv2.connectedComponents(links, connectivity=4)[1][::2, ::2]


def _holes(view, raised):
    """Low things often have no depth at all: holes with floor around them. A list of masks."""
    count, labels, stats, _ = cv2.connectedComponentsWithStats((~view.valid).astype(np.uint8), connectivity=8)
    x0, y0, x1, y1 = view.frame
    found = []
    for i in range(1, count):
        x, y, w, h, size = stats[i]
        if size < 12 or x <= x0 + 1 or y <= y0 + 1 or x + w >= x1 or y + h >= y1:
            continue
        window = slice(max(0, y - 4), y + h + 4), slice(max(0, x - 4), x + w + 4)
        hole = labels[window] == i
        ring = (cv2.dilate(hole.astype(np.uint8), np.ones((7, 7), np.uint8)) > 0) & view.valid[window]
        if not ring.any() or np.nanmedian(view.distance[window][ring]) > FAR:
            continue
        heights = view.height[window][ring]
        # Shadows beside something high belong to that; a low thing may stand out a little itself
        if (np.abs(heights) < 9).mean() > 0.55 and np.percentile(heights, 95) < 60:
            mask = np.zeros(view.depth.shape, bool)
            mask[window] = hole
            found.append(mask)
    return found


def propose(view):
    """Masks of what stands on the floor. Containers are put together from front and inside."""
    raised = _raised(view)
    parts, rest = [], raised
    for step in FINER:
        labels = _split(view, rest, step)
        sizes = np.bincount(labels.ravel(), minlength=1)
        sizes[0] = 0
        rest = np.zeros_like(raised)
        for i in np.flatnonzero(sizes >= MIN_PIXELS // 2):
            mask = labels == i
            top, bottom = np.percentile(view.height[mask], [97, 3])
            if top > TOO_HIGH or np.count_nonzero(mask.any(0)) > 0.9 * mask.shape[1]:
                rest |= mask                     # furniture, maybe with a container in front of it
                continue
            parts.append({'mask': mask, 'top': top, 'bottom': bottom, 'n': int(sizes[i]),
                          'distance': float(np.median(view.distance[mask])), 'columns': mask.any(0)})
        if not rest.any():
            break
    for mask in _holes(view, raised):
        around = (cv2.dilate(mask.astype(np.uint8), np.ones((7, 7), np.uint8)) > 0) & view.valid
        parts.append({'mask': mask, 'top': float(np.percentile(view.height[around], 95)), 'bottom': 0.0,
                      'n': int(mask.sum()), 'distance': float(np.median(view.distance[around])), 'columns': mask.any(0)})
    parts.sort(key=lambda p: p['distance'])

    group = list(range(len(parts)))
    kernel = np.ones((13, 13), np.uint8)
    grown = [cv2.dilate(p['mask'].astype(np.uint8), kernel) > 0 for p in parts]
    for i, near in enumerate(parts):
        for j in range(i + 1, len(parts)):
            far = parts[j]
            touching = grown[i] & far['mask']
            if group[i] == group[j] or np.count_nonzero(touching) < 4:
                continue
            gap = far['distance'] - near['distance']
            low = near['top'] < 60 and far['top'] < 60
            if low:                              # pieces of one small thing
                join = gap < 60 or (near['top'] > RIM and abs(near['top'] - far['top']) < 20 and gap < DEEP)
            else:                                # the inside of a container behind its front
                behind = np.count_nonzero(near['columns'] & far['columns']) > 0.75 * np.count_nonzero(far['columns'])
                join = near['top'] > RIM and abs(near['top'] - far['top']) < SAME_TOP and gap < DEEP and behind
            if join:
                old, new = group[j], group[i]
                group = [new if g == old else g for g in group]
    masks = []
    for g in dict.fromkeys(group):
        members = [p for p, x in zip(parts, group) if x == g]
        mask = np.any([p['mask'] for p in members], axis=0)
        if mask.sum() >= MIN_PIXELS and min(p['bottom'] for p in members) < 40:     # stands on the floor
            masks.append(mask)
    return masks


def _rim_height(view, mask):
    """Height of the front edge: in every column up to the first jump, then the height most columns have."""
    tops = []
    columns = np.flatnonzero(mask.any(0))
    for c in columns[::max(1, len(columns) // 60)]:
        rows = np.flatnonzero(mask[:, c] & view.valid[:, c])[::-1]
        if len(rows) < 3:
            continue
        jumps = np.flatnonzero((np.abs(np.diff(view.distance[rows, c])) > 40) | (np.diff(rows) < -6))
        rows = rows[:jumps[0] + 1] if len(jumps) else rows
        if view.height[rows[0], c] < 60:         # starts at the floor
            tops.append(np.max(view.height[rows, c]))
    if len(tops) < 3:
        return None
    tops = np.array(tops)
    middle = max(tops, key=lambda t: (np.count_nonzero(np.abs(tops - t) < 10), t))
    return float(np.median(tops[np.abs(tops - middle) < 10]))


def _openness(view, mask, rim):
    """Share of the views through the plane of the rim that go on into the inside; the others end on a lid."""
    if rim is None or view.camera_height < rim + 25:
        return None, 0
    seen = mask & view.valid
    # The opening lies between the points near the height of the rim: not what stands in front, and no raised flaps
    edge = seen & (np.abs(np.nan_to_num(view.height) - rim) < max(LID, 0.3 * rim))
    if np.count_nonzero(edge) < 10:
        return None, 0
    top = view.xy[edge]
    low, high = np.percentile(top, [1, 99], axis=0)
    outline = cv2.convexHull(top[((top >= low) & (top <= high)).all(1)].astype(np.float32))[:, 0]
    through = view.seen_at_height(seen, rim)
    ok = np.isfinite(through).all(1)
    points, heights = through[ok].astype(np.float32), view.height[seen][ok]
    x, y, w, h = cv2.boundingRect(outline)
    scale = 0.2                                  # 5 mm cells
    size = (int(h * scale) + 3, int(w * scale) + 3)
    plan = np.zeros(size, np.uint8)
    cv2.fillPoly(plan, [((outline - [x, y]) * scale + 1).astype(np.int32)], 1)
    inside = cv2.distanceTransform(cv2.copyMakeBorder(plan, 1, 1, 1, 1, cv2.BORDER_CONSTANT), cv2.DIST_L2, 5)[1:-1, 1:-1]
    cells = np.floor((points - [x, y]) * scale + 1).astype(int)
    ok = (cells >= 0).all(1) & (cells[:, 0] < size[1]) & (cells[:, 1] < size[0])
    cells, heights = cells[ok], heights[ok]
    # Far away, the view through a small opening does not get low enough to tell a lid from an opening
    away = float(np.hypot(*(points.mean(0) - view.camera[:2])))
    if away <= 0 or min(w, h) * (view.camera_height - rim) / away < 1.5 * LID:
        return None, 0
    ok = inside[cells[:, 1], cells[:, 0]] > BESIDE_WALL * scale
    if np.count_nonzero(ok) < 20:
        return None, int(np.count_nonzero(ok))
    return float(np.mean(heights[ok] < rim - LID)), int(np.count_nonzero(ok))


def describe(mask, view, score=1.0, label='', expected=None, in_color=False, loose=False):
    """Measures a region and decides what it is. expected: CONTAINER or OBJECT, if a detector knows more.
    in_color: the region was seen in the color image, so that it may be flat.
    loose: the outline comes from an image network and is a little too large: what is behind the edge looks like an inside."""
    x0, y0, x1, y1 = view.frame
    rows, columns = np.flatnonzero(mask.any(1)), np.flatnonzero(mask.any(0))
    cut = [name for name, touches in (('left', columns[0] <= x0 + 2), ('right', columns[-1] >= x1 - 2),
                                      ('far', rows[0] <= y0 + 2), ('near', rows[-1] >= y1 - 2)) if touches]
    whole = mask
    window = slice(rows[0], rows[-1] + 1), slice(columns[0], columns[-1] + 1)
    mask, view = mask[window], view.window(*window)
    seen = mask & view.valid
    raised = seen & (np.nan_to_num(view.height) > 4)
    # Where nothing stands out, or there is no reading, the pixels are taken for points on the floor
    flat = np.count_nonzero(raised) < 0.5 * np.count_nonzero(mask)
    points = view.xy[raised]
    if flat:
        on_floor = view.seen_at_height(mask, 0.0)
        points = on_floor[np.isfinite(on_floor).all(1)]
    find = Find(None, whole, (math.nan, math.nan), [], (0.0, 0.0), 0.0, math.inf, None, bool(cut), '', score, label)
    find.extra['cut'] = tuple(cut)
    if len(points) < 8:
        find.why = 'too few points'
        return find
    low, high = np.percentile(points, [1, 99], axis=0)
    points = points[((points >= low) & (points <= high)).all(1)].astype(np.float32)
    if len(points) < 5:
        find.why = 'too few points'
        return find
    hull = cv2.convexHull(points)[:, 0]
    center, sides, _ = cv2.minAreaRect(points)
    find.center, find.size = tuple(map(float, center)), (float(max(sides)), float(min(sides)))
    find.outline = hull.round(1).tolist()
    find.height = float(np.percentile(view.height[seen], 95)) if seen.any() else 0.0
    find.distance = float(np.hypot(*center))
    long, narrow = find.size

    if find.distance > FAR:
        find.why = 'too far away'
    elif find.height > TOO_HIGH:
        find.why = 'too high'
    elif long > WIDEST:
        find.why = 'too large'
    elif junk(long, find.height):
        find.why = junk(long, find.height)
    else:
        core = cv2.erode(mask.astype(np.uint8), np.ones((5, 5), np.uint8), borderType=cv2.BORDER_CONSTANT,
                         borderValue=0) > 0 if loose else mask
        rim = _rim_height(view, core) if find.height > RIM and long > NARROWEST else None
        if rim is not None and rim > RIM:
            find.openness, find.extra['looks'] = _openness(view, core, rim)
            find.extra['rim'] = rim
        # The narrow side of something high is often just its front
        small = long < LONGEST and narrow < GRIPPABLE + BLUR * max(0, find.distance - 500) and find.height < OBJECT_TOP and (long < 130 or find.height < 60)
        # Cut off at the edge of the image it may be wider than it looks
        a_box = find.height >= LOWEST_BOX and long > NARROWEST and (narrow >= NARROWEST or find.cut_off)
        if find.openness is not None and find.openness > OPEN and a_box and expected != OBJECT:
            find.kind = CONTAINER
        elif find.distance > 1000 and find.height < FAR_RAISED * find.distance and not in_color:
            find.why = 'too flat for this distance'
        elif small and expected != CONTAINER:
            find.kind = OBJECT
        else:
            find.why = 'closed' if find.openness is not None else 'unclear'
    return find


def concave(mask):
    """Two toys side by side are one region for the network now and then, and what is between them looks like an inside: a "container" 4 cm
    high. A bowl fills its outline (0.95 - 1.0 in all scenes), they do not (0.40 - 0.71)."""
    outline = cv2.convexHull(np.argwhere(mask).astype(np.float32))
    return np.count_nonzero(mask) < FILLED * cv2.contourArea(outline)


def without_background(find, view):
    """The outline of a container from an image network reaches some pixels beyond its far edge: few, but they lie on the wall behind it, and
    34 cm became 55 (recordings/boxes/run_1230_0157: 22 % of the views of one box, 71 % of the other). Pixels without a jump in depth to what is
    mostly outside of the region are none of its own, nor are a few that lie apart from the others."""
    around, grown, share, gap, few = BEHIND
    rows, columns = np.flatnonzero(find.mask.any(1)), np.flatnonzero(find.mask.any(0))
    window = tuple(slice(max(0, i[0] - around), i[-1] + around + 1) for i in (rows, columns))
    view, mask = view.window(*window), find.mask[window]
    near = cv2.dilate(mask.astype(np.uint8), np.ones((grown, grown), np.uint8)) > 0
    raised = _raised(view)
    own = mask & view.valid & (np.nan_to_num(view.height) > 4)
    for step in FINER:
        labels = _split(view, raised, step)
        size = np.bincount(labels.ravel())
        outside = np.bincount(labels[near], minlength=len(size)) < share * size
        outside[0] = False
        own &= ~outside[labels]
    points = view.xy[own]
    if len(points) < 50:
        return
    cells = ((points - points.min(0)) / 10).astype(int) + 4                 # seen from above, in cm
    plan = np.zeros(cells.max(0) + 5, np.uint8)
    plan[tuple(cells.T)] = 1
    labels = cv2.connectedComponents(cv2.dilate(plan, np.ones((gap, gap), np.uint8)))[1][tuple(cells.T)]
    points = points[(np.bincount(labels) > few * len(labels))[labels]]
    low, high = np.percentile(points, [1, 99], axis=0)
    points = points[((points >= low) & (points <= high)).all(1)].astype(np.float32)
    center, sides, _ = cv2.minAreaRect(points)
    if min(sides) < NARROWEST / 2:                                          # only its front is left
        return
    find.center, find.size = tuple(map(float, center)), (float(max(sides)), float(min(sides)))
    find.outline = cv2.convexHull(points)[:, 0].round(1).tolist()
    find.distance = float(np.hypot(*center))


def find_things(view):
    return [describe(mask, view) for mask in propose(view)]
