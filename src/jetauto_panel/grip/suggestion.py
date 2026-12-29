#!/usr/bin/env python3
# encoding: utf-8
"""Suggests where objects could be gripped, from one RGB and one depth image.

The rules are described in feature_definitions/grip_conditions.md ("A1", "B3", ... in the comments refer to it).
No ROS and no robot motion in here, only numpy and OpenCV.

This is the reference implementation. It worked fine, but was too slow: about 1.3 s for an image with 5 objects,
because every candidate finger position is scored by a Python function of its own. grip/suggestion_fast.py does
the same with the same rules in 0.2 s at the most, and is what the grip suggestion node and the panel use. This
file stays as the version to compare with (tests/test_grip_suggestion_fast.py), and for its readability:

    result = suggest_grips(rgb_bgr, depth_mm, K)
    result.grips[0]            # best grip
    draw_grips(rgb_bgr, result)

    python -m jetauto_panel.grip.suggestion data/example_scene      # rgb.png, depth.png (16 bit, mm), camera_info.json
"""
import json
import math
import os
import sys
from dataclasses import dataclass, field

import cv2
import numpy as np

from jetauto_panel.arm.geometry import unproject

GOOD, DOUBTFUL, NOT_GRIPPABLE = 'good', 'doubtful', 'not grippable'


@dataclass
class GripConfig:
    """All lengths in mm, they are converted to pixels with the depth of each object."""
    # A: objects
    min_step: float = 2.0             # smallest depth step that separates two surfaces
    step_noise_factor: float = 4.0    # ... and at least this many times the depth noise
    step_slope: float = 3.0           # ... and at least this steep (mm depth per mm sideways)
    reach: float = 12.0               # how far outside of an edge to look for the surroundings
    join_step: float = 20.0           # surfaces farther apart in depth are never joined, however large they are
    min_pixels: int = 6               # fewer depth pixels than this cannot be told from noise
    max_objects: int = 20
    largest: float = 0.3              # share of the image: a larger surface is the floor or a table, without own grips
    color_margin: float = 25.0        # how far color may extend an object into missing depth

    min_color_contrast: float = 25.0  # smaller color difference (0 - 441) to the surroundings: ignore color

    # Gripper, measured in the 3D model: ~/ros2_ws/src/simulations/rosorin_description,
    # urdf/pro/gripper.urdf.xacro with meshes/pro/gripper/l_out_link.stl (finger)
    finger_thickness: float = 9.2     # in closing direction, at the fingertip
    finger_width: float = 6.6         # across the closing direction
    finger_clearance: float = 4.0     # the drop is measured this far beside the object
    max_opening: float = 57.0

    # B: score curves, (value, score) points with linear interpolation
    hold_curve: tuple = ((0, 0.0), (1, 0.15), (3, 0.45), (10, 1.0))                          # drop in mm
    parallel_curve: tuple = ((0, 1.0), (10, 0.9), (25, 0.5), (45, 0.05))                     # degrees
    max_turned: float = 40.0          # degrees, fingers slide off a side that is turned more than this
    width_curve: tuple = ((0, 0.2), (5, 0.6), (10, 1.0), (30, 1.0), (50, 0.5), (57, 0.05))   # mm
    room_curve: tuple = ((0.02, 1.0), (0.15, 0.3), (0.4, 0.02))                              # blocked share
    on_top_curve: tuple = ((0.04, 1.0), (0.1, 0.7), (0.2, 0.25), (0.4, 0.05))                # share of edges with something higher
    unknown_score: float = 0.7        # surroundings that could not be measured: possibly free
    cog_sigma: float = 0.5            # distance to the center of gravity, as share of half the length
    cog_weight: float = 1.5

    # C: result
    angle_step: int = 10              # degrees
    grips_per_object: int = 3
    broken_below: float = 0.3         # a rule with a lower score counts as badly broken


@dataclass
class SceneObject:
    mask: np.ndarray                  # bool, full image size
    depth: float                      # median depth in mm
    mm_per_px: float
    drop: float                       # median drop at the edges in mm, nan = nothing measured
    edges: dict                       # share of the edge that 'drops', is 'level', 'rises', is 'unknown'
    stands_out: bool                  # rule A1 fulfilled
    cog: tuple = (0.0, 0.0)           # center of gravity, pixel
    length: float = 0.0               # mm
    cut_off: bool = False             # touches the image edge


@dataclass
class Grip:
    object_index: int
    center: tuple                     # pixel (u, v) between the fingers
    angle: float                      # closing direction in the image, degrees, 0 = right, 90 = down
    width: float                      # mm between the gripped sides
    depth: float                      # mm, distance of the gripped surface from the camera
    drop: float                       # mm the fingers can go down beside the object, nan = not measured
    point: tuple                      # (x, y, z) in the camera frame, mm
    score: float
    scores: dict                      # single score per rule
    rating: str
    problems: list = field(default_factory=list)
    slope: float = math.nan           # how steeply the top rises between the fingers (mm per mm), see top_slope()
    by_color: bool = False            # its height is not known, see grip/by_color.py


@dataclass
class GripResult:
    objects: list
    grips: list                       # best first


def _curve(value, points):
    return float(np.interp(value, [p[0] for p in points], [p[1] for p in points]))


# ---------------------------------------------------------------- A: objects

def depth_noise(depth):
    """Typical depth noise in mm: how much neighboring pixels of the same surface differ."""
    both = (depth[:, 1:] > 0) & (depth[:, :-1] > 0)
    diff = np.abs(depth[:, 1:] - depth[:, :-1])[both]
    diff = diff[diff < 10]  # leave out real edges
    return max(0.3, float(np.sqrt(np.mean(diff ** 2)) / math.sqrt(2))) if diff.size else 0.3


def find_surfaces(depth, fx, cfg):
    """Splits the depth image into continuous surfaces. Returns a label image, 0 = no reading.

    Neighboring pixels belong together if their depth differs by less than a step (A2). To allow
    surfaces of any width, the links between pixels are drawn into an image of twice the size.
    """
    valid = depth > 0
    smooth = np.where(valid, cv2.medianBlur(depth.astype(np.float32), 3), 0)
    smooth = np.where(valid & (smooth > 0), smooth, depth)
    limit = np.maximum(max(cfg.min_step, cfg.step_noise_factor * depth_noise(depth)),
                       cfg.step_slope * smooth / fx)

    h, w = depth.shape
    links = np.zeros((2 * h - 1, 2 * w - 1), np.uint8)
    links[::2, ::2] = valid
    links[::2, 1::2] = (valid[:, 1:] & valid[:, :-1] &
                        (np.abs(smooth[:, 1:] - smooth[:, :-1]) < limit[:, 1:]))
    links[1::2, ::2] = (valid[1:] & valid[:-1] &
                        (np.abs(smooth[1:] - smooth[:-1]) < limit[1:]))
    _, labels = cv2.connectedComponents(links, connectivity=4)
    return labels[::2, ::2]


def depth_frame(depth):
    """(x0, y0, x1, y1) of the area with readings. The camera leaves an empty frame around it.

    Only believed where a good part of the row or column has readings, otherwise it is the image edge.
    """
    h, w = depth.shape
    rows = np.flatnonzero((depth > 0).mean(1) > 0.3)
    cols = np.flatnonzero((depth > 0).mean(0) > 0.3)
    x0, x1 = (cols[0], cols[-1]) if cols.size > w / 2 else (0, w - 1)
    y0, y1 = (rows[0], rows[-1]) if rows.size > h / 2 else (0, h - 1)
    return int(x0), int(y0), int(x1), int(y1)


def _window(mask, margin):
    ys, xs = np.flatnonzero(mask.any(1)), np.flatnonzero(mask.any(0))
    h, w = mask.shape
    return (slice(max(0, ys[0] - margin), min(h, ys[-1] + margin + 1)),
            slice(max(0, xs[0] - margin), min(w, xs[-1] + margin + 1)))


def _nearest(mask, values):
    """For every pixel: the value of the nearest mask pixel, and the distance and number of that pixel."""
    dist, index = cv2.distanceTransformWithLabels((~mask).astype(np.uint8), cv2.DIST_L2, 5,
                                                  labelType=cv2.DIST_LABEL_PIXEL)
    table = np.zeros(index.max() + 1, np.float32)
    table[index[mask]] = values[mask]
    return table[index], dist, index


def edge_drops(mask, depth, mm_per_px, noise, cfg, shadow_px=0, frame=None):
    """Looks outwards from every edge pixel (A1). Returns (drop per edge pixel, shares).

    shadow_px: look at least this far, to see across the shadow of a close object from a far background.
    frame: edges at the frame of the depth image say nothing about the object and are left out.
    """
    reach = max(4, int(round(cfg.reach / mm_per_px)), shadow_px)
    win = _window(mask, reach + 1)
    inside = np.ones(mask.shape, bool)
    if frame:
        inside[:] = False
        inside[frame[1] + 4:frame[3] - 3, frame[0] + 4:frame[2] - 3] = True
    mask, depth, inside = mask[win], depth[win], inside[win]
    own, dist, index = _nearest(mask & (depth > 0), depth)
    ring = (dist > 1.5) & (dist <= reach) & ~mask
    edge = np.unique(index[ring])
    within = np.intersect1d(edge, index[mask & inside])
    edge = within if within.size else edge
    if edge.size == 0:
        return np.array([np.nan]), dict(drops=0.0, level=0.0, rises=0.0, unknown=1.0)
    seen = ring & (depth > 0)
    best = np.full(index.max() + 1, -np.inf)
    np.maximum.at(best, index[seen], (depth - own)[seen])
    best = best[edge]
    known = np.isfinite(best)
    limit = max(1.5, 3 * noise)
    shares = dict(drops=float(np.mean(best > limit)),
                  level=float(np.mean(known & (np.abs(best) <= limit))),
                  rises=float(np.mean(known & (best < -limit))),
                  unknown=float(np.mean(~known)))
    return np.where(known, best, np.nan), shares


def _make_object(mask, depth, fx, noise, cfg):
    z = float(np.median(depth[mask & (depth > 0)]))
    closest = float(np.percentile(depth[depth > 0][::16], 1)) if np.count_nonzero(depth) > 1600 else z
    drops, shares = edge_drops(mask, depth, z / fx, noise, cfg, int(cfg.reach * fx / closest), depth_frame(depth))
    drop = float(np.nanmedian(drops)) if np.isfinite(drops).any() else math.nan
    return SceneObject(mask=mask, depth=z, mm_per_px=z / fx, drop=drop, edges=shares,
                       stands_out=shares['drops'] + 0.5 * shares['unknown'] > shares['level'] + shares['rises'])


def is_large(mask, cfg):
    """The floor or a table. It bounds the other objects, but nobody grips it: its outline in color alone took 0.9 s."""
    return np.count_nonzero(mask) > cfg.largest * mask.size


def _refine_with_color(obj, others, labels, rgb, depth, cfg):
    """Decides the undecided pixels around an object by color (A3)."""
    if is_large(obj.mask, cfg):
        return obj.mask.copy()
    px = 1 / obj.mm_per_px
    win = _window(obj.mask, int(cfg.color_margin * px) + 2)
    mask, d, image = obj.mask[win], depth[win], rgb[win]
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    seed = mask.astype(np.uint8)
    core = cv2.erode(seed, kernel) > 0
    if not core.any():
        core = mask
    near_edge = (cv2.dilate(seed, kernel) > 0) & ~core

    # Undecided: no reading, or right at the edge of the object
    work = np.full(mask.shape, cv2.GC_BGD, np.uint8)
    work[(d == 0) | near_edge] = cv2.GC_PR_BGD
    work[mask] = cv2.GC_PR_FGD
    for other in others:                        # other objects: part of this one only if the color fits
        o = other.mask[win]
        if o.any():
            work[o] = cv2.GC_PR_FGD if _same_color(obj, other, rgb) else cv2.GC_BGD
    work[core] = cv2.GC_FGD
    work[[0, -1], :] = np.where(work[[0, -1], :] == cv2.GC_PR_BGD, cv2.GC_BGD, work[[0, -1], :])
    work[:, [0, -1]] = np.where(work[:, [0, -1]] == cv2.GC_PR_BGD, cv2.GC_BGD, work[:, [0, -1]])
    if np.count_nonzero(work == cv2.GC_BGD) < 10 or np.count_nonzero(work == cv2.GC_FGD) < 5:
        return obj.mask
    # Object and surroundings have the same color: color cannot decide anything
    inside, outside = image[work == cv2.GC_FGD].astype(np.float32), image[work == cv2.GC_BGD].astype(np.float32)
    if np.linalg.norm(np.median(inside, 0) - np.median(outside, 0)) < cfg.min_color_contrast:
        return obj.mask
    try:
        cv2.setRNGSeed(0)  # same image, same result
        cv2.grabCut(image, work, None, np.zeros((1, 65)), np.zeros((1, 65)), 2, cv2.GC_INIT_WITH_MASK)
    except cv2.error:
        return obj.mask

    found = ((work == cv2.GC_FGD) | (work == cv2.GC_PR_FGD)).astype(np.uint8)
    if min(mask.any(0).sum(), mask.any(1).sum()) > 6:
        found = cv2.morphologyEx(found, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) | core
    _, parts = cv2.connectedComponents(found)
    keep = np.unique(parts[core])
    found = np.isin(parts, keep[keep > 0])
    # Areas enclosed by the object (labels, reflections) belong to it, unless something farther is seen there
    count, areas, stats, _ = cv2.connectedComponentsWithStats((~found).astype(np.uint8), connectivity=4)
    h, w = found.shape
    for i in range(1, count):
        x, y, aw, ah, size = stats[i]
        if x > 0 and y > 0 and x + aw < w and y + ah < h:
            area = areas == i
            if np.count_nonzero(d[area] > obj.depth + cfg.min_step) < 0.1 * size:
                found |= area
    full = np.zeros_like(obj.mask)
    full[win] = found
    return full


def _same_color(a, b, rgb):
    """True if the typical colors of two objects differ less than the colors within them."""
    pa, pb = rgb[a.mask].astype(np.float32), rgb[b.mask].astype(np.float32)
    spread = np.sqrt(pa.var(0).sum() + pb.var(0).sum())
    return np.linalg.norm(pa.mean(0) - pb.mean(0)) < max(25.0, 1.0 * spread)


def find_objects(rgb, depth, fx, cfg):
    """Objects that stand out from their surroundings. If there are none, the most likely surfaces."""
    noise = depth_noise(depth)
    labels = find_surfaces(depth, fx, cfg)
    sizes = np.bincount(labels.ravel())
    sizes[0] = 0
    order = [i for i in np.argsort(sizes)[::-1][:150] if sizes[i] >= cfg.min_pixels]
    surfaces = [_make_object(labels == i, depth, fx, noise, cfg) for i in order]
    found = [s for s in surfaces if s.stands_out][:cfg.max_objects]
    if not found:  # C4
        found = sorted(surfaces, key=lambda s: -s.edges['drops'])[:3]
        return found, noise

    masks = [_refine_with_color(o, [p for p in found if p is not o], labels, rgb, depth, cfg) for o in found]

    # Join surfaces that were split by shadows (A4): color grew one into the other, and the depth fits
    group = list(range(len(found)))
    for i, a in enumerate(found):
        for j, b in enumerate(found):
            if i == j or group[i] == group[j]:
                continue
            extent = a.mm_per_px * max(np.ptp(np.flatnonzero(a.mask.any(0))), np.ptp(np.flatnonzero(a.mask.any(1))))
            if (masks[i][b.mask].mean() > 0.6 and abs(a.depth - b.depth) < min(0.5 * extent, cfg.join_step)
                    and _same_color(a, b, rgb)):
                old, new = group[j], group[i]
                group = [new if g == old else g for g in group]
    objects = []
    for g in dict.fromkeys(group):
        members = [i for i, x in enumerate(group) if x == g]
        mask = np.any([masks[i] for i in members], axis=0)
        for i, other in enumerate(found):  # what belongs to another object stays there
            if i not in members:
                mask &= ~other.mask
        if np.count_nonzero(mask & (depth > 0)) >= cfg.min_pixels:
            objects.append(_make_object(mask, depth, fx, noise, cfg))
    return [o for o in objects if o.stands_out] or objects, noise


def center_of_gravity(obj, depth, cfg):
    """Sets cog, length and cut_off (B5): slices along the length, mass = width x thickness."""
    ys, xs = np.nonzero(obj.mask)
    points = np.stack([xs, ys], 1).astype(np.float64)
    mean = points.mean(0)
    axis = np.linalg.eigh(np.cov((points - mean).T) + np.eye(2) * 1e-6)[1][:, 1] if len(points) > 2 else np.array([1.0, 0.0])
    along, across = (points - mean) @ axis, (points - mean) @ np.array([-axis[1], axis[0]])
    obj.length = float((np.ptp(along) + 1) * obj.mm_per_px)

    n = int(np.clip(obj.length / 2, 1, 60))
    index = np.minimum(((along - along.min()) / (np.ptp(along) + 1e-6) * n).astype(int), n - 1)
    weight = np.zeros(len(points))
    drop = obj.drop if np.isfinite(obj.drop) and obj.drop > 0 else math.inf
    for i in range(n):
        s = index == i
        if s.any():
            width = (np.ptp(across[s]) + 1) * obj.mm_per_px
            weight[s] = min(width, drop)  # thickness; the width is in the number of pixels already
    obj.cog = tuple((points * weight[:, None]).sum(0) / weight.sum())

    h, w = obj.mask.shape
    x0, y0, x1, y1 = depth_frame(depth)
    obj.cut_off = bool(ys.min() <= max(1, y0) or xs.min() <= max(1, x0) or
                       ys.max() >= min(h - 2, y1) or xs.max() >= min(w - 2, x1))


# ---------------------------------------------------------------- B: grips

class _Rotated:
    """The surroundings of an object, rotated so that the fingers close along the rows."""

    def __init__(self, obj, depth, filled, angle, cfg):
        margin_mm = cfg.max_opening / 2 + cfg.finger_thickness + cfg.finger_width
        size_mm = obj.length + 2 * margin_mm
        self.mm = max(obj.mm_per_px, size_mm / 300)     # mm per pixel of the rotated image
        size = int(math.ceil(size_mm / self.mm)) | 1
        ys, xs = np.nonzero(obj.mask)
        center = np.array([(xs.min() + xs.max()) / 2, (ys.min() + ys.max()) / 2])
        s, a = self.mm / obj.mm_per_px, math.radians(angle)
        # rotated pixel -> image pixel
        self.A = np.array([[math.cos(a) * s, -math.sin(a) * s], [math.sin(a) * s, math.cos(a) * s]])
        self.b = center - self.A @ np.array([size // 2, size // 2])
        M = np.hstack([self.A, self.b[:, None]])

        def warp(img, border):
            return cv2.warpAffine(img, M, (size, size), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP,
                                  borderMode=cv2.BORDER_CONSTANT, borderValue=border)
        self.mask = warp(obj.mask.astype(np.uint8), 0) > 0
        self.depth = warp(depth, 0)                     # outside of the image: no reading
        self.filled = warp(filled, 0)
        self._runs = {}

    def to_image(self, x, y):
        return self.A @ np.array([x, y]) + self.b

    def runs(self, row):
        """(first, last) column of every stretch of object in a row."""
        if row not in self._runs:
            line = np.concatenate([[0], self.mask[row].view(np.int8), [0]])
            change = np.flatnonzero(np.diff(line)).tolist()
            self._runs[row] = [(a, b - 1) for a, b in zip(change[::2], change[1::2])]
        return self._runs[row]


def _median(values):
    """Like np.median, but much faster for the small arrays in here."""
    values = values.ravel()
    return float(np.partition(values, values.size // 2)[values.size // 2])


def _cog_score(obj, center, cfg):
    distance = math.hypot(center[0] - obj.cog[0], center[1] - obj.cog[1]) * obj.mm_per_px
    sigma = cfg.cog_sigma * max(obj.length / 2, 10.0)
    return math.exp(-0.5 * (distance / sigma) ** 2)


def _edge_angle(rows, cols):
    """How far an edge is turned away from facing the finger, in degrees."""
    n = len(rows)
    if n < 3:
        return 0.0
    r = rows - rows.sum() / n
    return math.degrees(math.atan(abs((r @ cols) / (r @ r))))


def _evaluate(rot, row, first, last, noise, cfg):
    """Scores one finger position with rules B1 - B4."""
    half = max(0, int(round(cfg.finger_width / 2 / rot.mm)))
    top, bottom = max(0, row - half), min(rot.mask.shape[0], row + half + 1)
    rows, lefts, rights = [], [], []
    for r in sorted({row, *range(top, bottom, max(1, (bottom - top) // 12))}):  # the object between the fingers, over the width of a finger
        touching = [x for x in rot.runs(r) if x[0] <= last and x[1] >= first]
        if touching:
            rows.append(r), lefts.append(touching[0][0]), rights.append(touching[-1][1])
    rows, lefts, rights = np.array(rows), np.array(lefts), np.array(rights)
    left, right = lefts.min(), rights.max()
    width = (right - left + 1) * rot.mm
    surface = _median(rot.filled[row, first:last + 1])

    gap = max(0.0, min(cfg.finger_clearance, (cfg.max_opening - width) / 2))
    far = int(round((gap + cfg.finger_thickness) / rot.mm))
    drops = []
    for a, b in ((left - far, left), (right + 1, right + 1 + far)):
        area = rot.depth[top:bottom:2, max(0, a):max(0, b):2]
        own = rot.mask[top:bottom:2, max(0, a):max(0, b):2]
        area = area[~own]
        seen = area[area > 0] - surface
        if seen.size < 0.1 * max(1, area.size) or seen.size == 0:
            drops.append(math.nan)
            continue
        drop = _median(seen)
        drops.append(drop)

    # Room: the gripper goes down completely open, then the fingers move inwards up to the object. Compared
    # with the area of one finger, so that a small thing on this way counts as well.
    middle = (left + right + 1) / 2
    outside = int(round((max(cfg.max_opening, width) / 2 + cfg.finger_thickness) / rot.mm))
    finger_area = max(1, len(range(top, bottom, 2)) * max(1, int(cfg.finger_thickness / rot.mm / 2)))
    blocked = []
    for a, b, drop in ((int(middle) - outside, left, drops[0]), (right + 1, int(middle) + outside + 1, drops[1])):
        area = rot.depth[top:bottom:2, max(0, a):max(0, b):2]
        own = rot.mask[top:bottom:2, max(0, a):max(0, b):2]
        area = area[~own]
        # How deep the finger has to get
        needed = 2 * noise if math.isnan(drop) else max(2 * noise, min(0.5 * max(drop, 0), 5.0))
        blocked.append(min(1.0, np.count_nonzero((area > 0) & (area - surface < needed)) / finger_area))

    hold = [cfg.unknown_score if math.isnan(d) else _curve(d if d > 2 * noise else 0, cfg.hold_curve) for d in drops]
    turned = max(_edge_angle(rows, lefts), _edge_angle(rows, rights))
    scores = dict(hold=min(hold), parallel=_curve(turned, cfg.parallel_curve),
                  width=_curve(width, cfg.width_curve), room=_curve(max(blocked), cfg.room_curve))

    problems, impossible = [], False
    if width > cfg.max_opening:
        problems.append(f'{width:.0f} mm wide, gripper opens to {cfg.max_opening:.0f} mm')
        impossible = True
    elif scores['width'] < cfg.broken_below or width > cfg.width_curve[-2][0]:
        problems.append(f'width of {width:.1f} mm is not ideal')
    if any(not math.isnan(d) and d <= 2 * noise for d in drops):
        problems.append('no edge to hold on to on at least one side')
        impossible = True
    elif scores['hold'] < cfg.broken_below:
        problems.append(f'only {np.nanmin(drops):.1f} mm to hold on to')
    if turned > cfg.max_turned:
        problems.append(f'sides are turned by {turned:.0f} degrees, fingers slide off')
        impossible = True
    elif scores['parallel'] < cfg.broken_below:
        problems.append(f'sides are turned by {turned:.0f} degrees')
    if scores['room'] < cfg.broken_below:
        problems.append('something is in the way of a finger')
    if any(math.isnan(d) for d in drops):
        problems.append('surroundings could not be measured')
    known = [d for d in drops if not math.isnan(d)]
    return dict(x=(left + right) / 2, y=row, width=width, depth=surface, drop=min(known) if known else math.nan,
                unmeasured=any(math.isnan(d) for d in drops), scores=scores, problems=problems, impossible=impossible)


def find_grips(obj, index, depth, K, noise, cfg):
    """Best grips of one object, best first. Always at least one."""
    filled = _nearest(obj.mask & (depth > 0), depth)[0]
    step_mm = max(2.0, obj.length / 25)

    def candidates(angle):
        rot = _Rotated(obj, depth, filled, angle, cfg)
        rows = np.flatnonzero(rot.mask.any(1))
        if rows.size == 0:
            return []
        step = max(1, int(round(step_mm / rot.mm)))
        picked = set(rows[(rows.size % step) // 2::step])
        cog_row = np.linalg.solve(rot.A, np.array(obj.cog) - rot.b)[1]
        picked.add(rows[np.argmin(np.abs(rows - cog_row))])
        out = []
        for row in picked:
            for first, last in rot.runs(row):
                center = rot.to_image((first + last) / 2, row)
                # No later rule can raise the score above this
                bound = (_cog_score(obj, center, cfg) ** cfg.cog_weight
                         * max(0.01, _curve((last - first + 1) * rot.mm, cfg.width_curve)))
                out.append((bound, angle, rot, row, first, last))
        return out

    def evaluate(items, best=0.0, at_least=25):
        grips = []
        for n, (bound, angle, rot, row, first, last) in enumerate(sorted(items, key=lambda c: -c[0])):
            if n >= at_least and bound < 0.6 * best:
                break
            if n >= 400:
                break
            e = _evaluate(rot, row, first, last, noise, cfg)
            center = rot.to_image(e['x'], e['y'])
            e['scores']['cog'] = _cog_score(obj, center, cfg)
            core = math.prod(max(0.001, s) ** (cfg.cog_weight if k == 'cog' else 1.0)
                              for k, s in e['scores'].items())
            best = max(best, core)  # the next score is the same for all grips of this object
            e['scores']['uncovered'] = _curve(obj.edges['rises'], cfg.on_top_curve)
            total = core * e['scores']['uncovered']
            problems, impossible = list(e['problems']), e['impossible']
            if e['scores']['cog'] < cfg.broken_below:
                problems.append('far from the center of gravity')
            if e['scores']['uncovered'] < cfg.broken_below:
                problems.append('something higher lies on or against the object')
            if obj.cut_off:
                problems.append('object is cut off by the image edge, center of gravity is uncertain')
            broken = min(e['scores'].values()) < cfg.broken_below
            if not obj.stands_out:
                problems.append('does not stand out from its surroundings')
            rating = (NOT_GRIPPABLE if impossible else
                      DOUBTFUL if broken or e['unmeasured'] or not obj.stands_out else GOOD)
            z = e['depth']
            point = tuple(unproject(center[0], center[1], z, K).tolist())
            grips.append(Grip(index, (float(center[0]), float(center[1])), float(angle % 180), float(e['width']), z,
                              e['drop'], tuple(float(p) for p in point), total, e['scores'], rating, problems))
        return grips

    grips = evaluate([c for a in range(0, 180, cfg.angle_step) for c in candidates(a)])
    chosen = _pick_different(grips, obj, cfg)
    # The angles so far are coarse, look closer around the best ones
    fine = sorted({round(g.angle + d) % 180 for n, g in enumerate(chosen) for d in ((-7, -5, -3, 3, 5, 7) if n == 0 else (-5, 5))})
    grips += evaluate([c for a in fine for c in candidates(a)], best=max(g.score / max(0.001, g.scores['uncovered']) for g in grips))
    return _pick_different(grips, obj, cfg)


_RATING_ORDER = {GOOD: 0, DOUBTFUL: 1, NOT_GRIPPABLE: 2}


def _rank(grip):
    return (grip.rating == NOT_GRIPPABLE, -grip.score)  # impossible grips always come last


def _pick_different(grips, obj, cfg):
    """The best grips that clearly differ in position (10 mm) or angle (30 degrees)."""
    chosen = []
    for g in sorted(grips, key=_rank):
        def same(c):
            turn = abs(g.angle - c.angle)
            move = math.hypot(g.center[0] - c.center[0], g.center[1] - c.center[1]) * obj.mm_per_px
            return min(turn, 180 - turn) < 30 and move < 10
        if not any(same(c) for c in chosen):
            chosen.append(g)
        if len(chosen) == cfg.grips_per_object:
            break
    return chosen


# ---------------------------------------------------------------- C: everything together

def top_slope(depth, K, grip, mask):
    """How steeply the surface of the object rises or falls between the fingers: 0 = flat, 1 = 45 degrees.

    Looks at the middle 60 % of the width, across a finger's width (the edges of anything round are steep). nan if the
    depth is missing for more than half of it.
    """
    mm = grip.depth / K[0, 0]                              # per pixel
    c, s = math.cos(math.radians(grip.angle)), math.sin(math.radians(grip.angle))
    along, across = np.meshgrid(np.arange(-0.3 * grip.width, 0.3 * grip.width + 1e-6, mm), np.arange(-3.3, 3.4, mm))
    x = np.clip(np.round(grip.center[0] + (along * c - across * s) / mm).astype(int), 0, depth.shape[1] - 1)
    y = np.clip(np.round(grip.center[1] + (along * s + across * c) / mm).astype(int), 0, depth.shape[0] - 1)
    values, seen = depth[y, x].astype(float), (depth[y, x] > 0) & mask[y, x]
    count = seen.sum(0)
    columns = np.flatnonzero(count)
    if columns.size < max(2, 0.5 * values.shape[1]):
        return math.nan
    ordered = np.sort(np.where(seen, values, np.inf), axis=0)          # the median of every column at once
    line = (ordered[(count[columns] - 1) // 2, columns] + ordered[count[columns] // 2, columns]) / 2
    low, high = np.percentile(line, (5, 95))
    return float((high - low) / (0.6 * grip.width))


def suggest_grips(rgb, depth, K, config=None):
    """rgb: BGR uint8, depth: mm (0 = no reading), aligned to rgb, K: 3x3 camera matrix."""
    cfg = config or GripConfig()
    K = np.asarray(K, dtype=np.float64).reshape(3, 3)
    depth = depth.astype(np.float32)
    if rgb.shape[:2] != depth.shape:
        raise ValueError(f'rgb {rgb.shape[:2]} and depth {depth.shape} must have the same size')
    x0, y0, x1, y1 = depth_frame(depth)  # single readings outside of the frame are not reliable
    framed = np.zeros_like(depth)
    framed[y0:y1 + 1, x0:x1 + 1] = depth[y0:y1 + 1, x0:x1 + 1]
    depth = framed
    if np.count_nonzero(depth) < cfg.min_pixels:
        return GripResult([], [])
    objects, noise = find_objects(rgb, depth, K[0, 0], cfg)
    grips = []
    for i, obj in enumerate(objects):
        center_of_gravity(obj, depth, cfg)
        if len(objects) > 1 and is_large(obj.mask, cfg):
            continue
        grips += find_grips(obj, i, depth, K, noise, cfg)
    for grip in grips:
        grip.slope = top_slope(depth, K, grip, objects[grip.object_index].mask)
    return GripResult(objects, sorted(grips, key=_rank))


_COLORS = {GOOD: (0, 220, 0), DOUBTFUL: (0, 220, 255), NOT_GRIPPABLE: (0, 0, 255)}


def draw_grips(rgb, result, config=None, per_object=1):
    """Draws outlines, centers of gravity (cross) and the best grip(s) of every object."""
    cfg = config or GripConfig()
    out = rgb.copy()
    for obj in result.objects:
        contours, _ = cv2.findContours(obj.mask.astype(np.uint8), cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
        cv2.drawContours(out, contours, -1, (255, 255, 255), 1)
    shown, number = {}, 0
    for grip in result.grips:
        shown[grip.object_index] = shown.get(grip.object_index, 0) + 1
        if shown[grip.object_index] > per_object:
            continue
        number += 1
        obj, color = result.objects[grip.object_index], _COLORS[grip.rating]
        px = 1 / obj.mm_per_px
        a = math.radians(grip.angle)
        d, p = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
        c = np.array(grip.center)
        inner = max(grip.width, cfg.max_opening) / 2 * px   # completely open, as they go down
        outer, half = inner + cfg.finger_thickness * px, cfg.finger_width / 2 * px
        for s in (-1, 1):  # the two fingers, seen from above
            box = np.array([c + s * d * inner - p * half, c + s * d * inner + p * half,
                            c + s * d * outer + p * half, c + s * d * outer - p * half])
            cv2.polylines(out, [np.round(box).astype(np.int32)], True, color, 2, cv2.LINE_AA)
        ends = [tuple(int(round(v)) for v in c + s * d * grip.width / 2 * px) for s in (-1, 1)]
        cv2.line(out, ends[0], ends[1], color, 1, cv2.LINE_AA)
        cv2.drawMarker(out, tuple(int(round(v)) for v in obj.cog), (255, 0, 255), cv2.MARKER_CROSS, 9, 2)
        text = f'{number}: {grip.width:.0f} mm'
        x = int(np.clip(c[0] + 8, 2, out.shape[1] - 85))
        y = int(np.clip(c[1] - half - 8, 14, out.shape[0] - 4))
        cv2.putText(out, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
    return out


def load_scene(folder):
    """rgb.png, depth.png (16 bit, mm) and camera_info.json of a saved scene."""
    rgb = cv2.imread(os.path.join(folder, 'rgb.png'), cv2.IMREAD_COLOR)
    depth = cv2.imread(os.path.join(folder, 'depth.png'), cv2.IMREAD_UNCHANGED)
    if rgb is None or depth is None:
        raise FileNotFoundError(f'rgb.png or depth.png missing in {folder}')
    with open(os.path.join(folder, 'camera_info.json')) as f:
        K = np.array(json.load(f)['k']).reshape(3, 3)
    return rgb, depth, K


def main(folder):
    rgb, depth, K = load_scene(folder)
    result = suggest_grips(rgb, depth, K)
    print(f'{len(result.objects)} object(s), best grip first')
    for n, g in enumerate(result.grips, 1):
        x, y, z = g.point
        single = ' '.join(f'{k}={v:.2f}' for k, v in g.scores.items())
        print(f'{n:2d}. object {g.object_index}: {g.rating}, score {g.score:.2f} ({single})\n'
              f'    pixel ({g.center[0]:.0f}, {g.center[1]:.0f}), angle {g.angle:.0f} deg, width {g.width:.1f} mm, '
              f'camera point ({x:.0f}, {y:.0f}, {z:.0f}) mm' + (f'\n    {"; ".join(g.problems)}' if g.problems else ''))
    path = os.path.join(folder, 'grips.png')
    cv2.imwrite(path, draw_grips(rgb, result))
    print(f'saved {path}')


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit('usage: python -m jetauto_panel.grip.suggestion <folder with rgb.png, depth.png, camera_info.json>')
    main(sys.argv[1])
