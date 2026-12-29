#!/usr/bin/env python3
# encoding: utf-8
"""Same rules as grip/suggestion.py ("A1", "B3", ... refer to feature_definitions/grip_conditions.md), but fast.

grip/suggestion.py (the reference) takes about 1.3 s for 5 objects, because it scores every candidate finger position
with a Python function of its own (about 1200 per image). Here:

- part A (finding the objects) is the code of the reference, only that the objects are processed several at a time
  (OpenCV's grabCut and distance transform release the GIL)
- part B (the grips) rotates all angles of an object into one stack of images and scores the candidates of all
  angles with a few numpy operations: first the cheap rules for all of them (width, parallel, center of gravity),
  then the expensive ones (hold, room) only for the most promising
- Grip objects are only made for the grips that are returned

The results are the same as the reference's, except where several candidates have almost the same score
(tests/test_grip_suggestion_fast.py compares them). Same interface:

    result = suggest_grips(rgb_bgr, depth_mm, K)

    python -m jetauto_panel.grip.suggestion_fast data/example_scene      # prints the time, writes grips.png
"""
import atexit
import math
import multiprocessing
import os
import sys
import threading
import time
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from concurrent.futures.process import BrokenProcessPool
from multiprocessing import shared_memory

import cv2
import numpy as np

from jetauto_panel.arm.geometry import unproject
from jetauto_panel.grip.suggestion import (DOUBTFUL, GOOD, NOT_GRIPPABLE, Grip, GripConfig, GripResult, SceneObject, _nearest,
                             _refine_with_color, _same_color, center_of_gravity, depth_frame, depth_noise, top_slope,
                             draw_grips, edge_drops, find_surfaces, is_large, load_scene)

_BIG = 10000


# ---------------------------------------------------------------- where the work is done

# Threads would do, but the GIL lets them wait for each other (the same work took 4 times as long, summed over the
# threads). So the work on the objects is done by worker processes, which read the image from shared memory.
# What a worker does is in functions of the module (_w_...), they run in threads as well (the fallback).

_WORKERS = int(os.environ.get('JETAUTO_GRIP_WORKERS', 6))
_CV_THREADS = int(os.environ.get('JETAUTO_GRIP_CV_THREADS', 2))


def _array(spec):
    """The numpy array of a spec: the array itself (threads), or (name, shape, dtype) of a shared memory block."""
    if isinstance(spec, np.ndarray):
        return spec
    name, shape, dtype = spec
    block = _ATTACHED.get(name)
    if block is None:
        for old in list(_ATTACHED)[:max(0, len(_ATTACHED) - 8)]:       # blocks of earlier image sizes
            _ATTACHED.pop(old)[0].close()
        block = _ATTACHED[name] = (shared_memory.SharedMemory(name=name),)
    return np.ndarray(shape, np.dtype(dtype), buffer=block[0].buf)


_ATTACHED = {}


def _w_start():
    """Runs once in every worker process: the workers are the parallel part, OpenCV should not start threads too."""
    cv2.setNumThreads(_CV_THREADS)


def _w_nothing(_):
    return os.getpid()


def _w_make(specs, what, fx, noise, cfg, closest, frame):
    """Properties of a surface (label number) or of a mask: what _make_object of the reference finds."""
    depth = _array(specs['depth'])
    mask = _array(specs['labels']) == what if isinstance(what, (int, np.integer)) else what
    rows, cols = np.flatnonzero(mask.any(1)), np.flatnonzero(mask.any(0))
    window = (slice(rows[0], rows[-1] + 1), slice(cols[0], cols[-1] + 1))
    z = float(np.median(depth[window][mask[window] & (depth[window] > 0)]))
    drops, shares = edge_drops(mask, depth, z / fx, noise, cfg, int(cfg.reach * fx / (closest or z)), frame)
    drop = float(np.nanmedian(drops)) if np.isfinite(drops).any() else math.nan
    return z, drop, shares, shares['drops'] + 0.5 * shares['unknown'] > shares['level'] + shares['rises']


def _w_refine(specs, k, found, cfg):
    """The mask of found[k] (list of (label number, depth, mm per pixel)) after the color has decided (A3)."""
    labels, depth, rgb = _array(specs['labels']), _array(specs['depth']), _array(specs['rgb'])
    objects = [SceneObject(mask=labels == n, depth=z, mm_per_px=mm, drop=0.0, edges={}, stands_out=True)
               for n, z, mm in found]
    return _refine_with_color(objects[k], objects[:k] + objects[k + 1:], labels, rgb, depth, cfg)


def _w_object(specs, mask, fx, noise, cfg, closest, frame, K, alone):
    """An object from its mask, and its grips: (z, drop, shares, stands_out, cog, length, cut_off, grips)."""
    z, drop, shares, stands_out = _w_make(specs, mask, fx, noise, cfg, closest, frame)
    obj = SceneObject(mask=mask, depth=z, mm_per_px=z / fx, drop=drop, edges=shares, stands_out=stands_out)
    depth = _array(specs['depth'])
    center_of_gravity(obj, depth, cfg)
    grips = [] if is_large(mask, cfg) and not alone else find_grips(obj, 0, depth, K, noise, cfg)
    return z, drop, shares, stands_out, obj.cog, obj.length, obj.cut_off, grips


def _w_grips(specs, obj, index, K, noise, cfg):
    """Center of gravity and grips of an object. Returns (cog, length, cut_off, grips)."""
    depth = _array(specs['depth'])
    center_of_gravity(obj, depth, cfg)
    return obj.cog, obj.length, obj.cut_off, find_grips(obj, index, depth, K, noise, cfg)


class _Backend:
    """Runs the _w_ functions in worker processes (shared memory for the image) or in threads."""

    def __init__(self, processes=True):
        self.processes = processes
        if processes:
            self.pool = ProcessPoolExecutor(max_workers=_WORKERS, mp_context=multiprocessing.get_context('spawn'),
                                            initializer=_w_start)
        else:
            self.pool = ThreadPoolExecutor(max_workers=_WORKERS)
        self.blocks = {}                 # name of the array -> (shared memory, shape, dtype)
        self.lock = threading.RLock()    # one image at a time

    def warm_up(self):
        """Starts the workers (importing numpy and OpenCV in each takes a second)."""
        list(self.pool.map(_w_nothing, range(_WORKERS * 2)))

    def specs(self, **arrays):
        """The arrays in shared memory (the blocks stay, until the shape changes)."""
        if not self.processes:
            return dict(arrays)
        specs = {}
        for name, array in arrays.items():
            array = np.ascontiguousarray(array)
            block = self.blocks.get(name)
            if block is None or block[1] != array.shape or block[2] != array.dtype:
                if block is not None:
                    block[0].close()
                    block[0].unlink()
                block = self.blocks[name] = (shared_memory.SharedMemory(create=True, size=max(1, array.nbytes)),
                                             array.shape, array.dtype)
            np.ndarray(array.shape, array.dtype, buffer=block[0].buf)[...] = array
            specs[name] = (block[0].name, array.shape, array.dtype.str)
        return specs

    def submit(self, function, *task):
        return self.pool.submit(function, *task)

    def map(self, function, *tasks):
        """function(*task) for every task, at the same time. The first one is started first."""
        futures = [self.submit(function, *task) for task in tasks]
        return [f.result() for f in futures]

    def close(self):
        self.pool.shutdown(wait=False, cancel_futures=True)
        for block in self.blocks.values():
            block[0].close()
            block[0].unlink()
        self.blocks.clear()


_BACKEND = None


def backend():
    """The worker processes (set JETAUTO_GRIP_THREADS=1 to use threads), made at the first call."""
    global _BACKEND
    if _BACKEND is None:
        _BACKEND = _Backend(processes=not os.environ.get('JETAUTO_GRIP_THREADS'))
        atexit.register(_BACKEND.close)
    return _BACKEND


# ---------------------------------------------------------------- A: objects (as the reference)

def find_objects(be, specs, depth, rgb, fx, cfg, frame, K):
    """Objects that stand out from their surroundings. If there are none, the most likely surfaces.

    Returns (objects, noise, grips): the grips of every object, found at once. `specs`: depth and rgb in the backend
    (shared memory)."""
    noise = depth_noise(depth)
    closest = float(np.percentile(depth[depth > 0][::16], 1)) if np.count_nonzero(depth) > 1600 else None
    labels = find_surfaces(depth, fx, cfg)
    sizes = np.bincount(labels.ravel())
    sizes[0] = 0
    order = [int(i) for i in np.argsort(sizes)[::-1][:150] if sizes[i] >= cfg.min_pixels]
    if not order:
        return [], noise, None
    specs = {**specs, **be.specs(labels=labels.astype(np.int32))}

    def make_futures(whats):
        return [be.submit(_w_make, specs, what, fx, noise, cfg, closest, frame) for what in whats]

    def make_objects(whats, results):
        return [SceneObject(mask=(labels == what if isinstance(what, int) else what), depth=z, mm_per_px=z / fx,
                            drop=drop, edges=shares, stands_out=stands_out)
                for what, (z, drop, shares, stands_out) in zip(whats, results)]

    # The largest surface (the floor, mostly) takes longest, and is hardly ever an object. So the color is already
    # being looked at for the others while it is checked, and if it is an object after all, that is done again.
    futures = make_futures(order)
    surfaces = make_objects(order[1:], [f.result() for f in futures[1:]])
    numbers = {id(o): n for o, n in zip(surfaces, order[1:])}
    pending = None
    if surfaces:
        found = [s for s in surfaces if s.stands_out][:cfg.max_objects]
        info = [(numbers[id(o)], o.depth, o.mm_per_px) for o in found]
        pending = [be.submit(_w_refine, specs, k, info, cfg) for k in range(len(found))]
    first = make_objects(order[:1], [futures[0].result()])
    surfaces = first + surfaces
    numbers[id(first[0])] = order[0]
    found = [s for s in surfaces if s.stands_out][:cfg.max_objects]
    if not found:  # C4
        found = sorted(surfaces, key=lambda s: -s.edges['drops'])[:3]
        return found, noise, None
    info = [(numbers[id(o)], o.depth, o.mm_per_px) for o in found]
    if pending is None or first[0].stands_out:
        pending = [be.submit(_w_refine, specs, k, info, cfg) for k in range(len(found))]
    masks = [f.result() for f in pending]

    # Join surfaces that were split by shadows (A4): color grew one into the other, and the depth fits
    extents, windows = [], []
    for a in found:
        cols, rows = np.flatnonzero(a.mask.any(0)), np.flatnonzero(a.mask.any(1))
        extents.append(a.mm_per_px * max(np.ptp(cols), np.ptp(rows)))
        windows.append((slice(rows[0], rows[-1] + 1), slice(cols[0], cols[-1] + 1)))
    group = list(range(len(found)))
    for i, a in enumerate(found):
        for j, b in enumerate(found):
            if i == j or group[i] == group[j]:
                continue
            if (masks[i][windows[j]][b.mask[windows[j]]].mean() > 0.6 and abs(a.depth - b.depth) < min(0.5 * extents[i], cfg.join_step)
                    and _same_color(a, b, rgb)):
                old, new = group[j], group[i]
                group = [new if g == old else g for g in group]
    joined = []
    for g in dict.fromkeys(group):
        members = [i for i, x in enumerate(group) if x == g]
        mask = np.any([masks[i] for i in members], axis=0)
        for i, other in enumerate(found):  # what belongs to another object stays there
            if i not in members:
                mask &= ~other.mask
        if np.count_nonzero(mask & (depth > 0)) >= cfg.min_pixels:
            joined.append(mask)
    # Every object is made and its grips found by one worker. If some do not stand out, their grips are dropped
    results = be.map(_w_object, *[(specs, mask, fx, noise, cfg, closest, frame, K, len(joined) == 1) for mask in joined])
    objects = []
    for mask, (z, drop, shares, stands_out, cog, length, cut_off, grips) in zip(joined, results):
        objects.append(SceneObject(mask=mask, depth=z, mm_per_px=z / fx, drop=drop, edges=shares,
                                   stands_out=stands_out, cog=cog, length=length, cut_off=cut_off))
    keep = [i for i, o in enumerate(objects) if o.stands_out] or list(range(len(objects)))
    grips = []
    for new, i in enumerate(keep):
        for grip in results[i][7]:
            grip.object_index = new
        grips.append(results[i][7])
    return [objects[i] for i in keep], noise, grips


# ---------------------------------------------------------------- B: grips

def _curve(values, points):
    return np.interp(values, [p[0] for p in points], [p[1] for p in points])


class _Views:
    """The surroundings of an object, rotated so that the fingers close along the rows, for several angles at once.

    `packed` [angle, row, column] holds depth * 2 + (1 if object), `filled` the depth filled in from the object (both
    whole mm, 16 bit: single channel images are turned much faster than several channels). The tables tell, for every pixel of the area that the object and the
    finger rows cover, the next / previous pixel of the object in its row and where the stretch of the object it
    belongs to starts / ends (columns relative to c0, +1, so that 0 means none).
    """

    def __init__(self, obj, packed_image, filled_image, angles, cfg):
        margin_mm = cfg.max_opening / 2 + cfg.finger_thickness + cfg.finger_width
        size_mm = obj.length + 2 * margin_mm
        self.mm = max(obj.mm_per_px, size_mm / 300)     # mm per pixel of the rotated images
        self.size = size = int(math.ceil(size_mm / self.mm)) | 1
        rows, cols = np.flatnonzero(obj.mask.any(1)), np.flatnonzero(obj.mask.any(0))
        center = np.array([(cols[0] + cols[-1]) / 2, (rows[0] + rows[-1]) / 2])
        s = self.mm / obj.mm_per_px
        self.angles = list(angles)
        n = len(self.angles)
        self.A, self.b = np.empty((n, 2, 2)), np.empty((n, 2))
        self.packed = np.empty((n, size, size), np.uint16)
        self.filled = np.empty((n, size, size), np.uint16)
        for k, angle in enumerate(self.angles):
            a = math.radians(angle)
            self.A[k] = [[math.cos(a) * s, -math.sin(a) * s], [math.sin(a) * s, math.cos(a) * s]]  # rotated -> image
            self.b[k] = center - self.A[k] @ np.array([size // 2, size // 2])
            M = np.hstack([self.A[k], self.b[k][:, None]])
            for image, out in ((packed_image, self.packed[k]), (filled_image, self.filled[k])):
                cv2.warpAffine(image, M, (size, size), dst=out, flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP,
                               borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        self.half = max(0, int(round(cfg.finger_width / 2 / self.mm)))

        # The rows and columns that the object covers in any of the angles: only the corners of its outline matter
        ys, xs = np.nonzero(obj.mask[rows[0]:rows[-1] + 1, cols[0]:cols[-1] + 1])
        hull = cv2.convexHull(np.stack([xs + cols[0], ys + rows[0]], 1).astype(np.int32)).reshape(-1, 2) \
            .astype(np.float64)
        inverse = np.linalg.inv(self.A)                                   # image -> rotated
        rotated = np.einsum('nij,pj->npi', inverse, hull) - np.einsum('nij,nj->ni', inverse, self.b)[:, None, :]
        low, high = np.floor(rotated.min((0, 1))).astype(int), np.ceil(rotated.max((0, 1))).astype(int)
        self.c0, self.c1 = max(0, low[0] - 1), min(size, high[0] + 2)
        self.r0, self.r1 = max(0, low[1] - 1 - self.half), min(size, high[1] + 2 + self.half)
        m = (self.packed[:, self.r0:self.r1, self.c0:self.c1] & 1).astype(bool)
        self.h, self.w = self.r1 - self.r0, self.c1 - self.c0
        self.first_of_run = m.copy()
        self.first_of_run[:, :, 1:] &= ~m[:, :, :-1]
        self.last_of_run = m.copy()
        self.last_of_run[:, :, :-1] &= ~m[:, :, 1:]
        # Every stretch of object in a row, sorted by (angle, row, column): searching in this finds the stretches
        # that touch a given interval of a row
        va, ra, self.run_start = np.nonzero(self.first_of_run)
        _, _, self.run_end = np.nonzero(self.last_of_run)
        self.key_start = self.key(va, ra, self.run_start)
        self.key_end = self.key(va, ra, self.run_end)
        self.rows_with_object = m.any(2)

    def key(self, v, r, c):
        """One number per pixel of the area, increasing with angle, then row, then column."""
        return (np.asarray(v, np.int64) * self.h + r) * (self.w + 2) + c

    def depth_and_object(self, v, r, c):
        """depth, is object: for the pixels (angle, row, column) of the rotated images (arrays of the same shape)."""
        packed = self.packed[v, r, c]
        return (packed >> 1).astype(np.float32), (packed & 1).astype(bool)

    def to_image(self, v, x, y):
        A, b = self.A[v], self.b[v]
        return A[:, 0, 0] * x + A[:, 0, 1] * y + b[:, 0], A[:, 1, 0] * x + A[:, 1, 1] * y + b[:, 1]


def _cog_score(obj, cx, cy, cfg):
    distance = np.hypot(cx - obj.cog[0], cy - obj.cog[1]) * obj.mm_per_px
    sigma = cfg.cog_sigma * max(obj.length / 2, 10.0)
    return np.exp(-0.5 * (distance / sigma) ** 2)


def _candidates(views, obj, cfg):
    """Every finger position worth looking at: (angle index, row, first column, last column) of a stretch of object."""
    step = max(1, int(round(max(2.0, obj.length / 25) / views.mm)))
    cog_rot = np.linalg.solve(views.A, (np.array(obj.cog) - views.b)[:, :, None])[:, :, 0]   # [angle, (x, y)]
    picked_v, picked_r = [], []
    for v in range(len(views.angles)):
        rows = np.flatnonzero(views.rows_with_object[v]) + views.r0
        if rows.size == 0:
            continue
        picked = set(rows[(rows.size % step) // 2::step].tolist())
        picked.add(int(rows[np.argmin(np.abs(rows - cog_rot[v, 1]))]))
        picked_v += [v] * len(picked)
        picked_r += sorted(picked)
    if not picked_v:
        return None
    pv, pr = np.array(picked_v), np.array(picked_r)
    p_first, c_first = np.nonzero(views.first_of_run[pv, pr - views.r0])
    p_last, c_last = np.nonzero(views.last_of_run[pv, pr - views.r0])
    return pv[p_first], pr[p_first], c_first + views.c0, c_last + views.c0     # both in the same order


def _measure(views, v, row, first, last, cfg):
    """The cheap rules for many finger positions at once: left / right end of the object over the width of a finger."""
    size, half = views.size, views.half
    top, bottom = np.maximum(0, row - half), np.minimum(size, row + half + 1)
    step = np.maximum(1, (bottom - top) // 12)
    grid = top[:, None] + step[:, None] * np.arange(int(np.max(-(-(bottom - top) // step))))
    rows = np.concatenate([grid, row[:, None]], 1)     # the sample rows, and the row itself, if not among them
    valid = np.concatenate([grid < bottom[:, None], ((row - top) % step != 0)[:, None]], 1)
    ri = rows - views.r0
    valid &= (ri >= 0) & (ri < views.h)
    ri = np.clip(ri, 0, views.h - 1)
    vv = v[:, None]
    # The stretches of object in these rows that touch [first, last]: from the first with its end at or after
    # `first`, to the last with its start at or before `last`
    lowest = np.searchsorted(views.key_end, views.key(vv, ri, (first - views.c0)[:, None]), side='left')
    highest = np.searchsorted(views.key_start, views.key(vv, ri, (last - views.c0)[:, None]), side='right') - 1
    touching = valid & (lowest <= highest) & (highest >= 0)
    lefts = views.run_start[np.clip(lowest, 0, len(views.run_start) - 1)] + views.c0
    rights = views.run_end[np.clip(highest, 0, len(views.run_end) - 1)] + views.c0
    left = np.where(touching, lefts, _BIG).min(1)
    right = np.where(touching, rights, -1).max(1)

    # How far the sides are turned away from facing the fingers (B2)
    n = touching.sum(1)
    r = np.where(touching, rows - (np.where(touching, rows, 0).sum(1) / np.maximum(n, 1))[:, None], 0.0)
    den = (r * r).sum(1)

    def edge_angle(cols):
        with np.errstate(divide='ignore', invalid='ignore'):
            slope = np.abs((r * cols).sum(1) / den)
        return np.where((n < 3) | (den == 0), 0.0, np.degrees(np.arctan(slope)))
    turned = np.maximum(edge_angle(lefts), edge_angle(rights))
    return left, right, turned, top, bottom


def _median_of_rows(values, count):
    """Upper median of the first `count` (finite) entries of every row; the others are inf and sorted to the end."""
    values = np.sort(values.reshape(len(values), -1), axis=1)
    return values[np.arange(len(values)), count // 2]


def _area(views, v, top, bottom, a, b):
    """depth, own, valid of the area rows top:bottom:2, columns a:b:2 (like a slice) of every finger position."""
    size = views.size
    a0, b0 = np.clip(a, 0, size), np.clip(b, 0, size)
    n_rows = int(np.max(-(-(bottom - top) // 2), initial=1))
    n_cols = int(np.max(-(-(b0 - a0) // 2), initial=1))
    rows = top[:, None] + 2 * np.arange(max(1, n_rows))
    cols = a0[:, None] + 2 * np.arange(max(1, n_cols))
    valid = (rows < bottom[:, None])[:, :, None] & (cols < b0[:, None])[:, None, :]
    vv, rr, cc = v[:, None, None], np.clip(rows, 0, size - 1)[:, :, None], np.clip(cols, 0, size - 1)[:, None, :]
    depth, own = views.depth_and_object(vv, rr, cc)
    return depth, own, valid


def _score(views, obj, v, row, first, last, left, right, turned, top, bottom, noise, cfg):
    """The expensive rules (B1 hold, B4 room) for the given finger positions, and the total of all."""
    mm, n = views.mm, len(v)
    width = (right - left + 1) * mm
    length = last - first + 1
    index = first[:, None] + np.arange(int(length.max()))
    inside = np.arange(int(length.max())) < length[:, None]
    values = np.where(inside, views.filled[v[:, None], row[:, None], np.clip(index, 0, views.size - 1)], np.inf)
    surface = _median_of_rows(values, length)

    # Drop on both sides (B1): how much farther away the surroundings of the fingers are
    gap = np.maximum(0.0, np.minimum(cfg.finger_clearance, (cfg.max_opening - width) / 2))
    far = np.rint((gap + cfg.finger_thickness) / mm).astype(int)
    drops = []
    for a, b in ((left - far, left), (right + 1, right + 1 + far)):
        depth, own, valid = _area(views, v, top, bottom, a, b)
        free = valid & ~own
        seen = free & (depth > 0)
        count, size = seen.sum((1, 2)), free.sum((1, 2))
        median = _median_of_rows(np.where(seen, depth - surface[:, None, None], np.inf), count)
        drops.append(np.where((count < 0.1 * np.maximum(1, size)) | (count == 0), np.nan, median))
    drops = np.stack(drops, 1)
    unmeasured = np.isnan(drops).any(1)

    # Room (B4): the completely open fingers go down, then move inwards
    middle = (left + right + 1) / 2
    outside = np.rint((np.maximum(cfg.max_opening, width) / 2 + cfg.finger_thickness) / mm).astype(int)
    finger_area = np.maximum(1, -(-(bottom - top) // 2) * max(1, int(cfg.finger_thickness / mm / 2)))
    blocked = []
    for k, (a, b) in enumerate(((middle.astype(int) - outside, left), (right + 1, middle.astype(int) + outside + 1))):
        depth, own, valid = _area(views, v, top, bottom, a, b)
        needed = np.where(np.isnan(drops[:, k]), 2 * noise,
                          np.maximum(2 * noise, np.minimum(0.5 * np.maximum(drops[:, k], 0), 5.0)))
        free = valid & ~own & (depth > 0) & (depth - surface[:, None, None] < needed[:, None, None])
        blocked.append(np.minimum(1.0, free.sum((1, 2)) / finger_area))
    blocked = np.maximum(*blocked)

    with np.errstate(invalid='ignore'):
        hold = np.where(np.isnan(drops), cfg.unknown_score,
                        _curve(np.where(drops > 2 * noise, drops, 0), cfg.hold_curve)).min(1)
    scores = dict(hold=hold, parallel=_curve(turned, cfg.parallel_curve), width=_curve(width, cfg.width_curve),
                  room=_curve(blocked, cfg.room_curve))
    cx, cy = views.to_image(v, (left + right) / 2, row)
    scores['cog'] = _cog_score(obj, cx, cy, cfg)
    core = np.ones(n)
    for name, s in scores.items():
        core *= np.maximum(0.001, s) ** (cfg.cog_weight if name == 'cog' else 1.0)
    scores['uncovered'] = np.full(n, float(_curve(obj.edges['rises'], cfg.on_top_curve)))
    with np.errstate(invalid='ignore'):
        impossible = (width > cfg.max_opening) | ((drops <= 2 * noise).any(1)) | (turned > cfg.max_turned)
        known = np.where(np.isnan(drops), np.inf, drops).min(1)
    broken = np.min([scores[k] for k in scores], axis=0) < cfg.broken_below
    rating = np.where(impossible, 2, np.where(broken | unmeasured | (not obj.stands_out), 1, 0))
    return dict(v=v, x=(left + right) / 2, y=row, cx=cx, cy=cy, width=width, depth=surface,
                drop=np.where(np.isinf(known), np.nan, known), drops=drops, turned=turned, scores=scores,
                core=core, total=core * scores['uncovered'], rating=rating, unmeasured=unmeasured)


def _search(views, obj, noise, cfg, best=0.0, at_least=25, limit=400):
    """Scores the most promising finger positions of all angles in `views`. Returns a dict of arrays or None.

    The first `at_least` are always scored, then those that could still come within 0.6 of the best score, and
    then more, as long as there are fewer than grips_per_object grips that differ from each other.
    """
    found = _candidates(views, obj, cfg)
    if found is None:
        return None
    v, row, first, last = found
    left, right, turned, top, bottom = _measure(views, v, row, first, last, cfg)
    # No later rule can raise the score above this
    cx, cy = views.to_image(v, (left + right) / 2, row)
    bound = _cog_score(obj, cx, cy, cfg) ** cfg.cog_weight \
        * np.maximum(0.01, _curve((right - left + 1) * views.mm, cfg.width_curve)) * _curve(turned, cfg.parallel_curve)
    order = np.argsort(-bound, kind='stable')
    limit = min(limit, len(order))

    def score(pick):
        return _score(views, obj, v[pick], row[pick], first[pick], last[pick], left[pick], right[pick],
                      turned[pick], top[pick], bottom[pick], noise, cfg)

    results, done = [score(order[:min(at_least, limit)])], min(at_least, limit)
    best = max(best, float(results[0]['core'].max()))
    while done < limit:
        # Something that is further down cannot be better than its bound. So it only matters if it could still come
        # within 0.6 of the best score, or beat the third of the grips that differ from each other
        so_far = _join_all(results)
        angles = np.array([views.angles[k] for k in so_far['v']], float)
        picks = _pick_different(so_far, angles, obj, cfg.grips_per_object)
        wanted = 0.6 * best
        if len(picks) < cfg.grips_per_object:
            wanted = -1.0
        else:
            wanted = min(wanted, float(so_far['total'][picks[-1]]))
        end = min(done + int(np.searchsorted(-bound[order[done:]], -wanted, side='right')), limit, done + 50)
        if end <= done:
            break
        results.append(score(order[done:end]))
        best = max(best, float(results[-1]['core'].max()))
        done = end
    return _join_all(results)


def _join_all(results):
    return {k: (np.concatenate([r[k] for r in results]) if k != 'scores' else
                {s: np.concatenate([r[k][s] for r in results]) for s in results[0]['scores']})
            for k in results[0]}


def _join(a, b):
    if a is None or b is None:
        return a or b
    return {k: (np.concatenate([a[k], b[k]]) if k != 'scores' else {s: np.concatenate([a[k][s], b[k][s]])
                                                                        for s in a['scores']}) for k in a}


def _pick_different(found, angles, obj, count):
    """Indices of the best grips that clearly differ in position (10 mm) or angle (30 degrees)."""
    order = sorted(range(len(found['total'])), key=lambda i: (found['rating'][i] == 2, -found['total'][i]))
    chosen = []
    for i in order:
        for c in chosen:
            turn = abs(angles[i] - angles[c])
            move = math.hypot(found['cx'][i] - found['cx'][c], found['cy'][i] - found['cy'][c]) * obj.mm_per_px
            if min(turn, 180 - turn) < 30 and move < 10:
                break
        else:
            chosen.append(i)
        if len(chosen) == count:
            break
    return chosen


def find_grips(obj, index, depth, K, noise, cfg, filled=None):
    """Best grips of one object, best first. Always at least one."""
    if filled is None:
        # The depth of the object, filled into the holes of the object: only looked at where the object is
        rows, cols = np.flatnonzero(obj.mask.any(1)), np.flatnonzero(obj.mask.any(0))
        box = (slice(rows[0], rows[-1] + 1), slice(cols[0], cols[-1] + 1))
        filled = np.zeros(depth.shape, np.float32)
        filled[box] = _nearest(obj.mask[box] & (depth[box] > 0), depth[box])[0]
    packed = depth.astype(np.uint16) * 2 + obj.mask
    filled = filled.astype(np.uint16)

    coarse = _Views(obj, packed, filled, range(0, 180, cfg.angle_step), cfg)
    found = _search(coarse, obj, noise, cfg)
    if found is None:
        return []
    angles = np.array([coarse.angles[v] for v in found['v']], float)
    chosen = _pick_different(found, angles, obj, cfg.grips_per_object)

    # The angles so far are coarse, look closer around the best ones
    fine = sorted({round(angles[i] + d) % 180 for n, i in enumerate(chosen)
                   for d in ((-7, -5, -3, 3, 5, 7) if n == 0 else (-5, 5))})
    fine_views = _Views(obj, packed, filled, fine, cfg)
    more = _search(fine_views, obj, noise, cfg, best=float(found['core'].max()))
    if more is not None:
        more['v'] = more['v'] + len(coarse.angles)
        found = _join(found, more)
        angles = np.concatenate([angles, [fine_views.angles[v - len(coarse.angles)] for v in more['v']]])
    picks = _pick_different(found, angles, obj, cfg.grips_per_object)
    return [_make_grip(found, i, float(angles[i] % 180), obj, index, K, noise, cfg) for i in picks]


def _make_grip(found, i, angle, obj, index, K, noise, cfg):
    s = {k: float(v[i]) for k, v in found['scores'].items()}
    width, turned, drops = float(found['width'][i]), float(found['turned'][i]), found['drops'][i]
    problems = []
    if width > cfg.max_opening:
        problems.append(f'{width:.0f} mm wide, gripper opens to {cfg.max_opening:.0f} mm')
    elif s['width'] < cfg.broken_below or width > cfg.width_curve[-2][0]:
        problems.append(f'width of {width:.1f} mm is not ideal')
    if any(not math.isnan(d) and d <= 2 * noise for d in drops):
        problems.append('no edge to hold on to on at least one side')
    elif s['hold'] < cfg.broken_below:
        problems.append(f'only {np.nanmin(drops):.1f} mm to hold on to')
    if turned > cfg.max_turned:
        problems.append(f'sides are turned by {turned:.0f} degrees, fingers slide off')
    elif s['parallel'] < cfg.broken_below:
        problems.append(f'sides are turned by {turned:.0f} degrees')
    if s['room'] < cfg.broken_below:
        problems.append('something is in the way of a finger')
    if bool(found['unmeasured'][i]):
        problems.append('surroundings could not be measured')
    if s['cog'] < cfg.broken_below:
        problems.append('far from the center of gravity')
    if s['uncovered'] < cfg.broken_below:
        problems.append('something higher lies on or against the object')
    if obj.cut_off:
        problems.append('object is cut off by the image edge, center of gravity is uncertain')
    if not obj.stands_out:
        problems.append('does not stand out from its surroundings')
    z, cx, cy = float(found['depth'][i]), float(found['cx'][i]), float(found['cy'][i])
    point = tuple(unproject(cx, cy, z, K).tolist())
    rating = (GOOD, DOUBTFUL, NOT_GRIPPABLE)[int(found['rating'][i])]
    drop = float(found['drop'][i])
    return Grip(index, (cx, cy), angle, width, z, drop, point, float(found['total'][i]), s,
                rating, problems)


# ---------------------------------------------------------------- C: everything together

def _rank(grip):
    return (grip.rating == NOT_GRIPPABLE, -grip.score)   # impossible grips always come last


def suggest_grips(rgb, depth, K, config=None):
    """rgb: BGR uint8, depth: mm (0 = no reading), aligned to rgb, K: 3x3 camera matrix."""
    be = backend()
    with be.lock:
        try:
            return _suggest(be, rgb, depth, K, config)
        except BrokenProcessPool:
            # Something killed a worker: go on with threads, they are slower but cannot die
            global _BACKEND
            be.close()
            _BACKEND = _Backend(processes=False)
            return _suggest(_BACKEND, rgb, depth, K, config)


def _suggest(be, rgb, depth, K, config):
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
    specs = be.specs(depth=depth, rgb=np.ascontiguousarray(rgb))
    objects, noise, found = find_objects(be, specs, depth, rgb, K[0, 0], cfg, (x0, y0, x1, y1), K)
    if found is None:          # nothing stands out (C4): the best of the most likely surfaces
        results = be.map(_w_grips, *[(specs, obj, i, K, noise, cfg) for i, obj in enumerate(objects)])
        found = []
        for obj, (cog, length, cut_off, grips) in zip(objects, results):
            obj.cog, obj.length, obj.cut_off = cog, length, cut_off
            found.append(grips)
    grips = [g for of_one in found for g in of_one]
    for grip in grips:
        grip.slope = top_slope(depth, K, grip, objects[grip.object_index].mask)
    return GripResult(objects, sorted(grips, key=_rank))


def main(folder):
    rgb, depth, K = load_scene(folder)
    backend().warm_up()               # starts the worker processes
    suggest_grips(rgb, depth, K)      # the first call is slower
    started = time.perf_counter()
    result = suggest_grips(rgb, depth, K)
    print(f'{len(result.objects)} object(s), {len(result.grips)} grip(s) in {time.perf_counter() - started:.3f} s')
    for n, g in enumerate(result.grips, 1):
        print(f'{n:2d}. object {g.object_index}: {g.rating}, score {g.score:.2f}, pixel ({g.center[0]:.0f}, '
              f'{g.center[1]:.0f}), angle {g.angle:.0f} deg, width {g.width:.1f} mm'
              + (f'\n    {"; ".join(g.problems)}' if g.problems else ''))
    path = os.path.join(folder, 'grips_fast.png')
    cv2.imwrite(path, draw_grips(rgb, result))
    print(f'saved {path}')


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit('usage: python -m jetauto_panel.grip.suggestion_fast <folder with rgb.png, depth.png, camera_info.json>')
    main(sys.argv[1])
