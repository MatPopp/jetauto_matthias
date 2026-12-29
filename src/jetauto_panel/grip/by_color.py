#!/usr/bin/env python3
# encoding: utf-8
"""Things that the depth camera hardly sees, found by their color: dark pens, shiny metal. Adds them to what grip/suggestion.py has found.

    result = by_color.add(result, rgb, depth, K)

A patch is a thing if its color is clearly another one than that of the floor around it, and the depth image shows no flat floor there: at least
half of its readings are missing, or they lie higher. A colored pattern on the floor has valid, flat readings. Its height is not known, so it is taken
as HEIGHT. On the way down the gripper then feels for the floor (grip/grip_widget.py).

On 2026-12-30 a blue pen was plainly visible in three images and taken for nothing: 93 - 97 % of its readings were missing.
"""

import cv2
import numpy as np

from jetauto_panel.grip import suggestion as sg

COLORED = 25.0           # difference in a and b (Lab), not in brightness. As in search/finder.py: shadows and wood grain up to 23
MISSING = 0.5            # share of its readings
RAISED = 2.5             # mm above the floor around it: not a flat one
HEIGHT = 8.0             # mm, how high such a thing is taken to be
AROUND = 160             # pixels, over which the usual color of the floor is taken
RING = 25                # pixels around it, there the floor is measured
SHORTEST, NARROWEST = 20.0, 4.0              # mm
SWALLOWED = 0.5          # what was found by height is a part of it if it is smaller than that share of it and lies in it


def difference(rgb):
    """Per pixel: how much its color differs from that of the floor around it."""
    lab = cv2.cvtColor(cv2.GaussianBlur(rgb, (3, 3), 0), cv2.COLOR_BGR2LAB)
    h, w = lab.shape[:2]
    small = cv2.resize(lab, (w // 4, h // 4), interpolation=cv2.INTER_AREA)
    size = AROUND // 4 | 1
    usual = [cv2.resize(cv2.medianBlur(small[..., i], size), (w, h)).astype(np.float32) for i in (1, 2)]
    return np.hypot(lab[..., 1] - usual[0], lab[..., 2] - usual[1])


def floor_around(patch, depth):
    """Depth of the floor in every pixel, from the ring around the patch. None if it is not seen there."""
    kernel = lambda n: np.ones((2 * n + 1, 2 * n + 1), np.uint8)
    grown = patch.astype(np.uint8)
    v, u = np.nonzero((cv2.dilate(grown, kernel(RING)) > 0) & (cv2.dilate(grown, kernel(4)) == 0) & (depth > 0))
    if len(v) < 200:
        return None
    A, inverse = np.stack([u, v, np.ones(len(u))], 1) / 1000.0, 1.0 / depth[v, u]         # a plane is linear in 1/z
    good = np.ones(len(v), bool)
    for _ in range(4):
        solution = np.linalg.lstsq(A[good], inverse[good], rcond=None)[0]
        off = np.abs(1.0 / (A @ solution) - depth[v, u])
        good = off <= max(1.0, 2 * float(np.median(off)))
    rows, cols = np.mgrid[:depth.shape[0], :depth.shape[1]] / 1000.0
    return 1.0 / (cols * solution[0] + rows * solution[1] + solution[2] / 1000.0)


def patches(rgb, depth, fx):
    """[(mask, depth of the floor)] of the things seen by their color. depth: only inside its frame, see suggestion.depth_frame()."""
    x0, y0, x1, y1 = sg.depth_frame(depth)
    colored = np.zeros(depth.shape, np.uint8)
    colored[y0:y1 + 1, x0:x1 + 1] = (difference(rgb) > COLORED)[y0:y1 + 1, x0:x1 + 1]
    colored = cv2.morphologyEx(cv2.morphologyEx(colored, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)), cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(colored)
    found = []
    for i in range(1, count):
        mm = float(np.median(depth[depth > 0])) / fx
        if stats[i][cv2.CC_STAT_AREA] * mm * mm < SHORTEST * NARROWEST or max(stats[i][2:4]) * mm < SHORTEST / 1.5:
            continue
        mask = labels == i
        sides = np.multiply(cv2.minAreaRect(np.argwhere(mask).astype(np.float32))[1], mm)
        if max(sides) < SHORTEST or min(sides) < NARROWEST or np.count_nonzero(mask) > sg.GripConfig.largest * mask.size:
            continue
        seen = mask & (depth > 0)
        floor = floor_around(mask, depth)
        if floor is None:
            continue
        if np.count_nonzero(seen) > (1 - MISSING) * np.count_nonzero(mask) and float(np.median((floor - depth)[seen])) < RAISED:
            continue                                                         # a pattern on the floor
        found.append((mask, floor))
    return found


def add(result, rgb, depth, K, config=None):
    """The result of suggest_grips(), and the things that it has missed. What it has found stays as it is."""
    cfg, K, depth = config or sg.GripConfig(), np.asarray(K, float).reshape(3, 3), depth.astype(np.float32)
    x0, y0, x1, y1 = sg.depth_frame(depth)
    framed = np.zeros_like(depth)
    framed[y0:y1 + 1, x0:x1 + 1] = depth[y0:y1 + 1, x0:x1 + 1]
    if not framed.any():
        return result
    objects, grips = list(result.objects), list(result.grips)
    known = [i for i, o in enumerate(objects) if not sg.is_large(o.mask, cfg)]
    for mask, floor in patches(rgb, framed, K[0, 0]):
        inside = [i for i in known if np.count_nonzero(objects[i].mask & mask) > 0.5 * np.count_nonzero(objects[i].mask)]
        if any(np.any(objects[i].mask & mask) for i in known if i not in inside) or \
                sum(np.count_nonzero(objects[i].mask) for i in inside) > SWALLOWED * np.count_nonzero(mask):
            continue
        thing = np.where(mask, floor - HEIGHT, np.where(framed > 0, framed, floor)).astype(np.float32)
        noise = sg.depth_noise(framed)
        obj = sg._make_object(mask, thing, K[0, 0], noise, cfg)
        sg.center_of_gravity(obj, thing, cfg)
        obj.cut_off = obj.cut_off or bool(mask[y1 - 2:].any() or mask[:y0 + 3].any() or mask[:, :x0 + 3].any() or mask[:, x1 - 2:].any())
        own = _find_grips(obj, len(objects), thing, K, noise, cfg)
        for grip in own:
            grip.slope, grip.by_color = 0.0, True
        grips = [g for g in grips if g.object_index not in inside] + own
        objects.append(obj)
    return sg.GripResult(objects, sorted(grips, key=sg._rank))


def _find_grips(obj, index, depth, K, noise, cfg):
    from jetauto_panel.grip import suggestion_fast
    return suggestion_fast.find_grips(obj, index, depth, K, noise, cfg)


def hidden(depth, pixel, mm_per_px, radius=30.0):
    """Are so many readings missing around this pixel that nobody can say if something lies there?"""
    rows, cols = np.ogrid[:depth.shape[0], :depth.shape[1]]
    near = np.hypot(cols - pixel[0], rows - pixel[1]) * mm_per_px < radius
    return bool(near.any()) and np.count_nonzero(depth[near] == 0) >= MISSING * np.count_nonzero(near)
