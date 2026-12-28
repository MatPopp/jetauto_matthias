#!/usr/bin/env python3
# encoding: utf-8
"""Remembers what was found where: many sightings of one thing become one entry. (No ROS and no robot motion in here.)

    memory = Memory()
    memory.update(finds, view, pose)       # finds of one image, its View, the robot's x, y (m) and yaw (rad) back then
    memory.noted()                         # entries that are certain enough for the map

Positions in metres in the frame of the pose (map or odom). See feature_definitions/search_mode.md, step 2.

The robot's position is a few cm off, so the same thing is seen at slightly different places. That moves everything in
an image in the same way: if three or more things fit known ones after one common shift, the pose is corrected by it.
Within one image, two finds are always two things: finds and entries are paired one to one, the best fitting first.
"""
import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from jetauto_panel.search.finder import CONTAINER, OBJECT, RAISED, RAISED_PER_MM, junk

SEEN = 3                     # sightings until a thing is noted
EMPTY = 5                    # times its place has to be seen empty in a row until it is forgotten
OFF, OFF_PER_M = 0.06, 0.06  # m, the same thing may be seen this far away from its place, more at a distance
CLEAR = {OBJECT: 1.3, CONTAINER: 1.8}        # m, from further away a missing thing says nothing
NEAR, LOWEST = 0.25, 5.0     # m from the robot's middle; mm: what is lower there is a floor joint, a stain or held in the gripper
HIDDEN = 60.0                # mm, something is this much in front of the place
FLOOR = 15.0                 # mm above the floor: still floor
SIDES = 8                    # directions from which a container is looked at, the best view of each counts
SAMPLES = 25
KNOWN = 'known'              # in place of a direction: from an earlier search
SHIFT, TURN = 0.25, math.radians(6)          # m, rad: the pose is corrected by this much at most
FITS = 0.045                 # m, after the correction things are this near to their place


def to_map(points_mm, pose):
    """Points (n, 2) in base_link, mm -> m in the frame of the pose."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    p = np.asarray(points_mm, float).reshape(-1, 2) / 1000.0
    return p @ np.array([[c, s], [-s, c]]) + [x, y]


def to_base(points, pose):
    """The other way round."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (np.asarray(points, float).reshape(-1, 2) - [x, y]) @ np.array([[c, -s], [s, c]]) * 1000.0


def overlap(a, b):
    """Common area of two convex outlines, as a share of the smaller one."""
    a, b = np.asarray(a, np.float32), np.asarray(b, np.float32)
    smaller = min(cv2.contourArea(a), cv2.contourArea(b))
    return cv2.intersectConvexConvex(a, b)[0] / smaller if smaller > 1e-6 else 0.0


@dataclass
class Sighting:
    kind: str
    center: np.ndarray                   # m
    outline: np.ndarray                  # m, (n, 2), convex
    size: tuple                          # m, long and narrow side
    height: float                        # m
    distance: float                      # m, from the robot
    side: float                          # rad, direction from the thing to the robot
    whole: bool                          # not cut off at the edge of the image


@dataclass
class Entry:
    id: int
    kind: str
    center: np.ndarray
    outline: np.ndarray
    size: tuple
    height: float
    seen: int = 0
    empty: int = 0
    views: dict = field(default_factory=dict)          # direction -> best Sighting from there
    recent: list = field(default_factory=list)         # the last whole sightings

    def add(self, s):
        self.seen += 1
        self.empty = 0
        if not s.whole:
            return
        self.recent = (self.recent + [s])[-15:]
        direction = int(round(s.side / (2 * math.pi / SIDES))) % SIDES
        old = self.views.get(direction)
        if old is None or s.distance < 1.2 * old.distance:
            self.views[direction] = s
        if len(self.views) > 3:
            self.views.pop(KNOWN, None)              # seen well enough again
        # Near sightings are more exact
        weights = np.array([1 / max(0.3, r.distance) ** 2 for r in self.recent])
        self.height = float(np.median([r.height for r in self.recent]))
        self.size = tuple(float(np.median([r.size[i] for r in self.recent])) for i in (0, 1))
        self.center = np.average([r.center for r in self.recent], axis=0, weights=weights)
        if self.kind == CONTAINER:
            # One view shows the front and a part of the inside: the outline grows with views from other sides
            points = np.vstack([v.outline for v in self.views.values()])
            self.outline = cv2.convexHull(points.astype(np.float32))[:, 0].astype(float)
            corner = cv2.minAreaRect(self.outline.astype(np.float32))
            self.center, self.size = np.array(corner[0], float), (max(corner[1]), min(corner[1]))
        else:
            best = min(self.recent, key=lambda r: r.distance)
            self.outline = best.outline + (self.center - best.center)

    def absorb(self, other):
        """The other entry turned out to be the same thing."""
        self.seen += other.seen
        self.recent = (other.recent + self.recent)[-15:]
        for direction, view in other.views.items():
            if direction not in self.views or view.distance < self.views[direction].distance:
                self.views[direction] = view


class Memory:
    def __init__(self):
        self.entries, self.next_id = [], 1

    def load(self, objects, next_id=1):
        """Goes on with what is known: objects as search_node.py sends them. New entries get ids from next_id on."""
        self.entries, self.next_id = [], max([next_id] + [int(o['id']) + 1 for o in objects])
        for o in objects:
            if junk(1000 * max(o['size']), 1000 * o['height']):       # from an older map
                continue
            s = Sighting(o['kind'], np.array([o['x'], o['y']], float), np.array(o['outline'], float), tuple(o['size']),
                         o['height'], 1.0, 0.0, True)
            self.entries.append(Entry(int(o['id']), s.kind, s.center, s.outline, s.size, s.height, seen=SEEN,
                                      views={KNOWN: s}, recent=[s] * SEEN))      # one bad view must not change it

    def clear(self):
        """A new map: the old positions mean nothing in it."""
        self.entries = []

    def noted(self):
        return [e for e in self.entries if e.seen >= SEEN and e.recent]

    def update(self, finds, view, pose):
        see = lambda: [s for s in (self._sighting(f, pose) for f in finds if f.kind) if s]
        sightings = see()
        better = self._corrected(sightings, pose)
        if better is not None:
            pose = better
            sightings = see()
        pairs = self._pair(sightings)
        for i, entry in pairs.items():
            entry.add(sightings[i])
        for i, s in enumerate(sightings):
            if i not in pairs and s.whole and not self._inside_container(s):
                entry = Entry(self.next_id, s.kind, s.center, s.outline, s.size, s.height)
                entry.add(s)
                self.next_id += 1
                self.entries.append(entry)
                pairs[i] = entry
        matched = {id(e) for e in pairs.values()}
        something = np.zeros(view.depth.shape, bool)
        # The network also outlines the floor, a carpet or a whole room: that does not fill the place of a thing
        with np.errstate(invalid='ignore'):
            floor = view.valid & (view.height < np.maximum(RAISED, RAISED_PER_MM * view.distance))
        for f in finds:
            if f.kind and not self._flat_and_near(f):
                something |= f.mask
            elif f.kind or f.why in ('closed', 'unclear'):
                something |= f.mask & ~floor
        for entry in self.entries:
            if id(entry) not in matched and self._place_is_empty(entry, view, pose, something):
                entry.empty += 1
        self.entries = [e for e in self.entries if e.empty < (EMPTY if e.seen >= SEEN else 2)]
        self._join(matched)

    @staticmethod
    def _flat_and_near(find):
        return find.distance < NEAR * 1000 and find.height < LOWEST

    @classmethod
    def _sighting(cls, find, pose):
        if cls._flat_and_near(find) or len(find.outline) < 3:
            return None
        center, outline = to_map([find.center], pose)[0], to_map(find.outline, pose)
        side = math.atan2(pose[1] - center[1], pose[0] - center[0])
        return Sighting(find.kind, center, outline, (find.size[0] / 1000, find.size[1] / 1000), find.height / 1000,
                        find.distance / 1000, side, not find.cut_off)

    def _corrected(self, sightings, pose):
        """The pose for which most sightings fit the entries, None if there are too few to tell."""
        seen = [s for s in sightings if s.whole]
        known = self.noted()
        if len(seen) < 3 or len(known) < 3:
            return None
        a, b = np.array([s.center for s in seen]), np.array([e.center for e in known])
        alike = np.array([[s.kind == e.kind and abs(s.size[0] - e.size[0]) < 0.04 + 0.4 * max(s.size[0], e.size[0])
                           for e in known] for s in seen])
        best = None
        for i, j in zip(*np.nonzero(alike)):
            shift = b[j] - a[i]
            if np.hypot(*shift) > SHIFT:
                continue
            apart = np.where(alike, np.linalg.norm(a[:, None] + shift - b[None], axis=2), np.inf)
            partner = apart.argmin(1)
            fits = np.flatnonzero(apart.min(1) < 1.5 * FITS)
            fits = fits[np.unique(partner[fits], return_index=True)[1]]
            rank = (len(fits), -float(np.hypot(*shift)) - float(apart[fits, partner[fits]].sum()))
            if best is None or rank > best[0]:
                best = rank, fits, partner[fits]
        if best is None or len(best[1]) < 3:
            return None
        a, b = a[best[1]], b[best[2]]
        # Turn and shift that bring a onto b
        ma, mb = a.mean(0), b.mean(0)
        da, db = a - ma, b - mb
        turn = math.atan2((da[:, 0] * db[:, 1] - da[:, 1] * db[:, 0]).sum(), (da * db).sum())
        turn = turn if abs(turn) < TURN else 0.0
        c, s = math.cos(turn), math.sin(turn)
        rotate = np.array([[c, s], [-s, c]])
        if np.linalg.norm(da @ rotate - db, axis=1).mean() > FITS:
            return None
        x, y = (np.array(pose[:2]) - ma) @ rotate + mb
        if math.hypot(x - pose[0], y - pose[1]) > SHIFT + 0.1:
            return None
        return float(x), float(y), pose[2] + turn

    def _pair(self, sightings):
        """{index of the sighting: entry}, the best fitting pairs first, each at most once."""
        options = []
        for i, s in enumerate(sightings):
            for entry in self.entries:
                if entry.kind != s.kind:
                    continue
                apart = float(np.hypot(*(s.center - entry.center)))
                allowed = OFF + OFF_PER_M * s.distance
                if s.kind == CONTAINER:
                    # Its middle depends on how much of it is seen, two containers cannot stand in each other
                    common = overlap(s.outline, entry.outline)
                    if common > 0.3 or apart < allowed:
                        options.append((apart - 0.5 * common, i, entry))
                elif apart < allowed:
                    options.append((apart + 0.3 * abs(s.size[0] - entry.size[0]), i, entry))
        pairs, used = {}, set()
        for _, i, entry in sorted(options, key=lambda o: o[0]):
            if i not in pairs and id(entry) not in used:
                pairs[i] = entry
                used.add(id(entry))
        return pairs

    def _inside_container(self, s):
        """What lies in a container has been put away."""
        return s.kind == OBJECT and any(
            cv2.pointPolygonTest(e.outline.astype(np.float32).reshape(-1, 1, 2), tuple(map(float, s.center)), True) > 0.03
            for e in self.noted() if e.kind == CONTAINER)

    @staticmethod
    def _place_is_empty(entry, view, pose, something):
        """True if the floor is seen where the thing was: in the image, near enough and with nothing in front of it."""
        center = to_base([entry.center], pose)[0]
        if np.hypot(*center) / 1000 > CLEAR[entry.kind]:
            return False
        middle = entry.outline.mean(0)
        points = np.vstack([entry.center, entry.outline * 0.7 + middle * 0.3, entry.outline * 0.35 + middle * 0.65])
        points = to_base(points[:SAMPLES], pose)
        columns, rows, expected = view.pixels_of(points)
        x0, y0, x1, y1 = view.frame
        inside = (columns > x0 + 3) & (columns < x1 - 3) & (rows > y0 + 3) & (rows < y1 - 3)
        if inside.mean() < 0.9:
            return False
        rows, columns, expected = rows[inside], columns[inside], expected[inside]
        if something[rows, columns].mean() > 0.2:                 # a find that does not fit, but not nothing
            return False
        valid = view.valid[rows, columns]
        if valid.mean() < 0.6:
            return False
        rows, columns, expected = rows[valid], columns[valid], expected[valid]
        hidden = view.depth[rows, columns] < expected - HIDDEN
        level = np.abs(view.height[rows, columns]) < FLOOR
        return bool(hidden.mean() < 0.1 and level.mean() > 0.8)

    def _join(self, matched):
        """Two entries that have moved into each other are one, unless both were seen in this image."""
        for a in list(self.entries):
            for b in list(self.entries):
                if a.id >= b.id or a.kind != b.kind or a not in self.entries or b not in self.entries or \
                        (id(a) in matched and id(b) in matched):
                    continue
                apart = float(np.hypot(*(a.center - b.center)))
                if overlap(a.outline, b.outline) > 0.5 and (a.kind == CONTAINER or apart < OFF):
                    a.absorb(b)
                    self.entries = [e for e in self.entries if e is not b]
