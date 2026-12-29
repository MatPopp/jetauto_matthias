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

from jetauto_panel.search import lidar_box
from jetauto_panel.search.finder import CONTAINER, LOWEST, LOWEST_BOX, OBJECT, RAISED, RAISED_PER_MM, TOO_HIGH, junk, \
    partly_covered

SEEN = 3                     # sightings until a thing is noted
EMPTY = 5                    # times its place has to be seen empty in a row until it is forgotten
OFF, OFF_PER_M = 0.06, 0.06  # m, the same thing may be seen this far away from its place, more at a distance
CLEAR = {OBJECT: 1.3, CONTAINER: 1.8}        # m, from further away a missing thing says nothing
NEAR = 0.25                  # m from the robot's middle: there it does not even count as something
HIDDEN = 60.0                # mm, something is this much in front of the place
FLOOR = 15.0                 # mm above the floor: still floor
BARE = 0.5                   # share of the place of a container that shows floor: it is not there,
STANDS, BESIDE = 0.6, 0.06   # unless so many pixels, as a share of its place, show something there, m from other containers
SIDES = 8                    # directions from which a container is looked at,
SAME_DIRECTION, VIEWS = 9, 60          # so many views are kept of each, and of all
AGREE, MOVED = 5, 0.08       # the newest views count alone, m: against older ones that show an edge so far beside
CLOSE = 0.33                 # m from its edge: from nearer the camera sees only a part of a container, over its rim
PART = 0.4                   # share of the area of the mark: a view that is cut off and smaller shows only a part, too
EXCEEDS = 0.06           # m a view that is cut off may be larger than the box, else it shows two in one
INTO, FURTHER = 0.1, 0.02          # share of a container that lies in another one: at most, and not further in with one view
GROWS, ALIKE = 0.10, 0.06    # m a mark becomes larger at once: only if the next image shows it, too, and so large
FOLLOWS = 1.5            # m around a box: the things there move with it if the lidar sees it somewhere else, since the map has moved then
PLACE = 15                # so many of the newest views tell where a box is
TOGETHER = 0.03          # m, two boxes have to move alike for that
BOX = 0.85                   # share of the smallest rectangle around it that a rectangular container fills, a round one 0.79
SAMPLES = 25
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
    a, b = (cv2.convexHull(np.asarray(o, np.float32).reshape(-1, 2))[:, 0].astype(float) for o in (a, b))
    smaller = min(area(a), area(b))
    return area(common_part(a, b)) / smaller if smaller > 1e-6 else 0.0


def area(outline):
    x, y = np.asarray(outline, float).reshape(-1, 2).T
    return abs(float(x @ np.roll(y, -1) - y @ np.roll(x, -1))) / 2


def common_part(a, b):
    """Of two convex outlines. cv2.intersectConvexConvex found none for 800 of the 1341 pairs in the recording of 2026-12-29."""
    middle = b.mean(0)
    for start, end in zip(b, np.roll(b, -1, axis=0)):
        normal = np.array([start[1] - end[1], end[0] - start[0]])
        if normal @ (middle - start) < 0:
            normal = -normal
        inside, kept = (a - start) @ normal, []
        for i in range(len(a)):                              # what is on the inner side of this edge
            j = (i + 1) % len(a)
            if inside[i] >= 0:
                kept.append(a[i])
            if (inside[i] < 0) != (inside[j] < 0):
                kept.append(a[i] + (a[j] - a[i]) * inside[i] / (inside[i] - inside[j]))
        if len(kept) < 3:
            return np.zeros((0, 2))
        a = np.array(kept)
    return a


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
    cut: tuple = ()                      # else where: 'left', 'right', 'far', 'near'
    known: bool = False                  # not seen now, but from an earlier search
    real: bool = True                    # not the floor itself
    close: bool = False                  # its height was measured well
    to_edge: float = math.inf            # m from the robot to the nearest point of its outline

    def __post_init__(self):
        (_, _), (a, b), turned = cv2.minAreaRect(np.asarray(self.outline, np.float32))
        self.turned = math.radians(turned)                   # of its sides
        self.box = len(self.outline) > 2 and cv2.contourArea(np.asarray(self.outline, np.float32)) > BOX * a * b
        self.direction = int(round(self.side / (2 * math.pi / SIDES))) % SIDES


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
    views: list = field(default_factory=list)          # of a container: sightings from all directions, the newest last
    recent: list = field(default_factory=list)         # the last whole sightings
    sizes: list = field(default_factory=list)          # of a box: the views for its size, wherever it was seen
    larger: tuple = None                               # size that one image alone has shown
    last: int = 0                                      # number of the image in which it was seen last

    def is_real(self):
        """Not a stain or gloss: most views say so, the close ones alone if there are enough."""
        views = [r for r in self.recent if r.close]
        views = views if len(views) >= SEEN else self.recent
        return 2 * sum(r.real for r in views) > len(views)

    def add(self, s):
        self.seen += 1
        self.empty = 0
        if self.kind == CONTAINER and self.views and (self.shows_a_part(s) or self.shows_two(s)):
            return
        if self.kind == CONTAINER and (s.whole or s.cut):
            self.look_at_edges(s)
        if not s.whole:
            return
        self.recent = (self.recent + [s])[-15:]
        self.height = float(np.median([r.height for r in self.recent]))
        if self.kind == CONTAINER:
            return
        # Near sightings are more exact
        weights = np.array([1 / max(0.3, r.distance) ** 2 for r in self.recent])
        self.size = tuple(float(np.median([r.size[i] for r in self.recent])) for i in (0, 1))
        self.center = np.average([r.center for r in self.recent], axis=0, weights=weights)
        best = min(self.recent, key=lambda r: r.distance)
        self.outline = best.outline + (self.center - best.center)

    def is_box(self):
        return len(self.outline) > 2 and area(self.outline) > BOX * float(np.prod(np.ptp(self.outline @ self.axes().T, axis=0)))

    def absorb(self, other):
        """The other entry turned out to be the same thing."""
        self.seen += other.seen
        self.recent = (other.recent + self.recent)[-15:]
        views = other.views
        if self.views and views:                             # not those that show it elsewhere
            axes = self.axes()
            now, sure = edges(self.views, axes)
            views = [v for v in views if not differs(v, now, sure, axes)]
        self.views = (views + self.views)[-VIEWS:]
        self.sizes = (other.sizes + self.sizes)[-VIEWS:]

    def shift(self, way):
        """The map has moved, or the thing: with all that is known about where it is."""
        for s in {id(s): s for s in [*self.views, *self.recent]}.values():
            s.center, s.outline = s.center + way, s.outline + way
        self.center, self.outline = self.center + way, self.outline + way

    # ------- the outline of a container

    def shows_a_part(self, s):
        """Seen in use on 2026-12-29: while the robot stood at the rim, a strip of 46 x 12 cm became the mark of a box of 50 x 33."""
        if s.cut and not s.box and self.sizes:               # a corner of a box, cut off at a slant
            return True
        return s.to_edge < CLOSE or bool(s.cut) and area(s.outline) < PART * area(self.outline)

    def shows_two(self, s):
        """Over the edge of one box the other one was seen, both in one outline, while the robot stood there for 5 s. The mark of the box behind
        moved 28 cm, onto the box in front (2026-12-30, 102.7 s)."""
        return bool(s.cut and self.sizes) and s.box and bool((np.subtract(s.size, self.size) > EXCEEDS).any())

    def state(self):
        return self.outline, self.center, self.size, self.views, self.larger, self.sizes

    def look_at_edges(self, s):
        """Every edge is where most of the views that show it have it. A view may be cut off at the edge of the image, and one from a
        wrong position of the robot, or of where the container stood before, must not make it larger."""
        before = self.views, self.outline, self.center, self.size
        self.views = [*self.views, s]
        newest = [v for v in self.views if not v.known][-AGREE:]
        axes = self.axes()
        if len(newest) == AGREE:                             # it was moved, or another one stands there now
            now, seen = edges(newest, axes)
            self.views = [v for v in self.views if any(v is n for n in newest) or not differs(v, now, seen, axes)]
        same = [v for v in self.views if v.direction == s.direction]
        if len(same) > SAME_DIRECTION:                       # the robot often stands still: the other directions must not get lost
            worst = max(same[:-AGREE], key=lambda v: (v.distance, bool(v.cut)))
            self.views = [v for v in self.views if v is not worst]
        axes = self.axes()
        (low, high), _ = edges(self.views, axes)
        if s.box and (s.whole or s.known):
            self.sizes = [*self.sizes, s][-VIEWS:]
            new = [v for v in self.sizes if not v.known][-AGREE:]
            size = usual_size(self.sizes, axes)
            if len(new) == AGREE and size is not None and all((np.abs(np.ptp(v.outline @ axes.T, axis=0) - size) > MOVED).any() for v in new):
                self.sizes = new                             # another box
        size = usual_size(self.sizes, axes) if 2 * sum(r.box for r in self.recent) >= len(self.recent) else None
        if size is not None:
            low, high = place_of_size(self.views, axes, size)
        best = min(self.views, key=lambda v: (v.known, not v.box, 'left' in v.cut or 'right' in v.cut, v.distance))
        if best.box or size is not None:
            outline = np.array([low, (high[0], low[1]), high, (low[0], high[1])])
        else:
            outline = best.outline @ axes.T
            a, b = outline.min(0), outline.max(0)
            outline = low + (outline - a) / np.maximum(1e-6, b - a) * (high - low)
        self.outline, self.center = outline @ axes, (low + high) / 2 @ axes
        self.size = tuple(sorted(map(float, high - low), reverse=True))
        # Seen on 2026-12-29: 33 x 27 cm became 60 x 34, for four minutes
        larger = self.seen > SEEN and max(np.subtract(self.size, before[3])) > GROWS
        if larger and (self.larger is None or np.abs(np.subtract(self.size, self.larger)).max() > ALIKE):
            self.larger, (self.views, self.outline, self.center, self.size) = self.size, before
        else:
            self.larger = None

    def axes(self):
        """Directions of the sides (rows), from the views that show it as a box."""
        good = [v for v in self.views if v.box and not v.known] or [v for v in self.sizes if not v.known] or [v for v in self.views if not v.known] or self.views
        nearest = sorted(good, key=lambda v: v.distance)[:9]
        around = sum(np.exp(4j * v.turned) / max(0.3, v.distance) ** 2 for v in nearest)           # the same every 90 deg
        turned = float(np.angle(around)) / 4
        return np.array([[math.cos(turned), math.sin(turned)], [-math.sin(turned), math.cos(turned)]])


def shown(view, axes):
    """((low, high) of both axes, which of these four edges it shows) of a sighting."""
    along = view.outline @ axes.T
    values = np.array([along.min(0), along.max(0)])
    away = np.array([-math.cos(view.side), -math.sin(view.side)])
    left = np.array([-away[1], away[0]])
    ways = {'left': left, 'right': -left, 'far': away, 'near': -away}
    ok = np.ones((2, 2), bool)
    for name in view.cut:
        if name == 'near' and view.box:                      # its front goes down out of the image, but the rim is seen
            continue
        ok &= np.array([-(axes @ ways[name]), axes @ ways[name]]) < 0.5
    return values, ok


def usual_size(views, axes):
    """Size along both axes, None without enough views that show all of a box. A robot that does not know exactly where it is sees a box in
    a wrong place, but as large as it is. The edges of many places together gave 55 instead of 34 cm for four minutes (2026-12-30)."""
    whole = [v for v in views if v.whole and v.box and not v.known]
    if len(whole) < SEEN:
        whole += [v for v in views if v.known and v.box]
        if len(whole) < SEEN:
            return None
    sizes = np.array([np.ptp(v.outline @ axes.T, axis=0) for v in whole])
    weights = [1 / max(0.3, v.distance) ** 2 for v in whole]
    return np.array([weighted_median(sizes[:, i], weights) for i in (0, 1)])


def place_of_size(views, axes, size):
    """(low, high) of something so large: where the newest views have it. One that is cut off counts with the edges it shows."""
    result = []
    for i in (0, 1):
        middles = []
        for v in reversed(views):
            values, ok = shown(v, axes)
            seen = [values[j, i] + (0.5 - j) * size[i] for j in (0, 1) if ok[j, i]]
            if seen:
                # Is only a part of it seen, the nearer edge is the right one
                middles.append((float(np.mean(seen)), 1 / max(0.3, v.distance) ** 2))
            if len(middles) == PLACE:
                break
        middle = weighted_median(*zip(*middles)) if middles else np.mean([np.mean(shown(v, axes)[0][:, i]) for v in views])
        result.append((middle - size[i] / 2, middle + size[i] / 2))
    return np.array(result).T


def edges(views, axes):
    """(low, high) along both axes, from several sightings, and which of these edges was seen."""
    all_values, all_ok = zip(*(shown(v, axes) for v in views))
    result, sure = np.zeros((2, 2)), np.any(all_ok, axis=0)
    for i in (0, 1):
        for j in (0, 1):
            seen = [(values[i, j], 1 / max(0.3, v.distance) ** 2 * (1.0 if v.box else 0.3), v.known)
                    for v, values, ok in zip(views, all_values, all_ok) if ok[i, j]]
            if sum(not known for *_, known in seen) >= SEEN:
                seen = [e for e in seen if not e[2]]         # seen well enough again
            if seen:
                result[i, j] = weighted_median([e[0] for e in seen], [e[1] for e in seen])
            else:                                            # always cut off: at least so far
                values = [v[i, j] for v in all_values]
                result[i, j] = max(values) if i else min(values)
    return result, sure


def differs(view, now, seen, axes):
    values, ok = shown(view, axes)
    return bool((np.abs(values - now)[ok & seen] > MOVED).any())


def weighted_median(values, weights):
    order = np.argsort(values)
    values, share = np.asarray(values, float)[order], np.cumsum(np.asarray(weights, float)[order])
    return float((values[np.searchsorted(share, share[-1] * 0.5 - 1e-9)] + values[np.searchsorted(share, share[-1] * 0.5 + 1e-9)]) / 2)


def only_floor(center, outline, others, view, pose):
    """Is there no container where the map has one with this outline (m)? others: the outlines of the other containers."""
    entry = Entry(0, CONTAINER, np.asarray(center, float), np.asarray(outline, float), (), 0.0)
    return Memory._place_is_empty(entry, view, pose, np.zeros(view.depth.shape, bool)) and \
        not Memory._something_stands_there(entry, others, view, pose)


class Memory:
    def __init__(self):
        self.entries, self.next_id, self.images = [], 1, 0

    def load(self, objects, next_id=1):
        """Goes on with what is known: objects as search_node.py sends them. New entries get ids from next_id on."""
        self.entries, self.next_id = [], max([next_id] + [int(o['id']) + 1 for o in objects])
        for o in objects:
            if junk(1000 * max(o['size']), 1000 * o['height']):       # from an older map
                continue
            s = Sighting(o['kind'], np.array([o['x'], o['y']], float), np.array(o['outline'], float), tuple(o['size']),
                         o['height'], 1.0, 0.0, True, known=True)
            self.entries.append(Entry(int(o['id']), s.kind, s.center, s.outline, s.size, s.height, seen=SEEN,
                                      views=[s], recent=[s] * SEEN,      # one bad view must not change it
                                      sizes=[s] if s.box and s.kind == CONTAINER else []))

    def clear(self):
        """A new map: the old positions mean nothing in it."""
        self.entries = []

    def noted(self):
        return [e for e in self.entries if e.seen >= SEEN and e.is_real()]

    def update(self, finds, view, pose):
        self.images += 1
        covered = {id(f) for f in finds if f.kind == CONTAINER and partly_covered(f, view)}
        see = lambda: [s for s in (self._sighting(f, pose, id(f) in covered) for f in finds if f.kind) if s]
        sightings = see()
        better = self._corrected(sightings, pose)
        if better is not None:
            pose = better
            sightings = see()
        pairs = self._pair(sightings)
        for i, entry in pairs.items():
            self._add(entry, sightings[i])
        for i, s in enumerate(sightings):
            if i not in pairs and s.whole and s.real and not self._inside_container(s):
                entry = Entry(self.next_id, s.kind, s.center, s.outline, s.size, s.height)
                entry.add(s)
                self.next_id += 1
                self.entries.append(entry)
                pairs[i] = entry
        matched = {id(e) for e in pairs.values()}
        for entry in pairs.values():
            entry.last = self.images
        something = np.zeros(view.depth.shape, bool)
        # The network also outlines the floor, a carpet or a whole room: that does not fill the place of a thing
        with np.errstate(invalid='ignore'):
            floor = view.valid & (view.height < np.maximum(RAISED, RAISED_PER_MM * view.distance))
        for f in finds:
            if f.kind and not self._flat_and_near(f):
                something |= f.mask
            elif f.kind or f.why in ('closed', 'unclear'):
                something |= f.mask & ~floor
        others = lambda entry: [e.outline for e in self.noted() if e.kind == CONTAINER and e is not entry]
        for entry in self.entries:
            if id(entry) in matched:
                continue
            if self._place_is_empty(entry, view, pose, something):
                if entry.kind == CONTAINER and self._something_stands_there(entry, others(entry), view, pose):
                    entry.empty = 0
                else:
                    entry.empty += 1
        self.entries = [e for e in self.entries if e.empty < (EMPTY if e.seen >= SEEN else 2)]
        self._join(matched)

    def follow(self, walls, pose):
        """The boxes to where the lidar sees their walls, and the things around them along. walls: its points (n, 2) in m, in the frame of
        the robot, which stands at pose. The camera need not look there. Returns if something has moved.

        The odometry is up to 10 % off, so what was noted lay up to 15 cm beside its place in the map after half a minute."""
        ways = []
        for entry in self.noted():
            if entry.kind != CONTAINER or entry.height < lidar_box.LOWEST or not entry.is_box():
                continue
            axes = entry.axes()
            along = entry.outline @ axes.T
            found = lidar_box.fit(walls, to_base([entry.center], pose)[0] / 1000, math.atan2(axes[0, 1], axes[0, 0]) - pose[2],
                                  np.ptp(along, axis=0))
            if found is None or found[2] < 2:                # one wall alone does not tell where it is along it
                continue
            way = to_map([np.multiply(found[0], 1000)], pose)[0] - entry.center
            if any(e is not entry and e.kind == CONTAINER and overlap(entry.outline + way, e.outline) >
                   max(INTO, FURTHER + overlap(entry.outline, e.outline)) for e in self.noted()):
                continue                                     # that is the box beside it
            entry.shift(way)
            ways.append((entry, way))
        if not ways or any(np.hypot(*(way - ways[0][1])) > TOGETHER for _, way in ways):
            return bool(ways)
        way = np.mean([way for _, way in ways], axis=0)
        for other in self.entries:
            if not any(other is e for e, _ in ways) and min(np.hypot(*(other.center - e.center)) for e, _ in ways) < FOLLOWS:
                other.shift(way)
        return True

    def _add(self, entry, s):
        """Two containers cannot stand in each other, so none moves into another one because of a view."""
        before, others = entry.state(), [e for e in self.noted() if e.kind == CONTAINER and e is not entry]
        entry.add(s)
        if entry.kind == CONTAINER and any(overlap(entry.outline, e.outline) > max(INTO, FURTHER + overlap(before[0], e.outline)) for e in others):
            entry.outline, entry.center, entry.size, entry.views, entry.larger, entry.sizes = before

    @staticmethod
    def _flat_and_near(find):
        return find.distance < NEAR * 1000 and find.height < LOWEST and not find.extra.get('flat')

    @classmethod
    def _sighting(cls, find, pose, covered=False):
        if cls._flat_and_near(find) or len(find.outline) < 3:
            return None
        center, outline = to_map([find.center], pose)[0], to_map(find.outline, pose)
        side = math.atan2(pose[1] - center[1], pose[0] - center[0])
        to_edge = -cv2.pointPolygonTest(outline.astype(np.float32).reshape(-1, 1, 2), (float(pose[0]), float(pose[1])), True)
        return Sighting(find.kind, center, outline, (find.size[0] / 1000, find.size[1] / 1000), find.height / 1000,
                        find.distance / 1000, side, not find.cut_off and not covered, find.extra.get('cut', ()),
                        real=find.height >= LOWEST or bool(find.extra.get('flat')), close=bool(find.extra.get('close')), to_edge=to_edge)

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
        if entry.kind == OBJECT and something[rows, columns].mean() > 0.2:     # a find that does not fit, but not nothing
            return False
        valid = view.valid[rows, columns]
        if valid.mean() < 0.6:
            return False
        if entry.kind == CONTAINER:                               # it would hide the floor nearly everywhere
            bare = valid & ~something[rows, columns]
            bare[bare] = np.abs(view.height[rows[bare], columns[bare]]) < FLOOR
            return bool(bare.mean() >= BARE)
        rows, columns, expected = rows[valid], columns[valid], expected[valid]
        hidden = view.depth[rows, columns] < expected - HIDDEN
        level = np.abs(view.height[rows, columns]) < FLOOR
        return bool(hidden.mean() < 0.1 and level.mean() > 0.8)

    @staticmethod
    def _something_stands_there(entry, others, view, pose):
        """Beside a mark that is some cm off, floor is seen, too. On 2026-12-29 that was so at a real box and at one that was not
        there, but only at the real one stood something that did not belong to another container. others: their outlines."""
        with np.errstate(invalid='ignore'):
            rows, columns = np.nonzero(view.valid & (view.height > LOWEST_BOX) & (view.height < TOO_HIGH))
        if not len(rows):
            return False
        step = max(1, len(rows) // 500)
        points = to_map(view.xy[rows[::step], columns[::step]], pose).astype(np.float32)
        inside = lambda outline, p: cv2.pointPolygonTest(np.asarray(outline, np.float32).reshape(-1, 1, 2), (float(p[0]), float(p[1])), True)
        count = sum(inside(entry.outline, p) > -BESIDE / 2 and all(inside(o, p) < -BESIDE for o in others) for p in points)
        columns, rows, _ = view.pixels_of(to_base(entry.outline * 0.7 + entry.center * 0.3, pose))
        return count * step > STANDS * cv2.contourArea(cv2.convexHull(np.c_[columns, rows].astype(np.float32)))

    def _join(self, matched):
        """Two entries that have moved into each other are one, unless both were seen in this image. Of two containers the one seen
        last stays: on 2026-12-29 the right mark vanished twice into an old one beside it."""
        for a in list(self.entries):
            for b in list(self.entries):
                if a.id >= b.id or a.kind != b.kind or a not in self.entries or b not in self.entries or \
                        (id(a) in matched and id(b) in matched):
                    continue
                apart = float(np.hypot(*(a.center - b.center)))
                if overlap(a.outline, b.outline) > 0.5 and (a.kind == CONTAINER or apart < OFF):
                    stays, goes = (b, a) if a.kind == CONTAINER and b.last > a.last and b.seen >= SEEN else (a, b)
                    stays.absorb(goes)
                    self.entries = [e for e in self.entries if e is not goes]
