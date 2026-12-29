#!/usr/bin/env python3
# encoding: utf-8
""""Put into closest container" on an object of the 2D map (feature_definitions/put_into_closest.md).

The robot drives ("Move to pose") straight to where it can grip the object: then the camera looks at it in the imaging
position, and the object nearest to its place in the map is gripped. "Move to pose" to a place before the container. There
the container is looked for in the depth image, because its place in the map is a few cm off, and "Put into / behind" is
started at the pixel where it is seen, as if somebody had clicked there.

"Tidy area" (navigation/tidy.py) uses the same parts one by one: start(), carry() with what is held already, set_down() on the
floor and look_out(). `outcome` says how the newest one ended.

It ends at the first thing that does not work, with STOP, "Stop" beside the map, a touched joystick or keyboard driving. An
object that was gripped then stays in the gripper.
"""
import math
import os
import threading
import time
import types
from collections import deque
from dataclasses import replace

import cv2
import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.looker import ArmLooker, Tracking
from jetauto_panel.arm.mover import Blocked, Refused as ArmRefused
from jetauto_panel.drive.approach import GOAL, SHORTFALL
from jetauto_panel.drive.navigate import Navigator
from jetauto_panel.drive.spot_driver import REACHED
from jetauto_panel.drive.takeover import JOYSTICK
from jetauto_panel.grip.container import NoRim, Rim, find_rim
from jetauto_panel.grip.drive_closer import BESIDE as GRIP_BESIDE, EXACT, NEARER
from jetauto_panel.grip.grip_object import NothingThere, is_hidden, object_at, only_one_near
from jetauto_panel.grip.plan import FLAT, WRONG_WAY, plan_place, safe_way
from jetauto_panel.grip.planner import Planner
from jetauto_panel.grip.put_into import HELD_THINGS, LOWER
from jetauto_panel.navigation.annotations import CONTAINER, MANUAL, OBJECT, Marker
from jetauto_panel.navigation.conversions import FRONT
from jetauto_panel.navigation.map_cleaner import paint
from jetauto_panel.navigation.map_files import Refused
from jetauto_panel.search import lidar_box
from jetauto_panel.search.finder import find_things
from jetauto_panel.search.floor import NoFloor, View
from jetauto_panel.search.memory import LOWEST, only_floor, overlap, to_base, to_map
from jetauto_panel.tracking import menu
from jetauto_panel.tracking.object_tracker import OdomPose, Target, base_to_odom

NAME = 'Put into closest container'
GRIPS_AT = math.hypot(*GOAL)     # m from the robot's middle to where the camera looks in the imaging position
# m from the middle of the object, or the edge of the container, to the robot's middle: where it stops, and between which it
# need not drive there first. Then how far the thing may be to the side for that, rad
STAND = {OBJECT: (GRIPS_AT, 0.17, 0.30, 0.35), CONTAINER: (0.40, 0.38, 0.68, 0.7)}
# The camera is 20 cm behind that at least, nearer there are no depth readings (it is 17 cm before the robot's middle in LOOKING).
# "Put into" trusts a rim that is nearer than 70 cm. From farther it looks again while it drives, that has often failed
DISTANCES = 0.40, 0.47, 0.54     # m before the edge of the container, whichever is the shortest way
ROOM = 0.24                  # m around the robot's middle that has to be free in the map where it stands
PASS = 0.155                 # m around the robot's middle that Nav2 needs free on the way: half its width and a little more
TOUCHING = 0.12              # m: a planned way this near to a low thing means that Nav2 does not know about it
BESIDE = 0.24                # m: such a thing nearer than this when it sets off is not avoided, else there may be no way out
AT_RIM = 0.21                # m before the edge of the container the robot's middle ends up, about
UP_TO = 0.18                 # m around the robot's middle without things on the last bit: its driver wants 0.16 there
PASSING = UP_TO + 0.03       # m: the same where it passes without stopping
WIDTH = 0.14                 # m: half of the robot's
GRACE = 2.0                  # s from the start until Nav2 has surely planned with them. The robot is still slow then
CORNER = 0.17                # of the short side: so near to a corner a box reaches (0.14 where one was missing), a circle stays 0.21 away
FREE = 0.013                 # m between the front of the robot and something flat that is gripped
AT_THING = 0.10              # m around a thing in which the map may be occupied: by the thing itself, or a wall behind it
OCCUPIED = 50
NO_WAY = 'Nav2 found no way', 'Nav2 did not take', 'something is in the way'       # texts of "Move to pose"
BELOW = 30.0, 60.0, 15.0     # mm below the rim of the container it points at, on its front
BESIDE_FRONT = 0.0, 60.0, -60.0     # mm to the side of it: where nothing covers it
FRONT_OFF = 250.0            # mm between where the front should be and where its rim is found, if no other container is nearer to it
LOWER_RIM, HIGHER_RIM = -50.0, 90.0          # mm the rim may be lower or higher than the map says: often 2 - 3 cm higher, seen: 7
OFF = 250.0                  # mm between the place of the container in the map and where the camera sees it
MATTERS = 200.0              # mm around the object: only there grips are planned (another one is taken up to 15 cm away)
OFF_OBJECT = 60.0            # mm: the same for the object, nearest to where it should be
ITS_ENTRY = 0.06             # m between an object that was gripped instead and the entry in the map that is taken for it
MAX_ERROR = 40.0             # pixels, as arm/looker.py
# Servos 1 - 4 while it drives to the container and looks for its rim, but for where the camera points: the arm is drawn back,
# so that the camera is high and far enough from the container, and the gripper hardly farther ahead than the robot
LOOKING = 500, 600, 120, 250
# m: if the rim is not seen, the container may be higher than the map says (seen: 23 cm, noted as 17): the camera looks for
# a rim this much higher
HIGHER = 0.0, 0.06, 0.12
OTHER_SIDE = math.radians(45)       # so far around the container it goes for a second try from another side
SHORT = 1.0                  # m: up to there the robot's own driver (drive/spot_driver.py) is quicker than Nav2
ROUND_ABOUT = 1.5            # m around the robot in which it is told the walls of the map: the lidar does not see behind it
LONG = 2.5                   # m: from steps 2 on. Nav2 only if that driver finds no way: it backs up without looking
NEAR = {OBJECT: 0.02, CONTAINER: 0.025}          # m from the place that are good enough: gripping works well up to 3.5 cm beside
SEEN_OFF = 80.0              # mm: on the way there the camera may see the object so far beside its place in the map
BACKWARDS = math.radians(100)       # from straight ahead: the lidar does not see that way
DETOUR = 1.5                 # m: Nav2 has found a way around everything, seen: 7 instead of 1.7 m. Another container is better
UNDER = 0.14                 # m, instead of BESIDE: its own driver gets away from what is beside it
FROM_CORNER = 0.15           # m from the corner of a box at least, where it puts something in
TURNS = 0.21                 # m around the robot's middle that is free where it can turn
NARROW = 0.3                 # m of detour that a place is worth where it can turn
FACES = 0.15                 # rad it may look past what it drives to
TURNS_SLOWLY = 0.3           # rad/s: faster, the direction of the rim is up to 10 deg wrong
CUT_OFF = 30.0               # mm: a rim must be this much further from the camera than HELD_THINGS
WALL = 60.0                  # mm from where the map has the front of a box: there the lidar has to see it
FLAP = 20.0                  # mm a part of the rim is higher than the rest: a flap that stands up. 5 without
STILL = 2.0                  # servo steps the arm may move between two images that are used
TURNING = 0.10               # m of way that turning by 1 rad is worth
# How much of the smooth way (plan of 2026-12-28) is used, for trying it on the robot step by step: 1 planning only, 2 short
# drives without Nav2, 3 from the grip into the container in one go, 4 on to the next thing without backing off first
STEPS = int(os.environ.get('TIDY_STEPS', 1))
DONE, NOT_GRIPPED, NOT_PUT, STOPPED, PAUSED = 'done', 'not gripped', 'not put', 'stopped', 'paused'       # outcome
FINGERS = 0.057              # m the fingers open: a thing that is longer is only gripped across,
LONGISH = 1.3                # if it is so many times as long as wide
ACROSS = math.radians(45)    # at least this far from its long side
ELSE = math.radians(30)      # so different is a second grip after one that was blocked
ASIDE = math.radians(105)    # the camera turns so far to the side on the way to an object
REACHES = 0.70               # m from the robot's middle: a container farther away is out of the reach of the arm
PAST = 0.04, 45.0            # m beside, mm above a container the lowered arm has to stay: it is 2 - 3 cm higher than the map says
AIMED = 40.0                 # servo steps: so near to that it need not move again to look


class Ended(Exception):
    """Stopped by the user."""


class Paused(Exception):
    """hold_off() gave a reason not to go on now."""


class Unreachable(Refused):
    """The robot does not get there. It may get somewhere else."""


class WrongWay(Refused):
    """The image shows only grips that do not fit the thing."""


class NotThere(Refused):
    """The camera sees the floor where the map has the container."""


class NoSquarePlace(Unreachable):
    """It could only stand at an angle to the container."""


def containers_near(markers, thing):
    """The closest one first, measured to its edge."""
    return sorted((m for m in markers if m.kind == CONTAINER), key=lambda m: max(0.0, distance_to(m, (thing.x, thing.y))))


def same(a, b):
    """The same thing in the map. A container may have got another id: one mark of two that overlap stays (search/memory.py)."""
    return a.id == b.id or a.kind == b.kind == CONTAINER and len(a.outline or ()) > 2 and len(b.outline or ()) > 2 and \
        overlap(a.outline, b.outline) > 0.5


def long_side(marker):
    """The direction of its long side in the map, rad, None if it does not matter for gripping it."""
    if len(marker.outline or ()) < 3:
        return None
    _, (a, b), turned = cv2.minAreaRect(np.array(marker.outline, np.float32))
    if max(a, b) <= FINGERS or max(a, b) < LONGISH * min(a, b):
        return None
    return math.radians(turned if a > b else turned + 90.0)


def between(a, b):
    """rad between two lines, 0 to 90 deg."""
    return abs((a - b + math.pi / 2) % math.pi - math.pi / 2)


def aside(point, widest=ASIDE):
    """The point (base_link), but not farther to the side than the arm turns."""
    angle = math.atan2(point[1], point[0])
    if abs(angle) <= widest:
        return point
    reach, angle = math.hypot(point[0], point[1]), math.copysign(widest, angle)
    return reach * math.cos(angle), reach * math.sin(angle), point[2]


def way_clear(arm, wanted, now, goal, boxes, target=None, K=None):
    """Can the arm be lowered from `arm` to `wanted` (servos 1 - 5) while the robot turns and drives on from `now` to `goal` ((x, y, yaw),
    m), without coming down on a container? boxes: [(outline (n, 2), height in mm)]. target: (x, y in m, z in mm), the camera stays on
    that meanwhile."""
    arm, wanted = np.asarray(arm, float), np.asarray(wanted, float)
    boxes = [(cv2.convexHull(np.array(outline, np.float32))[:, 0].astype(float), height) for outline, height in boxes]
    turn, way = math.remainder(goal[2] - now[2], math.tau), np.subtract(goal[:2], now[:2])
    length = float(np.hypot(*way))
    for driven, turned in ((0.0, 0.0), (0.0, 0.5), (0.0, 1.0), (0.1, 0.5), (0.1, 1.0), (0.2, 1.0), (0.3, 1.0)):
        x, y = np.asarray(now[:2]) + way * min(1.0, driven / max(length, 1e-6))
        yaw = now[2] + turned * turn
        c, s = math.cos(yaw), math.sin(yaw)
        q = wanted
        if target is not None:
            dx, dy = target[0] - x, target[1] - y
            point = aside((1000 * (c * dx + s * dy), 1000 * (c * dy - s * dx), target[2]))
            q = np.array([*geo.look_at(point, K, wanted[:4], start=wanted[:4])[0], wanted[4]])
        between_them = [arm + share * (q - arm) for share in (0.4, 0.7, 1.0)] if target is None else \
            [np.array([*p, q[4]]) for p in followed(arm, q)[2::3]] + [q]
        for at in between_them:
            points = geo.outline(at)
            there = points[:, :2] / 1000.0 @ np.array([[c, s], [-s, c]]) + (x, y)
            for outline, height in boxes:
                low = there[points[:, 2] - geo.FLOOR_Z < height + PAST[1]]
                if len(low) and (beyond(outline, low) < PAST[0]).any():
                    return False
    return True


def beyond(outline, points):
    """m from the convex outline to the points (n, 2), negative inside. At its corners a bit too little."""
    along = np.roll(outline, -1, axis=0) - outline
    out = np.stack([along[:, 1], -along[:, 0]], 1) / np.maximum(1e-9, np.hypot(*along.T))[:, None]
    if ((outline.mean(0) - outline[0]) @ out[0]) > 0:
        out = -out
    return ((points[:, None] - outline[None]) * out[None]).sum(2).max(1)


def distance_to(marker, place):
    """From the place to the outline of the marker, negative inside."""
    outline = np.array(marker.outline or [[marker.x, marker.y]], np.float32).reshape(-1, 1, 2)
    return -cv2.pointPolygonTest(outline, (float(place[0]), float(place[1])), True)


def extent(marker, direction):
    """How far the marker reaches from its middle in this direction (rad), m."""
    c, s = math.cos(direction), math.sin(direction)
    return max([0.0] + [(x - marker.x) * c + (y - marker.y) * s for x, y in marker.outline])


def front_of(marker, robot):
    """(x, y) of the outline where the straight line from the robot to the middle meets it first."""
    start, middle = np.array(robot[:2], float), np.array([marker.x, marker.y])
    way, first = middle - start, 1.0
    points = np.array(marker.outline, float).reshape(-1, 2)
    for a, side in zip(points, np.roll(points, -1, axis=0) - points):
        across = way[0] * side[1] - way[1] * side[0]
        if abs(across) < 1e-12:
            continue
        dx, dy = a - start
        t, along = (dx * side[1] - dy * side[0]) / across, (dx * way[1] - dy * way[0]) / across
        if 0 <= t < first and 0 <= along <= 1:
            first = t
    return tuple(start + first * way)


def edge_of(marker, direction):
    """What its distance is measured from: a container's edge, but the middle of an object, there it is gripped."""
    return extent(marker, direction) if marker.kind == CONTAINER else 0.0


def over(line, marker, margin=TOUCHING):
    """True if a robot driving along the line [(x, y), ...] would drive over the marker."""
    line = np.asarray(line, float).reshape(-1, 2)
    if len(line) < 2:
        return False
    return near_line(border(marker), line, margin)


def border(marker, step=0.04):
    """Points every few cm along the outline, and the middle."""
    corners = np.array(outline_of(marker), float)
    sides = np.roll(corners, -1, axis=0) - corners
    parts = np.maximum(1, np.ceil(np.hypot(*sides.T) / step)).astype(int)
    side = np.repeat(np.arange(len(corners)), parts)
    share = (np.arange(len(side)) - np.repeat(np.cumsum(parts) - parts, parts)) / parts[side]
    return np.vstack([[(marker.x, marker.y)], corners[side] + share[:, None] * sides[side]])


def near_line(points, line, margin, each=False):
    """Is one of the points nearer to the line than this? each: for every point."""
    a, d = line[:-1], np.diff(line, axis=0)
    t = ((points[:, None] - a) * d).sum(-1) / np.maximum((d * d).sum(-1), 1e-9)
    nearest = a + np.clip(t, 0, 1)[..., None] * d
    near = np.linalg.norm(points[:, None] - nearest, axis=-1).min(1) < margin
    return near if each else bool(near.any())


def outline_of(marker):
    return marker.outline or [[marker.x, marker.y]]


def beside(robot, marker):
    """The robot stands at it, or on it."""
    return distance_to(marker, robot) < BESIDE


class Room:
    """The map as the lidar has made it: where the robot fits, and what is between two places."""

    def __init__(self, msg):
        info = msg.info
        self.resolution, self.origin = info.resolution, (info.origin.position.x, info.origin.position.y)
        self.cells = np.array(msg.data, np.int16).reshape(info.height, info.width)
        free = (self.cells >= 0) & (self.cells < OCCUPIED)
        # beyond the edge of the map nothing is known
        framed = np.pad(free.astype(np.uint8), 1)
        self.space = cv2.distanceTransform(framed, cv2.DIST_L2, 5)[1:-1, 1:-1] * self.resolution

    def at(self, values, x, y, outside):
        column = math.floor((x - self.origin[0]) / self.resolution)
        row = math.floor((y - self.origin[1]) / self.resolution)
        inside = 0 <= row < values.shape[0] and 0 <= column < values.shape[1]
        return values[row, column] if inside else outside

    def fits(self, x, y):
        return self.at(self.space, x, y, 0.0) >= ROOM

    def clear(self, a, b):
        """No wall between two places."""
        line = np.linspace(a[:2], b[:2], max(2, math.ceil(math.dist(a[:2], b[:2]) / self.resolution * 2)))
        columns, rows = np.floor((line - self.origin) / self.resolution).astype(int).T
        inside = (rows >= 0) & (rows < self.cells.shape[0]) & (columns >= 0) & (columns < self.cells.shape[1])
        return bool((self.cells[rows[inside], columns[inside]] < OCCUPIED).all())


class Ways:
    """The short ways from one place to others around walls and `things` (markers), about as Nav2 plans them. Like Nav2 it
    may go where nothing is known yet."""

    def __init__(self, room, start, things=()):
        self.room, self.start = room, start[:2]
        free = (paint(room.cells, room.resolution, room.origin, [outline_of(m) for m in things]) < OCCUPIED).astype(np.uint8)
        space = cv2.distanceTransform(np.pad(free, 1, constant_values=1), cv2.DIST_L2, 5)[1:-1, 1:-1] * room.resolution
        rows, columns = np.indices(free.shape)
        at = self.cell(self.start)
        here = np.hypot(rows - at[0], columns - at[1]) * room.resolution < BESIDE            # it does stand there
        self.open = ((space >= PASS) | here & (free > 0)).astype(np.uint8)
        # how many steps it is to each cell, -1: none. Straight steps and those at an angle by turns
        self.steps = np.full(free.shape, -1, np.int32)
        front = np.zeros_like(free)
        if self.inside(at):
            front[at] = self.open[at] = 1
        shapes, number = (cv2.MORPH_CROSS, cv2.MORPH_RECT), 0
        shapes = [cv2.getStructuringElement(shape, (3, 3)) for shape in shapes]
        while front.any():
            self.steps[front > 0] = number
            front = cv2.dilate(front, shapes[number % 2]) & self.open & (self.steps < 0)
            number += 1

    def cell(self, place):
        return tuple(math.floor((place[i] - self.room.origin[i]) / self.room.resolution) for i in (1, 0))

    def inside(self, cell):
        return all(0 <= c < n for c, n in zip(cell, self.open.shape))

    def straight(self, a, b):
        """Points every few cm from a to b, None if that is not free."""
        line = np.linspace(a, b, max(2, math.ceil(math.dist(a, b) / self.room.resolution * 2)))
        columns, rows = np.floor((line - self.room.origin) / self.room.resolution).astype(int).T
        if min(rows.min(), columns.min()) < 0 or rows.max() >= self.open.shape[0] or columns.max() >= self.open.shape[1]:
            return None
        return line if self.open[rows, columns].all() else None

    def to(self, goal):
        """[(x, y), ...] every few cm, None if there is no way."""
        cell = self.cell(goal)
        if not self.inside(cell) or self.steps[cell] < 0:
            return None
        way = [goal[:2]]
        while self.steps[cell] > 0:
            r, c = max(0, cell[0] - 1), max(0, cell[1] - 1)
            around = self.steps[r:cell[0] + 2, c:cell[1] + 2]
            i, j = np.unravel_index(np.where(around < 0, np.iinfo(np.int32).max, around).argmin(), around.shape)
            cell = r + int(i), c + int(j)
            way.append(tuple(self.room.origin[k] + (cell[1 - k] + 0.5) * self.room.resolution for k in (0, 1)))
        way = [self.start, *way[-2:0:-1], goal[:2]]
        # cut the corners: from each point straight to the furthest one that can be seen from it
        parts, at = [np.array([self.start])], 0
        while at < len(way) - 1:
            for further in range(len(way) - 1, at, -1):
                line = self.straight(way[at], way[further])
                if line is not None or further == at + 1:
                    break
            parts.append(np.array([way[further]]) if line is None else line)
            at = further
        return np.vstack(parts)


def last_bit_free(room, place, container, others):
    """Can the robot go straight from there up to the container, with its whole width? "Put into" does not drive around low
    things, and does not get past high ones that stand beside it."""
    towards = math.atan2(container.y - place[1], container.x - place[0])
    go = math.dist(place[:2], (container.x, container.y)) - edge_of(container, towards + math.pi) - AT_RIM
    return straight_on_free(room, place, towards, go, container, others)


def straight_on_free(room, place, towards, go, container, others, margin=UP_TO):
    line = np.array([place[:2], (place[0] + max(0.01, go) * math.cos(towards), place[1] + max(0.01, go) * math.sin(towards))])
    if any(over(line, m, margin) for m in others):
        return False
    rows, columns = np.nonzero(room.cells >= OCCUPIED)
    walls = (np.stack([columns, rows], 1) + 0.5) * room.resolution + room.origin
    walls = walls[near_line(walls, line, WIDTH, each=True)] if len(walls) else walls
    # the lidar sees a high container itself, too
    return all(distance_to(container, wall) < AT_THING for wall in walls)


def in_front(room, robot, marker, others=()):
    """True if the robot stands so that it can go on from there without "Move to pose". others: markers that may be in the way."""
    dx, dy = marker.x - robot[0], marker.y - robot[1]
    towards = math.atan2(dy, dx)
    distance = math.hypot(dx, dy) - edge_of(marker, towards + math.pi)
    _, near, far, ahead = STAND[marker.kind]
    end = math.hypot(dx, dy) - edge_of(marker, towards + math.pi) - AT_THING
    edge = robot[0] + end * math.cos(towards), robot[1] + end * math.sin(towards)
    return near <= distance <= far and abs(math.remainder(towards - robot[2], math.tau)) < ahead \
        and room.clear(robot[:2], edge) and (marker.kind != CONTAINER or last_bit_free(room, robot, marker, others))


def nearer(marker, direction):
    """How much nearer than usual the robot stands at something flat, m: there the gripper can stand straight down. direction: from
    the marker to the robot. Something long that points to the robot would touch its front. It is gripped from the sides then, which
    works from farther away, too."""
    if marker.kind != OBJECT or 1000.0 * marker.height >= FLAT:
        return 0.0
    points = np.reshape(marker.outline or [[marker.x, marker.y]], (-1, 2)) - (marker.x, marker.y)
    reach = float((points @ (math.cos(direction), math.sin(direction))).max())
    return min(NEARER, max(0.0, GRIPS_AT - FRONT - FREE - reach))


def is_box(marker):
    """Rectangular: it reaches into at least three corners of the smallest rectangle around it, a round one into none. (Not by its area:
    on 2026-12-29 a corner was missing in the outline of a box.)"""
    if len(marker.outline) < 3:
        return False
    outline = np.array(marker.outline, np.float32)
    around = cv2.minAreaRect(outline)
    corners = cv2.boxPoints(around)
    return sum(-cv2.pointPolygonTest(outline.reshape(-1, 1, 2), tuple(map(float, c)), True) < CORNER * min(around[1]) for c in corners) >= 3


def room_to_turn(room, start, place, box, others):
    """Is the straight way there so free that the robot can turn on it? What lies beside it already does not matter if the way leads away
    from it: it turns a bit later then. That was so before 7 of 12 containers on 2026-12-30, and each cost 4 s."""
    line = np.array([start[:2], place[:2]])
    way = np.linspace(*line, max(2, math.ceil(math.dist(*line) / 0.03)))
    for m in others:
        apart = [distance_to(m, p) for p in way]
        if apart[-1] < TURNS or min(apart) < min(TURNS, apart[0] - 0.01):
            return False
    if over(line, box, TURNS):
        return False
    rows, columns = np.nonzero(room.cells >= OCCUPIED)
    walls = (np.stack([columns, rows], 1) + 0.5) * room.resolution + room.origin
    return not len(walls) or not near_line(walls, line, TURNS)


def place_before_box(room, robot, box, others, not_from=None, margins=(PASSING,)):
    """(x, y, yaw) square before a side of a box, None if there is none: from there it goes straight into it. The quickest one.
    margins: m around the robot's middle without things on the last bit, the first one with which there is a place."""
    if len(margins) > 1:
        return next(filter(None, (place_before_box(room, robot, box, others, not_from, (m,)) for m in margins)), None)
    others = [m for m in others if distance_to(m, robot) >= UNDER]
    ways, best, cost = Ways(room, robot, others), None, math.inf
    corners = cv2.boxPoints(cv2.minAreaRect(np.array(box.outline, np.float32))).astype(float)
    middle = corners.mean(0)
    for a, b in zip(corners, np.roll(corners, -1, axis=0)):
        side, half = (b - a) / math.dist(a, b), math.dist(a, b) / 2
        centre = (a + b) / 2
        into = np.array([-side[1], side[0]])
        into = into if into @ (middle - centre) > 0 else -into
        yaw = math.atan2(into[1], into[0])
        if not_from is not None:
            away = np.array(not_from) - middle
            if abs(math.remainder(math.atan2(*-into[::-1]) - math.atan2(away[1], away[0]), math.tau)) < OTHER_SIDE:
                continue
        room_beside = max(0.0, half - FROM_CORNER)
        along = float(np.clip((np.array(robot[:2]) - centre) @ side, -room_beside, room_beside))
        far = float(np.clip((centre - robot[:2]) @ into, DISTANCES[1], DISTANCES[-1]))         # nearer it does not see the rim
        for t in sorted({along, 0.0, -room_beside, room_beside}, key=lambda t: abs(t - along)):
            for distance in sorted({far, *DISTANCES[1:]}, key=lambda d: abs(d - far)):
                edge = centre + t * side
                x, y = map(float, edge - distance * into)
                this = math.dist(robot[:2], (x, y)) + TURNING * abs(math.remainder(yaw - robot[2], math.tau))
                if this >= cost or not room.fits(x, y) or not room.clear((x, y), edge - AT_THING * into) or \
                        not straight_on_free(room, (x, y), yaw, distance - AT_RIM, box, others, margins[0]):
                    continue
                way = ways.to((x, y))
                if way is None or over(way, box) and not beside(robot, box):
                    continue
                this += float(np.linalg.norm(np.diff(way, axis=0), axis=1).sum()) - math.dist(robot[:2], (x, y))
                if this < cost:
                    best, cost = (x, y, yaw), this
    return best


def place_to_stand(room, robot, marker, others, not_from=None, under=BESIDE):
    """(x, y, yaw) before the marker, facing it, or None. others: markers it must not stand on or drive over,
    except those it stands at now, nearer than `under`. not_from: (x, y), it has to be another side of the marker than there."""
    everything, others = others, [m for m in others if distance_to(m, robot) >= under]
    best, cost, ways = None, math.inf, Ways(room, robot, others)
    sides = cv2.minAreaRect(np.array(marker.outline, np.float32))[2] if marker.kind == CONTAINER and marker.outline else None
    usual, near, far, _ = STAND[marker.kind]
    distances = DISTANCES if marker.kind == CONTAINER else (usual,)
    places = [(math.radians(a), d) for a in range(0, 360, 10) for d in distances]
    towards_robot = math.atan2(robot[1] - marker.y, robot[0] - marker.x)
    now = math.dist(robot[:2], (marker.x, marker.y)) - edge_of(marker, towards_robot)
    if near <= now <= far:                                      # it only has to turn
        places.append((towards_robot, now))
    if not_from is not None:
        there = math.atan2(not_from[1] - marker.y, not_from[0] - marker.x)
        places = [p for p in places if abs(math.remainder(p[0] - there, math.tau)) >= OTHER_SIDE]
    for direction, distance in places:                          # from the marker to the robot
        c, s = math.cos(direction), math.sin(direction)
        edge = edge_of(marker, direction)
        if distance == usual:
            distance -= nearer(marker, direction)
        x, y = marker.x + (edge + distance) * c, marker.y + (edge + distance) * s
        at_edge = marker.x + (edge + AT_THING) * c, marker.y + (edge + AT_THING) * s
        if not room.fits(x, y) or not room.clear((x, y), at_edge):
            continue
        way = ways.to((x, y))
        if way is None or over(way, marker) and not beside(robot, marker):
            continue
        this = float(np.linalg.norm(np.diff(way, axis=0), axis=1).sum())
        if sides is not None:                                   # square to a side of the container is better
            this += 0.1 * abs(math.sin(2 * (direction - math.radians(sides))))
        if under < BESIDE and any(distance_to(m, (x, y)) < TURNS for m in everything):
            this += NARROW
        if this < cost and (marker.kind != CONTAINER or last_bit_free(room, (x, y), marker, everything)):
            best, cost = (x, y, math.remainder(direction + math.pi, math.tau)), this
    return best


def way_out(room, robot, place, others):
    """(x, y) near the robot where none of the others is beside it any more, rather towards `place`. None if there is none."""
    def free(x, y):
        return room.fits(x, y) and room.clear(robot, (x, y)) and all(distance_to(m, (x, y)) >= BESIDE + 0.02 for m in others)

    def goes_there(x, y):                       # not nearer to anything on the way than now, or than it needs
        half = (robot[0] + x) / 2, (robot[1] + y) / 2
        return all(distance_to(m, half) >= min(TURNS, distance_to(m, robot)) for m in others)
    places = [(robot[0] + r * math.cos(a), robot[1] + r * math.sin(a)) for r in np.arange(0.04, 0.45, 0.04)
              for a in np.arange(0, math.tau, math.tau / 24)]
    cost = lambda p: math.dist(p, robot[:2]) + 0.3 * math.dist(p, place[:2])
    return next((tuple(map(float, p)) for p in sorted(places, key=cost) if free(*p) and goes_there(*p)), None)


def can_be_put_away(room, robot, thing, markers, under=BESIDE):
    """Before anything is gripped: '' if the thing and then a container can be reached, else what cannot."""
    others = [m for m in markers if m.id != thing.id]
    stand = robot if in_front(room, robot, thing) else place_to_stand(room, robot, thing, others, None, under)
    if stand is None:
        return 'the object'
    start = stand[:3]                          # there it grips
    for box in containers_near(markers, thing):
        more = [m for m in others if m.id != box.id]
        if in_front(room, start, box, more) or place_to_stand(room, start, box, more, None, under):
            return ''
    return 'any container'


def seen_near(depth, K, pulses, point, reach=SEEN_OFF):
    """(x, y) in base_link of the thing in a depth image that lies nearest to `point`, None if there is none."""
    try:
        finds = find_things(View(depth.astype(float), K, pulses))
    except NoFloor:
        return None
    away = lambda f: math.dist(f.center, point[:2])
    near = [f for f in finds if f.kind == OBJECT and f.height >= LOWEST and not f.cut_off and away(f) < reach]
    return tuple(map(float, min(near, key=away).center)) if near else None


def not_there(depth, K, pulses, box, others, robot):
    """Does the depth image show the floor where the map has this container? others: outlines of the other ones."""
    try:
        return only_floor((box.x, box.y), box.outline, others, View(depth.astype(float), K, pulses), robot)
    except NoFloor:
        return False


class Watch:
    """While the robot drives to an object: the camera stays on it, as with "Grip Object", and corrects where it is."""
    ANEW = 0.01          # m: less is not worth a correction
    SAME_TIME = 0.04     # s between an image and the servo positions used for it
    CALM = 20.0          # servo steps the arm may move around that time
    SETTLE = 1.0         # s after arriving until the arm looks at it and has seen it once more, at most

    def __init__(self, chain, thing, goal):
        """goal: (x, y, yaw) in odom, m, where the robot will stand."""
        self.goal = OdomPose(1000.0 * goal[0], 1000.0 * goal[1], goal[2])
        self.chain, self.put, self.off = chain, chain.put_into, None         # off: (x, y) in odom, m, None: not seen yet
        self.first = chain.in_odom([(thing.x, thing.y)])[0]
        self.target = Target((0.0, 0.0, 0.0), self.put.odometry.pose)
        self.target.point = (*map(float, 1000.0 * self.first), geo.FLOOR_Z + thing.height * 500.0)
        self.used = 0.0                        # time of the newest image that was looked at

    def run(self, imaging, opening, ended):
        """As a part of an action of the arm, until `ended` is set and the arm looks at the object. Then it is near `imaging`."""
        grip, looker, odometry = self.chain.grip, self.put.looker, self.put.odometry
        goal, start = np.array(imaging, float), np.array(grip.mover.arm, float)
        # The camera follows it from the first moment. Only if the arm would touch something from here, it first goes another way
        q, error = geo.look_at(aside(self.target.in_base(odometry.pose)), odometry.K, goal[:4], start=start[:4])
        if error >= MAX_ERROR or geo.collision([*q, goal[4]]):
            q = goal[:4]
        if not follows_freely(start, [*q, start[4]], opening, grip.floor_z()):
            goal[:4] = q
            grip.travel(goal if safe_way(start, goal, imaging, opening, grip.floor_z()) is not None else imaging, opening,
                        exact=False, settle=False)
        on_end, stopped = looker.on_end, []
        odometry.aim_at(self.target, putting=False)
        looker.on_end, looker.beyond, looker.widest = stopped.append, 1000.0 * SHORTFALL, ASIDE
        samples, end = deque(maxlen=50), None
        try:
            looker.start(inside_grip=True)
            while end is None or time.monotonic() < end and not (looker.settled and self.used > end - self.SETTLE):      # one more look
                grip.mover.check_stop()
                if stopped:
                    raise Refused(f'the arm stopped looking, {stopped[0]}')
                if end is None and ended.is_set():
                    end = time.monotonic() + self.SETTLE
                samples.append((time.monotonic(), np.array(odometry.pulses, float), odometry.pose))
                self.look(samples)
                time.sleep(0.02)
        finally:
            looker.on_end = lambda reason: None
            looker.stop('driving ended')
            looker.on_end, looker.beyond, looker.widest = on_end, 0.0, None
            odometry.stop()
            grip.joints.pause()                # the looker has given the sliders back, the action goes on
            grip.mover.started = False         # the arm was moved by the looker
        grip.mover.start()
        if self.off is not None:
            grip.node.get_logger().info(f'{NAME}: on the way it was seen {100 * math.hypot(*self.off):.0f} cm beside its place in the map')

    def image_time(self):
        """time.monotonic() when the newest depth image was taken, by its stamp: it arrives later."""
        message, now = self.chain.click.depth_msg, time.monotonic()
        if message is not None:
            stamp = message.header.stamp
            age = time.time() - stamp.sec - stamp.nanosec * 1e-9
            if 0.0 <= age < 0.5:
                return now - age
        return now - self.put.odometry.depth_age()

    def look(self, samples):
        """In the newest image, if it is known how robot and arm stood then, and neither moved fast."""
        chain, odometry = self.chain, self.put.odometry
        depth, taken = chain.click.newest_depth(), self.image_time()
        if depth is None or taken <= self.used + 0.01:
            return
        when, pulses, pose = min(samples, key=lambda s: abs(s[0] - taken))
        around = [s[1] for s in samples if abs(s[0] - taken) < 0.1]
        if abs(when - taken) > self.SAME_TIME or np.ptp(around, axis=0).max() > self.CALM or abs(odometry.twist[2]) > TURNS_SLOWLY:
            return
        self.used = taken
        mapped = Target((0.0, 0.0, 0.0), pose)              # from there, so that one wrong image does not lead away from it
        mapped.point = (*(1000.0 * self.first), self.target.point[2])
        place = chain.calculate(seen_near, np.asarray(depth, np.uint16), odometry.K, pulses, mapped.in_base(pose))
        if place is None:
            return
        x, y, _ = base_to_odom((*place, 0.0), pose)
        off = np.array([x, y]) / 1000.0 - self.first
        if 1000.0 * math.hypot(*off) < SEEN_OFF and (self.off is None or math.dist(off, self.off) > self.ANEW):
            self.off = tuple(map(float, off))
            self.target.point = (x, y, self.target.point[2])


class Beside:
    """How far a place before a box is beside where it was in odom when the robot set off: the lidar corrects the mark of the box
    meanwhile (search/memory.py, follow()), and the odometry is up to 10 % off. On 2026-12-30 the robot stood 4 - 9 cm too near to
    the box after three of nine drives, and did not see its rim from there."""
    LATELY, ANEW, MOST = 1.5, 0.03, 0.15          # s: the middle of so long counts, the place in the map jumps for moments. m, m

    def __init__(self, chain, box, place, follows=True):
        self.chain, self.box, self.place, self.follows = chain, box, place, follows
        self.first, self.lately, self.told = np.array(chain.pose_in_odom(place)), deque(), np.zeros(2)
        self.lock = threading.Lock()           # the driver asks, and the thread that moves the arm

    def off(self):
        """(x, y) in odom, m."""
        with self.lock:
            return self.measure()

    def measure(self):
        now, box = time.monotonic(), self.box
        if not self.follows:
            return 0.0, 0.0
        try:
            seen = self.chain.now(box)
            x, y, _ = self.chain.pose_in_odom((self.place[0] + seen.x - box.x, self.place[1] + seen.y - box.y, self.place[2]))
        except (Refused, TypeError):
            return tuple(map(float, self.told))
        self.lately.append((now, x - self.first[0], y - self.first[1]))
        while now - self.lately[0][0] > self.LATELY:
            self.lately.popleft()
        off = np.median(np.array(self.lately)[:, 1:], axis=0)
        if self.ANEW < math.dist(off, self.told) and np.hypot(*off) < self.MOST:
            self.told = off
        return tuple(map(float, self.told))

    def pose(self):
        x, y = self.off()
        return float(self.first[0] + x), float(self.first[1] + y), float(self.first[2])


def follows_lidar(box):
    """Does the search correct its mark with the lidar?"""
    return box.kind == CONTAINER and is_box(box) and box.height >= lidar_box.LOWEST


def followed(start, goal):
    """Servos 1 - 4 every 0.1 s when the looker takes the arm to `goal`: every servo as fast as it can, not all arriving together."""
    start, goal = np.asarray(start, float)[:4], np.asarray(goal, float)[:4]
    follow, way = Tracking(start, ArmLooker.SPEED, ArmLooker.OMEGA, ArmLooker.ACCEL, ArmLooker.JERK, ArmLooker.BRAKE), []
    while len(way) < 40 and (not way or np.abs(way[-1] - goal).max() > 4.0):
        way.append(follow.step(goal, np.zeros(4), 0.1).copy())
    return way


def follows_freely(start, goal, opening, floor_z):
    """Does the arm touch nothing of the robot and not the floor on that way?"""
    if geo.tip_position(start, opening)[2] < floor_z + 60:   # up first, something may be beside it
        return False
    reach = geo.tip_offset(opening)[0]
    return not any(geo.collision([*q, start[4]], reach, floor_z) for q in followed(start, goal))


def alike(a, b):
    """Arguments of a calculation that lead to the same result, as good as it matters: nothing has moved by 2 cm."""
    if isinstance(a, Room):
        return isinstance(b, Room)
    if isinstance(a, Marker):
        return isinstance(b, Marker) and a.kind == b.kind and alike((a.x, a.y, a.height), (b.x, b.y, b.height))
    if isinstance(a, (list, tuple)):
        return isinstance(b, (list, tuple)) and len(a) == len(b) and all(map(alike, a, b))
    if isinstance(a, (float, np.floating)):
        return isinstance(b, (float, np.floating)) and abs(a - b) < 0.02
    return a == b


class Ahead:
    """What will be needed next is calculated while the arm still closes the gripper, or lets go. On 2026-12-30 the robot stood 1 s after
    each grip, and 0.7 s after each object it had put in, only to find out where to go."""
    FRESH = 6.0              # s, the map may have changed

    def __init__(self, calculate):
        self.calculate, self.done, self.thread = calculate, [], None

    def begin(self, work, failed=lambda e: None):
        """work(): in a thread of its own, calls get() with what will be asked for."""
        if self.thread is not None and self.thread.is_alive():
            return

        def run():
            try:
                work()
            except Exception as e:             # it is calculated when it is needed, then
                failed(e)
        self.thread = threading.Thread(target=run, daemon=True)
        self.thread.start()

    def get(self, function, *args):
        thread = self.thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(2.0)                   # it is about to have it
        now = time.monotonic()
        self.done = [d for d in self.done if now - d[0] < self.FRESH]
        for _, of, given, result in self.done:
            if of is function and alike(given, args):
                return result
        result = self.calculate(function, *args)
        self.done = [*self.done, (time.monotonic(), function, args, result)]
        return result


class IntoClosest:
    PERIOD = 0.1

    def __init__(self, store, source, nav_driver, grip_widget, click, actions, mapping):
        """click: the ClickTargetWidget (depth image, camera, rim at a pixel). actions: KeyboardActions, which starts, watches and
        stops "Put into / behind"."""
        self.store, self.source, self.nav, self.grip = store, source, nav_driver, grip_widget
        self.click, self.actions, self.mapping = click, actions, mapping
        self.cancelled, self.reason = threading.Event(), ''
        self.thread = None
        self.text, self.doing = '', lambda: ''
        self.note = ''                         # what went differently: another object or container
        self.outcome = ''                      # of the newest one: DONE, NOT_GRIPPED, NOT_PUT, STOPPED or PAUSED
        self.gripped = None                    # marker of what it has gripped
        self.box, self.stood = None, None      # the container that was tried last, and from where. None: none could be reached
        self.hold_off = lambda: ''             # why it must not go on driving now
        self.planner = Planner()               # the app gives it one with a process of its own
        self.spot_driver = None                # drives while the arm works (drive/spot_driver.py)
        self.seen_at = None                    # tracking.Target: the object where the camera has seen it on the way
        self.last_pose = None                  # of "Move to pose" when this ended
        self.doubted = set()                   # ids of containers at which it did not work: the others first
        self.no_way = False                    # nothing was gripped, or put in, because things lie before the containers
        self.known = {}                        # id: container that was in the map since something was to be gripped
        self.blocked = False                   # the newest grip ended as a servo was blocked on the way down
        self.wrong = []                        # rad in the map: closing directions that were blocked
        self.rims = []                         # [(marker, [mm], [mm])]: how high the rims of containers were measured, and see wall_of()
        self.wall = None                       # mm, the newest one
        self.steps, self.put_into = STEPS, None          # put_into: grip/put_into.py, for the way in one go
        self.ahead = Ahead(self.calculate)
        self.next_thing = lambda: None         # the marker that is probably gripped after this one, "Tidy area" knows it

    # ------------------------------------------------------------------ for the user interface

    @property
    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self, marker, clears=False):
        """marker: the object. clears: it is gripped although no container can be reached. Raises Refused if it cannot start."""
        if self.grip.held is not None:
            raise Refused('There is an object in the gripper, put it down first')
        if self.mapping.mode == '3D' and self.mapping.state != 'idle':
            raise Refused('Not during a 3D mapping: it needs the arm')
        if marker.kind != OBJECT:
            raise Refused('That is not an object')
        if not containers_near(self.markers(), marker):
            raise Refused('There is no container in the map')
        self.known = {}
        self.launch(lambda: self.put(self.take(marker, clears)))

    def carry(self, thing, skip=(), not_from=None):
        """Only the second half, with what is held already. thing: its marker, skip: ids of containers not to try,
        not_from: (id of the only container to try, (x, y) where the robot stood the last time)."""
        self.needs_something_held()
        self.launch(lambda: self.put(thing, skip, not_from))

    def set_down(self, x, y):
        """Drives to this place of the map and puts what is held on the floor there."""
        self.needs_something_held()
        self.launch(lambda: self.put_on_floor(Marker(0, OBJECT, x, y)))

    def needs_something_held(self):
        if self.grip.held is None:
            raise Refused('There is nothing in the gripper')

    def look_out(self, place, arm):
        """Drives to the place (x, y, yaw), the arm (servos 1 - 5) is held as wanted there."""
        self.launch(lambda: self.drive('the place to look from', place, arm, self.markers()))

    def launch(self, work):
        if self.running:
            raise Refused(f'"{NAME}" is running already')
        self.nav.check(None)
        if self.grip.busy.locked():
            raise Refused('The arm is busy')
        self.cancelled.clear()
        self.text, self.doing, self.note, self.outcome, self.no_way = 'starting ...', lambda: '', '', '', False
        self.thread = threading.Thread(target=self.run, args=(work,), daemon=True)
        self.thread.start()

    def stop(self, reason='stopped', wait=False):
        """wait: until the arm and the chassis are free."""
        if not self.running:
            return
        self.reason = reason
        self.cancelled.set()
        self.nav.stop(reason)
        if wait and threading.current_thread() is not self.thread:
            self.thread.join(5.0)

    def status(self):
        """'' if a later "Move to pose" has more to say."""
        if not self.running and (not self.text or self.nav.pose is not self.last_pose):
            return ''
        now = self.doing() if self.running else ''
        return f'{NAME}: {self.text}' + (f' {now}' if now else '')

    # ------------------------------------------------------------------ the chain

    def goes_on(self, on):
        """on: another drive follows at once, which begins with backing off from the container. Else see back_off()."""
        if self.put_into is not None:
            self.put_into.leaves_backing_off = bool(on) and self.steps >= 4
            self.put_into.letting_go = (lambda back: self.think_ahead(lambda: self.think_of_next(back))) if on else lambda back: None

    def run(self, work):
        outcome = NOT_GRIPPED
        try:
            work()
            outcome, self.text = DONE, f'done.{self.note}'
        except Paused as e:
            outcome, self.text = PAUSED, f'interrupted: {e}.' + self.still_held() + self.note
        except Ended:
            outcome = STOPPED
            self.text = f'stopped ({self.reason}).' + self.still_held() + self.note
        except Exception as e:
            self.text = f'ended: {str(e) or type(e).__name__}.' + self.still_held() + self.note
            outcome = NOT_GRIPPED if self.grip.held is None else NOT_PUT
        finally:
            self.outcome = outcome
            self.nav.avoid([])
            self.last_pose = self.nav.pose
            self.grip.node.get_logger().info(f'{NAME}: {self.text}')

    def still_held(self):
        return ' The object is still in the gripper.' if self.grip.held is not None else ''

    def take(self, thing, clears=False):
        """Returns what it has gripped: the thing, or the one that lies beside its place if there is nothing."""
        self.boxes()
        self.blocked, self.wrong = False, []
        self.check_containers(thing, clears)
        self.seen_at = None
        thing = self.go_to(thing, 'the object')
        self.text = 'gripping the object.'
        gripped = [thing]
        first = self.try_to_grip(gripped)
        if self.grip.held is None and first is not None:       # it lies a bit beside now, or needs another grip
            self.grip.node.get_logger().info(f'{NAME}: not gripped, {first}. Once more, with a new image')
            self.seen_at = None
            try:
                again = self.try_to_grip(gripped)
            except (Refused, ArmRefused) as e:
                again = str(e)
            if self.grip.held is None:
                again = again or str(self.grip.status.object).rstrip('.')
                raise Refused(again if again == first else f'{first}. Then once more: {again}')
        if self.grip.held is None:
            raise Refused(str(self.grip.status.object).rstrip('.') or 'not gripped')
        self.gripped = gripped[0]
        self.store.forget_marker(self.gripped.id)
        return self.gripped

    def try_to_grip(self, gripped):
        """Returns why it was not gripped if a new image may help, else None. gripped: see grip_it()."""
        self.blocked = False
        try:
            self.with_the_arm(menu.GRIP, lambda: self.grip_it(gripped))
        except Blocked as e:
            self.blocked = True
            self.wrong.append(math.radians(e.closing_deg) + self.robot()[2])
            return str(e)
        except WrongWay as e:
            return str(e)
        if self.grip.held is None and self.steps >= 2 and self.grip.empty_reason:
            return str(self.grip.status.object).rstrip('.')
        return None

    def right_way(self, thing, plan):
        """Can this grip be tried? A long thing is only gripped across: on 2026-12-29 the fingers came down on a mouse. Not again as it
        was blocked. What lies elsewhere does not matter."""
        if math.dist(plan.top[:2], self.in_base(thing)[0]) > SEEN_OFF:
            return True
        closing, along = math.radians(plan.closing_deg) + self.robot()[2], long_side(thing)
        return (along is None or between(closing, along) >= ACROSS) and all(between(closing, w) >= ELSE for w in self.wrong)

    def grip_it(self, gripped):
        thing = gripped[0]
        self.grip.allowed = lambda plan: self.right_way(thing, plan)
        self.grip.matters = lambda top: math.dist(top[:2], self.place_of(thing)[:2]) < MATTERS
        self.grip.on_closing = lambda: self.think_ahead(lambda: self.think_of_container(gripped[0]))
        try:
            self.grip_the_right_way(gripped)
        finally:
            self.grip.allowed = self.grip.matters = lambda _: True
            self.grip.on_closing = lambda: None

    def think_ahead(self, work):
        self.ahead.begin(work, lambda e: self.grip.node.get_logger().info(f'{NAME}: not calculated ahead: {str(e) or type(e).__name__}'))

    def think_of_container(self, thing):
        """The gripper closes on the thing: where will the robot drive then?"""
        room, start = self.room(), self.robot()
        for box in self.in_order(thing, containers_near(self.boxes(), thing)):
            if self.place_before(room, start, box, [m for m in self.markers() if m.id != thing.id and not same(m, box)]) is not None:
                return

    def think_of_next(self, back):
        """The arm lets go, then the robot backs off so far (m): what next?"""
        thing = self.next_thing()
        if thing is None:
            return
        x, y, yaw = self.robot()
        room, start = self.room(), (x - back * math.cos(yaw), y - back * math.sin(yaw), yaw)
        self.ahead.get(can_be_put_away, room, start, thing, self.markers(), self.under())
        others = [m for m in self.markers() if m.id != thing.id]
        if not in_front(room, start, thing, others):
            self.ahead.get(place_to_stand, room, start, thing, others, None, self.under())

    def under(self):
        return BESIDE if self.steps < 2 else UNDER

    def in_order(self, thing, boxes, crooked=()):
        """The containers, the one to try first at the beginning."""
        return sorted(boxes, key=lambda m: (m.id in crooked, m.id in self.doubted, self.gone(m)))

    def place_before(self, room, start, box, others, not_from=None):
        """Where the robot stands before a container, (x, y, yaw) or None. Square to a box, as "Put into" drives on: at an angle, things may
        be in its way."""
        if self.steps >= 2 and is_box(box):
            return self.ahead.get(place_before_box, room, start, box, others, not_from, (PASSING, UP_TO))
        return self.ahead.get(place_to_stand, room, start, box, others, not_from, self.under())

    def place_of(self, thing):
        """Where it lies in base_link, mm: as seen on the way, else as in the map."""
        if self.seen_at is not None:
            return self.seen_at.in_base(self.put_into.odometry.pose)
        return (*self.in_base(thing)[0], geo.FLOOR_Z + thing.height * 500.0)

    def grip_the_right_way(self, gripped):
        """Runs as an action of the arm. gripped: [the object], replaced if another one is taken."""
        grip, thing = self.grip, gripped[0]
        grip.empty_reason = ''
        if self.seen_at is not None and grip.drive_closer is not None:           # over it before the image is taken
            ahead, left = np.array(self.seen_at.in_base(self.put_into.odometry.pose)[:2]) / 1000.0
            robot = self.robot()
            near = nearer(thing, math.atan2(robot[1] - thing.y, robot[0] - thing.x))
            best = GOAL[0] - near, GOAL[1]
            if near and abs(ahead - best[0]) > 2 * EXACT or 1000.0 * math.dist((ahead, left), best) > GRIP_BESIDE:
                grip.node.get_logger().info(f'{NAME}: {100 * math.dist((ahead, left), best):.0f} cm beside the best place to grip')
                grip.mover.start()
                ok, why = grip.drive_closer.drive(self.seen_at, near)
                grip.mover.check_stop()
                if why == JOYSTICK:
                    raise Refused(JOYSTICK)
        if self.steps < 2 or not self.stands_still() or not grip.arm_waits_near_imaging():
            grip.go_imaging()
        point = self.place_of(thing)
        for last in (False, True):
            grip.find_grips()
            try:
                index = object_at(grip, self.click, point, OFF_OBJECT)
                break
            except NothingThere:                       # neither by its height nor by its color
                index = None
                if last or not is_hidden(grip, self.click, point):
                    break
        if index is None:
            self.store.forget_marker(thing.id)
            gone = 'Nothing lies at the place of the object, it was taken out of the map'
            try:
                index, away = only_one_near(grip, self.click, point)
            except ArmRefused as e:
                raise Refused(f'{gone}; {e}')
            gripped[0] = self.entry_at(grip.plans[index].top, thing)
            self.note += f' {gone}; the only other one near it was used instead, {away / 10:.0f} cm away.'
        grip.select.value = index
        if grip.plans[index].problem == WRONG_WAY:
            raise WrongWay(f'not gripped, {WRONG_WAY}' + ' or as it was blocked' * bool(self.wrong))
        grip.grip()

    def stands_still(self, seconds=1.5):
        """Waits until the robot does. False if it is not known."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            twist = getattr(self.spot_driver.odometry, 'twist', None) if self.spot_driver is not None else None
            if twist is None:
                return False
            if max(abs(twist[0]), abs(twist[1])) < 3.0 and abs(twist[2]) < 0.02:
                return True
            time.sleep(0.03)
        return False

    def entry_at(self, top, instead_of):
        """The entry of the map for the object with this top (base_link, mm). Without one: a marker that is not in the map."""
        x, y = map(float, to_map([top[:2]], self.robot())[0])
        markers = [m for m in self.markers() if m.kind == OBJECT and distance_to(m, (x, y)) < ITS_ENTRY]
        return min(markers, key=lambda m: distance_to(m, (x, y)), default=replace(instead_of, x=x, y=y))

    def put_on_floor(self, place):
        """place: a marker that is not in the map."""
        for _ in range(2):                     # its place in the map may be corrected on the way. The second time it only checks
            self.go_to(place, 'a free place')
        self.text = 'putting it down.'
        grip = self.grip

        def put_down():
            grip.mover.start()
            if not grip.is_holding():
                raise Refused(f'nothing to put down: {grip.empty_reason}')
            xy = self.in_base(place)[0]
            for turned in (0, 30, -30, 60, -60, 90):             # else the arm may touch the robot
                plan = plan_place(grip.held, np.array(xy), grip.config['correction_mm'], wrist=grip.mover.arm[4],
                                  closing_deg=grip.held.closing_deg + turned)
                if not plan.problem:
                    break
            if plan.problem:
                raise Refused(plan.problem)
            grip.set_down(plan)
            grip.go_imaging()                  # the search sees it there
        self.with_the_arm(menu.PUT_NOW, put_down)

    def put(self, thing, skip=(), not_from=None):
        """skip, not_from: see carry()."""
        if self.grip.held is not None and thing.size:          # how it is let go depends on it
            self.grip.held.grip['length'] = 1000.0 * max(thing.size)
        box, tried, why = None, set(skip), 'there is no container in the map any more'
        crooked = set()                        # only at an angle: after all the others
        self.box = self.stood = None
        while box is None:
            left = [m for m in containers_near(self.boxes(), thing) if m.id not in tried]
            if not_from is not None:
                left = [m for m in left if m.id == not_from[0]]
            if not left:
                self.no_way = bool(tried) and not skip and not_from is None
                raise Refused(why)
            left = self.in_order(thing, left, crooked)
            self.box = left[0]
            try:
                if self.steps >= 3 and self.put_into is not None and not_from is None and left[0].id not in crooked:      # a second try is a careful one
                    self.stood = self.robot()[:2]
                    if self.in_one_go(left[0]):
                        self.doubted.discard(left[0].id)
                        return
                box = self.go_to(left[0], 'the container', None if not_from is None else not_from[1],
                                 square=not_from is None and left[0].id not in crooked)
            except NoSquarePlace as e:
                self.box = None
                if not crooked:
                    self.not_the_closest(str(e))
                crooked.add(left[0].id)
                self.grip.node.get_logger().info(f'{NAME}: {e}')
            except Unreachable as e:
                self.box = None
                tried.add(left[0].id)
                first = len(tried) == len(skip) + 1
                why = str(e) if first else f'none of the containers can be reached, the last one: {e}'
                if first and not_from is None:
                    self.not_the_closest(str(e))
        self.box, self.stood = box, self.robot()[:2]
        self.grip.node.get_logger().info(f'{NAME}: into the container at x {box.x:.2f} m, y {box.y:.2f} m, {box.height * 100:.0f} cm high. '
                                         'The robot is at x {:.2f} m, y {:.2f} m, {:.2f} rad'.format(*self.robot()))
        try:
            pixel = self.look_for(box)
            stands, self.wall, walls = self.put_into and self.put_into.odometry.pose, None, self.walls() if self.steps >= 3 else None
        except NotThere as e:                  # seen on 2026-12-29: seven times to a box that was none
            self.known.pop(box.id, None)
            self.store.forget_marker(box.id)
            self.note += f' {e}, it was taken out of the map.'
            self.grip.node.get_logger().info(f'{NAME}: {e}, it was taken out of the map')
            self.box = self.stood = None
            return self.put(thing, tuple(tried), None)
        except Refused:
            self.doubted.add(box.id)
            if self.gone(box):                 # it really is not there
                self.known.pop(box.id, None)
            raise
        self.text = 'putting it in.'
        result = self.do(menu.PUT_INTO, pixel)
        if walls is not None and self.put_into is not None and self.put_into.rim is not None and self.grip.held is None:
            self.wall = self.put_into.from_pose(stands).wall_at(walls[0], WALL)             # the lidar saw it from where it stood and looked
            self.note_rim(box)
        if self.grip.held is not None:
            self.doubted.add(box.id)
            self.no_way = box.id in crooked    # it was tried at an angle, as things lie before all sides of all containers
            raise Refused(result.rstrip('.') or 'not put in')
        self.doubted.discard(box.id)

    def in_one_go(self, box):
        """Drives to the container and puts it in without stopping. False: the rim was not seen on the way, it stands before the
        container then. Or it has not set off: to one whose rim was not measured before only on a short, straight way with room to turn."""
        self.check()
        self.wait_for_the_arm()
        room, box, start = self.room(), self.now(box), self.robot()
        others = [m for m in self.markers() if not same(m, box)]
        place = self.place_before(room, start, box, others)
        height = self.rim_height(box) if follows_lidar(box) else None
        if place is None or math.dist(start[:2], place[:2]) >= (SHORT if height is None else LONG) or \
                height is None and not room_to_turn(room, start, place, box, others):
            return False
        if height is not None:
            box = replace(box, height=height / 1000.0)
        rim, arm = self.rim_from(box, place, start), self.looking_at(box, place)
        if height is not None:                 # the mark is where the lidar sees the wall, see at_wall()
            off = -float(np.median(self.rims_of(box)[2]))
            rim = rim.moved(shift=(math.cos(rim.direction) * off, math.sin(rim.direction) * off))
        self.grip.node.get_logger().info(f'{NAME}: into the container in one go, from ' + '({:.2f}, {:.2f}, {:.2f}) past '.format(*start) +
                                         '({:.2f}, {:.2f}, {:.2f})'.format(*place))
        self.text, self.last_image, self.arm_was, self.wall = 'putting it in.', time.monotonic(), None, None
        done, always, there = [], self.obstacles(others, box), Beside(self, box, place, follows_lidar(box)).pose
        self.with_the_arm(menu.PUT_INTO, lambda: done.append(self.put_into.on_the_way(
            rim, there, arm, lambda: self.rim_on_the_way(box, place), always, is_box(box), None if height is None else lambda rim, pose: self.at_wall(box, rim, pose))))
        if done[0] and 'by the lidar' not in self.put_into.unseen:
            self.note_rim(box)
        self.stood = self.robot()[:2]
        self.grip.node.get_logger().info(f'{NAME}: the rim on the way: ' + (' | '.join(self.put_into.unseen[-4:]) or 'seen at once'))
        if self.put_into.note:
            self.note += self.put_into.note
        if not done[0]:
            self.grip.node.get_logger().info(f'{NAME}: the rim was not seen on the way, looks standing still')
        return done[0]

    def note_rim(self, box):
        """The camera has just measured it. With a flap that stands up it has to look every time."""
        rim, old = self.put_into.rim, self.rims_of(box)
        self.rims = [r for r in self.rims if r is not old]
        if rim.highest - rim.height < FLAP:
            heights, walls = old[1:] if old else ([], [])
            self.rims.append((box, [*heights, rim.height][-3:], [*walls, *[self.wall] * (self.wall is not None)][-3:]))

    def rims_of(self, box):
        return next((r for r in self.rims if same(r[0], box)), None)

    def rim_height(self, box):
        """mm, None if it is not known well enough to put something in without an image. The mark says up to 4 cm less. The sides of a box are
        not equally high: the highest."""
        known = self.rims_of(box)
        return max(known[1]) if known is not None and known[2] else None

    def walls(self):
        """(points of the lidar (n, 2) in base_link, mm, s since they were measured), None without current ones."""
        scan = self.source.scan
        if scan is None:
            return None
        age = time.time() - scan.header.stamp.sec - scan.header.stamp.nanosec * 1e-9 + lidar_box.LATE
        return (1000.0 * lidar_box.points(scan.ranges, scan.angle_min, scan.angle_increment), age) if 0.0 <= age < 0.5 else None

    def wall_of(self, rim, pose):
        """How far behind the rim, as it was seen from `pose`, the lidar sees the wall below it now, mm. None if there is none."""
        walls, twist = self.walls(), getattr(self.put_into.odometry, 'twist', None)
        if walls is None or twist is None or abs(twist[2]) > TURNS_SLOWLY:
            return None
        return self.put_into.from_here(rim, pose).wall_at(walls[0] - np.multiply(twist[:2], walls[1]), WALL)      # the robot has driven on since

    def at_wall(self, box, rim, pose):
        """The rim (seen from `pose`) where the lidar sees the front of the box now, None if it does not. The camera sees the rim further away
        than the lidar the wall, 23 mm on 2026-12-30, and the arm is adjusted to the camera: as far as when the camera saw it, then."""
        off = self.wall_of(rim, pose)
        if off is None:
            return None
        off -= float(np.median(self.rims_of(box)[2]))
        return rim.moved(shift=(math.cos(rim.direction) * off, math.sin(rim.direction) * off))

    @staticmethod
    def rim_from(box, place, robot):
        """The rim of the container as the map has it, on the side of `place`, seen from the robot (mm)."""
        towards = place[2]
        c, s = math.cos(towards), math.sin(towards)
        outline = np.array(outline_of(box), float) - place[:2]
        ahead, left = 1000 * (outline @ (c, s)), 1000 * (outline @ (-s, c))
        front, deep, high = ahead.min(), max(60.0, np.ptp(ahead)), box.height * 1000.0
        rim = Rim(high, high, (front, 0.0), 0.0, deep, 0.0, line=tuple((front, y, high) for y in np.linspace(left.max(), left.min(), 9)),
                  ends=(max(20.0, left.max()), max(20.0, -left.min())))
        x, y = to_base([place[:2]], robot)[0]
        return rim.moved(place[2] - robot[2], (x, y))

    def rim_on_the_way(self, box, place):
        """(Rim, pose in odom when the image was taken) in the newest depth image, None without a new one or without the rim."""
        taken, put = self.click.depth_time, self.put_into
        if taken <= self.last_image or put.arm_there is None or taken < put.arm_there + 0.1:
            return None
        self.last_image = taken
        then, depth, pulses = put.pose_at_image(), self.click.newest_depth(), self.grip.mover.read()
        if self.arm_was is None or np.abs(np.asarray(pulses) - self.arm_was[0]).max() > STILL:
            self.arm_was = np.asarray(pulses), time.monotonic()
        if depth is None or taken < self.arm_was[1]:            # it still swung when the image was taken
            return None
        twist = getattr(put.odometry, 'twist', None)
        if twist is not None and abs(twist[2]) > TURNS_SLOWLY:
            put.unseen.append('it turns too fast')
            return None
        depth = np.where(depth < HELD_THINGS, 0, depth).astype(float)
        c, s, x, y = (self.source.correction()[i][j] for i, j in ((0, 0), (1, 0), (0, 3), (1, 3)))
        a, b = then.x / 1000.0, then.y / 1000.0
        robot = c * a - s * b + x, s * a + c * b + y, then.yaw + math.atan2(s, c)
        middle, front = np.asarray(self.in_base(box, robot))
        left, high = np.array([-front[1], front[0]]) / max(1.0, math.hypot(*front)), box.height * 1000.0
        size = depth.shape[1], depth.shape[0]
        scale = size[0] / self.size()[0]
        why = 'the container is not in the image'
        for below in BELOW:
            for aside in BESIDE_FRONT:
                pixel = geo.project((*(front + aside * left), geo.FLOOR_Z + max(5.0, high - below)), pulses, self.click.K)
                if pixel is None or not (0 <= pixel[0] * scale < size[0] and 0 <= pixel[1] * scale < size[1]):
                    continue
                try:
                    rim = find_rim(*pixel, depth, self.click.K, pulses, image_size=self.size())
                except NoRim as e:
                    why = str(e)
                    continue
                camera = geo.camera_pose(pulses)[:3, 3]
                if math.dist(camera, (*rim.point[:2], geo.FLOOR_Z + rim.height)) < HELD_THINGS + CUT_OFF:
                    why = 'so near that its top may be cut off with the held object'
                    continue
                if self.is_rim_of(rim, box, front, FRONT_OFF, robot):
                    if box.source != MANUAL and len(box.outline) > 2 and self.shows_floor(depth, pulses, box, robot):
                        why = 'there is floor where it should be'         # the rim of another one
                        break
                    if is_box(box):                             # where the way is known to be free, not where it was measured
                        aim = np.asarray(self.in_base(replace(box, x=place[0], y=place[1], outline=[]), robot)[0])
                        c, s = math.cos(rim.direction), math.sin(rim.direction)
                        rim = rim.beside(float((aim - rim.point[:2]) @ (-s, c)))
                    self.wall = self.wall_of(rim, then)
                    return rim, then
                why = (f'opening {rim.opening}, {math.dist(rim.point, front):.0f} mm from the front, '
                       f'height {rim.height:.0f} instead of {high:.0f} mm')
        put.unseen.append(f'at {math.hypot(*front):.0f} mm, {math.degrees(math.atan2(front[1], front[0])):.0f} deg: {why}')
        return None

    def check_containers(self, thing, clears=False):
        """Before anything is gripped: raises Refused if no container can be reached from the object, unless clears."""
        problem = self.ahead.get(can_be_put_away, self.room(), self.start_pose(), self.now(thing), self.markers(), self.under())
        if problem == 'the object':
            raise Unreachable(self.no_place(problem))
        if problem and not clears:
            self.no_way = True
            raise Refused(f'not gripped, because {self.no_place(problem)}')

    def calculate(self, function, *args):
        """In a process of its own: beside the threads of the panel it takes ten times as long. Stopping ends the waiting."""
        return self.planner.call(function, *args, check=self.check)

    @staticmethod
    def no_place(name):
        return f'there is no free place to stand before {name} that can be reached without driving over something'

    def not_the_closest(self, why):
        self.note += f' The closest container could not be used: {why}.'
        self.grip.node.get_logger().info(f'{NAME}:{self.note}')

    def room(self):
        if self.source.map_msg is None:
            raise Refused('there is no map')
        return Room(self.source.map_msg)

    def check(self):
        if self.cancelled.is_set():
            raise Ended
        why = self.hold_off()
        if why:
            raise Paused(why)

    def markers(self):
        with self.store.lock:
            return [] if self.store.hidden else list(self.store.markers.values())

    def boxes(self):
        """The containers of the map, and those that have vanished from it since something was to be gripped, unless another mark is
        there now: on 2026-12-29 the mark of a box vanished while the robot stood before it. It is looked at before it is used."""
        if self.store.hidden:
            return []
        there = [m for m in self.markers() if m.kind == CONTAINER]
        self.known = {**{i: m for i, m in self.known.items() if not any(same(m, t) for t in there)}, **{m.id: m for m in there}}
        return list(self.known.values())

    def gone(self, box):
        return not any(same(m, box) for m in self.markers())

    def now(self, marker):
        """The marker as it is in the map now: the search corrects places, and a container may have another id there."""
        if marker.id == 0:                     # set_down()
            return marker
        markers = self.markers()
        for m in [m for m in markers if m.id == marker.id] + [m for m in markers if same(m, marker)]:
            return m
        if marker.id in self.known:
            return marker
        raise Refused(f'the {marker.kind} is not in the map any more')

    def robot(self):
        place = self.nav.place()
        if place is None:
            raise Refused('the place of the robot in the map is not known')
        return place

    # ------------------------------------------------------------------ driving

    def start_pose(self):
        """Where a drive begins: where the robot stands, or after backing off from the container."""
        x, y, yaw = self.robot()
        back = self.owed()
        return x - back * math.cos(yaw), y - back * math.sin(yaw), yaw

    def owed(self):
        """m the robot still has to back off from the container it has put something into."""
        if self.put_into is None or self.put_into.owes is None:
            return 0.0
        (back, then), now = self.put_into.owes, self.spot_driver.odometry.pose
        c, s = math.cos(then.yaw), math.sin(then.yaw)
        x, y = (now.x - then.x) / 1000.0, (now.y - then.y) / 1000.0
        done, aside = -(c * x + s * y), c * y - s * x
        if done >= back - 0.01 or abs(aside) > 0.10 or abs(math.remainder(now.yaw - then.yaw, math.tau)) > 0.5:
            self.put_into.owes = None          # done, or somebody has moved it
            return 0.0
        return back - max(0.0, done)

    def back_off(self, goes_on=False):
        """Only that. goes_on: something else follows, it must not begin with the arm above the container."""
        back = self.owed()
        if back:
            stop = lambda: self.cancelled.is_set() or bool(self.hold_off())
            ok, reason = self.spot_driver.straight(-back, stop, quick=True)
            self.check()
            if ok:
                self.put_into.owes = None
            elif goes_on:                       # the arm would hit the container
                raise Refused(f'it does not get away from the container: {reason}. The arm is still above it')
            else:
                self.note += f' It did not back off from the container: {reason}.'

    def go_to(self, marker, name, not_from=None, square=False):
        """not_from: as in place_to_stand(). square: to a box only if there is a place square before it."""
        self.check()
        self.square = None
        self.wait_for_the_arm()                # a drive that has just ended gives it back
        room, marker = self.room(), self.now(marker)
        others, start = [m for m in self.markers() if not same(m, marker)], self.start_pose()
        box = self.steps >= 2 and marker.kind == CONTAINER and is_box(marker)
        if not box and not_from is None and in_front(room, start, marker, others):
            self.back_off()
            return marker
        place = None
        if box:
            self.square = place = self.place_before(room, start, marker, others, not_from)
            if place is None and square:
                raise NoSquarePlace(f'things lie before every side of the container at x {marker.x:.2f} m, y {marker.y:.2f} m')
        if place is None:
            place = self.ahead.get(place_to_stand, room, start, marker, others, not_from, self.under())
        if place is None:
            raise Unreachable(self.no_place(name))
        # The arm goes at once to where it is needed there
        arm = self.looking_at(marker, place) if marker.kind == CONTAINER else self.grip.config['imaging_pose']
        if self.drive(name, place, arm, others, marker):
            return self.now(marker)
        marker = self.now(marker)
        if not self.nav.arrived and (JOYSTICK in self.nav.text or not in_front(room, self.robot(), marker, others)):
            no_way = any(text in self.nav.text for text in NO_WAY)
            raise (Unreachable if no_way else Refused)(self.nav.text)
        return marker

    def drive(self, name, place, arm, others, to=None):
        """To the place (x, y, yaw). others: markers to drive around, to: the one it drives to. Returns True if the robot's own
        driver has got there. Else it was "Move to pose", which has ended then: see self.nav.arrived."""
        self.check()
        self.wait_for_the_arm()
        if self.steps >= 2 and math.dist(self.start_pose()[:2], place[:2]) < LONG and self.drive_short(name, place, arm, others, to):
            return True
        self.back_off(goes_on=True)
        if self.steps >= 2 and self.get_away(place, arm, others + [to] * (to is not None and to.kind == OBJECT)) and math.dist(self.robot()[:2], place[:2]) < LONG and \
                self.drive_short(name, place, arm, others, to):               # from there it may find a way: Nav2 took 3 - 12 s
            return True
        avoid = [m for m in others if not beside(self.robot(), m)]
        self.nav.avoid([outline_of(m) for m in avoid])
        self.grip.node.get_logger().info(
            f'{NAME}: drives to {name}, from ' + '({:.2f}, {:.2f}, {:.2f}) to '.format(*self.robot()) + '({:.2f}, {:.2f}, {:.2f})'.format(*place))
        begin, shortest = time.monotonic(), math.inf
        # It would turn early and then back up to the place, where the lidar sees nothing (into a chair): so it turns there
        way, yaw = np.subtract(place[:2], self.robot()[:2]), place[2]
        if self.steps >= 2 and np.hypot(*way) > 0.3 and abs(math.remainder(math.atan2(way[1], way[0]) - yaw, math.tau)) > BACKWARDS:
            yaw = math.atan2(way[1], way[0])
        pose = types.SimpleNamespace(name=name, x=place[0], y=place[1], yaw=yaw)
        self.text, self.doing = f'driving to {name}.', self.nav.left_text
        try:
            self.nav.move(pose, arm)
            while self.nav.running and self.nav.pose is pose:
                self.check()
                if time.monotonic() - begin > GRACE:
                    self.check_way(name, avoid)
                    route = np.asarray(self.nav.route, float).reshape(-1, 2)
                    left = float(np.hypot(*np.diff(route, axis=0).T).sum()) if len(route) > 1 else math.inf
                    if self.steps >= 2 and shortest + DETOUR < left < math.inf:
                        raise Unreachable(f'the way to {name} has become {left - shortest:.1f} m longer')
                    shortest = min(shortest, left)
                time.sleep(self.PERIOD)
        except Exception:
            self.nav.stop('stopped')
            raise
        finally:
            self.doing = lambda: ''
        self.wait_for_the_arm()
        self.check()
        if self.nav.pose is not pose:
            raise Refused('another drive was started')
        if yaw != place[2] and self.nav.arrived:
            self.drive_short(name, (*self.robot()[:2], place[2]), arm, others, None)
        return False

    def get_away(self, place, arm, others):
        """Nav2 finds no way out if something lies beside the robot, and drives over it if it is not told. So a bit by itself.
        Returns True if the robot has moved."""
        start = self.robot()
        out = self.calculate(way_out, self.room(), start, place, others)
        if out is None:
            return False
        self.drive_short('where nothing is beside it', (*out, start[2]), arm, others, None)          # it turns later, there is room
        self.wait_for_the_arm()
        return math.dist(self.robot()[:2], start[:2]) > 0.02

    def in_odom(self, places):
        """Places (n, 2) of the map in the odom frame, m."""
        correction = self.source.correction()
        if correction is None:
            raise Refused('the place of the robot in the map is not known')
        c, s, x, y = correction[0][0], correction[1][0], correction[0][3], correction[1][3]
        return (np.asarray(places, float).reshape(-1, 2) - (x, y)) @ np.array([[c, -s], [s, c]])

    def pose_in_odom(self, place):
        correction = self.source.correction()
        x, y = self.in_odom([place[:2]])[0]
        return float(x), float(y), math.remainder(place[2] - math.atan2(correction[1][0], correction[0][0]), math.tau)

    def obstacles(self, others, to=None, place=None):
        """A function for the driver: what the lidar may not see, (n, 2) in odom. The low things, and the walls near the robot
        and the way to `place`."""
        room, start = self.room(), self.robot()
        rows, columns = np.nonzero(room.cells >= OCCUPIED)
        walls = (np.stack([columns, rows], 1) + 0.5) * room.resolution + room.origin
        ends = np.array([start[:2], start[:2] if place is None else place[:2]], float)
        walls = walls[near_line(walls, ends, ROUND_ABOUT, each=True)] if len(walls) else walls
        for m in [to] * (to is not None) + [m for m in others if m.kind == CONTAINER]:
            # its own wall in the map: its outline says better where it is
            if len(walls):
                walls = walls[[distance_to(m, w) > AT_THING for w in walls]]
        points = np.vstack([walls, *(border(m) for m in others)]) if len(walls) or others else np.zeros((0, 2))
        return lambda: self.in_odom(points)

    def drive_short(self, name, place, arm, others, to):
        """With the robot's own driver, the arm moves at the same time. Returns False if there is no way."""
        grip, driver, back = self.grip, self.spot_driver, self.owed()
        start = self.start_pose()
        grip.node.get_logger().info(
            f'{NAME}: drives to {name}, from ' + '({:.2f}, {:.2f}, {:.2f}) to '.format(*self.robot()) + '({:.2f}, {:.2f}, {:.2f})'.format(*place)
            + ' by itself' + f', backs off {back * 100:.0f} cm first' * bool(back))
        clear, there, release, problem = threading.Event(), threading.Event(), threading.Event(), []
        ended, goal = threading.Event(), self.pose_in_odom(place)
        watch = Watch(self, to, goal) if to is not None and to.kind == OBJECT and self.put_into is not None and grip.held is None else None
        off = lambda: watch.off
        if watch is None:
            off = Beside(self, to, place).off if to is not None and follows_lidar(to) else None
        if not back:
            clear.set()

        def move_the_arm():
            try:
                while not clear.wait(0.02):    # the gripper is above the container
                    grip.mover.check_stop()
                grip.hovering = None
                grip.mover.start()
                opening = geo.pulse_to_opening(grip.mover.gripper)
                if grip.held is None:                  # with something in it, it is lifted
                    self.wait_until_clear(arm, goal, [m for m in [*others, *[to] * (to is not None)] if m.kind == CONTAINER], watch, ended)
                way = safe_way(grip.mover.arm, arm, grip.config['imaging_pose'], opening, grip.floor_z())
                if watch is not None and way is not None:
                    watch.run(arm, opening, ended)
                elif way is not None:
                    grip.travel(arm, opening, exact=False)
                elif grip.held is None:
                    grip.node.get_logger().warning(f'{NAME}: no free way for the arm from {np.round(grip.mover.arm)} to {np.round(arm)}, {opening:.0f} mm open')
                    raise Refused('there is no free way for the arm, lift it first')
                there.set()
                release.wait()
            except Exception as e:
                problem.append(e)
                raise
            finally:
                there.set()
        if not grip.run('Drive', move_the_arm):
            raise Refused('The arm is busy')
        stop = lambda: self.cancelled.is_set() or bool(problem) or bool(self.hold_off())
        self.text = f'driving to {name}.'
        self.doing = lambda: driver.text
        # it counts as passed a bit earlier, but the gripper has to be clear of the rim then
        beyond = Navigator.PASSED
        via = None if not back else self.pose_in_odom((start[0] - beyond * math.cos(start[2]), start[1] - beyond * math.sin(start[2]), start[2]))
        target = None if to is None or to.kind == CONTAINER else border(to)
        try:
            # in odom once and for all: the place in the map jumps while the robot drives. The camera corrects the rest at the end
            ok, reason = driver.drive_to(goal, self.obstacles(others, to, place)(), stop,
                                         near=NEAR[OBJECT if to is None else to.kind], via=via, passing=clear.set,
                                         thing=None if target is None else self.in_odom(target),
                                         **({} if off is None else dict(off=off)))
            ended.set()
            if clear.is_set() and self.put_into is not None:
                self.put_into.owes = None
            if not ok and (stop() or reason == JOYSTICK or not clear.is_set()):      # the arm stays above the container
                grip.mover.stop_event.set()
            clear.set()
            while not there.wait(self.PERIOD):
                if stop():
                    grip.mover.stop_event.set()
        finally:
            self.doing = lambda: ''
            ended.set()
            release.set()
        self.seen_at = watch.target if ok and watch is not None and watch.off is not None else None
        self.wait_for_the_arm()
        self.check()
        if reason == JOYSTICK:
            raise Refused(JOYSTICK)
        if self.owed():
            grip.node.get_logger().info(f'{NAME}: {reason}, while backing off')
            return False
        if problem:
            raise Refused(f'the arm did not get there ({str(problem[0]) or type(problem[0]).__name__})')
        if ok and self.looks_past(place, to) > (FACES if self.seen_at is None else 2 * FACES):
            ok, reason = False, 'Stopped: no room to turn'
        if not ok:
            grip.node.get_logger().info(f'{NAME}: {reason}. "Move to pose" goes on')
        return ok

    def looks_past(self, place, to):
        """rad. Before an object the driver may have taken another place around it, facing it."""
        turn = abs(math.remainder(place[2] - self.robot()[2], math.tau))
        if to is None or to.kind == CONTAINER:
            return turn
        ahead, left = np.array((self.in_base(to)[0] if self.seen_at is None else self.seen_at.in_base(self.put_into.odometry.pose))[:2]) / 1000.0
        if math.hypot(ahead - math.dist(place[:2], (to.x, to.y)), left) < REACHED + 0.02:            # it lies where the arm gets it
            return 0.0
        return min(turn, abs(math.atan2(left, ahead)))

    def wait_until_clear(self, arm, goal, boxes, watch, ended):
        """Until the arm can be lowered beside the containers, the robot drives meanwhile. On 2026-12-29 the gripper came down 2 cm
        inside the mark of a box, as the robot turned at the same time."""
        grip, odometry, began = self.grip, self.spot_driver.odometry, time.monotonic()
        boxes = [(self.in_odom(outline_of(m)), 1000.0 * m.height) for m in boxes if len(m.outline or ()) > 2]
        target, K = (None, None) if watch is None else ((*watch.first, watch.target.point[2]), odometry.K)
        while not ended.is_set():
            grip.mover.check_stop()
            now = odometry.pose
            now = now.x / 1000.0, now.y / 1000.0, now.yaw
            near = [b for b in boxes if beyond(cv2.convexHull(np.array(b[0], np.float32))[:, 0], np.array([now[:2]]))[0] < REACHES]
            if not near or self.calculate(way_clear, grip.mover.arm, arm, now, goal, near, target, K):
                break
            grip.mover.wait(0.02)
        if time.monotonic() - began > 0.3:
            grip.node.get_logger().info(f'{NAME}: the arm was lowered {time.monotonic() - began:.1f} s later, beside the container')

    def check_way(self, name, things):
        """Should Nav2 want to drive over one of them all the same: raises Unreachable."""
        for marker in things:
            if over(self.nav.route, marker):
                raise Unreachable(f'the way to {name} leads over the {marker.label or marker.kind} at x {marker.x:.2f} m, '
                              f'y {marker.y:.2f} m')

    def wait_for_the_arm(self, seconds=3.0):
        """The one who had it gives it back in a thread of its own."""
        end = time.monotonic() + seconds
        while self.grip.busy.locked():
            if time.monotonic() > end:
                raise Refused('the arm is busy')
            time.sleep(0.02)

    # ------------------------------------------------------------------ looking

    def in_base(self, marker, robot=None):
        """Where the marker is seen from the robot (x, y, yaw in the map), base_link, mm: its middle, and its front."""
        robot = robot or self.robot()
        return to_base([(marker.x, marker.y), front_of(marker, robot)], robot)

    def look_for(self, box):
        """Turns the camera to the container, and looks up a bit if its rim is not seen. Returns the pixel to click on."""
        problem = None
        for higher in HIGHER:
            self.text = 'looking for the container' + (', a bit higher.' if higher else '.')
            taller = replace(box, height=box.height + higher)
            try:
                self.look_at(taller, always=higher > 0)
                if not higher and self.only_floor_at(box) and self.only_floor_at(box):
                    raise NotThere(f'there is only floor where the container at x {box.x:.2f} m, y {box.y:.2f} m should be')
                pixel = self.container_in(self.newest_depth(), taller)
            except NotThere:
                raise
            except Refused as e:
                problem = problem or e
                continue
            if higher:
                self.grip.node.get_logger().info(f'{NAME}: the rim was found {higher * 100:.0f} cm higher than the map says')
            return pixel
        raise problem

    def only_floor_at(self, box):
        """In a new depth image. Never for one that was placed by hand."""
        return box.source != MANUAL and len(box.outline) > 2 and self.shows_floor(self.newest_depth(), self.grip.mover.read(), box, self.robot())

    def shows_floor(self, depth, pulses, box, robot):
        others = [m.outline for m in self.markers() if m.kind == CONTAINER and not same(m, box) and len(m.outline) > 2]
        return self.calculate(not_there, np.asarray(depth, np.uint16), self.click.K, np.asarray(pulses, float), box, others, robot)

    def looking_at(self, box, robot=None):
        """Servos 1 - 5 that point the camera at the rim, from where the robot stands or from the place `robot`."""
        # what is held covers the lower half of the picture
        point = (*self.in_base(box, robot)[1], geo.FLOOR_Z + max(0.0, box.height * 1000.0 - LOWER))
        q, error = geo.look_at(point, self.click.K, LOOKING)
        if error > MAX_ERROR:
            raise Refused('the arm cannot turn the camera to the container')
        return [*q, self.grip.mover.arm[4]]

    def look_at(self, box, always=False):
        grip, q = self.grip, self.looking_at(box)
        if not always and np.abs(np.subtract(q, grip.mover.arm)).max() < AIMED:
            return                             # it has driven here like this

        def look():
            grip.mover.start()
            grip.hovering = None
            grip.travel(q, geo.pulse_to_opening(grip.mover.gripper), exact=False)
        self.with_the_arm('Looking there', look)

    def with_the_arm(self, name, action):
        """Runs an action of the arm and waits for its end. Raises what it has raised."""
        done, problem = threading.Event(), []

        def work():
            try:
                action()
            except Exception as e:
                problem.append(e)
                raise
            finally:
                done.set()
        self.check()
        if not self.grip.run(name, work):
            raise Refused('the arm is busy')
        self.doing, why = lambda: str(self.grip.status.object), ''
        while not done.wait(self.PERIOD):
            why = why or self.why_not_drive()
            if self.cancelled.is_set() or why:
                self.grip.halt()
        self.doing = lambda: ''
        self.wait_for_the_arm()
        if self.cancelled.is_set():
            raise Ended
        if problem and why:
            raise Paused(why)
        if problem:
            raise problem[0]

    def why_not_drive(self):
        """A reason to end what drives while the arm works. An arm movement alone is finished."""
        return self.hold_off() if self.spot_driver is not None and self.spot_driver.driving else ''

    def newest_depth(self, seconds=3.0):
        """One that was taken after the arm has come to rest."""
        since, end = time.monotonic() + 0.4, time.monotonic() + seconds
        while self.click.depth_time < since:
            self.check()
            if time.monotonic() > end:
                raise Refused('no current depth image')
            time.sleep(0.05)
        depth = self.click.newest_depth()
        if depth is None:
            raise Refused('no current depth image')
        depth = depth.astype(float)
        return depth if self.grip.held is None else np.where(depth < HELD_THINGS, 0, depth)

    def container_in(self, depth, box):
        """The pixel to click on: the front, a little below the rim, as one does by hand. Behind the rim there may be anything:
        parts of the container, or its back edge."""
        middle, front = np.asarray(self.in_base(box))
        pulses, high = self.grip.mover.read(), box.height * 1000.0
        left = np.array([-front[1], front[0]]) / max(1.0, math.hypot(*front))
        for below in BELOW:
            for aside in BESIDE_FRONT:
                pixel = geo.project((*(front + aside * left), geo.FLOOR_Z + max(5.0, high - below)), pulses, self.click.K)
                if pixel is not None and self.opens(pixel, depth, box, front, FRONT_OFF):
                    return self.in_picture(pixel, depth)
        # Not where the map says, or its front is covered (a low one, by what is held)
        try:
            finds = find_things(View(depth, self.click.K, pulses))
        except NoFloor as e:
            raise Refused(str(e))
        away = lambda f: math.dist(f.center, middle)
        find = min((f for f in finds if f.kind == CONTAINER and away(f) < OFF), key=away, default=None)
        if find is not None:
            rows, columns = np.nonzero(find.mask)
            reach = OFF + 1000 * max(extent(box, a) for a in np.arange(0, math.tau, 0.5))
            for share in (90, 75, 50, 25):
                pixel = columns.mean(), np.percentile(rows, share)
                if self.opens(pixel, depth, box, middle, reach):
                    return self.in_picture(pixel, depth)
        raise Refused(f'the rim of the container ({box.height * 100:.0f} cm high) is not seen')

    def opens(self, pixel, depth, box, place, reach):
        """Is there the rim of an open container at this pixel, as high as the box and not farther than `reach` from the place?"""
        if not (0 <= pixel[0] < depth.shape[1] and 0 <= pixel[1] < depth.shape[0]):
            return False
        rim = self.click.measure(*self.in_picture(pixel, depth), with_rim=True)[0].rim
        return isinstance(rim, Rim) and self.is_rim_of(rim, box, place, reach)

    def is_rim_of(self, rim, box, place, reach, robot=None):
        """place: where it should be, mm from the robot. Not if it fits another container of the map better."""
        if rim.opening is None or math.dist(rim.point, place) >= reach:
            return False
        if box.height and not LOWER_RIM < rim.height - box.height * 1000.0 < HIGHER_RIM:                  # 0: placed by hand
            return False
        robot = robot or self.robot()
        x, y = np.asarray(rim.point[:2]) / 1000.0
        c, s = math.cos(robot[2]), math.sin(robot[2])
        there = robot[0] + c * x - s * y, robot[1] + s * x + c * y
        off = distance_to(box, there)
        return all(distance_to(m, there) >= off for m in self.markers() if m.kind == CONTAINER and not same(m, box))

    def in_picture(self, pixel, depth):
        """Pixel of the depth image -> of the camera picture."""
        width, height = self.size()
        return float(pixel[0] * width / depth.shape[1]), float(pixel[1] * height / depth.shape[0])

    def size(self):
        return self.click.camera.image_width, self.click.camera.image_height

    # ------------------------------------------------------------------ the action of the camera picture

    def do(self, name, pixel):
        """Starts it as if it had been chosen at the pixel, and waits for its end. Returns how it ended."""
        self.check()
        if self.put_into is not None and self.steps >= 3 and self.box is not None:
            self.put_into.obstacles = self.obstacles([m for m in self.markers() if not same(m, self.box)], self.box)
            self.put_into.aim = None if self.square is None else tuple(self.in_odom([self.square[:2]])[0])
        job = self.actions(name, self.size(), pixel)
        clicks = self.click.clicks
        self.doing = job.text
        aborted, why = False, ''
        try:
            while job.running():
                why = why or self.why_not_drive()
                if (self.cancelled.is_set() or why) and not aborted:
                    aborted = True
                    job.abort()
                time.sleep(self.PERIOD)
        finally:
            self.doing = lambda: ''
            # an aborted one that had not started yet has counted up itself
            self.click.end_following(self.click.clicks if aborted else clicks)
            if self.put_into is not None:
                self.put_into.obstacles, self.put_into.aim = tuple, None
        if self.cancelled.is_set():
            raise Ended
        if why and self.grip.held is not None:
            raise Paused(why)
        if job.taken_over():
            raise Refused(JOYSTICK)
        return str(job.result())
