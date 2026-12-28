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
import threading
import time
import types
from dataclasses import replace

import cv2
import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.mover import Refused as ArmRefused
from jetauto_panel.drive.approach import GOAL
from jetauto_panel.drive.takeover import JOYSTICK
from jetauto_panel.grip.container import Rim
from jetauto_panel.grip.grip_object import NothingThere, object_at, only_one_near
from jetauto_panel.grip.plan import plan_place
from jetauto_panel.grip.put_into import HELD_THINGS, LOWER
from jetauto_panel.navigation.annotations import CONTAINER, OBJECT, Marker
from jetauto_panel.navigation.map_cleaner import paint
from jetauto_panel.navigation.map_files import Refused
from jetauto_panel.search.finder import find_things
from jetauto_panel.search.floor import NoFloor, View
from jetauto_panel.search.memory import to_base, to_map
from jetauto_panel.tracking import menu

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
WIDTH = 0.14                 # m: half of the robot's
GRACE = 2.0                  # s from the start until Nav2 has surely planned with them. The robot is still slow then
AT_THING = 0.10              # m around a thing in which the map may be occupied: by the thing itself, or a wall behind it
OCCUPIED = 50
NO_WAY = 'Nav2 found no way', 'Nav2 did not take', 'something is in the way'       # texts of "Move to pose"
BELOW = 30.0, 60.0, 15.0     # mm below the rim of the container it points at, on its front
BESIDE_FRONT = 0.0, 60.0, -60.0     # mm to the side of it: where nothing covers it
FRONT_OFF = 150.0            # mm between where the front should be and where its rim is found
SAME_HEIGHT = 50.0           # mm between the height of the container in the map and that of the rim: else it is another one
OFF = 250.0                  # mm between the place of the container in the map and where the camera sees it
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
DONE, NOT_GRIPPED, NOT_PUT, STOPPED, PAUSED = 'done', 'not gripped', 'not put', 'stopped', 'paused'       # outcome
AIMED = 40.0                 # servo steps: so near to that it need not move again to look


class Ended(Exception):
    """Stopped by the user."""


class Paused(Exception):
    """hold_off() gave a reason not to go on now."""


class Unreachable(Refused):
    """The robot does not get there. It may get somewhere else."""


def containers_near(markers, thing):
    """The closest one first, measured to its edge."""
    return sorted((m for m in markers if m.kind == CONTAINER), key=lambda m: max(0.0, distance_to(m, (thing.x, thing.y))))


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
    sides = [np.linspace(a, b, max(2, math.ceil(math.dist(a, b) / step) + 1))[:-1]
             for a, b in zip(corners, np.roll(corners, -1, axis=0))]
    return np.vstack([[(marker.x, marker.y)], *sides])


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
        steps = max(2, math.ceil(math.dist(a, b) / self.resolution * 2))
        return all(self.at(self.cells, *p, 0) < OCCUPIED for p in np.linspace(a, b, steps))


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
        cells = [self.cell(p) for p in line]
        return line if all(self.inside(c) and self.open[c] for c in cells) else None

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
    line = np.array([place[:2], (place[0] + max(0.01, go) * math.cos(towards), place[1] + max(0.01, go) * math.sin(towards))])
    if any(over(line, m, PASS) for m in others):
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


def place_to_stand(room, robot, marker, others, not_from=None):
    """(x, y, yaw) before the marker, facing it, or None. others: markers it must not stand on or drive over,
    except those it stands at now. not_from: (x, y), it has to be another side of the marker than there."""
    everything, others = others, [m for m in others if not beside(robot, m)]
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
        if this < cost and (marker.kind != CONTAINER or last_bit_free(room, (x, y), marker, everything)):
            best, cost = (x, y, math.remainder(direction + math.pi, math.tau)), this
    return best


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
        self.spot_driver = None                # drives while the arm works (drive/spot_driver.py)
        self.last_pose = None                  # of "Move to pose" when this ended

    # ------------------------------------------------------------------ for the user interface

    @property
    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self, marker):
        """marker: the object. Raises Refused if it cannot start."""
        if self.grip.held is not None:
            raise Refused('There is an object in the gripper, put it down first')
        if self.mapping.mode == '3D' and self.mapping.state != 'idle':
            raise Refused('Not during a 3D mapping: it needs the arm')
        if marker.kind != OBJECT:
            raise Refused('That is not an object')
        if not containers_near(self.markers(), marker):
            raise Refused('There is no container in the map')
        self.launch(lambda: self.put(self.take(marker)))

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
        self.text, self.doing, self.note, self.outcome = 'starting ...', lambda: '', '', ''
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

    def take(self, thing):
        """Returns what it has gripped: the thing, or the one that lies beside its place if there is nothing."""
        self.check_containers(thing)
        thing = self.go_to(thing, 'the object')
        self.text = 'gripping the object.'
        gripped = [thing]
        self.with_the_arm(menu.GRIP, lambda: self.grip_it(gripped))
        if self.grip.held is None:
            raise Refused(str(self.grip.status.object).rstrip('.') or 'not gripped')
        self.gripped = gripped[0]
        self.store.forget_marker(self.gripped.id)
        return self.gripped

    def grip_it(self, gripped):
        """Runs as an action of the arm. gripped: [the object], replaced if another one is taken."""
        grip, thing = self.grip, gripped[0]
        grip.go_imaging()
        grip.find_grips()
        point = (*self.in_base(thing)[0], geo.FLOOR_Z + thing.height * 500.0)
        try:
            index = object_at(grip, self.click, point, OFF_OBJECT)
        except NothingThere:
            self.store.forget_marker(thing.id)
            gone = 'Nothing lies at the place of the object, it was taken out of the map'
            try:
                index, away = only_one_near(grip, self.click, point)
            except ArmRefused as e:
                raise Refused(f'{gone}; {e}')
            gripped[0] = self.entry_at(grip.plans[index].top, thing)
            self.note += f' {gone}; the only other one near it was used instead, {away / 10:.0f} cm away.'
        grip.select.value = index
        grip.grip()

    def entry_at(self, top, instead_of):
        """The entry of the map for the object with this top (base_link, mm). Without one: a marker that is not in the map."""
        x, y = map(float, to_map([top[:2]], self.robot())[0])
        markers = [m for m in self.markers() if m.kind == OBJECT and distance_to(m, (x, y)) < ITS_ENTRY]
        return min(markers, key=lambda m: distance_to(m, (x, y)), default=replace(instead_of, x=x, y=y))

    def put_on_floor(self, place):
        """place: a marker that is not in the map."""
        self.go_to(place, 'a free place')
        self.text = 'putting it down.'
        grip = self.grip

        def put_down():
            grip.mover.start()
            if not grip.is_holding():
                raise Refused(f'nothing to put down: {grip.empty_reason}')
            xy = self.in_base(place)[0]
            plan = plan_place(grip.held, np.array(xy), grip.config['correction_mm'], wrist=grip.mover.arm[4])
            if plan.problem:
                raise Refused(plan.problem)
            grip.set_down(plan)
            grip.go_imaging()                  # the search sees it there
        self.with_the_arm(menu.PUT_NOW, put_down)

    def put(self, thing, skip=(), not_from=None):
        """skip, not_from: see carry()."""
        box, tried, why = None, set(skip), 'there is no container in the map any more'
        self.box = self.stood = None
        while box is None:
            left = [m for m in containers_near(self.markers(), thing) if m.id not in tried]
            if not_from is not None:
                left = [m for m in left if m.id == not_from[0]]
            if not left:
                raise Refused(why)
            self.box = left[0]
            try:
                box = self.go_to(left[0], 'the container', None if not_from is None else not_from[1])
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
        pixel = self.look_for(box)
        self.text = 'putting it in.'
        result = self.do(menu.PUT_INTO, pixel)
        if self.grip.held is not None:
            raise Refused(result.rstrip('.') or 'not put in')

    def check_containers(self, thing):
        """Before anything is gripped: raises Refused if no container can be reached from the object."""
        room, robot, markers = self.room(), self.robot(), self.markers()
        thing = self.now(thing)
        others = [m for m in markers if m.id != thing.id]
        stand = robot if in_front(room, robot, thing) else place_to_stand(room, robot, thing, others)
        if stand is None:
            raise Unreachable(self.no_place('the object'))
        start = stand[:3]                      # there it grips
        for box in containers_near(markers, thing):
            self.check()
            more = [m for m in others if m.id != box.id]
            if in_front(room, start, box, more) or place_to_stand(room, start, box, more):
                return
        raise Refused(f'not gripped, because {self.no_place("any container")}')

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

    def now(self, marker):
        """The marker as it is in the map now: the search corrects places."""
        if marker.id == 0:                     # set_down()
            return marker
        for m in self.markers():
            if m.id == marker.id:
                return m
        raise Refused(f'the {marker.kind} is not in the map any more')

    def robot(self):
        place = self.nav.place()
        if place is None:
            raise Refused('the place of the robot in the map is not known')
        return place

    # ------------------------------------------------------------------ driving

    def go_to(self, marker, name, not_from=None):
        """not_from: as in place_to_stand()."""
        self.check()
        self.wait_for_the_arm()                # a drive that has just ended gives it back
        room, marker = self.room(), self.now(marker)
        others = [m for m in self.markers() if m.id != marker.id]
        if not_from is None and in_front(room, self.robot(), marker, others):
            return marker
        place = place_to_stand(room, self.robot(), marker, others, not_from)
        if place is None:
            raise Unreachable(self.no_place(name))
        # The arm goes at once to where it is needed there
        arm = self.looking_at(marker, place) if marker.kind == CONTAINER else self.grip.config['imaging_pose']
        self.drive(name, place, arm, others)
        marker = self.now(marker)
        if not self.nav.arrived and (JOYSTICK in self.nav.text or not in_front(room, self.robot(), marker, others)):
            no_way = any(text in self.nav.text for text in NO_WAY)
            raise (Unreachable if no_way else Refused)(self.nav.text)
        return marker

    def drive(self, name, place, arm, others):
        """"Move to pose" to the place (x, y, yaw). It has ended then, see self.nav.arrived. others: markers to drive around."""
        self.check()
        self.wait_for_the_arm()
        avoid = [m for m in others if not beside(self.robot(), m)]
        self.nav.avoid([outline_of(m) for m in avoid])
        self.grip.node.get_logger().info(
            f'{NAME}: drives to {name}, from ' + '({:.2f}, {:.2f}, {:.2f}) to '.format(*self.robot()) + '({:.2f}, {:.2f}, {:.2f})'.format(*place))
        begin = time.monotonic()
        pose = types.SimpleNamespace(name=name, x=place[0], y=place[1], yaw=place[2])
        self.text, self.doing = f'driving to {name}.', self.nav.left_text
        try:
            self.nav.move(pose, arm)
            while self.nav.running and self.nav.pose is pose:
                self.check()
                if time.monotonic() - begin > GRACE:
                    self.check_way(name, avoid)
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
                pixel = self.container_in(self.newest_depth(), taller)
            except Refused as e:
                problem = problem or e
                continue
            if higher:
                self.grip.node.get_logger().info(f'{NAME}: the rim was found {higher * 100:.0f} cm higher than the map says')
            return pixel
        raise problem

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
        if not isinstance(rim, Rim) or rim.opening is None or math.dist(rim.point, place) >= reach:
            return False
        return not box.height or abs(rim.height - box.height * 1000.0) < SAME_HEIGHT           # 0: placed by hand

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
        if self.cancelled.is_set():
            raise Ended
        if why and self.grip.held is not None:
            raise Paused(why)
        if job.taken_over():
            raise Refused(JOYSTICK)
        return str(job.result())
