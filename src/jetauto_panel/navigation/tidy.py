#!/usr/bin/env python3
# encoding: utf-8
""""Tidy area" on an area of the 2D map: every object in it is put into its closest container, until somebody stops it
(feature_definitions/tidy_area.md).

    tidy = Tidy(into_closest, store, start_search, ...)
    tidy.start(area)                 # raises Refused
    tidy.stop('STOP')

This only decides what comes next, tries again and pauses. Whatever moves is done by IntoClosest (navigation/into_closest.py).
"""
import math
import re
import threading
import time

import cv2
import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.navigation import into_closest as ic
from jetauto_panel.navigation.annotations import CONTAINER, OBJECT
from jetauto_panel.navigation.map_files import Refused
from jetauto_panel.search.memory import to_base

NAME = 'Tidy area'
RETRY = 60.0, 120.0, 300.0       # s until a thing is tried again after the first, second, and every later failure
SAME_PLACE = 0.10                # m: a thing this near to where one has failed is that one
SETTLED = 3.0                    # s a thing has to be in the map: somebody may still be putting it there
CLEAR = 0.15                     # m around a thing that is put down on the floor
FROM_BOXES = 0.50, 0.30          # m, the same from containers: the second only if there is no other place
INSIDE = 0.10                    # m from the border of the area, if there is such a place: its entry may be a bit off
SPOTS_APART, SPOTS = 0.30, 3     # m between the places tried for putting down, and how many
HELPLESS = 30.0                  # s until it tries again what to do with the thing it holds
# Servos 1 - 5 while it waits: the camera is 32 cm high and sees the floor from 0.45 m to over 2 m ahead
WATCH = 500, 719, 48, 250, 500
FARTHEST = 1.3                   # m: the search notes and forgets things well up to there
EDGE = 15                        # pixels at the edge of the picture that do not count
SAMPLES = 150                    # points of the area, for what is in view
# What it must not try again (arm/mover.py, grip/put_into.py, robot/board_watch.py)
BROKEN = re.compile(r'servo \d|does not get up|does not answer', re.IGNORECASE)


class End(Exception):
    """The tidying is over."""


def points_in(area, step=0.05):
    xs, ys = np.array(area.points, float).T
    grid = [(x, y) for x in np.arange(xs.min() + step / 2, xs.max(), step)
            for y in np.arange(ys.min() + step / 2, ys.max(), step) if area.contains(x, y)]
    return np.array(grid).reshape(-1, 2)


def seen_floor(K, size, pulses=WATCH, step=0.05):
    """in_view(points, pose): which of the points (n, 2) of the map are in the picture and near enough, from the pose of the robot."""
    # once for a grid before the robot, then only looked up
    cells = np.arange(0.0, FARTHEST + step, step), np.arange(-FARTHEST, FARTHEST + step, step)
    seen = np.zeros([len(c) for c in cells], bool)
    for i, x in enumerate(cells[0]):
        for j, y in enumerate(cells[1]):
            pixel = geo.project((1000 * x, 1000 * y, geo.FLOOR_Z), np.array(pulses, float), K)
            seen[i, j] = pixel is not None and math.hypot(x, y) <= FARTHEST and \
                all(EDGE <= p < s - EDGE for p, s in zip(pixel, size))

    def in_view(points, pose):
        x, y = (to_base(points, pose) / 1000.0).T
        i, j = np.round(x / step).astype(int), np.round((y + FARTHEST) / step).astype(int)
        ok = (i >= 0) & (i < seen.shape[0]) & (j >= 0) & (j < seen.shape[1])
        out = np.zeros(len(points), bool)
        out[ok] = seen[i[ok], j[ok]]
        return out
    return in_view


def share_in_view(points, pose, room, in_view):
    """Of the points, with no wall in between."""
    there = in_view(points, pose)
    return sum(room.clear(pose[:2], p) for p in points[there]) / len(points)


def place_to_look(points, room, robot, things, in_view):
    """(x, y, yaw) that can be reached and from which most of the points are in view, None if there is none."""
    ways = ic.Ways(room, robot, [m for m in things if not ic.beside(robot, m)])
    low, high = points.min(0) - FARTHEST, points.max(0) + FARTHEST
    options = []
    for x in np.arange(low[0], high[0], 0.15):
        for y in np.arange(low[1], high[1], 0.15):
            cell = ways.cell((x, y))
            if not room.fits(x, y) or not ways.inside(cell) or ways.steps[cell] < 0 or \
                    any(ic.distance_to(m, (x, y)) < ic.ROOM for m in things):
                continue
            middle = math.atan2(points[:, 1].mean() - y, points[:, 0].mean() - x)
            for yaw in middle + np.radians(np.arange(-60, 61, 20)):
                # a short way is worth a little
                seen = in_view(points, (x, y, yaw)).mean()
                options.append((seen - 0.02 * ways.steps[cell] * room.resolution, (float(x), float(y), math.remainder(yaw, math.tau))))
    options.sort(key=lambda o: -o[0])
    best = None
    for guess, pose in options[:40]:                         # walls take time, they only make it worse
        if best is not None and guess <= best[0]:
            break
        seen = share_in_view(points, pose, room, in_view)
        value = guess - in_view(points, pose).mean() + seen
        if seen > 0 and (best is None or value > best[0]):
            best = value, pose
    return best[1] if best else None


def places_to_put(area, room, robot, things):
    """[(x, y), ...] on free floor of the area, the nearest first, apart from each other."""
    points, outline = points_in(area), np.array(area.points, np.float32).reshape(-1, 1, 2)
    inner = np.array([cv2.pointPolygonTest(outline, (float(x), float(y)), True) >= INSIDE for x, y in points], bool)
    points = points[inner] if inner.any() else points
    points = points[np.argsort(np.hypot(*(points - robot[:2]).T))]
    for from_boxes in FROM_BOXES:
        found = []
        for x, y in points:
            if room.at(room.space, x, y, 0.0) >= CLEAR and all(math.dist((x, y), f) >= SPOTS_APART for f in found) and \
                    math.dist((x, y), robot[:2]) >= 0.17 and \
                    all(ic.distance_to(m, (x, y)) >= (from_boxes if m.kind == CONTAINER else CLEAR) for m in things):
                found.append((float(x), float(y)))
                if len(found) == SPOTS:
                    return found
        if found:
            return found
    return []


class Failures:
    """Where something did not work, how often, and when it is tried again."""

    def __init__(self, clock):
        self.clock, self.places = clock, []                  # [x, y, times, not before]

    def at(self, x, y):
        near = [p for p in self.places if math.dist(p[:2], (x, y)) < SAME_PLACE]
        return min(near, key=lambda p: math.dist(p[:2], (x, y)), default=None)

    def add(self, x, y, before=None):
        """before: its entry from another place, if it was put down somewhere else."""
        old = before or self.at(x, y)
        times = old[2] + 1 if old else 1
        self.places = [p for p in self.places if p is not old]
        self.places.append([x, y, times, self.clock() + RETRY[min(times, len(RETRY)) - 1]])

    def waits(self, x, y):
        place = self.at(x, y)
        return place is not None and self.clock() < place[3]

    def forget(self, place):
        self.places = [p for p in self.places if p is not place]


class Tidy:
    PERIOD = 0.1
    WAITS = 0.5              # s between two looks at the map while there is nothing to do

    def __init__(self, chain, store, start_search=lambda: '', no_page=lambda: '', broken=lambda: '', touched=lambda: 0.0,
                 clock=time.monotonic):
        """chain: IntoClosest. start_search(): switches the search on, returns why not. no_page(): why it must not drive as nobody
        could stop it. broken(): what is wrong with the hardware. touched(): when a joystick was last touched (time.monotonic)."""
        self.chain, self.store, self.start_search = chain, store, start_search
        self.no_page, self.broken, self.touched, self.clock = no_page, broken, touched, clock
        self.area, self.thread = None, None
        self.ending, self.reason = threading.Event(), ''
        self.done, self.failures, self.since = 0, Failures(clock), {}
        self.text, self.last_thread = '', None
        self.in_view = None

    # ------------------------------------------------------------------ for the user interface

    @property
    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self, area):
        """Raises Refused if it cannot start."""
        if self.running:
            raise Refused(f'"{NAME}" is running already')
        if self.chain.running:
            raise Refused(f'"{ic.NAME}" is running, stop it first')
        if self.chain.grip.held is not None:
            raise Refused('There is an object in the gripper, put it down first')
        why = self.no_page() or self.broken() or self.why_not() or self.start_search()
        if why:
            raise Refused(why[0].upper() + why[1:])
        self.area, self.reason = area, ''
        self.done, self.failures, self.since = 0, Failures(self.clock), {}
        self.ending.clear()
        self.text, self.began = 'starting ...', time.monotonic()
        self.store.show_tidied(area.id)
        self.chain.hold_off = self.no_page
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def stop(self, reason='stopped', wait=False):
        """wait: until the arm and the chassis are free."""
        if not self.running:
            return
        self.reason = self.reason or reason
        self.ending.set()
        self.chain.stop(reason)
        if wait and threading.current_thread() is not self.thread:
            self.thread.join(5.0)

    def status(self):
        """'' if something later has more to say."""
        if self.area is None or not self.running and self.chain.thread is not self.last_thread:
            return ''
        waiting = sum(self.failures.waits(m.x, m.y) for m in self.things()) if self.running else 0
        text = f'Tidying {self.name()}: {self.done} put away' + \
            (f', {waiting} wait{"s" if waiting == 1 else ""} for a retry' if waiting else '')
        return f'{text}. ' + (self.chain.status() if self.chain.running else self.text)

    # ------------------------------------------------------------------ what comes next

    def run(self):
        try:
            while True:
                thing = self.next_thing()
                if thing is not None:
                    self.put_away(thing)
                else:
                    self.watch()
        except End as e:
            self.text = f'Ended: {e}.' + self.chain.still_held()
        except Exception as e:
            self.text = f'Ended by an error: {str(e) or type(e).__name__}.' + self.chain.still_held()
        finally:
            self.chain.hold_off = lambda: ''
            self.last_thread = self.chain.thread
            self.store.show_tidied(None)
            self.log(self.text)

    def log(self, text):
        self.chain.grip.node.get_logger().info(f'{NAME}: {text}')

    def say(self, text):
        if text != self.text:
            self.text = text
            self.log(text)

    def name(self):
        return self.store.areas.get(self.area.id, self.area).name

    def check(self):
        """Raises End if it is over."""
        if self.ending.is_set():
            raise End(self.reason)
        if self.area.id not in self.store.areas:
            raise End('the area was deleted')
        if self.touched() > self.began:
            raise End('a joystick was touched')
        broken = self.broken()
        if broken:
            raise End(broken)

    def why_not(self):
        """Why nothing can be done now, although nothing has failed."""
        chain = self.chain
        try:
            if chain.mapping.mode == '3D' and chain.mapping.state != 'idle':
                return 'not during a 3D mapping: it needs the arm'
            chain.nav.check(None)
            chain.robot()
            chain.room()
        except Refused as e:
            return str(e)
        if not any(m.kind == CONTAINER for m in chain.markers()):
            return 'there is no container in the map'
        return 'the arm is busy' if chain.grip.busy.locked() else ''

    def wait_until_possible(self):
        since, before = time.monotonic(), self.text
        while True:
            self.check()
            why = self.no_page() or self.why_not()
            if not why:
                if self.text.startswith('Paused'):
                    self.say('goes on.')
                    self.text = before
                return
            if time.monotonic() - since > 1.0:               # the arm is given back a moment later
                self.say(f'Paused: {why}.' + self.chain.still_held())
            time.sleep(self.PERIOD)

    def do(self, begin, *args):
        """Lets the chain do one thing. Returns its outcome, PAUSED also if it could not begin."""
        self.wait_until_possible()
        chain = self.chain
        try:
            begin(*args)
        except Refused as e:
            self.log(f'not begun: {e}')
            time.sleep(self.WAITS)
            return ic.PAUSED
        while chain.running:
            if self.ending.is_set() or self.area.id not in self.store.areas or self.broken():
                chain.stop(self.reason or 'the tidying ends')
            time.sleep(self.PERIOD)
        if chain.outcome == ic.STOPPED:
            self.check()
            raise End(chain.reason)
        self.check()
        if chain.outcome in (ic.NOT_GRIPPED, ic.NOT_PUT):
            if BROKEN.search(chain.text):
                raise End(chain.text.removeprefix('ended: ').rstrip('.'))
            if self.why_not() and not chain.grip.busy.locked():
                return ic.PAUSED                             # that was the reason, not the thing
        return chain.outcome

    def things(self):
        """The objects in the area."""
        return [m for m in self.chain.markers() if m.kind == OBJECT and self.area.contains(m.x, m.y)]

    def next_thing(self):
        """The nearest one that can be tried now, or None."""
        things, now = self.things(), self.clock()
        self.since = {m.id: self.since.get(m.id, now) for m in things}
        things = [m for m in things if now - self.since[m.id] >= SETTLED and not self.failures.waits(m.x, m.y)]
        if not things:
            return None
        robot = self.chain.nav.place()
        return min(things, key=lambda m: math.dist((m.x, m.y), robot[:2])) if robot else things[0]

    # ------------------------------------------------------------------ one thing

    def put_away(self, thing):
        chain, failed = self.chain, self.failures.at(thing.x, thing.y)
        outcome = self.do(chain.start, thing)
        if chain.grip.held is None and outcome != ic.DONE:
            still_there = any(m.id == thing.id for m in chain.markers())
            if outcome == ic.NOT_GRIPPED and still_there:    # else its entry was wrong
                self.failures.add(thing.x, thing.y)
            return
        if outcome != ic.DONE:
            thing = chain.gripped or thing
            outcome = self.find_a_container(thing, outcome)
        if outcome == ic.DONE:
            self.done += 1
            self.failures.forget(failed)
        elif chain.grip.held is not None:
            self.put_down(failed)

    def find_a_container(self, thing, outcome):
        """It is held. Once more from another side, then the other containers. Returns DONE, or NOT_PUT if none has worked."""
        chain, tried, other_side = self.chain, set(), None
        while True:
            if outcome == ic.DONE or chain.grip.held is None:
                return outcome
            if outcome == ic.NOT_PUT:
                if other_side is not None:
                    tried.add(other_side[0])
                    other_side = None
                elif chain.box is None:
                    return outcome                           # none can be reached
                elif chain.stood is None:
                    tried.add(chain.box.id)
                else:
                    other_side = chain.box.id, chain.stood
                if not any(m.kind == CONTAINER and m.id not in tried for m in chain.markers()):
                    return outcome
            outcome = self.do(chain.carry, thing, tuple(tried), other_side)

    def put_down(self, failed):
        """No container has worked: on free floor of the area, to be tried again later."""
        chain = self.chain
        while chain.grip.held is not None:
            self.wait_until_possible()
            for spot in places_to_put(self.area, chain.room(), chain.robot(), chain.markers()):
                outcome = ic.PAUSED
                while outcome == ic.PAUSED and chain.grip.held is not None:
                    outcome = self.do(chain.set_down, *spot)
                if chain.grip.held is None:
                    self.failures.add(*spot, before=failed)
                    return
            self.say('Paused: there is no container it can be put into and no free place to put it down.' + chain.still_held())
            end = time.monotonic() + HELPLESS
            while time.monotonic() < end and chain.grip.held is not None:
                self.check()
                time.sleep(self.PERIOD)

    # ------------------------------------------------------------------ nothing to do

    def watch(self):
        """Waits with the camera on the area until there is something to do."""
        chain = self.chain
        self.wait_until_possible()
        if any(not self.failures.waits(m.x, m.y) for m in self.things()):
            time.sleep(self.PERIOD)                          # it has been in the map for a moment only
            return
        click, points = chain.click, points_in(self.area)
        points = points[::max(1, len(points) // SAMPLES)]
        if self.in_view is None:
            self.in_view = seen_floor(click.K, chain.size())
        room, robot = chain.room(), chain.robot()
        looks = lambda: np.abs(np.subtract(chain.grip.mover.arm, WATCH)).max() < ic.AIMED
        place = place_to_look(points, room, robot, chain.markers(), self.in_view)
        if place is not None and not (looks() and share_in_view(points, robot, room, self.in_view) >
                                      share_in_view(points, place, room, self.in_view) - 0.1):
            if self.do(chain.look_out, place, WATCH) == ic.PAUSED:
                return
        share = share_in_view(points, chain.robot(), room, self.in_view)
        view = f'{100 * share:.0f} % of the area is in view' if looks() else 'the camera does not look at the area'
        self.say(f'Waiting for new objects, {view}.')
        while self.next_thing() is None:
            self.wait_until_possible()
            time.sleep(self.WAITS)
