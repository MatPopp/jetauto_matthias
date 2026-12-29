#!/usr/bin/env python3
"""Simulated runs of "Tidy area", to compare how smooth and safe they are. No ROS topics, nothing real moves.

    python3 tools/tidy_sim.py --steps 4 --scene recorded          # prints the timeline and a summary as JSON

The code of the panel runs as it is (navigation/tidy.py, into_closest.py, drive/, grip/, arm/mover.py). Simulated are: the chassis
(late, slips a little), the arm, lidar, depth camera, the map (a bit wrong), Nav2 (as slow as recorded on 2026-12-28), the grip
search, and the things, which can be pushed.
"""
import argparse
import faulthandler
import json
import math
import os
import sys
import tempfile
import threading
import time
import types
from collections import deque
from pathlib import Path
from unittest import mock

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT / 'src'), str(ROOT / 'tests')]
from helpers import FakeArm, FakeDriveWidget, FakeJoints, IMAGING, K, grip_at            # noqa: E402
from jetauto_panel.arm import geometry as geo                                            # noqa: E402
from jetauto_panel.arm.looker import ArmLooker                                           # noqa: E402
from jetauto_panel.drive.keyboard_actions import KeyboardActions                         # noqa: E402
from jetauto_panel.drive.spot_driver import SpotDriver                                   # noqa: E402
from jetauto_panel.grip import grip_object as go, grip_widget as gw                      # noqa: E402
from jetauto_panel.grip.container import NoRim, find_rim                                 # noqa: E402
from jetauto_panel.grip.drive_closer import DriveCloser                                  # noqa: E402
from jetauto_panel.grip.plan import plan_grip                                            # noqa: E402
from jetauto_panel.grip.planner import Planner                                           # noqa: E402
from jetauto_panel.grip.put_into import PutInto                                          # noqa: E402
from jetauto_panel.navigation import final_step, into_closest as ic, tidy as td          # noqa: E402
from jetauto_panel.navigation.annotations import CONTAINER, OBJECT, AnnotationStore      # noqa: E402
from jetauto_panel.tracking import menu, object_tracker as tracking                      # noqa: E402

LATE = 0.2                 # s: the chassis follows its commands
SLIP = 0.98                # of the speed that odometry believes in
LOW, SIZE, RES = (-1.6, -1.8), (76, 72), 0.05


class Box:
    """A container: rectangle at x, y (m), turned, with walls. height in mm."""

    def __init__(self, x, y, long, wide, turned, height):
        self.x, self.y, self.long, self.wide, self.turned, self.height = x, y, long, wide, turned, height

    def local(self, points):
        c, s = math.cos(self.turned), math.sin(self.turned)
        return (np.asarray(points, float).reshape(-1, 2) - (self.x, self.y)) @ np.array([[c, -s], [s, c]])

    def corners(self, grow=0.0):
        a, b = self.long / 2 + grow, self.wide / 2 + grow
        c, s = math.cos(self.turned), math.sin(self.turned)
        return np.array([[-a, -b], [a, -b], [a, b], [-a, b]]) @ np.array([[c, s], [-s, c]]) + (self.x, self.y)

    def walls(self):
        a, b, w, h = 500 * self.long, 500 * self.wide, 4, self.height
        return [(-a, -a + w, -b, b, h), (a - w, a, -b, b, h), (-a, a, -b, -b + w, h), (-a, a, b - w, b, h)]

    def inside(self, point, margin=0.0):
        x, y = self.local(point)[0]
        return abs(x) < self.long / 2 - margin and abs(y) < self.wide / 2 - margin


# things: (x, y, width of the grip in mm). The recorded one: from the map of 2026-12-28, 22:32
MAP_LOW = 0.025              # m the containers are lower in the map than their rim is measured (37 real ones: 20 - 30 mm)
SCENES = {
    # the third run on the robot, 2026-12-29: things lie before the tall container
    'third': dict(robot=(-0.13, -0.15, -0.85), things=[(0.03, -0.65, 31), (-0.26, -0.99, 34), (-0.18, -0.78, 24), (0.32, -0.56, 35),
                                                       (0.34, -0.36, 14), (0.55, -0.46, 39)],
                  boxes=[(0.11, -1.17, 0.33, 0.27, 0.6, 201), (0.66, -0.77, 0.48, 0.32, 0.6, 226)]),
    'recorded': dict(robot=(-0.07, 0.27, -0.55), things=[(0.29, 0.11, 21), (0.51, 0.01, 30), (0.56, -0.17, 30), (0.38, -0.34, 38)],
                     boxes=[(0.92, 0.06, 0.30, 0.42, 0.24, 230), (0.918, -0.524, 0.20, 0.20, 0.3, 50)]),
    # one thing behind the other, and one just before the container
    'crowded': dict(robot=(0.0, 0.0, 0.0), things=[(0.45, 0.05, 30), (0.62, 0.07, 30), (0.80, -0.10, 25), (0.3, -0.5, 35), (0.35, 0.55, 30)],
                    boxes=[(1.15, 0.0, 0.30, 0.40, 0.0, 200)]),
    # the containers are behind the robot and to its side
    'around': dict(robot=(0.0, 0.0, 0.0), things=[(0.55, 0.3, 30), (0.6, -0.35, 30), (0.0, -0.75, 25), (-0.2, 0.7, 35)],
                   boxes=[(-0.75, 0.0, 0.30, 0.40, 0.1, 200), (0.95, 0.95, 0.25, 0.25, 0.4, 60)]),
    # things all around the only container, too near to each other to drive between them. The first one lies apart
    'blocked': dict(robot=(0.0, 0.0, 0.0), things=[(0.30, 0.25, 30)] + [
        (1.05 + 0.50 * math.cos(a), 0.52 * math.sin(a), 25) for a in np.radians((-45, 0, 45, 90, 135, 180, 225, 270))],
        boxes=[(1.05, 0.0, 0.30, 0.40, 0.0, 200)]),
    # a chair behind the robot when it stands before the container: only the lidar can know, and only if it looks there
    'chair': dict(robot=(0.0, 0.0, 0.0), things=[(0.45, 0.05, 30), (0.25, 0.45, 30), (0.05, -0.55, 25), (-0.45, -0.1, 35)],
                  boxes=[(1.0, 0.0, 0.30, 0.40, 0.0, 200)], posts=[(-0.25, -0.30), (-0.25, 0.32), (-0.75, 0.15)]),
}


def random_scene(seed):
    rng = np.random.default_rng(seed)
    boxes = [(rng.uniform(0.8, 1.2), rng.uniform(-0.5, 0.5), 0.30, 0.40, rng.uniform(-0.5, 0.5), float(rng.choice([60, 130, 200, 230])))]
    things = []
    while len(things) < 5:
        x, y = rng.uniform(-0.3, 1.0), rng.uniform(-0.9, 0.9)
        if all(math.dist((x, y), t[:2]) > 0.12 for t in things) and math.hypot(x, y) > 0.3 and \
                np.abs(Box(*boxes[0]).local((x, y))[0] / [0.15, 0.20]).max() > 1.6:
            things.append((x, y, float(rng.uniform(20, 40))))
    return dict(robot=(0.0, 0.0, rng.uniform(-1, 1)), things=things, boxes=boxes)


class Chassis:
    """publish_velocity() like the drive node."""

    def __init__(self, pose):
        self.true, self.odom = np.array(pose, float), np.zeros(3)
        self.start = tuple(pose)
        self.commands, self.now = deque([(0.0, (0.0, 0.0, 0.0))]), np.zeros(3)
        self.history = deque(maxlen=200)
        self.sent = []

    def publish_velocity(self, x, y, w):
        self.commands.append((time.monotonic() + LATE, (x, y, w)))
        self.sent.append((time.monotonic(), x, y, w))

    def step(self, dt):
        while len(self.commands) > 1 and self.commands[1][0] <= time.monotonic():
            self.commands.popleft()
        wanted = np.array(self.commands[0][1])
        if math.hypot(*wanted[:2]) < 0.04 and abs(wanted[2]) < 0.22:         # the wheels do not turn
            wanted[:] = 0
        self.now += np.clip(wanted - self.now, -np.array([1.2, 1.2, 6.0]) * dt, np.array([1.2, 1.2, 6.0]) * dt)
        for pose, share in ((self.true, SLIP), (self.odom, 1.0)):
            c, s = math.cos(pose[2]), math.sin(pose[2])
            pose += np.array([c * self.now[0] - s * self.now[1], s * self.now[0] + c * self.now[1], self.now[2]]) * dt * share


def matrix(pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.array([[c, -s, 0, pose[0]], [s, c, 0, pose[1]], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def pose_of(m):
    return float(m[0, 3]), float(m[1, 3]), math.atan2(m[1, 0], m[0, 0])


class Arm(FakeArm):
    """Closes on what is there, and drops it."""

    def __init__(self, world):
        super().__init__(start=IMAGING)
        self.world, self.moved_at, self.says = world, 0.0, []

    def send_servos(self, duration, targets):
        world, before = self.world, dict(self.pos)
        t = dict(targets)
        if 10 in t and world.held is None and t[10] > geo.GRIPPER_OPEN + 40:
            at = world.to_map(self.tip()[:2])
            near = [o for o in world.things if not o.done and math.dist(o.at, at) < 0.03]
            if near and self.tip()[2] < geo.FLOOR_Z + 60:
                self.object_width = near[0].width
                if t[10] >= geo.opening_to_pulse(near[0].width):
                    world.held = near[0]
        super().send_servos(duration, targets)
        if world.held is not None and 10 in t and self.pos[10] < geo.opening_to_pulse(world.held.width) - 30:
            world.dropped(world.to_map(geo.tip_position([self.pos[i] for i in range(1, 6)], 30)[:2]))
            self.object_width = None
        if max(abs(self.pos[i] - before[i]) for i in before) > 0.6:
            self.moved_at = time.monotonic()

    def get_logger(self):
        return types.SimpleNamespace(info=self.world.log, warning=self.world.log, error=self.world.log)


class Thing:
    def __init__(self, x, y, width):
        self.at, self.width, self.done, self.pushed = (x, y), width, False, 0.0


class World:
    live = False
    def __init__(self, scene, steps, seed=0, busy=0.0, slow=False, jumps=True, ghosts=False, off=0.008, fault=''):
        rng = np.random.default_rng(seed)
        self.jumps = jumps
        self.began, self.events, self.samples, self.hits, self.hit_at = time.monotonic(), [], [], {}, {}
        self.boxes = [Box(*b) for b in scene['boxes']]
        self.all_boxes = self.boxes
        self.fault, self.blocks, self.blocked_at, self.held_since, self.aims = fault, 0, None, None, []
        self.posts = [Box(x, y, 0.03, 0.03, 0.0, 400) for x, y in scene.get('posts', ())]
        self.things = [Thing(*t) for t in scene['things']]
        self.held, self.misses, self.drops = None, [], []
        self.chassis = Chassis(scene['robot'])
        self.map_odom = matrix(scene['robot'])
        self.arm = Arm(self)
        # ------- the map: everything a bit beside its place
        self.store = AnnotationStore()
        noise = lambda size: rng.normal(0, size, 2)
        self.entries = {}
        for i, t in enumerate(self.things):
            self.entries[f't{i}'] = self.entry(f't{i}', OBJECT, np.add(t.at, noise(off)), 0.03)
        for i, b in enumerate(self.boxes):
            shift = noise(0.015)
            entry = self.entry(f'b{i}', CONTAINER, np.add((b.x, b.y), shift), b.height / 1000 - MAP_LOW)
            entry['outline'] = (b.corners() + shift).tolist()
            self.entries[f'b{i}'] = entry
        if fault == 'box-false':                # as on 2026-12-29: a mark beside the first container, nearer to the robot, where nothing is
            b = self.boxes[0]
            to = np.subtract(scene['robot'][:2], (b.x, b.y))
            x, y = (b.x, b.y) + to / np.hypot(*to) * 0.30
            self.entries['false'] = dict(self.entry('false', CONTAINER, (x, y), 0.2), outline=[[x - .18, y - .15], [x + .18, y - .15], [x + .18, y + .15], [x - .18, y + .15]])
        if ghosts:                              # gloss on the floor, as recorded: before the first container
            for i, away in enumerate((0.30, 0.42)):
                b = self.boxes[0]
                to = np.subtract(scene['robot'][:2], (b.x, b.y))
                self.entries[f'g{i}'] = self.entry(f'g{i}', OBJECT, (b.x, b.y) + to / np.hypot(*to) * (b.long / 2 + away), 0.0)
        self.send_entries()
        self.store.note_map('map')
        # ------- the panel
        folder = tempfile.mkdtemp()
        config = os.path.join(folder, 'config.json')
        Path(config).write_text(json.dumps({'imaging_pose': IMAGING, 'correction_mm': [0, 0, 0]}))
        self.grip = gw.GripWidget(self.arm, FakeJoints(), config)
        self.grip.find_grips = self.find_grips
        self.provoke()
        self.widget = FakeDriveWidget()
        world = self

        class Follower:
            K, image, target = K, None, None
            pose = property(lambda s: tracking.OdomPose(*(world.chassis.odom * [1000, 1000, 1])))
            pose_time = image_time = property(lambda s: time.monotonic())
            twist = property(lambda s: tuple(world.chassis.now * [1000, 1000, 1]))
            pulses = property(lambda s: world.pulses())
            following = False

            def aim_at(s, target, putting=True):
                s.target = target

            def stop(s):
                s.target = None

            def depth_source(s):
                return world.depth()[1]

            def depth_age(s):
                return time.monotonic() - world.depth()[0]
        self.follower = Follower()
        self.lidar = types.SimpleNamespace(points=None, scan_time=0.0, running=False, stop=lambda *a, **k: None, text='', end_reason='')
        self.spot_driver = (SlowDriver if slow else SpotDriver)(self.chassis, self.widget, self.follower, self.lidar)
        self.grip.drive_closer = DriveCloser(self.grip, self.spot_driver, self.follower)
        self.looker = ArmLooker(self.arm, FakeJoints(), self.follower, IMAGING, self.grip)
        self.put_into = PutInto(self.grip, self.spot_driver, self.follower, self.looker)
        self.put_into.planner = self.planner = Planner(processes=True).warm_up()

        class Click:
            clicks, camera, depth_msg = 0, types.SimpleNamespace(image_width=640, image_height=400), None
            keyboard = None

            def __init__(s):
                s.K = K
            depth_time = property(lambda s: world.depth_tick() + 0.05)
            newest_depth = lambda s: world.depth()[1]
            depth_age = lambda s: time.monotonic() - world.depth()[0]
            end_following = set_picture_size = lambda s, *a: None

            def measure(s, x, y, with_rim=False):
                try:
                    rim = find_rim(x, y, world.depth()[1], K, world.pulses(), image_size=(640, 400))
                except NoRim as e:
                    rim = e
                point = (*getattr(rim, 'point', (300, 0)), 0.0)
                return types.SimpleNamespace(rim=rim, point=point), False

            def start_action(s, number, x, y, name):
                try:
                    world.put_into.start(s.measure(x, y, True)[0])
                except Exception as e:
                    return str(e)
                return ''
        self.click = Click()
        grip_object = types.SimpleNamespace(last_text='', phase='')
        actions = KeyboardActions(self.click, self.lidar, grip_object, self.looker, self.grip, {menu.PUT_INTO: self.put_into})
        self.source = types.SimpleNamespace(map_msg=self.map(), robot=self.robot, correction=lambda: self.map_odom, scan=None)
        self.nav = Nav(self)
        self.chain = ic.IntoClosest(self.store, self.source, self.nav, self.grip, self.click, actions,
                                    types.SimpleNamespace(mode='2D', state='running'))
        self.chain.spot_driver, self.chain.planner, self.chain.steps = self.spot_driver, self.planner, steps
        self.chain.put_into, self.chain.follower = self.put_into, self.follower
        self.chain.walls = lambda: None if self.lidar.points is None else (1000.0 * self.lidar.points, time.monotonic() - self.lidar.scan_time)
        self.tidy = td.Tidy(self.chain, self.store)
        self.closing = False
        threads = [self.physics, self.lidar_loop, self.map_loop] + [lambda: self.load(busy)] * (busy > 0)
        for loop in threads:
            threading.Thread(target=loop, daemon=True).start()

    # ------- the map and its entries

    @staticmethod
    def entry(key, kind, at, height):
        x, y = map(float, at)
        a = 0.015
        return dict(id=key, kind=kind, x=x, y=y, height=height, size=[2 * a, 2 * a],
                    outline=[[x - a, y - a], [x + a, y - a], [x + a, y + a], [x - a, y + a]])

    def send_entries(self):
        self.store.set_detections('search', self.marks())

    def map(self):
        cells = np.zeros((SIZE[1], SIZE[0]), np.int8)
        cells[[0, -1]] = cells[:, [0, -1]] = 100
        ys, xs = np.indices(cells.shape)
        centres = np.stack([xs.ravel() + 0.5, ys.ravel() + 0.5], 1) * RES + LOW
        for box in self.boxes:
            if box.height > 107:
                local = np.abs(box.local(centres)) - (box.long / 2, box.wide / 2)
                rim = (local.max(1) < 0.02) & (local.max(1) > -0.06)
                cells.ravel()[rim] = 100
        position = types.SimpleNamespace(x=LOW[0], y=LOW[1])
        return types.SimpleNamespace(data=cells.ravel().tolist(), info=types.SimpleNamespace(
            width=SIZE[0], height=SIZE[1], resolution=RES, origin=types.SimpleNamespace(position=position)))

    def robot(self, frame='map'):
        odom = matrix(self.chassis.odom)
        return self.map_odom @ odom if frame == 'map' else odom

    def map_loop(self):
        """What the mapping program corrects, and what the search sees."""
        rng = np.random.default_rng(1)
        while not self.closing:
            time.sleep(0.5)
            # recorded: while it moves the place jumps by up to 10 cm
            wrong = (0.03, 0.03, 0.02) if self.jumps and np.abs(self.chassis.now).max() > 0.02 else (0.004, 0.004, 0.005)
            seen = self.chassis.true + np.clip(rng.normal(0, 1, 3), -2.5, 2.5) * wrong
            self.map_odom = matrix(seen) @ np.linalg.inv(matrix(self.chassis.odom))
            for i, t in enumerate(self.things):
                entry = self.entries.get(f't{i}')
                if t.done or t is self.held:
                    self.entries.pop(f't{i}', None)
                elif entry is None or math.dist((entry['x'], entry['y']), t.at) > 0.05 and \
                        math.dist(t.at, self.chassis.true[:2]) > 0.25:                 # pushed away: noted anew
                    self.entries[f't{i}'] = self.entry(f't{i}', OBJECT, t.at, 0.03)
                    self.store.set_detections('search', [e for k, e in self.entries.items() if k != f't{i}'])
            self.send_entries()

    # ------- physics

    def pulses(self):
        return np.array([self.arm.pos[i] for i in range(1, 6)])

    def to_map(self, point_mm):
        return tuple((matrix(self.chassis.true) @ [point_mm[0] / 1000, point_mm[1] / 1000, 0, 1])[:2])

    def physics(self):
        last, n = time.monotonic(), 0
        while not self.closing:
            time.sleep(0.02)
            now = time.monotonic()
            self.chassis.step(min(0.1, now - last))
            last, n = now, n + 1
            self.chassis.history.append((now, self.chassis.true.copy(), self.pulses()))
            speed = self.chassis.now
            self.samples.append((now - self.began, math.hypot(*speed[:2]) > 0.012 or abs(speed[2]) > 0.05,
                                 now - self.arm.moved_at < 0.12, *self.chassis.true, *speed))
            if n % 3 == 0:
                self.collisions()
            if n % 5 == 0:
                self.aims.append((now - self.began, self.camera_off()))

    def hit(self, what, how, more=''):
        if what not in self.hits or time.monotonic() - self.hit_at.get(what, 0.0) > 2.0:
            self.log(f'SIM {what}: {how:.3f} ' + ' '.join(more.split()))
        self.hit_at[what] = time.monotonic()
        self.hits[what] = max(self.hits.get(what, 0.0), how)

    def collisions(self):
        pose = matrix(self.chassis.true)
        inverse = np.linalg.inv(pose)
        for i, t in enumerate(self.things):
            if t.done or t is self.held:
                continue
            x, y = (inverse @ [*t.at, 0, 1])[:2]
            deep = min(0.16 + 0.015 - abs(x), 0.14 + 0.015 - abs(y))
            if deep > 0:                                                    # out of the way it goes
                if 0.175 - abs(x) < 0.155 - abs(y):
                    x = math.copysign(0.176, x)
                else:
                    y = math.copysign(0.156, y)
                there = tuple((pose @ [x, y, 0, 1])[:2])
                t.pushed += math.dist(there, t.at)
                t.at = there
                self.hit(f'pushed thing {i}, m', t.pushed)
        edge = np.array([(x, y) for x in np.linspace(-0.16, 0.16, 9) for y in (-0.14, 0.14)] +
                        [(x, y) for y in np.linspace(-0.14, 0.14, 8) for x in (-0.16, 0.16)])
        edge = (pose @ np.c_[edge, np.zeros(len(edge)), np.ones(len(edge))].T).T[:, :2]
        arm = geo.outline(self.pulses())
        if self.held is not None:
            arm = np.vstack([arm, geo.tip_position(self.pulses(), 30)[None] - (0, 0, 15)])
        there = (pose @ np.c_[arm[:, :2] / 1000, np.zeros(len(arm)), np.ones(len(arm))].T).T[:, :2]
        for post in self.posts:
            (x, y), = (inverse @ [post.x, post.y, 0, 1])[None, :2]
            deep = min(0.16 + 0.015 - abs(x), 0.14 + 0.015 - abs(y))
            if deep > 0:
                self.hit('robot against the chair, m', deep)
        for box in self.boxes:
            half = np.array([box.long / 2, box.wide / 2])
            deep = (half - np.abs(box.local(edge))).min(1).max()
            if deep > 0:
                self.hit('robot in a container, m', deep)
            away = half - np.abs(box.local(there))
            wall = (away.min(1) > 0) & (away.min(1) < 0.004)
            below = box.height - (arm[:, 2] - geo.FLOOR_Z)
            if (wall & (below > 0)).any():
                self.hit('arm in the wall of a container, mm below the rim', float(below[wall].max()),
                         f'robot {self.chassis.true.round(2)}, servos {self.pulses().round()}, mm ahead, left, above the rim '
                         f'{np.c_[arm[:, :2], -below][wall & (below > 0)][:4].round().tolist()} of {len(arm)}, held {arm[-1].round()}')

    def dropped(self, at):
        robot = self.chassis.true
        for box in self.boxes:                  # mm from the robot's middle to the box, and from the nearest wall to where it falls
            inside = (np.array([box.long / 2, box.wide / 2]) - np.abs(box.local(at))).min()
            apart = np.maximum(np.abs(box.local(robot[:2])) - (box.long / 2, box.wide / 2), 0)
            if inside > 0:
                self.drops.append((round(1000 * float(np.linalg.norm(apart))), round(1000 * float(inside))))
        thing, self.held = self.held, None
        box = next((b for b in self.boxes if b.inside(at)), None)
        thing.at, thing.done = at, box is not None
        self.log(f'SIM let go {"in a container" if box else "BESIDE the container"}')
        if box is None:
            self.misses.append(at)

    def lidar_loop(self):
        angles = np.radians(np.arange(-110, 110.1, 0.5))
        rays = np.stack([np.cos(angles), np.sin(angles)], 1)
        low, high = np.add(LOW, RES), np.add(LOW, np.multiply(SIZE, RES)) - RES
        room = np.array([low, (high[0], low[1]), high, (low[0], high[1])])
        lines = [(a, b) for c in [room] + [b.corners() for b in self.boxes + self.posts if b.height > 107] for a, b in zip(c, np.roll(c, -1, 0))]
        while not self.closing:
            inverse = np.linalg.inv(matrix(self.chassis.true))
            nearest = np.full(len(rays), np.inf)
            for a, b in lines:
                p, q = ((inverse @ [*v, 0, 1])[:2] for v in (a, b))
                d = q - p
                cross = rays[:, 0] * d[1] - rays[:, 1] * d[0]
                with np.errstate(all='ignore'):
                    t = (p[0] * d[1] - p[1] * d[0]) / cross
                    u = (p[0] * rays[:, 1] - p[1] * rays[:, 0]) / cross
                nearest = np.where((t > 0) & (u >= 0) & (u <= 1) & (t < nearest), t, nearest)
            ok = (nearest > 0.1) & (nearest < 4)
            self.lidar.points = rays[ok] * nearest[ok, None]
            self.lidar.scan_time = time.monotonic()
            time.sleep(0.1)

    def load(self, share):
        """Keeps the interpreter as busy as the other threads of the panel do."""
        while not self.closing:
            end = time.perf_counter() + 0.02 * share
            while time.perf_counter() < end:
                sum(range(300))
            time.sleep(0.02 * (1 - share) + 1e-4)

    # ------- the camera

    @staticmethod
    def depth_tick():
        return math.floor((time.monotonic() - 0.06) / 0.2) * 0.2

    def depth(self):
        """(when it was taken, depth image). Calculated when somebody asks."""
        tick = self.depth_tick()
        made = getattr(self, 'made', None)
        if made is None or made[0] < tick - 0.01:
            pose, pulses = min(list(self.chassis.history), key=lambda h: abs(h[0] - tick))[1:]
            self.made = made = (tick, self.render(pose, pulses))
        return made

    def render(self, pose, pulses):
        camera = geo.camera_pose(pulses)
        v, u = np.mgrid[0:400:2, 0:640:2]
        rays = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(u.shape)], -1) @ camera[:3, :3].T
        rays = np.where(np.abs(rays) < 1e-9, 1e-9, rays)
        depth = np.where(rays[..., 2] < -1e-3, (geo.FLOOR_Z - camera[2, 3]) / rays[..., 2], np.inf)
        solids = [(Box(*t.at, 0.03, 0.03, 0.0, 30), [(-15, 15, -15, 15, 30)]) for t in self.things if not t.done and t is not self.held]
        solids += [(b, b.walls()) for b in self.boxes]
        solids += [(p, [(-15, 15, -15, 15, p.height)]) for p in self.posts]
        start = matrix(pose) @ [camera[0, 3] / 1000, camera[1, 3] / 1000, 0, 1]
        for box, parts in solids:
            turn = pose[2] - box.turned
            c, s = math.cos(turn), math.sin(turn)
            there = np.stack([c * rays[..., 0] - s * rays[..., 1], s * rays[..., 0] + c * rays[..., 1], rays[..., 2]], -1)
            origin = np.array([*(box.local(start[:2])[0] * 1000), camera[2, 3]])
            for x0, x1, y0, y1, h in parts:
                a = (np.array([x0, y0, geo.FLOOR_Z]) - origin) / there
                b = (np.array([x1, y1, geo.FLOOR_Z + h]) - origin) / there
                near, far = np.minimum(a, b).max(-1), np.maximum(a, b).min(-1)
                depth = np.where((near < far) & (near > 0), np.minimum(depth, near), depth)
        depth = np.where((depth > 2000) | (depth < 150), 0, depth)
        return np.round(depth).astype(np.uint16).repeat(2, 0).repeat(2, 1)

    # ------- the grip search

    def provoke(self):
        """--fault block: a servo is blocked on the way down, once. block-always: at the first thing it tries, always. For the
        containers see map_loop()."""
        grip, real = self.grip, self.grip.mover.settle

        def settle(*args, **kwargs):
            low = self.held is None and geo.tip_position(grip.mover.arm, 30)[2] < geo.FLOOR_Z + 40
            if low and self.fault.startswith('block'):
                at = self.to_map(geo.tip_position(grip.mover.arm, 30)[:2])
                first = self.blocked_at = self.blocked_at or at
                if self.blocks == 0 or self.fault == 'block-always' and math.dist(at, first) < 0.06:
                    self.blocks += 1
                    self.log('SIM a servo is blocked')
                    raise gw.MotionError('Servo 3 is blocked: sent 497, reads 476')
            return real(*args, **kwargs)
        grip.mover.settle = settle

    def marks(self):
        """What the search says now. --fault box: the marks of the containers vanish for 20 s as soon as the first thing is held,
        box-id: they get another number then."""
        now = time.monotonic()
        if self.held is not None and self.held_since is None:
            self.held_since = now
            self.log(f'SIM fault: {self.fault}' if self.fault.startswith('box') else 'SIM holds the first one')
        if 'false' in self.entries and self.store.markers and not any(m.key == 'false' for m in self.store.markers.values()):
            del self.entries['false']           # the robot has noticed it
        entries = list(self.entries.values())
        if self.held_since is None or not self.fault.startswith('box') or self.fault == 'box-false':
            return entries
        if self.fault == 'box-gone':                         # carried away: the marks go, and nothing stands there. Back after 45 s
            back = now - self.held_since > 45.0
            self.boxes = self.all_boxes if back else []
            return entries if back else [e for e in entries if e['kind'] != CONTAINER]
        if self.fault == 'box-id':
            return [dict(e, id=f'n{e["id"]}') if e['kind'] == CONTAINER else e for e in entries]
        return entries if now - self.held_since > 20.0 else [e for e in entries if e['kind'] != CONTAINER]

    def camera_off(self):
        """deg between where the camera looks and what it is to look at on the way to an object, None if there is nothing."""
        target = self.follower.target
        if target is None:
            return None
        pose = geo.camera_pose(self.pulses())
        way = np.array(target.in_base(self.follower.pose)) - pose[:3, 3]
        return math.degrees(math.acos(np.clip(way @ pose[:3, 2] / np.linalg.norm(way), -1, 1)))

    def find_grips(self):
        grip = self.grip
        if not grip.is_near_imaging(grip.mover.read()):
            raise gw.MotionError('The arm is not at the imaging position')
        grip.say('Taking an image and looking for grips ...')
        inverse, moving = np.linalg.inv(matrix(self.chassis.true)), np.abs(self.chassis.now).max() > 0.01
        grip.driven, grip.hovering = False, None
        grip.mover.start()
        opened = time.monotonic()
        if grip.held is None:
            grip.open_gripper()
        grip.mover.wait(max(0.0, 1.15 - (time.monotonic() - opened)))
        if moving or np.abs(np.linalg.inv(matrix(self.chassis.true)) - inverse).max() > 0.004:
            self.log('SIM the image was taken while moving')
            raise gw.MotionError('The robot moved while the image was taken')
        plans, grip.image_pulses, grip.highest_z = [], np.array(IMAGING, float), None
        for i, t in enumerate(self.things):
            if t.done or t is self.held:
                continue
            x, y = 1000 * (inverse @ [*t.at, 0, 1])[:2]
            if 120 < x < 420 and abs(y) < 0.6 * x:
                plan = min((plan_grip(dict(grip_at(x, y, 30, t.width, a), object_index=i), IMAGING) for a in (90, 60, 120, 30)),
                           key=lambda p: bool(p.problem))
                plans.append(plan)
        grip.plans = sorted(plans, key=lambda p: bool(p.problem))
        grip.select.options = {str(i): i for i in range(len(plans))}
        grip.say(f'{len(plans)} objects.')

    def look_up(self, grip, camera, point):
        labels = np.zeros((600, 600), np.uint16)
        for plan in grip.plans:
            column, row = (int(round(300 + plan.top[k] - point[k])) for k in (0, 1))
            if 10 <= row < 590 and 10 <= column < 590:
                labels[row - 10:row + 10, column - 10:column + 10] = plan.grip['object_index'] + 1
        return labels, (300, 300), {p.grip['object_index']: 1.0 for p in grip.plans}

    # ------- the run

    def log(self, text):
        self.events.append((time.monotonic() - self.began, str(text).split('\n')[0]))
        if self.live and 'input (' not in text and 'timing' not in text:
            print(f'{self.events[-1][0]:6.1f} {self.events[-1][1][:150]}', flush=True)

    def run(self, seconds):
        self.store.add_area('rect', [(-1.4, -1.6), (2.0, 1.6)])
        with mock.patch.object(go, 'look_up', self.look_up), mock.patch.object(ic, 'object_at', go.object_at), mock.patch.object(ic, 'is_hidden', lambda *a: False):
            time.sleep(1.0)
            self.tidy.start(next(iter(self.store.areas.values())))
            end = time.monotonic() + seconds
            while time.monotonic() < end and self.tidy.running and 'Waiting for new' not in self.tidy.text:
                time.sleep(0.1)
            state = self.tidy.status()
            self.tidy.stop('the simulation ends', wait=True)
        self.closing = True
        self.planner.close()
        return state


class SlowDriver(SpotDriver):
    """As in the panel until 2026-12-29: 4 to 6 commands a second instead of 20."""
    rng = np.random.default_rng(5)
    PERIOD = property(lambda self: float(self.rng.choice((0.08, 0.12, 0.16, 0.2, 0.27, 0.35, 0.45))))


class Nav:
    """"Move to pose" with Nav2: straight there, as fast as recorded, then the real final step."""

    def __init__(self, world):
        self.world, self.running, self.pose, self.text, self.arrived, self.route = world, False, None, '', False, []

    def check(self, pose):
        pass

    def avoid(self, outlines):
        pass

    def place(self):
        return pose_of(self.world.robot())

    def left_text(self):
        return ''

    def move(self, pose, arm=None):
        grip, release = self.world.grip, threading.Event()
        self.moving = True

        def work():
            grip.mover.start()
            grip.travel(arm, geo.pulse_to_opening(grip.mover.gripper), exact=False)
            self.moving = False
            release.wait()
        if not grip.run('Move to pose', work):
            raise ic.Refused('The arm is busy')
        self.pose, self.running, self.arrived, self.text = pose, True, False, ''
        self.route = [self.place()[:2], (pose.x, pose.y)]
        threading.Thread(target=self.drive, args=(pose, release), daemon=True).start()

    def drive(self, pose, release):
        goal, send, last, v = (pose.x, pose.y, pose.yaw), self.world.chassis.publish_velocity, time.monotonic(), np.zeros(3)
        time.sleep(0.15)
        while self.running and math.hypot(*final_step.offset(self.place(), goal)[0]) > 0.30:
            time.sleep(0.05)
            (x, y), turn = final_step.offset(self.place(), goal)
            far = math.hypot(x, y)
            top = min(0.1 if self.moving else 0.25, *(limit * far / abs(part) for part, limit in
                      ((min(x, 0), 0.08), (y, 0.18)) if abs(part) > 1e-6), 1.2 * far + 0.03)
            wanted = np.array([top * x / far, top * y / far, np.clip(1.5 * turn, -0.9, 0.9)])
            v += np.clip(wanted - v, (-0.02, -0.02, -0.1), (0.02, 0.02, 0.1))
            send(*v)
        send(0.0, 0.0, 0.0)
        time.sleep(0.25)
        step, last = final_step.FinalStep(goal), time.monotonic()
        while self.running and not step.done:
            time.sleep(0.05)
            now = time.monotonic()
            vx, vy, wz = step.step(now - last, self.place())
            last = now
            top = 0.1 if self.moving else 1.0
            speed = math.hypot(vx, vy)
            send(vx * min(1, top / max(speed, 1e-9)), vy * min(1, top / max(speed, 1e-9)), wz)
        send(0.0, 0.0, 0.0)
        while self.moving and self.running:
            time.sleep(0.02)
        self.arrived = self.running and step.ok
        self.text = 'Arrived' if self.arrived else self.text or 'Move to pose stopped: short of the pose'
        release.set()
        self.running = False

    def stop(self, reason='stopped'):
        if self.running:
            self.running, self.text = False, f'Move to pose stopped: {reason}'


def on_the_way(world):
    """Of every drive to an object: s until the camera looks at it (12 deg), and how far beside it looked afterwards."""
    drives, now = [], []
    for t, off in world.aims + [(0.0, None)]:
        if off is not None:
            now.append((t, off))
        elif now:
            first = next((i for i, (_, o) in enumerate(now) if o < 12), None)
            if len(now) > 8:
                drives.append(f'{now[first][0] - now[0][0]:.1f} s, then {max(o for _, o in now[first:]):.0f} deg' if first is not None else 'never')
            now = []
    return drives


def summary(world, state):
    s = np.array(world.samples, float)
    events = [(t, x) for t, x in world.events]
    first = next((t for t, x in events if 'drives' in x or 'Taking an image' in x), 0.0)
    puts = [t for t, x in events if x.endswith('Put in.') or 'SIM let go' in x]
    last = max(puts, default=s[-1, 0])
    part = s[(s[:, 0] >= first) & (s[:, 0] <= last)]
    still = (part[:, 1] == 0) & (part[:, 2] == 0)
    edges = np.flatnonzero(np.diff(np.r_[0, still.astype(int), 0]))
    pauses = [(part[a, 0], part[min(b, len(part) - 1), 0]) for a, b in zip(edges[::2], edges[1::2])]
    longest = []
    for a, b in sorted(pauses, key=lambda p: p[0] - p[1])[:12]:
        before = [x for t, x in events if t <= a + 0.05]
        longest.append(f'{b - a:4.1f} s at {a:5.1f} after "{(before[-1] if before else "")[:60]}"')
    done = sum(t.done for t in world.things)
    return dict(away=f'{done} of {len(world.things)}', seconds_per_object=round((last - first) / max(1, done), 1),
                nothing_moves=f'{100 * still.mean():.0f} %', both_move=f'{100 * ((part[:, 1] > 0) & (part[:, 2] > 0)).mean():.0f} %',
                hits={k: round(v, 3) for k, v in world.hits.items()}, beside=len(world.misses), stood_and_inside_mm=str(world.drops), camera=on_the_way(world), end=state[:160], pauses=longest)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--scene', default='recorded')
    p.add_argument('--steps', type=int, default=4)
    p.add_argument('--seed', type=int, default=0)
    p.add_argument('--seconds', type=float, default=240)
    p.add_argument('--busy', type=float, default=0.3, help='share of a core other threads of the panel use')
    p.add_argument('--slow', action='store_true', help='the speeds are calculated beside the threads of the panel')
    p.add_argument('--no-jumps', action='store_true', help='the place in the map does not jump while driving')
    p.add_argument('--ghosts', action='store_true', help='with things 0 mm high in the map')
    p.add_argument('--off', type=float, default=0.008, help='m the things are beside their place in the map, about')
    p.add_argument('--events', action='store_true')
    p.add_argument('--fault', default='', help='block, block-always, box, box-id, box-gone or box-false: see World.provoke() and marks()')
    a = p.parse_args()
    faulthandler.dump_traceback_later(a.seconds + 25, exit=True)      # hangs
    scene = SCENES.get(a.scene) or random_scene(int(a.scene))
    World.live = a.events
    world = World(scene, a.steps, a.seed, a.busy, a.slow, not a.no_jumps, a.ghosts, a.off, a.fault)
    state = world.run(a.seconds)
    print(json.dumps(dict(scene=a.scene, steps=a.steps, seed=a.seed, **summary(world, state)), indent=1), flush=True)
    os._exit(0)


if __name__ == '__main__':
    main()
