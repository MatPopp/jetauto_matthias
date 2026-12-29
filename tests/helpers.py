"""What several tests share: the camera, a simulated view, a simulated arm. No ROS and nothing moves."""
import math
import threading
import time
import types

import numpy as np

from jetauto_panel.arm import geometry as geo

_sleep, _monotonic, _wait = time.sleep, time.monotonic, threading.Condition.wait
_clock = dict(rate=1.0, real=_monotonic(), shown=_monotonic())


def _now():
    return _clock['shown'] + (_monotonic() - _clock['real']) * _clock['rate']


def _set_rate(rate):
    _clock.update(shown=_now(), real=_monotonic(), rate=rate)        # the clock never jumps


def _fast_sleep(seconds):               # named functions: what is sent to another process must be found by name
    _sleep(seconds / _clock['rate'])


def _fast_wait(self, timeout=None):
    return _wait(self, None if timeout is None else timeout / _clock['rate'])


time.monotonic, time.sleep, threading.Condition.wait = _now, _fast_sleep, _fast_wait


def fast_clock(rate=3.0):
    """For tests that mostly wait for a simulated arm or chassis: time passes `rate` times as fast, for the code and
    the test alike. In a test file:  setUpModule, tearDownModule = fast_clock()
    Not for tests that measure how long a calculation takes."""
    return lambda: _set_rate(rate), lambda: _set_rate(1.0)


IMAGING = (521, 361, 310, 72, 515)
K = np.array([[418.2, 0, 316.0], [0, 418.9, 190.6], [0, 0, 1.0]])
W, H = 640, 400


def render_depth(pulses, objects=()):
    """What the camera would see of a flat floor and boxes (x0, x1, y0, y1, height) in base_link, in mm."""
    pose = geo.camera_pose(pulses)
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    rays = pose[:3, :3] @ np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u, float)])\
        .reshape(3, -1)
    depth = np.zeros(H * W)
    down = rays[2] < -1e-3
    t = np.where(down, (geo.FLOOR_Z - pose[2, 3]) / np.where(down, rays[2], -1), 0)
    depth[down] = t[down]                                     # rays[z camera] = 1, so t is the depth
    for x0, x1, y0, y1, height in objects:
        top = geo.FLOOR_Z + height
        t = np.where(rays[2] < -1e-3, (top - pose[2, 3]) / np.where(rays[2] < -1e-3, rays[2], -1), 0)
        x, y = pose[0, 3] + rays[0] * t, pose[1, 3] + rays[1] * t
        hit = (rays[2] < -1e-3) & (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1) & (t > 0) & ((depth == 0) | (t < depth))
        depth[hit] = t[hit]
    depth[(depth > 2000) | (depth < 150)] = 0
    return depth.reshape(H, W)


def render_solids(pulses, solids):
    """Like render_depth(), but the boxes have sides, too: for containers, seen from the front."""
    pose = geo.camera_pose(pulses)
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    rays = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u, float)], -1) @ pose[:3, :3].T
    rays = np.where(np.abs(rays) < 1e-9, 1e-9, rays)
    depth = np.where(rays[..., 2] < -1e-3, (geo.FLOOR_Z - pose[2, 3]) / rays[..., 2], np.inf)
    for x0, x1, y0, y1, height in solids:
        a = (np.array([x0, y0, geo.FLOOR_Z]) - pose[:3, 3]) / rays
        b = (np.array([x1, y1, geo.FLOOR_Z + height]) - pose[:3, 3]) / rays
        near, far = np.minimum(a, b).max(-1), np.maximum(a, b).min(-1)
        depth = np.where((near < far) & (near > 0), np.minimum(depth, near), depth)
    return np.where((depth > 2000) | (depth < 150), 0, depth)


def pixel_of(point, pulses):
    pose = geo.camera_pose(pulses)
    c = pose[:3, :3].T @ (np.asarray(point, float) - pose[:3, 3])
    return K[0, 0] * c[0] / c[2] + K[0, 2], K[1, 1] * c[1] / c[2] + K[1, 2]


def grip_at(x, y, height, width, closing_deg=90.0, rating='good', drop=None):
    """Grip of an object of this height on the floor at x, y (base_link)."""
    pose = geo.camera_pose(IMAGING)
    point = pose[:3, :3].T @ (np.array([x, y, geo.FLOOR_Z + height]) - pose[:3, 3])
    a = math.radians(closing_deg)
    direction = pose[:3, :3].T @ np.array([math.cos(a), math.sin(a), 0])
    return {'object_index': 0, 'center': [320, 200], 'angle': math.degrees(math.atan2(direction[1], direction[0])),
            'width': width, 'depth': point[2], 'drop': height if drop is None else drop, 'point': point.tolist(),
            'score': 0.9, 'scores': {}, 'rating': rating, 'problems': []}


class FakeArm:
    """Servos that sag a little, with an object between the fingers or an obstacle below them."""
    cb_group = None

    def __init__(self, start=IMAGING, object_width=None, blocked_below=None):
        self.pos = {**dict(zip(range(1, 6), map(float, start))), 10: 325.0}
        self.object_width, self.blocked_below = object_width, blocked_below
        self.log = []

    def send_servos(self, duration, targets):
        targets = dict(targets)
        self.log.append((time.monotonic(), targets))
        if 10 in targets:
            pulse = targets[10]
            if self.object_width is not None:
                pulse = min(pulse, geo.opening_to_pulse(self.object_width))
            self.pos[10] = pulse
        if 1 in targets:
            sag = {1: 0, 2: -3, 3: -6, 4: 4, 5: 0}
            new = {**self.pos, **{i: targets[i] + sag[i] for i in range(1, 6) if i in targets}}      # looking moves 1 - 4 only
            if self.blocked_below is None or \
                    geo.tip_position([new[i] for i in range(1, 6)], 20)[2] > self.blocked_below:
                self.pos.update(new)

    def query_servo_positions(self, ids, callback):
        reply = types.SimpleNamespace(success=True, state=[
            types.SimpleNamespace(position=[int(round(self.pos[i]))]) for i in ids])
        threading.Thread(target=callback, args=(types.SimpleNamespace(result=lambda: reply),)).start()

    def tip(self, opening=20):
        return geo.tip_position([self.pos[i] for i in range(1, 6)], opening)

    def create_client(self, *args, **kwargs):
        pass

    create_subscription = create_client

    def get_logger(self):
        return types.SimpleNamespace(info=lambda text: None, warning=lambda text: None)


class FakeJoints:
    def __init__(self):
        self.paused, self.shown = False, None

    def pause(self):
        self.paused = True

    def resume(self, targets):
        self.paused, self.shown = False, targets


class FakeDriveNode:
    def __init__(self):
        self.sent = []
        self.listeners = []

    def publish_velocity(self, x, y, w):
        self.sent.append((time.monotonic(), x, y, w))


class FakeDriveWidget:
    def __init__(self):
        self.paused, self.interrupt = False, None

    def pause(self):
        self.paused = True

    def resume(self):
        self.paused = False
