"""Drives to a spot in the odom frame with drive/navigate.py: odometry and lidar, no camera.

    driver = SpotDriver(drive_node, drive_widget, odometry, lidar)
    ok, reason = driver.drive((x, y), cancelled)         # blocks until it has ended; metres
    ok, reason = driver.straight(-0.05, cancelled)       # 5 cm back

odometry: the ObjectFollower (pose, pose_time), lidar: the ApproachDriver (points, scan_time). It ends arrived, when
cancelled() is True, with a touched joystick, without odometry or lidar, or as drive/navigate.py says. Joysticks and
watchdog: drive/takeover.py, as for "Move Here".

With `process` (drive/drive_process.py) the speeds are calculated there, 20 times a second: beside the threads of the panel it was
4 to 6 times, and the robot drove too far. What is driven is one of the classes below, it is sent there. Without, all happens here.
"""
import math
import time
from dataclasses import replace

import numpy as np

from jetauto_panel.drive import approach as ap
from jetauto_panel.drive import navigate
from jetauto_panel.drive.takeover import JOYSTICK, Takeover

FREE = replace(navigate.LIMITS, v_max=0.25, w_max=0.9, brake_w=1.2)     # while the camera does not have to follow anything
THING = 0.10             # m around the thing it stops before: what the lidar sees there is that thing
SLOW = 0.06              # m/s, Straight
ASIDE = math.radians(10), 6                  # steps in which it looks for a free place around the thing, to each side
ASKS = 0.3               # s without a way: then too
CHANGES = 2              # of the place, because of that
REACHED = 0.06           # m beside where the thing should lie
LIMIT = navigate.LIMITS.margin + 0.005     # m around the body there
AT_MOST = 10.0           # s, and as many for each metre: ToPlace. Of 114 real drives the longest took 15 s for 0.6 - 1 m
UP_AT_MOST = 25.0        # s, and AT_MOST for each metre: UpTo, it waits for the arm, too
MAX_STALE = 0.5          # s without odometry


# What can be driven. step(now, dt, pose, points, scan_age, given) -> Command. pose: (x, y, yaw) in odom, points: of the lidar,
# given: what the panel says meanwhile. passed: it has passed `via`.

class ToSpot:
    def __init__(self, spot, object_there):
        self.spot, self.passed = spot, False
        self.navigator = navigate.Navigator(object_at=spot if object_there else None)

    def step(self, now, dt, pose, points, scan_age, given):
        return self.navigator.step(dt, pose, self.spot, points, scan_age, now)


class ToPlace:
    """given: (x, y) in odom by which the place and the thing are beside where they were thought to be, or None."""

    def __init__(self, place, always, near, via, thing):
        self.place, self.thing, self.passed = place, thing, via is None
        self.off, self.end, self.anew, self.changes = np.zeros(2), None, False, 0       # anew: is the place still free?
        self.navigator = navigate.Navigator(replace(FREE, settle=0.0), face=place[2] if via is None else via[2], always=always,
                                            via=None if via is None else via[:2], near=near, looks=True)
        self.navigator.thing, self.navigator.backs_off = thing, via is not None

    def step(self, now, dt, pose, points, scan_age, given):
        if self.end is None:
            self.end = now + AT_MOST * (1.0 + math.dist(pose[:2], self.place[:2]))
        if now > self.end:                       # it wavers around the place: seen once in the simulation, for 45 s
            return self.navigator.end('Stopped: it does not arrive')
        if given is not None and self.passed and tuple(given) != tuple(self.off):
            more, self.off = np.subtract(given, self.off), np.array(given, float)
            self.place = (self.place[0] + more[0], self.place[1] + more[1], self.place[2])
            if self.thing is not None:
                self.thing = self.navigator.thing = np.asarray(self.thing, float) + more
            self.anew = True
            self.start_again()
        if self.thing is not None and points is not None:
            points = np.asarray(points, float).reshape(-1, 2)
            points = points[np.hypot(*(points - navigate.to_base(self.thing[:1], pose)[0]).T) > THING]
        if self.thing is not None and self.passed and (self.anew or self.changes < CHANGES and self.navigator.blocked > ASKS):
            self.stand_elsewhere(pose)
        command = self.navigator.step(dt, pose, self.place[:2], points, scan_age, now)
        if self.navigator.via is None:
            self.passed, self.navigator.face = True, self.place[2]
        if self.thing is not None and self.passed and not command.ok and self.within_reach(pose) and \
                (command.done or self.navigator.blocked > ASKS or self.navigator.passing > 2 * ASKS):
            return self.navigator.end('Arrived', ok=True)
        return command

    def within_reach(self, pose):
        """Does the thing lie nearly where it should, seen from here? It does not get nearer then: 11 times on 2026-12-30 the thing itself
        was "in the way", 2 - 5 cm before the end. The arm reaches the rest, or the last bit is driven when the image is there."""
        ahead, left = navigate.to_base(self.thing[:1], pose)[0]
        return math.hypot(ahead - math.dist(self.place[:2], self.thing[0]), left) <= REACHED

    def start_again(self):
        self.navigator.planned, self.navigator.best, self.navigator.best_time = -math.inf, math.inf, None

    def stand_elsewhere(self, pose):
        """Is something in the way at the place, the nearest free one around the thing, as far from it and facing it. On 2026-12-30 it
        stopped six times 2 - 9 cm before a place that was not free any more after the camera had seen the thing a bit elsewhere."""
        around, middle = self.navigator.around, self.thing[0]
        self.anew = False
        if around is None or not len(around) or math.dist(pose[:2], self.place[:2]) <= self.navigator.near:
            return
        way = np.subtract(self.place[:2], middle)

        def turned(angle):
            c, s = math.cos(angle), math.sin(angle)
            return float(middle[0] + c * way[0] - s * way[1]), float(middle[1] + s * way[0] + c * way[1]), navigate.wrap(self.place[2] + angle)

        def is_free(place):
            return np.hypot(*(around - place[:2]).T).min() > navigate.TIGHT_RADIUS + 0.01 and \
                ap.to_body(navigate.to_base(around, place)).min() > LIMIT and \
                ap.to_body(navigate.to_base(self.thing, place)).min() > 0.0              # it stops before it touches it
        if is_free(self.place):
            return
        step, most = ASIDE
        places = [turned(sign * i * step) for i in range(1, most + 1) for sign in (1, -1)]
        free = [p for p in places if is_free(p)]
        if free:
            room = lambda p: min(navigate.RADIUS, np.hypot(*(around - p[:2]).T).min())           # its corners need that to turn
            self.place = min(free, key=lambda p: math.dist(p[:2], pose[:2]) + 0.1 * abs(navigate.wrap(p[2] - pose[2])) - 2.0 * room(p))
            self.navigator.blocked, self.changes = 0.0, self.changes + 1
            self.start_again()


class UpTo:
    """given: (place, yaw, ahead, hold) as goal() of drive_up() says, and the pose for which it was said."""

    def __init__(self, via, face, known, always, quick):
        self.passed, self.limits, self.end = False, replace(navigate.LIMITS, settle=0.0), None
        self.navigator = navigate.Navigator(replace(FREE, settle=0.0) if quick else self.limits, face=face, known=known, via=via,
                                            always=always, looks=quick)

    def step(self, now, dt, pose, points, scan_age, given):
        (place, self.navigator.face, ahead, self.navigator.hold), then = given
        if self.end is None:
            self.end = now + UP_AT_MOST + AT_MOST * math.dist(pose[:2], place)
        if now > self.end:
            return self.navigator.end('Stopped: it does not arrive')
        if ahead is None:                                       # not measured yet: `via` is that place
            ahead, self.navigator.via = 0.35, self.navigator.via and place
        if points is not None and self.passed:
            front = then[0] + ahead * math.cos(then[2]), then[1] + ahead * math.sin(then[2])
            points = np.asarray(points, float).reshape(-1, 2)
            points = points[points[:, 0] < navigate.to_base([front], pose)[0][0]]
        command = self.navigator.step(dt, pose, place, points, scan_age, now)
        if self.navigator.via is None and not self.passed:
            self.passed, self.navigator.seen = True, {}     # it may have seen what it drives up to
            self.navigator.limits, self.navigator.looks = self.limits, False
        return command


class Straight:
    def __init__(self, distance, quick):
        self.distance, self.quick, self.passed = distance, quick, False
        self.start = None
        self.axis = ap.Axis(navigate.LIMITS.a_max, navigate.LIMITS.jerk)

    def step(self, now, dt, pose, points, scan_age, given):
        limits, way = navigate.LIMITS, math.copysign(1.0, self.distance)
        if self.start is None:
            self.start, self.end = pose, now + abs(self.distance) / SLOW + 3.0
        if points is None or scan_age > limits.lidar_max_age:
            return ap.Command(text='no current lidar data', done=True)
        to_go = abs(self.distance) - math.dist(pose[:2], self.start[:2])
        if to_go <= 0:
            return ap.Command(text='Arrived', done=True, ok=True)
        if now > self.end:
            return ap.Command(text='it does not move', done=True)
        free = ap.clearance(ap.without_robot(points), (way, 0.0), None, limits)[0]
        if free <= limits.stop_gap + 0.01:
            return ap.Command(text=f'something is {"behind" if self.distance < 0 else "in front of"} the robot', done=True)
        if not self.quick:
            return ap.Command(vx=way * SLOW)
        wanted = min(limits.v_max, math.sqrt(2 * limits.brake_v * to_go), ap.stopping_speed(free, limits))
        return ap.Command(vx=way * max(limits.v_min, self.axis.step(wanted, dt)))


def metres(pose):
    return pose.x / 1000.0, pose.y / 1000.0, getattr(pose, 'yaw', 0.0)


class SpotDriver(Takeover):
    PERIOD = 0.05
    WATCHDOG = 0.4       # s, the path search takes a moment on a busy computer
    SILENT = 1.0         # s, the same if the process drives. It stops by itself when it hears nothing from here

    def __init__(self, drive_node, drive_widget, odometry, lidar):
        super().__init__(drive_node, drive_widget)
        self.odometry, self.lidar = odometry, lidar
        self.process = None                       # DriveProcess
        self.arm_points = lambda: None            # (n, 3) on the arm and on what it holds: no obstacles, for the process
        self.text = ''

    def drive(self, spot, cancelled=lambda: False, say=lambda text: None, object_there=False):
        """object_there: the spot is an object to be gripped, the lidar may see it there."""
        return self.loop(ToSpot(spot, object_there), cancelled, say)

    def drive_to(self, place, always, cancelled=lambda: False, say=lambda text: None, near=0.025, via=None, passing=lambda: None,
                 thing=None, off=lambda: None):
        """Quickly to a place (x, y, yaw) in odom, in any direction, turning on the way: nothing has to stay in the camera's view.

        always: (n, 2) obstacles in odom the lidar may not see. near: m that are near enough. via: (x, y, yaw) it passes first,
        then passing() is called. thing: (n, 2) in odom, the first is its middle: what it stops before. It must not touch
        that, but may come near. off() -> (x, y) in odom: so far beside the camera sees it meanwhile, None: not seen yet."""
        return self.loop(ToPlace(place, always, near, via, thing), cancelled, say, passing, off)

    def drive_up(self, via, goal, passing, known=(), cancelled=lambda: False, say=lambda text: None, always=(), quick=False):
        """In one go to a place right in front of something, facing it, past `via`: from there on it stands right.

        via: (x, y) in odom, metres. goal() -> ((x, y), yaw, ahead, hold), asked again and again: the place in odom, what it
        drives up to begins `ahead` m before the robot's middle now (behind that the lidar sees no obstacle; None: not measured, the
        place is `via`, and moves as the mark does), hold: does
        not end there yet. passing(): called once when `via` is passed. known: obstacles until then, (n, 2) in odom.
        always: the same, also after that. quick: until `via` as fast as drive_to()."""
        def given():
            pose = metres(self.odometry.pose)
            return goal(), pose
        return self.loop(UpTo(via, goal()[1], known, always, quick), cancelled, say, passing, given)

    def straight(self, distance, cancelled=lambda: False, say=lambda text: None, quick=False):
        """Drives `distance` metres straight ahead, negative: back, as long as the lidar sees it free.
        quick: speeds up and brakes smoothly instead of SLOW all the way."""
        say(f'{"Backing off" if distance < 0 else "Driving"} {abs(distance) * 100:.0f} cm ...')
        return self.loop(Straight(distance, quick), cancelled)

    def loop(self, drive, cancelled, say=lambda text: None, passing=lambda: None, given=lambda: None):
        """Drives until it is done. Returns (arrived, reason)."""
        interrupted, told = [], drive.passed
        self.take_chassis(lambda: interrupted.append(True))
        try:
            cycle = self.beside(drive, given) if self.process is not None else self.here(drive, given)
            for text, passed, end in cycle:
                if passed and not told:
                    told = True
                    passing()
                if end is not None:
                    return end
                if text and text != self.text:
                    self.text = text
                    say(text)
                if cancelled():
                    return False, 'stopped'
                if interrupted:
                    return False, JOYSTICK
        finally:
            if self.process is not None:
                self.process.stop()
            self.give_back_chassis()

    def here(self, drive, given):
        """Calculates in this thread. Yields (text, passed, end) after every step, end: (arrived, reason) or None."""
        last = time.monotonic()
        yield '', False, None
        while True:
            time.sleep(self.PERIOD)
            now = time.monotonic()
            dt, last = min(0.2, now - last), now
            self.cycle_time = now
            yield '', drive.passed, None                # stopped meanwhile?
            pose = self.odometry.pose
            if pose is None or now - self.odometry.pose_time > MAX_STALE:
                yield '', drive.passed, (False, 'no current odometry')
            command = drive.step(now, dt, metres(pose), self.lidar.points, now - self.lidar.scan_time, given())
            self.cycle_time = time.monotonic()
            if command.done:
                yield '', drive.passed, (command.ok, command.text)
            self.drive_node.publish_velocity(command.vx, command.vy, command.wz)
            yield command.text, drive.passed, None

    def beside(self, drive, given):
        """The same, but the process calculates and drives."""
        self.process.start(drive, given(), self.arm_points())
        while True:
            for status in self.process.news(self.PERIOD):
                self.cycle_time = time.monotonic()
                yield status
            self.process.tell(given(), self.arm_points())
            yield '', False, None

    def watchdog(self):
        if self.process is None:
            return super().watchdog()
        while self.driving:
            if time.monotonic() - self.cycle_time > self.SILENT:
                self.stop_robot()
            time.sleep(0.05)
