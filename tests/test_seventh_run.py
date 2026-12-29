"""26 stops just before an object, in the seventh run on the robot (2026-12-30). See recordings/README.md."""
import math
import types
import unittest
from unittest import mock

import numpy as np

from jetauto_panel.drive import approach as ap, navigate
from jetauto_panel.drive.spot_driver import ToPlace
from jetauto_panel.navigation import into_closest as ic
from jetauto_panel.navigation.annotations import CONTAINER, OBJECT

DT = 0.05


def outline(x, y, long, wide, angle=0.0):
    """Middle and border of a thing that lies there, as into_closest.border()."""
    c, s = math.cos(angle), math.sin(angle)
    side = np.linspace(-0.5, 0.5, 5)
    points = np.concatenate([[(0.0, 0.0)], *[[(long * u, wide * v), (long * v, wide * u)] for u in side for v in (-0.5, 0.5)]])
    return points @ np.array([[c, s], [-s, c]]) + (x, y)


def drive(place, always, thing, off=None, off_at=1.0, start=(0.0, 0.0, 0.0), seconds=20.0):
    """Robot that does what it is told 0.15 s later. Returns (command, pose, time, smallest distance of the body to `always`)."""
    drives, pose, late, nearest = ToPlace(place, always, 0.02, None, thing), np.array(start, float), [np.zeros(3)] * 3, math.inf
    for i in range(int(seconds / DT)):
        command = drives.step(i * DT, DT, tuple(pose), np.array([(-3.0, 0.0)]), 0.0, off if i * DT >= off_at else None)
        late.append(np.array([command.vx, command.vy, command.wz]))
        vx, vy, wz = late.pop(0)
        if math.hypot(vx, vy) < 0.04 and abs(wz) < 0.22:           # the wheels do not turn
            vx = vy = wz = 0.0
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose = pose + DT * np.array([c * vx - s * vy, s * vx + c * vy, wz])
        if len(always):
            nearest = min(nearest, ap.to_body(navigate.to_base(always, pose)).min())
        if command.done:
            break
    return command, pose, i * DT, nearest


NOTHING = np.zeros((0, 2))


class TheThingItself(unittest.TestCase):
    """11 stops: "something is in the way, 2 cm ahead" was what it wanted to grip, 3 - 5 cm before the end."""

    def test_near_enough(self):
        for before in (0.0, 0.01, 0.02, 0.03):
            thing = outline(0.60, 0.0, 0.06 + 2 * before, 0.04)       # reaches so much nearer than the place allows
            command, pose, _, _ = drive((0.40, 0.0, 0.0), NOTHING, thing)
            self.assertTrue(command.ok, f'{before} {command.text}')
            self.assertLess(math.dist(pose[:2], (0.40, 0.0)), 0.05)
            self.assertGreater(ap.to_body(navigate.to_base(thing, pose)).min(), 0.005)       # does not push it

    def test_not_from_far_away(self):
        command, pose, _, _ = drive((0.40, 0.0, 0.0), NOTHING, outline(0.60, 0.0, 0.24, 0.04))
        self.assertFalse(command.ok)

    def test_something_else_is_never_touched(self):
        for x in (0.565, 0.50, 0.45):
            command, pose, _, nearest = drive((0.40, 0.0, 0.0), outline(x, 0.0, 0.02, 0.2), outline(0.62, 0.0, 0.05, 0.04))
            self.assertGreater(nearest, 0.005)
            self.assertEqual(command.ok, x > 0.53, x)                 # near enough to grip it from there, or not


class BesideIt(unittest.TestCase):
    """What lay within 2 cm of the body at the start was no obstacle at all, else the robot could not have got away. It drove over a thing
    there and pushed it 14 cm (simulation)."""
    thing = outline(0.1, -0.17, 0.03, 0.03)               # beside its right side, 1.5 cm from it

    def test_does_not_drive_over_it(self):
        command, pose, _, nearest = drive((0.1, -0.5, 0.0), self.thing, None)
        self.assertGreater(nearest, 0.0)
        self.assertTrue(command.done)

    def test_gets_away_from_it(self):
        for place in ((0.0, 0.4, 0.0), (0.5, 0.0, 0.0), (-0.5, 0.1, 0.0), (0.4, 0.3, 1.5)):
            command, pose, seconds, nearest = drive(place, self.thing, None)
            self.assertTrue(command.ok, (place, command.text))
            self.assertGreater(nearest, 0.0)
            self.assertLess(seconds, 9.0)


class PlaceNotFreeAnyMore(unittest.TestCase):
    """6 stops: "no free way to the spot", 2 - 9 cm before it. The camera had seen the thing 3 - 7 cm beside, another one lies there."""

    def test_stands_elsewhere_around_it(self):
        thing = outline(0.90, 0.0, 0.05, 0.03)
        for other, off in (((0.70, -0.19), (0.0, -0.06)), ((0.68, 0.19), (0.0, 0.06)), ((0.88, 0.17), (-0.02, 0.06))):
            always = outline(*other, 0.05, 0.03)
            command, pose, seconds, nearest = drive((0.70, 0.0, 0.0), always, thing, off)
            self.assertTrue(command.ok, f'{other} {command.text}')
            self.assertGreater(nearest, 0.005, other)
            ahead, left = navigate.to_base(thing[:1] + off, pose)[0]
            self.assertAlmostEqual(math.hypot(ahead, left), 0.20, delta=0.05)
            self.assertLess(abs(math.atan2(left, ahead)), 0.3)
            self.assertLess(seconds, 12.0)

    def test_stays_if_it_is_free(self):
        always = outline(0.4, 0.6, 0.05, 0.03)
        command, pose, _, _ = drive((0.70, 0.0, 0.0), always, outline(0.90, 0.0, 0.05, 0.03), (0.0, 0.05))
        self.assertTrue(command.ok, command.text)
        self.assertLess(math.dist(pose[:2], (0.70, 0.05)), 0.03)



class TurnsTheShortWay(unittest.TestCase):
    """Every drive to the container: it turned away first, so that the lidar sees the way, and then all the way back."""

    def turned(self, place, start=(0.0, 0.0, 0.0), always=NOTHING, via=None):
        drives, pose, turned = ToPlace(place, always, 0.025, via, None), np.array(start, float), 0.0
        for i in range(400):
            command = drives.step(i * DT, DT, tuple(pose), np.array([(-3.0, 0.0)]), 0.0, None)
            if command.done:
                break
            c, s = math.cos(pose[2]), math.sin(pose[2])
            pose = pose + DT * np.array([c * command.vx - s * command.vy, s * command.vx + c * command.vy, command.wz])
            turned += abs(DT * command.wz)
        self.assertTrue(command.ok, command.text)
        self.assertLess(math.dist(pose[:2], place[:2]), 0.04)
        self.assertLess(abs(math.remainder(pose[2] - place[2], math.tau)), 0.15)
        return turned, i * DT

    def test_recorded_drives(self):
        """(start, place), how much it turned then. Computed from there: 2.1 to 3.3."""
        for start, place, then in (((0.55, -0.34, 1.89), (0.53, -0.47, 0.04), 4.6), ((0.64, -0.17, 1.61), (0.53, -0.47, 0.02), 4.9),
                                   ((0.62, -0.09, 1.75), (0.53, -0.47, 0.04), 4.6), ((0.71, -0.14, 1.20), (0.52, -0.46, 0.0), 4.8),
                                   ((0.49, -0.13, 1.82), (0.48, -0.45, -0.01), 4.8)):
            turned, seconds = self.turned(place, start)
            self.assertLess(turned, 3.4, start)
            self.assertLess(turned, then - 1.2, start)
            self.assertLess(seconds, 7.0)

    def test_every_direction(self):
        """Never much more than needed: at most until the way is at its side (95 degrees), and back."""
        side = navigate.Navigator.IN_VIEW
        for way in range(0, 360, 45):
            for face in (-150, -30, 0, 60, 120):
                a, f = math.radians(way), math.radians(face)
                turned, _ = self.turned((0.5 * math.cos(a), 0.5 * math.sin(a), f))
                needed = min(abs(h) + abs(g - h) for g in (f - math.tau, f, f + math.tau) for w in (a - math.tau, a, a + math.tau)
                             for h in [min(max(g, w - side), w + side)])
                self.assertLess(turned, needed + 0.6, (way, face))

    def test_way_around_something(self):
        """Back to the start at 687 s, behind it a box, then things beside the way. It turned towards the end as far as the next bit of the way
        allowed, the way bent back, and it turned again: 6.1 rad."""
        things = np.array([(-0.12, -0.97), (-0.12, -0.92), (-0.12, -0.87), (0.03, -0.87), (-0.18, -0.83), (-0.13, -0.82), (-0.08, -0.82),
                           (-0.03, -0.82), (0.07, -0.82), (-0.13, -0.77), (-0.08, -0.77), (-0.03, -0.77), (0.17, -0.76), (-0.13, -0.72),
                           (-0.08, -0.72), (-0.03, -0.72), (-0.08, -0.67), (-0.3, -0.08), (-0.35, -0.03), (-0.3, -0.03), (-0.3, 0.07)])
        box = np.array([(1.02, y) for y in np.arange(-0.66, -0.34, 0.04)] + [(0.98, y) for y in np.arange(-0.19, 0.06, 0.04)])
        turned, seconds = self.turned((-0.32, -0.46, 0.19), (0.78, -0.52, 0.0), np.vstack([things, box]), (0.61, -0.52, 0.0))
        self.assertLess(turned, 4.5)
        self.assertLess(seconds, 11.0)

    def test_the_way_bends_behind_it(self):
        """Around two things to the other side of a box (simulation "third"). "It does not get nearer to the spot" 3 s after the side to
        which it turned had changed, in half of the cases, and where a corner was near it stood 4 s: too slow for the wheels to turn."""
        random = np.random.default_rng(5)
        boxes = np.vstack([outline(0.11, -1.17, 0.33, 0.27, 0.6), outline(0.66, -0.77, 0.48, 0.32, 0.6)])
        for i in range(8):
            things = [outline(*(np.array(at) + random.normal(0, 0.02, 2)), 0.03, 0.03) for at in ((-0.26, -0.99), (-0.18, -0.78))]
            command, pose, seconds, nearest = drive((-0.45, -1.53, 0.60), np.vstack([*things, boxes]), None, start=(0.20, -0.54, -2.64))
            self.assertTrue(command.ok, (i, command.text))
            self.assertLess(seconds, 12.0)
            self.assertGreater(nearest, 0.0)

    def test_does_not_swing_before_the_container(self):
        """Seen in the simulation: 8 s to and fro. On the last bit it turned to the container, then the way was out of view, and it turned back."""
        from jetauto_panel.drive.spot_driver import UpTo
        for start, via in (((0.17, -0.30, -0.59), (1.22, -0.37, -2.54)), ((0.61, -0.26, 1.92), (0.53, -0.62, 0.06)), ((0.7, 0.1, 1.5), (0.5, -0.5, 0.0))):
            drives, pose, late, yaws = UpTo(via[:2], via[2], NOTHING, NOTHING, True), np.array(start, float), [np.zeros(3)] * 3, []
            for i in range(300):
                command = drives.step(i * DT, DT, tuple(pose), np.array([(-3.0, 0.0)]), 0.0, ((via[:2], via[2], None, True), tuple(pose)))
                if drives.passed:
                    break
                late.append(np.array([command.vx, command.vy, command.wz]))
                vx, vy, wz = late.pop(0)
                c, s = math.cos(pose[2]), math.sin(pose[2])
                pose = pose + DT * np.array([c * vx - s * vy, s * vx + c * vy, wz])
                yaws.append(pose[2])
            self.assertTrue(drives.passed)
            turns = np.sign(np.diff(yaws)[np.abs(np.diff(yaws)) > 0.01])
            self.assertLessEqual(np.count_nonzero(np.diff(turns)), 2, start)         # changes of direction
            self.assertLess(i * DT, 8.0)


def mark(kind, x, y, long, wide, height, number=1):
    corners = [(x + long * u, y + wide * v) for u, v in ((-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5))]
    return types.SimpleNamespace(id=number, kind=kind, x=x, y=y, outline=corners, size=(long, wide), height=height, label='', source='search')


class InOneGo(unittest.TestCase):
    """7 of 12 times it did not even try to put it in without stopping, since something small lay 15 - 19 cm beside the robot."""

    def room(self):
        info = types.SimpleNamespace(width=60, height=60, resolution=0.05, origin=types.SimpleNamespace(position=types.SimpleNamespace(x=-1.5, y=-1.5)))
        return ic.Room(types.SimpleNamespace(info=info, data=np.zeros(3600, np.int8)))

    def test_what_lies_beside_the_start_does_not_matter(self):
        box, start, place = mark(CONTAINER, 1.1, 0.0, 0.34, 0.27, 0.2), (0.6, 0.3, 1.6), (0.5, 0.0, 0.0)
        thing = lambda x, y: [mark(OBJECT, x, y, 0.05, 0.03, 0.03, 2)]
        self.assertTrue(ic.room_to_turn(self.room(), start, place, box, thing(0.6, 0.5)))       # it has just gripped beside that
        self.assertFalse(ic.room_to_turn(self.room(), start, place, box, thing(0.38, 0.1)))     # beside the way
        self.assertFalse(ic.room_to_turn(self.room(), start, place, box, thing(0.5, -0.19)))    # beside the place, where it turns


class PlaceFollowsTheBox(unittest.TestCase):
    """Three times it stood 4 - 9 cm too near to the box and did not see the rim: the odometry was off."""

    def test_the_mark_or_the_robot_was_corrected(self):
        box, seen, place = mark(CONTAINER, 1.1, 0.0, 0.34, 0.27, 0.2), mark(CONTAINER, 1.05, 0.0, 0.34, 0.27, 0.2), (0.5, 0.0, 0.0)
        moved, clock = [0.0], [0.0]
        chain = types.SimpleNamespace(now=lambda marker: seen, pose_in_odom=lambda p: (p[0] - moved[0], p[1], p[2]))
        with mock.patch.object(ic.time, 'monotonic', lambda: clock[0]):
            beside = ic.Beside(chain, box, place)
            for i in range(40):
                clock[0] = i * 0.05
                moved[0] = 0.0 if i != 20 else 0.5                # one jump of the map
                x, y, yaw = beside.pose()
                self.assertAlmostEqual(x, 0.45, delta=0.001)
            moved[0] = 0.04
            for i in range(40, 100):
                clock[0] = i * 0.05
                x, y, yaw = beside.pose()
            self.assertAlmostEqual(x, 0.41, delta=0.001)
            self.assertEqual(ic.Beside(chain, box, place, False).off(), (0.0, 0.0))

    def test_which_boxes(self):
        self.assertTrue(ic.follows_lidar(mark(CONTAINER, 1.1, 0.0, 0.34, 0.27, 0.2)))
        self.assertFalse(ic.follows_lidar(mark(CONTAINER, 1.1, 0.0, 0.34, 0.27, 0.08)))         # the lidar looks over it


if __name__ == '__main__':
    unittest.main()
