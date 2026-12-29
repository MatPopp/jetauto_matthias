"""What went wrong in the third run on the robot, 2026-12-29 (feature_definitions/put_into_closest.md): places, times and sizes are
those of the recording. No ROS runs and nothing moves."""
import math
import types
import unittest
from dataclasses import replace

import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.drive import navigate
from jetauto_panel.drive.spot_driver import ToPlace
from jetauto_panel.grip.plan import plan_put_into
from jetauto_panel.navigation import into_closest as ic
from jetauto_panel.navigation.annotations import CONTAINER, OBJECT, Marker
from jetauto_panel.search.memory import Entry, Sighting
from test_put_here import DT, IMAGING, drive
from test_put_into import container, held_object

TALL = Marker(12, CONTAINER, 0.657, -0.773, outline=[[0.55, -1.04], [0.94, -0.75], [0.76, -0.51], [0.37, -0.80]], height=0.226)


def thing(number, x, y, size=0.03):
    a = size / 2
    return Marker(number, OBJECT, x, y, outline=[[x - a, y - a], [x + a, y - a], [x + a, y + a], [x - a, y + a]], height=0.04)


def room():
    position = types.SimpleNamespace(x=-3.0, y=-4.0)
    return ic.Room(types.SimpleNamespace(data=[0] * 140 * 140, info=types.SimpleNamespace(
        width=140, height=140, resolution=0.05, origin=types.SimpleNamespace(position=position))))


class TallContainer(unittest.TestCase):
    """It was the nearest one six times and was used once: "there is no free way to the spot"."""
    ROBOT = (0.12, -0.47, -0.49)
    THINGS = [thing(1, 0.56, -0.47, 0.06), thing(11, 0.32, -0.36)]

    @staticmethod
    def beside_the_way(place, things):
        """m from the straight way up to the rim to the nearest thing."""
        end = place[0] + 0.33 * math.cos(place[2]), place[1] + 0.33 * math.sin(place[2])
        return min(np.hypot(*(ic.border(m) - np.array(p)).T).min() for m in things for p in np.linspace(place[:2], end, 12))

    def test_only_a_place_from_where_the_way_square_to_it_is_free(self):
        slanted = ic.place_to_stand(room(), self.ROBOT, TALL, self.THINGS, None, ic.UNDER)
        self.assertIsNotNone(slanted)                                       # that is where it went, and then got stuck
        place = ic.place_before_box(room(), self.ROBOT, TALL, self.THINGS, None, (ic.PASSING, ic.UP_TO))
        if place is not None:
            self.assertGreater(self.beside_the_way(place, self.THINGS), 0.16)

    def test_beside_what_lies_before_a_part_of_it(self):
        things = [thing(1, 0.42, -0.62)]                                    # before the left half of its front
        place = ic.place_before_box(room(), (0.55, -0.05, -1.0), TALL, things, None, (ic.PASSING, ic.UP_TO))
        self.assertIsNotNone(place)
        self.assertGreater(self.beside_the_way(place, things), 0.16)

    def test_the_wider_way_first(self):
        asked = []

        def straight(room, place, towards, go, box, others, margin):
            asked.append(margin)
            return margin == ic.UP_TO
        old, ic.straight_on_free = ic.straight_on_free, straight
        self.addCleanup(setattr, ic, 'straight_on_free', old)
        self.assertIsNotNone(ic.place_before_box(room(), self.ROBOT, TALL, [], None, (ic.PASSING, ic.UP_TO)))
        self.assertEqual(asked, sorted(asked, reverse=True))
        self.assertIsNone(ic.place_before_box(room(), self.ROBOT, TALL, []))

    def test_goes_in_where_the_way_is_free_not_where_it_was_clicked(self):
        from test_put_into import DriveThere
        rim = replace(container(500, 200, 250, 400), ends=(None, None))
        test = DriveThere('test_drives_looks_again_and_puts_it_in')
        test.setUp()
        self.addCleanup(test.doCleanups)
        put = test.make() or test.put
        put = getattr(test, 'action', put)
        pose = put.odometry.pose
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        put.aim = (pose.x - 100.0 * s) / 1000.0, (pose.y + 100.0 * c) / 1000.0           # 10 cm to its left
        put.check(types.SimpleNamespace(rim=rim))
        self.assertAlmostEqual(put.rim.point[1] - rim.point[1], 100.0, delta=1.0)
        put.aim = None
        put.check(types.SimpleNamespace(rim=rim))
        self.assertEqual(put.rim.point, rim.point)


class Bag(unittest.TestCase):
    """It stayed lying on the lower finger: the arm is nearly horizontal over a tall container."""
    RIM = container(200 + 40, 226, opening=300, width=400)

    def level(self, plan):
        """deg between the closing direction and the floor when it opens."""
        return abs(math.degrees(math.asin(geo.gripper_pose(plan.path[1])[2, 1])))

    def plan(self, length):
        held = held_object()
        if length is not None:
            held.grip = {**held.grip, 'length': length}
        plan = plan_put_into(held, self.RIM, IMAGING, with_way=False)
        self.assertEqual(plan.problem, '')
        return plan

    def test_the_fingers_are_side_by_side_for_small_things(self):
        self.assertLess(self.level(self.plan(50.0)), 5)
        self.assertLess(self.level(self.plan(100.0)), 5)

    def test_long_ones_and_unknown_ones_stay_parallel_to_the_rim(self):
        for length in (101.0, 130.0, None):
            plan = self.plan(length)
            self.assertAlmostEqual(abs(math.sin(math.radians(plan.closing_deg))), 0.0, places=6)


class Driving(unittest.TestCase):
    def test_no_way_the_last_2_cm(self):
        """Ended with "object of type 'NoneType' has no len()"."""
        around = np.array([(x, y) for x in (-0.15, 0.15) for y in (-0.1, 0.0, 0.1)] + [(0.0, 0.15), (0.0, -0.15)])
        for off in (0.022, 0.028):
            navigator = navigate.Navigator(face=0.0, near=0.02, looks=True, always=around)
            for step in range(200):
                command = navigator.step(DT, (0, 0, 0), (off, 0), np.zeros((0, 2)), 0.0, step * DT)
                if command.done:
                    break
            self.assertTrue(command.ok, command.text)

    @staticmethod
    def turned(poses):
        return float(np.abs(np.diff(np.unwrap(poses[:, 2]))).sum())

    @staticmethod
    def backwards(poses):
        """m driven to where the lidar does not see."""
        way = np.diff(poses[:, :2], axis=0)
        length = np.hypot(*way.T)
        off = np.abs([navigate.wrap(a) for a in np.arctan2(way[:, 1], way[:, 0]) - poses[:-1, 2]])
        return float(length[(length > 1e-5) & (off > math.radians(110))].sum())

    def test_the_short_way_round(self):
        """It set off to the west, to look east at the end: it turned by 2.7 rad to the wrong side first instead of 0.7."""
        command, poses, _ = drive((-0.54, 0.05), pose=(0.46, -0.13, -1.31), face=0.0, looks=True, near=0.025)
        self.assertTrue(command.ok, command.text)
        self.assertLess(self.turned(poses), 3.0)
        self.assertLess(self.backwards(poses), 0.12)

    def test_in_all_directions(self):
        for way in np.arange(-math.pi, math.pi, math.pi / 6):
            for face in (-2.5, -1.0, 0.0, 1.0, 2.5):
                command, poses, _ = drive((math.cos(way), math.sin(way)), face=face, looks=True, near=0.025)
                self.assertTrue(command.ok, (way, face, command.text))
                self.assertLess(self.backwards(poses), 0.14, (way, face))
                self.assertLess(self.turned(poses), 2 * math.pi, (way, face))

    def test_backs_off_only_as_far_as_it_has_to(self):
        """10 cm from the container, then to something behind it: it went 18 - 30 cm before it turned."""
        drives = ToPlace((-0.8, 0.3, 2.5), np.zeros((0, 2)), 0.02, (-0.16, 0.0, 0.0), None)       # `via` counts 6 cm before
        pose, late, passed = np.zeros(3), [(0.0, 0.0, 0.0)] * 4, None
        poses = [pose.copy()]
        for step in range(1200):
            command = drives.step(step * DT, DT, tuple(pose), np.zeros((0, 2)), 0.0, None)
            if command.done:
                break
            if drives.passed and passed is None:
                passed = pose.copy()
            late.append((command.vx, command.vy, command.wz))
            vx, vy, wz = late.pop(0)
            c, s = math.cos(pose[2]), math.sin(pose[2])
            pose = pose + DT * np.array([c * vx - s * vy, s * vx + c * vy, wz])
            poses.append(pose)
        self.assertTrue(command.ok, command.text)
        self.assertLess(passed[0], -0.09)                                   # the gripper is out of the container
        self.assertLess(self.backwards(np.array(poses)), 0.16)


class ArmOnTheWay(unittest.TestCase):
    def test_aims_from_where_the_robot_will_stand(self):
        """It turned up to 85 deg to the side first, while the robot turned towards the object."""
        chain = types.SimpleNamespace(put_into=types.SimpleNamespace(odometry=types.SimpleNamespace(pose=ic.OdomPose(0.0, 0.0, 0.0))),
                                      in_odom=lambda places: np.array(places, float))
        ahead = ic.GOAL[0]
        watch = ic.Watch(chain, thing(1, 0.0, 0.8), (0.0, 0.8 - ahead, math.pi / 2))
        x, y, _ = watch.target.in_base(watch.goal)
        self.assertLess(abs(math.degrees(math.atan2(y, x))), 1.0)
        x, y, _ = watch.target.in_base(chain.put_into.odometry.pose)
        self.assertGreater(abs(math.degrees(math.atan2(y, x))), 80.0)


class LargerMark(unittest.TestCase):
    """33 x 27 cm became 60 x 34 cm for four minutes."""

    @staticmethod
    def seen(x0, x1, y0=0.0, y1=0.27):
        outline = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
        return Sighting(CONTAINER, outline.mean(0), outline, (x1 - x0, y1 - y0), 0.2, 0.7, -math.pi / 2, True)

    def entry(self, times=6):
        s = self.seen(0.0, 0.33)
        entry = Entry(9, CONTAINER, s.center, s.outline, s.size, s.height)
        for _ in range(times):
            entry.add(self.seen(0.0, 0.33))
        return entry

    def cut(self, x1):
        """Cut off on one side: "at least so far"."""
        return replace(self.seen(0.0, x1), whole=False, cut=('left', 'right'))

    def test_one_image_does_not_make_it_larger(self):
        entry = self.entry()
        entry.views = [replace(v, cut=('left', 'right')) for v in entry.views]
        entry.add(self.cut(0.60))
        self.assertAlmostEqual(entry.size[0], 0.33, delta=0.03)
        entry.add(self.seen(0.0, 0.33))
        entry.add(self.cut(0.60))
        self.assertAlmostEqual(entry.size[0], 0.33, delta=0.03)

    def test_cut_off_ones_never_do(self):
        """Since 2026-12-30 only views that show all of a box tell its size."""
        entry = self.entry()
        for _ in range(4):
            entry.add(self.cut(0.60))
        self.assertAlmostEqual(entry.size[0], 0.33, delta=0.03)

    def test_five_whole_ones_do(self):
        """Another box stands there now."""
        entry = self.entry()
        for _ in range(6):
            entry.add(self.seen(0.0, 0.60))
        self.assertAlmostEqual(entry.size[0], 0.60, delta=0.03)


if __name__ == '__main__':
    unittest.main()
