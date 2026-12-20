"""Following an object in the image and in the odom frame. Synthetic images, no robot, no ROS."""
import math
import os
import sys
import types
import unittest

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
from test_click_target import IMAGING, K, H, W, pixel_of
import click_target
import object_tracker as ot

SIZE = (W, H)


def background(seed=1):
    noise = np.random.RandomState(seed).randint(0, 255, (H // 4, W // 4), np.uint8)
    return cv2.GaussianBlur(cv2.resize(noise, (W, H), interpolation=cv2.INTER_CUBIC), (0, 0), 3)


def blob(seed=7, size=64):
    rng = np.random.RandomState(seed)
    return cv2.GaussianBlur(rng.randint(0, 255, (size, size), np.uint8), (0, 0), 1.5)


def scene(u, v, back=None, patch=None, covered=False):
    image = (back if back is not None else background()).copy()
    patch = patch if patch is not None else blob()
    h = patch.shape[0] // 2
    if h <= u < W - h and h <= v < H - h:
        image[int(v) - h:int(v) + h, int(u) - h:int(u) + h] = patch
    if covered:
        image[:, int(u) - 70:int(u) + 70] = 128
    return cv2.merge([image] * 3)


class Template(unittest.TestCase):
    def test_finds_the_object_after_it_moved(self):
        t = ot.TemplateTracker(scene(300, 200), 300, 200)
        found = t.update(scene(330, 215))
        self.assertEqual(found.state, ot.SEEN)
        self.assertLess(math.dist(found.pixel, (330, 215)), 1.5)

    def test_follows_a_slow_drift_over_many_images(self):
        t = ot.TemplateTracker(scene(200, 200), 200, 200)
        for i in range(1, 40):
            found = t.update(scene(200 + 6 * i, 200 - 2 * i))
            self.assertEqual(found.state, ot.SEEN, i)
        self.assertLess(math.dist(found.pixel, (200 + 6 * 39, 200 - 2 * 39)), 1.5)

    def test_covered_is_lost_and_found_again_anywhere(self):
        t = ot.TemplateTracker(scene(300, 200), 300, 200)
        self.assertEqual(t.update(scene(300, 200, covered=True)).state, ot.LOST)
        found = t.update(scene(450, 120))              # uncovered, and elsewhere in the image
        self.assertEqual(found.state, ot.SEEN)
        self.assertLess(math.dist(found.pixel, (450, 120)), 1.5)

    def test_an_empty_scene_is_no_match(self):
        t = ot.TemplateTracker(scene(300, 200), 300, 200)
        self.assertEqual(t.update(scene(-100, -100, back=background(2))).state, ot.LOST)

    def test_too_close_to_the_border(self):
        with self.assertRaises(ValueError):
            ot.TemplateTracker(scene(300, 200), 10, 200)

    def test_prediction_helps_with_a_big_jump(self):
        t = ot.TemplateTracker(scene(100, 200), 100, 200)
        found = t.update(scene(500, 200), expected=(495, 205))
        self.assertEqual(found.state, ot.SEEN)


class World(unittest.TestCase):
    def test_odom_roundtrip(self):
        pose = ot.OdomPose(1200.0, -300.0, math.radians(35))
        p = (500.0, 100.0, 12.0)
        back = ot.odom_to_base(ot.base_to_odom(p, pose), pose)
        self.assertLess(math.dist(back, p), 1e-9)

    def test_robot_moves_forward_the_object_comes_closer(self):
        pose0 = ot.OdomPose(0, 0, 0)
        target = ot.Target((600.0, 100.0, -25.0), pose0)
        self.assertAlmostEqual(target.in_base(ot.OdomPose(200, 0, 0))[0], 400.0)
        # turned to the left by 90 degrees: what was to the left is now in front
        x, y, _ = target.in_base(ot.OdomPose(0, 0, math.pi / 2))
        self.assertAlmostEqual(x, 100.0)
        self.assertAlmostEqual(y, -600.0)

    def test_prediction_matches_the_pixel_it_was_made_from(self):
        depth_spot = click_target.locate(380, 250, np.full((H, W), 700, np.uint16), K, IMAGING)
        target = ot.Target(depth_spot.point, ot.OdomPose(50, 20, 0.2))
        u, v = target.predict(ot.OdomPose(50, 20, 0.2), IMAGING, K, SIZE)
        self.assertAlmostEqual(u, 380, delta=0.01)
        self.assertAlmostEqual(v, 250, delta=0.01)

    def test_behind_the_camera_is_no_pixel(self):
        target = ot.Target((0.0, 0.0, 2000.0), ot.OdomPose(0, 0, 0))     # high above the camera, which looks down
        self.assertIsNone(target.predict(ot.OdomPose(0, 0, 0), IMAGING, K, SIZE))

    def test_a_far_jump_of_the_measurement_is_not_believed(self):
        target = ot.Target((600.0, 0.0, 0.0), ot.OdomPose(0, 0, 0))
        self.assertFalse(target.move_towards((900.0, 0.0, 0.0), ot.OdomPose(0, 0, 0)))
        self.assertTrue(target.move_towards((630.0, 0.0, 0.0), ot.OdomPose(0, 0, 0)))
        self.assertAlmostEqual(target.point[0], 609.0)


class Handles:
    """A fake ROS node that only remembers the callbacks."""
    def __init__(self):
        self.callbacks = {}
        self.errors = []

    def create_subscription(self, kind, topic, callback, qos):
        self.callbacks[kind.__name__] = callback

    def get_logger(self):
        return types.SimpleNamespace(error=lambda text, **k: self.errors.append(text))


try:
    import object_follower as of
except ImportError:
    of = None


def image_message(image):
    return types.SimpleNamespace(encoding='bgr8', data=image.tobytes(), height=H, width=W,
                                 header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=0, nanosec=0)))


def odom_message(pose):
    q = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(pose.yaw / 2), w=math.cos(pose.yaw / 2))
    position = types.SimpleNamespace(x=pose.x / 1000, y=pose.y / 1000, z=0.0)
    twist = types.SimpleNamespace(linear=types.SimpleNamespace(x=0.1, y=0.0, z=0.0),
                                  angular=types.SimpleNamespace(x=0.0, y=0.0, z=0.2))
    return types.SimpleNamespace(pose=types.SimpleNamespace(pose=types.SimpleNamespace(position=position, orientation=q)),
                                 twist=types.SimpleNamespace(twist=twist))


def servo_message(pulses):
    return types.SimpleNamespace(servo_state=[types.SimpleNamespace(id=i + 1, position=int(p)) for i, p in enumerate(pulses)])


@unittest.skipIf(of is None, 'ROS 2 is not sourced')
class Follower(unittest.TestCase):
    """The robot drives (odometry changes), the object lies still in the world: the images show it where it
    must be seen from that pose."""

    def setUp(self):
        self.node = Handles()
        self.f = of.ObjectFollower(self.node)
        self.updates = []
        self.f.listener = self.updates.append
        self.back = background()
        self.pose = ot.OdomPose(0, 0, 0)
        c = self.node.callbacks
        c['CameraInfo'](types.SimpleNamespace(k=K.flatten()))
        c['ServoStateList'](servo_message(IMAGING))
        self.world = ot.base_to_odom(click_target.locate(
            380, 250, np.full((H, W), 700, np.uint16), K, IMAGING).point, self.pose)
        self.send(covered=False)
        self.f.start(380, 250, ot.odom_to_base(self.world, self.pose), click_target.DEPTH)

    def expected(self):
        return ot.Target(ot.odom_to_base(self.world, self.pose), self.pose).predict(self.pose, IMAGING, K, SIZE)

    def send(self, covered):
        self.node.callbacks['Odometry'](odom_message(self.pose))
        u, v = ot.project(ot.odom_to_base(self.world, self.pose), IMAGING, K, SIZE)
        self.node.callbacks['Image'](image_message(scene(u, v, self.back, covered=covered)))

    def test_crosshair_stays_on_the_object_while_driving(self):
        for i in range(1, 8):
            self.pose = ot.OdomPose(12.0 * i, 4.0 * i, math.radians(1 * i))
            self.send(False)
            u, v = self.expected()
            self.assertEqual(self.updates[-1].state, ot.SEEN, i)
            self.assertLess(math.dist(self.updates[-1].pixel, (u, v)), 2.0)

    def test_covered_shows_the_odometry_place_and_finds_it_again(self):
        self.pose = ot.OdomPose(40, 0, 0.05)
        self.send(False)
        self.pose = ot.OdomPose(90, 20, 0.1)
        self.send(True)
        last = self.updates[-1]
        self.assertEqual(last.state, ot.LOST)
        self.assertIn('odometry', last.text)
        self.assertLess(math.dist(last.pixel, self.expected()), 1.0)
        self.pose = ot.OdomPose(120, 30, 0.12)
        self.send(False)
        self.assertEqual(self.updates[-1].state, ot.SEEN)

    def test_out_of_the_image_has_no_crosshair(self):
        self.pose = ot.OdomPose(0, 0, math.radians(150))       # turned far to the left: the object is far to the right
        self.send(False)
        last = self.updates[-1]
        self.assertEqual(last.state, ot.LOST)
        self.assertIsNone(last.pixel)

    def test_the_robot_velocity_from_odometry_is_kept(self):
        self.assertEqual(self.f.twist, (100.0, 0.0, 0.2))

    def test_stop_ends_the_reports(self):
        n = len(self.updates)
        self.f.stop()
        self.send(False)
        self.assertEqual(len(self.updates), n)
        self.assertEqual(self.node.errors, [])


if __name__ == '__main__':
    unittest.main()
