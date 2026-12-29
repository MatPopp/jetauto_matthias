"""Grip Object: the choice of the clicked object, and the whole chain with the real grip widget on a simulated arm.
Nothing real moves."""
import json
import os
import tempfile
import threading
import time
import types
import unittest

import cv2
import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.tracking import object_tracker as ot
from helpers import FakeArm, FakeJoints, IMAGING, K, grip_at, pixel_of, fast_clock

try:
    from jetauto_panel.grip import grip_widget as gw
    from jetauto_panel.grip import grip_object as go
    from jetauto_panel.grip.drive_closer import DriveCloser
    from jetauto_panel.drive.takeover import JOYSTICK
except ImportError:
    gw = go = None


setUpModule, tearDownModule = fast_clock()


class Nearest(unittest.TestCase):
    def labels(self):
        labels = np.zeros((400, 640), np.uint16)
        labels[100:140, 100:140] = 1
        labels[200:230, 400:430] = 2
        return labels

    def test_inside_an_object(self):
        self.assertEqual(go.nearest_object(self.labels(), (120, 120), 1.0), (0, 0.0))
        self.assertEqual(go.nearest_object(self.labels(), (410, 210), 1.0), (1, 0.0))

    def test_beside_an_object_with_the_distance_in_mm(self):
        index, distance = go.nearest_object(self.labels(), (150, 120), 0.7)         # 11 px from the object 0 (x 139)
        self.assertEqual(index, 0)
        self.assertAlmostEqual(distance, 11 * 0.7, delta=0.01)

    def test_the_nearer_one_wins_and_scale_is_per_object(self):
        self.assertEqual(go.nearest_object(self.labels(), (390, 215), 1.0)[0], 1)
        # the object 1 is nearer in pixels (10) but each pixel is 5 mm there: 50 mm, the object 0 is 250 px = 250 mm away
        index, distance = go.nearest_object(self.labels(), (390, 215), {0: 1.0, 1: 5.0})
        self.assertEqual((index, distance), (1, 50.0))

    def test_empty(self):
        self.assertEqual(go.nearest_object(np.zeros((10, 10), np.uint16), (5, 5), 1.0), (None, None))


class FakeCapture:
    """The service of grip/suggestion_node.py"""
    def __init__(self, scene):
        self.scene = scene

    def wait_for_service(self, timeout_sec=0):
        return True

    def call_async(self, request):
        reply = types.SimpleNamespace(success=True, message=json.dumps(self.scene))
        future = types.SimpleNamespace(result=lambda: reply, add_done_callback=lambda cb: cb(future))
        return future


class FakeDriver:
    def __init__(self):
        self.running, self.thread, self.after, self.stopped = False, None, None, []

    def start(self, after=None):
        self.after = after
        self.running = True

    def stop(self, reason='stopped', wait=True):
        self.stopped.append(reason)


@unittest.skipIf(go is None, 'ROS 2 is not sourced')
class Chain(unittest.TestCase):
    OBJECTS = ((190, 10, 29, 29), (200, -60, 25, 25))          # x, y, height, width: on the floor, base_link

    def make(self, click, ratings=('good', 'good'), drive_ok=True, labels=True, arm=None, objects=None, closer=None):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        config = os.path.join(folder.name, 'config.json')
        with open(config, 'w') as f:
            json.dump({'imaging_pose': IMAGING, 'correction_mm': [0, 0, 0]}, f)
        self.arm = FakeArm(object_width=29, **({} if arm is None else {'start': arm}))
        self.w = gw.GripWidget(self.arm, FakeJoints(), config)

        scene_folder = os.path.join(folder.name, 'scene')
        os.makedirs(scene_folder)
        cv2.imwrite(os.path.join(scene_folder, 'rgb.png'), np.zeros((400, 640, 3), np.uint8))
        grips, image = [], np.zeros((400, 640), np.uint16)
        for i, ((x, y, height, width), rating) in enumerate(zip(objects or self.OBJECTS, ratings)):
            grip = grip_at(x, y, height, width, rating=rating)
            grip['object_index'] = i
            if rating == 'not grippable':
                grip['problems'] = ['too slippery']
            grips.append(grip)
            u, v = pixel_of((x, y, geo.FLOOR_Z + height), IMAGING)
            cv2.circle(image, (int(u), int(v)), 14, i + 1, -1)
        if labels:
            cv2.imwrite(os.path.join(scene_folder, 'labels.png'), image)
        self.w.capture_client = FakeCapture({'folder': scene_folder, 'fx': float(K[0, 0]), 'grips': grips,
                                             'nearest_depth': None})
        follower = types.SimpleNamespace(pose=ot.OdomPose(0, 0, 0), K=K, twist=(0.0, 0.0, 0.0),
                                         target=ot.Target(click, ot.OdomPose(0, 0, 0)))
        self.driver = FakeDriver()
        self.go = go.GripObject(self.w, self.driver, follower)
        self.go.SETTLE = 0.05
        if closer:
            closer(self, follower, scene_folder)
        self.texts = []
        self.go.on_text = self.texts.append
        self.go.start()
        self.assertTrue(self.driver.running)
        self.go.arrived('Arrived' if drive_ok else 'something is in the way', drive_ok)
        end = time.monotonic() + 120
        while time.monotonic() < end and not (self.texts and self.texts[-1].startswith('Grip Object')):
            time.sleep(0.1)
        time.sleep(0.2)
        return self.texts[-1]

    def selected_object(self):
        return self.w.plans[self.w.select.value].grip['object_index']

    def test_grips_the_clicked_object(self):
        text = self.make((190, 10, geo.FLOOR_Z + 29))
        self.assertIn('Holding', text, self.texts)
        self.assertEqual(self.selected_object(), 0)
        self.assertIsNotNone(self.w.held)

    def test_takes_the_image_from_where_the_arm_is_if_that_is_near_enough(self):
        near = [IMAGING[0] + 20, IMAGING[1], IMAGING[2], IMAGING[3] + 10, IMAGING[4]]
        self.assertIn('Looking for grips', ' '.join(self.texts) if self.make((190, 10, geo.FLOOR_Z + 29), arm=near) else '')
        np.testing.assert_allclose(self.w.image_pulses, near, atol=1)          # and calculates with that place

    def test_goes_to_the_imaging_position_first_if_the_arm_is_far_from_it(self):
        far = [IMAGING[0] + 90, *IMAGING[1:]]
        self.make((190, 10, geo.FLOOR_Z + 29), arm=far)
        self.assertLess(abs(self.w.image_pulses[0] - IMAGING[0]), 8)

    def test_grips_the_other_one_if_that_was_clicked(self):
        text = self.make((200, -60, geo.FLOOR_Z + 25))
        self.assertIn('Holding', text, self.texts)
        self.assertEqual(self.selected_object(), 1)

    def test_a_click_a_little_beside_the_object_still_counts(self):
        text = self.make((190, 10 + 20, geo.FLOOR_Z + 29))          # 20 mm to the side
        self.assertEqual(self.selected_object(), 0)
        self.assertIn('Holding', text)

    def test_bare_floor_grips_nothing_and_says_why(self):
        text = self.make((240, 110, geo.FLOOR_Z))
        self.assertIn('not gripped', text)
        self.assertIn('Nothing found at the clicked spot', text)
        self.assertIsNone(self.w.held)
        self.assertFalse(any(t.get(10, 0) > geo.GRIPPER_OPEN + 1 for _, t in self.arm.log))      # fingers never closed
        self.assertFalse(self.w.joints.paused)
        self.assertFalse(self.w.busy.locked())

    def test_an_object_rated_not_grippable_is_tried(self):
        text = self.make((200, -60, geo.FLOOR_Z + 25), ratings=('good', 'not grippable'))
        self.assertIn('Holding', text, self.texts)
        self.assertEqual(self.selected_object(), 1)

    def test_drives_closer_if_out_of_reach(self):
        drives = []

        def closer(test, follower, folder):
            def drive(spot, cancelled, say, object_there=False):
                # 11 cm ahead: the object is now at x = 190, the next image shows it there
                drives.append((spot, object_there))
                follower.pose = ot.OdomPose(110, 0, 0)
                image = np.zeros((400, 640), np.uint16)
                u, v = pixel_of((190, 0, geo.FLOOR_Z + 29), IMAGING)
                cv2.circle(image, (int(u), int(v)), 14, 1, -1)
                cv2.imwrite(os.path.join(folder, 'labels.png'), image)
                grip = grip_at(190, 0, 29, 29)
                grip['object_index'] = 0
                test.w.capture_client = FakeCapture({'folder': folder, 'fx': float(K[0, 0]), 'grips': [grip],
                                                     'nearest_depth': None})
                return True, 'Arrived'
            test.w.drive_closer = DriveCloser(test.w, types.SimpleNamespace(drive=drive), follower)
            test.w.drive_closer.SETTLE = 0.05

        text = self.make((300, 0, geo.FLOOR_Z + 29), objects=((300, 0, 29, 29),), closer=closer)
        self.assertIn('Holding', text, self.texts)
        self.assertEqual(len(drives), 1)
        np.testing.assert_allclose(drives[0][0], (0.30, 0.0), atol=0.005)
        self.assertTrue(drives[0][1])

    def beside(self, ok, reason='Arrived', at=(200, -60)):
        """The clicked object is within reach, but 8 cm beside the best place. The robot moves so that it is there, or not."""
        drives = []

        def closer(test, follower, folder):
            def drive(spot, cancelled, say, object_there=False):
                drives.append(spot)
                x, y = (210, 10) if ok else at
                if ok:
                    follower.pose = ot.OdomPose(at[0] - x, at[1] - y, 0)
                image = np.zeros((400, 640), np.uint16)
                u, v = pixel_of((x, y, geo.FLOOR_Z + 40), IMAGING)
                cv2.circle(image, (int(u), int(v)), 14, 1, -1)
                cv2.imwrite(os.path.join(folder, 'labels.png'), image)
                grip = dict(grip_at(x, y, 40, 25), object_index=0)
                test.w.capture_client = FakeCapture({'folder': folder, 'fx': float(K[0, 0]), 'grips': [grip],
                                                     'nearest_depth': None})
                return ok, reason
            test.w.drive_closer = DriveCloser(test.w, types.SimpleNamespace(drive=drive), follower)
            test.w.drive_closer.SETTLE = 0.05
        return self.make((*at, geo.FLOOR_Z + 40), objects=((*at, 40, 25),), closer=closer), drives

    def test_moves_if_the_object_is_too_far_beside_the_best_place(self):
        text, drives = self.beside(ok=True)
        self.assertIn('Holding', text, self.texts)
        self.assertEqual(len(drives), 1)
        np.testing.assert_allclose(self.w.held.top[:2], (210, 10), atol=5)

    def test_grips_from_here_if_it_cannot_move(self):
        text, drives = self.beside(ok=False, reason='Stopped: there is no free way to the spot')
        self.assertIn('Holding', text, self.texts)
        self.assertEqual(len(drives), 1)                            # not tried again
        np.testing.assert_allclose(self.w.held.top[:2], (200, -60), atol=5)

    def test_a_joystick_ends_it_also_then(self):
        text, _ = self.beside(ok=False, reason=JOYSTICK)
        self.assertIn('not gripped', text)
        self.assertIsNone(self.w.held)

    def test_does_not_move_for_a_few_cm(self):
        for at in ((190, 10), (240, 10), (210, -20)):
            text, drives = self.beside(ok=True, at=at)
            self.assertEqual(drives, [], at)
            self.assertIn('Holding', text)

    def test_a_failed_drive_means_no_grip(self):
        text = self.make((190, 10, geo.FLOOR_Z + 29), drive_ok=False)
        self.assertIn('not gripped', text)
        self.assertIn('in the way', text)
        self.assertEqual(self.arm.log, [])                          # the arm did not move at all

    def test_an_old_grip_suggestion_without_object_image(self):
        text = self.make((190, 10, geo.FLOOR_Z + 29), labels=False)
        self.assertIn('grip/suggestion_node.py', text)
        self.assertIsNone(self.w.held)

    def test_refuses_to_start_while_the_arm_is_busy(self):
        self.make((190, 10, geo.FLOOR_Z + 29))
        self.w.busy.acquire()
        try:
            with self.assertRaises(RuntimeError):
                self.go.start()
        finally:
            self.w.busy.release()

    def test_stop_stops_the_drive_and_the_arm(self):
        self.make((190, 10, geo.FLOOR_Z + 29))
        self.go.stop()
        self.assertIn('STOP', self.driver.stopped)
        self.assertTrue(self.w.mover.stop_event.is_set())


if __name__ == '__main__':
    unittest.main()
