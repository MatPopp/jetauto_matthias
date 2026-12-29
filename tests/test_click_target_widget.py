"""The RGB pane of the panel with a simulated arm and camera. Nothing real is moved or read.

Needs a shell where ROS 2 is sourced, skipped otherwise."""
import json
import threading
import time
import types
import unittest

import numpy as np

from helpers import H, IMAGING, K, W, pixel_of, render_depth, render_solids
from jetauto_panel.arm import geometry as geo
from jetauto_panel.tracking import click_target, object_tracker as tracking

try:
    from jetauto_panel.tracking import click_target_widget as ctw
except ImportError:
    ctw = None


class FakeNode:
    def __init__(self):
        self.pos = {i + 1: float(p) for i, p in enumerate(IMAGING)}
        self.reads = 0
        self.drift = 0.0                  # servo steps the arm moves with every reading
        self.logged = []

    def create_subscription(self, *args, **kwargs):
        pass

    def query_servo_positions(self, ids, callback):
        self.reads += 1
        self.pos[2] += self.drift
        state = [types.SimpleNamespace(position=[int(round(self.pos[i]))]) for i in ids]
        reply = types.SimpleNamespace(success=True, state=state)
        threading.Thread(target=callback, args=(types.SimpleNamespace(result=lambda: reply),)).start()

    def get_logger(self):
        log = lambda text, **kwargs: self.logged.append(text)
        return types.SimpleNamespace(info=log, warn=log)


def depth_message(depth):
    return types.SimpleNamespace(data=depth.astype(np.uint16).tobytes(), height=H, width=W, encoding='16UC1')


@unittest.skipIf(ctw is None, 'ROS 2 is not sourced')
class ClickOnTheImage(unittest.TestCase):
    def setUp(self):
        self.node = FakeNode()
        self.w = ctw.ClickTargetWidget(self.node, 'http://localhost/stream')
        self.w.on_info(types.SimpleNamespace(k=K.flatten()))
        self.depth = render_depth(IMAGING, [(210, 250, 20, 60, 30)])
        self.w.on_depth(depth_message(self.depth))

    def click(self, x, y):
        self.w.text.object = ''
        self.w.camera.clicked = json.dumps({'x': x, 'y': y, 'n': time.time()})
        for _ in range(100):
            if self.w.text.object:
                break
            time.sleep(0.05)
        time.sleep(0.1)
        return self.w.text.object

    def test_box_on_the_floor(self):
        u, v = pixel_of((230, 40, geo.FLOOR_Z + 30), IMAGING)
        text = self.click(u, v)
        for part in ('23.0 cm forward', '4.0 cm left', 'Height 30 mm', 'From depth'):
            self.assertIn(part, text)
        position = self.w.camera.crosshair_position
        self.assertAlmostEqual(position[0], u, delta=0.1)
        self.assertEqual(json.loads(self.w.camera.crosshair)['color'], '#30ff30')
        self.assertIn('cm', json.loads(self.w.camera.crosshair)['label'])

    def test_rim_is_described_and_marked(self):
        self.w.on_depth(depth_message(render_solids(IMAGING, [(210, 250, -20, 60, 60)])))
        u, v = pixel_of((230, 40, geo.FLOOR_Z + 60), IMAGING)
        self.assertIn('Edge: 6.0 cm high', self.click(u, v))
        self.assertGreaterEqual(len(json.loads(self.w.camera.line)['points']), 3)
        self.w.on_follow(types.SimpleNamespace(text='seen', pixel=(u + 5, v), source=click_target.DEPTH, state=ctw.SEEN))
        self.assertTrue(self.w.camera.line)
        self.w.on_follow(types.SimpleNamespace(text='seen', pixel=(u + 40, v), source=click_target.DEPTH, state=ctw.SEEN))
        self.assertEqual(self.w.camera.line, '')                     # the robot has moved
        self.click(u, v)
        self.assertIn('No rim', self.click(*pixel_of((250, -60, geo.FLOOR_Z), IMAGING)))
        self.assertEqual(self.w.camera.line, '')

    def test_guess_without_a_current_depth_image(self):
        u, v = pixel_of((250, -30, geo.FLOOR_Z), IMAGING)
        self.w.depth_time -= 5                                       # the camera stopped a while ago
        text = self.click(u, v)
        self.assertIn('GUESS', text)
        self.assertIn('25.0 cm forward', text)
        self.assertEqual(json.loads(self.w.camera.crosshair)['color'], '#ffa000')

    def test_no_depth_image_at_all(self):
        self.w.depth_msg = None
        self.assertIn('GUESS', self.click(*pixel_of((250, -30, geo.FLOOR_Z), IMAGING)))

    def test_arm_moving(self):
        self.node.drift = 4.0
        self.assertIn('arm was moving', self.click(320, 300))

    def test_arm_pose_of_the_click_is_used(self):
        self.node.pos = {1: 500.0, 2: 560.0, 3: 300.0, 4: 230.0, 5: 515.0}
        pose = (500, 560, 300, 230, 515)
        self.w.on_depth(depth_message(render_depth(pose)))
        u, v = 320, 300
        text = self.click(u, v)
        point = geo.camera_pose(pose)
        ray = np.array([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], 1.0])
        direction = point[:3, :3] @ ray
        reach = (geo.FLOOR_Z - point[2, 3]) / direction[2]
        expected = point[:3, 3] + direction * reach
        self.assertIn(f'{int(abs(expected[0]) / 10)}.', text)
        self.assertNotIn('edge', text)

    def test_no_camera_info(self):
        self.w.K = None
        self.assertIn('Cannot tell', self.click(100, 100))

    def test_menu_choice_is_not_available_yet(self):
        u, v = pixel_of((230, 40, geo.FLOOR_Z + 30), IMAGING)
        self.w.camera.set_crosshair(5, 5)
        self.w.text.object = ''
        self.w.camera.chosen = json.dumps({'action': 'Grip Object', 'x': u, 'y': v, 'n': 1})
        for _ in range(100):
            if self.w.text.object:
                break
            time.sleep(0.05)
        self.assertIn('not available yet', self.w.text.object)
        self.assertIn('23.0 cm forward', self.w.text.object)
        self.assertEqual(self.w.camera.crosshair_position, (5.0, 5.0))      # only a left click moves the crosshair

    def choose_look_here(self, following):
        """"Look Here" at a spot with a stub follower and looker. Returns the calls that were made."""
        calls = []
        self.w.follower = types.SimpleNamespace(
            following=following, target=object() if following else None,
            start=lambda *a: calls.append('follow'), stop=lambda: calls.append('unfollow'))
        self.w.looker = types.SimpleNamespace(running=False, text='', start=lambda: calls.append('look'))
        u, v = pixel_of((230, 40, geo.FLOOR_Z + 30), IMAGING)
        self.w.camera.chosen = json.dumps({'action': 'Look Here', 'x': u, 'y': v, 'n': 1})
        for _ in range(100):
            if calls or 'Look Here' in self.w.status.object:
                break
            time.sleep(0.05)
        time.sleep(0.2)
        return calls

    def test_look_here_follows_the_spot_and_starts_the_arm(self):
        calls = self.choose_look_here(following=True)
        self.assertEqual(calls, ['follow', 'look'])
        self.assertEqual(self.w.camera.chosen_action[0], 'Look Here')
        self.assertIsNotNone(self.w.camera.crosshair_position)

    def test_look_here_without_a_known_place_does_not_start_the_arm(self):
        calls = self.choose_look_here(following=False)
        self.assertNotIn('look', calls)
        self.assertIn('Look Here', self.w.status.object)

    def test_move_here_starts_the_driver_not_only_the_arm(self):
        calls = []
        self.w.follower = types.SimpleNamespace(following=True, target=object(), start=lambda *a: calls.append('follow'),
                                                stop=lambda: None)
        self.w.looker = types.SimpleNamespace(running=False, text='', start=lambda: calls.append('look'),
                                              stop=lambda *a: calls.append('looker stop'))
        self.w.driver = types.SimpleNamespace(running=False, text='', start=lambda: calls.append('drive'),
                                              stop=lambda *a: calls.append('driver stop'))
        u, v = pixel_of((230, 40, geo.FLOOR_Z + 30), IMAGING)
        self.w.camera.chosen = json.dumps({'action': 'Move Here', 'x': u, 'y': v, 'n': 1})
        for _ in range(100):
            if 'drive' in calls:
                break
            time.sleep(0.05)
        self.assertEqual(calls, ['follow', 'drive'])
        self.w.stop_all()                                    # the STOP button of the page
        self.assertEqual(calls[2:], ['driver stop', 'looker stop'])
        self.assertEqual(self.w.status.object, 'STOP')

    def test_grip_object_starts_the_chain_and_stop_stops_it(self):
        calls = []
        self.w.follower = types.SimpleNamespace(following=True, target=object(), start=lambda *a: calls.append('follow'),
                                                stop=lambda: None)
        self.w.grip_object = types.SimpleNamespace(start=lambda: calls.append('grip object'),
                                                   stop=lambda: calls.append('grip stop'))
        u, v = pixel_of((230, 40, geo.FLOOR_Z + 30), IMAGING)
        self.w.camera.chosen = json.dumps({'action': 'Grip Object', 'x': u, 'y': v, 'n': 1})
        for _ in range(100):
            if 'grip object' in calls:
                break
            time.sleep(0.05)
        self.assertEqual(calls, ['follow', 'grip object'])
        self.w.stop_all()                                    # the STOP button of the page
        self.assertEqual(calls[2:], ['grip stop'])

    def test_a_refusal_of_the_driver_is_shown(self):
        def refuse():
            raise RuntimeError('no current lidar data')
        self.w.follower = types.SimpleNamespace(following=True, target=object(), start=lambda *a: None, stop=lambda: None)
        self.w.driver = types.SimpleNamespace(running=False, text='', start=refuse, stop=lambda *a: None)
        u, v = pixel_of((230, 40, geo.FLOOR_Z + 30), IMAGING)
        self.w.camera.chosen = json.dumps({'action': 'Move Here', 'x': u, 'y': v, 'n': 1})
        for _ in range(100):
            if 'lidar' in self.w.status.object:
                break
            time.sleep(0.05)
        self.assertIn('Move Here: no current lidar data', self.w.status.object)

    def test_without_an_arm_look_here_is_not_available(self):
        u, v = pixel_of((230, 40, geo.FLOOR_Z + 30), IMAGING)
        self.w.text.object = ''
        self.w.camera.chosen = json.dumps({'action': 'Look Here', 'x': u, 'y': v, 'n': 1})
        for _ in range(100):
            if self.w.text.object:
                break
            time.sleep(0.05)
        self.assertIn('not available yet', self.w.text.object)

    def test_put_down_here_hands_the_clicked_spot_on(self):
        calls = []
        stop = lambda name: (lambda *a: calls.append(name))
        self.w.driver = types.SimpleNamespace(running=False, text='', stop=stop('driver'))
        self.w.looker = types.SimpleNamespace(running=False, text='', stop=stop('looker'))
        self.w.put_here = types.SimpleNamespace(start=calls.append)
        u, v = pixel_of((230, 40, geo.FLOOR_Z + 30), IMAGING)
        self.w.camera.chosen = json.dumps({'action': 'Put down here', 'x': u, 'y': v, 'n': 1})
        for _ in range(100):
            if len(calls) == 3:
                break
            time.sleep(0.05)
        self.assertEqual(calls[:2], ['driver', 'looker'])
        self.assertAlmostEqual(calls[2].point[0], 230, delta=15)
        self.assertAlmostEqual(calls[2].point[1], 40, delta=15)

    def test_menu_items(self):
        self.assertEqual(self.w.camera.actions, ['Look Here', 'Move Here', 'Grip Object', 'Put down here', 'Put into / behind'])


@unittest.skipIf(ctw is None, 'ROS 2 is not sourced')
class FollowDisplay(unittest.TestCase):
    """What the pane does with the reports of the follower (see test_object_tracker.py for the following itself)."""

    def setUp(self):
        self.w = ctw.ClickTargetWidget(FakeNode(), 'http://localhost/stream')
        self.Update = ctw.ObjectFollower.__init__.__globals__['Update']

    def test_seen_moves_the_crosshair_in_the_color_of_the_source(self):
        self.w.on_follow(self.Update('seen', (100.0, 50.0), 0.9, 'depth', 'seen (match 0.90)'))
        self.assertEqual(self.w.camera.crosshair_position, (100.0, 50.0))
        self.assertEqual(json.loads(self.w.camera.crosshair)['color'], ctw.COLORS['depth'])
        self.assertIn('seen', self.w.status.object)

    def test_lost_shows_another_color_and_a_label(self):
        self.w.on_follow(self.Update('lost', (200.0, 80.0), 0.0, 'depth', 'lost for 2 s, position from odometry'))
        shown = json.loads(self.w.camera.crosshair)
        self.assertEqual((shown['color'], shown['label']), (ctw.LOST_COLOR, 'lost'))
        self.assertIn('odometry', self.w.status.object)

    def test_out_of_the_image_removes_the_crosshair(self):
        self.w.on_follow(self.Update('seen', (100.0, 50.0), 0.9, 'depth', 'seen'))
        self.w.on_follow(self.Update('lost', None, 0.0, 'depth', 'lost for 1 s, out of the image'))
        self.assertIsNone(self.w.camera.crosshair_position)

    def aims(self, **how):
        follower = self.w.follower
        follower.K, follower.pulses = K, np.array(IMAGING, float)
        follower.pose = tracking.OdomPose(0.0, 0.0, 0.0)
        follower.aim_at(tracking.Target((220.0, 0.0, geo.FLOOR_Z), follower.pose), **how)
        follower.on_image(types.SimpleNamespace(encoding='bgr8', data=np.zeros((400, 640, 3), np.uint8).tobytes(), height=400, width=640,
                                                header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=1, nanosec=0))))

    def test_looks_at_a_place_without_any_click_before(self):
        """This ended the panel on the robot: "Put into closest container" lets the camera look at the object."""
        for how in (dict(putting=False), dict()):
            self.aims(**how)
            self.assertIsNotNone(self.w.camera.crosshair_position)
            self.assertEqual(json.loads(self.w.camera.crosshair)['label'], 'put here' if not how else '')

    def test_an_error_while_showing_it_does_not_end_the_camera_callback(self):
        self.w.follower.node.get_logger = lambda: types.SimpleNamespace(error=lambda text, **k: self.w.follower.node.logged.append(text))
        self.w.follower.listener = lambda update: 1 / 0
        self.aims()
        self.assertIn('ZeroDivisionError', self.w.follower.node.logged[-1])

    def test_cannot_follow_without_a_camera_image_says_why(self):
        spot = click_target.locate(320, 200, None, K, IMAGING)
        self.w.follow(320, 200, spot)
        self.assertIn('not following', self.w.status.object)


@unittest.skipIf(ctw is None, 'ROS 2 is not sourced')
class DepthPicture(unittest.TestCase):
    def setUp(self):
        self.node = FakeNode()
        self.w = ctw.ClickTargetWidget(self.node, 'http://localhost/rgb', depth_src='http://localhost/depth')
        self.w.on_info(types.SimpleNamespace(k=K.flatten()))
        self.w.on_depth(depth_message(render_depth(IMAGING, [(210, 250, 20, 60, 30)])))

    def wait(self, ready):
        for _ in range(100):
            if ready():
                return
            time.sleep(0.05)
        self.fail('nothing happened')

    def test_click_marks_both_pictures(self):
        u, v = pixel_of((230, 40, geo.FLOOR_Z + 30), IMAGING)
        self.w.depth_camera.clicked = json.dumps({'x': u, 'y': v, 'n': 1})
        self.wait(lambda: self.w.camera.crosshair and 'cm' in self.w.camera.crosshair)
        self.assertEqual(self.w.camera.crosshair, self.w.depth_camera.crosshair)
        below = self.w.depth_panel()[2]
        self.wait(lambda: below.object == self.w.text.object and 'cm' in below.object)

    def test_menu_of_the_depth_picture(self):
        self.assertEqual(self.w.depth_camera.actions, self.w.camera.actions)
        u, v = pixel_of((230, 40, geo.FLOOR_Z + 30), IMAGING)
        self.w.depth_camera.chosen = json.dumps({'action': 'Look Here', 'x': u, 'y': v, 'n': 1})
        self.wait(lambda: 'not available' in self.w.text.object or self.w.status.object)

    def test_picture_size_is_for_both(self):
        self.w.set_picture_size((320, 200))
        self.assertEqual([(c.image_width, c.image_height) for c in self.w.cameras], [(320, 200)] * 2)


if __name__ == '__main__':
    unittest.main()
