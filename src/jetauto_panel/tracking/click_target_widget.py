#!/usr/bin/env python3
# encoding: utf-8
"""The RGB pane of the panel: a click shows where the clicked spot is, relative to the robot. Nothing moves.

At the click it reads the servo positions and takes the newest depth image (tracking/click_target.py does the calculation).
After the click the object is followed in the camera image (tracking/object_follower.py): the crosshair moves along; when the
image loses the object, the crosshair shows where odometry says it is.
The menu actions: "Look Here" (arm/looker.py), "Move Here" (drive/approach_driver.py), "Grip Object"
(grip/grip_object.py) and "Put down here" (grip/put_here.py), see feature_definitions/.
"""
import threading
import time

import numpy as np
import panel as pn
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

from jetauto_panel.panels.camera_crosshair import CameraCrosshair

from jetauto_panel.tracking import click_target
from jetauto_panel.tracking.object_follower import BY_ODOMETRY, ObjectFollower
from jetauto_panel.tracking.object_tracker import SEEN
from jetauto_panel.arm.mover import ArmMover

ACTIONS = ("Look Here", "Move Here", "Grip Object", "Put down here")
NOT_YET = {}
LOST_COLOR = '#40a0ff'
COLORS = {click_target.DEPTH: '#30ff30', click_target.FLOOR: '#ffa000', click_target.NONE: '#ff3030'}


class ClickTargetWidget:
    MAX_DEPTH_AGE = 1.0       # s, an older depth image is not used (the camera may have stopped)
    MOVING = 3.0              # servo steps the arm may move while the spot is calculated

    def __init__(self, arm_node, stream_src, depth_topic='/depth_cam/depth0/image_raw',
                 info_topic='/depth_cam/rgb0/camera_info'):
        self.node = arm_node
        self.mover = ArmMover(arm_node)
        self.K = None
        self.depth_msg, self.depth_time = None, 0.0
        self.clicks = 0                     # only the newest click shows its result
        self.grip_object = None             # GripObject, set by whoever has the arm and the drive (None: "Grip Object" is not available)
        self.put_here = None                # PutHere (None: "Put down here" is not available)
        self.keyboard = None                # KeyboardMode, ends with STOP and before the menu actions move something
        self.driver = None                  # ApproachDriver, set by whoever has the drive (None: "Move Here" is not available)
        self.looker = None                  # ArmLooker, set by whoever has the arm (None: "Look Here" is not available)

        newest = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        arm_node.create_subscription(CameraInfo, info_topic, self.on_info, newest)
        arm_node.create_subscription(Image, depth_topic, self.on_depth, newest)

        self.follower = ObjectFollower(arm_node, depth_source=self.depth_or_none)
        self.follower.listener = self.on_follow

        self.camera = CameraCrosshair(src=stream_src, actions=list(ACTIONS), width=640)
        self.text = pn.pane.Str('Click on something to see where it is.', width=640,
                                styles={'font-family': 'monospace', 'white-space': 'pre-wrap'})
        self.status = pn.pane.Str('', width=640, styles={'font-family': 'monospace'})
        self.camera.param.watch(self.on_click, 'clicked')
        self.camera.param.watch(self.on_choice, 'chosen')
        self.stop_button = pn.widgets.Button(name='STOP robot and arm', button_type='danger', width=640)
        self.stop_button.on_click(lambda event: self.stop_all())
        self.col = pn.Column(self.camera, self.status, self.stop_button, self.text)

    def panel(self):
        return self.col

    def on_info(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)

    def on_depth(self, msg):
        self.depth_msg, self.depth_time = msg, time.monotonic()

    # ------------------------------------------------------------------ events

    def on_click(self, event):
        x, y = self.camera.clicked_position
        self.clicks += 1
        threading.Thread(target=self.show, args=(self.clicks, x, y, True), daemon=True).start()

    def on_choice(self, event):
        action, (x, y) = self.camera.chosen_action
        self.clicks += 1
        if action == 'Put down here' and self.put_here is not None:
            threading.Thread(target=self.put_down_here, args=(self.clicks, x, y), daemon=True).start()
            return
        if (action == 'Look Here' and self.looker is not None) or (action == 'Move Here' and self.driver is not None) or \
                (action == 'Grip Object' and self.grip_object is not None):
            threading.Thread(target=self.look_here, args=(self.clicks, x, y, action), daemon=True).start()
            return
        note = f'"{action}" is not available yet ({NOT_YET.get(action, "later")}).\n\n'
        threading.Thread(target=self.show, args=(self.clicks, x, y, False, note), daemon=True).start()

    def show(self, number, x, y, mark, note=''):
        """Calculates the spot and shows it, if no newer click has come meanwhile."""
        try:
            spot, moving = self.measure(x, y)
            text = note + click_target.describe(spot, moving)
        except Exception as e:
            spot, moving, text = None, False, f'{note}Cannot tell: {e}'
        if number != self.clicks:
            return
        self.text.object = text
        self.node.get_logger().info('Click: ' + text.replace('\n', ' | '))
        if mark and spot is not None:
            self.camera.set_crosshair(x, y, COLORS[spot.source], click_target.label(spot))
            self.follow(x, y, spot)

    def look_here(self, number, x, y, action='Look Here'):
        """Menu action: follow the object at x, y, then let the arm keep the camera on it ("Look Here") or also
        drive there ("Move Here"). Returns why nothing was started, or ''."""
        self.show(number, x, y, True)
        if number != self.clicks:
            return 'another spot was chosen'
        if not self.follower.following or self.follower.target is None:
            self.status.object = f'{action}: the position of that spot is not known, nothing moves'
            return 'the position of that spot is not known, nothing moves'
        if self.keyboard is not None:
            self.keyboard.end_manual(f'"{action}" was chosen')
        try:
            {'Move Here': self.driver, 'Grip Object': self.grip_object}.get(action, self.looker).start()
        except Exception as e:
            self.status.object = f'{action}: {e}'
            return str(e)
        return ''

    def put_down_here(self, number, x, y):
        """Menu action: set the held object down at x, y. Returns why nothing was started, or ''."""
        try:
            spot, _ = self.measure(x, y)
        except Exception as e:
            self.status.object = f'Put down here: {e}'
            return str(e)
        if number != self.clicks:
            return 'another spot was chosen'
        for part in (self.driver, self.looker):
            if part is not None:
                part.stop('"Put down here" was chosen')
        self.follower.stop()                        # its place is kept by odometry
        self.text.object = click_target.describe(spot)
        if spot.source != click_target.NONE:
            self.camera.set_crosshair(x, y, COLORS[spot.source], 'put here')
        try:
            self.put_here.start(spot)
        except Exception as e:
            self.status.object = f'Put down here: {e}'
            return str(e)
        return ''

    def stop_all(self):
        """STOP: the robot and the arm."""
        if self.keyboard is not None:
            self.keyboard.stop()
        for part in (self.grip_object, self.driver, self.looker):
            if part is not None:
                part.stop('STOP') if part is not self.grip_object else part.stop()
        self.status.object = 'STOP'

    def looking(self):
        return self.looker is not None and self.looker.running

    # ---------------------------------------------------------- following

    def follow(self, x, y, spot):
        try:
            self.follower.start(x, y, spot.point, spot.source)
            self.status.object = 'following: seen'
        except Exception as e:
            self.follower.stop()
            self.status.object = f'not following: {e}'

    def on_follow(self, update):
        """Called for every camera image while an object is followed."""
        if update.text == BY_ODOMETRY:              # "Put down here" drives there
            self.status.object = f'Put down here: {self.put_here.last_text}'
            if update.pixel is None:
                self.camera.clear_crosshair()
            else:
                self.camera.set_crosshair(update.pixel[0], update.pixel[1], COLORS[click_target.FLOOR], 'put here')
            return
        self.status.object = 'following: ' + update.text + (f' | arm {self.looker.text}' if self.looking() and self.looker.text else '') + (f' | {self.driver.text}' if self.driver is not None and self.driver.running and self.driver.text else '')
        if update.pixel is None:
            self.camera.clear_crosshair()
            return
        color = COLORS.get(update.source, COLORS[click_target.FLOOR]) if update.state == SEEN else LOST_COLOR
        self.camera.set_crosshair(update.pixel[0], update.pixel[1], color, '' if update.state == SEEN else 'lost')

    def depth_or_none(self):
        try:
            return self.newest_depth()
        except Exception:
            return None

    # --------------------------------------------------------------- the spot

    def measure(self, x, y):
        """(Spot, arm was moving) for the image pixel x, y."""
        if self.K is None:
            raise RuntimeError('no camera_info from the camera')
        before = self.mover.read()
        depth = self.newest_depth()
        after = self.mover.read()
        moving = bool(np.abs(after - before).max() > self.MOVING)
        spot = click_target.locate(x, y, depth, self.K, after,
                                   image_size=(self.camera.image_width, self.camera.image_height))
        if depth is None and spot.source == click_target.FLOOR:
            self.node.get_logger().warn('Click: no current depth image, the spot is only a guess',
                                        throttle_duration_sec=5.0)
        return spot, moving

    def newest_depth(self):
        msg = self.depth_msg
        if msg is None or time.monotonic() - self.depth_time > self.MAX_DEPTH_AGE:
            return None
        if msg.encoding not in ('16UC1', 'mono16'):
            raise RuntimeError(f'unexpected depth encoding {msg.encoding}')
        return np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width)
