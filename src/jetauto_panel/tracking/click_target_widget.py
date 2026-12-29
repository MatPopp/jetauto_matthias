#!/usr/bin/env python3
# encoding: utf-8
"""The camera panes of the panel: a click shows where the clicked spot is, relative to the robot. Nothing moves.

The RGB and the colored depth picture are aligned, so a click in either means the same spot, and the marks are drawn into
both.

At the click it reads the servo positions and takes the newest depth image (tracking/click_target.py does the calculation).
If a container or an edge is there, its rim is marked and described, too (grip/container.py).
After the click the object is followed in the camera image (tracking/object_follower.py): the crosshair moves along; when the
image loses the object, the crosshair shows where odometry says it is.
The menu actions: "Look Here" (arm/looker.py), "Move Here" (drive/approach_driver.py), "Grip Object"
(grip/grip_object.py) and "Put down here" (grip/put_here.py) and "Put into / behind" (grip/put_into.py), see feature_definitions/.
"""
import threading
import time

import numpy as np
import panel as pn
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

from jetauto_panel.panels.camera_crosshair import CameraCrosshair

from jetauto_panel.grip.container import NoRim, describe as describe_rim, find_rim
from jetauto_panel.tracking import click_target, menu
from jetauto_panel.tracking.object_follower import BY_ODOMETRY, ObjectFollower
from jetauto_panel.tracking.object_tracker import SEEN
from jetauto_panel.arm.mover import ArmMover

PICTURE_WIDTH = 'calc((100vh - 240px) * 1.6)'     # so that the whole picture fits into the window
LOST_COLOR = '#40a0ff'
RIM_COLOR = '#ff40ff'
COLORS = {click_target.DEPTH: '#30ff30', click_target.FLOOR: '#ffa000', click_target.NONE: '#ff3030'}


class ClickTargetWidget:
    MAX_DEPTH_AGE = 1.0       # s, an older depth image is not used (the camera may have stopped)
    RIM_SHOWN = 12.0          # pixels the object may move in the image until the mark of the rim is removed
    MOVING = 3.0              # servo steps the arm may move while the spot is calculated

    def __init__(self, arm_node, stream_src, depth_topic='/depth_cam/depth0/image_raw',
                 info_topic='/depth_cam/rgb0/camera_info', depth_src=None, state_node=None):
        """depth_src: URL of the colored depth picture, None = only the RGB picture. state_node: see ObjectFollower."""
        self.node = arm_node
        self.mover = ArmMover(arm_node)
        self.K = None
        self.depth_msg, self.depth_time = None, 0.0
        self.rim_for = None                 # pixel of the click whose rim is marked
        self.clicks = 0                     # only the newest click shows its result
        self.grip_object = None             # GripObject, set by whoever has the arm and the drive (None: "Grip Object" is not available)
        self.put_here = None                # PutHere (None: "Put down here" is not available)
        self.put_into = None                # PutInto (None: "Put into / behind" is not available)
        self.putting = ('', None)           # name and PutAction of the newest one, for the status line
        self.keyboard = None                # KeyboardMode, ends with STOP and before the menu actions move something
        self.driver = None                  # ApproachDriver, set by whoever has the drive (None: "Move Here" is not available)
        self.looker = None                  # ArmLooker, set by whoever has the arm (None: "Look Here" is not available)

        newest = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        arm_node.create_subscription(CameraInfo, info_topic, self.on_info, newest)
        arm_node.create_subscription(Image, depth_topic, self.on_depth, newest)

        self.follower = ObjectFollower(arm_node, depth_source=self.depth_or_none, state_node=state_node)
        self.follower.listener = self.on_follow
        self.follower.depth_age = self.depth_age

        def picture(src):
            camera = CameraCrosshair(src=src, actions=list(menu.PICTURE_MENU), pause_hidden=True,
                                     sizing_mode='stretch_width', styles={'max-width': PICTURE_WIDTH})
            camera.param.watch(self.on_click, 'clicked')
            camera.param.watch(self.on_choice, 'chosen')
            return camera
        self.camera = picture(stream_src)
        self.depth_camera = None if depth_src is None else picture(depth_src)
        self.cameras = [c for c in (self.camera, self.depth_camera) if c is not None]
        self.text = pn.pane.Str('Click on something to see where it is.', sizing_mode='stretch_width',
                                styles={'font-family': 'monospace', 'white-space': 'pre-wrap'})
        self.status = pn.pane.Str('', sizing_mode='stretch_width', styles={'font-family': 'monospace'})
        self.col = pn.Column(self.camera, self.status, self.text, sizing_mode='stretch_width')
        self.depth_col = None
        if self.depth_camera is not None:                  # the same texts below the depth picture
            below = [pn.pane.Str(pane.object, sizing_mode='stretch_width', styles=pane.styles) for pane in (self.status, self.text)]
            for pane, copy in zip((self.status, self.text), below):
                pane.link(copy, object='object')
            self.depth_col = pn.Column(self.depth_camera, *below, sizing_mode='stretch_width')

    def panel(self):
        return self.col

    def depth_panel(self):
        return self.depth_col

    def set_picture_size(self, size):
        """(w, h) of the picture that pixels are meant in."""
        for camera in self.cameras:
            camera.image_width, camera.image_height = size

    def set_crosshair(self, *args, **kwargs):
        for camera in self.cameras:
            camera.set_crosshair(*args, **kwargs)

    def clear_crosshair(self):
        for camera in self.cameras:
            camera.clear_crosshair()

    def on_info(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)

    def on_depth(self, msg):
        self.depth_msg, self.depth_time = msg, time.monotonic()

    # ------------------------------------------------------------------ events

    def on_click(self, event):
        x, y = event.obj.clicked_position
        self.clicks += 1
        threading.Thread(target=self.show, args=(self.clicks, x, y, True), daemon=True).start()

    def on_choice(self, event):
        action, (x, y) = event.obj.chosen_action
        self.clicks += 1
        if self.runner(action) is not None:
            threading.Thread(target=self.start_action, args=(self.clicks, x, y, action), daemon=True).start()
            return
        note = f'"{action}" is not available yet (later).\n\n'
        threading.Thread(target=self.show, args=(self.clicks, x, y, False, note), daemon=True).start()

    def runner(self, action):
        """What does this action, None if it is not available."""
        return {menu.LOOK: self.looker, menu.MOVE: self.driver, menu.GRIP: self.grip_object,
                menu.PUT_HERE: self.put_here, menu.PUT_INTO: self.put_into}.get(action)

    def show(self, number, x, y, mark, note=''):
        """Calculates the spot and shows it, if no newer click has come meanwhile."""
        try:
            spot, moving = self.measure(x, y, with_rim=True)
            rim = spot.rim
            text = note + click_target.describe(spot, moving)
            if rim is not None:
                text += '\n' + (f'No rim: {rim}' if isinstance(rim, NoRim) else describe_rim(rim))
        except Exception as e:
            spot, moving, rim, text = None, False, None, f'{note}Cannot tell: {e}'
        if number != self.clicks:
            return
        self.text.object = text
        self.node.get_logger().info('Click: ' + text.replace('\n', ' | '))
        self.mark_rim(None)
        if mark and spot is not None:
            self.set_crosshair(x, y, COLORS[spot.source], click_target.label(spot))
            self.mark_rim(rim, x, y)
            if self.rim_for and self.put_into is not None:          # takes a second or two
                reach = self.put_into.reach(rim)
                if number == self.clicks:
                    self.text.object = f'{text}\nPut into / behind: {reach}'
            self.follow(x, y, spot)

    def mark_rim(self, rim, x=None, y=None):
        if rim is None or isinstance(rim, NoRim):
            self.rim_for = None
            for camera in self.cameras:
                camera.clear_line()
        else:
            for camera in self.cameras:
                camera.set_line(rim.pixels, RIM_COLOR)
            self.rim_for = x, y

    def start_action(self, number, x, y, action):
        """Menu action for the spot at x, y. Returns why nothing was started, or ''."""
        try:
            start = (self.prepare_put if action in menu.PUTS else self.prepare_following)(number, x, y, action)
            if number != self.clicks:
                return 'another spot was chosen'
            start()
        except Exception as e:
            self.status.object = f'{action}: {e}'
            return str(e)
        return ''

    def prepare_following(self, number, x, y, action):
        """Follow the object at x, y; the arm keeps the camera on it, "Move Here" and "Grip Object" also drive there."""
        self.show(number, x, y, True)

        def start():
            if not self.follower.following or self.follower.target is None:
                raise RuntimeError('the position of that spot is not known, nothing moves')
            if self.keyboard is not None:
                self.keyboard.end_manual(f'"{action}" was chosen')
            self.runner(action).start()
        return start

    def prepare_put(self, number, x, y, action):
        """Put the held object at x, y."""
        spot, _ = self.measure(x, y, with_rim=True)

        def start():
            for part in (self.driver, self.looker):
                if part is not None:
                    part.stop(f'"{action}" was chosen')
            self.follower.stop()                        # its place is kept by odometry
            self.mark_rim(spot.rim if action == menu.PUT_INTO else None, x, y)
            self.text.object = click_target.describe(spot)
            if spot.source != click_target.NONE:
                self.set_crosshair(x, y, COLORS[spot.source], 'put here')
            self.putting = action, self.runner(action)
            self.putting[1].start(spot)
        return start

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

    def end_following(self, clicks):
        """Nothing needs the spot any more, and looking for it in every image takes a lot of the computer's power.
        clicks: self.clicks when it was chosen; does nothing if there is a newer one."""
        if clicks != self.clicks:
            return
        self.follower.stop()
        self.mark_rim(None)
        self.clear_crosshair()

    def on_follow(self, update):
        """Called for every camera image while an object is followed."""
        marked = self.rim_for
        if marked and (update.pixel is None or np.hypot(update.pixel[0] - marked[0], update.pixel[1] - marked[1]) > self.RIM_SHOWN):
            self.mark_rim(None)                         # the robot moves, the mark does not
        if update.text == BY_ODOMETRY:              # a PutAction drives there, or "Put into closest container" to an object
            name, action = self.putting
            if self.follower.putting and action is not None:
                self.status.object = f'{name}: {action.last_text}'
            if update.pixel is None:
                self.clear_crosshair()
            else:
                self.set_crosshair(update.pixel[0], update.pixel[1], COLORS[click_target.FLOOR],
                                   'put here' if self.follower.putting else '')
            return
        self.status.object = 'following: ' + update.text + (f' | arm {self.looker.text}' if self.looking() and self.looker.text else '') + (f' | {self.driver.text}' if self.driver is not None and self.driver.running and self.driver.text else '')
        if update.pixel is None:
            self.clear_crosshair()
            return
        color = COLORS.get(update.source, COLORS[click_target.FLOOR]) if update.state == SEEN else LOST_COLOR
        self.set_crosshair(update.pixel[0], update.pixel[1], color, '' if update.state == SEEN else 'lost')

    def depth_or_none(self):
        try:
            return self.newest_depth()
        except Exception:
            return None

    # --------------------------------------------------------------- the spot

    def measure(self, x, y, with_rim=False):
        """(Spot, arm was moving) for the image pixel x, y. with_rim: spot.rim is the Rim there, or a NoRim."""
        if self.K is None:
            raise RuntimeError('no camera_info from the camera')
        before = self.mover.read()
        depth = self.newest_depth()
        after = self.mover.read()
        moving = bool(np.abs(after - before).max() > self.MOVING)
        size = self.camera.image_width, self.camera.image_height
        spot = click_target.locate(x, y, depth, self.K, after, image_size=size)
        if depth is None and spot.source == click_target.FLOOR:
            self.node.get_logger().warn('Click: no current depth image, the spot is only a guess',
                                        throttle_duration_sec=5.0)
        if with_rim:
            try:
                spot.rim = find_rim(x, y, depth, self.K, after, image_size=size)
            except NoRim as e:
                spot.rim = e
        return spot, moving

    def depth_age(self):
        """Seconds since the newest depth image was taken (there are 5 per second)."""
        stamp = self.depth_msg.header.stamp
        return max(0.0, time.time() - stamp.sec - stamp.nanosec * 1e-9)

    def newest_depth(self):
        msg = self.depth_msg
        if msg is None or time.monotonic() - self.depth_time > self.MAX_DEPTH_AGE:
            return None
        if msg.encoding not in ('16UC1', 'mono16'):
            raise RuntimeError(f'unexpected depth encoding {msg.encoding}')
        return np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width)
