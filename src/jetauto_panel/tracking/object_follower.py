#!/usr/bin/env python3
# encoding: utf-8
"""Follows one clicked object in the live camera image. Nothing moves; it only reads and reports.

For each new RGB image it looks for the object (object_tracker.TemplateTracker). The position of the object is also
kept in the odom frame. If the image does not show it (covered, out of view, too blurred), the pixel where it
should be is calculated from the odometry and the servo positions.

    follower = ObjectFollower(node, depth_source=lambda: depth_image_or_None)
    follower.listener = lambda update: ...            # called for every image
    follower.start(u, v, point_base)                  # the click; point_base from click_target.locate or None
    follower.stop()

The servo positions come from the topic of the servo controller (50 per second, a few steps off), not from the bus
service: a service call per image would load the servo bus.
"""
import threading
import time
from dataclasses import dataclass

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from servo_controller_msgs.msg import ServoStateList

from jetauto_panel.tracking import click_target
from jetauto_panel.tracking import object_tracker as tracking
from jetauto_panel.tracking.object_tracker import LOST, SEEN

NEWEST = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
LOST_FOR = 'lost for {:.0f} s'
BY_ODOMETRY = 'by odometry'      # text and source of an update for aim_at()


@dataclass
class Update:
    state: str                    # SEEN or LOST
    pixel: tuple = None           # where to draw the crosshair; None = nowhere (not in the image)
    score: float = 0.0
    source: str = ''              # click_target.DEPTH / FLOOR of the position in the world, '' = unknown
    text: str = ''                # for the status line
    time: float = 0.0             # message time of the image, s


class ObjectFollower:
    def __init__(self, node, rgb_topic='/depth_cam/rgb0/image_raw', info_topic='/depth_cam/rgb0/camera_info',
                 odom_topic='/odom', servo_topic='/controller_manager/servo_states', depth_source=None,
                 state_node=None):
        """state_node: receives odometry and servo positions, default: node. See StateNode in app.py."""
        self.node = node
        self.depth_source = depth_source or (lambda: None)
        self.listener = lambda update: None
        self.K = None
        self.pose = None                  # newest OdomPose
        self.twist = None                 # how the robot moves now: (vx, vy mm/s, wz rad/s), from odometry
        self.pulses = None                # servos 1 - 5
        self.image = None                 # newest image (numpy)
        self.tracker, self.target, self.source = None, None, ''
        self.putting = True               # aim_at()
        self.lock = threading.Lock()
        self.busy = False
        self.lost_since = None
        self.last = None                  # newest Update
        self.image_time = 0.0             # time.monotonic() of the newest image
        self.pose_time = 0.0
        node.create_subscription(CameraInfo, info_topic, self.on_info, NEWEST)
        state_node = state_node or node
        state_node.create_subscription(Odometry, odom_topic, self.on_odom, NEWEST)
        state_node.create_subscription(ServoStateList, servo_topic, self.on_servos, NEWEST)
        node.create_subscription(Image, rgb_topic, self.on_image, NEWEST)

    # ------------------------------------------------------------------ inputs

    def on_info(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)

    def on_odom(self, msg):
        self.pose = tracking.OdomPose.from_message(msg)
        t = msg.twist.twist
        self.twist = (t.linear.x * 1000.0, t.linear.y * 1000.0, t.angular.z)      # mm/s, mm/s, rad/s in the robot frame
        self.pose_time = time.monotonic()

    def on_servos(self, msg):
        positions = {s.id: s.position for s in msg.servo_state}
        if all(i in positions for i in range(1, 6)):
            self.pulses = np.array([float(positions[i]) for i in range(1, 6)])

    def on_image(self, msg):
        if msg.encoding not in ('bgr8', 'rgb8'):
            return
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            image = image[:, :, ::-1]
        self.image = image
        self.image_time = time.monotonic()
        if (self.tracker is None and self.target is None) or self.busy:
            return
        self.busy = True
        try:
            update = self.follow(image, msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        except Exception as e:                      # a failure must not stop the camera callbacks
            self.node.get_logger().error(f'Following the object failed: {e}', throttle_duration_sec=5.0)
            update = None
        finally:
            self.busy = False
        if update is not None:
            self.last = update
            try:
                self.listener(update)
            except Exception as e:                  # the same: it would end the whole panel
                self.node.get_logger().error(f'Showing the object failed: {e!r}', throttle_duration_sec=5.0)

    # ------------------------------------------------------------------ control

    def ready(self):
        return self.K is not None and self.pose is not None and self.pulses is not None and self.image is not None

    def start(self, u, v, point_base, source=''):
        """Follows the object at pixel (u, v) of the newest image; point_base: its place in base_link (mm) or None."""
        if not self.ready():
            raise RuntimeError('no camera image, camera_info, odometry or servo positions yet')
        with self.lock:
            self.tracker = tracking.TemplateTracker(self.image, u, v)
            self.target = tracking.Target(point_base, self.pose) if point_base is not None else None
            self.source, self.lost_since = source, None

    def aim_at(self, target, putting=True):
        """Keeps a place (tracking.Target) without following it in the image: shown where odometry says it is.
        putting: something is put there, else it is only looked at."""
        with self.lock:
            self.putting = putting
            self.tracker, self.target, self.lost_since = None, target, None

    def stop(self):
        with self.lock:
            self.tracker, self.target = None, None

    @property
    def lost_for(self):
        """Seconds the image has not shown the object (0 if it is seen)."""
        last = self.last
        return 0.0 if last is None or last.state == SEEN or self.lost_since is None else max(0.0, last.time - self.lost_since)

    @property
    def following(self):
        return self.tracker is not None

    # ------------------------------------------------------------------ one image

    def follow(self, image, stamp):
        with self.lock:
            tracker, target = self.tracker, self.target
            if tracker is None and target is None:
                return None
            pose, pulses, K = self.pose, self.pulses.copy(), self.K
            size = (image.shape[1], image.shape[0])
            if tracker is None:
                pixel = target.predict(pose, pulses, K, size)
                return Update(SEEN, pixel if tracking.inside(pixel, size) else None, 1.0, BY_ODOMETRY, BY_ODOMETRY, stamp)
            expected = target.predict(pose, pulses, K, size) if target is not None else None
            found = tracker.update(image, expected if tracking.inside(expected, size) else None)
            if found.state == SEEN:
                self.lost_since = None
                self.refine(target, found.pixel, image, pose, pulses, K, size)
                return Update(SEEN, found.pixel, found.score, self.source, f'seen (match {found.score:.2f})', stamp)
            if self.lost_since is None:
                self.lost_since = stamp
            how = LOST_FOR.format(max(0.0, stamp - self.lost_since))
            if target is None:
                return Update(LOST, None, 0.0, '', f'{how}, position in the world unknown', stamp)
            if not tracking.inside(expected, size):
                return Update(LOST, None, 0.0, self.source, f'{how}, out of the image (from odometry)', stamp)
            return Update(LOST, expected, 0.0, self.source, f'{how}, position from odometry', stamp)

    def refine(self, target, pixel, image, pose, pulses, K, size):
        """A depth reading of the seen object corrects its place in the world (small steps, no jumps)."""
        if target is None:
            return
        depth = self.depth_source()
        if depth is None:
            return
        spot = click_target.locate(pixel[0], pixel[1], depth, K, pulses, image_size=size)
        if spot.source == click_target.DEPTH and not spot.edge:
            if target.move_towards(spot.point, pose):
                self.source = click_target.DEPTH
