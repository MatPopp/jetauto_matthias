#!/usr/bin/env python3
# encoding: utf-8
"""Search mode: while somebody drives, finds objects and containers and sends them to the 2D map. It moves nothing.

    source ~/.zshrc && PYTHONPATH=src:$PYTHONPATH /usr/bin/python3 -m jetauto_panel.search.search_node [--on]

The panel starts it (search_control.py) and sends what is in the map on /search/known: the search goes on with that, and
its answers carry the token of that message. /search/state says what it is doing. --parent PID: ends when that process
is gone. A process of its own, with the system Python: torch is there, not in the panel's .venv. Services:
    /search/run (std_srvs/SetBool)       on or off. Off, it needs no GPU time; what was found stays
    /search/clear (std_srvs/Trigger)     forgets everything
Sends /jetauto_panel/map_objects (see navigation/annotations.py) after every image, each time all that is known.
"""
import json
import math
import os
import sys
import threading
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from servo_controller_msgs.msg import ServoStateList
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from jetauto_panel.search import lidar_box
from jetauto_panel.search.floor import NoFloor, View
from jetauto_panel.search.memory import Memory
from jetauto_panel.search.search_link import KEPT, KNOWN_TOPIC, STATE_TOPIC

MAP, ODOM, BASE = 'map', 'odom', 'base_footprint'        # as in navigation/map_source.py
OBJECTS_TOPIC = '/jetauto_panel/map_objects'
SOURCE = 'search'
PERIOD = 0.5                 # s from image to image
SAME_TIME = 0.05             # s between color and depth image
TOLD = 1.0                   # s, a shorter wait is not worth telling
FASTEST, TURNING = 0.3, 0.35  # m/s, rad/s: faster than this, image and position do not fit well enough
ARM_STILL, ARM_STEP = 0.5, 5  # s without the arm moving more than this many servo steps
CLOSED = 250                 # servo 10 (200: open): it may hold something, then
HELD_THINGS = 260.0          # mm: what is nearer to the camera belongs to that, as in grip/put_into.py
MAX_AGE = 2.0                # s, an older transform does not count: its sender has ended
IMAGE_LATE, SCAN_LATE = 0.041, lidar_box.LATE     # s, the stamps come so much later than the odometry (recordings/boxes/run_1230_0157): 2 cm when turning
FOLLOW = 0.25                # s between looks at the walls of the boxes with the lidar
NEWEST = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def without_held(depth, gripper):
    """The depth image (mm) without what the gripper may hold. gripper: position of servo 10."""
    return np.where(depth < HELD_THINGS, 0.0, depth) if gripper > CLOSED else depth


class SearchNode(Node):
    def __init__(self, on=False, parent=None):
        super().__init__('search')
        self.failed = False
        self.known = {}                      # the last message of the panel
        self.on, self.closing = on, False
        self.wake = threading.Condition()
        self.memory, self.memory_lock = Memory(), threading.Lock()
        self.frame = None                    # the frame the memory is in
        self.K, self.speed = None, (0.0, 0.0)
        self.recent = {'rgb': deque(maxlen=4), 'depth': deque(maxlen=4)}
        self.servos = deque(maxlen=60)       # (time.monotonic(), servos 1 - 5)
        self.gripper = 0.0                   # servo 10
        self.waits_for, self.waiting_since = None, None         # told once
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.tf, self, spin_thread=False)
        self.create_subscription(CameraInfo, '/depth_cam/rgb0/camera_info', self.on_info, NEWEST)
        self.create_subscription(Image, '/depth_cam/rgb0/image_raw', lambda m: self.on_image('rgb', m), NEWEST)
        self.create_subscription(Image, '/depth_cam/depth0/image_raw', lambda m: self.on_image('depth', m), NEWEST)
        self.scan, self.followed = None, 0.0
        self.create_subscription(LaserScan, '/scan', self.on_scan, NEWEST, raw=True)
        self.create_subscription(ServoStateList, '/controller_manager/servo_states', self.on_servos, NEWEST)
        self.create_subscription(Odometry, '/odom', self.on_odom, NEWEST)
        self.create_subscription(String, KNOWN_TOPIC, self.on_known, KEPT)
        self.state = self.create_publisher(String, STATE_TOPIC, KEPT)
        if parent is not None:
            self.create_timer(2.0, lambda: os.getppid() == parent or rclpy.try_shutdown())
        self.found = self.create_publisher(String, OBJECTS_TOPIC, 10)
        self.create_service(SetBool, '/search/run', self.on_run)
        self.create_service(Trigger, '/search/clear', self.on_clear)

    # ------------------------------------------------------------------ inputs

    def on_info(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)

    def on_image(self, kind, msg):
        if self.on:
            self.recent[kind].append(msg)

    def on_scan(self, raw):
        self.scan = raw                      # unpacked only when it is used

    def on_servos(self, msg):
        positions = {s.id: s.position for s in msg.servo_state}
        self.gripper = float(positions.get(10, self.gripper))
        if all(i in positions for i in range(1, 6)):
            self.servos.append((time.monotonic(), np.array([float(positions[i]) for i in range(1, 6)])))

    def on_odom(self, msg):
        t = msg.twist.twist
        self.speed = math.hypot(t.linear.x, t.linear.y), abs(t.angular.z)

    def on_known(self, msg):
        known = json.loads(msg.data)
        with self.memory_lock:
            self.known, self.frame = known, known['frame']
            self.memory.load(known['objects'], known['next_id'])
        self.get_logger().info(f'{len(known["objects"])} things known in the map')

    def on_run(self, request, response):
        with self.wake:
            self.on = request.data
            for images in self.recent.values():
                images.clear()
            self.wake.notify_all()
        response.success, response.message = True, 'searching' if request.data else 'off'
        self.get_logger().info(response.message)
        return response

    def on_clear(self, request, response):
        with self.memory_lock:
            self.memory.clear()
            self.send()
        response.success = True
        return response

    # ------------------------------------------------------------------ searching

    def why_not(self):
        """Why no image can be used now, None if one can."""
        if self.K is None or not self.servos:
            return 'camera and servo positions'
        if self.speed[0] > FASTEST or self.speed[1] > TURNING:
            return 'the robot to drive slower'
        now, newest = time.monotonic(), self.servos[-1]
        if now - newest[0] > 1.0:
            return 'servo positions'
        if any(np.abs(p - newest[1]).max() > ARM_STEP for t, p in list(self.servos) if now - t < ARM_STILL):
            return 'the arm to stand still'
        return None

    def pairs(self):
        """Color and depth images of the same time, the newest first."""
        for depth in reversed(list(self.recent['depth'])):
            for rgb in reversed(list(self.recent['rgb'])):
                if abs(seconds(rgb.header.stamp) - seconds(depth.header.stamp)) < SAME_TIME:
                    yield rgb, depth
                    break

    def pose(self, stamp, late=IMAGE_LATE):
        """(frame, (x, y, yaw)) of the robot when the image was taken, None if unknown."""
        frame = ODOM
        try:
            t = self.tf.lookup_transform(MAP, ODOM, Time())
            if (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds < MAX_AGE * 1e9:
                frame = MAP
        except TransformException:
            pass
        for when in (Time.from_msg(stamp) - Duration(seconds=late), Time()):        # the newest one if the map's is not there yet
            try:
                t = self.tf.lookup_transform(frame, BASE, when)
            except TransformException:
                continue
            if abs(seconds(t.header.stamp) - seconds(stamp)) > 0.3:
                return None
            p, q = t.transform.translation, t.transform.rotation
            return frame, (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
        return None

    def follow(self):
        """The boxes to where the lidar sees them, also while the arm moves or the camera looks somewhere else."""
        raw, now = self.scan, time.monotonic()
        if raw is None or now - self.followed < FOLLOW or self.speed[0] > FASTEST or self.speed[1] > TURNING:
            return
        self.scan, self.followed = None, now
        scan = deserialize_message(raw, LaserScan)
        where = self.pose(scan.header.stamp, SCAN_LATE)
        if where is None:
            return
        walls = lidar_box.points(scan.ranges, scan.angle_min, scan.angle_increment)
        with self.memory_lock:
            if where[0] == self.frame and self.known.get('frame') in (None, self.frame) and not self.known.get('wait') and \
                    self.memory.follow(walls, where[1]):
                self.send()

    def look(self, detector):
        """One image: True if it was used."""
        known = self.known
        waits_for = 'the map' if known.get('wait') else self.why_not()
        where = None
        if waits_for is None:
            waits_for = 'images'
            for pair in self.pairs():                      # the position for the newest one may not be here yet
                waits_for = 'the position of the robot'
                where = self.pose(pair[0].header.stamp)
                if where is not None:
                    waits_for = None
                    break
        if waits_for is None and known.get('frame') not in (None, where[0]):
            waits_for = 'the mapping: what is drawn belongs to its map'
        now = time.monotonic()
        if waits_for is None or self.waiting_since is None:
            self.waiting_since = None if waits_for is None else now
        if waits_for != self.waits_for and (waits_for is None or now - self.waiting_since > TOLD):
            self.waits_for = waits_for
            self.tell(f'waiting for {waits_for}' if waits_for else 'searching')
        if waits_for:
            return False
        pulses = self.servos[-1][1]
        rgb_msg, depth_msg = pair
        rgb = np.frombuffer(rgb_msg.data, np.uint8).reshape(rgb_msg.height, rgb_msg.width, 3)
        if rgb_msg.encoding == 'rgb8':
            rgb = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        depth = np.frombuffer(depth_msg.data, np.uint16).reshape(depth_msg.height, depth_msg.width).astype(float)
        depth = without_held(depth, self.gripper)
        started = time.perf_counter()
        try:
            view = View(depth, self.K, pulses)
        except NoFloor:                                    # it looks up or stands before a wall
            return True
        finds = detector.finds(rgb, view, self.gripper > CLOSED)
        frame, pose = where
        with self.memory_lock:
            if self.known is not known:                    # the map was replaced meanwhile
                return True
            if frame != self.frame:
                self.frame = frame
                self.memory.clear()                        # the old positions mean nothing in the new frame
            self.memory.update(finds, view, pose)
            self.send()
        self.get_logger().debug(f'{(time.perf_counter() - started) * 1e3:.0f} ms, {len(self.memory.noted())} noted')
        return True

    def tell(self, text):
        self.state.publish(String(data=text))
        self.get_logger().info(text)

    def send(self):
        if self.frame is None:
            return
        objects = [{'id': e.id, 'kind': e.kind, 'x': round(float(e.center[0]), 3), 'y': round(float(e.center[1]), 3),
                    'label': '', 'outline': np.round(e.outline, 3).tolist(), 'height': round(e.height, 3),
                    'size': [round(float(s), 3) for s in e.size]} for e in self.memory.noted()]
        self.found.publish(String(data=json.dumps({'source': SOURCE, 'frame': self.frame, 'objects': objects,
                                                'token': self.known.get('token')})))

    def run(self):
        """Loads the network when it is first switched on, then takes one image per PERIOD."""
        detector = None
        while not self.closing:
            with self.wake:
                self.wake.wait_for(lambda: self.on or self.closing)
            if self.closing:
                return
            if detector is None:
                self.tell('loading the network ...')
                try:
                    from jetauto_panel.search.detector import Detector
                    detector = Detector()
                except Exception as e:
                    self.get_logger().error(f'The network cannot be loaded: {e!r}')
                    self.failed = True
                    rclpy.try_shutdown()
                    return
                self.tell('searching')
            started = time.monotonic()
            try:
                self.follow()
                used = self.look(detector)
            except Exception as e:
                if not rclpy.ok():
                    return
                # One bad image must not end the search
                self.get_logger().error(f'Image not used: {e!r}', throttle_duration_sec=5.0)
                used = True
            time.sleep(max(0.05, PERIOD - (time.monotonic() - started)) if used else 0.1)

    def close(self):
        with self.wake:
            self.closing = True
            self.wake.notify_all()


def main():
    rclpy.init()
    parent = int(sys.argv[sys.argv.index('--parent') + 1]) if '--parent' in sys.argv else None
    node = SearchNode(on='--on' in sys.argv, parent=parent)
    worker = threading.Thread(target=node.run, daemon=True)
    worker.start()
    try:
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:                       # a message that was just taken when Ctrl+C came
        if rclpy.ok():
            raise
    finally:
        node.close()
        worker.join(timeout=3.0)
        node.destroy_node()
        rclpy.try_shutdown()
    return 1 if node.failed else 0


if __name__ == '__main__':
    sys.exit(main())
