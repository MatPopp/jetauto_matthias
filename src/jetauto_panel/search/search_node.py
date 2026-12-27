#!/usr/bin/env python3
# encoding: utf-8
"""Search mode: while somebody drives, finds objects and containers and sends them to the 2D map. It moves nothing.

    source ~/.zshrc && PYTHONPATH=src /usr/bin/python3 -m jetauto_panel.search.search_node [--on]

A process of its own, with the system Python: torch is there, not in the panel's .venv. Services:
    /search/run (std_srvs/SetBool)       on or off. Off, it needs no GPU time; what was found stays
    /search/clear (std_srvs/Trigger)     forgets everything
Sends /jetauto_panel/map_objects (see navigation/annotations.py) after every image, each time all that is known.
"""
import json
import math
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
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from servo_controller_msgs.msg import ServoStateList
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from jetauto_panel.search.floor import NoFloor, View
from jetauto_panel.search.memory import Memory

MAP, ODOM, BASE = 'map', 'odom', 'base_footprint'        # as in navigation/map_source.py
OBJECTS_TOPIC = '/jetauto_panel/map_objects'
SOURCE = 'search'
PERIOD = 1.0                 # s from image to image
SAME_TIME = 0.05             # s between color and depth image
FASTEST, TURNING = 0.3, 0.35  # m/s, rad/s: faster than this, image and position do not fit well enough
ARM_STILL, ARM_STEP = 0.5, 5  # s without the arm moving more than this many servo steps
MAX_AGE = 2.0                # s, an older transform does not count: its sender has ended
NEWEST = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class SearchNode(Node):
    def __init__(self, on=False):
        super().__init__('search')
        self.on, self.closing = on, False
        self.wake = threading.Condition()
        self.memory, self.memory_lock = Memory(), threading.Lock()
        self.frame = None                    # the frame the memory is in
        self.K, self.speed = None, (0.0, 0.0)
        self.recent = {'rgb': deque(maxlen=4), 'depth': deque(maxlen=4)}
        self.servos = deque(maxlen=60)       # (time.monotonic(), servos 1 - 5)
        self.waits_for = None                # logged once
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.tf, self, spin_thread=False)
        self.create_subscription(CameraInfo, '/depth_cam/rgb0/camera_info', self.on_info, NEWEST)
        self.create_subscription(Image, '/depth_cam/rgb0/image_raw', lambda m: self.on_image('rgb', m), NEWEST)
        self.create_subscription(Image, '/depth_cam/depth0/image_raw', lambda m: self.on_image('depth', m), NEWEST)
        self.create_subscription(ServoStateList, '/controller_manager/servo_states', self.on_servos, NEWEST)
        self.create_subscription(Odometry, '/odom', self.on_odom, NEWEST)
        self.found = self.create_publisher(String, OBJECTS_TOPIC, 10)
        self.create_service(SetBool, '/search/run', self.on_run)
        self.create_service(Trigger, '/search/clear', self.on_clear)

    # ------------------------------------------------------------------ inputs

    def on_info(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)

    def on_image(self, kind, msg):
        if self.on:
            self.recent[kind].append(msg)

    def on_servos(self, msg):
        positions = {s.id: s.position for s in msg.servo_state}
        if all(i in positions for i in range(1, 6)):
            self.servos.append((time.monotonic(), np.array([float(positions[i]) for i in range(1, 6)])))

    def on_odom(self, msg):
        t = msg.twist.twist
        self.speed = math.hypot(t.linear.x, t.linear.y), abs(t.angular.z)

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

    def newest_pair(self):
        for depth in reversed(list(self.recent['depth'])):
            for rgb in reversed(list(self.recent['rgb'])):
                if abs(seconds(rgb.header.stamp) - seconds(depth.header.stamp)) < SAME_TIME:
                    return rgb, depth
        return None

    def pose(self, stamp):
        """(frame, (x, y, yaw)) of the robot when the image was taken, None if unknown."""
        frame = ODOM
        try:
            t = self.tf.lookup_transform(MAP, ODOM, Time())
            if (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds < MAX_AGE * 1e9:
                frame = MAP
        except TransformException:
            pass
        for when in (Time.from_msg(stamp), Time()):        # the newest one if the map's is not there yet
            try:
                t = self.tf.lookup_transform(frame, BASE, when)
            except TransformException:
                continue
            if abs(seconds(t.header.stamp) - seconds(stamp)) > 0.3:
                return None
            p, q = t.transform.translation, t.transform.rotation
            return frame, (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
        return None

    def look(self, detector):
        """One image: True if it was used."""
        waits_for = self.why_not()
        pair = None if waits_for else self.newest_pair()
        if waits_for is None and pair is None:
            waits_for = 'images'
        where = None if waits_for else self.pose(pair[0].header.stamp)
        if waits_for is None and where is None:
            waits_for = 'the position of the robot'
        if waits_for != self.waits_for:
            self.waits_for = waits_for
            if waits_for:
                self.get_logger().info(f'waiting for {waits_for}')
        if waits_for:
            return False
        pulses = self.servos[-1][1]
        rgb_msg, depth_msg = pair
        rgb = np.frombuffer(rgb_msg.data, np.uint8).reshape(rgb_msg.height, rgb_msg.width, 3)
        if rgb_msg.encoding == 'rgb8':
            rgb = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        depth = np.frombuffer(depth_msg.data, np.uint16).reshape(depth_msg.height, depth_msg.width).astype(float)
        started = time.perf_counter()
        try:
            view = View(depth, self.K, pulses)
        except NoFloor:                                    # it looks up or stands before a wall
            return True
        finds = detector.finds(rgb, view)
        frame, pose = where
        with self.memory_lock:
            if frame != self.frame:
                self.frame = frame
                self.memory.clear()                        # the old positions mean nothing in the new frame
            self.memory.update(finds, view, pose)
            self.send()
        self.get_logger().debug(f'{(time.perf_counter() - started) * 1e3:.0f} ms, {len(self.memory.noted())} noted')
        return True

    def send(self):
        if self.frame is None:
            return
        objects = [{'id': e.id, 'kind': e.kind, 'x': round(float(e.center[0]), 3), 'y': round(float(e.center[1]), 3),
                    'label': '', 'outline': np.round(e.outline, 3).tolist(), 'height': round(e.height, 3),
                    'size': [round(float(s), 3) for s in e.size]} for e in self.memory.noted()]
        self.found.publish(String(data=json.dumps({'source': SOURCE, 'frame': self.frame, 'objects': objects})))

    def run(self):
        """Loads the network when it is first switched on, then takes one image per PERIOD."""
        detector = None
        while not self.closing:
            with self.wake:
                self.wake.wait_for(lambda: self.on or self.closing)
            if self.closing:
                return
            if detector is None:
                from jetauto_panel.search.detector import Detector
                detector = Detector()
                self.get_logger().info('searching')
            started = time.monotonic()
            try:
                used = self.look(detector)
            except Exception as e:                         # one bad image must not end the search
                self.get_logger().error(f'Image not used: {e!r}', throttle_duration_sec=5.0)
                used = True
            time.sleep(max(0.05, PERIOD - (time.monotonic() - started)) if used else 0.1)

    def close(self):
        with self.wake:
            self.closing = True
            self.wake.notify_all()


def main():
    rclpy.init()
    node = SearchNode(on='--on' in sys.argv)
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


if __name__ == '__main__':
    main()
