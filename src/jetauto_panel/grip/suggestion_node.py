#!/usr/bin/env python3
# encoding: utf-8
"""Live view of the grip suggestions: draws the best grip of every object into the camera image.

Only looks at the camera images, it does not move anything. The rules are in feature_definitions/grip_conditions.md,
the calculation is in grip/suggestion.py. The picture is published as JPEG, like in robot/depth_colorizer.py:

    http://<robot>:8080/stream?topic=/grip_suggestion/image&type=ros_compressed

    python -m jetauto_panel.grip.suggestion_node

The service /grip_suggestion/capture (std_srvs/Trigger) takes one new image and returns all its grips as JSON,
together with the folder where the image was saved. grip/grip_widget.py uses it to grip.

The panel server starts this script as a process of its own, because the calculation would slow down the
joysticks and the drive loop. It takes 0.2 s per image, in worker processes of its own (grip/suggestion_fast.py).
`--ros-args -p fast:=false` uses the reference (grip/suggestion.py), which needs 1.3 s.
"""
import json
import math
import os
import sys
import threading
import time
from dataclasses import asdict

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_srvs.srv import Trigger

from jetauto_panel.grip.suggestion import draw_grips


class GripSuggestionNode(Node):
    def __init__(self):
        super().__init__('grip_suggestion')
        self.declare_parameter('rgb_topic', '/depth_cam/rgb0/image_raw')
        self.declare_parameter('depth_topic', '/depth_cam/depth0/image_raw')
        self.declare_parameter('camera_info_topic', '/depth_cam/rgb0/camera_info')
        self.declare_parameter('output_topic', '/grip_suggestion/image')
        self.declare_parameter('max_rate', 2.0)           # images per second
        self.declare_parameter('max_time_difference', 0.05)  # s, between the RGB and the depth image
        self.declare_parameter('jpeg_quality', 85)
        self.declare_parameter('capture_folder', '/tmp/jetauto_grip_scene')   # overwritten by every capture
        # grip/suggestion_fast.py (0.2 s per image, with worker processes) or grip/suggestion.py (1.3 s, the reference)
        self.declare_parameter('fast', True)

        def topic(name):
            return self.get_parameter(name).value
        newest_only = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                                 reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(CompressedImage, topic('output_topic') + '/compressed', 1)
        self.K = None
        self.recent = {'rgb': [], 'depth': []}   # a few images each, to find a pair of the same time
        self.pair = None                         # newest pair, waiting for the worker
        self.new_pair = threading.Condition()
        self.create_subscription(CameraInfo, topic('camera_info_topic'), self.info_callback, newest_only)
        self.create_subscription(Image, topic('rgb_topic'), lambda m: self.image_callback('rgb', m), newest_only)
        self.create_subscription(Image, topic('depth_topic'), lambda m: self.image_callback('depth', m), newest_only)

        # One image on request, for gripping
        self.capture_after = None                # only images that arrive later than this
        self.captured = None
        self.capturing = False                   # the live view idles during a capture: it would only slow it down
        if self.get_parameter('fast').value:
            from jetauto_panel.grip import suggestion_fast as grip_suggestion_fast
            grip_suggestion_fast.backend().warm_up()       # starts the worker processes
            self.suggest_grips = grip_suggestion_fast.suggest_grips
        else:
            from jetauto_panel.grip import suggestion as grip_suggestion
            self.suggest_grips = grip_suggestion.suggest_grips
        self.create_service(Trigger, '/grip_suggestion/capture', self.capture_callback,
                            callback_group=MutuallyExclusiveCallbackGroup())

        self.stopped = False
        self.worker = threading.Thread(target=self.work, daemon=True)
        self.worker.start()
        self.get_logger().info(f'grip_suggestion started, output on {topic("output_topic")}/compressed')

    def info_callback(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)

    def image_callback(self, kind, msg):
        capture_after = self.capture_after
        if self.pub.get_subscription_count() == 0 and capture_after is None:
            self.recent = {'rgb': [], 'depth': []}
            return  # nobody watches
        def stamp(m):
            return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.recent[kind] = self.recent[kind][-3:] + [msg]
        other = self.recent['depth' if kind == 'rgb' else 'rgb']
        if not other:
            return
        match = min(other, key=lambda m: abs(stamp(m) - stamp(msg)))
        if abs(stamp(match) - stamp(msg)) <= self.get_parameter('max_time_difference').value:
            with self.new_pair:
                self.pair = (msg, match) if kind == 'rgb' else (match, msg)
                if capture_after is not None and time.monotonic() > capture_after:
                    self.captured, self.capture_after = self.pair, None
                self.new_pair.notify_all()

    def work(self):
        while not self.stopped:
            with self.new_pair:
                if not self.new_pair.wait_for(lambda: self.pair or self.stopped, timeout=1.0) or self.stopped:
                    continue
                (rgb_msg, depth_msg), self.pair = self.pair, None
            if self.K is None or self.capturing:
                continue
            started = time.monotonic()
            try:
                self.process(rgb_msg, depth_msg)
            except Exception as e:
                if self.stopped or not rclpy.ok():
                    return
                self.get_logger().warn(f'Grip suggestion error: {e}', throttle_duration_sec=5.0)
            time.sleep(max(0.0, 1 / self.get_parameter('max_rate').value - (time.monotonic() - started)))

    @staticmethod
    def to_arrays(rgb_msg, depth_msg):
        if rgb_msg.encoding not in ('bgr8', 'rgb8') or depth_msg.encoding not in ('16UC1', 'mono16'):
            raise ValueError(f'unexpected encoding {rgb_msg.encoding} / {depth_msg.encoding}')
        rgb = np.frombuffer(rgb_msg.data, np.uint8).reshape(rgb_msg.height, rgb_msg.width, 3)
        if rgb_msg.encoding == 'rgb8':
            rgb = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        return rgb, np.frombuffer(depth_msg.data, np.uint16).reshape(depth_msg.height, depth_msg.width)

    def capture_callback(self, request, response):
        """Takes a new image and returns its grips. The arm has to stand still before and during the call."""
        started = time.monotonic()
        try:
            with self.new_pair:
                self.captured = None
                # The arm stands still before the call, so an image that was taken a moment before is as good.
                # Only the very newest one is wanted, not one from the queue
                self.capturing = True
                self.capture_after = time.monotonic() + 0.05
                if not self.new_pair.wait_for(lambda: self.captured or self.stopped, timeout=5.0) or self.stopped:
                    raise RuntimeError('no camera image')
                pair = self.captured
            if self.K is None:
                raise RuntimeError('no camera_info')
            got_image = time.monotonic()
            rgb, depth = self.to_arrays(*pair)
            result = self.suggest_grips(rgb, depth, self.K)
            calculated = time.monotonic()

            folder = self.get_parameter('capture_folder').value
            os.makedirs(folder, exist_ok=True)
            cv2.imwrite(os.path.join(folder, 'rgb.png'), rgb)
            cv2.imwrite(os.path.join(folder, 'depth.png'), depth)
            labels = np.zeros(depth.shape, np.uint16)            # which object a pixel belongs to: index + 1
            for i, o in enumerate(result.objects):
                labels[o.mask] = i + 1
            cv2.imwrite(os.path.join(folder, 'labels.png'), labels)
            with open(os.path.join(folder, 'camera_info.json'), 'w') as f:
                json.dump({'k': self.K.flatten().tolist()}, f)

            grips = []
            for grip in result.grips:
                grip = asdict(grip)
                for key in ('drop', 'slope'):
                    grip[key] = None if math.isnan(grip[key]) else grip[key]
                grips.append(grip)
            # Highest point of every object, to pass above them
            depths = [float(np.percentile(depth[o.mask & (depth > 0)], 2)) for o in result.objects
                      if (o.mask & (depth > 0)).any()]
            response.message = json.dumps({
                'folder': folder, 'fx': float(self.K[0, 0]), 'grips': grips,
                'nearest_depth': min(depths) if depths else None}, default=float)
            response.success = True
            self.get_logger().info(f'capture: image after {got_image - started:.2f} s, grips in '
                                   f'{calculated - got_image:.2f} s, files and answer {time.monotonic() - calculated:.2f} s')
        except Exception as e:
            response.success = False
            response.message = str(e)
        finally:
            self.capture_after = None
            self.capturing = False
        return response

    def process(self, rgb_msg, depth_msg):
        rgb, depth = self.to_arrays(rgb_msg, depth_msg)
        result = self.suggest_grips(rgb, depth, self.K)
        picture = draw_grips(rgb, result)
        ok, jpeg = cv2.imencode('.jpg', picture,
                                [cv2.IMWRITE_JPEG_QUALITY, int(self.get_parameter('jpeg_quality').value)])
        if not ok:
            raise ValueError('JPEG encoding failed')
        out = CompressedImage()
        out.header = rgb_msg.header
        out.format = 'jpeg'
        out.data = jpeg.tobytes()
        self.pub.publish(out)

    def stop(self):
        self.stopped = True
        with self.new_pair:
            self.new_pair.notify_all()
        self.worker.join(timeout=5.0)


def main(args=None):
    rclpy.init(args=args)
    node = GripSuggestionNode()
    try:
        executor = MultiThreadedExecutor(num_threads=3)  # images have to arrive during a capture
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    if '--no-service-check' not in sys.argv:
        from jetauto_panel.robot.services import ensure_robot_services
        ensure_robot_services()  # camera driver
    main()
