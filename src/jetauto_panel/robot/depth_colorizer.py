#!/usr/bin/env python3
# encoding: utf-8
"""Turns the 16 bit depth image (mm) into a color JPEG stream for the web video server.

The web video server squeezes a 16 bit image into 8 bit (depth / 256), which leaves about 19 gray
levels for a typical room. This node colors the full resolution instead:

* hue: a spectral scale (red - yellow - green - cyan - blue - magenta - red) that repeats every
  `cycle_mm` (default 256 mm), so that even small depth differences give clearly different colors.
  The scale has 1530 steps per cycle, at 256 mm that is about 6 steps per millimetre.
* brightness: fades from 100 % at the camera to `far_brightness` at `far_mm`, which helps to tell
  the repetitions of the scale apart.
* no depth reading (0): black.

The JPEG is made here and published as sensor_msgs/CompressedImage on <output_topic>/compressed,
the web video server forwards it as it is (stream type ros_compressed), without any re-encoding:

    http://<robot>:8080/stream?topic=/depth_cam/depth0/image_colorized&type=ros_compressed

    python -m jetauto_panel.robot.depth_colorizer

The panel starts it as a process of its own, with --no-service-check and --parent PID (ends when that process does).
"""
import array
import os
import sys

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import CompressedImage, Image


def spectral_table():
    """1530 colors (BGR) around the hue circle, every step changes one channel by one level."""
    k = np.arange(255, dtype=np.int32)
    full, zero = np.full(255, 255), np.zeros(255)
    segments = [
        (full, k, zero),            # red -> yellow
        (255 - k, full, zero),      # yellow -> green
        (zero, full, k),            # green -> cyan
        (zero, 255 - k, full),      # cyan -> blue
        (k, zero, full),            # blue -> magenta
        (full, zero, 255 - k),      # magenta -> red
    ]
    rgb = np.concatenate([np.stack(s, axis=1) for s in segments]).astype(np.uint8)
    return rgb[:, ::-1].copy()


TABLE = spectral_table()


def make_lookup(cycle_mm=256.0, far_mm=4000.0, far_brightness=0.5):
    """Color (BGR) for every possible 16 bit depth value, so that coloring a frame is a table lookup."""
    depth = np.arange(65536, dtype=np.float64)
    index = (depth / cycle_mm * len(TABLE)).astype(np.int64) % len(TABLE)
    brightness = 1.0 - (1.0 - far_brightness) * np.clip(depth / far_mm, 0.0, 1.0)
    lookup = (TABLE[index] * brightness[:, None]).astype(np.uint8)
    lookup[0] = 0  # no reading
    return lookup


def colorize(depth_mm, lookup):
    """depth_mm: uint16 array (0 = no reading). Returns a uint8 BGR array."""
    return lookup[depth_mm]


class DepthColorizer(Node):
    def __init__(self):
        super().__init__('depth_colorizer')
        self.declare_parameter('input_topic', '/depth_cam/depth0/image_raw')
        self.declare_parameter('output_topic', '/depth_cam/depth0/image_colorized')
        self.declare_parameter('cycle_mm', 256.0)
        self.declare_parameter('far_mm', 4000.0)
        self.declare_parameter('far_brightness', 0.5)
        self.declare_parameter('jpeg_quality', 85)

        self.lookup = None
        self.lookup_key = None

        output_topic = self.get_parameter('output_topic').value + '/compressed'
        self.pub = self.create_publisher(CompressedImage, output_topic, 1)
        # Only the newest frame matters: a frame that waits in a queue is a frame that is late
        newest_only = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                                 reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, self.get_parameter('input_topic').value,
                                 self.depth_callback, newest_only)
        self.get_logger().info('depth_colorizer started: %s -> %s' % (
            self.get_parameter('input_topic').value, output_topic))

    def current_lookup(self):
        key = (self.get_parameter('cycle_mm').value,
               self.get_parameter('far_mm').value,
               self.get_parameter('far_brightness').value)
        if key != self.lookup_key:
            self.lookup, self.lookup_key = make_lookup(*key), key
        return self.lookup

    def depth_callback(self, msg):
        if self.pub.get_subscription_count() == 0:
            return  # nobody watches
        try:
            if msg.encoding not in ('16UC1', 'mono16'):
                raise ValueError(f'unexpected encoding {msg.encoding}')
            depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
            color = colorize(depth, self.current_lookup())
            ok, jpeg = cv2.imencode('.jpg', color,
                                    [cv2.IMWRITE_JPEG_QUALITY, int(self.get_parameter('jpeg_quality').value)])
            if not ok:
                raise ValueError('JPEG encoding failed')

            out = CompressedImage()
            out.header = msg.header
            out.format = 'jpeg'
            # as an array: given bytes, the message checks every one of them in Python
            out.data = array.array('B', jpeg.tobytes())
            self.pub.publish(out)
        except Exception as e:
            self.get_logger().warn(f'Depth image error: {e}', throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args)
    node = DepthColorizer()
    if '--parent' in sys.argv:
        parent = int(sys.argv[sys.argv.index('--parent') + 1])
        node.create_timer(2.0, lambda: os.getppid() == parent or rclpy.try_shutdown())
    executor = SingleThreadedExecutor()        # of its own: the one of rclpy.spin() hangs when a timer shuts down
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    if '--no-service-check' not in sys.argv:
        from jetauto_panel.robot.services import ensure_robot_services
        ensure_robot_services()  # camera driver
    main()
