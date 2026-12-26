#!/usr/bin/env python3
"""Demo: live picture of the grip suggestions, drawn into the camera image. Only looks, nothing moves.

    .venv/bin/python examples/grip_suggestion_live.py          # with ROS 2 sourced, the camera running
    http://<robot>:8080/stream?topic=/grip_suggestion/image&type=ros_compressed

The panel does not show this: calculating it all the time takes computing power that its actions need.
It only calculates while someone watches the picture.
"""
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from jetauto_panel.grip import suggestion_fast
from jetauto_panel.grip.suggestion import draw_grips
from jetauto_panel.grip.suggestion_node import GripSuggestionNode

RATE = 2.0                  # pictures per second at most
MAX_DIFFERENCE = 0.05       # s between the RGB and the depth image


class LiveGrips(Node):
    def __init__(self):
        super().__init__('grip_suggestion_live')
        self.K, self.latest = None, {}
        self.pub = self.create_publisher(CompressedImage, '/grip_suggestion/image/compressed', 1)
        self.create_subscription(CameraInfo, '/depth_cam/rgb0/camera_info',
                                 lambda m: setattr(self, 'K', np.array(m.k).reshape(3, 3)), qos_profile_sensor_data)
        for kind, topic in (('rgb', '/depth_cam/rgb0/image_raw'), ('depth', '/depth_cam/depth0/image_raw')):
            self.create_subscription(Image, topic, lambda m, kind=kind: self.latest.__setitem__(kind, m),
                                     qos_profile_sensor_data)
        self.create_timer(1 / RATE, self.draw)

    def draw(self):
        if self.pub.get_subscription_count() == 0 or self.K is None or len(self.latest) < 2:
            return
        rgb_msg, depth_msg = self.latest['rgb'], self.latest['depth']
        seconds = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in (rgb_msg, depth_msg)]
        if abs(seconds[0] - seconds[1]) > MAX_DIFFERENCE:
            return
        try:
            rgb, depth = GripSuggestionNode.to_arrays(rgb_msg, depth_msg)
            picture = draw_grips(rgb, suggestion_fast.suggest_grips(rgb, depth, self.K))
        except Exception as e:
            self.get_logger().warn(f'Grip suggestion error: {e}', throttle_duration_sec=5.0)
            return
        out = CompressedImage(format='jpeg', data=cv2.imencode('.jpg', picture)[1].tobytes())
        out.header = rgb_msg.header
        self.pub.publish(out)


def main():
    suggestion_fast.backend().warm_up()       # starts the worker processes
    rclpy.init()
    try:
        rclpy.spin(LiveGrips())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
