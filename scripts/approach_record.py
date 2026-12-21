#!/usr/bin/env python3
# encoding: utf-8
"""Records what happens during "Move Here" / "Grip Object", to see how the robot, its odometry and the arm play together.

Only listens and reads the servo positions; **it moves nothing**. Start it, then use the panel as usual:

    python approach_record.py FOLDER [SECONDS]        # default 600 s, Ctrl-C ends it earlier

FOLDER/log.jsonl: one line per event, [time, kind, values...], time = time.monotonic() when it arrived here
    cmd    vx, vy, wz                 commanded chassis speed (/controller/cmd_vel)
    odom   x, y, yaw, vx, vy, wz      /odom (commanded speed blended with the gyro, not a measurement of the wheels)
    gyro   wz                         /imu, the real turning
    arm    duration, {servo: pulse}   commands to the servos
    servo  [servo 1 - 5]              where the servos really are
    log    text                       messages of the panel
    image  name                       FOLDER/<name>.jpg, small grey camera image
"""
import json
import math
import os
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu
from servo_controller_msgs.msg import ServosPosition

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from joints_widget import HiwonderArmNode

IMAGE_PERIOD = 0.1       # s
READ_PERIOD = 0.05       # s between two readings of the servos: leaves the servo bus free for the panel


class Recorder:
    def __init__(self, folder):
        os.makedirs(folder, exist_ok=True)
        self.folder = folder
        self.file = open(os.path.join(folder, 'log.jsonl'), 'a')
        self.lock = threading.Lock()
        self.count = {}
        self.image_time = 0.0
        self.node = node = HiwonderArmNode()
        sensor = qos_profile_sensor_data
        node.create_subscription(Twist, '/controller/cmd_vel', lambda m: self.note(
            'cmd', m.linear.x, m.linear.y, m.angular.z), 10)
        node.create_subscription(Odometry, '/odom', self.on_odom, sensor)
        node.create_subscription(Imu, '/imu', lambda m: self.note('gyro', m.angular_velocity.z), sensor)
        node.create_subscription(ServosPosition, '/servo_controller', lambda m: self.note(
            'arm', m.duration, {s.id: s.position for s in m.position}), 10)
        node.create_subscription(Log, '/rosout', self.on_log, 50)
        node.create_subscription(Image, '/depth_cam/rgb0/image_raw', self.on_image, sensor)

    def note(self, kind, *values):
        line = json.dumps([round(time.monotonic(), 4), kind] +
                          [round(v, 4) if isinstance(v, float) else v for v in values])
        with self.lock:
            self.file.write(line + '\n')
            self.count[kind] = self.count.get(kind, 0) + 1

    def on_odom(self, m):
        p, q, t = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        self.note('odom', p.x, p.y, yaw, t.linear.x, t.linear.y, t.angular.z)

    def on_log(self, m):
        self.note('log', f'{m.name}: {m.msg}')

    def on_image(self, m):
        now = time.monotonic()
        if now - self.image_time < IMAGE_PERIOD or m.encoding not in ('bgr8', 'rgb8'):
            return
        self.image_time = now
        name = f'{now:.3f}'
        image = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)[::2, ::2, 1]
        cv2.imwrite(os.path.join(self.folder, name + '.jpg'), image, [cv2.IMWRITE_JPEG_QUALITY, 80])
        self.note('image', name)

    def read_servos(self, seconds):
        end = time.monotonic() + seconds
        said = time.monotonic()
        while time.monotonic() < end:
            begin = time.monotonic()
            done, got = threading.Event(), []
            self.node.query_servo_positions([1, 2, 3, 4, 5], lambda f: (got.append(f.result()), done.set()))
            if done.wait(1.0) and got[0] and got[0].success and all(s.position for s in got[0].state):
                self.note('servo', [int(s.position[0]) for s in got[0].state])
            if begin - said > 10:
                said = begin
                with self.lock:
                    self.file.flush()
                    print(f'{end - begin:.0f} s left', self.count, flush=True)
            time.sleep(max(0.0, READ_PERIOD - (time.monotonic() - begin)))


def main(argv):
    if len(argv) < 2:
        sys.exit(__doc__)
    rclpy.init()
    recorder = Recorder(argv[1])
    threading.Thread(target=lambda: rclpy.spin(recorder.node), daemon=True).start()
    if not recorder.node.get_servo_client.wait_for_service(timeout_sec=10.0):
        sys.exit('The servo service is not there, is the robot stack running?')
    print('recording to', argv[1], flush=True)
    try:
        recorder.read_servos(float(argv[2]) if len(argv) > 2 else 600.0)
    except KeyboardInterrupt:
        pass
    recorder.file.flush()
    print('done', recorder.count, flush=True)
    os._exit(0)          # the spinning thread would complain at a normal exit


if __name__ == '__main__':
    main(sys.argv)
