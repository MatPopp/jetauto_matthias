#!/usr/bin/env python3
# encoding: utf-8
"""Saves what the robot sees now as a test scene in data/NAME. Only reads, nothing moves.

    source ~/.zshrc && python3 scripts/capture_scene.py NAME          (system Python, bringup has to run)

Files: rgb.png, depth.png (16 bit, mm), depth_colorized.png, camera_info.json, scan.json, servos.json, and pose.json
(robot in the frames odom and map, if known). Without a running lidar, scan.json is left out. An existing scene is not overwritten.
"""
import json
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from ros_robot_controller_msgs.msg import GetBusServoCmd
from ros_robot_controller_msgs.srv import GetBusServoState
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data')
SERVOS = (1, 2, 3, 4, 5, 10)
SETTLE = 1.5               # s, listened this long at least
SAME_TIME = 0.05           # s between color and depth image
INFO = '/depth_cam/rgb0/camera_info'
TOPICS = {'rgb': (Image, '/depth_cam/rgb0/image_raw'), 'depth': (Image, '/depth_cam/depth0/image_raw'),
          'colorized': (CompressedImage, '/depth_cam/depth0/image_colorized/compressed'),
          'info': (CameraInfo, INFO), 'scan': (LaserScan, '/scan')}


def stamp(msg):
    return Time.from_msg(msg.header.stamp).nanoseconds / 1e9


def servo_positions(node):
    client = node.create_client(GetBusServoState, '/ros_robot_controller/bus_servo/get_state')
    if not client.wait_for_service(5.0):
        sys.exit('The servo driver does not answer')
    request = GetBusServoState.Request()
    for number in SERVOS:
        # Positions only: asking for voltage or torque ends the driver
        cmd = GetBusServoCmd()
        cmd.id, cmd.get_position = number, 1
        request.cmd.append(cmd)
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    reply = future.result()
    if reply is None or len(reply.state) != len(SERVOS) or not all(s.position for s in reply.state):
        sys.exit('The servo positions could not be read')
    return {str(number): int(state.position[0]) for number, state in zip(SERVOS, reply.state)}


def robot_poses(buffer):
    poses = {}
    for frame in ('odom', 'map'):
        try:
            t = buffer.lookup_transform(frame, 'base_footprint', Time())
        except TransformException:
            continue
        p, q = t.transform.translation, t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        poses[frame] = {'x': p.x, 'y': p.y, 'yaw': yaw, 'time': stamp(t)}
    return poses


def capture(node, folder):
    got, pair = {}, {}

    def on_message(kind, msg):
        got[kind] = msg
        if 'rgb' in got and 'depth' in got and abs(stamp(got['rgb']) - stamp(got['depth'])) < SAME_TIME:
            pair['rgb'], pair['depth'] = got['rgb'], got['depth']

    for kind, (type_, topic) in TOPICS.items():
        node.create_subscription(type_, topic, lambda m, k=kind: on_message(k, m), qos_profile_sensor_data)
    buffer = Buffer()
    listener = TransformListener(buffer, node, spin_thread=False)      # noqa: F841 (has to stay alive)
    started = time.monotonic()
    while True:
        rclpy.spin_once(node, timeout_sec=0.1)
        waited, images = time.monotonic() - started, pair and not set(TOPICS) - set(got) - {'scan'}
        # The position arrives later than the images; without it and without the lidar the scene is still useful
        complete = 'scan' in got and buffer.can_transform('odom', 'base_footprint', Time())
        if images and waited > SETTLE and (complete or waited > 8):
            break
        if waited > 15:
            sys.exit(f'Missing: {sorted(set(TOPICS) - set(got)) or "color and depth image of the same time"}')

    rgb_msg, depth_msg, info, scan = pair['rgb'], pair['depth'], got['info'], got.get('scan')
    if rgb_msg.encoding not in ('bgr8', 'rgb8') or depth_msg.encoding not in ('16UC1', 'mono16'):
        sys.exit(f'Unexpected image format {rgb_msg.encoding} / {depth_msg.encoding}')
    rgb = np.frombuffer(rgb_msg.data, np.uint8).reshape(rgb_msg.height, rgb_msg.width, 3)
    if rgb_msg.encoding == 'rgb8':
        rgb = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    depth = np.frombuffer(depth_msg.data, np.uint16).reshape(depth_msg.height, depth_msg.width)
    servos, poses = servo_positions(node), robot_poses(buffer)

    os.makedirs(folder)
    cv2.imwrite(os.path.join(folder, 'rgb.png'), rgb)
    cv2.imwrite(os.path.join(folder, 'depth.png'), depth)
    cv2.imwrite(os.path.join(folder, 'depth_colorized.png'),
                cv2.imdecode(np.frombuffer(got['colorized'].data, np.uint8), cv2.IMREAD_COLOR))

    def save(name, data, **kwargs):
        with open(os.path.join(folder, name), 'w') as f:
            json.dump(data, f, **kwargs)
    save('camera_info.json', {'topic': INFO, 'frame_id': info.header.frame_id, 'width': info.width,
                              'height': info.height, 'k': list(info.k), 'distortion_model': info.distortion_model,
                              'd': list(info.d)}, indent=2)
    if scan is None:
        print('No lidar scan arrives: saved without scan.json')
    else:
        save('scan.json', {'angle_min': scan.angle_min, 'angle_increment': scan.angle_increment,
                           'range_min': scan.range_min,
                           'ranges': [round(r, 3) if math.isfinite(r) and r > 0 else None for r in scan.ranges]})
    save('servos.json', servos)
    save('pose.json', poses, indent=2)
    print(f'{folder}: depth on {100 * (depth > 0).mean():.0f} % of the image, servos {servos}, '
          f'pose in {", ".join(poses) or "no frame"}')


def main():
    if len(sys.argv) != 2 or not sys.argv[1].replace('_', '').isalnum():
        sys.exit('usage: capture_scene.py NAME   (letters, digits and _)')
    folder = os.path.abspath(os.path.join(DATA, sys.argv[1]))
    if os.path.exists(folder):
        sys.exit(f'{folder} exists already')
    rclpy.init()
    node = rclpy.create_node('scene_capture')
    try:
        capture(node, folder)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
