#!/usr/bin/env python3
"""A simulated mecanum robot for trying Nav2 without the real one: map, lidar, odometry and tf. Nothing real moves.

    ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 python3 tools/nav_sim.py      # starts Nav2 and the relay, drives, reports
    ... python3 tools/nav_sim.py --no-nav2                              # only the robot

It refuses to run on the robot's own ROS domain (0). The room: 6 x 5 m with a box in the middle. The chassis follows
its speeds 0.2 s late and ignores speeds below 4 cm/s, as measured on the robot.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'src'))
from jetauto_panel.drive.approach import LIDAR_POSITION                       # noqa: E402
from jetauto_panel.navigation.map_cleaner import THINGS                         # noqa: E402
from jetauto_panel.navigation.nav_relay import HEARTBEAT                      # noqa: E402

RES, LOW, SIZE = 0.05, (-1.0, -2.5), (120, 100)              # map: cells of 5 cm, lower left corner, 6 x 5 m
BOX = (1.6, 2.0, -0.4, 0.4)                                   # x0, x1, y0, y1
BODY = (0.16, 0.14)                                           # half length, half width
NEW_BOX = (1.9, 2.1, 1.2, 1.6)                                # a box that is not in the map, only the lidar sees it
# name, start (x, y, yaw), goal (x, y, yaw)
GOALS = [('0.5 m ahead', (0, 0, 0), (0.5, 0.0, 0.0)),
         ('2 m, to the side', (0, 0, 0), (1.0, 1.7, math.pi / 2)),
         ('4 m, around the box', (0, 0, 0), (4.0, 0.0, 0.0)),
         ('behind the robot', (2.5, 1.2, 0), (0.0, 1.2, 0.0)),
         ('around the box, turned back', (0, -0.2, 0), (3.2, 0.3, math.pi)),
         ('past a box that is not in the map', (0.5, 1.4, 0), (3.5, 1.4, 0.0))]
NEW_BOX_GOAL = len(GOALS) - 1
THING_GOAL = len(GOALS)
THING = [[0.9, 1.35], [1.0, 1.35], [1.0, 1.45], [0.9, 1.45]]   # too low for the lidar, on the straight way
GOALS.append(('around a low thing that only the panel knows', (0.0, 1.4, 0), (2.0, 1.4, 0.0)))
GOALS.append(('a leftover in the map, the robot stands on it', (0.0, 1.4, 0), (3.5, 1.4, 0.0)))
LEFTOVERS = [(0.0, 0.15, 1.35, 1.45), (1.9, 2.0, 1.1, 1.7)]   # under the robot, and across its way


NO_MAP = False                                                # --no-map: map and map -> odom come from elsewhere


def room(boxes=(BOX,)):
    grid = np.zeros((SIZE[1], SIZE[0]), np.int8)
    grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = 100
    for x0, x1, y0, y1 in boxes:
        i0, i1 = (int(round((v - LOW[0]) / RES)) for v in (x0, x1))
        j0, j1 = (int(round((v - LOW[1]) / RES)) for v in (y0, y1))
        grid[j0:j1, i0:i1] = 100
    return grid


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Robot(Node):
    DT, DELAY = 0.02, 0.2

    def __init__(self, nav_topic):
        super().__init__('nav_sim')
        self.grid = room()                    # what the map knows
        self.stand()
        self.pose = np.zeros(3)
        self.velocity = np.zeros(3)
        self.commands = deque()
        self.wanted, self.wanted_at = np.zeros(3), 0.0
        self.trace = None
        self.create_subscription(Twist, nav_topic, self.on_command, 10)
        self.tf = TransformBroadcaster(self)
        self.odom = self.create_publisher(Odometry, 'odom', 10)
        self.scan = self.create_publisher(LaserScan, 'scan', 10)
        self.heartbeat = self.create_publisher(Float32MultiArray, HEARTBEAT, 10)
        self.alive = True                     # the "panel": says that driving is allowed, 10 times a second
        self.static = StaticTransformBroadcaster(self)
        lidar = TransformStamped()                                    # mounted backwards, as on the robot
        lidar.header.frame_id, lidar.child_frame_id = 'base_footprint', 'lidar_frame'
        lidar.transform.translation.x = LIDAR_POSITION
        lidar.transform.translation.z = 0.132                         # its height matters to Nav2's obstacle layers
        lidar.transform.rotation.z, lidar.transform.rotation.w = 1.0, 0.0
        self.static.sendTransform(lidar)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map = self.create_publisher(OccupancyGrid, 'map', latched)
        self.things = self.create_publisher(String, THINGS, latched)
        self.publish_map()
        self.create_timer(self.DT, self.step)
        self.create_timer(0.1, self.publish_scan)
        self.create_timer(0.1, self.beat)

    def stand(self, *more):
        """What really stands there: the room and `more` boxes that the map does not have."""
        self.real = room((BOX, *more))
        cells = np.argwhere(self.real == 100)
        self.walls = np.column_stack([cells[:, 1], cells[:, 0]]) * RES + LOW + RES / 2

    def beat(self):
        if self.alive:
            self.heartbeat.publish(Float32MultiArray(data=[1.0]))     # up to 1 m/s: no limit, no arm

    def on_command(self, msg):
        self.commands.append((time.monotonic() + self.DELAY, np.array([msg.linear.x, msg.linear.y, msg.angular.z])))

    def publish_map(self):
        if NO_MAP:
            return
        m = OccupancyGrid()
        m.header.frame_id, m.header.stamp = 'map', self.get_clock().now().to_msg()
        m.info.resolution, m.info.width, m.info.height = RES, SIZE[0], SIZE[1]
        m.info.origin.position.x, m.info.origin.position.y = LOW
        m.info.origin.orientation.w = 1.0
        m.data = self.grid.flatten().tolist()
        self.map.publish(m)

    def step(self):
        now = time.monotonic()
        while self.commands and self.commands[0][0] <= now:
            self.wanted_at, self.wanted = self.commands.popleft()
        v = self.wanted.copy()
        if math.hypot(v[0], v[1]) < float(os.environ.get("DEADBAND", 0.04)) and abs(v[2]) < 0.2:
            v[:] = 0.0
        self.velocity = v                                     # the chassis keeps the last speed, as the real one
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        self.pose += self.DT * np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]])
        self.pose[2] = wrap(self.pose[2])
        if self.trace is not None:
            self.trace.append((now, *self.pose, *v, self.distance_to_walls()))

        stamp = self.get_clock().now().to_msg()
        transforms = []
        for parent, child, pose in (('map', 'odom', (0, 0, 0)), ('odom', 'base_footprint', self.pose)):
            if NO_MAP and parent == 'map':
                continue                                       # a real mapping program says that
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
            t.transform.translation.x, t.transform.translation.y = float(pose[0]), float(pose[1])
            t.transform.rotation.z, t.transform.rotation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
            transforms.append(t)
        self.tf.sendTransform(transforms)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = float(self.pose[0]), float(self.pose[1])
        o.pose.pose.orientation = transforms[-1].transform.rotation
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = (float(a) for a in self.velocity)
        self.odom.publish(o)

    def distance_to_walls(self):
        """From the body (a rectangle) to the nearest wall cell."""
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        p = (self.walls - self.pose[:2]) @ np.array([[c, -s], [s, c]])
        outside = np.maximum(np.abs(p) - BODY, 0.0)
        return float(np.hypot(*outside.T).min() - RES / 2)

    def publish_scan(self):
        angles = np.radians(np.arange(72.0, 291.0, 0.9))       # as measured: the robot's lidar is blind behind
        steps = np.arange(0.02, 6.0, 0.02)
        world = angles + self.pose[2] + math.pi
        x = self.pose[0] + LIDAR_POSITION * math.cos(self.pose[2]) + np.outer(np.cos(world), steps)
        y = self.pose[1] + LIDAR_POSITION * math.sin(self.pose[2]) + np.outer(np.sin(world), steps)
        i = np.clip(((x - LOW[0]) / RES).astype(int), 0, SIZE[0] - 1)
        j = np.clip(((y - LOW[1]) / RES).astype(int), 0, SIZE[1] - 1)
        hit = self.real[j, i] == 100
        ranges = np.where(hit.any(1), steps[np.argmax(hit, 1)], np.inf)
        m = LaserScan()
        m.header.frame_id, m.header.stamp = 'lidar_frame', self.get_clock().now().to_msg()
        m.angle_min, m.angle_max = float(angles[0]), float(angles[-1])
        m.angle_increment = float(angles[1] - angles[0])
        m.range_min, m.range_max = 0.02, 8.0
        m.ranges = ranges.astype(np.float32).tolist()
        self.scan.publish(m)


def spin_until(node, done, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end and not done():
        rclpy.spin_once(node, timeout_sec=0.01)
    return done()


def report(name, goal, trace, ok, seconds):
    t = np.array(trace)
    moving = np.hypot(t[:, 4], t[:, 5]) > 0.05
    far = np.hypot(t[:, 1] - goal[0], t[:, 2] - goal[1]) > 1.0
    heading = np.degrees(np.abs(np.arctan2(t[:, 5], t[:, 4])))[moving & far]     # between looking and driving
    path = float(np.hypot(np.diff(t[:, 1]), np.diff(t[:, 2])).sum())
    back = -np.minimum(t[1:, 4], 0.0) * np.diff(t[:, 0])     # metres driven backwards, sample by sample
    end = t[-1]
    print(f'{name}: {"arrived" if ok else "FAILED"} after {seconds:.1f} s, {path:.2f} m driven, '
          f'{math.hypot(end[1] - goal[0], end[2] - goal[1]) * 100:.0f} cm and {math.degrees(abs(wrap(end[3] - goal[2]))):.0f} deg off, '
          f'walls >= {t[:, 7].min() * 100:.0f} cm, backwards {back.sum():.2f} m ({back[far[1:]].sum():.2f} m of it farther than 1 m, at most {-min(0.0, t[:, 4].min()):.2f} m/s)'
          + (f', farther than 1 m: heading off {np.median(heading):.0f} deg (median), {np.percentile(heading, 90):.0f} deg (90 %)'
             if len(heading) else ''), flush=True)


def silence(robot, client):
    """The panel falls silent while the robot drives: how far does it still get, and does it stand then?"""
    robot.pose, robot.wanted = np.array(GOALS[1][1], float), np.zeros(3)
    spin_until(robot, lambda: False, 2.0)
    goal = GOALS[1][2]
    message = NavigateToPose.Goal()
    message.pose.header.frame_id = 'map'
    message.pose.pose.position.x, message.pose.pose.position.y = float(goal[0]), float(goal[1])
    sent = client.send_goal_async(message)
    spin_until(robot, sent.done, 5.0)
    spin_until(robot, lambda: False, 3.0)
    before, speed = robot.pose[:2].copy(), float(np.hypot(*robot.velocity[:2]))
    robot.alive = False
    spin_until(robot, lambda: False, 1.0)
    after = robot.pose[:2].copy()
    spin_until(robot, lambda: False, 1.0)
    print(f'panel silent at {speed:.2f} m/s: {np.linalg.norm(after - before) * 100:.0f} cm further, then '
          f'{np.linalg.norm(robot.pose[:2] - after) * 100:.0f} cm in the next second', flush=True)
    sent.result().cancel_goal_async()
    robot.alive = True


def main():
    args = argparse.ArgumentParser()
    args.add_argument('--nav-topic', default='controller/cmd_vel', help='what moves the simulated robot')
    args.add_argument('--no-nav2', action='store_true')
    args.add_argument('--only', type=int, help='number of one goal')
    args.add_argument('--no-map', action='store_true', help='for a real mapping program on the simulated lidar')
    args = args.parse_args()
    global NO_MAP
    NO_MAP = args.no_map
    if os.environ.get('ROS_DOMAIN_ID') in (None, '', '0'):
        sys.exit('Not on ROS_DOMAIN_ID 0: that is the robot. Set ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1')
    rclpy.init()
    robot = Robot(args.nav_topic)
    if args.no_nav2:
        robot.alive = False                       # whoever drives it sends the heartbeat
        rclpy.spin(robot)
        return
    log = open('/tmp/nav_sim_nav2.log', 'w')
    nav2 = subprocess.Popen(['ros2', 'launch', str(ROOT / 'launch' / 'nav2.launch.py')], stdout=log,
                            stderr=subprocess.STDOUT, start_new_session=True)
    env = {**os.environ, 'PYTHONPATH': f"{ROOT / 'src'}:{os.environ.get('PYTHONPATH', '')}"}
    helpers = [subprocess.Popen([sys.executable, '-m', f'jetauto_panel.navigation.{name}'], env=env)
               for name in ('nav_relay', 'map_cleaner')]
    try:
        client = ActionClient(robot, NavigateToPose, 'navigate_to_pose')
        if not spin_until(robot, client.server_is_ready, 40.0):
            sys.exit('Nav2 did not come up, see /tmp/nav_sim_nav2.log')
        spin_until(robot, lambda: False, 4.0)                 # the costmaps fill
        for number, (name, start, goal) in enumerate(GOALS):
            if args.only is not None and number != args.only:
                continue
            robot.stand(*([NEW_BOX] if number == NEW_BOX_GOAL else []))
            robot.pose = np.array(start, float)
            if number == len(GOALS) - 1:
                robot.grid = room((BOX, *LEFTOVERS))
                robot.publish_map()
            robot.things.publish(String(data=json.dumps([THING] if number == THING_GOAL else [])))
            robot.wanted = np.zeros(3)
            spin_until(robot, lambda: False, 2.0)
            message = NavigateToPose.Goal()
            message.pose.header.frame_id = 'map'
            message.pose.pose.position.x, message.pose.pose.position.y = float(goal[0]), float(goal[1])
            message.pose.pose.orientation.z, message.pose.pose.orientation.w = math.sin(goal[2] / 2), math.cos(goal[2] / 2)
            robot.trace = []
            begin = time.monotonic()
            sent = client.send_goal_async(message)
            spin_until(robot, sent.done, 5.0)
            handle = sent.result()
            ok = False
            if handle.accepted:
                result = handle.get_result_async()
                if spin_until(robot, result.done, 90.0):
                    ok = result.result().status == GoalStatus.STATUS_SUCCEEDED
                else:
                    handle.cancel_goal_async()
            report(name, goal, robot.trace or [(0, *robot.pose, 0, 0, 0, 0)], ok, time.monotonic() - begin)
            if number == THING_GOAL and robot.trace:
                t = np.array(robot.trace)
                print(f'  the thing was {np.hypot(t[:, 1] - 0.95, t[:, 2] - 1.4).min() * 100:.0f} cm from the middle of the robot')
            robot.trace = None
        if args.only is None or args.only == len(GOALS):
            robot.stand()
            robot.grid = room()
            robot.publish_map()
            silence(robot, client)
    finally:
        for helper in helpers:
            helper.send_signal(2)
            helper.wait(5)
        os.killpg(nav2.pid, 2)
        nav2.wait(20)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
