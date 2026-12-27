#!/usr/bin/env python3
# encoding: utf-8
"""Between Nav2 and the wheels. A small process of its own: `python -m jetauto_panel.navigation.nav_relay`.

    scan        -> scan_nav              the lidar without the robot's own arm and what it holds, for Nav2's costmaps
    nav/cmd_vel -> controller/cmd_vel    Nav2's speeds, only as long as the panel allows it and the lidar does

The chassis keeps the last speed it was sent, so Nav2 never talks to it directly.

The panel allows driving with a heartbeat (HEARTBEAT, 10 times a second): Float32MultiArray [fastest speed in m/s, then
x, y, z of points on the arm and on what it holds, base_link, mm]. Fastest speed 0: not driving, only the arm points.

What reaches the wheels:
- nothing without a heartbeat younger than HEARTBEAT_MAX_AGE, without a current lidar scan and without a current
  command from Nav2. When one of these ends while the robot moves, one zero is sent. Nothing else is sent then, so
  that joysticks and keyboard can use the wheels
- speeds the chassis would ignore are raised to the smallest that moves it
- at most the heartbeat's speed, backwards at most BACKWARDS
- so slow that the robot can stop before what the lidar sees (drive/approach.py). Behind, the lidar sees nothing

If this process dies, the chassis keeps the last speed: whoever starts it has to watch it.
"""
import signal
import time

import numpy as np

from jetauto_panel.drive import approach as ap

HEARTBEAT = 'nav_relay/heartbeat'
HEARTBEAT_MAX_AGE = 0.3          # s
COMMAND_MAX_AGE = 0.3            # s: Nav2 sends 20 a second
BACKWARDS = 0.08                 # m/s, as vx_min in config/nav2/nav2.yaml
STILL = 0.01                     # m/s: less is meant as standing
STILL_TURN = 0.05                # rad/s: the same for turning


class Relay:
    """What is allowed to reach the wheels. No ROS; `now` in seconds."""

    def __init__(self, limits=None):
        self.limits = limits or ap.Limits()
        self.top = 0.0                                   # m/s, from the heartbeat
        self.beat_at = self.scan_at = self.command_at = -1e9
        self.arm = self.arm_before = np.zeros((0, 3))
        self.points = np.zeros((0, 2))
        self.moving = False                              # the last speed that was sent was not zero

    def heartbeat(self, data, now):
        self.top, self.beat_at = float(data[0]), now
        self.arm_before, self.arm = self.arm, np.asarray(data[1:], float).reshape(-1, 3)

    def scan(self, ranges, angle_min, angle_increment, range_min, now):
        """Returns the ranges without the robot and its arm (inf there)."""
        ranges = np.array(ranges, float)
        good = np.nonzero(np.isfinite(ranges) & (ranges >= max(range_min, 0.1)) & (ranges <= 4.0))[0]
        points = ap.lidar_points(ranges, angle_min, angle_increment, max(range_min, 0.1))
        own = ap.of_robot(points)
        arm = np.vstack([self.arm, self.arm_before])     # it moves between the scan and the heartbeat
        if len(arm):
            own |= ap.of_arm(points, arm)
        self.points, self.scan_at = points[~own], now
        ranges[good[own]] = np.inf
        return ranges

    def allowed(self, now):
        return (self.top > 0 and now - self.beat_at < HEARTBEAT_MAX_AGE
                and now - self.scan_at < self.limits.lidar_max_age)

    def command(self, vx, vy, wz, now):
        """A speed from Nav2. Returns what goes to the wheels (vx, vy, wz), or None: nothing."""
        self.command_at = now
        if not self.allowed(now):
            return self.end()
        sent = self.limited(vx, vy, wz)
        self.moving = any(sent)
        return sent

    def tick(self, now):
        """Regularly: returns a zero if the robot moves although it may not, or nothing new comes."""
        if self.moving and (not self.allowed(now) or now - self.command_at >= COMMAND_MAX_AGE):
            return self.end()
        return None

    def end(self):
        """A zero if the last speed sent was not one, else None."""
        moving, self.moving = self.moving, False
        return (0.0, 0.0, 0.0) if moving else None

    def limited(self, vx, vy, wz):
        L = self.limits
        speed = float(np.hypot(vx, vy))
        if speed < STILL:
            vx = vy = speed = 0.0
            wz = 0.0 if abs(wz) < STILL_TURN else np.copysign(max(abs(wz), L.w_min), wz)
        elif speed < L.v_min and abs(wz) < L.w_min:      # turning wheels move at any speed
            vx, vy, speed = vx * L.v_min / speed, vy * L.v_min / speed, L.v_min

        # slower as a whole, so that the way stays the same
        share = min(1.0, self.top / speed if speed else 1.0, BACKWARDS / -vx if vx < 0 else 1.0)
        vx, vy, wz, speed = vx * share, vy * share, wz * share, speed * share
        if wz and not ap.turn_is_free(self.points, wz * 2 * L.delay, L):
            wz = 0.0
        if speed:
            free, _ = ap.clearance(self.points, (vx, vy), limits=L)
            allowed = ap.stopping_speed(free, L)
            if allowed < min(speed, L.v_min) * 0.5:
                vx = vy = 0.0
            elif allowed < speed:
                vx, vy, wz = vx * allowed / speed, vy * allowed / speed, wz * allowed / speed
        return float(vx), float(vy), float(wz)


def main():
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32MultiArray

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)      # so that the last zero can still be sent
    node = Node('nav_relay')
    relay = Relay()
    wheels = node.create_publisher(Twist, 'controller/cmd_vel', 10)
    scans = node.create_publisher(LaserScan, 'scan_nav', qos_profile_sensor_data)

    def drive(speeds):
        if speeds is not None:
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = speeds
            wheels.publish(msg)

    def on_scan(msg):
        msg.ranges = relay.scan(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
                                time.monotonic()).astype(np.float32).tolist()
        scans.publish(msg)

    node.create_subscription(LaserScan, 'scan', on_scan, qos_profile_sensor_data)
    node.create_subscription(Float32MultiArray, HEARTBEAT,
                             lambda msg: relay.heartbeat(msg.data, time.monotonic()), 10)
    node.create_subscription(Twist, 'nav/cmd_vel', lambda msg: drive(
        relay.command(msg.linear.x, msg.linear.y, msg.angular.z, time.monotonic())), 10)
    node.create_timer(0.05, lambda: drive(relay.tick(time.monotonic())))

    stop = []
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stop.append(True))
    try:
        while not stop and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        drive(relay.end())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
