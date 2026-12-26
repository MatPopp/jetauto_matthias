#!/usr/bin/env python3
# encoding: utf-8
""""Move Here": the robot drives to the followed object while the arm keeps the camera on it.

Needs: an ObjectFollower that follows the object (place in the odom frame), an ArmLooker (the camera keeps watching),
the lidar (`/scan`) and the drive widget (it is paused meanwhile, otherwise both publish to /controller/cmd_vel).
The speeds come from drive/approach.py, 20 times per second.

It ends (the robot is stopped first, always):
  arrived | STOP | a touch of a drive or arm joystick | something in the way | the object is lost for 3 s |
  no current camera image, odometry or lidar for half a second | the arm stopped looking | any error.
The chassis keeps its last speed command until a new one arrives, so a watchdog thread sends zero speeds if this loop
does not run for 0.25 s. (It cannot help if the whole panel process dies.)
"""
import threading
import time

import numpy as np
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from jetauto_panel.arm import geometry as geo
from jetauto_panel.drive import approach as ap
from jetauto_panel.drive.takeover import JOYSTICK, Takeover


class ApproachDriver(Takeover):
    PERIOD = 0.05            # s, 20 cycles per second
    MAX_STALE = 0.5          # s without a camera image or odometry
    ARM_SETTLE = 1.5         # s after arriving until the arm is given back, at most: earlier if it looks at the object
    ARM_BEYOND = ap.SHORTFALL * 1000.0     # mm: the arm aims this far behind the object, then it is in the imaging position

    def __init__(self, node, drive_node, drive_widget, follower, looker, limits=None):
        super().__init__(drive_node, drive_widget)
        self.node = node
        self.follower, self.looker = follower, looker
        self.limits = limits or ap.Limits()
        self.points, self.scan_time = None, 0.0
        self.arm_points = lambda pulses: geo.outline(pulses)      # (n, 3) on the arm and on what it holds
        self.arm_before = None             # those at the previous scan
        self.on_text = lambda text: None
        self.on_end = lambda reason, ok: None
        self.after = None                  # one-time callback (reason, ok) of the drive that is running
        self.text = ''
        self.stop_event = threading.Event()
        self.thread = None
        self.end_reason = ''
        # A group of its own: in the node's default group the camera and odometry callbacks, which are always waiting on a
        # busy computer, come first and the lidar is never read ("no current lidar data")
        node.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data,
                                 callback_group=MutuallyExclusiveCallbackGroup())

    def on_scan(self, msg):
        points = ap.lidar_points(msg.ranges, msg.angle_min, msg.angle_increment, max(msg.range_min, 0.1))
        pulses = self.follower.pulses
        if pulses is not None:             # a lowered arm hangs in front of the lidar
            arm = self.arm_points(pulses)
            points = ap.without_arm(points, arm if self.arm_before is None else np.vstack([arm, self.arm_before]))
            self.arm_before = arm
        self.points = points
        self.scan_time = time.monotonic()

    @property
    def running(self):
        return self.thread is not None and self.thread.is_alive()

    # ------------------------------------------------------------------ start / stop

    def start(self, after=None):
        """Raises RuntimeError with the reason if it cannot start. after(reason, ok) is called when it has ended."""
        if self.running:
            raise RuntimeError('already driving')
        follower = self.follower
        now = time.monotonic()
        if follower.target is None or follower.pose is None:
            raise RuntimeError('the position of the object is not known')
        if now - self.scan_time > self.limits.lidar_max_age:
            raise RuntimeError('no current lidar data (/scan), it does not drive without it')
        if now - follower.image_time > self.MAX_STALE or now - follower.pose_time > self.MAX_STALE:
            raise RuntimeError('no current camera image or odometry')
        target = self.target_in_base()
        if np.hypot(*target) > ap.MAX_DISTANCE:
            raise RuntimeError(f'the object is {np.hypot(*target):.1f} m away, more than {ap.MAX_DISTANCE:.0f} m')
        self.after = after
        self.looker.beyond = self.ARM_BEYOND
        self.looker_on_end = self.looker.on_end
        self.looker.on_end = lambda reason: self.stop(f'the arm stopped looking ({reason})', wait=False)
        try:
            self.looker.start()                 # raises if the arm is busy
        except Exception:
            self.looker.on_end, self.looker.beyond, self.after = self.looker_on_end, 0.0, None
            raise
        self.stop_event.clear()
        self.end_reason = ''
        self.take_chassis(lambda: self.stop(JOYSTICK, wait=False))
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def stop(self, reason='stopped', wait=True):
        if not self.running:
            return
        self.end_reason = self.end_reason or reason
        self.stop_event.set()
        if wait and threading.current_thread() is not self.thread:
            self.thread.join(2.0)

    def target_in_base(self):
        x, y, _ = self.follower.target.in_base(self.follower.pose)
        return x / 1000.0, y / 1000.0

    # ------------------------------------------------------------------ the loop

    def run(self):
        approach = ap.Approach(self.limits)
        last = time.monotonic()
        ok = False
        try:
            while not self.stop_event.wait(self.PERIOD):
                now = time.monotonic()
                dt, last = min(0.2, now - last), now
                self.cycle_time = now
                reason = self.check_inputs(now)
                if reason:
                    self.end_reason = self.end_reason or reason
                    break
                follower = self.follower
                lost = follower.lost_for
                command = approach.step(dt, self.target_in_base(), follower.last is None or follower.last.state == 'seen',
                                        lost, self.points, now - self.scan_time)
                self.drive_node.publish_velocity(command.vx, command.vy, command.wz)
                self.say(command.text)
                if command.done:
                    ok = command.ok
                    self.end_reason = self.end_reason or command.text
                    break
            if ok:
                self.hold_until_arm_is_settled()
        except Exception as e:
            self.end_reason = f'error: {e}'
            self.node.get_logger().error(f'Driving failed: {e}')
        finally:
            self.driving = False             # no more watchdog
            self.stop_robot()
            self.looker.on_end = lambda reason: None
            self.looker.stop('driving ended')
            self.looker.on_end = self.looker_on_end
            self.looker.beyond = 0.0
            self.give_back_chassis()
            reason = self.end_reason or 'stopped'
            self.say('')
            self.on_end(reason, ok and reason == 'Arrived')
            after, self.after = self.after, None
            if after:
                after(reason, ok and reason == 'Arrived')

    def check_inputs(self, now):
        if now - self.follower.image_time > self.MAX_STALE:
            return 'no current camera image'
        if now - self.follower.pose_time > self.MAX_STALE:
            return 'no current odometry'
        if self.follower.target is None:
            return 'the position of the object is not known'
        if not self.looker.running:
            return 'the arm is not looking at the object any more'
        return ''

    def hold_until_arm_is_settled(self):
        """The robot stands; the arm gets a moment to reach the imaging position."""
        end = time.monotonic() + self.ARM_SETTLE
        while time.monotonic() < end and not self.stop_event.is_set():
            self.cycle_time = time.monotonic()
            self.drive_node.publish_velocity(0.0, 0.0, 0.0)
            if self.looker.settled:
                return
            self.say('Arrived, the arm settles')
            time.sleep(self.PERIOD)

    def stalled(self):
        self.end_reason = self.end_reason or 'the control loop stalled'
        self.stop_event.set()

    def say(self, text):
        if text != self.text:
            self.text = text
            self.on_text(text)
