"""Drives to a spot in the odom frame with drive/navigate.py: odometry and lidar, no camera.

    driver = SpotDriver(drive_node, drive_widget, odometry, lidar)
    ok, reason = driver.drive((x, y), cancelled)         # blocks until it has ended; metres

odometry: the ObjectFollower (pose, pose_time), lidar: the ApproachDriver (points, scan_time). It ends arrived, when
cancelled() is True, with a touched joystick, without odometry or lidar, or as drive/navigate.py says. Joysticks and
watchdog: drive/takeover.py, as for "Move Here".
"""
import math
import time

import numpy as np

from jetauto_panel.drive import navigate
from jetauto_panel.drive.takeover import JOYSTICK, Takeover


class SpotDriver(Takeover):
    PERIOD = 0.05
    WATCHDOG = 0.4       # s, the path search takes a moment on a busy computer
    MAX_STALE = 0.5      # s without odometry
    BACK_SPEED = 0.06    # m/s

    def __init__(self, drive_node, drive_widget, odometry, lidar):
        super().__init__(drive_node, drive_widget)
        self.odometry, self.lidar = odometry, lidar
        self.text = ''

    def drive(self, spot, cancelled=lambda: False, say=lambda text: None, object_there=False):
        """object_there: the spot is an object to be gripped, the lidar may see it there."""
        interrupted = []
        self.take_chassis(lambda: interrupted.append(True))
        navigator = navigate.Navigator(object_at=spot if object_there else None)
        last = time.monotonic()
        try:
            while True:
                time.sleep(self.PERIOD)
                now = time.monotonic()
                dt, last = min(0.2, now - last), now
                self.cycle_time = now
                if cancelled():
                    return False, 'stopped'
                if interrupted:
                    return False, JOYSTICK
                pose = self.odometry.pose
                if pose is None or now - self.odometry.pose_time > self.MAX_STALE:
                    return False, 'no current odometry'
                command = navigator.step(dt, (pose.x / 1000.0, pose.y / 1000.0, pose.yaw), spot, self.lidar.points,
                                         now - self.lidar.scan_time, now)
                self.cycle_time = time.monotonic()
                if command.done:
                    return command.ok, command.text
                self.drive_node.publish_velocity(command.vx, command.vy, command.wz)
                if command.text != self.text:
                    self.text = command.text
                    say(command.text)
        finally:
            self.give_back_chassis()

    def back(self, distance, cancelled=lambda: False, say=lambda text: None):
        """Drives `distance` metres straight back, if the lidar sees it free. Returns (arrived, reason)."""
        interrupted = []
        self.take_chassis(lambda: interrupted.append(True))
        limits = navigate.LIMITS
        start, end = self.odometry.pose, time.monotonic() + distance / self.BACK_SPEED + 3.0
        say(f'Backing off {distance * 100:.0f} cm ...')
        try:
            while True:
                time.sleep(self.PERIOD)
                now = self.cycle_time = time.monotonic()
                pose = self.odometry.pose
                if cancelled():
                    return False, 'stopped'
                if interrupted:
                    return False, JOYSTICK
                if pose is None or now - self.odometry.pose_time > self.MAX_STALE:
                    return False, 'no current odometry'
                if self.lidar.points is None or now - self.lidar.scan_time > limits.lidar_max_age:
                    return False, 'no current lidar data'
                if math.hypot(pose.x - start.x, pose.y - start.y) / 1000.0 >= distance:
                    return True, 'Arrived'
                if now > end:
                    return False, 'it does not move'
                points = np.asarray(self.lidar.points, float).reshape(-1, 2)
                points = points[(np.abs(points[:, 0]) > 0.15) | (np.abs(points[:, 1]) > 0.13)]     # not itself
                if navigate.ap.clearance(points, (-1.0, 0.0), None, limits)[0] <= limits.stop_gap + 0.01:
                    return False, 'something is behind the robot'
                self.drive_node.publish_velocity(-self.BACK_SPEED, 0.0, 0.0)
        finally:
            self.give_back_chassis()
