"""Drives to a spot in the odom frame with drive/navigate.py: odometry and lidar, no camera.

    driver = SpotDriver(drive_node, drive_widget, odometry, lidar)
    ok, reason = driver.drive((x, y), cancelled)         # blocks until it has ended; metres

odometry: the ObjectFollower (pose, pose_time), lidar: the ApproachDriver (points, scan_time). It ends arrived, when
cancelled() is True, with a touched joystick, without odometry or lidar, or as drive/navigate.py says. Joysticks and
watchdog: drive/takeover.py, as for "Move Here".
"""
import time

from jetauto_panel.drive import navigate
from jetauto_panel.drive.takeover import JOYSTICK, Takeover


class SpotDriver(Takeover):
    PERIOD = 0.05
    WATCHDOG = 0.4       # s, the path search takes a moment on a busy computer
    MAX_STALE = 0.5      # s without odometry

    def __init__(self, drive_node, drive_widget, odometry, lidar):
        super().__init__(drive_node, drive_widget)
        self.odometry, self.lidar = odometry, lidar
        self.text = ''

    def drive(self, spot, cancelled=lambda: False, say=lambda text: None):
        interrupted = []
        self.take_chassis(lambda: interrupted.append(True))
        navigator = navigate.Navigator()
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
