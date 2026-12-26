"""Drives to a spot in the odom frame with drive/navigate.py: odometry and lidar, no camera.

    driver = SpotDriver(drive_node, drive_widget, odometry, lidar)
    ok, reason = driver.drive((x, y), cancelled)         # blocks until it has ended; metres
    ok, reason = driver.straight(-0.05, cancelled)       # 5 cm back

odometry: the ObjectFollower (pose, pose_time), lidar: the ApproachDriver (points, scan_time). It ends arrived, when
cancelled() is True, with a touched joystick, without odometry or lidar, or as drive/navigate.py says. Joysticks and
watchdog: drive/takeover.py, as for "Move Here".
"""
import math
import time

from jetauto_panel.drive import approach as ap
from jetauto_panel.drive import navigate
from jetauto_panel.drive.takeover import JOYSTICK, Takeover


class SpotDriver(Takeover):
    PERIOD = 0.05
    WATCHDOG = 0.4       # s, the path search takes a moment on a busy computer
    MAX_STALE = 0.5      # s without odometry
    SLOW = 0.06          # m/s, straight()

    def __init__(self, drive_node, drive_widget, odometry, lidar):
        super().__init__(drive_node, drive_widget)
        self.odometry, self.lidar = odometry, lidar
        self.text = ''

    def drive(self, spot, cancelled=lambda: False, say=lambda text: None, object_there=False):
        """object_there: the spot is an object to be gripped, the lidar may see it there."""
        navigator = navigate.Navigator(object_at=spot if object_there else None)

        def step(now, dt, pose):
            command = navigator.step(dt, (pose.x / 1000.0, pose.y / 1000.0, pose.yaw), spot, self.lidar.points,
                                     now - self.lidar.scan_time, now)
            if command.text != self.text and not command.done:
                self.text = command.text
                say(command.text)
            return command
        return self.loop(step, cancelled)

    def straight(self, distance, cancelled=lambda: False, say=lambda text: None):
        """Drives `distance` metres straight ahead, negative: back, as long as the lidar sees it free."""
        limits, way = navigate.LIMITS, math.copysign(1.0, distance)
        start, end = self.odometry.pose, time.monotonic() + abs(distance) / self.SLOW + 3.0
        say(f'{"Backing off" if distance < 0 else "Driving"} {abs(distance) * 100:.0f} cm ...')

        def step(now, dt, pose):
            if self.lidar.points is None or now - self.lidar.scan_time > limits.lidar_max_age:
                return ap.Command(text='no current lidar data', done=True)
            if math.hypot(pose.x - start.x, pose.y - start.y) / 1000.0 >= abs(distance):
                return ap.Command(text='Arrived', done=True, ok=True)
            if now > end:
                return ap.Command(text='it does not move', done=True)
            if ap.clearance(ap.without_robot(self.lidar.points), (way, 0.0), None, limits)[0] <= limits.stop_gap + 0.01:
                return ap.Command(text=f'something is {"behind" if distance < 0 else "in front of"} the robot', done=True)
            return ap.Command(vx=way * self.SLOW)
        return self.loop(step, cancelled)

    def loop(self, step, cancelled):
        """Sends the speeds of step(now, dt, pose) -> Command until it is done. Returns (arrived, reason)."""
        interrupted = []
        self.take_chassis(lambda: interrupted.append(True))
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
                command = step(now, dt, pose)
                self.cycle_time = time.monotonic()
                if command.done:
                    return command.ok, command.text
                self.drive_node.publish_velocity(command.vx, command.vy, command.wz)
        finally:
            self.give_back_chassis()
