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
from dataclasses import replace

import numpy as np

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

    def drive_up(self, via, goal, passing, known=(), cancelled=lambda: False, say=lambda text: None):
        """In one go to a place right in front of something, facing it, past `via`: from there on it stands right.

        via: (x, y) in odom, metres. goal() -> ((x, y), yaw, ahead, hold), asked again and again: the place in odom, what it
        drives up to begins `ahead` m before the robot's middle now (behind that the lidar sees no obstacle), hold: does
        not end there yet. passing(): called once when `via` is passed. known: obstacles until then, (n, 2) in odom."""
        limits = replace(navigate.LIMITS, settle=0.0)
        navigator = navigate.Navigator(limits, face=goal()[1], known=known, via=via)

        def step(now, dt, pose):
            place, navigator.face, ahead, navigator.hold = goal()
            points, before = self.lidar.points, navigator.via
            if points is not None and before is None:
                points = np.asarray(points, float).reshape(-1, 2)
                points = points[points[:, 0] < ahead]
            command = navigator.step(dt, (pose.x / 1000.0, pose.y / 1000.0, pose.yaw), place, points,
                                     now - self.lidar.scan_time, now)
            if before is not None and navigator.via is None:
                navigator.seen = {}                     # it may have seen what it drives up to
                passing()
            if command.text != self.text and not command.done:
                self.text = command.text
                say(command.text)
            return command
        return self.loop(step, cancelled)

    def straight(self, distance, cancelled=lambda: False, say=lambda text: None, quick=False):
        """Drives `distance` metres straight ahead, negative: back, as long as the lidar sees it free.
        quick: speeds up and brakes smoothly instead of SLOW all the way."""
        limits, way = navigate.LIMITS, math.copysign(1.0, distance)
        start, end = self.odometry.pose, time.monotonic() + abs(distance) / self.SLOW + 3.0
        axis = ap.Axis(limits.a_max, limits.jerk)
        say(f'{"Backing off" if distance < 0 else "Driving"} {abs(distance) * 100:.0f} cm ...')

        def step(now, dt, pose):
            if self.lidar.points is None or now - self.lidar.scan_time > limits.lidar_max_age:
                return ap.Command(text='no current lidar data', done=True)
            to_go = abs(distance) - math.hypot(pose.x - start.x, pose.y - start.y) / 1000.0
            if to_go <= 0:
                return ap.Command(text='Arrived', done=True, ok=True)
            if now > end:
                return ap.Command(text='it does not move', done=True)
            free = ap.clearance(ap.without_robot(self.lidar.points), (way, 0.0), None, limits)[0]
            if free <= limits.stop_gap + 0.01:
                return ap.Command(text=f'something is {"behind" if distance < 0 else "in front of"} the robot', done=True)
            if not quick:
                return ap.Command(vx=way * self.SLOW)
            wanted = min(limits.v_max, math.sqrt(2 * limits.brake_v * to_go), ap.stopping_speed(free, limits))
            return ap.Command(vx=way * max(limits.v_min, axis.step(wanted, dt)))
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
