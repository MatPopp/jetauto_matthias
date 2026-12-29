"""The speeds of drive/spot_driver.py, calculated and sent to the wheels in a process of its own.

Beside the camera and sensor messages of the panel a cycle of 0.05 s took 0.2 to 0.5 s (recorded 2026-12-29): the robot reacted
late, drove too far, and the watchdog stopped it in between. This process has a processor core to itself, and reads odometry
and lidar itself.

    process = DriveProcess().warm_up()
    process.start(drive, given, arm)        # a drive of spot_driver.py
    process.news(0.05)                      # [(text, passed, end)], waits so long at most. end: (arrived, reason) or None
    process.tell(given, arm)                # again and again: without it the wheels stop
    process.stop()

The chassis keeps the last speed it was sent. So zeros are sent when a drive ends, when nothing is heard from the panel for QUIET,
and when the panel is gone. If this process dies, the watchdog of the panel stops the wheels.
"""
import multiprocessing
import signal
import time
from collections import deque

import numpy as np

from jetauto_panel.drive import approach as ap
from jetauto_panel.drive.spot_driver import MAX_STALE

PERIOD = 0.05            # s, 20 cycles a second
QUIET = 0.5              # s without the panel: the wheels stop, it goes on when the panel is back
GONE = 3.0               # s without the panel: the drive ends
ARM_KEPT = 0.6           # s: the arm moves between a scan and what the panel says about it


class Wheels:
    """One drive after the other. No ROS: send(vx, vy, wz), and pose, points as the newest messages say."""

    def __init__(self, send, tell):
        self.send, self.tell = send, tell                    # tell(number, text, passed, end)
        self.pose, self.pose_at, self.points, self.scan_at = None, -1e9, None, -1e9
        self.arm = deque()                                   # (time, points)
        self.drive = None
        self.number = self.heard = self.last = 0.0
        self.given = None

    def message(self, what, number, drive, given, arm, now):
        self.heard = now
        if what == 'stop':
            if self.drive is not None:
                self.end(None)
            return
        if what == 'drive':
            self.drive, self.number, self.last = drive, number, now
        elif number != self.number:
            return
        self.given = given
        if arm is not None:
            self.arm.append((now, arm))
        while self.arm and now - self.arm[0][0] > ARM_KEPT:
            self.arm.popleft()

    def scan(self, points, now):
        if self.arm:
            points = ap.without_arm(points, np.vstack([a for _, a in self.arm]))
        self.points, self.scan_at = points, now

    def end(self, how):
        self.drive = None
        for _ in range(3):
            self.send(0.0, 0.0, 0.0)
        if how is not None:
            self.tell(self.number, '', self.passed, how)

    def cycle(self, now):
        drive = self.drive
        if drive is None:
            return
        self.passed = drive.passed
        dt, self.last = min(0.2, now - self.last), now
        if now - self.heard > GONE:
            return self.end((False, 'the panel did not answer'))
        if now - self.heard > QUIET:
            return self.send(0.0, 0.0, 0.0)
        if self.pose is None or now - self.pose_at > MAX_STALE:
            return self.end((False, 'no current odometry'))
        try:
            command = drive.step(now, dt, self.pose, self.points, now - self.scan_at, self.given)
        except Exception as e:
            self.end((False, f'driving failed: {type(e).__name__}: {e}'))
            raise
        self.passed = drive.passed
        if command.done:
            return self.end((command.ok, command.text))
        self.send(command.vx, command.vy, command.wz)
        self.tell(self.number, command.text, self.passed, None)


def main(pipe):
    signal.signal(signal.SIGINT, signal.SIG_IGN)             # Ctrl+C is for the panel
    import threading
    import traceback
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import LaserScan
    from jetauto_panel.tracking.object_tracker import OdomPose

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('spot_driver')
    publisher = node.create_publisher(Twist, '/controller/cmd_vel', 1)

    def send(vx, vy, wz):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = float(vx), float(vy), float(wz)
        publisher.publish(msg)

    wheels = Wheels(send, lambda *status: pipe.send(status))

    def on_odom(msg):
        pose = OdomPose.from_message(msg)
        wheels.pose, wheels.pose_at = (pose.x / 1000.0, pose.y / 1000.0, pose.yaw), time.monotonic()

    def on_scan(msg):
        wheels.scan(ap.lidar_points(msg.ranges, msg.angle_min, msg.angle_increment, max(msg.range_min, 0.1)), time.monotonic())
    node.create_subscription(Odometry, '/odom', on_odom, qos_profile_sensor_data)
    node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    pipe.send('ready')
    due = time.monotonic()
    try:
        while True:
            while pipe.poll(max(0.0, due - time.monotonic()) if wheels.drive is not None else 1.0):
                fresh = wheels.drive is None
                wheels.message(*pipe.recv(), time.monotonic())
                if fresh:
                    due = time.monotonic()
            due = max(due + PERIOD, time.monotonic())
            try:
                wheels.cycle(time.monotonic())
            except (EOFError, OSError):
                raise
            except Exception:
                traceback.print_exc()
    except (EOFError, OSError):                              # the panel is gone
        pass
    finally:
        for _ in range(3):
            send(0.0, 0.0, 0.0)
            time.sleep(0.02)


class DriveProcess:
    """In the panel."""

    def __init__(self, target=main):
        self.target, self.number = target, 0
        self.process = self.pipe = None

    def warm_up(self):
        self.pipe, other = multiprocessing.get_context('spawn').Pipe()
        self.process = multiprocessing.get_context('spawn').Process(target=self.target, args=(other,), daemon=True)
        self.process.start()
        other.close()                                        # else its end is not noticed
        return self

    def send(self, *message):
        try:
            self.pipe.send(message)
        except OSError:
            pass                                             # news() says so

    def start(self, drive, given, arm):
        if self.process is None or not self.process.is_alive():
            self.warm_up()
        self.number += 1
        self.send('drive', self.number, drive, given, arm)

    def tell(self, given, arm):
        self.send('go on', self.number, None, given, arm)

    def stop(self):
        self.send('stop', self.number, None, None, None)

    def news(self, seconds):
        """[(text, passed, end)] of the drive that was started last."""
        found, until = [], time.monotonic() + seconds
        try:
            while self.pipe.poll(max(0.0, until - time.monotonic())):
                status = self.pipe.recv()
                if status != 'ready' and status[0] == self.number:
                    found.append(tuple(status[1:]))
                    if status[3] is not None:
                        break
        except (EOFError, OSError):
            found.append(('', False, (False, 'the drive process has ended')))
        return found

    def close(self):
        if self.pipe is not None:
            self.pipe.close()                                # it sends zeros and ends
            self.process.join(2.0)
            self.pipe = self.process = None
