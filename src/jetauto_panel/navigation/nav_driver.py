#!/usr/bin/env python3
# encoding: utf-8
""""Move to pose": the robot drives to an arrow of the 2D map (feature_definitions/move_to_pose.md).

Nav2 plans and steers. Close to the pose, this class takes over and drives straight onto it (final_step.py). The relay (nav_relay.py) alone talks to the wheels. This class sends the goal and at the same
moment moves the arm to the travel pose, keeps the arm for the whole drive and tells the relay 10 times a second how
fast it may drive (heartbeat). No ROS in here: Nav2 and the heartbeat are behind `nav` (nav_client.NavClient).

It ends (heartbeat off and the robot stopped first, always):
  arrived | STOP | stop() ("Stop" beside the map, keyboard driving) | a touch of a drive joystick | the mapping ends |
  no lidar data | Nav2 or the relay has ended | Nav2 gives up far from it | something in the way of the final step |
  the arm does not get there | any error.
A closed browser does not end it.
"""
import math
import threading
import time

import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.drive import approach as ap
from jetauto_panel.drive.takeover import JOYSTICK, Takeover
from jetauto_panel.grip.plan import arm_and_object, safe_way
from jetauto_panel.navigation import final_step as final
from jetauto_panel.navigation.map_files import Refused
from jetauto_panel.navigation.map_source import MAP
from jetauto_panel.navigation.mapping_services import RUNNING

FAST = 1.0               # m/s for the relay: as fast as Nav2 asks
SLOW = 0.1               # m/s while the arm is on its way to the travel pose
ARRIVED = 'arrived'      # as nav_client.ARRIVED


class NavDriver(Takeover):
    PERIOD = 0.1             # s, the heartbeat
    FINAL_PERIOD = 0.05      # s, while it drives the final step
    HAND_OVER = 0.2          # s after Nav2's goal is cancelled until it surely sends nothing more
    DITHERING = 5.0          # s near the pose without coming nearer: as if Nav2 had given up
    WATCHDOG = 0.5           # s without a cycle: zero speed
    NAME = 'Move to pose'

    def __init__(self, drive_node, drive_widget, nav, services, mapping, source, grip_widget, follower, travel_pose,
                 drawn_in, busy=()):
        """travel_pose: servos 1 - 5 while driving. drawn_in(): the frame the poses were drawn in.
        busy: (function, reason): refuses while the function returns True."""
        super().__init__(drive_node, drive_widget)
        self.nav, self.services, self.mapping, self.source = nav, services, mapping, source
        self.grip_widget, self.follower, self.travel_pose = grip_widget, follower, travel_pose
        self.arm_pose = travel_pose        # of this drive
        self.drawn_in, self.busy_checks = drawn_in, busy
        self.lock = threading.RLock()
        self.running = False
        self.pose = None
        self.final = None                  # the final step while it runs
        self.final_from = self.cycled = 0.0
        self.nearest, self.nearer_at = math.inf, 0.0       # to the pose, and when that last got less
        self.text = ''
        self.arrived = False               # the newest drive has reached its pose
        self.arm_moving = False            # by this drive
        self.arm_problem = ''
        self.release = threading.Event()   # gives the arm back
        self.closed = threading.Event()
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    # ------------------------------------------------------------------ for the user interface

    def move(self, pose, arm=None):
        """Drives to the pose (x, y, yaw in the map). Raises Refused. Another pose may follow while it drives.
        arm: servos 1 - 5 while driving, if not the travel pose."""
        with self.lock:
            self.check(pose)
            if not self.running:
                self.arm_problem = ''
                self.arm_pose = self.travel_pose if arm is None else tuple(arm)
                self.take_the_arm()
                self.running = True
                self.take_chassis(lambda: self.stop(JOYSTICK))
            self.pose, self.final, self.arrived = pose, None, False
            self.nearest, self.nearer_at = math.inf, time.monotonic()
            self.nav.send(pose)
            self.text = f'Driving to {pose.name}'
            self.beat()

    def stop(self, reason='stopped', wait=False):
        """wait: until the arm is free, for who wants it next."""
        running = self.running
        self.finish(reason)
        if wait and running and self.mapping.mode != '3D':
            end = time.monotonic() + 2.0
            while self.grip_widget.busy.locked() and time.monotonic() < end:
                time.sleep(0.01)

    def avoid(self, outlines):
        """Low things for the next drives, as nav_client.NavClient.avoid."""
        self.nav.avoid(outlines)

    def close(self):
        self.stop('the panel ends')
        self.closed.set()

    @property
    def route(self):
        return self.nav.route if self.running else []

    def status(self):
        left = self.left_text()
        return self.text + (f', {left}' if left else '')

    def left_text(self):
        left = None
        if self.running:
            left = self.final.left if self.final else self.nav.left
        return f'{left:.1f} m to go' if left is not None else ''

    # ------------------------------------------------------------------ start

    def check(self, pose):
        if self.mapping.state != RUNNING:
            raise Refused('Please start a mapping first: without one the robot does not know where it is')
        if self.drawn_in() != MAP:
            raise Refused('This pose was not drawn into the map of a mapping')
        if not self.source.has_scan():
            raise Refused('No lidar data, it does not drive without it')
        problem = self.services.problem()
        if problem:
            raise Refused(problem)
        if not self.nav.ready():
            raise Refused('Nav2 is not ready yet, please try again in a moment')
        if not self.running:
            for busy, reason in self.busy_checks:
                if busy():
                    raise Refused(reason)

    def take_the_arm(self):
        """Starts the arm to the travel pose and keeps it until the drive ends. Raises Refused."""
        self.release = release = threading.Event()
        if self.mapping.mode == '3D':          # the mapping holds it there already
            return
        grip = self.grip_widget
        if grip.busy.locked():                 # before run(): that would end what else drives
            raise Refused('The arm is busy')
        self.arm_moving = True

        def action():
            try:
                grip.hovering = None
                grip.mover.start()
                opening = geo.pulse_to_opening(grip.mover.gripper)
                # Holding something: only if the way there is free with it. Else the arm stays where it is
                way = safe_way(grip.mover.arm, self.arm_pose, grip.config['imaging_pose'], opening, grip.floor_z())
                if way is not None:
                    grip.travel(self.arm_pose, opening, exact=False)
                elif grip.held is None:
                    self.arm_problem = 'there is no free way for the arm to the travel pose, lift it first'
                self.arm_moving = False
                release.wait()
            except Exception as e:
                self.arm_problem = f'the arm did not get there ({str(e) or type(e).__name__})'
                raise
            finally:
                self.arm_moving = False

        if not grip.run(self.NAME, action):
            self.arm_moving = False
            raise Refused('The arm is busy')

    # ------------------------------------------------------------------ while it drives

    def arm_points(self):
        """For the relay: (n, 3) points on the arm and on what it holds, base_link, mm."""
        pulses = [self.follower.pulses]
        if self.arm_moving:
            pulses += [self.grip_widget.mover.arm, np.array(self.arm_pose, float)]
        points = [arm_and_object(self.grip_widget.held, p) for p in pulses if p is not None]
        return np.vstack(points) if points else np.zeros((0, 3))

    def beat(self):
        top = 0.0 if not self.running else SLOW if self.arm_moving else FAST
        self.nav.beat([top, *self.arm_points().ravel()])

    def loop(self):
        while not self.closed.wait(self.FINAL_PERIOD if self.final and self.running else self.PERIOD):
            try:
                with self.lock:
                    reason = (self.reason_to_end() or self.towards_the_pose()) if self.running else ''
                    if not reason and self.mapping.state == RUNNING:
                        self.cycle_time = time.monotonic()
                        self.beat()            # also while standing: the lidar picture without the arm
                if reason:
                    self.finish(reason)
            except Exception as e:
                self.finish(f'error: {e}')

    def reason_to_end(self):
        if self.mapping.state != RUNNING:
            return 'the mapping has ended'
        if self.arm_problem:
            return self.arm_problem
        if not self.source.has_scan():
            return 'no lidar data'
        return self.services.problem()

    def place(self):
        """(x, y, yaw) of the robot in the map, None if unknown."""
        m = self.source.robot(MAP)
        return None if m is None else (float(m[0][3]), float(m[1][3]), math.atan2(m[1][0], m[0][0]))

    def lidar(self):
        scan = self.source.scan
        points = ap.lidar_points(scan.ranges, scan.angle_min, scan.angle_increment, max(scan.range_min, 0.1))
        return ap.without_arm(ap.without_robot(points), self.arm_points())

    def towards_the_pose(self):
        """Watches Nav2, takes over close to the pose and drives the final step. Returns why it ends, or ''."""
        now, robot = time.monotonic(), self.place()
        dt, self.cycled = min(0.2, now - self.cycled), now
        goal = (self.pose.x, self.pose.y, self.pose.yaw)
        if self.final is None:
            status = self.nav.status()
            if robot is None:
                return status or ''
            route = self.nav.route
            length = sum(math.dist(a, b) for a, b in zip(route, route[1:])) if route else None
            (x, y), _ = final.offset(robot, goal)
            if status == ARRIVED and math.hypot(x, y) <= final.CLOSE:
                length = math.hypot(x, y)              # Nav2 has driven there, its path is done
            distance = math.hypot(x, y)
            if distance < self.nearest - 0.03 or distance > final.CLOSE_IF_STUCK:
                self.nearest, self.nearer_at = min(distance, self.nearest), now
            stuck = bool(status) and status != ARRIVED or now - self.nearer_at > self.DITHERING
            if not final.can_take_over(robot, goal, self.lidar(), length, stuck):
                return status or ''
            self.nav.cancel()
            self.final, self.final_from = final.FinalStep(goal), now + self.HAND_OVER
            return ''
        if robot is None:
            return 'the place of the robot is not known'
        if now < self.final_from:
            return ''
        self.nav.drive(*self.final.step(dt, robot))
        if not self.final.done:
            return ''
        return ARRIVED if self.final.ok else \
            f'{self.final.left * 100:.0f} cm short of the pose, something is in the way of the last bit'

    def stalled(self):
        self.finish('the control loop stalled')

    def finish(self, reason):
        with self.lock:
            if not self.running:
                return
            self.text = f'Arrived at {self.pose.name}' if reason == ARRIVED else f'{self.NAME} stopped: {reason}'
            self.arrived = reason == ARRIVED
            self.running = self.driving = False
            self.beat()                        # speed 0: the relay lets nothing through any more
            self.nav.cancel()
            self.give_back_chassis()           # sends zeros itself, also if the relay is gone
            if reason != ARRIVED and self.arm_moving:
                self.grip_widget.mover.stop_event.set()
            self.release.set()
