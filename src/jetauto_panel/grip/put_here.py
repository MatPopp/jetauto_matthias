""""Put down here": drive to a spot on the floor and set the held object down there.

    put_here = PutHere(grip_widget, spot_driver, odometry)
    put_here.start(spot)          # tracking/click_target.py: Spot, seen from where the robot stands now

The spot must be on the floor. Its place is kept in the odom frame. If the arm reaches it from here, the object is set
down at once; otherwise the robot drives there (drive/spot_driver.py, around obstacles) while the arm keeps the camera
on the spot (arm/looker.py, as for "Move Here"), and sets it down. The object is turned relative to the robot as it was when gripped, or as the field
"Put down at angle" says. It runs as a grip action: STOP ends it, and nothing else can use the arm meanwhile.
"""
import math
import time

import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.mover import Refused, Stopped
from jetauto_panel.drive import navigate
from jetauto_panel.drive.takeover import JOYSTICK
from jetauto_panel.grip.action import Action
from jetauto_panel.grip.plan import plan_place
from jetauto_panel.tracking import click_target
from jetauto_panel.tracking import object_tracker as tracking

ON_FLOOR = 35.0          # mm the depth reading of the spot may be above the floor


def check_spot(spot, floor_z):
    """Raises Refused if an object cannot be put down at this spot."""
    if spot.source == click_target.NONE or spot.point is None:
        raise Refused('That is not a place on the floor')
    if spot.source == click_target.DEPTH and spot.point[2] > floor_z + ON_FLOOR:
        raise Refused(f'The spot is {(spot.point[2] - floor_z) / 10:.0f} cm above the floor: only the floor works')
    if math.hypot(spot.point[0], spot.point[1]) > 1000 * navigate.ap.MAX_DISTANCE:
        raise Refused(f'The spot is more than {navigate.ap.MAX_DISTANCE:.0f} m away')


class PutHere(Action):
    def __init__(self, grip_widget, driver, odometry, looker):
        super().__init__(odometry)
        self.grip, self.driver, self.looker = grip_widget, driver, looker
        self.taken_over = False

    def start(self, spot):
        """Raises Refused with the reason if it cannot start."""
        if self.grip.held is None:
            raise Refused('There is nothing in the gripper')
        check_spot(spot, self.grip.floor_z())
        if self.odometry.pose is None:
            raise Refused('No odometry')
        target = tracking.Target(spot.point, self.odometry.pose)
        self.last_text, self.taken_over = '', False
        if not self.grip.run('Put down here', lambda: self.work(target)):
            raise Refused('The arm is busy')

    def work(self, target):
        try:
            self.put(target)
        except Stopped:
            self.say('stopped')
            raise
        except Exception as e:
            self.say(str(e))
            raise
        else:
            self.say('put down at the spot')

    def put(self, target):
        grip = self.grip
        grip.mover.start()
        if not grip.is_holding():
            raise Refused(f'Nothing to put down: {grip.empty_reason}')
        plan = self.plan(target)
        if plan.problem:
            point = target.in_base(self.odometry.pose)
            if math.hypot(point[0], point[1]) < 1000 * navigate.STAND:
                raise Refused(f'The arm cannot put it there ({plan.problem.replace(" and take a new image", "")}). '
                              'Back off and try again')
            ok, reason = self.look_and_drive(target)
            grip.mover.check_stop()
            if not ok:
                self.taken_over = reason == JOYSTICK
                raise Refused(f'Not put down, the drive ended: {reason}')
            grip.mover.started = False          # the arm has been moved by the looker
            grip.mover.start()
            self.arrived_at = time.monotonic()
            self.wait_until_still()
            plan = self.plan(target)
            if plan.problem:
                raise Refused(f'Arrived, but the arm cannot put it there: {plan.problem}')
        self.say('Putting down ...')
        grip.set_down(plan)

    def look_and_drive(self, target):
        """Drives to the spot while the camera stays on it. Returns (arrived, reason)."""
        grip, looker = self.grip, self.looker
        self.clear_the_way(target)
        on_end, ended = looker.on_end, []
        self.odometry.aim_at(target)            # the camera picture shows it, by odometry alone
        looker.on_end = ended.append
        try:
            looker.start(inside_grip=True)
            spot = (target.point[0] / 1000.0, target.point[1] / 1000.0)
            ok, reason = self.driver.drive(spot, lambda: grip.mover.stop_event.is_set() or bool(ended), self.say)
            if ended and not grip.mover.stop_event.is_set():
                ok, reason = False, f'the arm stopped looking ({ended[0]})'
            return ok, reason
        finally:
            looker.stop('driving ended')
            looker.on_end = on_end
            self.odometry.stop()
            grip.joints.pause()                 # the looker has given the sliders back, the action goes on

    def clear_the_way(self, target):
        """The looker moves the servos straight to their aim. If that would touch something (a low arm), lift first."""
        grip = self.grip
        start = np.array(grip.mover.arm, float)
        goal = start.copy()
        if self.odometry.K is not None:
            goal[:4] = geo.look_at(target.in_base(self.odometry.pose), self.odometry.K,
                                   grip.config['imaging_pose'][:4], start=start[:4])[0]
        reach = geo.tip_offset(geo.pulse_to_opening(grip.mover.gripper))[0]
        for share in np.linspace(0, 1, 15)[1:]:
            margin = 0.0 if share < 0.4 else 3.0
            if geo.collision(start + (goal - start) * share, reach, grip.floor_z(), margin, margin):
                self.say('Lifting the object ...')
                grip.travel(grip.config['imaging_pose'], geo.pulse_to_opening(grip.mover.gripper), exact=False)
                return

    def plan(self, target):
        """The way down to the spot, seen from where the robot stands now."""
        grip = self.grip
        point = target.in_base(self.odometry.pose)
        angle = grip.put_angle.value
        return plan_place(grip.held, np.array(point[:2]), grip.config['correction_mm'],
                          closing_deg=None if angle is None else angle % 180, wrist=grip.mover.arm[4])
