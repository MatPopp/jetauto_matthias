"""What "Grip" and "Grip Object" do if the arm cannot reach the object from here, or it is too far beside where gripping
works best: drive there and look again.

    grip_widget.drive_closer = DriveCloser(grip_widget, spot_driver, follower)

The robot drives until the object is where the camera looks in the imaging position (drive/spot_driver.py, around
obstacles), or backs off if it is too near. Then a new image is taken and the same object is planned again. This is
tried once. If the robot cannot move but the arm reaches the object, it is gripped from here. It runs inside the grip action:
STOP ends it, a touched joystick too.
"""
import math
import time

import numpy as np

from jetauto_panel.arm.mover import Refused
from jetauto_panel.drive import navigate
from jetauto_panel.drive.approach import GOAL
from jetauto_panel.grip.action import Action
from jetauto_panel.grip.grip_object import object_at
from jetauto_panel.grip.plan import is_flat, is_level
from jetauto_panel.tracking import object_tracker as tracking

BESIDE = 35.0            # mm from the best place to grip: farther beside it gripping is unreliable (missed at 46)
NEARER = 0.025           # m nearer than the imaging spot something flat has to be: only there the gripper can stand straight down,
EXACT = 0.006            # so far beside at most (it is a stretch of 5 - 13 mm)
TRIES = 2                # drives until something flat lies there
TOO_NEAR = 0.02          # m nearer than the imaging spot: back off first


def beside(plan):
    """How far the grip is from where gripping works best, mm. Something flat may also lie nearer."""
    best = min(max(plan.top[0], 1000 * (GOAL[0] - NEARER * is_flat(plan))), 1000 * GOAL[0])
    return math.hypot(plan.top[0] - best, plan.top[1] - 1000 * GOAL[1])


def nearer(plan):
    """m. Only what the fingers close on forward and back needs it: to left and right they are level at any tilt."""
    return NEARER if is_flat(plan) and abs(math.cos(math.radians(plan.closing_deg))) > 0.3 else 0.0


class DriveCloser(Action):
    NOT_DONE = 'Not gripped'

    def __init__(self, grip_widget, driver, follower):
        super().__init__(follower, grip_widget)
        self.driver, self.follower = driver, follower

    def wanted(self, plan):
        return bool(plan.problem) or beside(plan) > BESIDE or not is_level(plan)

    def __call__(self, plan, tries=1):
        """The plan for the same object after driving there. Raises Refused with the reason if there is none."""
        grip = self.grip
        self.taken_over = False
        if self.follower.pose is None or self.follower.K is None:
            if not plan.problem:
                return plan
            raise Refused(f'The arm cannot reach it from here ({plan.problem}) and there is no odometry to drive')
        target = tracking.Target(plan.top, self.follower.pose)
        grip.say('Out of reach: driving closer ...' if plan.problem else 'It is flat: moving to where the gripper is level ...'
                 if beside(plan) <= BESIDE else f'{beside(plan) / 10:.0f} cm beside the best place to grip: moving there ...')
        if not grip.arm_waits_near_imaging():
            grip.go_imaging()
        try:
            self.after_drive(*self.drive(target, nearer(plan)))
        except Refused as e:
            if plan.problem or self.taken_over:
                raise
            grip.node.get_logger().info(f'Grip: {e}. Gripping from here')
            self.arrived_at = time.monotonic()
            self.wait_until_still()
        grip.find_grips()
        if not grip.plans:
            raise Refused('Drove closer, but no object was found in the image')
        index = object_at(grip, self.follower, target.in_base(self.follower.pose))
        grip.select.value = index
        plan = grip.plans[index]
        if tries < TRIES and is_flat(plan) and (plan.problem or not is_level(plan)) and not self.taken_over:
            return self(plan, tries + 1)
        if plan.problem:
            raise Refused(f'Drove closer, but the arm still cannot reach it: {plan.problem}')
        return plan

    def drive(self, target, near=0.0):
        """Returns (arrived, reason). near: at the end so many m nearer, so that the gripper can stand straight down."""
        if not near:
            return self.drive_to(target)
        ahead, left = np.array(target.in_base(self.follower.pose)[:2]) / 1000.0
        if math.dist((ahead, left), (GOAL[0] - near, GOAL[1])) > BESIDE / 1000.0:
            ok, reason = self.drive_to(target)
            if not ok:
                return ok, reason
            ahead = target.in_base(self.follower.pose)[0] / 1000.0
        way = ahead - (GOAL[0] - near)
        if abs(way) <= EXACT:
            return True, 'Arrived'
        return self.driver.straight(way, self.grip.mover.stop_event.is_set, self.grip.say)

    def drive_to(self, target):
        cancelled = self.grip.mover.stop_event.is_set
        point = target.in_base(self.follower.pose)
        near = navigate.STAND - math.hypot(point[0], point[1]) / 1000.0
        if near > TOO_NEAR:
            ok, reason = self.driver.straight(-near, cancelled, self.grip.say)
            if not ok:
                return ok, reason
        return self.driver.drive(target.metres, cancelled, self.grip.say, object_there=True)
