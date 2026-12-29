"""What the actions that use arm and chassis share.

Action: telling how it goes and ends, and what follows a drive ("Grip Object", driving closer, everything below).
PutAction: carrying the held object to a clicked spot ("Put down here", grip/put_here.py).
"""
import math
import time

import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.mover import Refused, Stopped
from jetauto_panel.drive import navigate
from jetauto_panel.drive.takeover import JOYSTICK
from jetauto_panel.grip.plan import way_is_free
from jetauto_panel.tracking import object_tracker as tracking


class Action:
    SETTLE = 0.15            # s the robot has to stand still (the odometry twist is checked as well)
    NOT_DONE = 'Not done'    # begins the message if a drive fails

    def __init__(self, odometry, grip_widget=None):
        """odometry: the ObjectFollower (pose, twist)."""
        self.odometry, self.grip = odometry, grip_widget
        self.on_text = lambda text: None       # what is happening / how it ended
        self.last_text = ''                    # how the newest one ended, for who asks later
        self.taken_over = False                # a joystick was touched while it drove
        self.arrived_at = None

    def say(self, text):
        self.last_text = text
        self.on_text(text)

    def after_drive(self, ok, reason):
        """After a drive of the SpotDriver: raises Stopped or Refused if it failed, else waits until the robot stands."""
        self.check_drive(ok, reason)
        self.arrived_at = time.monotonic()
        self.wait_until_still()

    def check_drive(self, ok, reason):
        self.grip.mover.check_stop()
        if not ok:
            self.taken_over = reason == JOYSTICK
            raise Refused(f'{self.NOT_DONE}, the drive ended: {reason}')

    def wait_until_still(self):
        end = time.monotonic() + 3.0
        # Counted from the arrival: moving the arm took part of that time already
        since = time.monotonic() - self.arrived_at if self.arrived_at else 0.0
        time.sleep(max(0.0, self.SETTLE - since))
        while time.monotonic() < end:
            twist = getattr(self.odometry, 'twist', None)
            if twist is None or max(abs(twist[0]), abs(twist[1])) < 3.0 and abs(twist[2]) < 0.02:
                return
            time.sleep(0.03)
        raise Refused('The robot does not stand still')


class PutAction(Action):
    """Carries the held object to a spot: at once if the arm reaches it, else the robot drives there first while the
    camera stays on the spot. Runs as a grip action: STOP ends it, and nothing else can use the arm meanwhile.

    A kind of putting brings NAME, DONE, check(spot) and plan(target), and what else it does in another way: place_of,
    before_drive, approach, drive, release.
    """
    NAME = DONE = ''
    NOT_DONE = 'Not put down'
    SEEN = 'seen enough'     # reason for ending the looker on the way, the drive goes on

    def __init__(self, grip_widget, driver, odometry, looker):
        super().__init__(odometry, grip_widget)
        self.driver, self.looker = driver, looker

    def check(self, spot):
        """Raises Refused if the object cannot be put there."""

    def place_of(self, spot):
        """(x, y, z) in base_link that is kept in the odom frame and looked at on the way."""
        return spot.point

    def plan(self, target):
        """GripPlan: the way to put it there, seen from where the robot stands now."""
        raise NotImplementedError

    def start(self, spot):
        """spot: tracking/click_target.py. Raises Refused with the reason if it cannot start."""
        if self.grip.held is None:
            raise Refused('There is nothing in the gripper')
        self.check(spot)
        if self.odometry.pose is None:
            raise Refused('No odometry')
        target = tracking.Target(self.place_of(spot), self.odometry.pose)
        self.last_text, self.taken_over = '', False
        if not self.grip.run(self.NAME, lambda: self.work(target)):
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
            self.say(self.DONE)

    def put(self, target):
        grip = self.grip
        grip.mover.start()
        if not grip.is_holding():
            raise Refused(f'Nothing to put down: {grip.empty_reason}')
        timed = grip.mover.timing.measure       # how long each part takes: in the timing line of the panel
        plan = None
        if not self.surely_too_far(target):
            with timed('first plan'):
                plan = self.plan(target)
        if plan is None or plan.problem:
            with timed('where to stand'):
                self.before_drive(plan, target)
            self.approach(target)
            grip.mover.started = False          # the arm has been moved by the looker
            grip.mover.start()
            with timed('plan after arriving'):
                plan = self.plan(target)
            if plan.problem:
                raise Refused(f'Arrived, but the arm cannot put it there: {plan.problem}')
        self.release(plan)

    def surely_too_far(self, target):
        """True: it drives without asking first whether the arm reaches it from here. before_drive() then gets no plan."""
        return False

    def before_drive(self, plan, target):
        """Raises Refused if driving does not help."""
        point = target.in_base(self.odometry.pose)
        if math.hypot(point[0], point[1]) < 1000 * navigate.STAND:
            raise Refused(f'The arm cannot put it there ({plan.problem}). Back off and try again')

    def approach(self, target):
        """Drives to where the arm reaches the target, or raises Refused."""
        self.after_drive(*self.look_and_drive(target))

    def drive(self, target, cancelled):
        """Returns (arrived, reason)."""
        return self.driver.drive(target.metres, cancelled, self.say)

    def release(self, plan):
        self.say('Putting down ...')
        self.grip.set_down(plan)

    def look_and_drive(self, target):
        """Drives to the spot while the camera stays on it. Returns (arrived, reason)."""
        grip, looker = self.grip, self.looker
        with grip.mover.timing.measure('lifting before the drive'):
            self.clear_the_way(target)
        on_end, ended = looker.on_end, []
        self.odometry.aim_at(target)            # the camera picture shows it, by odometry alone
        looker.on_end = lambda reason: None if reason == self.SEEN else ended.append(reason)
        try:
            looker.start(inside_grip=True)
            with grip.mover.timing.measure('driving'):
                ok, reason = self.drive(target, lambda: grip.mover.stop_event.is_set() or bool(ended))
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
        opening = geo.pulse_to_opening(grip.mover.gripper)
        if not way_is_free(start, goal, geo.tip_offset(opening)[0], grip.floor_z()):
            self.say('Lifting the object ...')
            grip.travel(grip.config['imaging_pose'], opening, exact=False)
