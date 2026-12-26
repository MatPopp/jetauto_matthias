"""What "Grip Object" and "Put down here" share: telling how it goes and ends, and waiting for the robot to stand."""
import time

from jetauto_panel.arm.mover import Refused


class Action:
    SETTLE = 0.15            # s the robot has to stand still (the odometry twist is checked as well)

    def __init__(self, odometry):
        """odometry: the ObjectFollower (pose, twist)."""
        self.odometry = odometry
        self.on_text = lambda text: None       # what is happening / how it ended
        self.last_text = ''                    # how the newest one ended, for who asks later
        self.arrived_at = None

    def say(self, text):
        self.last_text = text
        self.on_text(text)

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
