"""Smooth speeds for the keyboard control. Only calculation."""
import math

UP_TIME = 1.0      # s from standing to full speed
DOWN_TIME = 0.3    # s from full speed to standing


def ramp(speed, target, top, dt, down_time=DOWN_TIME):
    """The speed one step closer to the target. Speeding up is slow (UP_TIME), braking quick (down_time).
    A change of direction brakes first."""
    if speed * target < 0 or abs(target) < abs(speed):
        stop_at = 0.0 if speed * target < 0 else target
        step = top / down_time * dt
        if abs(speed - stop_at) > step:
            return speed - math.copysign(step, speed - stop_at)
        return stop_at
    step = top / UP_TIME * dt
    return speed + max(-step, min(step, target - speed))


class Follow:
    """Turns by an angle (or any distance) that has been asked for, with the ramps, and stops there."""

    def __init__(self, top, most):
        self.top, self.most = top, most      # top speed, most that can be pending
        self.pending, self.speed = 0.0, 0.0

    def add(self, amount):
        self.pending = max(-self.most, min(self.most, self.pending + amount))

    def clear(self):
        self.pending = 0.0                   # what moves still brakes in step()

    def step(self, dt):
        """How far to move in this cycle."""
        rest = abs(self.pending)
        wanted = math.copysign(min(self.top, math.sqrt(2 * self.top / DOWN_TIME * rest), 10 * rest), self.pending)
        self.speed = ramp(self.speed, wanted, self.top, dt)
        moved = self.speed * dt
        if self.pending:
            if moved * self.pending > 0 and abs(moved) >= rest - 1e-4:
                moved, self.speed, self.pending = self.pending, 0.0, 0.0
            else:
                self.pending -= moved
        return moved
