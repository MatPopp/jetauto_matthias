"""The last bit of "Move to pose" (navigation/final_step.py), driven with a chassis like the robot's. No ROS."""
import math
import unittest
from collections import deque

import numpy as np

from jetauto_panel.navigation import final_step as final


def drive(start, goal, seconds=15.0, dt=0.05):
    """A mecanum chassis: does the speeds 0.2 s late and ignores what is below 4 cm/s."""
    step, pose = final.FinalStep(goal), np.array(start, float)
    late = deque([np.zeros(3)] * 4)
    for n in range(int(seconds / dt)):
        late.append(np.array(step.step(dt, tuple(pose))))
        v = late.popleft().copy()
        if math.hypot(v[0], v[1]) < 0.04 and abs(v[2]) < 0.2:
            v[:] = 0
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose += dt * np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]])
        if step.done:
            break
    return step, pose, n * dt


class Driving(unittest.TestCase):
    def test_arrives_within_3_cm(self):
        for start, goal in (((0, 0, 0), (0.2, 0, 0)), ((0, 0, 0), (0.0, -0.25, 0.0)), ((0, 0, 0.5), (0.2, 0.15, -0.3)),
                            ((0, 0, 0), (-0.1, 0.05, 1.0)), ((0, 0, 0), (0.08, 0.0, 0.0))):
            step, pose, took = drive(start, goal)
            self.assertTrue(step.ok, (start, goal, pose))
            self.assertLess(math.hypot(goal[0] - pose[0], goal[1] - pose[1]), 0.03)
            self.assertLess(abs(goal[2] - pose[2]), 0.1)
            self.assertLess(took, 6.0, (start, goal))

    def test_gives_up_if_it_does_not_come_nearer(self):
        step = final.FinalStep((0.2, 0, 0))
        for _ in range(100):
            step.step(0.05, (0, 0, 0))
        self.assertTrue(step.done)
        self.assertFalse(step.ok)


class TakingOver(unittest.TestCase):
    def test_only_close_and_free(self):
        robot, goal, nothing = (0, 0, 0), (0.2, 0, 0), np.zeros((0, 2))
        self.assertTrue(final.can_take_over(robot, goal, nothing, 0.2))
        self.assertFalse(final.can_take_over(robot, (0.5, 0, 0), nothing, 0.5))
        self.assertFalse(final.can_take_over(robot, goal, nothing, None))
        self.assertFalse(final.can_take_over(robot, goal, nothing, 0.6), 'the path goes around something')
        self.assertFalse(final.can_take_over(robot, goal, np.array([(0.25, 0.0)]), 0.2), 'something is in the way')
        self.assertTrue(final.can_take_over(robot, goal, np.array([(0.41, 0.0)]), 0.2), '5 cm behind the pose')

    def test_when_nav2_has_given_up(self):
        robot, nothing = (0, 0, 0), np.zeros((0, 2))
        self.assertTrue(final.can_take_over(robot, (0.5, 0, 0), nothing, None, stuck=True))
        self.assertFalse(final.can_take_over(robot, (-0.5, 0, 0), nothing, None, stuck=True), 'far backwards, blind')


if __name__ == '__main__':
    unittest.main()
