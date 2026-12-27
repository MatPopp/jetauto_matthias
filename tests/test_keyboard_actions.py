"""The jobs behind the right-click menu of the keyboard control, with stand-ins for everything that moves."""
import threading
import time
import types
import unittest

from jetauto_panel.drive.keyboard_actions import KeyboardActions
from jetauto_panel.drive.takeover import JOYSTICK


class Click:
    """ClickTargetWidget, as far as it is used: starting an action takes until `go` is set."""

    def __init__(self):
        self.camera = types.SimpleNamespace(image_width=0, image_height=0)
        self.clicks, self.calls, self.problem = 0, [], ''
        self.go = threading.Event()

    def set_picture_size(self, size):
        self.camera.image_width, self.camera.image_height = size

    def start_action(self, number, x, y, action):
        self.go.wait(2)
        if number != self.clicks:
            return 'another spot was chosen'
        self.calls.append((action, x, y))
        return self.problem

    look_here = start_action

    def put_down_here(self, number, x, y):
        return self.start_action(number, x, y, 'Put down here')


class Jobs(unittest.TestCase):
    def setUp(self):
        self.stops = []
        stop = lambda name: lambda *reason: self.stops.append((name, *reason))
        self.click = Click()
        self.driver = types.SimpleNamespace(running=False, text='', end_reason='', stop=stop('driver'))
        self.grip_object = types.SimpleNamespace(phase='', last_text='', stop=stop('grip object'))
        self.looker = types.SimpleNamespace(stop=stop('looker'))
        self.put_here = types.SimpleNamespace(last_text='', taken_over=False)
        self.put_into = types.SimpleNamespace(last_text='', taken_over=False)
        self.grip = types.SimpleNamespace(held=None, busy=threading.Lock(), halt=stop('halt'), put_down='the action',
                                          status=types.SimpleNamespace(object=''), run=self.run_grip)
        self.runs, self.free = [], True
        self.actions = KeyboardActions(self.click, self.driver, self.grip_object, self.looker, self.grip,
                                       {'Put down here': self.put_here, 'Put into / behind': self.put_into})

    def run_grip(self, name, action):
        self.runs.append((name, action))
        return self.free

    def start(self, name, go=True):
        job = self.actions(name, (640, 400), (100, 50))
        if go:
            self.click.go.set()
            job.thread.join(2)
        return job

    def test_the_spot_is_handed_on(self):
        for held, name in ((None, 'Grip Object'), (None, 'Move Here'), (None, 'Look Here'), ('fish', 'Put down here'),
                           ('fish', 'Put into / behind')):
            self.grip.held = held
            job = self.start(name)
            self.assertEqual(self.click.calls[-1], (name, 100, 50))
            self.assertFalse(job.running())
        self.assertEqual((self.click.camera.image_width, self.click.camera.image_height), (640, 400))

    def test_refused(self):
        for held, name, why in ((None, 'Put down here', 'nothing in the gripper'), ('fish', 'Grip Object', 'put it down first'),
                                (None, 'Dance', '"Dance" is not available')):
            self.grip.held = held
            job = self.actions(name, (640, 400), (1, 1))
            self.assertFalse(job.running() or job.taken_over())
            self.assertIn(why, job.result())
            self.assertIn(why, job.text())
        self.assertEqual(self.click.clicks, 0)

    def test_not_started_yet(self):
        self.grip.held = 'fish'
        for name in ('Move Here', 'Put down here'):
            self.click.go.clear()
            job = self.start(name, go=False)
            self.assertTrue(job.running())
            self.assertEqual(job.text(), 'looking where that is ...')
            job.abort()
            self.click.go.set()
            job.thread.join(2)
            self.assertFalse(job.running())
            self.assertEqual(job.result(), '')
        self.assertEqual((self.click.calls, self.stops), ([], []))

    def test_could_not_start(self):
        self.click.problem = 'no idea where that is'
        self.grip.held = 'fish'
        self.grip.busy.acquire()                         # somebody else has the arm
        for name in ('Move Here', 'Put down here'):
            job = self.start(name)
            self.assertFalse(job.running())
            self.assertEqual(job.result(), 'no idea where that is')

    def test_move_here(self):
        self.driver.end_reason = 'from before'
        job = self.start('Move Here')
        self.assertEqual(job.result(), '')
        self.driver.running, self.driver.text = True, 'Driving: 50 cm to go'
        self.assertTrue(job.running())
        self.assertEqual(job.text(), 'Driving: 50 cm to go')
        self.driver.running, self.driver.end_reason = False, JOYSTICK
        self.assertFalse(job.running())
        self.assertEqual(job.result(), JOYSTICK)
        self.assertTrue(job.taken_over())
        job.abort()
        self.assertEqual((self.stops, job.result()), ([('driver', 'STOP')], ''))

    def test_grip_object(self):
        job = self.start('Grip Object')
        self.driver.running, self.driver.text = True, 'Driving'
        self.assertEqual((job.running(), job.text()), (True, 'Driving'))
        self.driver.running, self.grip_object.phase, self.grip.status.object = False, 'gripping', 'Closing ...'
        self.assertEqual((job.running(), job.text()), (True, 'Closing ...'))
        self.grip_object.phase = ''
        self.grip.busy.acquire()
        self.assertTrue(job.running())
        self.grip.busy.release()
        self.assertFalse(job.running())
        self.grip_object.last_text = 'Grip Object: not gripped. Too far'
        self.assertEqual(job.result(), 'not gripped. Too far')
        job.abort()
        self.assertEqual(self.stops, [('grip object',)])

    def test_look_here(self):
        job = self.start('Look Here')
        self.driver.running = True                       # does not matter
        self.assertFalse(job.running())
        self.assertEqual(job.result(), 'the arm keeps looking at it')
        self.driver.end_reason = JOYSTICK
        self.assertFalse(job.taken_over())
        job.abort()
        self.assertEqual(self.stops, [('looker', 'STOP')])

    def test_put_down_here(self):
        self.grip.held, self.put_here.last_text, self.put_here.taken_over = 'fish', 'from before', True
        job = self.start('Put down here')
        self.assertEqual((job.result(), job.taken_over()), ('', False))
        self.grip.busy.acquire()
        self.put_here.last_text = 'Putting down ...'
        self.assertEqual((job.running(), job.text()), (True, 'Putting down ...'))
        self.grip.busy.release()
        self.put_here.last_text, self.put_here.taken_over = 'put down at the spot', True
        self.assertFalse(job.running())
        self.assertEqual((job.result(), job.taken_over()), ('put down at the spot', True))
        job.abort()
        self.assertEqual((self.stops, job.result()), ([('halt',)], ''))

    def test_put_down_now(self):
        self.grip.status.object = 'Put down at 90°.'
        job = self.start('Put down now', go=False)
        self.assertEqual(self.runs, [('Put down', 'the action')])
        self.assertEqual((job.running(), job.text(), job.result()), (False, 'Put down at 90°.', 'Put down at 90°.'))
        self.grip.busy.acquire()
        self.assertTrue(job.running())
        job.abort()
        self.assertEqual(self.stops, [('halt',)])
        self.free = False
        job = self.start('Put down now', go=False)
        self.assertEqual((job.running(), job.result()), (False, 'the arm is busy'))


if __name__ == '__main__':
    unittest.main()
