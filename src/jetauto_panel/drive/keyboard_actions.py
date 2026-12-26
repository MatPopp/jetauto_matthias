"""The actions of the right-click menu in keyboard control: they act on the spot under the crosshair.

    actions = KeyboardActions(click_widget, driver, grip_object, looker, grip_widget, {menu.PUT_HERE: put_here, ...})
    job = actions('Grip Object', (640, 400), (320, 200))      # starts it: picture size, spot in it
    job.running(), job.text(), job.abort(), job.result(), job.taken_over()

Those on a spot are started as from the context menu of the picture (tracking/click_target_widget.py), "Put down now" is
the "Put down" button (grip/grip_widget.py). The names: tracking/menu.py. Every action has a class here that knows what
to ask and to stop.
"""
import threading

from jetauto_panel.drive.takeover import JOYSTICK
from jetauto_panel.tracking import menu


class KeyboardActions:
    def __init__(self, click_widget, driver, grip_object, looker, grip_widget, puts):
        """puts: {name: PutAction} for menu.PUTS."""
        self.click, self.driver, self.grip_object = click_widget, driver, grip_object
        self.looker, self.grip, self.puts = looker, grip_widget, puts

    def __call__(self, name, size, spot):
        if name == menu.PUT_NOW:
            return PutDown(self.grip)
        if name in menu.PUTS and self.grip.held is None:
            return Refusal('there is nothing in the gripper')
        if name == menu.GRIP and self.grip.held is not None:
            return Refusal('there is an object in the gripper, put it down first')
        kind = {menu.MOVE: MoveHere, menu.GRIP: GripObject, menu.LOOK: LookHere, **dict.fromkeys(self.puts, PutAway)}.get(name)
        return Refusal(f'"{name}" is not available') if kind is None else kind(self, name, size, spot)


class Refusal:
    """Nothing was started."""

    def __init__(self, why):
        self.why = why

    def running(self):
        return False

    def text(self):
        return self.why

    def abort(self):
        pass

    def result(self):
        return self.why

    def taken_over(self):
        return False


class Clicked:
    """As if the action had been chosen in the context menu at `spot` (pixels) of the picture."""

    def __init__(self, parts, name, size, spot):
        self.parts = parts
        self.problem = ''
        self.aborted = False
        self.forget()
        click = parts.click
        click.camera.image_width, click.camera.image_height = size
        click.clicks += 1
        self.thread = threading.Thread(target=self.start, args=(click.clicks, *spot, name), daemon=True)
        self.thread.start()

    def start(self, number, x, y, name):
        try:
            self.problem = self.parts.click.start_action(number, x, y, name)
        except Exception as e:
            self.problem = str(e)

    def running(self):
        return self.thread.is_alive() or not self.problem and self.busy()

    def text(self):
        return str(self.doing() or 'looking where that is ...')

    def abort(self):
        self.aborted = True
        if self.thread.is_alive():
            self.parts.click.clicks += 1    # not started yet: start_action gives up
        else:
            self.stop()

    def result(self):
        return '' if self.aborted else self.problem or self.outcome()

    # What the kinds of action differ in; here: "Move Here"

    def forget(self):
        """What the last one left behind."""
        self.parts.driver.end_reason = self.parts.grip_object.last_text = ''

    def busy(self):
        return self.parts.driver.running

    def doing(self):
        return getattr(self.parts.driver, 'text', '')

    def stop(self):
        self.parts.driver.stop('STOP')

    def outcome(self):
        return self.parts.driver.end_reason

    def taken_over(self):
        return self.parts.driver.end_reason == JOYSTICK


class MoveHere(Clicked):
    pass


class GripObject(Clicked):
    def busy(self):
        return self.parts.driver.running or bool(self.parts.grip_object.phase) or self.parts.grip.busy.locked()

    def doing(self):
        return self.parts.grip.status.object if self.parts.grip_object.phase == 'gripping' else super().doing()

    def stop(self):
        self.parts.grip_object.stop()

    def outcome(self):
        return self.parts.grip_object.last_text.removeprefix('Grip Object: ')


class LookHere(Clicked):
    """Goes on by itself, the chassis stays with the keyboard."""

    def busy(self):
        return False

    def stop(self):
        self.parts.looker.stop('STOP')

    def outcome(self):
        return 'the arm keeps looking at it'

    def taken_over(self):
        return False


class PutAway(Clicked):
    """A PutAction (grip/action.py)."""

    def __init__(self, parts, name, *args):
        self.action = parts.puts[name]
        super().__init__(parts, name, *args)

    def forget(self):
        self.action.last_text, self.action.taken_over = '', False

    def busy(self):
        return self.parts.grip.busy.locked()

    def doing(self):
        return self.action.last_text

    def stop(self):
        self.parts.grip.halt()

    def outcome(self):
        return self.action.last_text

    def taken_over(self):
        return self.action.taken_over


class PutDown:
    def __init__(self, grip_widget):
        self.grip = grip_widget
        self.started = grip_widget.run('Put down', grip_widget.put_down)

    def running(self):
        return self.started and self.grip.busy.locked()

    def text(self):
        return str(self.grip.status.object)

    def abort(self):
        self.grip.halt()

    def result(self):
        return str(self.grip.status.object) if self.started else 'the arm is busy'

    def taken_over(self):
        return False
