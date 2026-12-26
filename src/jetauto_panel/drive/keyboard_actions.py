"""The actions of the right-click menu in keyboard control: they act on the spot under the crosshair.

    actions = KeyboardActions(click_widget, driver, grip_object, looker, grip_widget)
    job = actions('Grip Object', (640, 400), (320, 200))      # starts it: picture size, spot in it
    job.running(), job.text(), job.abort(), job.result(), job.taken_over()

"Grip Object", "Move Here", "Look Here" and "Put down here" are those of the context menu
(tracking/click_target_widget.py), "Put down now" is the "Put down" button (grip/grip_widget.py).
"""
import threading

from jetauto_panel.drive.takeover import JOYSTICK


class KeyboardActions:
    def __init__(self, click_widget, driver, grip_object, looker, grip_widget, put_here):
        self.click, self.driver, self.grip_object = click_widget, driver, grip_object
        self.looker, self.grip, self.put_here = looker, grip_widget, put_here

    def __call__(self, name, size, spot):
        if name == 'Put down now':
            return PutDown(self.grip)
        if name == 'Put down here':
            if self.grip.held is None:
                return Refusal('there is nothing in the gripper')
            return PutDownHere(self, size, spot)
        if name not in ('Grip Object', 'Move Here', 'Look Here'):
            return Refusal(f'"{name}" is not available')
        if name == 'Grip Object' and self.grip.held is not None:
            return Refusal('there is an object in the gripper, put it down first')
        return Clicked(self, name, size, spot)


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
        self.parts, self.name = parts, name
        self.problem = ''
        self.aborted = False
        click = parts.click
        click.camera.image_width, click.camera.image_height = size
        click.clicks += 1
        parts.driver.end_reason = parts.grip_object.last_text = ''
        self.thread = threading.Thread(target=self.start, args=(click.clicks, *spot), daemon=True)
        self.thread.start()

    def start(self, number, x, y):
        try:
            self.problem = self.act(number, x, y)
        except Exception as e:
            self.problem = str(e)

    def act(self, number, x, y):
        return self.parts.click.look_here(number, x, y, self.name)

    def running(self):
        parts = self.parts
        if self.thread.is_alive():
            return True
        if self.name == 'Move Here':
            return parts.driver.running
        if self.name == 'Grip Object':
            return parts.driver.running or bool(parts.grip_object.phase) or parts.grip.busy.locked()
        return False                        # "Look Here" goes on by itself, the chassis stays with the keyboard

    def text(self):
        if self.name == 'Grip Object' and self.parts.grip_object.phase == 'gripping':
            return str(self.parts.grip.status.object)
        return str(getattr(self.parts.driver, 'text', '') or 'looking where that is ...')

    def abort(self):
        self.aborted = True
        if self.thread.is_alive():
            self.parts.click.clicks += 1    # not started yet: look_here gives up
        elif self.name == 'Grip Object':
            self.parts.grip_object.stop()
        elif self.name == 'Move Here':
            self.parts.driver.stop('STOP')
        else:
            self.parts.looker.stop('STOP')

    def result(self):
        if self.aborted:
            return ''
        if self.problem:
            return self.problem
        if self.name == 'Move Here':
            return self.parts.driver.end_reason
        if self.name == 'Grip Object':
            return self.parts.grip_object.last_text.removeprefix('Grip Object: ')
        return 'the arm keeps looking at it'

    def taken_over(self):
        return self.name != 'Look Here' and self.parts.driver.end_reason == JOYSTICK


class PutDownHere(Clicked):
    """The same start from a spot of the picture, then a grip action of its own."""

    def __init__(self, parts, size, spot):
        parts.put_here.last_text, parts.put_here.taken_over = '', False
        super().__init__(parts, 'Put down here', size, spot)

    def act(self, number, x, y):
        return self.parts.click.put_down_here(number, x, y)

    def running(self):
        return self.thread.is_alive() or (not self.problem and self.parts.grip.busy.locked())

    def text(self):
        return self.parts.put_here.last_text or 'looking where that is ...'

    def abort(self):
        self.aborted = True
        if self.thread.is_alive():
            self.parts.click.clicks += 1
        else:
            self.parts.grip.halt()

    def result(self):
        return '' if self.aborted else self.problem or self.parts.put_here.last_text

    def taken_over(self):
        return self.parts.put_here.taken_over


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
