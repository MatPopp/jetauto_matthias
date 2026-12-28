"""The "Keyboard control" button of a page. All pages share the same KeyboardMode."""
import json

import panel as pn

from jetauto_panel.panels.keyboard_control.keyboard_control import KeyboardControl
from jetauto_panel.tracking import menu


class KeyboardWidget:
    def __init__(self, mode, picture_url, socket=''):
        """socket: drive/keyboard_socket.py, PATH if the web server has it."""
        self.mode = mode
        self.view = KeyboardControl(src=picture_url, socket=socket, actions=list(menu.KEYBOARD_MENU), needs_object=list(menu.PUTS))
        self.view.param.watch(self.on_report, 'report')
        self.sensitivity = pn.widgets.FloatSlider(name='Mouse sensitivity', start=0.2, end=3.0, step=0.1,
                                                  value=mode.sensitivity, width=250)
        self.sensitivity.param.watch(lambda event: setattr(self.mode, 'sensitivity', event.new), 'value')
        self.col = pn.Row(self.view)        # the slider goes wherever the page wants it
        self.view.holding = bool(mode.holding())
        mode.listeners.append(self.show)

    def panel(self):
        return self.col

    def show(self, run, active, text, busy=False):
        self.view.holding = bool(self.mode.holding())        # for the menu
        self.view.show(run, active, text, busy)

    def close(self):
        if self.show in self.mode.listeners:
            self.mode.listeners.remove(self.show)

    def on_report(self, event):
        try:
            self.mode.report(json.loads(event.new))
        except (ValueError, TypeError, AttributeError):
            pass
