"""The "Keyboard control" button of a page. All pages share the same KeyboardMode."""
import json

import panel as pn

from jetauto_panel.panels.keyboard_control.keyboard_control import KeyboardControl


class KeyboardWidget:
    def __init__(self, mode, picture_url):
        self.mode = mode
        self.view = KeyboardControl(src=picture_url)
        self.view.param.watch(self.on_report, 'report')
        self.sensitivity = pn.widgets.FloatSlider(name='Mouse sensitivity', start=0.2, end=3.0, step=0.1,
                                                  value=mode.sensitivity, width=250)
        self.sensitivity.param.watch(lambda event: setattr(self.mode, 'sensitivity', event.new), 'value')
        self.col = pn.Row(self.view, self.sensitivity)
        mode.listeners.append(self.view.show)

    def panel(self):
        return self.col

    def close(self):
        if self.view.show in self.mode.listeners:
            self.mode.listeners.remove(self.view.show)

    def on_report(self, event):
        try:
            self.mode.report(json.loads(event.new))
        except (ValueError, TypeError, AttributeError):
            pass
