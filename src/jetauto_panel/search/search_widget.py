"""The switch "Search" beside the 2D map. One per browser page, all show the same SearchControl."""
import panel as pn


class SearchWidget:
    PERIOD_MS = 300

    def __init__(self, control, refuse=lambda: '', width=400):
        """refuse(): why the search cannot be switched on now, '' if it can."""
        self.control, self.refuse = control, refuse
        self.switch = pn.widgets.Checkbox(name='Search: note objects and containers', value=control.on, width=280)
        self.switch.param.watch(lambda event: self.set(event.new), 'value')
        self.text = pn.pane.Str('', width=width, styles={'white-space': 'pre-wrap'})
        self.deleted = pn.widgets.Button(name='', width=280, visible=False)
        self.deleted.on_click(lambda event: self.show_deleted())
        self.col = pn.Column(self.switch, self.text, self.deleted)
        self.update()

    def panel(self):
        return self.col

    def start_updates(self):
        pn.state.add_periodic_callback(self.update, self.PERIOD_MS)
        return self

    def set(self, on):
        if on == self.control.on:              # set by update()
            return
        why = self.refuse() if on else ''
        if on and not why:
            self.control.start()
        else:
            self.control.stop(why)

    def show_deleted(self):
        self.control.show_deleted()
        self.update()

    def update(self):
        self.switch.value = self.control.on
        self.text.object = self.control.text()
        deleted = self.control.deleted()
        self.deleted.param.update(name=f'Show {deleted} deleted by hand again', visible=deleted > 0)
