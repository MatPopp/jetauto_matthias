"""What "Move to pose" does, on the page: the planned path in the map and a line of text above it."""
import panel as pn
from bokeh.models import ColumnDataSource


class RouteDrawing:
    PERIOD_MS = 500

    def __init__(self, plot, driver):
        self.driver = driver
        self.line = ColumnDataSource(dict(x=[], y=[]))
        plot.line('x', 'y', source=self.line, line_color='#208040', line_width=2, line_dash='dashed')
        self.text = pn.pane.Markdown('')

    def start(self):
        pn.state.add_periodic_callback(self.update, self.PERIOD_MS)
        self.update()
        return self

    def update(self):
        route = self.driver.route
        data = dict(x=[x for x, _ in route], y=[y for _, y in route])
        if data != self.line.data:
            self.line.data = data
        self.text.object = self.driver.status()
