"""2D map seen from above: the map, the robot and what the lidar sees now. It moves nothing.

    python -m jetauto_panel.navigation.map_widget          # only the map, on port 22221

For a map, a mapping program must run. Beside the view "2D map" of the panel there are buttons for it, by hand it is:
    ros2 launch ~/ros2_ws/src/slam/launch/include/slam_base.launch.py
"""
import numpy as np
import panel as pn
from bokeh.models import ColumnDataSource, CustomJS, LinearColorMapper, Range1d
from bokeh.plotting import figure

from jetauto_panel.navigation import conversions as conv
from jetauto_panel.navigation.map_source import MAP

NO_MAP = 'No map: no mapping program runs. The view starts where the robot was switched on.'
MAPPING = 'Mapping'
ENDED = 'The mapping program has ended. This is its last map, the place of the robot in it is not known any more.'
NO_ROBOT = 'The position of the robot is not known (is the robot stack running?)'

# free = white ... occupied = black, not seen yet = gray blue
PALETTE = ['#%02x%02x%02x' % ((255 - round(v * 2.35),) * 3) for v in range(101)] + ['#c3ccd6']

# the height of the large map: what the window leaves below the top row and the mode buttons
LARGE_HEIGHT = 'max(320px, calc(100vh - 210px))'

# A metre stays as long across as down, whatever the shape of the plot: the longer side shows more. The shorter side
# keeps what it showed, so the map grows and shrinks with the plot.
SAME_SCALE = """
    if (plot.same_scale_waits) return
    plot.same_scale_waits = true
    setTimeout(() => {          // the ranges are changed one end after the other: wait until all are done
        plot.same_scale_waits = false
        const w = plot.inner_width, h = plot.inner_height
        if (!w || !h) return
        const x = plot.x_range, y = plot.y_range
        const dx = x.end - x.start, dy = y.end - y.start
        const scale = Math.min(dx, dy) / Math.min(w, h)
        if (Math.abs(dx - scale * w) < 1e-3 * dx && Math.abs(dy - scale * h) < 1e-3 * dy) return
        const cx = (x.start + x.end) / 2, cy = (y.start + y.end) / 2
        x.setv({start: cx - scale * w / 2, end: cx + scale * w / 2})
        y.setv({start: cy - scale * h / 2, end: cy + scale * h / 2})
    }, 0)
"""


class MapWidget:
    """One per browser page (the zoom belongs to the page). Create it in the function that builds the page."""
    PERIOD_MS = 200
    MAP_EVERY = 5              # a new map at most every 5th time (1 s)
    MARGIN = 0.5               # m around the map
    AROUND = 3.0               # m around the robot, without a map

    def __init__(self, source, width=700, height=700, preview=False, shown=lambda: True, fill=False):
        """preview: only the map, small, without axes and tools, and less often up to date.
        fill: as wide as the page leaves room and as high as the window, width and height are not used."""
        self.source, self.shown = source, shown      # shown: False while another view is chosen
        if preview:
            self.PERIOD_MS, self.MAP_EVERY = 1000, 2
        self.shown_map, self.shown_frame = 0, None
        self.turn = 0
        self.map_data = ColumnDataSource(dict(image=[], x=[], y=[], dw=[], dh=[]))
        self.scan_data = ColumnDataSource(dict(x=[], y=[]))
        self.body_data = ColumnDataSource(dict(x=[], y=[]))
        self.nose_data = ColumnDataSource(dict(x=[], y=[]))

        self.x_range, self.y_range = Range1d(-self.AROUND, self.AROUND), Range1d(-self.AROUND, self.AROUND)
        plot = figure(width=width, height=height, x_range=self.x_range, y_range=self.y_range, match_aspect=True,
                      tools='pan,wheel_zoom,reset', active_scroll='wheel_zoom', x_axis_label='x [m]',
                      y_axis_label='y [m]', background_fill_color=PALETTE[conv.UNKNOWN])
        plot.toolbar.logo = None
        size = {}
        if fill:
            plot.sizing_mode = 'stretch_width'
            plot.styles = {'height': LARGE_HEIGHT}
            size = dict(sizing_mode='stretch_width')
            same = CustomJS(args=dict(plot=plot), code=SAME_SCALE)
            for name in ('inner_width', 'inner_height'):
                plot.js_on_change(name, same)
            for range_ in (self.x_range, self.y_range):
                range_.js_on_change('start', same)
                range_.js_on_change('end', same)
        plot.image(image='image', x='x', y='y', dw='dw', dh='dh', source=self.map_data, level='image',
                   color_mapper=LinearColorMapper(palette=PALETTE, low=-0.5, high=conv.UNKNOWN + 0.5))
        plot.scatter('x', 'y', source=self.scan_data, size=3, color='#e02020')
        plot.patch('x', 'y', source=self.body_data, fill_color='#2f7fd6', fill_alpha=0.7, line_color='#0b3d75')
        plot.patch('x', 'y', source=self.nose_data, fill_color='#ffd23c', line_color='#0b3d75')
        self.plot = plot
        if preview:
            plot.toolbar_location = None
            plot.axis.visible = False
            plot.min_border = 0

        self.fit_button = pn.widgets.Button(name='Show everything', width=150)
        self.fit_button.on_click(lambda event: self.fit())
        self.text = pn.pane.Str('', styles={'font-family': 'monospace', 'white-space': 'pre-wrap'},
                                **(dict(sizing_mode='stretch_width') if fill else dict(width=width)))
        self.col = pn.Column(pn.pane.Bokeh(plot, **size), *([] if preview else [self.fit_button, self.text]),
                             **(dict(sizing_mode='stretch_width') if fill else {}))
        self.update()

    def panel(self):
        return self.col

    def start(self):
        """Keeps the page up to date until it is closed."""
        pn.state.add_periodic_callback(self.update, self.PERIOD_MS)
        return self

    def update(self):
        if not self.shown():
            return
        number, image = self.source.map_image()
        frame = self.source.frame()
        mapping = frame == MAP
        ended = not mapping and image is not None
        if number != self.shown_map and self.turn % self.MAP_EVERY == 0:
            self.show_map(number, image)
        self.turn += 1
        if frame != self.shown_frame:
            self.shown_frame = frame
            if not ended:
                self.fit()

        # After the mapping has ended, odom and the last map do not fit together: show only the map
        robot = None if ended else self.source.robot(frame)
        points = None if ended else self.source.scan_in(frame)
        self.show_points(self.scan_data, points)
        self.show_points(self.body_data, None if robot is None else conv.place(conv.BODY, robot))
        self.show_points(self.nose_data, None if robot is None else conv.place(conv.NOSE, robot))
        self.text.object = self.status(ended, mapping, robot, points)

    @staticmethod
    def status(ended, mapping, robot, points):
        if ended:
            return ENDED
        text = MAPPING if mapping else NO_MAP
        if robot is None:
            return f'{text}\n{NO_ROBOT}'
        text += f'\nRobot: x {robot[0, 3]:.2f} m, y {robot[1, 3]:.2f} m, {np.degrees(conv.yaw_of(robot)):.0f}°'
        return text + ('' if points is not None else '\nNo lidar data')

    @staticmethod
    def show_points(data, points):
        if points is None:
            points = np.empty((0, 2))
        if len(points) or len(data.data['x']):
            data.data = dict(x=points[:, 0], y=points[:, 1])

    def show_map(self, number, image):
        first = not len(self.map_data.data['x'])
        self.shown_map = number
        if image is None:
            self.map_data.data = dict(image=[], x=[], y=[], dw=[], dh=[])
            return
        self.map_data.data = dict(image=[image.cells], x=[image.x], y=[image.y], dw=[image.width], dh=[image.height])
        if first:
            self.fit()

    def fit(self):
        """Zooms so that the whole map is visible, without a map the surroundings of the robot."""
        d = self.map_data.data
        if len(d['x']):
            x, y, w, h = d['x'][0], d['y'][0], d['dw'][0], d['dh'][0]
            cx, cy, half = x + w / 2, y + h / 2, max(w, h) / 2 + self.MARGIN
        else:
            robot = self.source.robot(self.source.frame())
            cx, cy = (0.0, 0.0) if robot is None else robot[:2, 3]
            half = self.AROUND
        self.x_range.update(start=float(cx - half), end=float(cx + half))
        self.y_range.update(start=float(cy - half), end=float(cy + half))


def main():
    import rclpy
    from jetauto_panel.navigation.map_source import MapSource

    rclpy.init()
    source = MapSource()
    server = pn.serve(lambda: MapWidget(source).start().panel(), port=22221, threaded=True, show=False,
                      allow_websocket_origin=['*'])
    try:
        rclpy.spin(source)
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()
        source.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
