"""Drawing into the 2D map: target poses as arrows, areas of interest, containers and floor objects, each with a
right-click menu, and the pose list beside it.

One per browser page, on top of a MapWidget; all pages share one AnnotationStore. The drags and the menu run in
the browser (CustomJS) and send one `request` to Python. It moves nothing itself: `move` and `stop` are given from outside.
"""
import math

import numpy as np
import panel as pn
from bokeh.events import Tap
from bokeh.models import ColumnDataSource, CustomJS, Menu, MenuItem, PanTool

from jetauto_panel.navigation.annotations import CONTAINER, MANUAL, OBJECT
from jetauto_panel.navigation.map_files import Refused
from jetauto_panel.navigation.map_source import MAP

SELECT, ADD_POSE, RECTANGLE, FREE_HAND = 'Select', 'Add pose', 'Rectangle', 'Free-hand'
MODES = {SELECT: 'select', ADD_POSE: 'pose', RECTANGLE: 'rect', FREE_HAND: 'free'}      # as the browser knows them
AREA, AREA_CHOSEN, AREA_TIDIED = '#7b3fb0', '#ff8c00', '#2a9d4b'
# kind of a marker -> shape, size in pixels, colour
DOT = 5                        # pixels, the middle of a marker whose outline is drawn: visible from afar, too
MARKERS = {CONTAINER: ('square', 16, '#a0622d'), OBJECT: ('circle', 11, '#d6248c')}
LENGTH = 0.35                  # m, of an arrow
# Outline of the arrow: the pose is at (0, 0), it looks along +x
ARROW = np.array([(-0.05, 0.025), (0.19, 0.025), (0.19, 0.09), (LENGTH, 0.0), (0.19, -0.09), (0.19, -0.025),
                  (-0.05, -0.025)])
MIN_DRAG = 0.05                # m, a shorter drag gives no direction
MIN_PIXELS = 8                 # a shorter drag with the right button is a click
COLOR, CHOSEN = '#2a9d4b', '#ff8c00'

# Which arrow is under the mouse: the menu gets the matching items. `near` is only kept in the browser.
HOVER = """
near.over = true
if (near.menu_open) return
const tol = Math.max(0.08, 0.015 * Math.abs(x_range.end - x_range.start))
const d = poses.data
let hit = -1, best = tol
for (let i = 0; i < d.id.length; i++) {
    const ux = Math.cos(d.yaw[i]), uy = Math.sin(d.yaw[i])
    const dx = cb_obj.x - d.x[i], dy = cb_obj.y - d.y[i]
    const along = Math.min(Math.max(dx * ux + dy * uy, 0), length)
    const dist = Math.hypot(dx - along * ux, dy - along * uy)
    if (dist <= best) { best = dist; hit = d.id[i] }
}
const inside = (xs, ys) => {
    let result = false
    for (let j = 0, k = xs.length - 1; j < xs.length; k = j++) {
        if ((ys[j] > cb_obj.y) !== (ys[k] > cb_obj.y)
            && cb_obj.x < xs[j] + (cb_obj.y - ys[j]) / (ys[k] - ys[j]) * (xs[k] - xs[j])) result = !result
    }
    return result
}
// inside an area: the smallest one, so that an area inside another one can be chosen
const a = areas.data
let area = -1, smallest = Infinity
for (let i = 0; i < a.id.length; i++) {
    if (inside(a.xs[i], a.ys[i]) && a.size[i] < smallest) { smallest = a.size[i]; area = a.id[i] }
}
const m = markers.data
let marker = -1, closest = tol
for (let i = 0; i < m.id.length; i++) {
    const dist = Math.hypot(cb_obj.x - m.x[i], cb_obj.y - m.y[i])
    if (dist <= closest) { closest = dist; marker = m.id[i] }
}
for (let i = 0; i < m.id.length && marker < 0; i++) {
    if (inside(m.xs[i], m.ys[i])) marker = m.id[i]
}
near.data.id[0] = hit
near.data.marker[0] = marker
near.data.area[0] = area
near.data.x[0] = cb_obj.x
near.data.y[0] = cb_obj.y
const is_object = marker >= 0 && m.kind[m.id.indexOf(marker)] === 'object'
const items = hit >= 0 ? pose_items : is_object ? object_items : marker >= 0 ? marker_items : area >= 0 ? area_items : empty_items
if (menu.items[0] !== items[0]) menu.items = items
"""

# Rectangle: from corner to corner. Free-hand: the way of the mouse. Shown in the browser, Python gets it on release.
DRAW = """
const what = mode.data.mode[0]
if (what !== 'rect' && what !== 'free') return
const kind = cb_obj.event_name
if (kind === 'panstart') preview.points = [[cb_obj.x, cb_obj.y]]
if (!preview.points) return
const p = preview.points
if (kind === 'pan') p.push([cb_obj.x, cb_obj.y])
if (kind === 'panend') {
    preview.points = null
    preview.data = {xs: [], ys: []}
    const points = what === 'rect' ? [p[0], [cb_obj.x, cb_obj.y]] : p
    drawn.data = {kind: [what], points: [points], n: [Date.now()]}
} else if (what === 'rect') {
    const [x, y] = p[0]
    preview.data = {xs: [[x, cb_obj.x, cb_obj.x, x]], ys: [[y, y, cb_obj.y, cb_obj.y]]}
} else {
    preview.data = {xs: [p.map((q) => q[0])], ys: [p.map((q) => q[1])]}
}
"""

# Press = position, drag = direction. The arrow follows in the browser, Python gets it on release.
DRAG = """
if (mode.data.mode[0] !== 'pose') return
const kind = cb_obj.event_name
const s = preview.data
if (kind === 'panstart') preview.start = [cb_obj.x, cb_obj.y]      // where it was pressed
if (!preview.start) return
const [x, y] = preview.start
const yaw = Math.atan2(cb_obj.y - y, cb_obj.x - x)
const long_enough = Math.hypot(cb_obj.x - x, cb_obj.y - y) >= min_drag
if (kind === 'panend') {
    preview.start = null
    preview.data = {xs: [], ys: []}
    if (long_enough) request.data = {action: ['new'], id: [-1], x: [x], y: [y], yaw: [yaw], n: [Date.now()]}
} else {
    const c = Math.cos(yaw), k = Math.sin(yaw)
    preview.data = long_enough ? {xs: [arrow.map(([u, v]) => x + c * u - k * v)],
                                  ys: [arrow.map(([u, v]) => y + k * u + c * v)]} : {xs: [], ys: []}
}
"""

# Right button: press = position, drag = direction, release = menu. The arrow is only a proposal: an item of the menu
# stores it, closing the menu drops it. Bokeh has no events for this button, so the browser's own are used. They are
# listened to from the first time the mouse is over the map.
RIGHT = """
if (near.listening) return
near.listening = true
let drag = null                  // the right button is down
let quiet = 0                    // until then the browser's own contextmenu event is swallowed
const nothing = () => { preview.data = {xs: [], ys: []} }
document.addEventListener('pointerdown', (e) => {
    if (e.button !== 2 || e.pointerType !== 'mouse' || e.shiftKey || !near.over) return
    const path = e.composedPath()
    drag = {path, sx: e.clientX, sy: e.clientY, x: near.data.x[0], y: near.data.y[0], yaw: null}
}, true)
document.addEventListener('pointermove', (e) => {
    if (!drag) return
    const dx = e.clientX - drag.sx, dy = drag.sy - e.clientY        // the map has the same scale in x and y
    drag.yaw = Math.hypot(dx, dy) < min_pixels ? null : Math.atan2(dy, dx)
    if (drag.yaw === null) return nothing()
    const c = Math.cos(drag.yaw), k = Math.sin(drag.yaw)
    preview.data = {xs: [arrow.map(([u, v]) => drag.x + c * u - k * v)],
                    ys: [arrow.map(([u, v]) => drag.y + k * u + c * v)]}
}, true)
document.addEventListener('contextmenu', (e) => {
    // Linux and Mac send it at the press, Windows after the release: the menu is opened by us, at the release
    if (e.isTrusted && (drag || Date.now() < quiet)) { e.preventDefault(); e.stopImmediatePropagation() }
}, true)
document.addEventListener('pointerup', (e) => {
    if (!drag || e.button !== 2) return
    const {path, x, y, yaw} = drag
    drag = null
    quiet = Date.now() + 300
    if (yaw !== null) {
        near.proposal = {x, y, yaw}
        menu.items = new_items
    }                                       // else a plain right click: the items of what is under the mouse
    const roots = path.filter((n) => n.shadowRoot).map((n) => n.shadowRoot)
    const before = new Set(roots.flatMap((r) => [...r.children]))
    path[0].dispatchEvent(new MouseEvent('contextmenu', {bubbles: true, composed: true, cancelable: true,
                                                         clientX: e.clientX, clientY: e.clientY, button: 2}))
    const shown = roots.flatMap((r) => [...r.children]).find((n) => !before.has(n))
    near.menu_open = true
    const watch = () => {
        if (shown && shown.isConnected) return requestAnimationFrame(watch)
        near.menu_open = false
        if (yaw !== null) { nothing(); menu.items = empty_items }
    }
    requestAnimationFrame(watch)
}, true)
"""

CHOOSE_NEW = """
const p = near.proposal
request.data = {action: [action], id: [-1], x: [p.x], y: [p.y], yaw: [p.yaw], n: [Date.now()]}
"""

# The new name of an area is asked by the browser
RENAME = """
const id = near.data.area[0]
const i = areas.data.id.indexOf(id)
const name = window.prompt('Name of the area', i < 0 ? '' : areas.data.name[i])
if (name !== null) renamed.data = {id: [id], name: [name], n: [Date.now()]}
"""

CHOOSE = """
request.data = {action: [action], id: [near.data[key][0]], x: [near.data.x[0]], y: [near.data.y[0]], yaw: [0],
                n: [Date.now()]}
"""


class MapDrawings:
    """What is in the store, drawn into the plot of a map. Alone it only shows, as on the small preview."""
    PERIOD_MS = 1000

    def __init__(self, plot, store, small=False):
        """small: for the preview, without names and with small markers."""
        self.store, self.shown_revision = store, None
        self.marker_scale = 0.5 if small else 1.0
        self.areas = ColumnDataSource(dict(id=[], name=[], size=[], xs=[], ys=[], x=[], y=[], color=[], width=[]))
        self.markers = ColumnDataSource(dict(id=[], kind=[], x=[], y=[], label=[], shape=[], size=[], color=[], line=[], width=[],
                                             xs=[], ys=[]))
        self.poses = ColumnDataSource(dict(id=[], x=[], y=[], yaw=[], xs=[], ys=[], color=[], label=[]))
        # underlay: above the map, below the lidar points, the robot, the markers and the arrows
        plot.patches('xs', 'ys', source=self.areas, fill_color=AREA, fill_alpha=0.15, line_color='color',
                     line_width='width', level='underlay')
        plot.patches('xs', 'ys', source=self.markers, fill_color='color', fill_alpha=0.35, line_color='line',
                     line_width='width')
        plot.scatter('x', 'y', source=self.markers, marker='shape', size='size', fill_color='color', line_color='line',
                     line_width='width')
        plot.patches('xs', 'ys', source=self.poses, fill_color='color', fill_alpha=0.85, line_color='#104020')
        if not small:
            plot.text('x', 'y', text='name', source=self.areas, x_offset=3, y_offset=-2, text_font_size='11px',
                      text_color=AREA)
            plot.text('x', 'y', text='label', source=self.markers, x_offset=9, y_offset=6, text_font_size='11px',
                      text_color='#333333')
            plot.text('x', 'y', text='label', source=self.poses, x_offset=4, y_offset=-4, text_font_size='11px',
                      text_color='#104020')

    def start(self):
        pn.state.add_periodic_callback(self.update, self.PERIOD_MS)
        self.update()
        return self

    def update(self):
        with self.store.lock:
            if self.store.revision == self.shown_revision:
                return
            self.shown_revision = self.store.revision
            items = dict(self.store.poses), list(self.store.pose_list), dict(self.store.areas), dict(self.store.markers)
            if self.store.hidden:
                items = {}, [], {}, {}
        self.draw(*items)

    def draw(self, poses, order, areas, markers, selected=None):
        data = dict(id=[], name=[], size=[], xs=[], ys=[], x=[], y=[], color=[], width=[])
        for area in areas.values():
            xs, ys = [p[0] for p in area.points], [p[1] for p in area.points]
            chosen, tidied = area.id == selected, area.id == self.store.tidied
            for key, value in (('id', area.id), ('name', area.name), ('size', area.size()), ('xs', xs), ('ys', ys),
                               ('x', min(xs)), ('y', max(ys)), ('color', AREA_TIDIED if tidied else AREA_CHOSEN if chosen else AREA),
                               ('width', 6 if tidied else 3 if chosen else 1)):
                data[key].append(value)
        self.areas.data = data

        data = dict(id=[], kind=[], x=[], y=[], label=[], shape=[], size=[], color=[], line=[], width=[], xs=[], ys=[])
        for marker in markers.values():
            shape, size, color = MARKERS[marker.kind]
            size = DOT / self.marker_scale if marker.outline else size
            chosen = marker.id == selected
            for key, value in (('id', marker.id), ('kind', marker.kind), ('x', marker.x), ('y', marker.y), ('label', marker.label),
                               ('shape', shape), ('size', size * self.marker_scale), ('color', color),
                               ('line', AREA_CHOSEN if chosen else '#222222'), ('width', 3 if chosen else 1),
                               ('xs', [p[0] for p in marker.outline]), ('ys', [p[1] for p in marker.outline])):
                data[key].append(value)
        self.markers.data = data

        data = dict(id=[], x=[], y=[], yaw=[], xs=[], ys=[], color=[], label=[])
        for pose in poses.values():
            c, s = math.cos(pose.yaw), math.sin(pose.yaw)
            outline = ARROW @ np.array([[c, s], [-s, c]]) + (pose.x, pose.y)
            places = ','.join(str(n + 1) for n, i in enumerate(order) if i == pose.id)
            for key, value in (('id', pose.id), ('x', pose.x), ('y', pose.y), ('yaw', pose.yaw),
                               ('xs', outline[:, 0].tolist()), ('ys', outline[:, 1].tolist()),
                               ('color', CHOSEN if pose.id == selected else COLOR), ('label', places)):
                data[key].append(value)
        self.poses.data = data


class MapEditor:
    PERIOD_MS = 300

    def __init__(self, map_widget, store, move=None, stop=None, files=True, put_away=None, tidy=None):
        """move(pose): drives there, raises Refused if not. None: "Move to pose" is shown but cannot be used.
        put_away(marker): puts that object into the closest container, raises Refused if not. None: as with move.
        tidy(area): puts everything in that area away until it is stopped, the same.
        files: with "Save as" and "Open". Not in the panel, there the drawings are saved with the map."""
        self.map, self.store, self.move, self.stop = map_widget, store, move, stop
        self.put_away, self.tidy = put_away, tidy
        self.selected = None               # id of a pose, an area or a marker
        self.shown = None                  # (revision, selected) on the screen
        self.filling = False               # the pose list is being filled: what it selects then is not a choice
        plot = map_widget.plot

        self.drawings = MapDrawings(plot, store)
        self.poses, self.areas, self.markers = self.drawings.poses, self.drawings.areas, self.drawings.markers
        preview = ColumnDataSource(dict(xs=[], ys=[]))
        area_preview = ColumnDataSource(dict(xs=[], ys=[]))
        plot.patches('xs', 'ys', source=area_preview, fill_color=AREA, fill_alpha=0.2, line_color=AREA, line_dash='dashed')
        self.drawn = ColumnDataSource(dict(kind=[], points=[], n=[]))
        self.drawn.on_change('data', self.on_drawn)
        self.renamed = ColumnDataSource(dict(id=[], name=[], n=[]))
        self.renamed.on_change('data', self.on_renamed)
        plot.patches('xs', 'ys', source=preview, fill_color=CHOSEN, fill_alpha=0.5, line_color='#104020')

        self.request = ColumnDataSource(dict(action=[], id=[], x=[], y=[], yaw=[], n=[]))
        self.request.on_change('data', self.on_request)
        near = ColumnDataSource(dict(id=[-1], marker=[-1], area=[-1], x=[None], y=[None]))
        self.mode = ColumnDataSource(dict(mode=['select']))
        pan = plot.select_one(PanTool)
        self.mode.js_on_change('data', CustomJS(args=dict(pan=pan, mode=self.mode),
                                                code="pan.active = mode.data.mode[0] === 'select'"))

        def item(label, action, key='id', **kwargs):
            return MenuItem(label=label, action=CustomJS(
                args=dict(request=self.request, near=near, action=action, key=key), code=CHOOSE), **kwargs)
        pose_items = [item('Move to pose', 'move', disabled=move is None), item('Add to pose list', 'list'),
                      item('Delete', 'delete')]
        def here(key='id'):
            return [item('Add pose here', 'here', key=key), item('Add container here', 'container_here', key=key),
                    item('Add object here', 'object_here', key=key)]
        empty_items = here()
        marker_items = [item('Delete marker', 'delete', key='marker')]
        object_items = [item('Put into closest container', 'put_away', key='marker', disabled=put_away is None),
                        *marker_items]
        rename = MenuItem(label='Rename area', action=CustomJS(
            args=dict(near=near, areas=self.areas, renamed=self.renamed), code=RENAME))
        area_items = [item('Tidy area', 'tidy', key='area', disabled=tidy is None), rename, item('Delete area', 'delete', key='area'), *here('area')]

        def new_item(label, action, **kwargs):
            return MenuItem(label=label, action=CustomJS(args=dict(request=self.request, near=near, action=action),
                                                         code=CHOOSE_NEW), **kwargs)
        new_items = [new_item('Add pose', 'new'), new_item('Move to pose', 'new_move', disabled=move is None),
                     new_item('Add to pose list', 'new_list')]
        self.menu = Menu(items=empty_items)
        plot.context_menu = self.menu
        plot.js_on_event('mousemove', CustomJS(args=dict(
            poses=self.poses, areas=self.areas, near=near, menu=self.menu, pose_items=pose_items, area_items=area_items,
            markers=self.markers, marker_items=marker_items, object_items=object_items, empty_items=empty_items,
            x_range=plot.x_range, length=LENGTH), code=HOVER))
        plot.js_on_event('mousemove', CustomJS(args=dict(
            near=near, preview=preview, menu=self.menu, new_items=new_items, empty_items=empty_items,
            arrow=ARROW.tolist(), min_pixels=MIN_PIXELS), code=RIGHT))
        plot.js_on_event('mouseleave', CustomJS(args=dict(near=near), code='near.over = false'))
        drag = CustomJS(args=dict(mode=self.mode, preview=preview, request=self.request,
                                  arrow=ARROW.tolist(), min_drag=MIN_DRAG), code=DRAG)
        plot.js_on_event('panstart', drag)
        plot.js_on_event('pan', drag)
        plot.js_on_event('panend', drag)
        draw = CustomJS(args=dict(mode=self.mode, preview=area_preview, drawn=self.drawn), code=DRAW)
        plot.js_on_event('panstart', draw)
        plot.js_on_event('pan', draw)
        plot.js_on_event('panend', draw)
        plot.on_event(Tap, lambda event: self.tap(event.x, event.y))

        self.mode_buttons = pn.widgets.RadioButtonGroup(options=list(MODES), value=SELECT)
        self.mode_buttons.param.watch(
            lambda event: self.later(lambda: setattr(self.mode, 'data',
                                                  dict(mode=[MODES[event.new]]))), 'value')

        self.title = pn.pane.Str('', styles={'font-weight': 'bold'})
        self.area_name = pn.widgets.TextInput(placeholder='name of the area', width=230)
        rename_button = pn.widgets.Button(name='Rename', width=100)
        self.click(rename_button, self.rename)
        self.rename_row = pn.Row(self.area_name, rename_button, visible=False)
        self.move_button = pn.widgets.Button(name='Move to pose', button_type='primary', width=130)
        self.list_button = pn.widgets.Button(name='Add to pose list', width=130)
        self.delete_button = pn.widgets.Button(name='Delete', width=80)
        self.click(self.move_button, lambda: self.handle('move', self.selected))
        self.click(self.list_button, lambda: self.handle('list', self.selected))
        self.click(self.delete_button, lambda: self.handle('delete', self.selected))
        stop_row = []
        if stop is not None:
            stop_button = pn.widgets.Button(name='Stop', button_type='danger', width=360)
            stop_button.on_click(lambda event: stop())          # at once, it changes nothing on the page
            stop_row.append(stop_button)

        # not a Select: that picks an entry by itself, also while the page is built, and the buttons stayed disabled
        self.entries = pn.widgets.MultiSelect(name='Pose list', options={}, size=8, width=360)
        self.entries.param.watch(self.on_entry, 'value')
        up, down = pn.widgets.Button(name='Up', width=80), pn.widgets.Button(name='Down', width=80)
        remove = pn.widgets.Button(name='Remove from list', width=150)
        self.click(up, lambda: self.shift(-1))
        self.click(down, lambda: self.shift(1))
        self.click(remove, self.remove)

        self.name_input = pn.widgets.TextInput(placeholder='name', width=170)
        save, load = pn.widgets.Button(name='Save as', width=90), pn.widgets.Button(name='Open', width=80)
        self.click(save, lambda: self.file(self.store.save_as, 'Saved'))
        self.click(load, lambda: self.file(self.store.open, 'Opened'))
        self.message = pn.pane.Str('', width=360, styles={'white-space': 'pre-wrap'})

        self.side = pn.Column(*stop_row, self.title,
                              pn.Row(self.move_button, self.list_button, self.delete_button),
                              self.rename_row, self.entries, pn.Row(up, down, remove),
                              *([pn.Row(self.name_input, save, load)] if files else []), self.message, width=380)
        self.update()

    def view(self):
        """The map with the choice of what dragging does. What belongs beside it is `side`."""
        return pn.Column(self.mode_buttons, self.map.panel(), sizing_mode='stretch_width')

    def panel(self):
        return pn.Row(self.view(), self.side)

    def start(self):
        pn.state.add_periodic_callback(self.update, self.PERIOD_MS)
        return self

    def later(self, action):
        """For widget events: Panel runs them without the lock of the page, and what they change then does not reach the
        browser reliably. On a served page the action is done in the next turn of the page, which has the lock."""
        doc = self.poses.document
        if doc is None or doc.session_context is None:
            action()
        else:
            doc.add_next_tick_callback(action)

    def click(self, button, action):
        button.on_click(lambda event: self.later(action))

    def on_request(self, attr, old, new):
        if new['action']:
            self.handle(new['action'][0], new['id'][0], new['x'][0], new['y'][0], new['yaw'][0])

    def on_drawn(self, attr, old, new):
        if new['kind']:
            self.add_area(new['kind'][0], new['points'][0])

    def on_renamed(self, attr, old, new):
        if new['id']:
            self.selected = new['id'][0]
            self.store.rename_area(new['id'][0], new['name'][0])
            self.update()

    def add_area(self, kind, points):
        self.message.object = ''
        self.note_map()
        area = self.store.add_area(kind, points)
        if area is None:
            self.message.object = 'Too small for an area.'
        else:
            self.selected = area.id
        self.update()

    def rename(self):
        if self.selected in self.store.areas:
            self.store.rename_area(self.selected, self.area_name.value_input or self.area_name.value)
            self.update()

    def handle(self, action, pose_id=None, x=None, y=None, yaw=None):
        """One action of the menu, the buttons or a drag."""
        self.message.object = ''
        if action in ('container_here', 'object_here'):
            if x is None or y is None:
                return
            self.note_map()
            pose_id = self.store.add_marker(action[:-len('_here')], x, y).id
        if action in ('new', 'new_move', 'new_list', 'here'):
            if x is None or y is None:
                return
            if action == 'here':                # no drag: look away from the robot
                robot = None if self.ended() else self.map.source.robot(self.map.source.frame())
                yaw = 0.0 if robot is None else math.atan2(y - robot[1, 3], x - robot[0, 3])
            self.note_map()
            self.selected = pose_id = self.store.add_pose(x, y, yaw).id
            action = action[4:]                 # new_move, new_list: and then that
        pose = self.store.poses.get(pose_id)    # None: deleted on another page meanwhile
        if pose is not None:
            self.selected = pose.id
            if action == 'list':
                self.store.add_to_list(pose.id)
            elif action == 'delete':
                self.store.delete_pose(pose.id)
            elif action == 'move' and self.move is not None:
                try:
                    self.move(pose)
                    self.message.object = f'Moving to {pose.name}.'
                except Refused as e:
                    self.message.object = f'{e}.'
        area = self.store.areas.get(pose_id)
        if area is not None:
            self.selected = area.id
            if action == 'delete':
                self.store.delete_area(area.id)
            elif action == 'tidy' and self.tidy is not None:
                try:
                    self.tidy(area)
                except Refused as e:
                    self.message.object = f'{e}.'
        marker = self.store.markers.get(pose_id)
        if marker is not None:
            self.selected = marker.id
            if action == 'delete':
                self.store.delete_marker(marker.id)
            elif action == 'put_away' and self.put_away is not None:
                try:
                    self.put_away(marker)
                except Refused as e:
                    self.message.object = f'{e}.'
        self.update()

    def ended(self):
        """True if the map of an ended mapping is shown: the robot's place in it is not known."""
        return self.map.source.frame() != MAP and self.map.source.map_image()[1] is not None

    def note_map(self):
        _, image = self.map.source.map_image()
        if image is None:
            self.store.note_map(self.map.source.frame())
        else:           # drawn on a map, also after its mapping has ended
            self.store.note_map(MAP, image.width / image.cells.shape[1], [float(image.x), float(image.y)])

    def tap(self, x, y):
        """A click selects the arrow under it, else the marker, else the smallest area around it, else nothing."""
        if self.mode_buttons.value != SELECT:
            return
        tol = max(0.08, 0.015 * abs(self.map.x_range.end - self.map.x_range.start))
        best, self.selected = tol, None
        for pose in list(self.store.poses.values()):
            ux, uy = math.cos(pose.yaw), math.sin(pose.yaw)
            along = min(max((x - pose.x) * ux + (y - pose.y) * uy, 0.0), LENGTH)
            distance = math.hypot(x - pose.x - along * ux, y - pose.y - along * uy)
            if distance <= best:
                best, self.selected = distance, pose.id
        if self.selected is None:
            close = [(math.hypot(x - m.x, y - m.y), m.id) for m in list(self.store.markers.values())]
            self.selected = min(((d, i) for d, i in close if d <= tol), default=(0, None))[1]
        if self.selected is None:
            self.selected = next((m.id for m in list(self.store.markers.values()) if m.contains(x, y)), None)
        if self.selected is None:
            around = [a for a in list(self.store.areas.values()) if a.contains(x, y)]
            self.selected = min(around, key=lambda a: a.size()).id if around else None
        self.update()

    def on_entry(self, event):
        if not self.filling and event.new:
            self.later(lambda: self.select_entry(event.new[-1]))

    def entry(self):
        """Place in the pose list of the chosen entry, None if none is chosen."""
        return self.entries.value[-1] if self.entries.value else None

    def select_entry(self, index):
        if index < len(self.store.pose_list):
            self.selected = self.store.pose_list[index]
            self.update()

    def shift(self, step):
        if self.entry() is not None:
            index = self.store.move_in_list(self.entry(), step)
            self.update()
            self.entries.value = [index]

    def remove(self):
        if self.entry() is not None:
            self.store.remove_from_list(self.entry())
            self.update()

    def file(self, action, done):
        name = self.name_input.value_input or self.name_input.value
        try:
            action(name)
            self.selected = None
            self.message.object = f'{done}: {name.strip()}'
        except Refused as e:
            self.message.object = f'{e}.'
        self.update()

    def update(self):
        with self.store.lock:
            poses, order = dict(self.store.poses), list(self.store.pose_list)
            areas, markers = dict(self.store.areas), dict(self.store.markers)
            revision, warning, name = self.store.revision, self.store.warning, self.store.name
        if self.selected not in poses and self.selected not in areas and self.selected not in markers:
            self.selected = None
        if self.shown == (revision, self.selected):
            return
        self.shown = (revision, self.selected)
        if warning:
            self.message.object = warning
        if self.store.hidden:
            poses, order, areas, markers = {}, [], {}, {}
        self.drawings.draw(poses, order, areas, markers, self.selected)
        pose, area, marker = (d.get(self.selected) for d in (poses, areas, markers))
        if pose is not None:
            self.title.object = f'{pose.name}: x {pose.x:.2f} m, y {pose.y:.2f} m, {math.degrees(pose.yaw):.0f}°'
        elif area is not None:
            kind = 'rectangle' if area.kind == 'rect' else 'free-hand'
            self.title.object = f'{area.name}: {kind}, {area.size():.2f} m²'
            self.area_name.value = area.name
        elif marker is not None:
            by = 'placed by hand' if marker.source == MANUAL else f'detector "{marker.source}"'
            self.title.object = (f'{marker.label or marker.kind.capitalize()}: {marker.kind} at x {marker.x:.2f} m, '
                                 f'y {marker.y:.2f} m, {by}')
            if len(marker.size) == 2:
                self.title.object += (f'\n{marker.size[0] * 100:.0f} x {marker.size[1] * 100:.0f} cm, '
                                      f'{marker.height * 100:.0f} cm high')
        else:
            self.title.object = 'Nothing selected'
        self.rename_row.visible = area is not None
        self.title.object += '' if name == 'current' else f'   [{name}]'
        self.move_button.disabled = pose is None or self.move is None
        self.list_button.disabled = pose is None
        self.delete_button.disabled = self.selected is None
        options = {f'{n + 1}. {poses[i].name}': n for n, i in enumerate(order)}
        value = [n for n in self.entries.value if n in options.values()]
        self.filling = True
        try:
            self.entries.param.update(options=options, value=value)
        finally:
            self.filling = False
