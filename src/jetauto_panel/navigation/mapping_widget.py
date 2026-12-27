"""Buttons to start, stop and save a mapping. One per browser page, all pages show the same `Mapping`."""
import panel as pn

from jetauto_panel.navigation.map_files import Refused
from jetauto_panel.navigation.mapping_services import IDLE, STOPPING

ARM_MOVES = '**The arm moves** to a pose where the camera looks straight ahead, and stays there until the mapping is ' \
            'stopped. Keep the area around the arm free.'
NOT_SAVED = 'The present map is **not saved** and will be replaced.'
DRAWINGS = 'What is drawn into the map (poses, areas, markers) is **not saved**. The new map starts without it, a copy ' \
           'is kept.'


class MappingWidget:
    PERIOD_MS = 300

    def __init__(self, mapping, width=700):
        self.mapping = mapping
        self.asked = None              # the mode that waits for a confirmation
        self.start_2d = pn.widgets.Button(name='2D mapping', button_type='primary', width=130)
        self.start_3d = pn.widgets.Button(name='3D mapping', button_type='primary', width=130)
        self.stop_button = pn.widgets.Button(name='Stop mapping', width=130)
        self.start_2d.on_click(lambda event: self.ask('2D'))
        self.start_3d.on_click(lambda event: self.ask('3D'))
        self.stop_button.on_click(lambda event: self.mapping.stop())

        self.question = pn.pane.Markdown('', width=width)
        self.yes = pn.widgets.Button(name='Start', button_type='warning', width=130)
        self.no = pn.widgets.Button(name='Cancel', width=130)
        self.yes.on_click(lambda event: self.start(self.asked))
        self.no.on_click(lambda event: self.close_question())
        self.confirm = pn.Column(self.question, pn.Row(self.yes, self.no), visible=False)

        self.name_input = pn.widgets.TextInput(placeholder='name of the map', width=270)
        self.save_button = pn.widgets.Button(name='Save as', width=130)
        self.save_button.on_click(lambda event: self.save())
        self.text = pn.pane.Str('', width=width, styles={'font-family': 'monospace', 'white-space': 'pre-wrap'})
        self.col = pn.Column(pn.Row(self.start_2d, self.start_3d, self.stop_button), self.confirm,
                             pn.Row(self.name_input, self.save_button), self.text)
        self.update()

    def panel(self):
        return self.col

    def start_updates(self):
        pn.state.add_periodic_callback(self.update, self.PERIOD_MS)
        return self

    def update(self):
        idle = self.mapping.state == IDLE
        self.start_2d.disabled = self.start_3d.disabled = not idle
        self.stop_button.disabled = idle or self.mapping.state == STOPPING
        self.save_button.disabled = self.mapping.source.map_msg is None
        self.text.object = self.mapping.text
        if not idle and self.asked:
            self.close_question()              # started on another page meanwhile

    def ask(self, mode):
        drawn = self.mapping.annotations is not None and self.mapping.annotations.unsaved
        reasons = ([ARM_MOVES] if mode == '3D' else []) + ([NOT_SAVED] if self.mapping.unsaved else []) \
            + ([DRAWINGS] if drawn else [])
        if not reasons:
            self.start(mode)
            return
        self.asked = mode
        self.question.object = '\n\n'.join(reasons)
        self.yes.name = f'Start {mode} mapping'
        self.confirm.visible = True

    def close_question(self):
        self.asked = None
        self.confirm.visible = False

    def start(self, mode):
        self.close_question()
        if mode is None:
            return
        try:
            self.mapping.start(mode)
        except Refused as e:
            self.mapping.text = f'{e}.'
        self.update()

    def save(self):
        try:
            self.mapping.save(self.name_input.value_input or self.name_input.value)
            self.name_input.value = ''
        except Refused as e:
            self.mapping.text = f'Not saved: {e}.'
        self.update()
