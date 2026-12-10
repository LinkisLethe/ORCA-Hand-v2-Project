"""Editor for named motor positions, preserving stored movement speeds."""
from .utils.ui_language import tr, display_var, DisplayCombobox
import copy
from types import SimpleNamespace
import tkinter as tk
from tkinter import ttk

from .hand_config import OrcaHandConfig
from .joint_jog import JOINT_LABELS
from .legacy_control import LegacyLimits
from .utils.tk_theme import BG, FONT
from .motor_poses import (canonical_pose_name, delete_pose, midpoint_motors, pose_calibration_issue,
                          pose_display_name, pose_path, read_poses, save_pose, sequence_pose_matches,
                          set_startup_pose, validate_motors)

SEQUENCES = {
    'open_close': ('paper', 'rock', 'paper'),
    'pinch_cycle': ('paper', 'pinch', 'paper'),
    'main': ('paper', 'Full-hand grasp', 'pinch'),
    'abduction': ('fan_out', 'fan_in', 'Spread then grasp'),
}
SEQUENCE_LABELS = {
    'open_close': 'Open/close cycle',
    'pinch_cycle': 'Pinch cycle',
    'main': 'Grasp and pinch',
    'abduction': 'Spread and grasp',
}


class MotorPosesPage(ttk.Frame):
    def __init__(self, parent, settings_path, controller, config_provider, px, is_visible=None):
        super().__init__(parent)
        self.settings_path, self.controller, self.config_provider = settings_path, controller, config_provider
        self.pose_id, self.draft, self.current_motor = None, {}, None
        self.dirty, self._closed, self._capturing, self._moving = False, False, False, False
        self.is_visible = is_visible or self.winfo_ismapped
        self.top = self.winfo_toplevel()
        self._after = None
        self.pose_choice = tk.StringVar(self)
        self.name = tk.StringVar(self)
        self.position, self.speed = tk.StringVar(self), tk.StringVar(self, '180')
        self.include = tk.BooleanVar(self, True)
        self.status, self.startup = tk.StringVar(self), tk.StringVar(self)

        ttk.Label(self, text='Pose settings', font=(FONT, 11, 'bold')).pack(anchor='w', pady=(0, px(6)))
        status_row = ttk.Frame(self)
        status_row.pack(side='bottom', fill='x', pady=(px(5), 0))
        status_label = ttk.Label(status_row, textvariable=display_var(self.status), wraplength=px(255))
        status_label.pack(side='left', fill='x', expand=True)
        status_row.bind('<Configure>',
                        lambda event: status_label.configure(wraplength=max(px(92), event.width - px(120))))
        self.stop_action = ttk.Button(status_row, text='Stop motion', command=self.stop, style='Danger.TButton')
        self.views = ttk.Notebook(self)
        self.views.pack(fill='both', expand=True)
        self.quick_view = ttk.Frame(self.views, padding=px(6))
        self.edit_view = ttk.Frame(self.views, padding=px(6))
        sequence = ttk.Frame(self.views, padding=px(6))
        self.views.add(self.quick_view, text='Quick actions')
        self.views.add(self.edit_view, text='Pose editor')
        self.views.add(sequence, text='Sequence')
        self._build_quick_view(px)

        row = ttk.Frame(self.edit_view)
        row.pack(fill='x', pady=(0, px(6)))
        self.pose_box = DisplayCombobox(row, textvariable=self.pose_choice, state='readonly', width=12)
        self.pose_box.pack(side='left', fill='x', expand=True)
        self.pose_box.bind('<<ComboboxSelected>>', self.load_selected)
        self.new_button = ttk.Button(row, text=tr('New pose'), command=self.new_pose)
        self.new_button.pack(side='right', padx=(px(4), 0))

        self.name_entry = ttk.Entry(self.edit_view, textvariable=self.name, width=12)
        self.name_entry.pack(fill='x', pady=(0, px(6)))
        self.name_entry.bind('<KeyRelease>', lambda event: self.mark_dirty())
        self.name_entry.bind('<Return>', lambda event: self.capture())

        actions = ttk.Frame(self.edit_view)
        actions.pack(fill='x', pady=(0, px(6)))
        actions.columnconfigure(0, weight=1)
        actions.columnconfigure(1, weight=1)
        self.save_button = ttk.Button(actions, text='Save current pose', command=self.capture, style='Primary.TButton')
        self.save_button.grid(row=0, column=0, sticky='ew', padx=(0, px(4)), pady=(0, px(4)))
        self.manage_button = ttk.Menubutton(actions, text='Manage poses')
        self.manage_menu = tk.Menu(self.manage_button, tearoff=False)
        self.manage_menu.add_command(label=tr('Use on connection'), command=self.make_default)
        self.manage_menu.add_command(label=tr('Delete pose'), command=self.delete)
        self.manage_button.configure(menu=self.manage_menu)
        self.manage_button.grid(row=0, column=1, sticky='ew', pady=(0, px(4)))
        self.partial_move_button = ttk.Button(actions, text='Calibrated motors only',
                                              command=lambda: self.move(skip_unready=True))
        self.partial_move_button.grid(row=1, column=0, columnspan=2, sticky='w')
        self.startup_label = ttk.Label(self.edit_view, textvariable=display_var(self.startup), style='Muted.TLabel')
        self.axes_button = ttk.Button(self.edit_view, text='Included motors', command=self.toggle_axes)
        self.axes_button.pack(anchor='w')

        self.axes = ttk.Frame(self.edit_view)
        self.include_button = ttk.Checkbutton(self.axes, text=tr('Include motor'), variable=self.include,
                                              command=self.update_inclusion)
        self.include_button.pack(anchor='w')
        table_frame = ttk.Frame(self.axes)
        table_frame.pack(fill='both', expand=True)
        self.table = ttk.Treeview(table_frame, columns=('use', 'motor', 'joint', 'target'),
                                  show='headings', selectmode='browse', height=5)
        for key, title, width in (('use', 'Included', 33), ('motor', 'ID', 39), ('joint', 'Joint', 103),
                                  ('target', 'Target', 52)):
            self.table.heading(key, text=tr(title))
            self.table.column(key, width=px(width), minwidth=px(26), anchor='center', stretch=key == 'joint')
        self.table.pack(side='left', fill='both', expand=True)
        scroll = ttk.Scrollbar(table_frame, command=self.table.yview)
        scroll.pack(side='right', fill='y')
        self.table.configure(yscrollcommand=scroll.set)
        self.table.bind('<<TreeviewSelect>>', self.select_motor)

        self.sequence_preset = ttk.Combobox(sequence, values=tuple(SEQUENCES), state='readonly', width=12)
        self.sequence_preset.set('open_close')
        self.sequence_preset.pack(fill='x', pady=(0, px(6)))
        self.sequence_preset.bind('<<ComboboxSelected>>', self.load_sequence_preset)
        self.sequence_order = tk.StringVar(self)
        self.sequence_entry = ttk.Entry(sequence, textvariable=self.sequence_order, width=14)
        self.sequence_entry.pack(fill='x', pady=(0, px(6)))
        timing = ttk.Frame(sequence)
        timing.pack(fill='x', pady=(0, px(6)))
        ttk.Label(timing, text=tr('Cycles')).pack(side='left')
        self.sequence_cycles = ttk.Spinbox(timing, from_=1, to=100, width=4)
        self.sequence_cycles.set('1')
        self.sequence_cycles.pack(side='left', padx=(px(4), px(8)))
        ttk.Label(timing, text=tr('Hold seconds')).pack(side='left')
        self.sequence_hold = ttk.Spinbox(timing, from_=0, to=60, increment=.5, width=4)
        self.sequence_hold.set('0.5')
        self.sequence_hold.pack(side='left', padx=(px(4), 0))
        self.sequence_button = ttk.Button(sequence, text=tr('Play sequence'), command=self.play_sequence)
        self.sequence_button.pack(anchor='w')
        self.load_sequence_preset()
        self._bindings = [(event, self.top.bind(event, callback, add='+'))
                          for event, callback in (('<Escape>', self.escape), ('<MouseWheel>', self._scroll_quick))]
        self.reload()
        self.refresh()

    def toggle_axes(self):
        if self.axes.winfo_manager():
            self.axes.pack_forget()
            self.axes_button.configure(text='Included motors')
        else:
            self.axes.pack(fill='both', expand=True)
            self.axes_button.configure(text='Hide motor list')

    def update_inclusion(self):
        self._apply_editor()
        if self.current_motor is not None:
            key = str(self.current_motor)
            row = self.draft.get(key)
            values = list(self.table.item(key, 'values'))
            values[0], values[3] = tr('Yes' if row else 'No'), row['position_counts'] if row else '--'
            self.table.item(key, values=values)
            self.mark_dirty()

    def _build_quick_view(self, p):
        from .vision.axis_calibration import CAPTURE_LABELS

        playback = ttk.Frame(self.quick_view)
        playback.pack(fill='x', pady=(0, p(8)))
        self.axis_sample = ttk.Combobox(playback, values=tuple(CAPTURE_LABELS.values()), state='readonly', width=12)
        self.axis_sample.current(0)
        self.axis_sample.pack(side='left', fill='x', expand=True, padx=(0, p(6)))
        self.axis_play = ttk.Button(playback, text='Replay capture', command=self.replay_axis_sample, style='Launch.TButton')
        self.axis_play.pack(side='right')
        self.thumb_record = ttk.Button(self.quick_view, text='Record thumb', command=self.record_axis_thumb)
        self.thumb_record.pack(anchor='e', pady=(0, p(6)))
        self.quick_canvas = tk.Canvas(self.quick_view, background=BG,
                                      relief='flat', highlightthickness=0)
        scroll = ttk.Scrollbar(self.quick_view, orient='vertical', command=self.quick_canvas.yview)
        scroll.pack(side='right', fill='y')
        self.quick_canvas.pack(side='left', fill='both', expand=True)
        self.quick_canvas.configure(yscrollcommand=scroll.set)
        content = ttk.Frame(self.quick_canvas)
        item = self.quick_canvas.create_window(0, 0, window=content, anchor='nw')
        content.bind('<Configure>', lambda event: self.quick_canvas.configure(scrollregion=self.quick_canvas.bbox('all')))
        self.quick_canvas.bind('<Configure>', lambda event: self.quick_canvas.itemconfigure(item, width=event.width))

        ttk.Label(content, text='Saved poses', font=(FONT, 11, 'bold')).pack(anchor='w', pady=(p(2), p(8)))
        self.quick_poses = ttk.Frame(content)
        self.quick_poses.pack(fill='x')
        self.quick_pose_buttons = []
        ttk.Label(content, text='Motion sequences', font=(FONT, 11, 'bold')).pack(anchor='w', pady=(p(18), p(4)))
        sequences = ttk.Frame(content)
        sequences.pack(fill='x')
        for panel in (self.quick_poses, sequences):
            for column in range(2):
                panel.columnconfigure(column, weight=1, uniform='actions')
        self.quick_sequences = {}
        for index, (preset, label) in enumerate(SEQUENCE_LABELS.items()):
            tile = ttk.Frame(sequences, padding=(0, 0, p(8), p(8)))
            tile.grid(row=index // 2, column=index % 2, sticky='nsew')
            button = ttk.Button(tile, text=label, command=lambda name=preset: self.play_sequence(preset=name),
                                style='Launch.TButton', state='disabled')
            button.pack(fill='x')
            note = ttk.Label(tile, style='Muted.TLabel', font=(FONT, 9), wraplength=0)
            note.pack(anchor='w', pady=(p(3), 0))
            self.quick_sequences[preset] = (button, note)

    def _reload_quick_poses(self, poses):
        for child in self.quick_poses.winfo_children():
            child.destroy()
        self.quick_pose_buttons.clear()
        if not self._choices:
            ttk.Label(self.quick_poses, text='Save poses in the Pose editor to run them here.',
                      style='Muted.TLabel').grid(sticky='w')
        for index, (pose_id, name) in enumerate(self._choices.items()):
            button = ttk.Button(self.quick_poses, text=pose_display_name(name),
                                style='Launch.TButton', state='disabled',
                                command=lambda selected=pose_id: self.move(pose_id=selected))
            button.grid(row=index // 2, column=index % 2, sticky='ew', padx=(0, 8), pady=(0, 6))
            self.quick_pose_buttons.append(button)
        self._refresh_sequence_presets(poses)

    def _refresh_sequence_presets(self, poses):
        from .vision.axis_calibration import replay_target, sequence_capture_slot

        def ready(name):
            matches = sequence_pose_matches(poses, name)
            if matches:
                return len(matches) == 1
            slot = sequence_capture_slot(name)
            if not slot:
                return False
            hand = self.hand()
            try:
                replay_target(hand, LegacyLimits(hand, self.settings_path), self.settings_path, slot)
            except (OSError, KeyError, TypeError, ValueError):
                return False
            return True

        self._ready_presets = set()
        for preset, (_, note) in self.quick_sequences.items():
            missing = [name for name in dict.fromkeys(SEQUENCES[preset]) if not ready(name)]
            if missing:
                note.configure(text='Confirmation needed: ' + ', '.join(pose_display_name(name) for name in missing))
            else:
                note.configure(text=' → '.join(pose_display_name(name) for name in SEQUENCES[preset]))
                self._ready_presets.add(preset)

    def _scroll_quick(self, event):
        if (self.is_visible() and self.views.select() == str(self.quick_view)
                and str(event.widget).startswith(str(self.quick_view) + '.')):
            self.quick_canvas.yview_scroll(-int(event.delta / 120), 'units')
            return 'break'

    def escape(self, event=None):
        if self.is_visible() and (self._moving or self._capturing):
            self.stop()
            return 'break'

    def stop(self):
        self.controller.stop_recovery()
        self.status.set('Stopping the current action...')

    def hand(self):
        state, _, hand = self.controller.snapshot()
        if state == 'connected' and hand is not None:
            return hand
        return SimpleNamespace(config=OrcaHandConfig.from_config_path(str(self.config_provider())))

    def mark_dirty(self):
        self.dirty = True

    def next_pose_name(self):
        names = {pose['name'] for pose in read_poses(self.hand())['poses'].values()}
        number = 1
        while f'Pose {number}' in names:
            number += 1
        return f'Pose {number}'

    def on_show(self):
        if pose_path(self.hand()) != self._store_path:
            self.reload()
        else:
            self._refresh_sequence_presets(tuple(read_poses(self.hand())['poses'].values()))
        if self.views.select() == str(self.edit_view):
            self.pose_box.focus_set()

    def _draft_values(self):
        return (self.name.get(), {key: (value['position_counts'], value['speed_counts_s'])
                                for key, value in self.draft.items()})

    def has_changes(self):
        self._apply_editor()
        return self.dirty or self._draft_values() != self._saved_values

    def reload(self, selected=None):
        self._store_path = pose_path(self.hand())
        data = read_poses(self.hand())
        self._choices = {key: self.editor_name(item['name']) for key, item in data['poses'].items()}
        self._reload_quick_poses(tuple(data['poses'].values()))
        self.pose_box.configure(values=list(self._choices.values()))
        startup = self._choices.get(data['startup'])
        self.startup.set('On connection: ' + (startup or 'No automatic movement'))
        if startup:
            self.startup_label.pack(anchor='w', before=self.axes_button)
        else:
            self.startup_label.pack_forget()
        self.pose_id = selected or data['startup'] or next(iter(self._choices), None)
        if self.pose_id is None:
            self.new_pose()
            return
        self.pose_choice.set(self._choices[self.pose_id])
        self.load_selected()

    def load_selected(self, event=None):
        self.pose_id = next(key for key, name in self._choices.items() if name == self.pose_choice.get())
        hand = self.hand()
        pose = read_poses(hand)['poses'][self.pose_id]
        self.draft = copy.deepcopy(pose['motors'])
        self.name.set(self.editor_name(pose['name']))
        self.dirty = False
        self._saved_values = self._draft_values()
        self.current_motor = None
        self.render()
        if event is not None:
            self.table.focus_set()
        self.status.set('')

    @staticmethod
    def editor_name(name):
        return pose_display_name(name) if canonical_pose_name(name) == 'rock' else name

    def new_pose(self):
        self.pose_id = None
        self.name.set(self.next_pose_name())
        self.pose_choice.set(self.name.get() + ' (not saved)')
        self.draft = midpoint_motors(self.hand(), self.settings_path)
        self.current_motor, self.dirty = None, False
        self._saved_values = self._draft_values()
        self.render()
        self.status.set('')

    def render(self):
        self.table.delete(*self.table.get_children())
        hand = self.hand()
        for joint, mid in sorted(hand.config.joint_to_motor_map.items(), key=lambda item: item[1]):
            item = self.draft.get(str(mid))
            self.table.insert('', 'end', iid=str(mid), values=tr((
                'Yes' if item else 'No', mid, JOINT_LABELS.get(joint, joint),
                item['position_counts'] if item else '--')))
        if self.current_motor is not None:
            self.table.selection_set(str(self.current_motor))
        elif self.table.get_children():
            self.table.selection_set(self.table.get_children()[0])
        self.select_motor()

    def _apply_editor(self):
        if self.current_motor is None:
            return
        key = str(self.current_motor)
        if self.include.get():
            previous = self.draft.get(key, {})
            position, speed = int(self.position.get()), int(self.speed.get())
            self.draft[key] = dict(previous, position_counts=position, speed_counts_s=speed)
        else:
            self.draft.pop(key, None)

    def select_motor(self, event=None):
        selection = self.table.selection()
        if not selection or int(selection[0]) == self.current_motor:
            return
        try:
            self._apply_editor()
            mid = int(selection[0])
            hand = self.hand()
            defaults = midpoint_motors(hand, self.settings_path)
            entry = self.draft.get(str(mid), defaults.get(str(mid), {}))
            self.current_motor = mid
            self.include.set(str(mid) in self.draft)
            self.position.set(str(entry.get('position_counts', '')))
            self.speed.set(str(entry.get('speed_counts_s', 180)))
        except Exception as exc:
            self.status.set(str(exc))

    def save(self):
        try:
            if self.controller.snapshot()[0] in ('connecting', 'recovering', 'disconnecting'):
                raise ValueError('Wait for movement to stop before saving')
            self._apply_editor()
            hand = self.hand()
            key = save_pose(hand, self.settings_path, self.pose_id, self.name.get(), self.draft)
            self.reload(key)
            limits = LegacyLimits(hand, self.settings_path)
            pending = [mid for mid, row in self.draft.items()
                       if pose_calibration_issue(hand, limits, int(mid), row)]
            status = 'Pose saved / No movement sent'
            if pending:
                status += ' / Pose targets still pending: ' + ', '.join(pending)
            self.status.set(status)
            return True
        except Exception as exc:
            self.status.set(str(exc))
            return False

    def delete(self):
        try:
            if self.controller.snapshot()[0] in ('connecting', 'recovering', 'disconnecting'):
                raise ValueError('Wait for movement to stop before deleting')
            delete_pose(self.hand(), self.pose_id)
            self.reload()
            self.status.set('Pose deleted / No movement sent')
        except Exception as exc:
            self.status.set(str(exc))

    def make_default(self):
        try:
            if self.controller.snapshot()[0] in ('connecting', 'recovering', 'disconnecting'):
                raise ValueError('Wait for movement to stop before changing the default')
            if self.has_changes() or self.pose_id is None:
                raise ValueError('Save the pose before using it on connection')
            set_startup_pose(self.hand(), self.settings_path, self.pose_id)
            self.reload(self.pose_id)
            self.status.set('Default saved. It will be used on the next connection; no movement sent now.')
        except Exception as exc:
            self.status.set(str(exc))

    def capture(self):
        try:
            if self._capturing:
                return
            self._apply_editor()
            if not self.draft:
                raise ValueError('Include at least one motor')
            self.controller.read_pose(tuple(map(int, self.draft)))
            self._capturing = True
            self.status.set('Reading positions / No movement')
        except Exception as exc:
            self.status.set(str(exc))

    def move(self, *, skip_unready=False, pose_id=None):
        try:
            selected = self.pose_id if pose_id is None else pose_id
            if selected is None or (selected == self.pose_id and self.has_changes()):
                raise ValueError('Save your changes before moving to this pose')
            if skip_unready:
                self.controller.move_pose(selected, skip_unready=True)
            else:
                self.controller.move_pose(selected)
            self._moving = True
            self.status.set('Starting saved pose / Stop or Esc to cancel')
        except Exception as exc:
            self.status.set(str(exc))

    def load_sequence_preset(self, event=None):
        self.sequence_order.set(', '.join(self.editor_name(name) for name in SEQUENCES[self.sequence_preset.get()]))

    def selected_axis_slot(self):
        from .vision.axis_calibration import CAPTURE_LABELS

        index = self.axis_sample.current()
        if index < 0:
            raise ValueError('Select an axis capture.')
        return tuple(CAPTURE_LABELS)[index]

    def replay_axis_sample(self):
        try:
            self.controller.replay_axis_sample(self.selected_axis_slot())
            self._moving = True
            self.status.set('Checking axis captures...')
        except ValueError as exc:
            self.status.set(str(exc))

    def record_axis_thumb(self):
        try:
            self.controller.record_axis_thumb(self.selected_axis_slot())
            self._moving = True
            self.status.set('Reading thumb positions...')
        except ValueError as exc:
            self.status.set(str(exc))

    def play_sequence(self, *, preset=None):
        try:
            if preset is None:
                names = [name.strip() for name in self.sequence_order.get().replace(',', ',').split(',') if name.strip()]
                cycles, hold = int(self.sequence_cycles.get()), float(self.sequence_hold.get())
            else:
                names, cycles, hold = SEQUENCES[preset], 1, .5
            self.controller.move_pose_sequence(names, cycles, hold)
            self._moving = True
            self.status.set('Checking sequence...')
        except Exception as exc:
            self.status.set(str(exc))

    def refresh(self):
        if self._closed:
            return
        state, message, _ = self.controller.snapshot()
        busy = state in ('connecting', 'recovering', 'disconnecting')
        for button in (self.new_button, self.include_button):
            button.configure(state='disabled' if busy else 'normal')
        manage_state = 'disabled' if busy else 'normal'
        if str(self.manage_button.cget('state')) != manage_state:
            self.manage_button.configure(state=manage_state)
        self.name_entry.configure(state='disabled' if busy else 'normal')
        option_state = 'normal' if self.pose_id is not None and not busy else 'disabled'
        for index in (0, 1):
            if str(self.manage_menu.entrycget(index, 'state')) != option_state:
                self.manage_menu.entryconfigure(index, state=option_state)
        self.pose_box.configure(state='disabled' if busy else 'readonly')
        for button in (self.save_button, self.partial_move_button, self.sequence_button):
            button.configure(state='normal' if state == 'connected' and not busy else 'disabled')
        self.sequence_preset.configure(state='disabled' if busy else 'readonly')
        for field in (self.sequence_entry, self.sequence_cycles, self.sequence_hold):
            field.configure(state='disabled' if busy else 'normal')
        if (self._moving or self._capturing) and state in ('recovering', 'error'):
            self.status.set(message)
        if self._moving and not busy:
            self._moving = False
            self.status.set(message)
        if (self._moving or self._capturing) and state == 'recovering':
            if not self.stop_action.winfo_manager():
                self.stop_action.pack(side='right')
        else:
            self.stop_action.pack_forget()
        can_play = state == 'connected' and not busy
        self.axis_sample.configure(state='disabled' if busy else 'readonly')
        self.axis_play.configure(state='normal' if can_play else 'disabled')
        self.thumb_record.configure(state='normal' if can_play else 'disabled')
        for button in self.quick_pose_buttons:
            button.configure(state='normal' if can_play else 'disabled')
        for preset, (button, _) in self.quick_sequences.items():
            button.configure(state='normal' if can_play and preset in self._ready_presets else 'disabled')
        if self._capturing and state not in ('recovering', 'disconnecting'):
            self._capturing = False
            data = self.controller.take_captured_pose()
            if data is not None:
                try:
                    hand = self.hand()
                    limits = LegacyLimits(hand, self.settings_path)
                    captured, skipped = {}, []
                    for key, previous in self.draft.items():
                        if key not in data:
                            skipped.append(f'{key}: limits/direction unconfirmed')
                            continue
                        position = data[key]['position_counts']
                        row = dict(position_counts=position, speed_counts_s=previous['speed_counts_s'])
                        target = validate_motors(hand, limits, {key: row})[key]
                        if target['position_counts'] != position:
                            skipped.append(f'{key}: {position} / Target outside the calibrated range')
                            continue
                        captured[key] = target
                    if captured:
                        if self.pose_id is None:
                            self.draft = captured
                        else:
                            saved = read_poses(hand)['poses'][self.pose_id]['motors']
                            self.draft = {key: saved[key] for key in self.draft if key in saved}
                            self.draft.update(captured)
                        self.current_motor, self.dirty = None, True
                        if self.save() and skipped:
                            self.status.set(self.status.get() + ' / Skipped motors: ' + '; '.join(skipped))
                    else:
                        self.status.set('No measured targets were saved / ' + '; '.join(skipped))
                except ValueError as exc:
                    self.status.set(f'Capture not applied / {exc}')
            else:
                self.status.set(message)
        self._after = self.after(100, self.refresh)

    def close(self):
        self._closed = True
        if self._after:
            self.after_cancel(self._after)
        for sequence, binding in self._bindings:
            self.top.unbind(sequence, binding)
