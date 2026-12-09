"""Editor for named motor positions, preserving stored movement speeds."""
from .utils.ui_language import tr, display_var, DisplayCombobox
import copy
from types import SimpleNamespace
import tkinter as tk
from tkinter import ttk

from .hand_config import OrcaHandConfig
from .joint_jog import JOINT_LABELS
from .legacy_control import LegacyLimits, LegacyJogWorker
from .manual_control import motor_records
from .utils.tk_display import focus_in_window
from .utils.tk_theme import BG, FONT, show_pressed_arrow
from .motor_poses import (calibration_signature, delete_pose, midpoint_motors, pose_calibration_issue,
                          pose_path, read_poses, save_pose, set_startup_pose, validate_motors)

SEQUENCES = {
    'open_close': ('paper', 'rock', 'paper'),
    'pinch_cycle': ('paper', 'pinch', 'paper'),
    'main': ('paper', 'power_grasp', 'pinch'),
    'abduction': ('fan_out', 'fan_in', 'spread_grasp'),
}
SEQUENCE_LABELS = {
    'open_close': '张合循环',
    'pinch_cycle': '捏合循环',
    'main': '抓握与捏合',
    'abduction': '展指与抓握',
}
POSE_LABELS = {
    'paper': '张手', 'rock': '握拳', 'scissors': '剪刀', 'pinch': '捏合',
    'power_grasp': '全手抓握', 'fan_out': '展指', 'fan_in': '并指', 'spread_grasp': '展指后抓握',
}


class MotorPosesPage(ttk.Frame):
    def __init__(self, parent, settings_path, controller, config_provider, px, is_visible=None):
        super().__init__(parent)
        self.settings_path, self.controller, self.config_provider = settings_path, controller, config_provider
        self.pose_id, self.draft, self.current_motor = None, {}, None
        self.dirty, self._closed, self._capturing = False, False, False
        self._moving = False
        self.is_visible = is_visible or self.winfo_ismapped
        self.worker = None
        self._held = None
        self._holding = False
        self._hold_timer = self._key_release = None
        self._bindings = []
        self.top = self.winfo_toplevel()
        self.feedback = tk.StringVar(self, '')
        self._after = None
        self.pose_choice = tk.StringVar(self)
        self.name = tk.StringVar(self, 'Custom center')
        self.position, self.speed = tk.StringVar(self), tk.StringVar(self, '180')
        self.include = tk.BooleanVar(self, True)
        self.status, self.startup = tk.StringVar(self), tk.StringVar(self)
        self.motor_label = tk.StringVar(self, 'Select a motor below')
        p = px
        status_row = ttk.Frame(self)
        status_row.pack(side='bottom', fill='x', pady=(p(6), 0))
        ttk.Label(status_row, textvariable=display_var(self.status), wraplength=p(590)).pack(
            side='left', fill='x', expand=True)
        self.stop_action = ttk.Button(status_row, text='停止当前动作', command=self.stop, style='Danger.TButton')
        self.views = ttk.Notebook(self)
        self.views.pack(fill='both', expand=True)
        self.quick_view = ttk.Frame(self.views, padding=p(10))
        self.edit_view = ttk.Frame(self.views, padding=p(8))
        self.views.add(self.quick_view, text='快速执行')
        self.views.add(self.edit_view, text='姿态编辑')
        self._build_quick_view(p)
        self.views.bind('<<NotebookTabChanged>>', self._view_changed)

        row = ttk.Frame(self.edit_view)
        row.pack(fill='x', pady=(0, p(8)))
        self.pose_box = DisplayCombobox(row, textvariable=self.pose_choice, state='readonly')
        self.pose_box.pack(side='left', fill='x', expand=True)
        self.pose_box.bind('<<ComboboxSelected>>', self.load_selected)
        self.new_button = ttk.Button(row, text=tr('New pose'), command=self.new_pose)
        self.new_button.pack(side='left', padx=p(6))
        ttk.Label(self.edit_view, textvariable=display_var(self.startup), style='Muted.TLabel').pack(anchor='w', pady=(0, p(8)))
        name_row = ttk.Frame(self.edit_view)
        name_row.pack(fill='x', pady=(0, p(8)))
        ttk.Label(name_row, text=tr('Pose name')).pack(side='left', padx=(0, p(10)))
        self.name_entry = ttk.Entry(name_row, textvariable=self.name)
        self.name_entry.pack(fill='x', expand=True)
        self.name_entry.bind('<KeyRelease>', lambda event: self.mark_dirty())
        self.name_entry.bind('<Return>', lambda event: self.capture())

        dock = ttk.Frame(self.edit_view, padding=p(8))
        dock.pack(side='bottom', fill='x')
        ttk.Label(dock, textvariable=display_var(self.motor_label)).pack(anchor='w', pady=(0, p(6)))
        jog = ttk.Frame(dock)
        jog.pack(fill='x', pady=(0, p(6)))
        self.minus = ttk.Button(jog, text=tr('\u2190 Move'), style='Jog.TButton')
        self.plus = ttk.Button(jog, text=tr('Move \u2192'), style='Jog.TButton')
        for button, sign in ((self.minus, -1), (self.plus, 1)):
            button.pack(side='left', padx=(0, p(6)))
            button.bind('<ButtonPress-1>', lambda event, s=sign: self.press(s))
            button.bind('<ButtonRelease-1>', lambda event: self.release_arrow())
            button.bind('<Leave>', lambda event: self.release_arrow()
                        if self._held and self._held[1] == 'mouse' else None)
        ttk.Label(jog, textvariable=display_var(self.feedback), wraplength=p(450)).pack(side='left', padx=p(8))
        editor = ttk.Frame(dock)
        self.editor = editor
        editor.pack(fill='x')
        ttk.Checkbutton(editor, text=tr('Include motor'), variable=self.include, command=self.mark_dirty).pack(side='left')
        ttk.Label(editor, text=tr('Target (counts)')).pack(side='left', padx=(p(12), p(6)))
        ttk.Label(editor, textvariable=self.position, width=8).pack(side='left')
        actions = ttk.Frame(dock)
        actions.pack(fill='x', pady=p(10))
        self.save_button = ttk.Button(actions, text=tr('Save pose'), command=self.capture, style='Primary.TButton')
        self.save_button.pack(side='left')
        self.default_button = ttk.Button(actions, text=tr('Use on connection'), command=self.make_default)
        self.default_button.pack(side='left', padx=p(8))
        self.delete_button = ttk.Button(actions, text=tr('Delete pose'), command=self.delete,
                                       style='Danger.TButton')
        self.delete_button.pack(side='right')
        motion = ttk.Frame(dock)
        motion.pack(fill='x', pady=(0, p(8)))
        self.move_button = ttk.Button(motion, text=tr('Move to saved pose'), command=self.move)
        self.move_button.pack(side='left')
        self.partial_move_button = ttk.Button(motion, text=tr('Move calibrated motors only'),
                                              command=lambda: self.move(skip_unready=True))
        self.partial_move_button.pack(side='left', padx=p(8))
        sequence = ttk.LabelFrame(dock, text=tr('Pose sequences'), padding=p(6))
        sequence.pack(fill='x', pady=(0, p(6)))
        self.sequence_preset = ttk.Combobox(sequence, values=tuple(SEQUENCES), state='readonly', width=14)
        self.sequence_preset.set('open_close')
        self.sequence_preset.grid(row=0, column=0, sticky='w')
        self.sequence_preset.bind('<<ComboboxSelected>>', self.load_sequence_preset)
        self.sequence_order = tk.StringVar(self)
        self.sequence_entry = ttk.Entry(sequence, textvariable=self.sequence_order)
        self.sequence_entry.grid(row=0, column=1, columnspan=4, sticky='ew', padx=p(6))
        ttk.Label(sequence, text=tr('Cycles')).grid(row=1, column=0, sticky='w', pady=(p(5), 0))
        self.sequence_cycles = ttk.Spinbox(sequence, from_=1, to=100, width=5)
        self.sequence_cycles.set('1')
        self.sequence_cycles.grid(row=1, column=1, sticky='w', pady=(p(5), 0))
        ttk.Label(sequence, text=tr('Hold seconds')).grid(row=1, column=2, sticky='e', pady=(p(5), 0))
        self.sequence_hold = ttk.Spinbox(sequence, from_=0, to=60, increment=.5, width=6)
        self.sequence_hold.set('0.5')
        self.sequence_hold.grid(row=1, column=3, sticky='w', padx=p(6), pady=(p(5), 0))
        self.sequence_button = ttk.Button(sequence, text=tr('Play sequence'), command=self.play_sequence)
        self.sequence_button.grid(row=1, column=4, sticky='e', pady=(p(5), 0))
        sequence.columnconfigure(1, weight=1)
        self.load_sequence_preset()
        table_frame = ttk.Frame(self.edit_view)
        table_frame.pack(fill='both', expand=True)
        self.table = ttk.Treeview(table_frame, columns=('use', 'motor', 'joint', 'target'),
                                 show='headings', selectmode='browse', height=7)
        for key, title, width in (('use', 'Included', 65), ('motor', 'Motor', 55), ('joint', 'Joint', 220),
                                  ('target', 'Target (counts)', 130)):
            self.table.heading(key, text=tr(title))
            self.table.column(key, width=p(width), minwidth=p(40), anchor='center')
        self.table.pack(side='left', fill='both', expand=True)
        scroll = ttk.Scrollbar(table_frame, command=self.table.yview)
        scroll.pack(side='right', fill='y')
        self.table.configure(yscrollcommand=scroll.set)
        self.table.bind('<<TreeviewSelect>>', self.select_motor)
        for sequence, callback in (
            ('<KeyPress-Left>', lambda e: self.key_press(e, -1)),
            ('<KeyPress-Right>', lambda e: self.key_press(e, 1)),
            ('<KeyRelease-Left>', lambda e: self.key_release(-1)),
            ('<KeyRelease-Right>', lambda e: self.key_release(1)),
            ('<Escape>', self.escape), ('<FocusOut>', self.focus_out), ('<MouseWheel>', self._scroll_quick)):
            self._bindings.append((sequence, self.top.bind(sequence, callback, add='+')))
        self.reload()
        self.refresh()

    def _build_quick_view(self, p):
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

        ttk.Label(content, text='已保存姿态', font=(FONT, 11, 'bold')).pack(anchor='w', pady=(p(2), p(8)))
        self.quick_poses = ttk.Frame(content)
        self.quick_poses.pack(fill='x')
        self.quick_pose_buttons = []
        ttk.Label(content, text='动作序列', font=(FONT, 11, 'bold')).pack(anchor='w', pady=(p(18), p(4)))
        ttk.Label(content, text='快捷播放 1 轮，每步停留 0.5 秒。', style='Muted.TLabel').pack(anchor='w', pady=(0, p(8)))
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
            note = ttk.Label(tile, style='Muted.TLabel', wraplength=p(230))
            note.pack(anchor='w', pady=(p(3), 0))
            self.quick_sequences[preset] = (button, note)

    def _reload_quick_poses(self):
        for child in self.quick_poses.winfo_children():
            child.destroy()
        self.quick_pose_buttons.clear()
        if not self._choices:
            ttk.Label(self.quick_poses, text='在「姿态编辑」保存姿态后，即可在这里执行。',
                      style='Muted.TLabel').grid(sticky='w')
        for index, (pose_id, name) in enumerate(self._choices.items()):
            button = ttk.Button(self.quick_poses, text=POSE_LABELS.get(name.casefold(), name),
                                style='Launch.TButton', state='disabled',
                                command=lambda selected=pose_id: self.move(pose_id=selected))
            button.grid(row=index // 2, column=index % 2, sticky='ew', padx=(0, 8), pady=(0, 6))
            self.quick_pose_buttons.append(button)
        names = [name.casefold() for name in self._choices.values()]
        self._ready_presets = set()
        for preset, (_, note) in self.quick_sequences.items():
            missing = [name for name in dict.fromkeys(SEQUENCES[preset]) if names.count(name) != 1]
            if missing:
                note.configure(text='待确认 ' + '、'.join(POSE_LABELS.get(name, name) for name in missing))
            else:
                note.configure(text=' → '.join(POSE_LABELS.get(name, name) for name in SEQUENCES[preset]))
                self._ready_presets.add(preset)

    def _view_changed(self, event):
        if self.views.select() == str(self.quick_view) and self.worker:
            try:
                self.release_hand()
            except RuntimeError as exc:
                self.status.set(str(exc))

    def _scroll_quick(self, event):
        if (self.is_visible() and self.views.select() == str(self.quick_view)
                and str(event.widget).startswith(str(self.quick_view) + '.')):
            self.quick_canvas.yview_scroll(-int(event.delta / 120), 'units')
            return 'break'

    def press(self, sign, source='mouse'):
        if self._held is not None or not self.is_visible():
            return 'break'
        try:
            state, _, hand = self.controller.snapshot()
            if state != 'connected' or hand is None or self.current_motor is None:
                raise ValueError('Connect the hand and select a motor first')
            LegacyLimits(hand, self.settings_path).require_ready([self.current_motor])
            if self.worker:
                self.release_hand()
            joint = next(j for j, mid in hand.config.joint_to_motor_map.items() if mid == self.current_motor)
            self.worker = LegacyJogWorker(hand, self.settings_path, [joint], sign)
            self._held = (sign, source)
            show_pressed_arrow(self.minus, self.plus, sign)
            self._hold_timer = self.after(350, self.begin_hold)
            self.table.focus_set()
        except Exception as exc:
            self.status.set(str(exc))
        return 'break'

    def begin_hold(self):
        self._hold_timer = None
        if self.worker and self._held:
            try:
                self._holding = self.worker.hold(self._held[0])
            except (OSError, ValueError) as exc:
                self.stop()
                self.status.set(str(exc))

    def release_arrow(self):
        for token in (self._hold_timer, self._key_release):
            if token:
                self.after_cancel(token)
        self._hold_timer = self._key_release = None
        if self._holding and self.worker:
            self.worker.halt()
        self._held, self._holding = None, False
        show_pressed_arrow(self.minus, self.plus, None)
        return 'break'

    def key_press(self, event, sign):
        if (not self.is_visible() or not str(event.widget).startswith(str(self.edit_view) + '.')
                or event.widget.winfo_class() in ('Entry', 'TEntry', 'TCombobox', 'Spinbox', 'TSpinbox', 'Text')):
            return
        if self._key_release:
            self.after_cancel(self._key_release)
            self._key_release = None
        return self.press(sign, 'keyboard')

    def key_release(self, sign):
        if self._held == (sign, 'keyboard'):
            self._key_release = self.after_idle(self.release_arrow)
            return 'break'

    def focus_out(self, event=None):
        if not self._closed:
            self.after_idle(self._check_focus)

    def _check_focus(self):
        if not self._closed and self.worker and not focus_in_window(self.top):
            self.release_hand()

    def escape(self, event=None):
        if self.is_visible():
            self.stop()
            return 'break'

    def stop(self):
        recovering = self.controller.snapshot()[0] == 'recovering'
        jogging = self.worker is not None
        self.controller.stop_recovery()
        try:
            self.release_hand()
        except RuntimeError as exc:
            self.status.set(str(exc))
        else:
            if recovering:
                self.status.set('Stopping the current action...')
            elif jogging:
                self.status.set('Stopped / Selected joint torque released')

    def release_hand(self):
        self.release_arrow()
        if self.worker:
            worker = self.worker
            worker.close()
            _, _, samples = worker.snapshot()
            self.worker = None
            sample = samples.get(worker.joints[0], {})
            position = sample.get('position_counts')
            if position is not None and worker.ids[0] == self.current_motor:
                raw_position = position
                try:
                    entry = self.normalize_motor(position, int(self.speed.get()))
                except ValueError as exc:
                    self.feedback.set(f'Position {raw_position} counts / Target not updated')
                    self.status.set(str(exc))
                    return
                position = entry['position_counts']
                self.position.set(str(position))
                self.include.set(True)
                self._apply_editor()
                self.dirty = True
                row = list(self.table.item(str(self.current_motor), 'values'))
                row[0], row[3] = 'Yes', position
                self.table.item(str(self.current_motor), values=tr(row))
                self.feedback.set(f'Position {raw_position} counts / Target {position}'
                                  + (' (limited to saved boundary)' if position != raw_position else '')
                                  + ' / Save pose to keep it')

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
        if self.views.select() == str(self.edit_view):
            self.table.focus_set()

    def _draft_values(self):
        return (self.name.get(), {key: (value['position_counts'], value['speed_counts_s'])
                                for key, value in self.draft.items()})

    def has_changes(self):
        self._apply_editor()
        return self.dirty or self._draft_values() != self._saved_values

    def reload(self, selected=None):
        self._store_path = pose_path(self.hand())
        data = read_poses(self.hand())
        self._choices = {key: item['name'] for key, item in data['poses'].items()}
        self._reload_quick_poses()
        self.pose_box.configure(values=list(self._choices.values()))
        self.startup.set('On connection: ' + self._choices.get(data['startup'], 'No automatic movement'))
        self.pose_id = selected or data['startup'] or next(iter(self._choices), None)
        if self.pose_id is None:
            self.new_pose()
            return
        self.pose_choice.set(self._choices[self.pose_id])
        self.load_selected()

    def load_selected(self, event=None):
        self.release_hand()
        self.pose_id = next(key for key, name in self._choices.items() if name == self.pose_choice.get())
        hand = self.hand()
        pose = read_poses(hand)['poses'][self.pose_id]
        self.draft = copy.deepcopy(pose['motors'])
        self.name.set(pose['name'])
        self.dirty = False
        self._saved_values = self._draft_values()
        self.current_motor = None
        self.render()
        if event is not None:
            self.table.focus_set()
        self.status.set('')

    def new_pose(self):
        self.release_hand()
        self.pose_id = None
        self.name.set(self.next_pose_name())
        self.pose_choice.set(self.name.get() + ' (not saved)')
        self.draft = midpoint_motors(self.hand(), self.settings_path)
        self.current_motor, self.dirty = None, True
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

    def normalize_motor(self, position, speed):
        hand = self.hand()
        key = str(self.current_motor)
        return validate_motors(hand, LegacyLimits(hand, self.settings_path),
                               {key: dict(position_counts=position, speed_counts_s=speed)})[key]

    def select_motor(self, event=None):
        selection = self.table.selection()
        if not selection or int(selection[0]) == self.current_motor:
            return
        try:
            self.release_hand()
            self._apply_editor()
            mid = int(selection[0])
            hand = self.hand()
            defaults = midpoint_motors(hand, self.settings_path)
            entry = self.draft.get(str(mid), defaults.get(str(mid), {}))
            self.current_motor = mid
            self.include.set(str(mid) in self.draft)
            self.position.set(str(entry.get('position_counts', '')))
            self.speed.set(str(entry.get('speed_counts_s', 180)))
            joint = next(j for j, motor in hand.config.joint_to_motor_map.items() if motor == mid)
            limits = LegacyLimits(hand, self.settings_path)
            detail = 'Mark both limits and directions first'
            if limits.ready(mid):
                start, span = limits.arc_for(mid, limits.directions)
                detail = f'Safe target: {(start + 35) % 4096} to {(start + span - 35) % 4096} along marked travel'
                if self.pose_id and str(mid) in self.draft and entry.get('calibration') != calibration_signature(hand, limits, mid):
                    detail += ' / pose target needs confirmation'
            self.motor_label.set(f'{mid:02d} / {JOINT_LABELS.get(joint, joint)} / {detail}')
            record = next(row for row in motor_records(hand, self.settings_path) if row['motor'] == mid)
            self.minus.configure(text=tr('\u2190 ' + record['left']))
            self.plus.configure(text=tr(record['right'] + ' \u2192'))
            self.minus.configure(style='Jog.TButton')
            self.plus.configure(style='Jog.TButton')
            if event is not None:
                self.table.focus_set()
        except Exception as exc:
            self.status.set(str(exc))

    def save(self):
        try:
            self.release_hand()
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
            self.release_hand()
            delete_pose(self.hand(), self.pose_id)
            self.reload()
            self.status.set('Pose deleted / No movement sent')
        except Exception as exc:
            self.status.set(str(exc))

    def make_default(self):
        try:
            self.release_hand()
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
            self.release_hand()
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
            self.release_hand()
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
        self.sequence_order.set(', '.join(SEQUENCES[self.sequence_preset.get()]))

    def play_sequence(self, *, preset=None):
        try:
            self.release_hand()
            if preset is None:
                names = [name.strip() for name in self.sequence_order.get().replace('，', ',').split(',') if name.strip()]
                cycles, hold = int(self.sequence_cycles.get()), float(self.sequence_hold.get())
            else:
                names, cycles, hold = SEQUENCES[preset], 1, .5
            self.controller.move_pose_sequence(names, cycles, hold)
            self._moving = True
            self.status.set('正在检查动作序列…')
        except Exception as exc:
            self.status.set(str(exc))

    def refresh(self):
        if self._closed:
            return
        state, message, _ = self.controller.snapshot()
        if self.worker:
            if state != 'connected' or not self.is_visible():
                self.release_hand()
            else:
                jog_message, ready, samples = self.worker.snapshot()
                self.status.set(jog_message)
                sample = samples.get(self.worker.joints[0], {})
                self.feedback.set(f"Position {sample.get('position_counts', '--')} counts / Release to stop")
                for button, sign in ((self.minus, -1), (self.plus, 1)):
                    button.configure(style='Limit.Jog.TButton' if sample.get('limit_direction') == sign else 'Jog.TButton')
                if (ready and self._held is None) or not self.worker.engaged:
                    self.release_hand()
        busy = state in ('connecting', 'recovering', 'disconnecting') or self.worker is not None
        for widget in self.editor.winfo_children():
            if isinstance(widget, (ttk.Entry, ttk.Button, ttk.Checkbutton)):
                widget.configure(state='disabled' if busy else 'normal')
        for button in (self.minus, self.plus):
            button.configure(state='normal' if state == 'connected' else 'disabled')
        show_pressed_arrow(self.minus, self.plus, self._held[0] if self._held else None)
        for button in (self.default_button, self.new_button):
            button.configure(state='disabled' if busy else 'normal')
        self.name_entry.configure(state='disabled' if busy else 'normal')
        self.delete_button.configure(state='normal' if self.pose_id is not None and not busy else 'disabled')
        self.pose_box.configure(state='disabled' if busy else 'readonly')
        for button in (self.save_button, self.move_button, self.partial_move_button, self.sequence_button):
            button.configure(state='normal' if state == 'connected' and not busy else 'disabled')
        self.sequence_preset.configure(state='disabled' if busy else 'readonly')
        for field in (self.sequence_entry, self.sequence_cycles, self.sequence_hold):
            field.configure(state='disabled' if busy else 'normal')
        if state in ('recovering', 'error'):
            self.status.set(message)
        if self._moving and not busy:
            self._moving = False
            self.status.set(message)
        if self._moving and state == 'recovering':
            if not self.stop_action.winfo_manager():
                self.stop_action.pack(side='right')
        else:
            self.stop_action.pack_forget()
        can_play = state == 'connected' and not busy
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
        self.release_hand()
