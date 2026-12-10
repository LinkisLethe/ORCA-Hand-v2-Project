"""A compact select, move, label, and mark workflow for motor limits."""
from .utils.ui_language import tr, display_var, DisplayCombobox
import queue
import threading
from pathlib import Path
from types import SimpleNamespace
import tkinter as tk
from tkinter import ttk

from .commissioning import CommissioningCaps, limit_store_path
from .legacy_control import LegacyMarkSession as CommissioningSession, LegacyMarkWorker as CommissioningWorker, read_feedback
from .joint_jog import JOINT_LABELS
from .manual_control import motor_records
from .utils.tk_theme import SURFACE, INK, MUTED, ACCENT, FONT, card, show_pressed_arrow
from .utils.tk_display import focus_in_window
from .hand_config import OrcaHandConfig
from .manual_limits import ENDPOINT_MARGIN_COUNTS, arc_for, direction_path
from .utils.record_labels import direction_label


class CommissioningPage(ttk.Frame):
    def __init__(self, parent, settings_path, hand_provider, px, is_visible, config_provider=None):
        super().__init__(parent)
        self.settings_path = Path(settings_path)
        self.hand_provider, self.is_visible = hand_provider, is_visible
        self.config_provider = config_provider or (lambda: Path(__file__).resolve().parents[1] / 'configs' / 'sts3215-right' / 'config.yaml')
        self._offline_hand = None
        self._offline_stamp = None
        self._focus_return = None
        self._display_connection_state = None
        self.worker = None
        self._closed = False
        self._after = None
        self._pending_action = None
        self._probe_pending = False
        self._probe_results = queue.SimpleQueue()
        self._generation = 0
        self._table_stamp = None
        self._choices, self._records = {}, {}
        self._confirmed_directions = {}
        self._last_sign = None
        self._last_worker_message = None
        self._held = None
        self._holding = False
        self._hold_timer = None
        self._key_release = None
        self._key_bindings = []
        self._slider_active = False
        self._slider_sign = 0
        self._slider_applied = None
        self.joint_name = tk.StringVar(self)
        self.mark_joint = tk.StringVar(self)
        self.mark_direction = tk.StringVar(self)
        self.status = tk.StringVar(self, 'Select a motor. Then use the arrows to move it.')
        self.feedback = tk.StringVar(self, 'Position and current appear automatically.')
        p = px

        # Reserve movement and marking controls so the records alone scroll.
        dock = card(self, p, 12)
        dock.pack(side='bottom', fill='x', pady=(p(10), 0))
        actions = tk.Frame(dock, bg=SURFACE)
        actions.pack(fill='x')
        self.minus = ttk.Button(actions, text=tr('\u2190 Move'), style='Jog.TButton', command=lambda: self.step(-1))
        self.minus.pack(side='left', padx=(0, p(8)))
        self.plus = ttk.Button(actions, text=tr('Move \u2192'), style='Jog.TButton', command=lambda: self.step(1))
        self.plus.pack(side='left')
        for button, sign in ((self.minus, -1), (self.plus, 1)):
            button.bind('<ButtonPress-1>', lambda event, value=sign: self.press(value))
            button.bind('<ButtonRelease-1>', lambda event: self.release_arrow())
            button.bind('<Leave>', lambda event: self.release_arrow() if self._held and self._held[1] == 'mouse' else None)
        self.stop_button = ttk.Button(actions, text=tr('Stop / Release torque'), style='Danger.TButton', command=self.stop)
        self.stop_button.pack(side='right')
        self.slider = tk.Scale(
            dock, orient='horizontal', from_=-1, to=1, resolution=1, showvalue=False,
            bg=SURFACE, troughcolor='#e4edf4', activebackground=ACCENT,
            highlightbackground=SURFACE, sliderlength=p(22), borderwidth=1,
            takefocus=False, state='disabled', command=self.slider_changed,
        )
        self.slider.pack(fill='x', pady=(p(3), 0))
        self.slider.bind('<ButtonPress-1>', self.press_slider)
        self.slider.bind('<ButtonRelease-1>', self.release_slider)
        self.slider.bind('<Leave>', self.release_slider)
        tk.Label(dock, text='Hold and drag the slider slowly; release to stop.', bg=SURFACE, fg=MUTED, anchor='w').pack(fill='x')
        tk.Label(dock, textvariable=display_var(self.feedback), bg=SURFACE, fg=MUTED, anchor='w',
                 font=(FONT, 10)).pack(fill='x', pady=p(8))
        form = tk.Frame(dock, bg=SURFACE)
        form.pack(fill='x')
        for column, (label, variable) in enumerate((('Joint name', self.mark_joint), ('Movement direction', self.mark_direction))):
            form.columnconfigure(column, weight=1, uniform='mark')
            tk.Label(form, text=tr(label), bg=SURFACE, fg=INK, anchor='w').grid(row=0, column=column, sticky='w')
            if column == 0:
                self.joint_entry = ttk.Entry(form, textvariable=variable)
                entry = self.joint_entry
            else:
                self.direction_entry = DisplayCombobox(form, textvariable=variable,
                    values=['Inward', 'Outward', 'Left', 'Right', 'Clockwise', 'Counterclockwise'])
                entry = self.direction_entry
            entry.grid(row=1, column=column, sticky='ew', padx=(0, p(10) if column == 0 else 0), pady=p(4))
        self.mark_button = ttk.Button(dock, text=tr('Mark current limit'), style='Primary.TButton', command=self.mark_current)
        self.mark_button.pack(anchor='w', pady=p(6))
        tk.Label(dock, textvariable=display_var(self.status), bg=SURFACE, fg=ACCENT, anchor='w',
                 justify='left', wraplength=p(750)).pack(fill='x', pady=(p(4), 0))

        toolbar = ttk.Frame(self)
        toolbar.pack(fill='x', pady=(0, p(8)))
        ttk.Label(toolbar, text=tr('Motor'), font=(FONT, 11, 'bold')).pack(side='left', padx=(0, p(10)))
        self.joint_box = DisplayCombobox(toolbar, textvariable=self.joint_name, state='readonly', width=45)
        self.joint_box.pack(side='left', fill='x', expand=True)
        self.joint_box.bind('<<ComboboxSelected>>', self.select_joint)
        self.direction_entry.bind('<<ComboboxSelected>>', lambda event: self.schedule_control_focus())
        for editor in (self.joint_entry, self.direction_entry):
            editor.bind('<Return>', lambda event: self.schedule_control_focus())
        for editor in (self.joint_box, self.joint_entry, self.direction_entry):
            editor.bind('<FocusIn>', lambda event: self.release_arrow(), add='+')
        ttk.Label(self, text='Select a motor > Move to each endpoint in small steps > Confirm directions and save both ends.',
                  style='Muted.TLabel').pack(anchor='w', pady=(0, p(8)))
        records_frame = ttk.Frame(self)
        records_frame.pack(fill='both', expand=True)
        self.records_table = ttk.Treeview(records_frame, columns=('motor', 'joint', 'left', 'right', 'state'), show='headings', height=4)
        for key, title, width in (('motor', 'Motor', 45), ('joint', 'Joint', 195), ('left', '\u2190 Limit', 140),
                                   ('right', 'Limit \u2192', 140), ('state', 'Record', 90)):
            self.records_table.heading(key, text=tr(title))
            self.records_table.column(key, width=p(width), minwidth=p(40), anchor='center')
        self.records_table.pack(side='left', fill='both', expand=True)
        scrollbar = ttk.Scrollbar(records_frame, command=self.records_table.yview)
        scrollbar.pack(side='right', fill='y')
        self.records_table.configure(yscrollcommand=scrollbar.set)
        self.records_table.bind('<<TreeviewSelect>>', self.select_record)
        self.top = self.winfo_toplevel()
        self._escape = self.top.bind('<Escape>', lambda event: self.stop() if self.is_visible() else None, add='+')
        self._focus = self.top.bind('<FocusOut>', lambda event: self.after_idle(self.check_focus), add='+')
        for key, sign in (('Left', -1), ('Right', 1)):
            self._key_bindings.append((f'<KeyPress-{key}>', self.top.bind(f'<KeyPress-{key}>', lambda event, value=sign: self.key_press(event, value), add='+')))
            self._key_bindings.append((f'<KeyRelease-{key}>', self.top.bind(f'<KeyRelease-{key}>', lambda event, value=sign: self.key_release(value), add='+')))
        self.refresh()

    def selected_joint(self):
        return self._choices.get(self.joint_name.get()) or next((joint for joint, label in JOINT_LABELS.items() if label == self.joint_name.get()), None)

    def refresh_records(self):
        state, _, hand = self.hand_provider()
        if state != 'connected' or hand is None:
            path = Path(self.config_provider()).resolve()
            config_stamp = (str(path), path.stat().st_mtime_ns)
            if config_stamp != self._offline_stamp:
                self._offline_hand = SimpleNamespace(config=OrcaHandConfig.from_config_path(config_path=str(path)))
                self._offline_stamp = config_stamp
            hand = self._offline_hand
        paths = (limit_store_path(hand), self.settings_path, direction_path(hand),
                 self.settings_path.with_name('servo_limits.json'), self.settings_path.with_name('servo_debug.json'))
        stamp = (state, id(hand), *(path.stat().st_mtime_ns if path.exists() else None for path in paths))
        if stamp == self._table_stamp:
            return
        rows = motor_records(hand, self.settings_path)
        self._table_stamp = stamp
        self._records = {row['joint']: row for row in rows}
        self._confirmed_directions = {}
        for row in rows:
            if row['direction_confirmed']:
                self._confirmed_directions[row['joint']] = row['left'], row['right']
            elif row['pending'] and len(row['endpoints']) == 2:
                arc = arc_for(hand, row['motor'], row['endpoints'])
                if arc.positive is not None:
                    negative = next(name for name, _ in arc.endpoints if name != arc.positive)
                    self._confirmed_directions[row['joint']] = direction_label(negative), direction_label(arc.positive)
        selected = self.selected_joint()
        self._choices = {f"{row['motor']:02d} / {row['label']}": row['joint'] for row in rows}
        self.joint_box.configure(values=list(self._choices))
        if selected:
            self.joint_name.set(next((label for label, joint in self._choices.items() if joint == selected), ''))
        self.records_table.delete(*self.records_table.get_children())
        for row in rows:
            pending_sides = row['pending_sides']
            pending_issue = 'Check endpoint labels'
            if len(pending_sides) == 2:
                span = (row['upper'] - row['lower']) % 4096
                pending_issue = ('Same direction labels' if row['left'] == row['right']
                                 else 'Wrist travel exceeds 180 degrees' if row['motor'] == 1 and span > 2048
                                 else 'Endpoints too close' if span <= 2 * ENDPOINT_MARGIN_COUNTS
                                 else 'Check endpoint labels')
            record_state = (pending_issue if len(pending_sides) == 2
                            else 'Missing left mark' if 'upper' in pending_sides
                            else 'Missing right mark' if pending_sides
                            else 'Marked' if row['saved'] else 'Recorded' if row['endpoints'] else 'Not measured / Locked')
            self.records_table.insert('', 'end', iid=row['joint'], values=tr((row['motor'], row['label'],
                f"{row['left']} / {row['lower']}" if row['lower'] is not None else 'Not marked',
                f"{row['right']} / {row['upper']}" if row['upper'] is not None else 'Not marked',
                record_state)))
        self.minus.configure(text=tr('\u2190 ' + self.direction_name(-1)))
        self.plus.configure(text=tr(self.direction_name(1) + ' \u2192'))
        if state == 'connected' and selected and not self.worker and not self._probe_pending:
            self.request_feedback()

    def select_record(self, event=None):
        selected = self.records_table.selection()
        if selected and selected[0] != self.selected_joint():
            self.joint_name.set(next(label for label, joint in self._choices.items() if joint == selected[0]))
            self.select_joint()
        elif selected:
            self.schedule_control_focus()

    def select_joint(self, event=None):
        try:
            self.stop()
            joint = self.selected_joint()
            if joint is None:
                return
            row = self._records.get(joint, {})
            self._last_sign = None
            self.mark_joint.set(row.get('label', JOINT_LABELS[joint]))
            self.mark_direction.set('')
            self.minus.configure(text=tr('\u2190 ' + self.direction_name(-1)))
            self.plus.configure(text=tr(self.direction_name(1) + ' \u2192'))
            self.mark_button.configure(text=tr('Mark current limit'))
            self.request_feedback()
            self.schedule_control_focus()
        except Exception as exc:
            self.status.set(str(exc))

    def schedule_control_focus(self):
        # Run after ttk finishes closing the selector and restoring its focus.
        if self._focus_return:
            self.after_cancel(self._focus_return)
        self._focus_return = self.after_idle(self.focus_controls)

    def focus_controls(self):
        if self._focus_return:
            self.after_cancel(self._focus_return)
        self._focus_return = None
        if not self._closed and self.is_visible():
            self.joint_box.selection_clear()
            self.direction_entry.selection_clear()
            self.focus_set()

    def direction_name(self, sign):
        joint = self.selected_joint()
        row = self._records.get(joint, {})
        side = 'lower' if sign < 0 else 'upper'
        if side in row.get('pending_sides', ()):
            label = row['left' if sign < 0 else 'right']
        else:
            saved = self._confirmed_directions.get(joint)
            label = saved[0 if sign < 0 else 1] if saved else None
        return label if label and label != 'Unlabelled' else 'Move'

    def select_mark_side(self, sign):
        previous_sign = self._last_sign
        self._last_sign = sign
        label = self.direction_name(sign)
        if label not in ('Move', 'Count +', 'Count -') and (previous_sign != sign or not self.mark_direction.get().strip()):
            self.mark_direction.set(label)
        elif previous_sign != sign:
            self.mark_direction.set('')
        self.mark_button.configure(text=tr('Mark \u2190 limit' if sign < 0 else 'Mark \u2192 limit'))

    def step(self, sign):
        if self._slider_active:
            return
        self.select_mark_side(sign)
        self.request_action('step', sign)

    def press_slider(self, event=None):
        if str(self.slider.cget('state')) != 'normal' or self._held is not None:
            return 'break'
        self.focus_controls()
        self._slider_active = True

    def slider_changed(self, value):
        if not self._slider_active:
            return
        sign = int(float(value))
        if sign == self._slider_sign:
            return
        if self.worker and self._slider_applied is not None:
            self.worker.halt()
        self._slider_applied = None
        self._slider_sign = sign
        if sign and self.worker is None and not self._probe_pending:
            self.request_feedback(('slider', None))

    def release_slider(self, event=None):
        if not self._slider_active:
            if self.slider.get():
                self.slider.set(0)
            return
        self._slider_active = False
        if self.worker and self._slider_applied is not None:
            self.worker.halt()
        self._slider_applied = None
        self._slider_sign = 0
        self.slider.set(0)

    def press(self, sign, source='mouse'):
        if self._slider_active:
            return 'break'
        if self._held is None:
            state, _, hand = self.hand_provider()
            if state != 'connected' or hand is None or self.selected_joint() is None:
                self.status.set('Connect the device and select a motor before moving.')
                return 'break'
            self.focus_controls()
            self._held = (sign, source)
            show_pressed_arrow(self.minus, self.plus, sign)
            self.step(sign)
            self._hold_timer = self.after(350, self.begin_hold)
        return 'break'

    def begin_hold(self):
        self._hold_timer = None
        if self._held is None:
            return
        if self.worker:
            self._pending_action = None
            self._holding = self.worker.hold(self._held[0], 180)
        elif self._probe_pending:
            self._hold_timer = self.after(50, self.begin_hold)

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
        if not self.is_visible() or event.widget.winfo_class() in ('Entry', 'TEntry', 'TCombobox', 'Spinbox', 'TSpinbox', 'Text'):
            return
        if self._key_release:
            self.after_cancel(self._key_release)
            self._key_release = None
        return self.press(sign, 'keyboard')

    def key_release(self, sign):
        if self._held == (sign, 'keyboard'):
            self._key_release = self.after_idle(self.release_arrow)
            return 'break'

    def mark_current(self):
        if self._slider_active:
            return
        if self._last_sign is None:
            self.status.set('Use an arrow or the slider to select the direction to mark.')
            return
        if not self.mark_joint.get().strip() or not self.mark_direction.get().strip():
            self.status.set('Enter the joint name and its movement direction, then mark the limit.')
            return
        side = 'lower' if self._last_sign < 0 else 'upper'
        self.request_action('mark', (side, self.mark_joint.get(), self.mark_direction.get(), '', None))
        self.schedule_control_focus()

    def request_action(self, action, value):
        if self.worker:
            if self.worker.submit(action, value):
                self._last_worker_message = None
        else:
            self.request_feedback((action, value))

    def request_feedback(self, action=None):
        if self._probe_pending or self.worker:
            return
        state, _, hand = self.hand_provider()
        joint = self.selected_joint()
        if state != 'connected' or hand is None or joint not in hand.config.joint_to_motor_map:
            self.status.set('Connect the hand and select a motor.')
            return
        self._probe_pending = True
        generation = self._generation
        self.status.set('Reading the selected motor...')
        def read():
            try:
                result = read_feedback(hand, hand.config.joint_to_motor_map[joint])
                self._probe_results.put((generation, hand, joint, action, result, None))
            except Exception as exc:
                self._probe_results.put((generation, hand, joint, action, None, str(exc)))
        threading.Thread(target=read, daemon=True, name='orca-calibration-read').start()

    def accept_feedback(self):
        while True:
            try:
                generation, hand, joint, action, result, error = self._probe_results.get_nowait()
            except queue.Empty:
                return
            if generation != self._generation:
                continue
            self._probe_pending = False
            state, _, current_hand = self.hand_provider()
            if current_hand is not hand or state != 'connected' or joint != self.selected_joint():
                continue
            if error:
                self.status.set(error)
                continue
            position, _, current = result
            current_text = f'{current:.1f} mA' if current is not None else 'unavailable'
            self.feedback.set(f'Position {position:.0f} counts   /   Current {current_text}')
            if action is None:
                self.status.set('Ready. Click an arrow once for one small step; mark when the endpoint is reached.')
                continue
            sliding = action[0] == 'slider'
            if sliding and (not self._slider_active or not self._slider_sign):
                continue
            try:
                bounds = (0, 4095)
                session = CommissioningSession(hand, joint, bounds, CommissioningCaps(), True, self.settings_path)
                session.endpoint_editing = True
                self._last_worker_message = None
                self._pending_action = None if sliding else action
                self.worker = CommissioningWorker(session)
                self.status.set('Preparing the selected motor...')
            except Exception as exc:
                self._pending_action = None
                self.status.set(str(exc))

    def stop(self):
        if self._focus_return:
            self.after_cancel(self._focus_return)
            self._focus_return = None
        self.release_slider()
        self.release_arrow()
        self._generation += 1
        self._probe_pending = False
        self._pending_action = None
        if self.worker:
            try:
                self.worker.close()
            except RuntimeError as exc:
                self.status.set(str(exc))
                return False
            self.worker = None
            self.status.set('Stopped / Torque released.')
        return True

    def check_focus(self):
        if self._closed or not (self.worker or self._probe_pending):
            return
        if not focus_in_window(self.top):
            self.stop()

    def refresh(self):
        if self._closed:
            return
        records_error = False
        try:
            self.refresh_records()
            self.accept_feedback()
        except Exception as exc:
            records_error = True
            self.status.set(str(exc))
        ready = False
        if self.worker:
            if self.is_visible():
                self.worker.heartbeat()
            message, ready, sample = self.worker.snapshot()
            if message != self._last_worker_message:
                if message.startswith('Ready /'):
                    self.status.set('Ready. Use the arrows, then mark the endpoint.')
                elif message.startswith('Holding /') and self._slider_active:
                    self.status.set('Adjusting with the slider; release to stop.')
                elif message.startswith('Step sent /'):
                    self.status.set('Moving one small step...')
                elif message.startswith('Limit mark saved /'):
                    self.status.set('Saved. Both limits are ready for Joint control.' if sample and sample['limits_saved']
                                    else 'Saved. Move in the other direction and mark the other limit.')
                else:
                    self.status.set(message)
                self._last_worker_message = message
            if sample:
                self.feedback.set(f"Position {sample['position_counts']} counts")
            if ready and self._pending_action is not None:
                action, self._pending_action = self._pending_action, None
                self.worker.submit(*action)
                ready = False
            if ready and self._slider_active and self._slider_sign and self._slider_applied is None:
                if self.worker.hold(self._slider_sign, CommissioningCaps().speed_counts_s):
                    self._slider_applied = self._slider_sign
                    self.select_mark_side(self._slider_sign)
                    ready = False
            if self.worker.finished_safely:
                self.release_slider()
                self.worker = None
                self._pending_action = None
                ready = False
        selected = self.selected_joint() is not None
        state, _, hand = self.hand_provider()
        connected = state == 'connected' and hand is not None
        if self._slider_active and (not connected or not self.is_visible()):
            self.release_slider()
        if not connected and not records_error:
            if self._display_connection_state != state or self._last_worker_message is None:
                self.status.set('Disconnected / Saved records only. Connect device to move or mark.')
            self.feedback.set('Live position unavailable / Device disconnected')
        self._display_connection_state = state
        enabled = connected and selected and not self._probe_pending and (ready or self.worker is None)
        slider_state = 'normal' if connected and selected and self._held is None and (enabled or self._slider_active) else 'disabled'
        if str(self.slider.cget('state')) != slider_state:
            self.slider.configure(state=slider_state)
        for button, sign in ((self.minus, -1), (self.plus, 1)):
            enabled_arrow = not self._slider_active and ((enabled and self._held is None) or
                                                        (self._held and self._held[0] == sign))
            button.configure(state='normal' if connected and enabled_arrow else 'disabled')
        can_mark = enabled and not self._slider_active and self._held is None and self._last_sign is not None
        self.mark_button.configure(state='normal' if can_mark else 'disabled')
        show_pressed_arrow(self.minus, self.plus, self._held[0] if self._held else None)
        self._after = self.after(50, self.refresh)

    def release_hand(self):
        if not self.stop():
            raise RuntimeError(self.status.get())

    def close(self):
        self._closed = True
        if self._after:
            self.after_cancel(self._after)
        self.top.unbind('<Escape>', self._escape)
        self.top.unbind('<FocusOut>', self._focus)
        for sequence, binding in self._key_bindings:
            self.top.unbind(sequence, binding)
        self.release_hand()
