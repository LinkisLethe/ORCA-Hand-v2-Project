"""Sliders and directional jogging for the right hand."""
from .utils.ui_language import tr, display_var
from concurrent.futures import ThreadPoolExecutor
import tkinter as tk
from tkinter import ttk
import json
import logging
from datetime import datetime, timezone

from pathlib import Path
from .utils.tk_theme import BG, SURFACE, INK, MUTED, ACCENT, LIMIT_BG, FONT, card, show_pressed_arrow
from .utils.tk_display import focus_in_window
from .utils.timing import monotonic

from .joint_jog import JOINT_GROUPS, JOINT_LABELS
from .manual_control import motor_records
from .legacy_control import LegacyJogWorker as RawJogWorker, LegacyLimits
from .commissioning import limit_store_path
from .manual_limits import direction_path


class JointJogPage(ttk.Frame):
    def __init__(self, parent, settings_path, controller, px, is_visible, show_setup=None, show_commissioning=None):
        super().__init__(parent)
        self.settings_path = Path(settings_path)
        self.controller = controller
        self.hand_provider, self.is_visible = controller.snapshot, is_visible
        self.worker = None
        self._closed = False
        self._after = None
        self._held = None
        self._hold_after = None
        self._holding = False
        self._input_source = None
        self._last_failure = ''
        self._release_after = None
        self._bindings = []
        self._record_signature = None
        self._records = {}
        self._available = set()
        self._selectable = set()
        self._error = None
        self._limit_hits = {}
        self.selections, self.buttons = {}, {}
        self.sliders, self._arcs, self._positions = {}, {}, {}
        self._slider_draft = self._slider_motion = None
        self._feedback_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='orca-joint-feedback')
        self._feedback_request = self._feedback_hand = None
        self._feedback_due = 0
        self.status = tk.StringVar(self, 'Connect a device to begin.')
        self.selection_text = tk.StringVar(self, 'No joints selected')
        self.targets_text = tk.StringVar(self, '')
        self.direction_text = tk.StringVar(self, 'Select a joint to see its movement directions')
        p = px

        # Reserve the control dock first so Stop remains visible while scrolling.
        dock = card(self, p, 14)
        dock.pack(side='bottom', fill='x', pady=(p(12), 0))
        heading = tk.Frame(dock, bg=SURFACE)
        heading.pack(fill='x')
        tk.Label(heading, textvariable=display_var(self.selection_text), bg=SURFACE, fg=INK,
                 font=(FONT, 10, 'bold'), anchor='w', wraplength=p(490)).pack(side='left')
        self.direction_label = tk.Label(dock, textvariable=display_var(self.direction_text), bg=SURFACE, fg=ACCENT,
                                       font=(FONT, 13, 'bold'), anchor='w', wraplength=p(740))
        self.direction_label.pack(fill='x', pady=p(10))
        self.direction_frame = ttk.Frame(dock)
        self.direction_table = ttk.Treeview(self.direction_frame, columns=('motor', 'joint', 'left', 'right', 'motion'),
                                           show='headings', height=3)
        for column, title, width in (('motor', 'Motor', 45), ('joint', 'Joint', 190), ('left', '←', 95),
                                     ('right', '→', 95), ('motion', 'Motion', 160)):
            self.direction_table.heading(column, text=tr(title))
            self.direction_table.column(column, width=p(width), minwidth=p(40), anchor='center')
        self.direction_table.pack(side='left', fill='both', expand=True)
        direction_scroll = ttk.Scrollbar(self.direction_frame, command=self.direction_table.yview)
        direction_scroll.pack(side='right', fill='y')
        self.direction_table.configure(yscrollcommand=direction_scroll.set)
        actions = tk.Frame(dock, bg=SURFACE)
        actions.pack(fill='x')
        self.minus = ttk.Button(actions, text=tr('←'), style='Jog.TButton')
        self.minus.pack(side='left', padx=(0, p(6)))
        self.plus = ttk.Button(actions, text=tr('→'), style='Jog.TButton')
        self.plus.pack(side='left')
        for button, sign in ((self.minus, -1), (self.plus, 1)):
            button.bind('<ButtonPress-1>', lambda event, s=sign: self.press(s))
            button.bind('<ButtonRelease-1>', lambda event: self.release())
            button.bind('<Leave>', lambda event: self.release() if self._input_source == 'mouse' else None)
        self.cancel_target_button = ttk.Button(actions, text='停止定位', style='Danger.TButton', command=self.stop)
        status_row = tk.Frame(dock, bg=SURFACE)
        status_row.pack(fill='x', pady=(p(10), 0))
        self.copy_button = ttk.Button(status_row, text=tr('Copy status'), command=self.copy_status)
        self.copy_button.pack(side='right', padx=(p(8), 0))
        tk.Label(status_row, textvariable=display_var(self.status), bg=SURFACE, fg=ACCENT, anchor='w',
                 wraplength=p(620), justify='left').pack(side='left', fill='x', expand=True)
        tk.Label(dock, textvariable=display_var(self.targets_text), bg=SURFACE, fg=MUTED,
                 wraplength=p(760), justify='left', font=(FONT, 9)).pack(anchor='w')

        toolbar = ttk.Frame(self)
        toolbar.pack(fill='x', pady=(0, p(10)))
        ttk.Label(toolbar, text='拖动滑块，松开后执行', style='Muted.TLabel').pack(side='left')
        self.commission_button = ttk.Button(toolbar, text=tr('Limit calibration'), command=show_commissioning)
        if show_commissioning is not None:
            self.commission_button.pack(side='left', padx=p(4))
        self.none_button = ttk.Button(toolbar, text=tr('Clear'), command=lambda: self.select_all(False))
        self.none_button.pack(side='right')
        self.all_button = ttk.Button(toolbar, text=tr('Select all'), command=lambda: self.select_all(True))
        self.all_button.pack(side='right', padx=p(6))
        viewport = ttk.Frame(self)
        viewport.pack(fill='both', expand=True)
        self.canvas = tk.Canvas(viewport, highlightthickness=0, background=BG)
        scrollbar = ttk.Scrollbar(viewport, orient='vertical', command=self.canvas.yview)
        scrollbar.pack(side='right', fill='y')
        self.canvas.pack(side='left', fill='both', expand=True)
        self.canvas.configure(yscrollcommand=scrollbar.set)
        content = ttk.Frame(self.canvas)
        item = self.canvas.create_window((0, 0), window=content, anchor='nw')
        content.bind('<Configure>', lambda e: self.canvas.configure(scrollregion=self.canvas.bbox('all')))
        self.canvas.bind('<Configure>', lambda e: self.canvas.itemconfigure(item, width=e.width))
        panel = card(content, p, 10)
        panel.pack(fill='x')
        panel.columnconfigure(1, weight=1)
        for column, header in enumerate(('关节', '行程', '目标计数', '实测计数')):
            tk.Label(panel, text=header, bg=SURFACE, fg=MUTED, font=(FONT, 9, 'bold')).grid(
                row=0, column=column, sticky='w', padx=p(7), pady=(0, p(7)))
        row = 1
        for _, joints in (*reversed(JOINT_GROUPS[:-1]), JOINT_GROUPS[-1]):
            for index, (joint, _) in enumerate(joints):
                padding = (p(4) if index == 0 else 0, p(1))
                variable = tk.BooleanVar(self, False)
                self.selections[joint] = variable
                button = tk.Checkbutton(panel, text=tr(JOINT_LABELS[joint]), variable=variable, indicatoron=False,
                    selectcolor=ACCENT, relief='flat', offrelief='flat', overrelief='flat',
                    bg='#f1f5f9', fg=INK, activebackground='#e4eef2', activeforeground=ACCENT,
                    disabledforeground='#8c9bad', borderwidth=0, highlightthickness=1,
                    highlightbackground=SURFACE, highlightcolor=ACCENT, cursor='hand2', anchor='w',
                    font=(FONT, 10), padx=p(7), pady=p(2), command=self.selection_changed)
                button.grid(row=row, column=0, sticky='ew', pady=padding)
                self.buttons[joint] = button
                offset = tk.IntVar(self)
                scale = tk.Scale(panel, from_=0, to=1, orient='horizontal', variable=offset,
                                 showvalue=False, bg=SURFACE, troughcolor='#e4edf4',
                                 activebackground=ACCENT, highlightbackground=SURFACE,
                                 highlightcolor=ACCENT, borderwidth=1, sliderlength=p(18),
                                 state='disabled', takefocus=True)
                scale.grid(row=row, column=1, sticky='ew', padx=p(12), pady=padding)
                for event in ('<ButtonPress-1>', '<Left>', '<Right>'):
                    scale.bind(event, lambda event, j=joint: self.begin_slider(j))
                for event in ('<ButtonRelease-1>', '<Return>'):
                    scale.bind(event, lambda event, j=joint: self.commit_slider(j))
                scale.bind('<FocusOut>', lambda event, j=joint: self.cancel_slider(j))
                target, feedback = tk.StringVar(self, '—'), tk.StringVar(self, '—')
                tk.Label(panel, textvariable=target, bg=SURFACE, fg=ACCENT, width=8, anchor='w').grid(
                    row=row, column=2, sticky='w', padx=p(7), pady=padding)
                tk.Label(panel, textvariable=feedback, bg=SURFACE, fg=INK, width=8, anchor='w').grid(
                    row=row, column=3, sticky='w', padx=p(7), pady=padding)
                self.sliders[joint] = (scale, offset, target, feedback)
                row += 1
        self.top = self.winfo_toplevel()
        for sequence, callback in (('<KeyPress-Left>', lambda e: self.key_press(e, -1)),
                                   ('<KeyPress-Right>', lambda e: self.key_press(e, 1)),
                                   ('<KeyRelease-Left>', lambda e: self.key_release(e, -1)),
                                   ('<KeyRelease-Right>', lambda e: self.key_release(e, 1)),
                                   ('<Escape>', self.escape), ('<FocusOut>', self.focus_out),
                                   ('<MouseWheel>', self.scroll)):
            self._bindings.append((sequence, self.top.bind(sequence, callback, add='+')))
        self.refresh()

    def selected(self):
        return [joint for joint, variable in self.selections.items() if variable.get()]

    def begin_slider(self, joint):
        scale, offset, _, _ = self.sliders[joint]
        if str(scale.cget('state')) != 'disabled' and (
                self._slider_draft is None or self._slider_draft[0] != joint):
            self._slider_draft = (joint, offset.get())

    def cancel_slider(self, joint):
        if self._slider_draft is not None and self._slider_draft[0] == joint:
            self._slider_draft = None

    def commit_slider(self, joint):
        draft = self._slider_draft
        if draft is None or draft[0] != joint:
            return
        self._slider_draft = None
        scale, offset, _, _ = self.sliders[joint]
        if str(scale.cget('state')) == 'disabled' or offset.get() == draft[1]:
            return
        try:
            start, _ = self._arcs[joint]
            self.controller.move_joint_to(joint, (start + offset.get()) % 4096)
            self._slider_motion = joint
            self._error = None
        except (KeyError, ValueError) as exc:
            self.remember_failure(exc)

    @staticmethod
    def read_slider_feedback(hand, motors, hand_provider):
        positions = {}
        for joint, motor in motors.items():
            if hand_provider()[2] is not hand:
                break
            position = hand.motor_client.try_read_position_counts(motor)
            if type(position) is int:
                positions[joint] = position
        return hand, positions

    def refresh_sliders(self, state, hand, idle):
        if state != 'recovering' and hand is not self._feedback_hand:
            self._feedback_hand = hand
            self._positions.clear()
            self._feedback_due = 0
        if self._feedback_request is not None and self._feedback_request.done():
            try:
                device, positions = self._feedback_request.result()
                if device is hand:
                    self._positions.update(positions)
            except (AttributeError, OSError):
                self._positions.clear()
            self._feedback_request = None
        now = monotonic()
        if idle and self.is_visible() and self._feedback_request is None and now >= self._feedback_due:
            self._feedback_due = now + .45
            if self._records:
                motors = {j: record['motor'] for j, record in self._records.items()}
                self._feedback_request = self._feedback_worker.submit(
                    self.read_slider_feedback, hand, motors, self.hand_provider)
        for joint, (scale, offset, target, feedback) in self.sliders.items():
            arc, position = self._arcs.get(joint), self._positions.get(joint)
            slider_state = 'normal' if idle and joint in self._available and position is not None else 'disabled'
            if str(scale.cget('state')) != slider_state:
                scale.configure(state=slider_state)
            reading = str(position) if position is not None else '—'
            if feedback.get() != reading:
                feedback.set(reading)
            if arc is None or position is None:
                requested = '待标定' if state == 'connected' and arc is None else '—'
            else:
                start, _ = arc
                editing = self._slider_draft is not None and self._slider_draft[0] == joint
                if not editing and self._slider_motion != joint:
                    safe_position = LegacyLimits.clamp_position(position, arc)
                    safe_offset = (safe_position - start) % 4096
                    if offset.get() != safe_offset:
                        offset.set(safe_offset)
                requested = str((start + offset.get()) % 4096)
            if target.get() != requested:
                target.set(requested)

    def copy_status(self):
        report = self.status.get() + '\n' + self.targets_text.get()
        if self._last_failure and self._last_failure not in report:
            report += '\nLast error: ' + self._last_failure
        self.clipboard_clear()
        self.clipboard_append(report)

    def remember_failure(self, message):
        self._error = self._last_failure = str(message)
        self.status.set(self._error)
        try:
            _, _, hand = self.hand_provider()
            if hand is not None:
                path = limit_store_path(hand).with_name('commissioning_errors.jsonl')
                report = dict(timestamp=datetime.now(timezone.utc).isoformat(), origin='joint_control_ui',
                              error=self._error, selected_joints=self.selected(),
                              selected_motors=[hand.config.joint_to_motor_map[j] for j in self.selected()])
                with path.open('a', encoding='utf-8') as stream:
                    stream.write(json.dumps(report) + '\n')
        except Exception:
            logging.exception('Could not save manual control error')

    def scroll(self, event):
        if self.is_visible() and str(event.widget).startswith(str(self) + '.'):
            if event.widget.winfo_class() not in ('Spinbox', 'TSpinbox'):
                self.canvas.yview_scroll(-int(event.delta / 120), 'units')
                return 'break'

    def selection_changed(self):
        try:
            self.release_hand()
        except Exception as exc:
            self._error = str(exc)
            return
        names = [self._records.get(j, {}).get('label', JOINT_LABELS[j]) for j in self.selected()]
        summary = ', '.join(names[:2]) + (f' + {len(names) - 2} more' if len(names) > 2 else '')
        self.selection_text.set(f'{len(names)} selected / {summary}' if names else 'No joints selected')
        self._limit_hits.clear()
        self.update_limit_feedback({})
        self.update_directions({})

    def select_all(self, enabled):
        state, _, hand = self.hand_provider()
        available = self.available_joints(state, hand)
        for joint, variable in self.selections.items():
            variable.set(enabled and joint in available)
        self.selection_changed()

    def available_joints(self, state, hand):
        if state != 'connected' or hand is None:
            self._limit_hits.clear()
            self._record_signature = None
            self._available = set()
            self._selectable = set()
            return set()
        try:
            paths = (self.settings_path, limit_store_path(hand), self.settings_path.with_name('servo_limits.json'), direction_path(hand))
            signature = (id(hand), *(path.stat().st_mtime_ns if path.exists() else None for path in paths))
            if signature != self._record_signature:
                self._limit_hits.clear()
                self._slider_draft = None
                if self.worker:
                    self.release_hand()
                rows = motor_records(hand, self.settings_path)
                self._records = {row['joint']: row for row in rows}
                limits = LegacyLimits(hand, self.settings_path)
                self._selectable = {row['joint'] for row in rows}
                self._available = {row['joint'] for row in rows if limits.ready(row['motor'])}
                self._arcs = {joint: limits.arc_for(self._records[joint]['motor'], limits.directions)
                              for joint in self._available}
                for joint, record in self._records.items():
                    label = JOINT_LABELS[joint]
                    if joint == 'wrist':
                        label = 'Wrist rotation' if joint in self._available else 'Wrist rotation / Locked'
                    self.buttons[joint].configure(text=f"{record['motor']:02d}  {tr(label)}")
                for joint, (_, span) in self._arcs.items():
                    self.sliders[joint][0].configure(from_=limits.MARGIN, to=span - limits.MARGIN)
                self._record_signature = signature
            return self._available
        except Exception as exc:
            self._error = str(exc)
            self._available = set()
            return set()

    def update_limit_feedback(self, samples):
        selected = set(self.selected())
        self._limit_hits = {joint: sign for joint, sign in self._limit_hits.items()
                            if joint in selected}
        for joint, sample in samples.items():
            if joint not in selected:
                continue
            sign = sample.get('limit_direction')
            if sign in (-1, 1):
                self._limit_hits[joint] = sign
            else:
                self._limit_hits.pop(joint, None)
        for joint, button in self.buttons.items():
            limited = joint in self._limit_hits
            button.configure(bg=LIMIT_BG if limited else '#f1f5f9',
                             selectcolor=LIMIT_BG if limited else ACCENT,
                             activebackground=LIMIT_BG if limited else ACCENT if joint in selected else '#e4eef2',
                             fg='white' if limited or joint in selected else INK,
                             activeforeground='white' if limited or joint in selected else ACCENT,
                             disabledforeground='white' if limited or joint in selected else '#8c9bad')
        for button, sign in ((self.minus, -1), (self.plus, 1)):
            button.configure(style='Limit.Jog.TButton' if sign in self._limit_hits.values()
                             else 'Jog.TButton')

    def update_directions(self, samples):
        selected = self.selected()
        rows = []
        for joint in selected:
            record = self._records.get(joint, {})
            sample = samples.get(joint, {})
            left, right = record.get('left', 'Unlabelled'), record.get('right', 'Unlabelled')
            speed = sample.get('speed_counts_s', 0)
            target, position = sample.get('target'), sample.get('position_counts')
            if joint in self._limit_hits:
                motion = 'Limit reached: ' + (right if self._limit_hits[joint] > 0 else left)
            elif abs(speed) > 5:
                motion = 'Moving: ' + (right if speed > 0 else left)
            elif target is not None and position is not None:
                delta = (target - position + 2048) % 4096 - 2048
                motion = 'Commanded: ' + (right if delta > 0 else left)
            else:
                motion = 'Stopped' if joint in self._available else 'Locked / Mark limits first'
            rows.append((record.get('motor', ''), record.get('label', JOINT_LABELS[joint]), left, right, motion))
        if len(rows) > 1:
            self.direction_label.pack_forget()
            if not self.direction_frame.winfo_manager():
                self.direction_frame.pack(fill='x', pady=8, before=self.minus.master)
            current = self.direction_table.get_children()
            for index, row in enumerate(rows):
                if index < len(current):
                    self.direction_table.item(current[index], values=tr(row))
                else:
                    self.direction_table.insert('', 'end', values=tr(row))
            for item in current[len(rows):]:
                self.direction_table.delete(item)
        else:
            self.direction_frame.pack_forget()
            if not self.direction_label.winfo_manager():
                self.direction_label.pack(fill='x', pady=10, before=self.minus.master)
            self.direction_text.set(f'\u2190 {rows[0][2]}     |     {rows[0][3]} \u2192     /     {rows[0][4]}' if rows
                                    else 'Select a joint to see its movement directions')
        self.minus.configure(text=tr('\u2190 ' + (rows[0][2] if len(rows) == 1 else 'Selected')))
        self.plus.configure(text=tr((rows[0][3] if len(rows) == 1 else 'Selected') + ' \u2192'))

    def press(self, sign, source='mouse'):
        if self._held is not None:
            return 'break'
        try:
            state, _, hand = self.hand_provider()
            if state != 'connected' or hand is None:
                raise ValueError('Connect the device first')
            selected = self.selected()
            if not selected or not set(selected) <= self.available_joints(state, hand):
                raise ValueError('Selected joints are locked. Mark both endpoints and directions in Limit calibration first.')
            if self.worker and not self.worker.engaged:
                self.worker.close()
                self.worker = None
            if self.worker:
                if not self.worker.step(sign):
                    return 'break'
            else:
                self.worker = RawJogWorker(hand, self.settings_path, selected, sign)
            self._error = None
            self._held, self._input_source = sign, source
            show_pressed_arrow(self.minus, self.plus, sign)
            self._hold_after = self.after(350, self.begin_hold)
            self.top.focus_set()
        except Exception as exc:
            self.remember_failure(exc)
        return 'break'

    def begin_hold(self):
        self._hold_after = None
        if self._held is None or self.worker is None:
            return
        try:
            self._holding = self.worker.hold(self._held)
        except Exception as exc:
            self.stop()
            self.remember_failure(exc)

    def release(self):
        if self._hold_after:
            self.after_cancel(self._hold_after)
            self._hold_after = None
        if self._holding and self.worker:
            self.worker.halt()
        self._holding = False
        self._held = None
        self._input_source = None
        show_pressed_arrow(self.minus, self.plus, None)
        if self._release_after:
            self.after_cancel(self._release_after)
            self._release_after = None
        return 'break'

    def key_press(self, event, sign):
        if not self.is_visible() or event.widget.winfo_class() in ('Entry', 'TEntry', 'Spinbox', 'TSpinbox', 'TCombobox', 'Text', 'Scale'):
            return
        if self._release_after:
            self.after_cancel(self._release_after)
            self._release_after = None
        if self._held is None:
            self.press(sign, source='keyboard')
        return 'break'

    def key_release(self, event, sign):
        if self._held == sign and self._input_source == 'keyboard':
            # Merge synthetic release/press pairs generated by key auto-repeat.
            self._release_after = self.after_idle(self.release)
            return 'break'

    def escape(self, event=None):
        if self.is_visible():
            self.stop()
            return 'break'

    def focus_out(self, event=None):
        if not self._closed:
            self.after_idle(self._check_focus)

    def _check_focus(self):
        if self._closed:
            return
        if not focus_in_window(self.top):
            self.stop()

    def stop(self):
        self.release()
        self._slider_draft = None
        if self._slider_motion is not None:
            self.controller.stop_recovery()
        if self.worker:
            try:
                self.worker.stop()
            except RuntimeError as exc:
                self.remember_failure(exc)

    def release_hand(self):
        self.stop()
        if self.worker:
            self.worker.close()
            self.worker = None
            self.status.set('Stopped / Selected joint torque released')

    def refresh(self):
        if self._closed:
            return
        state, message, hand = self.hand_provider()
        if self._slider_motion is not None and state != 'recovering':
            self._positions.pop(self._slider_motion, None)
            self._slider_motion = None
            self._feedback_due = 0
            self._error = message
        available = self.available_joints(state, hand)
        ready, samples = True, {}
        if self.worker:
            if self.is_visible():
                self.worker.heartbeat()
            message, ready, samples = self.worker.snapshot()
            self.status.set(message)
            if not self.worker.engaged:
                self.release()
                if message != 'Stopped / Selected joint torque released':
                    self.remember_failure(message)
                elif not self._error:
                    self._error = message
                self.worker = None
                ready = True
        elif self._slider_motion is not None:
            self.status.set(message)
        elif self._error:
            self.status.set(self._error)
        else:
            locked = [str(self._records[joint]['motor']) for joint in self.selected() if joint not in available]
            self.status.set('Locked / Motor ' + ', '.join(locked) + ': mark both endpoints and directions in Limit calibration first.'
                            if locked else 'Connect a device to begin.' if state != 'connected' else '')
        idle = ready and self._held is None
        if self._slider_motion is not None:
            if not self.cancel_target_button.winfo_manager():
                self.cancel_target_button.pack(side='right')
        else:
            self.cancel_target_button.pack_forget()
        self.refresh_sliders(state, hand, idle and state == 'connected' and self.worker is None)
        for joint, button in self.buttons.items():
            button.configure(state='normal' if idle and joint in self._selectable else 'disabled')
            if not self.worker and joint not in self._selectable:
                self.selections[joint].set(False)
        for button in (self.all_button, self.none_button):
            button.configure(state='normal' if idle else 'disabled')
        for button, sign in ((self.minus, -1), (self.plus, 1)):
            enabled = (idle or self._held == sign) and self.selected() and set(self.selected()) <= available
            button.configure(state='normal' if enabled else 'disabled')
        self.update_limit_feedback(samples)
        show_pressed_arrow(self.minus, self.plus, self._held)
        self.update_directions(samples)
        self.targets_text.set(' / '.join(f"Motor {self._records[joint]['motor']}: {sample['position_counts']} counts"
                                        for joint, sample in list(samples.items())[:3]))
        self._after = self.after(50, self.refresh)

    def close(self):
        self._closed = True
        if self._after:
            self.after_cancel(self._after)
        for sequence, binding in self._bindings:
            self.top.unbind(sequence, binding)
        self.release_hand()
        self._feedback_worker.shutdown(wait=False, cancel_futures=True)
