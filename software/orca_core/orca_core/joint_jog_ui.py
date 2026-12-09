"""Anatomical joint selector embedded in the control desk."""
from .utils.ui_language import tr, display_var
import tkinter as tk
from tkinter import ttk
import json
import logging
from datetime import datetime, timezone

from pathlib import Path
from .utils.tk_theme import BG, SURFACE, INK, MUTED, ACCENT, LIMIT_BG, FONT, card, show_pressed_arrow
from .utils.tk_display import focus_in_window

from .joint_jog import JOINT_GROUPS, JOINT_LABELS
from .manual_control import motor_records
from .legacy_control import LegacyJogWorker as RawJogWorker, LegacyLimits
from .commissioning import limit_store_path
from .manual_limits import direction_path


class JointJogPage(ttk.Frame):
    def __init__(self, parent, settings_path, hand_provider, px, is_visible, show_setup=None, show_commissioning=None):
        super().__init__(parent)
        self.settings_path = Path(settings_path)
        self.hand_provider, self.is_visible = hand_provider, is_visible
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
        self.status = tk.StringVar(self, 'Connect a device to begin.')
        self.selection_text = tk.StringVar(self, 'No joints selected')
        self.targets_text = tk.StringVar(self, '')
        self.direction_text = tk.StringVar(self, 'Select a joint to see its movement directions')
        self.wrist_status = tk.StringVar(self, 'Motor 1 / Max 180 degrees / Locked until endpoints are measured')
        p = px

        # Reserve the control dock first so Stop remains visible while scrolling.
        dock = card(self, p, 14)
        dock.pack(side='bottom', fill='x', pady=(p(12), 0))
        heading = tk.Frame(dock, bg=SURFACE)
        heading.pack(fill='x')
        speed_row = tk.Frame(heading, bg=SURFACE)
        speed_row.pack(side='right')
        self.hold_speed = tk.IntVar(self, 180)
        self.speed_input = ttk.Spinbox(speed_row, from_=30, to=300, increment=10,
                                       textvariable=self.hold_speed, width=5)
        self.speed_input.pack(side='right')
        tk.Label(speed_row, text=tr('Hold speed (counts/s)'), bg=SURFACE, fg=MUTED).pack(side='right', padx=p(6))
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
        self.stop_button = ttk.Button(actions, text=tr('Stop / Release torque'), command=self.stop,
                                      style='Danger.TButton')
        self.stop_button.pack(side='right')
        for button, sign in ((self.minus, -1), (self.plus, 1)):
            button.bind('<ButtonPress-1>', lambda event, s=sign: self.press(s))
            button.bind('<ButtonRelease-1>', lambda event: self.release())
            button.bind('<Leave>', lambda event: self.release() if self._input_source == 'mouse' else None)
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
        ttk.Label(toolbar, text=tr('RIGHT HAND / SELECT JOINTS'), style='Muted.TLabel',
                  font=(FONT, 9, 'bold')).pack(side='left')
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
        cards = ttk.Frame(content)
        cards.pack(fill='x')
        for col, (finger, joints) in enumerate(JOINT_GROUPS):
            wrist = finger == 'Wrist'
            if not wrist:
                cards.columnconfigure(col, weight=1, uniform='finger')
            panel = card(cards, p, 10)
            panel.grid(row=1 if wrist else 0, column=0 if wrist else col,
                       columnspan=5 if wrist else 1, sticky='nsew',
                       padx=(0, p(6)), pady=(p(10) if wrist else 0, 0))
            if wrist:
                tk.Label(panel, text=tr('WRIST'), bg=SURFACE, fg=INK,
                         font=(FONT, 10, 'bold')).pack(side='left', padx=(0, p(16)))
            else:
                tk.Label(panel, text=tr(f'{col + 1:02d}'), bg=SURFACE, fg=ACCENT,
                         font=(FONT, 9, 'bold')).pack(anchor='w')
                tk.Label(panel, text=tr(finger), bg=SURFACE, fg=INK,
                         font=(FONT, 12, 'bold')).pack(anchor='w', pady=(p(2), p(10)))
            for joint, name in joints:
                variable = tk.BooleanVar(self, False)
                self.selections[joint] = variable
                button = tk.Checkbutton(panel, text=tr(name), variable=variable, indicatoron=False,
                    selectcolor=ACCENT, relief='flat', offrelief='flat', overrelief='flat',
                    bg='#f1f5f9', fg=INK, activebackground='#e4eef2', activeforeground=ACCENT,
                    disabledforeground='#8c9bad', borderwidth=0, highlightthickness=1,
                    highlightbackground=SURFACE, highlightcolor=ACCENT, cursor='hand2',
                    font=(FONT, 10), padx=p(6), pady=p(10), command=self.selection_changed)
                button.pack(side='left' if wrist else 'top', fill='x', pady=p(3))
                self.buttons[joint] = button
            if wrist:
                tk.Label(panel, text=tr('180° MAX'), bg=SURFACE, fg=MUTED,
                         font=(FONT, 9, 'bold')).pack(side='right')
        ttk.Label(content, textvariable=display_var(self.wrist_status), style='Muted.TLabel',
                  wraplength=p(730)).pack(anchor='w', pady=(p(10), p(5)))
        ttk.Label(content, text=tr('Tap for a small step (11 counts). Hold to move; release to stop. Esc releases torque.'),
                  style='Muted.TLabel', wraplength=p(730)).pack(anchor='w', pady=(0, p(6)))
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
            self.wrist_status.set('Connect a device to load recorded limits')
            return set()
        try:
            paths = (self.settings_path, limit_store_path(hand), self.settings_path.with_name('servo_limits.json'), direction_path(hand))
            signature = (id(hand), *(path.stat().st_mtime_ns if path.exists() else None for path in paths))
            if signature != self._record_signature:
                self._limit_hits.clear()
                if self.worker:
                    self.release_hand()
                rows = motor_records(hand, self.settings_path)
                self._records = {row['joint']: row for row in rows}
                limits = LegacyLimits(hand, self.settings_path)
                self._selectable = {row['joint'] for row in rows}
                self._available = {row['joint'] for row in rows if limits.ready(row['motor'])}
                self._record_signature = signature
                wrist_ready = 'wrist' in self._available
                self.wrist_status.set('Wrist / Motor 1 / Maximum 180 degrees / ' + ('Ready' if wrist_ready else 'Locked: mark both endpoints in Limit calibration'))
                self.buttons['wrist'].configure(text=tr('Wrist rotation' if wrist_ready else 'Wrist rotation / Locked'))
            return self._available
        except Exception as exc:
            self._error = str(exc)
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
            speed = self.hold_speed.get()
            if not 30 <= speed <= 300:
                raise ValueError('Hold speed must be in 30..300 counts/s')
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
            self._holding = self.worker.hold(self._held, self.hold_speed.get())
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
        if not self.is_visible() or event.widget.winfo_class() in ('Entry', 'TEntry', 'Spinbox', 'TSpinbox', 'TCombobox', 'Text'):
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
        state, _, hand = self.hand_provider()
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
        elif self._error:
            self.status.set(self._error)
        else:
            locked = [str(self._records[joint]['motor']) for joint in self.selected() if joint not in available]
            self.status.set('Locked / Motor ' + ', '.join(locked) + ': mark both endpoints and directions in Limit calibration first.'
                            if locked else 'Legacy control / Tap to step. Hold to move. Release to stop.')
        idle = ready and self._held is None
        self.speed_input.configure(state='normal' if idle else 'disabled')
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
