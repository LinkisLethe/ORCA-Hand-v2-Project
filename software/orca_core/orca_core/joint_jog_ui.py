"""Direct sliders for the calibrated joints of the right hand."""
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import json
import logging
from pathlib import Path
import tkinter as tk
from tkinter import ttk

from .commissioning import limit_store_path
from .joint_jog import JOINT_GROUPS, JOINT_LABELS
from .legacy_control import LegacyLimits
from .manual_control import motor_records
from .manual_limits import direction_path
from .utils.timing import monotonic
from .utils.tk_display import focus_in_window
from .utils.tk_theme import ACCENT, BG, FONT, INK, MUTED, SURFACE, card
from .utils.ui_language import display_var, tr


class JointJogPage(ttk.Frame):
    def __init__(self, parent, settings_path, controller, px, is_visible, show_commissioning):
        super().__init__(parent)
        self.settings_path = Path(settings_path)
        self.controller = controller
        self.hand_provider, self.is_visible = controller.snapshot, is_visible
        self._closed = False
        self._after = None
        self._record_signature = None
        self._records, self._arcs, self._positions = {}, {}, {}
        self.labels, self.sliders = {}, {}
        self._slider_draft = self._slider_motion = None
        self._feedback_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='orca-joint-feedback')
        self._feedback_request = self._feedback_hand = None
        self._feedback_due = 0
        self.status = tk.StringVar(self)

        header = ttk.Frame(self)
        header.pack(fill='x', pady=(0, px(6)))
        ttk.Label(header, text=tr('Joint control'), font=(FONT, 11, 'bold')).pack(side='left')
        self.commission_button = ttk.Button(header, text=tr('Limit calibration'), command=show_commissioning)
        self.commission_button.pack(side='right')

        dock = ttk.Frame(self)
        dock.pack(side='bottom', fill='x', pady=(px(5), 0))
        self.cancel_target_button = ttk.Button(dock, text='停止定位', style='Danger.TButton', command=self.stop)
        self.status_label = ttk.Label(dock, textvariable=display_var(self.status), wraplength=px(300))
        self.status_label.pack(side='left', fill='x', expand=True)
        dock.bind('<Configure>', lambda event: self.status_label.configure(wraplength=max(px(100), event.width - px(112))))

        viewport = ttk.Frame(self)
        viewport.pack(fill='both', expand=True)
        self.canvas = tk.Canvas(viewport, width=px(355), height=px(280), highlightthickness=0, background=BG)
        scrollbar = ttk.Scrollbar(viewport, orient='vertical', command=self.canvas.yview)
        scrollbar.pack(side='right', fill='y')
        self.canvas.pack(side='left', fill='both', expand=True)
        self.canvas.configure(yscrollcommand=scrollbar.set)
        panel = card(self.canvas, px, 6)
        item = self.canvas.create_window((0, 0), window=panel, anchor='nw')
        panel.bind('<Configure>', lambda event: self.canvas.configure(scrollregion=self.canvas.bbox('all')))
        self.canvas.bind('<Configure>', lambda event: self.canvas.itemconfigure(item, width=event.width))
        panel.columnconfigure(1, weight=1)
        for column, title in enumerate(('关节', '行程', '目标', '实测')):
            tk.Label(panel, text=title, bg=SURFACE, fg=MUTED, font=(FONT, 9, 'bold')).grid(
                row=0, column=column, sticky='w', padx=px(3), pady=(0, px(4)))
        row = 1
        for _, joints in (*reversed(JOINT_GROUPS[:-1]), JOINT_GROUPS[-1]):
            for index, (joint, _) in enumerate(joints):
                padding = (px(4) if index == 0 else 0, px(1))
                label = tk.Label(panel, text=tr(JOINT_LABELS[joint]), bg=SURFACE, fg=INK,
                                 font=(FONT, 9), anchor='w')
                label.grid(row=row, column=0, sticky='w', padx=(px(2), px(4)), pady=padding)
                self.labels[joint] = label
                offset = tk.IntVar(self)
                scale = tk.Scale(panel, from_=0, to=1, orient='horizontal', variable=offset, length=px(82),
                                 showvalue=False, bg=SURFACE, troughcolor='#e4edf4',
                                 activebackground=ACCENT, highlightbackground=SURFACE,
                                 highlightcolor=ACCENT, borderwidth=1, sliderlength=px(16),
                                 state='disabled', takefocus=True)
                scale.grid(row=row, column=1, sticky='ew', padx=px(4), pady=padding)
                for event in ('<ButtonPress-1>', '<Left>', '<Right>'):
                    scale.bind(event, lambda event, j=joint: self.begin_slider(j))
                for event in ('<ButtonRelease-1>', '<Return>'):
                    scale.bind(event, lambda event, j=joint: self.commit_slider(j))
                scale.bind('<FocusOut>', lambda event, j=joint: self.cancel_slider(j))
                target, feedback = tk.StringVar(self, '—'), tk.StringVar(self, '—')
                tk.Label(panel, textvariable=target, bg=SURFACE, fg=ACCENT, width=6, anchor='w',
                         font=(FONT, 9)).grid(row=row, column=2, sticky='w', padx=px(2), pady=padding)
                tk.Label(panel, textvariable=feedback, bg=SURFACE, fg=INK, width=5, anchor='w',
                         font=(FONT, 9)).grid(row=row, column=3, sticky='w', padx=px(2), pady=padding)
                self.sliders[joint] = (scale, offset, target, feedback)
                row += 1
        self.top = self.winfo_toplevel()
        self._bindings = [(event, self.top.bind(event, callback, add='+'))
                          for event, callback in (('<Escape>', self.escape), ('<FocusOut>', self.focus_out),
                                                  ('<MouseWheel>', self.scroll))]
        self.refresh()

    def begin_slider(self, joint):
        scale, offset, _, _ = self.sliders[joint]
        if str(scale.cget('state')) == 'normal' and (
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
        if not self.is_visible() or str(scale.cget('state')) == 'disabled' or offset.get() == draft[1]:
            return
        try:
            start, _ = self._arcs[joint]
            self.controller.move_joint_to(joint, (start + offset.get()) % 4096)
            self._slider_motion = joint
        except (KeyError, ValueError) as exc:
            self.report_failure(joint, str(exc))

    def report_failure(self, joint, message):
        self.status.set(message)
        _, _, hand = self.hand_provider()
        if hand is not None:
            try:
                path = limit_store_path(hand).with_name('commissioning_errors.jsonl')
                with path.open('a', encoding='utf-8') as stream:
                    stream.write(json.dumps(dict(timestamp=datetime.now(timezone.utc).isoformat(),
                                                 origin='joint_control_ui', error=message, selected_joints=[joint],
                                                 selected_motors=[hand.config.joint_to_motor_map[joint]])) + '\n')
            except (OSError, KeyError):
                logging.exception('Could not save manual control error')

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
        if idle and self.is_visible() and self._feedback_request is None and now >= self._feedback_due and self._records:
            self._feedback_due = now + .45
            motors = {j: record['motor'] for j, record in self._records.items()}
            self._feedback_request = self._feedback_worker.submit(
                self.read_slider_feedback, hand, motors, self.hand_provider)
        for joint, (scale, offset, target, feedback) in self.sliders.items():
            arc, position = self._arcs.get(joint), self._positions.get(joint)
            slider_state = 'normal' if idle and arc is not None and position is not None else 'disabled'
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

    def refresh_records(self, hand):
        paths = (self.settings_path, limit_store_path(hand), self.settings_path.with_name('servo_limits.json'),
                 direction_path(hand))
        signature = (id(hand), *(path.stat().st_mtime_ns if path.exists() else None for path in paths))
        if signature == self._record_signature:
            return
        self._slider_draft = None
        self._records = {row['joint']: row for row in motor_records(hand, self.settings_path)}
        limits = LegacyLimits(hand, self.settings_path)
        self._arcs = {joint: limits.arc_for(record['motor'], limits.directions)
                      for joint, record in self._records.items() if limits.ready(record['motor'])}
        for joint, record in self._records.items():
            label = tr('Wrist rotation') if joint == 'wrist' else tr(JOINT_LABELS[joint])
            self.labels[joint].configure(text=f"{record['motor']:02d}  {label}")
        for joint, (_, span) in self._arcs.items():
            self.sliders[joint][0].configure(from_=limits.MARGIN, to=span - limits.MARGIN)
        self._record_signature = signature

    def scroll(self, event):
        if self.is_visible() and (event.widget is self.canvas or str(event.widget).startswith(str(self.canvas) + '.')):
            self.canvas.yview_scroll(-int(event.delta / 120), 'units')
            return 'break'

    def escape(self, event=None):
        if self.is_visible() and (self._slider_motion is not None or self._slider_draft is not None):
            self.stop()
            return 'break'

    def focus_out(self, event=None):
        if not self._closed and self._slider_motion is not None:
            self.after_idle(self._check_focus)

    def _check_focus(self):
        if not self._closed and not focus_in_window(self.top):
            self.stop()

    def stop(self):
        self._slider_draft = None
        if self._slider_motion is not None:
            self.controller.stop_recovery()

    def release_hand(self):
        self.stop()

    def refresh(self):
        if self._closed:
            return
        state, message, hand = self.hand_provider()
        if self._slider_motion is not None:
            self.status.set(message)
            if state != 'recovering':
                self._positions.pop(self._slider_motion, None)
                self._slider_motion = None
                self._feedback_due = 0
        connected = state == 'connected' and hand is not None
        if connected:
            try:
                self.refresh_records(hand)
            except (OSError, ValueError) as exc:
                self._arcs.clear()
                self.status.set(str(exc))
        elif state != 'recovering':
            self._record_signature = None
            self._arcs.clear()
        if self._slider_motion is not None:
            if not self.cancel_target_button.winfo_manager():
                self.cancel_target_button.pack(side='right')
        else:
            self.cancel_target_button.pack_forget()
        self.refresh_sliders(state, hand, connected)
        self._after = self.after(50, self.refresh)

    def close(self):
        self._closed = True
        if self._after:
            self.after_cancel(self._after)
        for sequence, binding in self._bindings:
            self.top.unbind(sequence, binding)
        self.release_hand()
        self._feedback_worker.shutdown(wait=False, cancel_futures=True)
