"""Direct sliders for the calibrated joints of the right hand."""
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import json
import logging
from pathlib import Path
import tkinter as tk
from tkinter import ttk

from .commissioning import limit_store_path
from .joint_diagram import JointDiagram
from .joint_jog import JOINT_GROUPS, JOINT_LABELS
from .legacy_control import LegacyLimits
from .manual_control import motor_records
from .manual_limits import direction_path
from .utils.timing import monotonic
from .utils.tk_display import focus_in_window
from .utils.tk_theme import ACCENT, BG, FONT, INK, MUTED, SURFACE, card
from .utils.ui_language import display_var, tr


class JointJogPage(ttk.Frame):
    NUDGE_COUNTS = 11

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
        self.entries, self.readouts = {}, {}
        self.selected, self._moving_joints = set(), set()
        self._slider_draft = self._target_edit = self._hovered_joint = None
        self.diagram = None
        self._feedback_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='orca-joint-feedback')
        self._feedback_request = self._feedback_hand = None
        self._feedback_due = 0
        self.status = tk.StringVar(self)
        self.selection_hint = ttk.Label(self, text='', style='Muted.TLabel')

        header = ttk.Frame(self)
        header.pack(fill='x', pady=(0, px(6)))
        ttk.Label(header, text=tr('Joint control'), font=(FONT, 13, 'bold')).pack(side='left')
        self.commission_button = ttk.Button(header, text=tr('Limit calibration'), command=show_commissioning)
        self.commission_button.pack(side='right')

        dock = ttk.Frame(self)
        dock.pack(side='bottom', fill='x', pady=(px(5), 0))
        self.cancel_target_button = ttk.Button(dock, text='Stop positioning', style='Danger.TButton', command=self.stop)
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
        def fit_panel(event):
            self.canvas.itemconfigure(item, width=event.width,
                                      height=max(event.height, panel.winfo_reqheight()))
        self.canvas.bind('<Configure>', fit_panel)
        panel.columnconfigure(1, weight=1)
        for column, title in enumerate(('Joint', 'Travel', 'Target', 'Measured')):
            tk.Label(panel, text=title, bg=SURFACE, fg=MUTED, font=(FONT, 10, 'bold')).grid(
                row=0, column=column, sticky='w', padx=px(3), pady=(0, px(4)))
        row = 1
        for _, joints in (*reversed(JOINT_GROUPS[:-1]), JOINT_GROUPS[-1]):
            for index, (joint, _) in enumerate(joints):
                padding = (px(6) if index == 0 else px(2), px(2))
                panel.rowconfigure(row, weight=1)
                label = tk.Label(panel, text=tr(JOINT_LABELS[joint]), bg=SURFACE, fg=INK,
                                 font=(FONT, 10), wraplength=px(120), justify='left', anchor='w', cursor='hand2', takefocus=True)
                label.grid(row=row, column=0, sticky='w', padx=(px(2), px(4)), pady=padding)
                for event in ('<Button-1>', '<space>', '<Return>'):
                    label.bind(event, lambda event, j=joint: self.toggle_joint(j))
                self.labels[joint] = label
                offset = tk.IntVar(self)
                scale = tk.Scale(panel, from_=0, to=1, orient='horizontal', variable=offset, length=px(82),
                                 showvalue=False, bg=SURFACE, troughcolor='#e4edf4',
                                 activebackground=ACCENT, highlightbackground=SURFACE,
                                 highlightcolor=ACCENT, borderwidth=1, sliderlength=px(20), width=px(12),
                                 state='disabled', takefocus=True)
                scale.grid(row=row, column=1, sticky='ew', padx=px(4), pady=padding)
                scale.bind('<ButtonPress-1>', lambda event, j=joint: self.begin_slider(j))
                for key, sign in (('Left', -1), ('Right', 1)):
                    scale.bind(f'<{key}>', lambda event, j=joint, value=sign: self.scale_key(j, value))
                for event in ('<ButtonRelease-1>', '<Return>'):
                    scale.bind(event, lambda event, j=joint: self.commit_slider(j))
                scale.bind('<FocusOut>', lambda event, j=joint: self.cancel_slider(j))
                target, feedback = tk.StringVar(self, '—'), tk.StringVar(self, '—')
                entry = tk.Entry(panel, textvariable=target, bg=SURFACE, readonlybackground=SURFACE,
                                 fg=ACCENT, width=5, font=(FONT, 10), relief='flat', borderwidth=1,
                                 highlightthickness=1, highlightbackground='#d5e1e9', highlightcolor=ACCENT,
                                 state='readonly')
                entry.grid(row=row, column=2, sticky='w', padx=px(2), pady=padding)
                entry.bind('<Button-1>', lambda event, j=joint: self.start_target_edit(j))
                entry.bind('<FocusIn>', lambda event, j=joint: self.start_target_edit(j))
                entry.bind('<FocusOut>', lambda event, j=joint: self.cancel_target_edit(j))
                entry.bind('<Return>', lambda event, j=joint: self.commit_target(j))
                entry.bind('<Escape>', lambda event, j=joint: self.cancel_target_edit(j))
                self.entries[joint] = entry
                readout = tk.Label(panel, textvariable=feedback, bg=SURFACE, fg=INK, width=4, anchor='w', font=(FONT, 10))
                readout.grid(row=row, column=3, sticky='w', padx=px(2), pady=padding)
                self.readouts[joint] = readout
                self.sliders[joint] = (scale, offset, target, feedback)
                row += 1
        self.top = self.winfo_toplevel()
        self._bindings = [(event, self.top.bind(event, callback, add='+'))
                          for event, callback in (('<Escape>', self.escape), ('<FocusOut>', self.focus_out),
                                                  ('<Left>', lambda event: self.nudge_key(event, -1)),
                                                  ('<Right>', lambda event: self.nudge_key(event, 1)),
                                                  ('<MouseWheel>', self.scroll))]
        self.refresh()

    def attach_diagram(self, parent, px):
        self.diagram = JointDiagram(parent, px, self.hover_joint)
        self.diagram.pack(side='bottom', fill='x', pady=(px(8), 0))
        self.diagram.set_motors({joint: record['motor'] for joint, record in self._records.items()})
        self.paint_highlights()

    def toggle_joint(self, joint):
        if joint in self.selected:
            self.selected.remove(joint)
        else:
            self.selected.add(joint)
        self.focus_set()
        if self.selected:
            self.selection_hint.configure(text=f'Selected {len(self.selected)} axes / Left/Right to adjust')
            if not self.selection_hint.winfo_manager():
                self.selection_hint.pack(anchor='w', before=self.canvas.master)
        else:
            self.selection_hint.pack_forget()
        self.paint_highlights()
        return 'break'

    def hover_joint(self, joint):
        self._hovered_joint = joint
        self.paint_highlights()
        if joint:
            label = self.labels[joint]
            top = self.canvas.canvasy(0)
            bottom = top + self.canvas.winfo_height()
            bounds = self.canvas.bbox('all')
            y = label.winfo_y()
            if bounds and bounds[3] > 0 and (y < top or y + label.winfo_height() > bottom):
                self.canvas.yview_moveto(max(0, (y - self.canvas.winfo_height() / 2) / bounds[3]))

    def paint_highlights(self):
        active = set(self._moving_joints)
        if self._slider_draft is not None:
            active.add(self._slider_draft[0])
        if self._target_edit is not None:
            active.add(self._target_edit)
        for joint, label in self.labels.items():
            background = ('#fff1de' if joint in active else '#dbeaf5' if joint == self._hovered_joint
                          else '#e1f1f0' if joint in self.selected else SURFACE)
            label.configure(bg=background, fg=ACCENT if joint in self.selected else INK)
            self.sliders[joint][0].configure(bg=background, highlightbackground=background)
            self.entries[joint].configure(bg=background, readonlybackground=background)
            self.readouts[joint].configure(bg=background)
        if self.diagram is not None:
            self.diagram.update_highlights(self.selected, active)

    def start_target_edit(self, joint):
        if self._target_edit == joint or str(self.entries[joint].cget('state')) != 'normal':
            return
        self._slider_draft = None
        self._target_edit = joint
        self.entries[joint].focus_set()
        self.entries[joint].selection_range(0, 'end')
        self.status.set('Enter to apply target')
        self.paint_highlights()
        return 'break'

    def cancel_target_edit(self, joint):
        if self._target_edit == joint:
            self._target_edit = None
            if joint in self._arcs:
                _, offset, target, _ = self.sliders[joint]
                target.set(str((self._arcs[joint][0] + offset.get()) % 4096))
            if self.status.get() == 'Enter to apply target':
                self.status.set('')
            self.paint_highlights()
            return 'break'

    def commit_target(self, joint):
        if (self._target_edit != joint or not self.is_visible() or self.hand_provider()[0] != 'connected'
                or str(self.entries[joint].cget('state')) != 'normal'):
            return 'break'
        scale, offset, target, _ = self.sliders[joint]
        try:
            position = int(target.get())
            requested = LegacyLimits.position_offset(position, self._arcs[joint])
        except ValueError:
            self.status.set('Enter an integer encoder count from 0 to 4095.')
            return 'break'
        low, high = sorted((float(scale.cget('from')), float(scale.cget('to'))))
        if not low <= requested <= high:
            self.status.set('Target is outside the calibrated travel for this axis.')
            return 'break'
        self._target_edit = None
        self.focus_set()
        self.status.set('')
        if position != self._positions.get(joint):
            self.request_positions({joint: position})
            if joint in self._moving_joints:
                offset.set(requested)
                target.set(str(position))
        self.paint_highlights()
        return 'break'

    def scale_key(self, joint, sign):
        if self.selected:
            self.nudge(sign)
            return 'break'
        return self.begin_slider(joint)

    def nudge_key(self, event, sign):
        widget = event.widget
        if (self.is_visible() and self.selected and (widget is self or str(widget).startswith(str(self.canvas) + '.'))
                and widget.winfo_class() != 'Entry'):
            self.nudge(sign)
            return 'break'

    def nudge(self, sign):
        if not self.is_visible() or self.hand_provider()[0] != 'connected' or self._moving_joints:
            return
        offsets = {}
        for joint in self.sliders:
            scale, offset, _, _ = self.sliders[joint]
            if joint not in self.selected or str(scale.cget('state')) == 'disabled':
                continue
            left, right = int(float(scale.cget('from'))), int(float(scale.cget('to')))
            low, high = sorted((left, right))
            increment = sign * self.NUDGE_COUNTS if left < right else -sign * self.NUDGE_COUNTS
            adjusted = max(low, min(high, offset.get() + increment))
            if adjusted != offset.get():
                offsets[joint] = adjusted
        if not offsets:
            return
        self._slider_draft = None
        self.request_positions({joint: (self._arcs[joint][0] + offset) % 4096
                                for joint, offset in offsets.items()}, fine=True)
        for joint in self._moving_joints:
            _, offset, target, _ = self.sliders[joint]
            offset.set(offsets[joint])
            target.set(str((self._arcs[joint][0] + offsets[joint]) % 4096))

    def begin_slider(self, joint):
        scale, offset, _, _ = self.sliders[joint]
        # Tk marks a hovered handle "active"; it is still enabled for dragging.
        if str(scale.cget('state')) != 'disabled' and (
                self._slider_draft is None or self._slider_draft[0] != joint):
            self._slider_draft = (joint, offset.get())
            self.paint_highlights()

    def cancel_slider(self, joint):
        if self._slider_draft is not None and self._slider_draft[0] == joint:
            self._slider_draft = None
            self.paint_highlights()

    def commit_slider(self, joint):
        draft = self._slider_draft
        if draft is None or draft[0] != joint:
            return
        self._slider_draft = None
        self.paint_highlights()
        scale, offset, _, _ = self.sliders[joint]
        if not self.is_visible() or str(scale.cget('state')) == 'disabled' or offset.get() == draft[1]:
            return
        try:
            start, _ = self._arcs[joint]
            self.request_positions({joint: (start + offset.get()) % 4096})
        except (KeyError, ValueError) as exc:
            self.report_failure({joint}, str(exc))

    def request_positions(self, positions, *, fine=False):
        try:
            if fine:
                self.controller.move_joints_to(positions, fine=True)
            else:
                self.controller.move_joint_to(*next(iter(positions.items())))
            self._moving_joints = set(positions)
            self.paint_highlights()
        except ValueError as exc:
            self.report_failure(positions, str(exc))

    def report_failure(self, joints, message):
        self.status.set(message)
        _, _, hand = self.hand_provider()
        if hand is not None:
            try:
                path = limit_store_path(hand).with_name('commissioning_errors.jsonl')
                with path.open('a', encoding='utf-8') as stream:
                    stream.write(json.dumps(dict(timestamp=datetime.now(timezone.utc).isoformat(),
                                                 origin='joint_control_ui', error=message, selected_joints=list(joints),
                                                 selected_motors=[hand.config.joint_to_motor_map[joint] for joint in joints])) + '\n')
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
            # Preserve Tk's hover state. Only change whether input is enabled.
            if (str(scale.cget('state')) == 'disabled') != (slider_state == 'disabled'):
                scale.configure(state=slider_state)
                self.entries[joint].configure(state='normal' if slider_state == 'normal' else 'readonly')
            if slider_state == 'disabled' and self._target_edit == joint:
                self.cancel_target_edit(joint)
            reading = str(position) if position is not None else '—'
            if feedback.get() != reading:
                feedback.set(reading)
            if arc is None or position is None:
                requested = 'Calibration pending' if state == 'connected' and arc is None else '—'
            else:
                start, _ = arc
                editing = self._slider_draft is not None and self._slider_draft[0] == joint
                if not editing and joint not in self._moving_joints:
                    safe_position = LegacyLimits.clamp_position(position, arc)
                    safe_offset = (safe_position - start) % 4096
                    if offset.get() != safe_offset:
                        offset.set(safe_offset)
                requested = str((start + offset.get()) % 4096)
            if self._target_edit != joint and target.get() != requested:
                target.set(requested)

    def refresh_records(self, hand):
        paths = (self.settings_path, limit_store_path(hand), self.settings_path.with_name('servo_limits.json'),
                 direction_path(hand))
        signature = (id(hand), *(path.stat().st_mtime_ns if path.exists() else None for path in paths))
        if signature == self._record_signature:
            return
        self._slider_draft = None
        self._target_edit = None
        self._records = {row['joint']: row for row in motor_records(hand, self.settings_path)}
        limits = LegacyLimits(hand, self.settings_path)
        self._arcs = {joint: limits.arc_for(record['motor'], limits.directions)
                      for joint, record in self._records.items() if limits.ready(record['motor'])}
        for joint, record in self._records.items():
            label = tr('Wrist rotation') if joint == 'wrist' else tr(JOINT_LABELS[joint])
            self.labels[joint].configure(text=f"{record['motor']:02d}  {label}")
        for joint, (_, span) in self._arcs.items():
            positive = limits.directions[self._records[joint]['motor']]
            left, right = limits.MARGIN, span - limits.MARGIN
            left_direction = 'Left' if joint.endswith('_abd') else 'Inward'
            if joint != 'wrist' and positive == left_direction:
                left, right = right, left
            self.sliders[joint][0].configure(from_=left, to=right)
        self._record_signature = signature
        if self.diagram is not None:
            self.diagram.set_motors({joint: record['motor'] for joint, record in self._records.items()})
        self.paint_highlights()

    def scroll(self, event):
        if self.is_visible() and (event.widget is self.canvas or str(event.widget).startswith(str(self.canvas) + '.')):
            self.canvas.yview_scroll(-int(event.delta / 120), 'units')
            return 'break'

    def escape(self, event=None):
        if self.is_visible() and (self._moving_joints or self._slider_draft is not None):
            self.stop()
            return 'break'

    def focus_out(self, event=None):
        if not self._closed and self._moving_joints:
            self.after_idle(self._check_focus)

    def _check_focus(self):
        if not self._closed and not focus_in_window(self.top):
            self.stop()

    def stop(self):
        self._slider_draft = None
        self._target_edit = None
        if self._moving_joints:
            self.controller.stop_recovery()
        self.paint_highlights()

    def release_hand(self):
        self.stop()

    def refresh(self):
        if self._closed:
            return
        state, message, hand = self.hand_provider()
        if self._moving_joints:
            self.status.set(message)
            if state != 'recovering':
                for joint in self._moving_joints:
                    self._positions.pop(joint, None)
                self._moving_joints.clear()
                self._feedback_due = 0
                self.paint_highlights()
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
        if self._moving_joints:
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
