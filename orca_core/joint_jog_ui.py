"""Anatomical joint selector embedded in the control desk."""
import tkinter as tk
from tkinter import ttk

from pathlib import Path
from .utils.tk_theme import BG, SURFACE, INK, MUTED, LINE, ACCENT, FONT, card

from .joint_jog import JOINT_GROUPS, JOINT_LABELS, JogWorker, wrist_bounds
from .vision.tracking import load_settings


class JointJogPage(ttk.Frame):
    def __init__(self, parent, settings_path, hand_provider, px, is_visible):
        super().__init__(parent)
        self.settings_path = Path(settings_path)
        self.hand_provider, self.is_visible = hand_provider, is_visible
        self.worker = None
        self._closed = False
        self._after = None
        self._held = None
        self._release_after = None
        self._bindings = []
        self._wrist_signature = None
        self._wrist_ready = False
        self.selections, self.buttons = {}, {}
        self.speed = tk.DoubleVar(self, 5)
        self.confirmed = tk.BooleanVar(self, False)
        self.status = tk.StringVar(self, 'Connect a device to begin.')
        self.selection_text = tk.StringVar(self, 'No joints selected')
        self.targets_text = tk.StringVar(self, '')
        self.wrist_status = tk.StringVar(self, 'Motor 1 / Max 180 degrees / Locked until endpoints are measured')
        p = px

        # Reserve the control dock first so Stop remains visible while scrolling.
        dock = card(self, p, 14)
        dock.pack(side='bottom', fill='x', pady=(p(12), 0))
        heading = tk.Frame(dock, bg=SURFACE)
        heading.pack(fill='x')
        tk.Label(heading, textvariable=self.selection_text, bg=SURFACE, fg=INK,
                 font=(FONT, 10, 'bold'), anchor='w', wraplength=p(490)).pack(side='left')
        tk.Label(heading, text='JOG SPEED', bg=SURFACE, fg=MUTED,
                 font=(FONT, 8, 'bold')).pack(side='right', padx=(p(10), 0))
        self.speed_input = ttk.Spinbox(heading, from_=1, to=15, increment=1, width=4, textvariable=self.speed)
        self.speed_input.pack(side='right')
        tk.Label(heading, text='deg/s', bg=SURFACE, fg=MUTED).pack(side='right', padx=p(6))
        self.confirm_check = tk.Checkbutton(dock,
            text='I have verified calibration, joint mapping and protection.', variable=self.confirmed,
            command=self.confirmation_changed, bg=SURFACE, fg=MUTED, activebackground=SURFACE,
            selectcolor=SURFACE, borderwidth=0, highlightthickness=0, anchor='w')
        self.confirm_check.pack(anchor='w', pady=(p(6), p(8)))
        actions = tk.Frame(dock, bg=SURFACE)
        actions.pack(fill='x')
        self.arm_button = ttk.Button(actions, text='Arm selected', command=self.arm, style='Primary.TButton')
        self.arm_button.pack(side='left', padx=(0, p(10)))
        self.minus = ttk.Button(actions, text='←  Negative', style='Jog.TButton')
        self.minus.pack(side='left', padx=(0, p(6)))
        self.plus = ttk.Button(actions, text='Positive  →', style='Jog.TButton')
        self.plus.pack(side='left')
        self.stop_button = ttk.Button(actions, text='Stop / Release torque', command=self.stop,
                                      style='Danger.TButton')
        self.stop_button.pack(side='right')
        for button, sign in ((self.minus, -1), (self.plus, 1)):
            button.bind('<ButtonPress-1>', lambda event, s=sign: self.press(s))
            button.bind('<ButtonRelease-1>', lambda event: self.release())
            button.bind('<Leave>', lambda event: self.release())
        tk.Label(dock, textvariable=self.status, bg=SURFACE, fg=ACCENT, anchor='w',
                 wraplength=p(760), justify='left').pack(fill='x', pady=(p(10), 0))
        tk.Label(dock, textvariable=self.targets_text, bg=SURFACE, fg=MUTED,
                 wraplength=p(760), justify='left', font=(FONT, 9)).pack(anchor='w')

        toolbar = ttk.Frame(self)
        toolbar.pack(fill='x', pady=(0, p(10)))
        ttk.Label(toolbar, text='RIGHT HAND / SELECT JOINTS', style='Muted.TLabel',
                  font=(FONT, 9, 'bold')).pack(side='left')
        self.none_button = ttk.Button(toolbar, text='Clear', command=lambda: self.select_all(False))
        self.none_button.pack(side='right')
        self.all_button = ttk.Button(toolbar, text='Select all', command=lambda: self.select_all(True))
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
                tk.Label(panel, text='WRIST', bg=SURFACE, fg=INK,
                         font=(FONT, 10, 'bold')).pack(side='left', padx=(0, p(16)))
            else:
                tk.Label(panel, text=f'{col + 1:02d}', bg=SURFACE, fg=ACCENT,
                         font=(FONT, 9, 'bold')).pack(anchor='w')
                tk.Label(panel, text=finger, bg=SURFACE, fg=INK,
                         font=(FONT, 12, 'bold')).pack(anchor='w', pady=(p(2), p(10)))
            for joint, name in joints:
                variable = tk.BooleanVar(self, False)
                self.selections[joint] = variable
                button = tk.Checkbutton(panel, text=name, variable=variable, indicatoron=False,
                    selectcolor='#dceff1', relief='flat', offrelief='flat', overrelief='flat',
                    bg='#f1f5f9', fg=INK, activebackground='#e4eef2', activeforeground=ACCENT,
                    disabledforeground='#8c9bad', borderwidth=0, highlightthickness=1,
                    highlightbackground=SURFACE, highlightcolor=ACCENT, cursor='hand2',
                    font=(FONT, 10), padx=p(6), pady=p(10), command=self.selection_changed)
                button.pack(side='left' if wrist else 'top', fill='x', pady=p(3))
                self.buttons[joint] = button
            if wrist:
                tk.Label(panel, text='180° MAX', bg=SURFACE, fg=MUTED,
                         font=(FONT, 9, 'bold')).pack(side='right')
        ttk.Label(content, textvariable=self.wrist_status, style='Muted.TLabel',
                  wraplength=p(730)).pack(anchor='w', pady=(p(10), p(5)))
        ttk.Label(content, text='Tap for a 1° step. Hold to jog. Release to stop jogging. Esc releases torque.',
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

    def scroll(self, event):
        if self.is_visible() and str(event.widget).startswith(str(self) + '.'):
            if event.widget.winfo_class() not in ('Spinbox', 'TSpinbox'):
                self.canvas.yview_scroll(-int(event.delta / 120), 'units')
                return 'break'

    def selection_changed(self):
        names = [JOINT_LABELS[j] for j in self.selected()]
        summary = ', '.join(names[:2]) + (f' + {len(names) - 2} more' if len(names) > 2 else '')
        self.selection_text.set(f'{len(names)} selected / {summary}' if names else 'No joints selected')

    def select_all(self, enabled):
        if self.worker and self.worker.engaged:
            return
        state, _, hand = self.hand_provider()
        available = self.available_joints(state, hand)
        for joint, variable in self.selections.items():
            variable.set(enabled and joint in available)
        self.selection_changed()

    def available_joints(self, state, hand):
        if state != 'connected' or hand is None:
            self._wrist_signature = None
            self._wrist_ready = False
            self.wrist_status.set('Wrist / Motor 1 / Max 180 degrees / Connect to check measured endpoints')
            return set()
        available = set(hand.config.joint_to_motor_map)
        try:
            signature = (id(hand), self.settings_path.stat().st_mtime_ns)
            if self._wrist_signature != signature:
                self._wrist_signature = signature
                self._wrist_ready = False
                try:
                    low, high = wrist_bounds(load_settings(self.settings_path), hand.config.joint_to_motor_map)
                    self._wrist_ready = True
                    self.wrist_status.set(f'Wrist / Motor 1 / Confirmed range {low:g} to {high:g} degrees; calibration and protection still required')
                except Exception as exc:
                    self.wrist_status.set(f'Wrist / {exc}')
        except OSError:
            self._wrist_signature = None
            self._wrist_ready = False
            self.wrist_status.set('Wrist / Cannot read protection settings; arming blocked')
        if not self._wrist_ready:
            available.discard('wrist')
        return available

    def confirmation_changed(self):
        if not self.confirmed.get():
            self.stop()

    def arm(self):
        try:
            if self.worker and self.worker.engaged:
                raise ValueError('Stop the current control session first')
            if not self.confirmed.get():
                raise ValueError('Review the configuration and check the arming confirmation')
            state, _, hand = self.hand_provider()
            if state != 'connected' or hand is None:
                raise ValueError('Connect the hand on the Connection page first')
            if not self.selected():
                raise ValueError('Select at least one joint')
            self.worker = JogWorker(hand, load_settings(self.settings_path), self.selected())
            self.top.focus_set()
        except Exception as exc:
            self.status.set(str(exc))

    def press(self, sign):
        if self.worker:
            try:
                self.worker.press(sign, float(self.speed.get()))
                self.top.focus_set()
            except (ValueError, tk.TclError) as exc:
                self.status.set(str(exc))
        return 'break'

    def release(self):
        self._held = None
        if self._release_after:
            self.after_cancel(self._release_after)
            self._release_after = None
        if self.worker:
            self.worker.release()
        return 'break'

    def key_press(self, event, sign):
        if not self.is_visible() or event.widget.winfo_class() in ('Entry', 'TEntry', 'Spinbox', 'TSpinbox', 'Text'):
            return
        if self._release_after:
            self.after_cancel(self._release_after)
            self._release_after = None
        if self._held is None:
            self._held = sign
            self.press(sign)
        return 'break'

    def key_release(self, event, sign):
        if self._held == sign:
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
        focus = self.top.focus_get()
        if focus is None or focus.winfo_toplevel() != self.top:
            self.stop()

    def stop(self):
        self.release()
        self.confirmed.set(False)
        if self.worker:
            self.worker.stop()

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
        busy = self.worker is not None and self.worker.engaged
        active = False
        if self.worker:
            if self.is_visible():
                self.worker.heartbeat()
            message, active, targets = self.worker.snapshot()
            self.status.set(message)
            # Keep the fixed dock compact when the whole hand is selected.
            shown = list(targets.items())[:3]
            self.targets_text.set('Targets: ' + '; '.join(f'{JOINT_LABELS[j]} {v:.1f}°' for j, v in shown)
                                  + (f' / {len(targets) - 3} more joints' if len(targets) > 3 else ''))
        selection_changed = False
        for joint, button in self.buttons.items():
            button.configure(state='disabled' if busy or joint not in available else 'normal')
            if not busy and joint not in available and self.selections[joint].get():
                self.selections[joint].set(False)
                selection_changed = True
        if selection_changed:
            self.selection_changed()
        for button in (self.all_button, self.none_button):
            button.configure(state='disabled' if busy else 'normal')
        self.arm_button.configure(state='normal' if state == 'connected' and not busy else 'disabled')
        for button in (self.minus, self.plus):
            button.configure(state='normal' if active else 'disabled')
        self._after = self.after(50, self.refresh)

    def close(self):
        self._closed = True
        if self._after:
            self.after_cancel(self._after)
        for sequence, binding in self._bindings:
            self.top.unbind(sequence, binding)
        self.release_hand()
