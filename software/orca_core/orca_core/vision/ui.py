"""Embedded camera and teleoperation page for the desktop launcher."""
import tkinter as tk
from tkinter import ttk

from ..utils.timing import monotonic
from ..utils.tk_theme import BG, SURFACE, MUTED, FONT, ACCENT
from ..joint_jog import JOINT_LABELS
from .tracking import load_settings
from .upstream import create_tracker
from .legacy_follow import LegacyFollowWorker, build_mappings
from .collision import readiness as collision_readiness


class VisionPage(ttk.Frame):
    def __init__(self, parent, settings_path, hand_provider, px, tracker=None):
        super().__init__(parent)
        self.settings_path = settings_path
        self.hand_provider = hand_provider
        self.px = px
        self.tracker = tracker if tracker is not None else create_tracker(load_settings(settings_path), settings_path)
        self.follower = None
        self._after = None
        self._closed = False
        self._image = None
        self._last_sequence = None
        self._camera_error = None
        self._action_error = None
        self._mapping_next_refresh = 0
        self._mapping_ready = False
        self._mapping_rows = {}
        self.camera_index = tk.StringVar(self, '0')
        self.side = tk.StringVar(self, 'Right hand')
        self.confirmed = tk.BooleanVar(self, False)
        self.camera_status = tk.StringVar(self, 'Opening camera...')
        self.follow_status = tk.StringVar(self, 'View only / No motor commands')
        p = px
        controls = ttk.Frame(self, style='Card.TFrame', padding=p(12))
        controls.pack(fill='x', pady=(0, p(12)))
        ttk.Label(controls, text='CAMERA', style='CardTitle.TLabel').pack(side='left')
        self.camera_input = ttk.Spinbox(controls, from_=0, to=20, textvariable=self.camera_index, width=3)
        self.camera_input.pack(side='left', padx=(p(6), p(12)))
        self.side_input = ttk.Label(controls, text='RIGHT HAND', style='Card.TLabel')
        self.side_input.pack(side='left', padx=(0, p(12)))
        self.start_button = ttk.Button(controls, text='Retry camera', command=self.start_camera, style='Primary.TButton')
        self.start_button.pack(side='left')
        ttk.Button(controls, text='Stop camera', command=self.pause, style='Launch.TButton').pack(side='left', padx=p(8))
        media = ttk.Frame(self)
        media.pack(fill='both', expand=True)
        media.columnconfigure(0, weight=3)
        media.columnconfigure(1, weight=2)
        media.rowconfigure(0, weight=1)
        self.canvas = tk.Canvas(media, width=p(380), height=p(220), background='#14243b', highlightthickness=0)
        self.canvas.grid(row=0, column=0, sticky='nsew', padx=(0, p(12)))
        self.canvas.bind('<Configure>', self._empty_camera)
        table_frame = ttk.Frame(media)
        table_frame.grid(row=0, column=1, sticky='nsew')
        self.table = ttk.Treeview(table_frame, columns=('joint', 'angle', 'motor'), show='headings', height=7, style='Launch.Treeview')
        self.table.heading('joint', text='Joint', anchor='center')
        self.table.heading('angle', text='Target', anchor='center')
        self.table.heading('motor', text='Motor / Mapping', anchor='center')
        self.table.column('joint', width=p(190), minwidth=p(140), anchor='center')
        self.table.column('angle', width=p(65), minwidth=p(55), anchor='center')
        self.table.column('motor', width=p(200), minwidth=p(120), anchor='w')
        scroll = ttk.Scrollbar(table_frame, command=self.table.yview)
        self.table.configure(yscrollcommand=scroll.set)
        scroll.pack(side='right', fill='y')
        self.table.pack(fill='both', expand=True)
        for joint in self.tracker.settings['joint_mapping']:
            self.table.insert('', 'end', iid=joint, values=(JOINT_LABELS.get(joint, joint), '—'))
        ttk.Label(self, textvariable=self.camera_status, wraplength=p(760)).pack(anchor='w', pady=(p(12), p(6)))
        self.backend_status = tk.StringVar(self, self._backend_label())
        ttk.Label(self, textvariable=self.backend_status, wraplength=p(760)).pack(anchor='w')
        self.mapping_status = tk.StringVar(self, 'Connect the hand to load marked endpoints.')
        ttk.Label(self, textvariable=self.mapping_status, wraplength=p(760)).pack(anchor='w')
        ttk.Checkbutton(self, text='Enable only the ready joints below, using their marked directions and limits.',
                        variable=self.confirmed, command=self._confirmation_changed).pack(anchor='w', pady=(p(12), p(8)))
        actions = ttk.Frame(self)
        actions.pack(fill='x')
        self.arm_button = ttk.Button(actions, text='Enable following', command=self.arm, style='Primary.TButton')
        self.arm_button.pack(side='left')
        ttk.Button(actions, text='Stop / Release torque', command=self.stop_follow, style='Danger.TButton').pack(side='left', padx=p(8))
        ttk.Button(actions, text='Reload settings', command=self.reload, style='Launch.TButton').pack(side='right')
        ttk.Label(self, textvariable=self.follow_status, wraplength=p(760), foreground=ACCENT).pack(anchor='w', pady=(p(10), 0))
        self.refresh()

    def _empty_camera(self, event=None):
        if self._image is not None:
            return
        self.canvas.delete('placeholder')
        x, y = self.canvas.winfo_width() / 2, self.canvas.winfo_height() / 2
        self.canvas.create_text(x, y - self.px(14), text='CAMERA VIEW', fill='#dce8f2',
                                font=(FONT, 16, 'bold'), tags='placeholder')
        self.canvas.create_text(x, y + self.px(16), text='Camera opens automatically on this page',
                                fill='#92a8bf', font=(FONT, 10), tags='placeholder')

    def start_camera(self):
        self._camera_error = None
        try:
            self.tracker.start(int(self.camera_index.get()), 'Right')
        except Exception as exc:
            self._camera_error = str(exc)

    def on_show(self):
        if not self.tracker.running:
            self.start_camera()

    def arm(self):
        self._action_error = None
        try:
            if not self.confirmed.get():
                raise ValueError('Review the hardware settings and check the arming confirmation')
            state, _, hand = self.hand_provider()
            if state != 'connected' or hand is None:
                raise ValueError('Connect the hand on the Connection page first')
            if self.follower is None:
                self.follower = LegacyFollowWorker(self.tracker, self.tracker.settings, self.settings_path, ui_timeout_s=0.35)
            self.follower.heartbeat()
            self.follower.arm(hand)
        except Exception as exc:
            self._action_error = str(exc)
            self.follow_status.set(self._action_error)

    def stop_follow(self):
        self._action_error = None
        if self.follower:
            self.follower.stop()
        self.confirmed.set(False)

    def _confirmation_changed(self):
        if not self.confirmed.get():
            self.stop_follow()

    def pause(self):
        self._camera_error = None
        self.stop_follow()
        if hasattr(self.tracker, 'suspend'):
            self.tracker.suspend()
        else:
            self.tracker.stop()
        self._image = None
        self._last_sequence = None
        self.canvas.delete('all')
        self._empty_camera()

    def release_hand(self):
        self.pause()
        if self.follower:
            self.follower.close()
            self.follower = None
        self.follow_status.set('View only / No motor commands')

    def reload(self):
        try:
            self.release_hand()
            self.tracker.stop()
            if self.tracker.running:
                raise ValueError('Camera is still closing; try again shortly')
            self.tracker = create_tracker(load_settings(self.settings_path), self.settings_path)
            self._mapping_next_refresh = 0
            self.backend_status.set(self._backend_label())
            self.table.delete(*self.table.get_children())
            for joint in self.tracker.settings['joint_mapping']:
                self.table.insert('', 'end', iid=joint, values=(JOINT_LABELS.get(joint, joint), '—'))
            self.follow_status.set('Settings reloaded / View only')
            self.start_camera()
        except Exception as exc:
            self.follow_status.set(str(exc))

    def refresh_mappings(self):
        if monotonic() < self._mapping_next_refresh:
            return
        self._mapping_next_refresh = monotonic() + 0.5
        self._mapping_ready = False
        self._mapping_rows = {}
        state, _, hand = self.hand_provider()
        if state != 'connected' or hand is None:
            self.mapping_status.set('Connect the hand to load marked endpoints.')
            return
        try:
            _, mappings, skipped = build_mappings(hand, self.tracker.settings, self.settings_path)
            for joint, mapping in mappings.items():
                self._mapping_rows[joint] = f'{mapping.motor} / Ready'
            for joint, reason in skipped.items():
                self._mapping_rows[joint] = f'{hand.config.joint_to_motor_map.get(joint, "--")} / {reason}'
            self._mapping_ready = bool(mappings)
            collision_readiness(self.settings_path)
            self.mapping_status.set(f'{len(mappings)} joints ready / {len(skipped)} excluded. '
                'Model angle range maps to marked travel; legacy 35-count margins remain active. Wrist is manual only.')
        except Exception as exc:
            self._mapping_ready = False
            self.mapping_status.set(str(exc))

    def refresh(self):
        if self._closed:
            return
        if self.follower:
            self.follower.heartbeat()
        self.refresh_mappings()
        frame, status = self.tracker.snapshot()
        self.start_button.configure(state='disabled' if self.tracker.running else 'normal')
        self.camera_input.configure(state='disabled' if self.tracker.running else 'normal')
        fresh = frame is not None and 0 <= monotonic() - frame.timestamp <= self.tracker.settings['frame_timeout_s']
        busy = self.follower is not None and self.follower.engaged
        self.arm_button.configure(state='normal' if fresh and frame.targets is not None and self._mapping_ready and not busy else 'disabled')
        self.camera_status.set(self._camera_error or (status + (f' · {frame.side} {frame.confidence:.0%}' if fresh else '')))
        if frame is not None and frame.rgb is not None and frame.sequence != self._last_sequence:
            try:
                from PIL import Image, ImageTk
                image = Image.fromarray(frame.rgb)
                image.thumbnail((max(1, self.canvas.winfo_width()), max(1, self.canvas.winfo_height())))
                self._image = ImageTk.PhotoImage(image, master=self)
                self.canvas.delete('all')
                self.canvas.create_image(self.canvas.winfo_width() / 2, self.canvas.winfo_height() / 2, image=self._image)
                self._last_sequence = frame.sequence
            except Exception as exc:
                self.camera_status.set(f'Image display failed: {exc}')
        for joint in self.table.get_children():
            value = frame.targets.get(joint) if fresh and frame.targets is not None else None
            self.table.item(joint, values=(JOINT_LABELS.get(joint, joint), f'{value:.1f}°' if value is not None else '—',
                                          self._mapping_rows.get(joint, 'Disconnected')))
        if not fresh and frame is not None:
            self.camera_status.set('Stale frame / No new following commands')
        if self.follower:
            self.follow_status.set(self._action_error or self.follower.snapshot())
        self._after = self.after(50, self.refresh)

    def close(self):
        self._closed = True
        if self._after:
            self.after_cancel(self._after)
        self.release_hand()
        self.tracker.stop()

    def _backend_label(self):
        if self.tracker.settings.get('source') == 'upstream':
            return 'Right hand / URDF retargeting / 16 finger joints / Wrist excluded'
        return 'Local geometry / 10 flexion joints'
