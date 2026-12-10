"""Demonstration capture inside the hand-tracking page."""
import queue
import threading
import tkinter as tk
from tkinter import ttk

from ..joint_jog import JOINT_LABELS
from ..legacy_control import LegacyLimits
from ..utils.timing import monotonic
from ..utils.ui_language import tr, display_var
from .axis_calibration import (CAPTURE_LABELS, SPREAD_JOINTS, THUMB_JOINTS, THUMB_SPREAD_LABELS,
                               VISUAL_CAPTURE_LABELS, load_samples, save_sample)
from .demonstration import (PoseSampler, load_store, save_store, context, ready_signatures,
                            read_pose, make_record, build_demo_mappings)
from .finger_pose import finger_angles


class DemonstrationPage(ttk.Frame):
    def __init__(self, parent, owner, manual_callback=None):
        super().__init__(parent)
        self.owner, self.manual_callback = owner, manual_callback
        self.sampler = None
        self.sample = self.positions = self.sample_hand = None
        self.signatures = self.profile_context = None
        self.reading = False
        self.generation = 0
        self.results = queue.SimpleQueue()
        self._image = None
        self._image_sequence = None
        self.name = tk.StringVar(self)
        self.capture_kind = tk.StringVar(self, 'General demonstration')
        self.sample_slot = None
        self.axis_status = tk.StringVar(self)
        self.status = tk.StringVar(self, 'Hold a steady gesture and capture visual angles for 3 seconds. Capture does not move motors.')
        self.mode_enabled = tk.BooleanVar(self)
        self.mode_status = tk.StringVar(self)
        p = owner.px
        self.columnconfigure(0, weight=1)
        self.rowconfigure(5, weight=1)
        header = ttk.Frame(self)
        header.grid(row=0, column=0, sticky='ew', pady=p(6))
        ttk.Label(header, text='Demonstration calibration', style='CardTitle.TLabel').pack(side='left')
        self.mode_switch = ttk.Checkbutton(
            header, text='Use demonstration mapping', variable=self.mode_enabled,
            command=lambda: self.set_mode(self.mode_enabled.get()),
        )
        self.mode_switch.pack(side='left', padx=p(16))
        ttk.Label(self, text='1 Record your hand > 2 Position the robot hand > 3 Read and save.',
                  wraplength=p(760)).grid(row=1, column=0, sticky='w')
        form = ttk.Frame(self)
        form.grid(row=2, column=0, sticky='ew', pady=p(8))
        form.columnconfigure(1, weight=1)
        form.columnconfigure(2, weight=1)
        ttk.Label(form, text='Capture purpose').grid(row=0, column=0, sticky='w')
        self.kind_box = ttk.Combobox(form, textvariable=self.capture_kind, state='readonly', width=24,
                                    values=('General demonstration', *VISUAL_CAPTURE_LABELS.values()))
        self.kind_box.grid(row=0, column=1, sticky='ew', padx=p(6))
        self.name_entry = ttk.Entry(form, textvariable=self.name, width=16)
        self.name_entry.grid(row=0, column=2, sticky='ew')
        self.kind_box.bind('<<ComboboxSelected>>', self.choose_capture_kind)
        self.capture_button = ttk.Button(form, text='Capture visual angles (3 s)', command=self.capture)
        self.capture_button.grid(row=1, column=0, columnspan=2, sticky='w', pady=(p(6), 0))
        self.cancel_button = ttk.Button(form, text='Cancel capture', command=self.cancel)
        self.cancel_button.grid(row=1, column=2, sticky='w', pady=(p(6), 0))
        actions = ttk.Frame(self)
        actions.grid(row=3, column=0, sticky='ew')
        self.manual_button = ttk.Button(actions, text='Adjust robot hand', command=self.adjust)
        self.manual_button.pack(side='left')
        self.read_button = ttk.Button(actions, text='Read current motor positions', command=self.read)
        self.read_button.pack(side='left', padx=p(6))
        self.save_button = ttk.Button(actions, text='Save demonstration', command=self.save)
        self.save_button.pack(side='left')
        ttk.Label(self, textvariable=self.status, wraplength=p(760)).grid(row=4, column=0, sticky='ew', pady=p(8))
        tables = ttk.Frame(self)
        tables.grid(row=5, column=0, sticky='nsew')
        camera = ttk.Frame(tables, width=p(210))
        camera.pack(side='right', fill='y', padx=(p(8), 0))
        self.live_preview = ttk.Label(camera, text='Camera preview', anchor='center')
        self.live_preview.pack(fill='x')
        ttk.Label(camera, textvariable=display_var(owner.camera_status), wraplength=p(210)).pack(fill='x', pady=p(6))
        self.preview = ttk.Treeview(tables, columns=('joint', 'angle', 'spread', 'drift', 'position'), show='headings', height=6)
        for key, title, width in [('joint', 'Joint', 140), ('angle', 'Median (deg)', 100),
                                   ('spread', 'P95-P5 (deg)', 100), ('drift', 'Change (deg)', 100), ('position', 'Position', 80)]:
            self.preview.heading(key, text=title)
            self.preview.column(key, width=p(width), minwidth=p(65), anchor='center')
        preview_scroll = ttk.Scrollbar(tables, command=self.preview.yview)
        self.preview.configure(yscrollcommand=preview_scroll.set)
        preview_scroll.pack(side='right', fill='y')
        self.preview.pack(side='left', fill='both', expand=True)
        saved = ttk.Frame(self)
        saved.grid(row=6, column=0, sticky='ew', pady=p(8))
        self.records = ttk.Treeview(saved, columns=('name', 'count'), show='headings', height=2, selectmode='browse')
        self.records.heading('name', text='Saved poses')
        self.records.heading('count', text='Recorded joints')
        self.records.column('count', width=p(90))
        self.records.pack(side='left', fill='x', expand=True)
        self.records.bind('<<TreeviewSelect>>', self.show_record)
        saved_scroll = ttk.Scrollbar(saved, command=self.records.yview)
        self.records.configure(yscrollcommand=saved_scroll.set)
        saved_scroll.pack(side='left', fill='y')
        self.delete_button = ttk.Button(saved, text='Delete selected demonstration', command=self.delete)
        self.delete_button.pack(side='right', padx=p(6))
        ttk.Label(self, textvariable=self.mode_status, wraplength=p(760)).grid(row=7, column=0, sticky='w', pady=p(6))
        ttk.Label(self, textvariable=self.axis_status, wraplength=p(760)).grid(row=8, column=0, sticky='w')
        self.refresh_records()

    def idle_hand(self):
        if self.owner.follower and self.owner.follower.engaged:
            raise ValueError('Following is stopping or releasing torque. Try again shortly')
        state, _, hand = self.owner.hand_provider()
        if state != 'connected' or hand is None:
            raise ValueError('Connect the hand first')
        return hand

    def check_draft(self):
        hand = self.idle_hand()
        if self.sample is None or hand is not self.sample_hand:
            raise ValueError('Capture the visual pose first; capture again after reconnecting the hand')
        if (context(hand, self.owner.tracker.settings, self.owner.settings_path) != self.profile_context
                or ready_signatures(hand, self.capture_settings(), self.owner.settings_path) != self.signatures):
            raise ValueError('Limits, joints, or visual configuration changed. Capture again')
        return hand

    def capture_settings(self):
        settings = self.owner.tracker.settings
        if self.sample_slot in THUMB_SPREAD_LABELS:
            if 'thumb_abd' not in settings['joint_mapping']:
                raise ValueError('The current vision backend does not provide thumb spread angles.')
            return dict(settings, joint_mapping={'thumb_abd': settings['joint_mapping']['thumb_abd']})
        return settings

    def choose_capture_kind(self, event=None):
        choice = self.capture_kind.get()
        self.name_entry.configure(state='normal')
        self.name.set('' if choice == 'General demonstration' else choice)
        if choice != 'General demonstration':
            self.name_entry.configure(state='readonly')
        self.sample = self.positions = None
        self.preview.delete(*self.preview.get_children())
        self.status.set('Record your hand first, position the robot to match, then read and save.')

    def capture(self):
        try:
            hand = self.idle_hand()
            if self.reading:
                raise ValueError('Reading positions. Wait for completion')
            self.sample_slot = next((slot for slot, label in VISUAL_CAPTURE_LABELS.items()
                                     if label == self.capture_kind.get()), None)
            settings = self.capture_settings()
            signatures = ready_signatures(hand, settings, self.owner.settings_path)
            if not signatures:
                raise ValueError('No finger joints have confirmed limits and directions. Complete limit calibration first')
            self.profile_context = context(hand, self.owner.tracker.settings, self.owner.settings_path)
            self.signatures, self.sample_hand = signatures, hand
            self.sample = self.positions = None
            measure = None
            if self.sample_slot in ('flex_open', 'flex_closed'):
                measure = lambda frame: finger_angles(frame.world_landmarks)
            elif self.sample_slot in ('spread_open', 'spread_closed'):
                measure = lambda frame: {j: frame.targets[j] for j in SPREAD_JOINTS if j in frame.targets}
            self.preview.delete(*self.preview.get_children())
            self.sampler = PoseSampler(settings, monotonic(), measure)
            self.status.set('Capturing; keep your right hand steady...')
        except Exception as exc:
            self.status.set(str(exc))

    def cancel(self):
        if self.sampler is not None:
            self.sampler = None
            self.status.set('Visual capture cancelled')

    def pause(self):
        self.cancel()
        self.generation += 1
        self.reading = False
        self.positions = None
        self._image = None
        self._image_sequence = None
        self.live_preview.configure(image='', text='Camera preview')
        if self.sample is not None:
            self.status.set('Visual angles retained. Position the robot to match, then return to read and save.')

    def adjust(self):
        try:
            self.check_draft()
            if self.manual_callback is None:
                raise ValueError('Adjust the robot in 02 Joints and poses, then return here')
            self.manual_callback()
        except Exception as exc:
            self.status.set(str(exc))

    def read(self):
        try:
            hand = self.check_draft()
            if self.reading or self.sampler is not None:
                return
            self.positions = None
            self.reading = True
            generation = self.generation
            settings, path, signatures = self.capture_settings(), self.owner.settings_path, self.signatures
            def work():
                try:
                    result = read_pose(hand, settings, path, signatures)
                    self.results.put((generation, result, None))
                except Exception as exc:
                    self.results.put((generation, None, str(exc)))
            threading.Thread(target=work, daemon=True, name='orca-demo-read').start()
            self.status.set('Reading actual positions; keep the robot hand still...')
        except Exception as exc:
            self.status.set(str(exc))

    def save(self):
        try:
            self.check_draft()
            if self.positions is None or self.reading:
                raise ValueError('Read current motor positions first')
            record = make_record(self.name.get(), self.sample, self.positions, self.signatures, self.profile_context)
            if self.sample_slot is None:
                data = load_store(self.owner.settings_path)
                if any(p.get('context') != self.profile_context for p in data['poses']):
                    raise ValueError('Existing demonstrations use a different configuration. Delete them first')
                data['poses'].append(record)
                save_store(self.owner.settings_path, data)
                self.name.set('')
            else:
                if self.sample_slot in CAPTURE_LABELS:
                    record['replay_thumb'] = {joint: row for joint, row in record['joints'].items()
                                              if joint in THUMB_JOINTS}
                if self.sample_slot in ('flex_open', 'flex_closed'):
                    record['replay_spread'] = {joint: row for joint, row in record['joints'].items()
                                               if joint in SPREAD_JOINTS}
                record['joints'] = {joint: row for joint, row in record['joints'].items()
                                    if joint in record['visual']['angles']}
                if not record['joints']:
                    raise ValueError('No joints have both visual angles and motor positions')
                save_sample(self.owner.settings_path, self.sample_slot, record)
            self.status.set(f'Saved: {record["name"]}. Capture the next pose; saving does not move the robot.')
            self.sample = self.positions = None
            self.refresh_records()
        except Exception as exc:
            self.status.set(str(exc))

    def delete(self):
        try:
            if self.owner.follower and self.owner.follower.engaged:
                raise ValueError('Stop following first')
            selected = self.records.selection()
            if not selected:
                return
            data = load_store(self.owner.settings_path)
            data['poses'] = [pose for pose in data['poses'] if pose['id'] != selected[0]]
            # Keep enabled mode: insufficient data must not fall back to old mapping.
            save_store(self.owner.settings_path, data)
            self.refresh_records()
            self.status.set('Selected demonstration deleted. Check mappings for the remaining records')
        except Exception as exc:
            self.status.set(str(exc))

    def set_mode(self, enabled):
        try:
            if self.owner.follower and self.owner.follower.engaged:
                raise ValueError('Stop following first')
            if self.reading or self.sampler is not None:
                raise ValueError('Finish capturing or reading first')
            data = load_store(self.owner.settings_path)
            if enabled:
                data['method'] = 'pose_learning_v2'
                hand = self.idle_hand()
                from .collision import readiness
                if readiness(self.owner.settings_path) is not None:
                    raise ValueError('Demonstration angles are not measured physical angles and cannot be combined with collision angle mappings')
                maps, skipped = build_demo_mappings(hand, self.owner.tracker.settings,
                    self.owner.settings_path, LegacyLimits(hand, self.owner.settings_path), data)
                if not maps:
                    raise ValueError('No usable mappings: ' + '; '.join(sorted(set(skipped.values()))))
                self.status.set(f"""Learned from {len(data['poses'])} demonstrations: {len(maps)} joints available, {len(skipped)} excluded. Review on the following page before enabling.""")
            else:
                self.status.set('Original limit-proportion mapping restored; demonstration records retained')
            data['enabled'] = enabled
            save_store(self.owner.settings_path, data)
            self.refresh_records()
        except Exception as exc:
            self.mode_enabled.set(not enabled)
            self.status.set(str(exc))

    def refresh_records(self):
        self.owner._mapping_next_refresh = 0
        try:
            data = load_store(self.owner.settings_path)
            self.mode_enabled.set(data['enabled'])
            self.records.delete(*self.records.get_children())
            for pose in data['poses']:
                self.records.insert('', 'end', iid=pose['id'], values=(pose['name'], len(pose['joints'])))
            mode = f'Demonstration mapping / {len(data["poses"])} records'
            self.mode_status.set(mode if data['enabled'] else 'Original limit-proportion mapping')
            samples = load_samples(self.owner.settings_path)
            self.axis_status.set(f'Axis capture {len(samples.keys() & CAPTURE_LABELS.keys())}/{len(CAPTURE_LABELS)}'
                                 f' / Thumb spread {len(samples.keys() & THUMB_SPREAD_LABELS.keys())}/2')
        except Exception as exc:
            self.mode_status.set(str(exc))

    def preview_sample(self, sample, positions=None):
        self.preview.delete(*self.preview.get_children())
        for joint, angle in sample['angles'].items():
            drift = sample.get('drifts', {}).get(joint)
            position = (positions or {}).get(joint, '—')
            if type(position) is int and self.signatures and joint in self.signatures:
                sig = self.signatures[joint]
                target = LegacyLimits.clamp_position(position, (sig['start'], sig['span']))
                if target != position:
                    position = f'{position} → {target}'
            self.preview.insert('', 'end', values=(tr(JOINT_LABELS.get(joint, joint)), f'{angle:.1f}°',
                                f'{sample["spreads"][joint]:.1f}°',
                                f'{drift:.1f}°' if drift is not None else '—', position))

    def show_record(self, event=None):
        if self.sample is not None or self.sampler is not None:
            return
        try:
            selected = self.records.selection()
            if not selected:
                return
            pose = next(p for p in load_store(self.owner.settings_path)['poses'] if p['id'] == selected[0])
            self.preview_sample(pose['visual'], {j: row['position'] for j, row in pose['joints'].items()})
        except Exception as exc:
            self.status.set(str(exc))

    def tick(self, frame):
        if (self.owner.notebook.select() == str(self) and frame is not None and frame.rgb is not None
                and frame.sequence != self._image_sequence):
            try:
                from PIL import Image, ImageTk
                image = Image.fromarray(frame.rgb)
                image.thumbnail((self.owner.px(210), self.owner.px(160)))
                self._image = ImageTk.PhotoImage(image, master=self)
                self.live_preview.configure(image=self._image, text='')
                self._image_sequence = frame.sequence
            except Exception:
                self.live_preview.configure(image='', text='Preview unavailable. Check camera status')
        if self.sampler is not None:
            try:
                if self.owner.hand_provider()[2] is not self.sample_hand:
                    raise ValueError('Connection changed. Capture again')
                result = self.sampler.add(frame, monotonic())
                if result is None:
                    left = max(0, self.sampler.duration - (monotonic() - self.sampler.started))
                    self.status.set(f'Keep your right hand steady: {left:.1f} seconds remaining; captured {len(self.sampler.frames)} frames')
                else:
                    self.sample, self.sampler = result, None
                    self.preview_sample(result)
                    self.status.set(f'Captured {result["frames"]} frames and calculated medians. Adjust the robot hand, then read positions.')
                    if result.get('noisy_joints'):
                        self.status.set(self.status.get() + 'Some angles varied substantially; see the table. You can save the pairing or capture again.')
            except Exception as exc:
                self.sampler = None
                self.status.set(str(exc))
        while not self.results.empty():
            generation, positions, error = self.results.get_nowait()
            if generation != self.generation:
                continue
            self.reading = False
            try:
                self.check_draft()
                if error:
                    raise ValueError(error)
                self.positions = positions
                self.preview_sample(self.sample, positions)
                self.status.set('Positions read. Out-of-range targets were clamped to the allowed limits (actual position > saved target). Enter a name to save.')
            except Exception as exc:
                self.positions = None
                self.status.set(str(exc))
        busy = self.reading or self.sampler is not None or bool(self.owner.follower and self.owner.follower.engaged)
        self.kind_box.configure(state='disabled' if busy else 'readonly')
        for button in (self.capture_button, self.delete_button, self.mode_switch):
            button.configure(state='disabled' if busy else 'normal')
        for button in (self.manual_button, self.read_button):
            button.configure(state='normal' if self.sample is not None and not busy else 'disabled')
        self.save_button.configure(state='normal' if self.positions is not None and not busy else 'disabled')
        self.cancel_button.configure(state='normal' if self.sampler is not None else 'disabled')
