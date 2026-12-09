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
        self.capture_kind = tk.StringVar(self, '通用示范')
        self.sample_slot = None
        self.axis_status = tk.StringVar(self)
        self.status = tk.StringVar(self, '先做一个稳定手势，采集 3 秒视觉角度；采集不会驱动电机。')
        self.mode_enabled = tk.BooleanVar(self)
        self.mode_status = tk.StringVar(self)
        p = owner.px
        self.columnconfigure(0, weight=1)
        self.rowconfigure(5, weight=1)
        header = ttk.Frame(self)
        header.grid(row=0, column=0, sticky='ew', pady=p(6))
        ttk.Label(header, text='示范标定', style='CardTitle.TLabel').pack(side='left')
        self.mode_switch = ttk.Checkbutton(
            header, text='使用示范映射', variable=self.mode_enabled,
            command=lambda: self.set_mode(self.mode_enabled.get()),
        )
        self.mode_switch.pack(side='left', padx=p(16))
        ttk.Label(self, text='第一步录人手 → 第二步摆机械手 → 第三步读取并保存。',
                  wraplength=p(760)).grid(row=1, column=0, sticky='w')
        form = ttk.Frame(self)
        form.grid(row=2, column=0, sticky='ew', pady=p(8))
        ttk.Label(form, text='采集用途').pack(side='left')
        self.kind_box = ttk.Combobox(form, textvariable=self.capture_kind, state='readonly', width=15,
                                    values=('通用示范', *VISUAL_CAPTURE_LABELS.values()))
        self.kind_box.pack(side='left', padx=p(6))
        self.name_entry = ttk.Entry(form, textvariable=self.name, width=16)
        self.name_entry.pack(side='left', padx=(0, p(6)))
        self.kind_box.bind('<<ComboboxSelected>>', self.choose_capture_kind)
        self.capture_button = ttk.Button(form, text='采集视觉角度（3 秒）', command=self.capture)
        self.capture_button.pack(side='left')
        self.cancel_button = ttk.Button(form, text='取消采集', command=self.cancel)
        self.cancel_button.pack(side='left', padx=p(6))
        actions = ttk.Frame(self)
        actions.grid(row=3, column=0, sticky='ew')
        self.manual_button = ttk.Button(actions, text='调整机械手', command=self.adjust)
        self.manual_button.pack(side='left')
        self.read_button = ttk.Button(actions, text='读取当前舵机位置', command=self.read)
        self.read_button.pack(side='left', padx=p(6))
        self.save_button = ttk.Button(actions, text='保存这组示范', command=self.save)
        self.save_button.pack(side='left')
        ttk.Label(self, textvariable=self.status, wraplength=p(760)).grid(row=4, column=0, sticky='ew', pady=p(8))
        tables = ttk.Frame(self)
        tables.grid(row=5, column=0, sticky='nsew')
        camera = ttk.Frame(tables, width=p(210))
        camera.pack(side='right', fill='y', padx=(p(8), 0))
        self.live_preview = ttk.Label(camera, text='摄像头预览', anchor='center')
        self.live_preview.pack(fill='x')
        ttk.Label(camera, textvariable=display_var(owner.camera_status), wraplength=p(210)).pack(fill='x', pady=p(6))
        self.preview = ttk.Treeview(tables, columns=('joint', 'angle', 'spread', 'drift', 'position'), show='headings', height=6)
        for key, title, width in [('joint', '关节', 160), ('angle', '视觉中位数', 100),
                                   ('spread', '波动 P95−P5', 100), ('drift', '分段变化', 80), ('position', '电机位置', 95)]:
            self.preview.heading(key, text=title)
            self.preview.column(key, width=p(width), minwidth=p(65), anchor='center')
        preview_scroll = ttk.Scrollbar(tables, command=self.preview.yview)
        self.preview.configure(yscrollcommand=preview_scroll.set)
        preview_scroll.pack(side='right', fill='y')
        self.preview.pack(side='left', fill='both', expand=True)
        saved = ttk.Frame(self)
        saved.grid(row=6, column=0, sticky='ew', pady=p(8))
        self.records = ttk.Treeview(saved, columns=('name', 'count'), show='headings', height=2, selectmode='browse')
        self.records.heading('name', text='已保存的姿态')
        self.records.heading('count', text='记录关节数')
        self.records.column('count', width=p(90))
        self.records.pack(side='left', fill='x', expand=True)
        self.records.bind('<<TreeviewSelect>>', self.show_record)
        saved_scroll = ttk.Scrollbar(saved, command=self.records.yview)
        self.records.configure(yscrollcommand=saved_scroll.set)
        saved_scroll.pack(side='left', fill='y')
        self.delete_button = ttk.Button(saved, text='删除所选示范', command=self.delete)
        self.delete_button.pack(side='right', padx=p(6))
        ttk.Label(self, textvariable=self.mode_status, wraplength=p(760)).grid(row=7, column=0, sticky='w', pady=p(6))
        ttk.Label(self, textvariable=self.axis_status, wraplength=p(760)).grid(row=8, column=0, sticky='w')
        self.refresh_records()

    def idle_hand(self):
        if self.owner.follower and self.owner.follower.engaged:
            raise ValueError('正在停止跟随或释放力矩，请稍后重试')
        state, _, hand = self.owner.hand_provider()
        if state != 'connected' or hand is None:
            raise ValueError('请先连接机械手')
        return hand

    def check_draft(self):
        hand = self.idle_hand()
        if self.sample is None or hand is not self.sample_hand:
            raise ValueError('请先采集视觉姿态；重新连接机械手后需要重新采集')
        if (context(hand, self.owner.tracker.settings, self.owner.settings_path) != self.profile_context
                or ready_signatures(hand, self.capture_settings(), self.owner.settings_path) != self.signatures):
            raise ValueError('限位、关节或视觉配置已改变，请重新采集')
        return hand

    def capture_settings(self):
        settings = self.owner.tracker.settings
        if self.sample_slot in THUMB_SPREAD_LABELS:
            if 'thumb_abd' not in settings['joint_mapping']:
                raise ValueError('当前视觉后端缺少拇指侧摆角度。')
            return dict(settings, joint_mapping={'thumb_abd': settings['joint_mapping']['thumb_abd']})
        return settings

    def choose_capture_kind(self, event=None):
        choice = self.capture_kind.get()
        self.name_entry.configure(state='normal')
        self.name.set('' if choice == '通用示范' else choice)
        if choice != '通用示范':
            self.name_entry.configure(state='readonly')
        self.sample = self.positions = None
        self.preview.delete(*self.preview.get_children())
        self.status.set('先录好人手画面，再把机械手摆成对应的样子，最后读取并保存。')

    def capture(self):
        try:
            hand = self.idle_hand()
            if self.reading:
                raise ValueError('正在读取位置，请等待完成')
            self.sample_slot = next((slot for slot, label in VISUAL_CAPTURE_LABELS.items()
                                     if label == self.capture_kind.get()), None)
            settings = self.capture_settings()
            signatures = ready_signatures(hand, settings, self.owner.settings_path)
            if not signatures:
                raise ValueError('没有限位及方向已确认的手指关节，请先完成限位标定')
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
            self.status.set('正在采集，请保持右手稳定…')
        except Exception as exc:
            self.status.set(str(exc))

    def cancel(self):
        if self.sampler is not None:
            self.sampler = None
            self.status.set('已取消视觉采集')

    def pause(self):
        self.cancel()
        self.generation += 1
        self.reading = False
        self.positions = None
        self._image = None
        self._image_sequence = None
        self.live_preview.configure(image='', text='摄像头预览')
        if self.sample is not None:
            self.status.set('人手的视觉角度已保留。把机械手摆成对应的样子，再回来读取并保存。')

    def adjust(self):
        try:
            self.check_draft()
            if self.manual_callback is None:
                raise ValueError('请通过左侧「02 关节与姿态」调整机械手，再返回此页')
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
            self.status.set('正在读取实际位置，请保持机械手静止…')
        except Exception as exc:
            self.status.set(str(exc))

    def save(self):
        try:
            self.check_draft()
            if self.positions is None or self.reading:
                raise ValueError('请先读取当前舵机位置')
            record = make_record(self.name.get(), self.sample, self.positions, self.signatures, self.profile_context)
            if self.sample_slot is None:
                data = load_store(self.owner.settings_path)
                if any(p.get('context') != self.profile_context for p in data['poses']):
                    raise ValueError('已有示范属于不同配置，请先删除旧示范')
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
                    raise ValueError('没有同时采到视觉角度和舵机位置的关节')
                save_sample(self.owner.settings_path, self.sample_slot, record)
            self.status.set(f'已保存「{record["name"]}」。请采集下一个姿态；保存不会驱动机械手。')
            self.sample = self.positions = None
            self.refresh_records()
        except Exception as exc:
            self.status.set(str(exc))

    def delete(self):
        try:
            if self.owner.follower and self.owner.follower.engaged:
                raise ValueError('请先停止跟随')
            selected = self.records.selection()
            if not selected:
                return
            data = load_store(self.owner.settings_path)
            data['poses'] = [pose for pose in data['poses'] if pose['id'] != selected[0]]
            # Keep enabled mode: insufficient data must not fall back to old mapping.
            save_store(self.owner.settings_path, data)
            self.refresh_records()
            self.status.set('已删除所选示范；请检查剩余记录的映射状态')
        except Exception as exc:
            self.status.set(str(exc))

    def set_mode(self, enabled):
        try:
            if self.owner.follower and self.owner.follower.engaged:
                raise ValueError('请先停止跟随')
            if self.reading or self.sampler is not None:
                raise ValueError('请先完成采集或读取')
            data = load_store(self.owner.settings_path)
            if enabled:
                data['method'] = 'pose_learning_v2'
                hand = self.idle_hand()
                from .collision import readiness
                if readiness(self.owner.settings_path) is not None:
                    raise ValueError('示范角度不是实测物理角度，暂不能与防碰撞角度映射同时使用')
                maps, skipped = build_demo_mappings(hand, self.owner.tracker.settings,
                    self.owner.settings_path, LegacyLimits(hand, self.owner.settings_path), data)
                if not maps:
                    raise ValueError('尚无可用映射：' + '；'.join(sorted(set(skipped.values()))))
                self.status.set(f"""已学习 {len(data['poses'])} 组示范：{len(maps)} 个关节可用，{len(skipped)} 个暂不参与。请回跟随页确认后开启。""")
            else:
                self.status.set('已恢复原限位比例映射；示范记录仍保留')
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
            mode = f'示范映射 · {len(data["poses"])} 组'
            self.mode_status.set(mode if data['enabled'] else '原限位比例映射')
            samples = load_samples(self.owner.settings_path)
            self.axis_status.set(f'分轴采集 {len(samples.keys() & CAPTURE_LABELS.keys())}/{len(CAPTURE_LABELS)}'
                                 f' · 拇指侧摆 {len(samples.keys() & THUMB_SPREAD_LABELS.keys())}/2')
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
                self.live_preview.configure(image='', text='预览不可用，请查看摄像头状态')
        if self.sampler is not None:
            try:
                if self.owner.hand_provider()[2] is not self.sample_hand:
                    raise ValueError('连接已改变，请重新采集')
                result = self.sampler.add(frame, monotonic())
                if result is None:
                    left = max(0, self.sampler.duration - (monotonic() - self.sampler.started))
                    self.status.set(f'保持右手稳定：剩余 {left:.1f} 秒，已采集 {len(self.sampler.frames)} 帧')
                else:
                    self.sample, self.sampler = result, None
                    self.preview_sample(result)
                    self.status.set(f'已采集 {result["frames"]} 帧并取中位数。现在手动调整机械手，再读取位置。')
                    if result.get('noisy_joints'):
                        self.status.set(self.status.get() + '有些角度波动较大，详情见表格。你可以继续配对保存，也可以重录一次。')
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
                self.status.set('实际位置已读取，超限目标自动截到允许边界（实际位置 → 保存目标）。填写名称后即可保存。')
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
