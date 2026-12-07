"""Embedded camera and teleoperation page for the desktop launcher."""
import tkinter as tk
from tkinter import ttk

from ..utils.timing import monotonic
from .tracking import load_settings
from .upstream import create_tracker
from .follow import FollowWorker


class VisionPage(ttk.Frame):
    def __init__(self, parent, settings_path, hand_provider, px):
        super().__init__(parent)
        self.settings_path = settings_path
        self.hand_provider = hand_provider
        self.px = px
        self.tracker = create_tracker(load_settings(settings_path), settings_path)
        self.follower = None
        self._after = None
        self._closed = False
        self._image = None
        self._last_sequence = None
        self._camera_error = None
        self._action_error = None
        self.camera_index = tk.StringVar(self, '0')
        self.side = tk.StringVar(self, '右手')
        self.confirmed = tk.BooleanVar(self, False)
        self.camera_status = tk.StringVar(self, '点击“启动识别”运行独立的 orca_teleop 环境。')
        self.follow_status = tk.StringVar(self, '仅预览 · 不发送电机指令')
        p = px
        controls = ttk.Frame(self)
        controls.pack(fill='x', pady=(0, p(12)))
        ttk.Label(controls, text='摄像头').pack(side='left')
        self.camera_input = ttk.Spinbox(controls, from_=0, to=20, textvariable=self.camera_index, width=3)
        self.camera_input.pack(side='left', padx=(p(6), p(12)))
        self.side_input = ttk.Label(controls, text='右手', width=5)
        self.side_input.pack(side='left', padx=(0, p(12)))
        self.start_button = ttk.Button(controls, text='启动识别', command=self.start_camera, style='Launch.TButton')
        self.start_button.pack(side='left')
        ttk.Button(controls, text='停止识别', command=self.pause, style='Launch.TButton').pack(side='left', padx=p(8))
        media = ttk.Frame(self)
        media.pack(fill='both', expand=True)
        media.columnconfigure(0, weight=3)
        media.columnconfigure(1, weight=2)
        media.rowconfigure(0, weight=1)
        self.canvas = tk.Canvas(media, width=p(380), height=p(260), background='#14243b', highlightthickness=0)
        self.canvas.grid(row=0, column=0, sticky='nsew', padx=(0, p(12)))
        self.table = ttk.Treeview(media, columns=('joint', 'angle'), show='headings', height=10, style='Launch.Treeview')
        self.table.heading('joint', text='映射关节')
        self.table.heading('angle', text='目标角度')
        self.table.column('joint', width=p(135), minwidth=p(100))
        self.table.column('angle', width=p(90), minwidth=p(70))
        self.table.grid(row=0, column=1, sticky='nsew')
        for joint in self.tracker.settings['joint_mapping']:
            self.table.insert('', 'end', iid=joint, values=(joint, '—'))
        ttk.Label(self, textvariable=self.camera_status, wraplength=p(760)).pack(anchor='w', pady=(p(12), p(6)))
        self.backend_status = tk.StringVar(self, self._backend_label())
        ttk.Label(self, textvariable=self.backend_status, wraplength=p(760)).pack(anchor='w')
        ttk.Checkbutton(self, text='已核对实机标定、映射方向及保护配置，允许使能跟随电机',
                        variable=self.confirmed, command=self._confirmation_changed).pack(anchor='w', pady=(p(12), p(8)))
        actions = ttk.Frame(self)
        actions.pack(fill='x')
        self.arm_button = ttk.Button(actions, text='启用实机跟随', command=self.arm, style='Launch.TButton')
        self.arm_button.pack(side='left')
        ttk.Button(actions, text='停止跟随 / 撤销扭矩', command=self.stop_follow, style='Launch.TButton').pack(side='left', padx=p(8))
        ttk.Button(actions, text='重载配置', command=self.reload, style='Launch.TButton').pack(side='right')
        ttk.Label(self, textvariable=self.follow_status, wraplength=p(760), foreground='#235ce7').pack(anchor='w', pady=(p(10), 0))
        self.refresh()

    def start_camera(self):
        self._camera_error = None
        try:
            self.tracker.start(int(self.camera_index.get()), 'Right')
        except Exception as exc:
            self._camera_error = str(exc)

    def arm(self):
        self._action_error = None
        try:
            if not self.confirmed.get():
                raise ValueError('请先核对实机配置并勾选允许使能')
            state, _, hand = self.hand_provider()
            if state != 'connected' or hand is None:
                raise ValueError('请先在“启动与连接”页连接机械手')
            if self.follower is None:
                self.follower = FollowWorker(self.tracker, self.tracker.settings, ui_timeout_s=0.35)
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
        self.tracker.stop()
        self._image = None
        self._last_sequence = None
        self.canvas.delete('all')

    def release_hand(self):
        self.pause()
        if self.follower:
            self.follower.close()
            self.follower = None
        self.follow_status.set('仅预览 · 不发送电机指令')

    def reload(self):
        try:
            self.release_hand()
            if self.tracker.running:
                raise ValueError('摄像头仍在关闭中，请稍后重试')
            self.tracker = create_tracker(load_settings(self.settings_path), self.settings_path)
            self.backend_status.set(self._backend_label())
            self.table.delete(*self.table.get_children())
            for joint in self.tracker.settings['joint_mapping']:
                self.table.insert('', 'end', iid=joint, values=(joint, '—'))
            self.follow_status.set('配置已重载，请重新开启摄像头')
        except Exception as exc:
            self.follow_status.set(str(exc))

    def refresh(self):
        if self._closed:
            return
        if self.follower:
            self.follower.heartbeat()
        frame, status = self.tracker.snapshot()
        self.start_button.configure(state='disabled' if self.tracker.running else 'normal')
        self.camera_input.configure(state='disabled' if self.tracker.running else 'normal')
        fresh = frame is not None and 0 <= monotonic() - frame.timestamp <= self.tracker.settings['frame_timeout_s']
        busy = self.follower is not None and self.follower.engaged
        self.arm_button.configure(state='normal' if fresh and frame.targets is not None and not busy else 'disabled')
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
                self.camera_status.set(f'画面显示失败：{exc}')
        for joint in self.table.get_children():
            value = frame.targets.get(joint) if fresh and frame.targets is not None else None
            self.table.item(joint, values=(joint, f'{value:.1f}°' if value is not None else '—'))
        if not fresh and frame is not None:
            self.camera_status.set('画面已过期 · 不发送新的跟随指令')
        if self.follower:
            self.follow_status.set(self._action_error or self.follower.snapshot())
        self._after = self.after(50, self.refresh)

    def close(self):
        self._closed = True
        if self._after:
            self.after_cancel(self._after)
        self.release_hand()

    def _backend_label(self):
        if self.tracker.settings.get('source') == 'upstream':
            return '右手 · 独立 Conda · 官方 URDF 重定向 · 16 个手指关节，不控制手腕'
        return '本地几何映射 · 10 个屈伸关节'
