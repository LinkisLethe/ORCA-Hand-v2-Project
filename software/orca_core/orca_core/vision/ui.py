"""Embedded camera and teleoperation page for the desktop launcher."""
from ..utils.ui_language import tr, display_var
import tkinter as tk
from tkinter import ttk
import webbrowser

from ..utils.timing import monotonic
from ..utils.tk_theme import FONT, ACCENT
from ..joint_jog import JOINT_LABELS
from .tracking import load_settings
from .upstream import create_tracker
from .legacy_follow import LegacyFollowWorker, build_mappings
from .collision import readiness as collision_readiness


class VisionPage(ttk.Frame):
    def __init__(self, parent, settings_path, hand_provider, px, tracker=None, manual_callback=None,
                 return_callback=None, return_stop=None):
        super().__init__(parent)
        self.settings_path = settings_path
        self.hand_provider = hand_provider
        self.px = px
        self.tracker = tracker if tracker is not None else create_tracker(load_settings(settings_path), settings_path)
        self.follower = None
        self.return_callback, self.return_stop = return_callback, return_stop
        self._return_pending = self._return_active = False
        self.fault_status = tk.StringVar(self, '')
        self._after = None
        self._closed = False
        self._image = None
        self._image_size = None
        self._last_sequence = None
        self._camera_error = None
        self._camera_view = None
        self._camera_view_opened = False
        self._action_error = None
        self._mapping_next_refresh = 0
        self._mapping_ready = False
        self._mapping_rows = {}
        self._auto_requested = False
        self._auto_ready_since = None
        self._page_enabled = False
        self._shown_once = False
        self._follow_fault = None
        self.camera_index = tk.StringVar(self, '0')
        self.side = tk.StringVar(self, 'Right hand')
        self.confirmed = tk.BooleanVar(self, False)
        self.confirmation_text = tk.StringVar(self, '① 确认跟随设置')
        self.arming_status = tk.StringVar(self, '')
        self.camera_status = tk.StringVar(self, 'Opening camera...')
        self.gesture_status = tk.StringVar(self, '手势（预训练模型）：等待右手')
        self.follow_status = tk.StringVar(self, 'View only / No motor commands')
        p = px
        self.notebook = ttk.Notebook(self)
        self.notebook.pack(fill='both', expand=True)
        self.follow_tab = ttk.Frame(self.notebook)
        self.notebook.add(self.follow_tab, text=tr('Hand tracking'))
        controls = ttk.Frame(self.follow_tab, style='Card.TFrame', padding=p(12))
        controls.pack(fill='x', pady=(0, p(12)))
        self._camera_controls = controls
        ttk.Label(controls, text=tr('CAMERA'), style='CardTitle.TLabel').pack(side='left')
        self.camera_input = ttk.Spinbox(controls, from_=0, to=20, textvariable=self.camera_index, width=3)
        self.camera_input.pack(side='left', padx=(p(6), p(12)))
        self.side_input = ttk.Label(controls, text='单手跟随（掌心 / 手背）', style='Card.TLabel')
        self.side_input.pack(side='left', padx=(0, p(12)))
        self.start_button = ttk.Button(controls, text=tr('Retry camera'), command=self.start_camera, style='Primary.TButton')
        self.start_button.pack(side='left')
        ttk.Button(controls, text=tr('Stop camera'), command=self.pause, style='Launch.TButton').pack(side='left', padx=p(8))
        self.camera_view_button = ttk.Button(controls, text='打开虚拟手 3D', command=self.toggle_camera_view,
                                             style='Launch.TButton')
        self.camera_view_button.pack(side='left')
        self.camera_view_link = ttk.Button(self.follow_tab, style='Launch.TButton',
                                           command=self._open_camera_view_browser)
        # Keep stop/fault reasons above the expanding camera area, visible even
        # when the bottom of the page is clipped on smaller screens.
        ttk.Label(self.follow_tab, textvariable=self.arming_status, wraplength=p(760)).pack(anchor='w', pady=p(6))
        media = ttk.Frame(self.follow_tab)
        media.pack(fill='both', expand=True)
        media.columnconfigure(0, weight=3)
        media.columnconfigure(1, weight=2)
        media.rowconfigure(0, weight=1)
        self.canvas = tk.Canvas(media, width=p(380), height=p(220), background='#14243b', highlightthickness=0)
        self.canvas.grid(row=0, column=0, sticky='nsew', padx=(0, p(12)))
        self.canvas.bind('<Configure>', self._empty_camera)
        table_frame = ttk.Frame(media)
        table_frame.grid(row=0, column=1, sticky='nsew')
        self.table = ttk.Treeview(table_frame, columns=('joint', 'angle', 'motor'), show='headings', height=5, style='Launch.Treeview')
        self.table.heading('joint', text=tr('Joint'), anchor='center')
        self.table.heading('angle', text='骨架角度', anchor='center')
        self.table.heading('motor', text='电机 / 实测 → 目标', anchor='center')
        self.table.column('joint', width=p(190), minwidth=p(140), anchor='center')
        self.table.column('angle', width=p(65), minwidth=p(55), anchor='center')
        self.table.column('motor', width=p(200), minwidth=p(120), anchor='w')
        scroll = ttk.Scrollbar(table_frame, command=self.table.yview)
        self.table.configure(yscrollcommand=scroll.set)
        scroll.pack(side='right', fill='y')
        self.table.pack(fill='both', expand=True)
        for joint in self.tracker.settings['joint_mapping']:
            self.table.insert('', 'end', iid=joint, values=tr((JOINT_LABELS.get(joint, joint), '—')))
        ttk.Label(self.follow_tab, textvariable=display_var(self.camera_status), wraplength=p(760)).pack(anchor='w', pady=(p(12), p(6)))
        ttk.Label(self.follow_tab, textvariable=self.gesture_status, wraplength=p(760)).pack(anchor='w')
        self.backend_status = tk.StringVar(self, self._backend_label())
        ttk.Label(self.follow_tab, textvariable=display_var(self.backend_status), wraplength=p(760)).pack(anchor='w')
        self.mapping_status = tk.StringVar(self, 'Connect the hand to load marked endpoints.')
        ttk.Label(self.follow_tab, textvariable=display_var(self.mapping_status), wraplength=p(760)).pack(anchor='w')
        confirmation = ttk.Frame(self.follow_tab)
        confirmation.pack(fill='x', pady=(p(12), p(8)))
        self.confirm_button = ttk.Button(confirmation, textvariable=self.confirmation_text,
                                        command=self._toggle_confirmation, style='Primary.TButton')
        self.confirm_button.pack(side='left')
        ttk.Label(confirmation, text='仅控制已就绪关节，沿用已标记方向和限位。',
                  wraplength=p(460)).pack(side='left', padx=p(12))
        actions = ttk.Frame(self.follow_tab)
        actions.pack(fill='x', before=media)
        ttk.Label(self.follow_tab, textvariable=self.fault_status, foreground='#b42318',
                  wraplength=p(760)).pack(fill='x', before=actions)
        self.arm_button = ttk.Button(actions, text=tr('Enable following'), command=self.arm, style='Primary.TButton')
        self.arm_button.pack(side='left')
        ttk.Button(actions, text=tr('Stop / Release torque'), command=self.stop_follow, style='Danger.TButton').pack(side='left', padx=p(8))
        self.return_button = ttk.Button(actions, text='一键返回自然张开', command=self.return_natural_open)
        self.return_button.pack(side='left', padx=p(4))
        ttk.Button(actions, text=tr('Reload settings'), command=self.reload, style='Launch.TButton').pack(side='right')
        ttk.Label(self.follow_tab, textvariable=display_var(self.follow_status), wraplength=p(760), foreground=ACCENT).pack(anchor='w', pady=(p(10), 0))
        from .demonstration_ui import DemonstrationPage
        self.demonstration_page = DemonstrationPage(self.notebook, self, manual_callback)
        self.notebook.add(self.demonstration_page, text='示范标定')
        self.notebook.bind('<<NotebookTabChanged>>', self._tab_changed)
        self._escape_binding = self.winfo_toplevel().bind(
            '<Escape>', lambda event: self.stop_follow() if self.winfo_ismapped() else None, add='+')
        self.refresh()

    def _tab_changed(self, event=None):
        self.demonstration_page.cancel()
        if self.notebook.select() != str(self.follow_tab):
            self._suspend_follow()
        elif self._page_enabled:
            self.on_show()

    def _empty_camera(self, event=None):
        if self._image is not None:
            return
        self.canvas.delete('placeholder')
        x, y = self.canvas.winfo_width() / 2, self.canvas.winfo_height() / 2
        self.canvas.create_text(x, y - self.px(14), text=tr('CAMERA VIEW'), fill='#dce8f2',
                                font=(FONT, 16, 'bold'), tags='placeholder')
        self.canvas.create_text(x, y + self.px(16), text=tr('Camera opens automatically on this page'),
                                fill='#92a8bf', font=(FONT, 10), tags='placeholder')

    def start_camera(self):
        self._page_enabled = True
        self._camera_error = None
        try:
            self.tracker.start(int(self.camera_index.get()), 'Right')
        except Exception as exc:
            self._camera_error = str(exc)

    def toggle_camera_view(self):
        if self._camera_view is not None:
            self._close_camera_view()
            return
        from ..live_view import CameraHandView
        if not self.tracker.running:
            self.start_camera()
        self._camera_view = CameraHandView(self.settings_path)
        self.camera_view_button.configure(text='关闭虚拟手 3D')

    def _close_camera_view(self):
        if self._camera_view is not None:
            self._camera_view.close()
            self._camera_view = None
            self._camera_view_opened = False
            self.camera_view_button.configure(text='打开虚拟手 3D')
            self.camera_view_link.pack_forget()

    def _open_camera_view_browser(self):
        if self._camera_view is not None and self._camera_view.url:
            try:
                webbrowser.open(self._camera_view.url)
            except OSError:
                pass

    def _refresh_camera_view(self, frame, fresh):
        view = self._camera_view
        if view is None:
            return
        if view.error:
            self.follow_status.set('虚拟手 3D 打开失败：' + tr(view.error))
            self._close_camera_view()
            return
        if view.url and not self._camera_view_opened:
            self._camera_view_opened = True
            self.camera_view_link.configure(text='在浏览器打开  ' + view.url)
            self.camera_view_link.pack(after=self._camera_controls, anchor='w')
            self._open_camera_view_browser()
        view.targets = (frame.targets if fresh and frame.confidence >= self.tracker.settings['min_confidence'] else None)

    def on_show(self):
        self._page_enabled = True
        if not self.tracker.running:
            self.start_camera()
        # auto_follow is an initial preference, never a reason to override a
        # subsequent manual stop when returning from another tab/page.
        if not self._shown_once and self.tracker.settings.get('auto_follow', False):
            self._auto_requested = True
            self.confirmed.set(True)
        self._shown_once = True

    def arm(self):
        if self._return_pending or self._return_active:
            return
        self._page_enabled = True
        self._follow_fault = None
        self._auto_requested = True
        self.confirmed.set(True)
        self._auto_ready_since = None
        self._action_error = None
        if self.follower is not None:
            self.follower.fault = None
        self.follow_status.set('跟随开关已打开；丢手时暂停运动，重新识别后继续，开关由你手动关闭。')

    def _start_follow(self):
        self._action_error = None
        try:
            if self.notebook.select() != str(self.follow_tab) or self.demonstration_page.reading:
                raise ValueError('请先结束示范采集并返回跟随页')
            if not self.confirmed.get():
                raise ValueError('请先点击上方「① 确认跟随设置」按钮')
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
        self._return_pending = False
        if self._return_active and self.return_stop:
            self.return_stop()
        self._auto_requested = False
        self._follow_fault = None
        self._auto_ready_since = None
        self._action_error = None
        if self.follower:
            self.follower.stop()
        self.confirmed.set(False)

    def return_natural_open(self):
        if self._return_pending or self._return_active:
            return
        self.stop_follow()
        if self.return_callback is None:
            self._action_error = '当前窗口未接入姿态返回控制器'
            return
        self._return_pending = True
        self._action_error = '正在停止跟随，停止完成后返回自然张开…'

    def _return_tick(self):
        if self._return_pending:
            if self.follower:
                phase, _ = self.follower.control_snapshot()
                if self.follower.engaged or phase in ('starting', 'stopping'):
                    return
            try:
                self._return_pending = False
                self.return_callback(self.settings_path)
                self._return_active = True
                self._action_error = '正在返回自然张开…'
            except Exception as exc:
                self._action_error = '返回自然张开失败：' + str(exc)
        if self._return_active:
            state, message, _ = self.hand_provider()
            self._action_error = message
            if state != 'recovering':
                self._return_active = False

    def _suspend_follow(self):
        self._auto_ready_since = None
        if self.follower:
            self.follower.stop()

    def _auto_tick(self, frame, now):
        if not self._auto_requested or not self._page_enabled:
            return
        fault = self._follow_fault or getattr(self.follower, 'fault', None)
        if fault:
            self._follow_fault = fault
            self._action_error = f'跟随开关保持开启，故障暂停：{fault}；处理后手动关闭再开启重试。'
            self.follow_status.set(self._action_error)
            return
        if self._arming_reason(frame, now):
            self._auto_ready_since = None
            return
        if self._auto_ready_since is None:
            self._auto_ready_since = now
        # A short run of fresh detections avoids repeated starts on single-frame
        # reacquisition. Only the operator cancels the persistent follow intent.
        if now - self._auto_ready_since >= .15:
            self._start_follow()
            self._auto_ready_since = None

    def _confirmation_changed(self):
        self._action_error = None
        if not self.confirmed.get():
            self.stop_follow()
        else:
            self.follow_status.set('跟随设置已确认；点击「开启跟随」后才会运动。')

    def _toggle_confirmation(self):
        self.confirmed.set(not self.confirmed.get())
        self._confirmation_changed()
        self.confirmation_text.set('✓ 已确认（点击取消）' if self.confirmed.get() else '① 确认跟随设置')

    def _arming_reason(self, frame, now):
        if self.follower is not None and self.follower.engaged:
            return '跟随正在启动、运行或停止中。'
        if self.notebook.select() != str(self.follow_tab) or self.demonstration_page.reading:
            return '请结束示范读取并返回「手势跟随」页。'
        state, _, hand = self.hand_provider()
        if state != 'connected' or hand is None:
            return '请先在「设备连接」页连接机械手。'
        if not self._mapping_ready:
            return '暂无可用映射，请查看上方关节状态说明。'
        if frame is None or not 0 <= now - frame.timestamp <= self.tracker.settings['frame_timeout_s']:
            return '等待新鲜的右手画面，请将右手完整放入摄像头。'
        if frame.confidence < self.tracker.settings['min_confidence'] or frame.targets is None:
            return '尚无有效右手目标角度，请保持右手可见并等待模型就绪。'
        if not self.confirmed.get():
            return '请先点击「① 确认跟随设置」，然后点击「开启跟随」。'
        return ''

    def pause(self):
        self._close_camera_view()
        if self._return_pending or self._return_active:
            self.stop_follow()
        self._page_enabled = False
        self.demonstration_page.pause()
        self.gesture_status.set('手势（预训练模型）：等待右手')
        self.canvas.delete('gesture')
        self._camera_error = None
        self._suspend_follow()
        if hasattr(self.tracker, 'suspend'):
            self.tracker.suspend()
        else:
            self.tracker.stop()
        self._image = None
        self._image_size = None
        self._last_sequence = None
        self.canvas.delete('all')
        self._empty_camera()

    def release_hand(self):
        self.pause()
        if self.follower:
            try:
                self.follower.close()
            except Exception as exc:
                self._follow_fault = self._follow_fault or str(exc)
                raise
            finally:
                # A fault can arrive between the last UI refresh and teardown.
                # Preserve it before dropping the worker so page/reload cannot
                # silently resume a hardware fault.
                self._follow_fault = self._follow_fault or getattr(self.follower, 'fault', None)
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
                self.table.insert('', 'end', iid=joint, values=tr((JOINT_LABELS.get(joint, joint), '—')))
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
            from .demonstration import load_store
            demos = load_store(self.settings_path)
            if demos['enabled']:
                label = (f'示范学习（{len(demos["poses"])} 组）'
                         if demos.get('method') in ('pose_learning_v1', 'pose_learning_v2') else '示范标定映射')
                self.mapping_status.set(f'{label}：{len(mappings)} 个关节可用 / {len(skipped)} 个暂不参与；骨架连续驱动、示范修正，保留限位余量。')
                if self.tracker.settings.get('thumb_root_hold') is not None:
                    self.mapping_status.set(self.mapping_status.get() + ' 拇指根部仅沿已选两组姿态的配对路径变化。')
                gains = self.tracker.settings.get('thumb_follow_response', {})
                if gains:
                    self.mapping_status.set(self.mapping_status.get() +
                        f' 拇指屈伸响应：近端×{gains.get("thumb_mcp", 1):g}，末端×{gains.get("thumb_dip", 1):g}。')
            else:
                self.mapping_status.set(f'{len(mappings)} joints ready / {len(skipped)} excluded. '
                    'Model angle range maps to marked travel; legacy 35-count margins remain active. Wrist is manual only.')
            if self.tracker.settings.get('finger_pose_follow') is not None:
                self.mapping_status.set(self.mapping_status.get() +
                    ' 四指屈伸按各自骨架独立跟随，以已保存的张开/握拳位置为参考。')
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
        self.demonstration_page.tick(frame)
        self.start_button.configure(state='disabled' if self.tracker.running else 'normal')
        self.camera_input.configure(state='disabled' if self.tracker.running else 'normal')
        fresh = frame is not None and 0 <= monotonic() - frame.timestamp <= self.tracker.settings['frame_timeout_s']
        self._refresh_camera_view(frame, fresh)
        reason = self._arming_reason(frame, monotonic())
        self._auto_tick(frame, monotonic())
        self._return_tick()
        self.return_button.configure(state='disabled' if self._return_pending or self._return_active else 'normal')
        fault = self._follow_fault or (getattr(self.follower, 'fault', None) if self._auto_requested else None)
        if fault:
            from .recovery import explain_fault
            hand = self.hand_provider()[2]
            self.fault_status.set(explain_fault(fault, getattr(getattr(hand, 'config', None), 'joint_to_motor_map', {})))
        else:
            self.fault_status.set(self._action_error or '')
        phase, feedback = (self.follower.control_snapshot() if self.follower is not None
                           and hasattr(self.follower, 'control_snapshot') else ('idle', {}))
        title = {'running': '实时跟随中', 'starting': '正在启动', 'stopping': '正在停止',
                 'fault': '故障暂停，请查看原因'}.get(
            phase, '等待手部，自动跟随' if self._auto_requested else '开启实时跟随')
        if self._auto_requested and self._follow_fault and phase not in ('starting', 'stopping'):
            title = '故障暂停，请查看原因'
        elif not self._auto_requested and phase == 'fault':
            title = '开启实时跟随'
        self.arm_button.configure(text=title, state='disabled' if self._auto_requested or self._return_pending or self._return_active or phase in
                                  ('starting', 'stopping', 'running') else 'normal')
        if phase == 'running':
            driving = sum(bool(row['moving']) for row in feedback.values())
            self.arming_status.set(f'实时跟随运行中：{driving} 个电机正在下发运动指令；右表显示实测位置 → 目标位置。')
        elif phase == 'starting':
            self.arming_status.set('正在启动控制器并读取当前位置。')
        elif phase == 'stopping':
            self.arming_status.set('正在停止并释放扭矩。')
        else:
            self.arming_status.set(self._action_error or
                (('自动跟随已开启：' if self._auto_requested else '') + (reason or '已就绪，可以开启实时跟随。')))
        self.confirmation_text.set('✓ 已确认（点击取消）' if self.confirmed.get() else '① 确认跟随设置')
        self.camera_status.set(self._camera_error or (status + (f' · 识别置信度 {frame.confidence:.0%}' if fresh else '')))
        if frame is not None and frame.rgb is not None and frame.sequence != self._last_sequence:
            try:
                from PIL import Image, ImageTk
                image = Image.fromarray(frame.rgb)
                image.thumbnail((max(1, self.canvas.winfo_width()), max(1, self.canvas.winfo_height())))
                self._image = ImageTk.PhotoImage(image, master=self)
                self._image_size = image.size
                self.canvas.delete('all')
                self.canvas.create_image(self.canvas.winfo_width() / 2, self.canvas.winfo_height() / 2, image=self._image)
                self._last_sequence = frame.sequence
            except Exception as exc:
                self.camera_status.set(f'Image display failed: {exc}')
        from .pretrained_gestures import LABELS, validated_gesture
        visible_hand = (fresh and frame.confidence >= self.tracker.settings['min_confidence']
                        and getattr(frame, 'world_landmarks', None) is not None)
        gesture, score = (validated_gesture(getattr(frame, 'gesture', None), getattr(frame, 'gesture_score', 0))
                          if visible_hand else (None, 0.0))
        label = LABELS[gesture] if gesture else ('未识别' if visible_hand else '等待右手')
        caption = label + (f' {score:.0%}' if gesture else '')
        self.gesture_status.set('手势（预训练模型）：' + caption)
        if visible_hand and self._image_size is not None:
            from .gesture_ui import draw_gesture
            from .gestures import GestureMatch
            draw_gesture(self.canvas, frame, GestureMatch(caption, score, 'pretrained'), self._image_size)
        else:
            self.canvas.delete('gesture')
        for joint in self.table.get_children():
            value = frame.targets.get(joint) if fresh and frame.targets is not None else None
            motor_text = self._mapping_rows.get(joint, 'Disconnected')
            row = feedback.get(joint)
            if row is not None:
                state = ('等待拇指让位' if row.get('held_for_thumb') else
                         '等待换向停稳' if row.get('reversal_wait') else
                         '限位' if row['limit_direction'] else '驱动中' if row['moving'] else '已到目标')
                if row.get('fixed_root'):
                    state += '（根部路径约束）'
                motor_text = f'{motor_text.split(" / ")[0]} / {row["position_counts"]} → {row["target_counts"]} · {state}'
            self.table.item(joint, values=tr((JOINT_LABELS.get(joint, joint), f'{value:.1f}°' if value is not None else '—',
                                          motor_text)))
        if not fresh and frame is not None:
            self.camera_status.set('Stale frame / No new following commands')
        if self.follower:
            self.follow_status.set(self._action_error or self.follower.snapshot())
        self._after = self.after(50, self.refresh)

    def close(self):
        self._closed = True
        self.winfo_toplevel().unbind('<Escape>', self._escape_binding)
        if self._after:
            self.after_cancel(self._after)
        self.release_hand()
        self.tracker.stop()

    def _backend_label(self):
        if self.tracker.settings.get('source') == 'upstream':
            return '画面只放一只手 / 掌心、手背均参与骨架跟踪 / 16 个手指关节 / 不含手腕'
        return 'Local geometry / 10 flexion joints'
