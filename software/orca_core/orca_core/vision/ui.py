"""Embedded camera and teleoperation page for the desktop launcher."""
from ..utils.ui_language import tr, display_var
import tkinter as tk
from tkinter import ttk
import webbrowser

from ..utils.timing import monotonic
from ..utils.tk_theme import FONT, ACCENT
from .tracking import load_settings
from .upstream import create_tracker
from .legacy_follow import LegacyFollowWorker, build_mappings
from .collision import readiness as collision_readiness
from .follow_diagnostics_ui import CalibrationCheck, JointDiagnostics


class VisionPage(ttk.Frame):
    def __init__(self, parent, settings_path, hand_provider, px, tracker=None, manual_callback=None,
                 return_callback=None, return_stop=None, review_callback=None):
        super().__init__(parent)
        self.settings_path = settings_path
        self.hand_provider = hand_provider
        self.px = px
        self.tracker = tracker if tracker is not None else create_tracker(load_settings(settings_path), settings_path)
        self.follower = None
        self.return_callback, self.return_stop = return_callback, return_stop
        self.review_callback = review_callback
        self._return_pending = self._return_active = False
        self.fault_status = tk.StringVar(self, '')
        self._after = None
        self._closed = False
        self._image = None
        self._preview_size = None
        self._last_sequence = None
        self._camera_error = None
        self._camera_view = None
        self._camera_view_opened = False
        self._action_error = None
        self._mapping_next_refresh = 0
        self._mapping_ready = False
        self._auto_requested = False
        self._has_followed = False
        self._auto_ready_since = None
        self._page_enabled = False
        self._shown_once = False
        self._follow_fault = None
        self.arming_status = tk.StringVar(self, '')
        self.camera_status = tk.StringVar(self, 'Opening camera...')
        self.follow_status = tk.StringVar(self, 'View only / No motor commands')
        p = px
        self.notebook = ttk.Notebook(self)
        self.notebook.pack(fill='both', expand=True)
        self.follow_tab = ttk.Frame(self.notebook)
        self.notebook.add(self.follow_tab, text=tr('Hand tracking'))
        controls = ttk.Frame(self.follow_tab, style='Card.TFrame', padding=p(8))
        controls.pack(fill='x', pady=(0, p(6)))
        self._camera_controls = controls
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
        ttk.Label(self.follow_tab, textvariable=self.arming_status, wraplength=p(680)).pack(anchor='w', pady=(0, p(3)))
        self.live_status = tk.StringVar(self)
        ttk.Label(self.follow_tab, textvariable=self.live_status, style='Muted.TLabel', wraplength=p(680)).pack(
            anchor='w', pady=(0, p(3)))
        self.mapping_status = tk.StringVar(self, 'Connect the hand to load marked endpoints.')
        ttk.Label(self.follow_tab, textvariable=display_var(self.mapping_status), wraplength=p(680)).pack(anchor='w', pady=(0, p(5)))
        media = ttk.Frame(self.follow_tab)
        media.pack(fill='both', expand=True)
        media.columnconfigure(0, weight=3, minsize=p(250))
        media.rowconfigure(0, weight=1)
        show_model = self.tracker.settings.get('show_retarget_preview') is True
        self.canvas = tk.Canvas(media, width=p(340), height=p(280), background='#14243b', highlightthickness=0)
        self.canvas.grid(row=0, column=0, sticky='nsew', padx=(0, p(8) if show_model else 0))
        self.canvas.bind('<Configure>', self._empty_camera)
        self.retarget_preview = None
        if show_model:
            from .retarget_preview import BACKGROUND, RetargetPreview

            media.columnconfigure(1, weight=2, minsize=p(285))
            model_panel = ttk.Frame(media)
            model_panel.grid(row=0, column=1, sticky='nsew')
            ttk.Label(model_panel, text='ORCA 重定向预览', style='CardTitle.TLabel').pack(anchor='w', pady=(0, p(4)))
            self.model_canvas = tk.Canvas(model_panel, width=p(340), height=p(250), background=BACKGROUND, highlightthickness=0)
            self.model_canvas.pack(fill='both', expand=True)
            self.retarget_preview = RetargetPreview(self.model_canvas, self.settings_path)
        actions = ttk.Frame(self.follow_tab)
        actions.pack(fill='x', before=media, pady=(0, p(6)))
        self.fault_label = ttk.Label(self.follow_tab, textvariable=self.fault_status, foreground='#b42318',
                                     wraplength=p(680))
        self.arm_button = ttk.Button(actions, text=tr('Enable following'), command=self.toggle_follow, style='Primary.TButton')
        self.arm_button.pack(side='left')
        self.return_button = ttk.Button(actions, text='一键返回默认姿态', command=self.return_default_pose)
        self.return_button.pack(side='left', padx=p(4))
        self.diagnostic_button = ttk.Button(actions, text='关节诊断', command=self.toggle_diagnostics)
        self.diagnostic_button.pack(side='left', padx=p(4))
        ttk.Button(actions, text=tr('Reload settings'), command=self.reload, style='Launch.TButton').pack(side='right')
        self.joint_diagnostics = JointDiagnostics(self.follow_tab, p)
        from .demonstration_ui import DemonstrationPage
        self.demonstration_page = DemonstrationPage(self.notebook, self, manual_callback)
        self.notebook.add(self.demonstration_page, text='示范标定')
        self.calibration_check = CalibrationCheck(
            self.notebook, p, self.record_calibration_target if review_callback is not None else None)
        self.notebook.add(self.calibration_check, text='标定检查')
        self.notebook.bind('<<NotebookTabChanged>>', self._tab_changed)
        self._escape_binding = self.winfo_toplevel().bind(
            '<Escape>', lambda event: self.stop_follow() if self.winfo_ismapped() else None, add='+')
        self.refresh()

    def _tab_changed(self, event=None):
        self.demonstration_page.cancel()
        self._mapping_next_refresh = 0
        if self.notebook.select() != str(self.follow_tab):
            self._suspend_follow()
        elif self._page_enabled:
            self.on_show()

    def toggle_diagnostics(self):
        if self.joint_diagnostics.winfo_manager():
            self.joint_diagnostics.pack_forget()
            self.diagnostic_button.configure(text='关节诊断')
        else:
            self.joint_diagnostics.pack(fill='x', before=self.canvas.master, pady=(0, self.px(6)))
            self.diagnostic_button.configure(text='收起诊断')

    def record_calibration_target(self, motor, destination):
        if (self.notebook.select() != str(self.calibration_check)
                or (self.follower is not None and self.follower.engaged) or self.demonstration_page.reading):
            raise ValueError('请先停止跟随和采集，再读取舵机位置。')
        self.review_callback(motor, destination)
        self._mapping_next_refresh = 0

    def _empty_camera(self, event=None):
        if self._image is not None:
            return
        self.canvas.delete('placeholder')
        x, y = self.canvas.winfo_width() / 2, self.canvas.winfo_height() / 2
        self.canvas.create_text(x, y, text=tr('CAMERA VIEW'), fill='#dce8f2',
                                font=(FONT, 16, 'bold'), tags='placeholder')

    def start_camera(self):
        self._page_enabled = True
        self._camera_error = None
        try:
            self.tracker.start(0, 'Right')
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
            self._action_error = '虚拟手 3D 打开失败：' + tr(view.error)
            self.follow_status.set(self._action_error)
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
        self._shown_once = True

    def arm(self):
        if self._return_pending or self._return_active:
            return
        self._page_enabled = True
        self._follow_fault = None
        self._auto_requested = True
        self._has_followed = False
        self._auto_ready_since = None
        self._action_error = None
        if self.follower is not None:
            self.follower.fault = None
        self.follow_status.set('跟随已开启。手离开画面时会暂停运动，重新识别后继续。结束时请手动关闭跟随。')

    def toggle_follow(self):
        if self._auto_requested or self._return_pending or self._return_active:
            self.stop_follow()
        else:
            self.arm()

    def _start_follow(self):
        self._action_error = None
        try:
            if self.notebook.select() != str(self.follow_tab) or self.demonstration_page.reading:
                raise ValueError('请先结束示范采集并返回跟随页')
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
        self._has_followed = False
        self._follow_fault = None
        self._auto_ready_since = None
        self._action_error = None
        if self.follower:
            self.follower.stop()

    def return_default_pose(self):
        if self._return_pending or self._return_active:
            return
        self.stop_follow()
        if self.return_callback is None:
            self._action_error = '当前窗口未接入姿态返回控制器'
            return
        self._return_pending = True
        self._action_error = '正在停止跟随，停止完成后返回默认姿态…'

    def _return_tick(self):
        if self._return_pending:
            if self.follower:
                phase, _ = self.follower.control_snapshot()
                if self.follower.engaged or phase in ('starting', 'stopping'):
                    return
            try:
                self._return_pending = False
                self.return_callback()
                self._return_active = True
                self._action_error = '正在返回默认姿态…'
            except Exception as exc:
                self._action_error = '返回默认姿态失败：' + str(exc)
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
            self._action_error = f"""因故障暂停跟随（{fault}）。排查完毕后，请把开关关掉再重新打开。"""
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
            return '等你的右手入镜，请把整只右手放到镜头前。'
        if frame.confidence < self.tracker.settings['min_confidence'] or frame.targets is None:
            if 'Calibrating hand scale' in frame.message:
                return '首次手型校准中，请保持整只手可见。'
            return '当前画面未识别到可用的单手目标，请保持整只手清晰可见。'
        return ''

    def pause(self):
        self._close_camera_view()
        if self._return_pending or self._return_active:
            self.stop_follow()
        self._page_enabled = False
        self.demonstration_page.pause()
        self._camera_error = None
        self._suspend_follow()
        if hasattr(self.tracker, 'suspend'):
            self.tracker.suspend()
        else:
            self.tracker.stop()
        self._image = None
        self._preview_size = None
        self._last_sequence = None
        self.canvas.delete('all')
        self._empty_camera()

    def release_hand(self, *, device_removed=False):
        self.pause()
        if self.follower:
            try:
                self.follower.close()
            except Exception as exc:
                self._follow_fault = self._follow_fault or str(exc)
                # A removed cable cannot acknowledge torque release. Retire the
                # worker only once its thread has actually stopped; the desk
                # will close the old serial client before creating another.
                if not device_removed or self.follower._thread.is_alive():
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
            self.follow_status.set('Settings reloaded / View only')
            self.start_camera()
        except Exception as exc:
            self._action_error = str(exc)
            self.follow_status.set(str(exc))

    def refresh_mappings(self):
        # The control worker checks mapping changes itself. Rebuilding learned
        # models on the UI thread can stall rendering and its safety heartbeat.
        if self.follower is not None and self.follower.engaged:
            return
        if monotonic() < self._mapping_next_refresh:
            return
        self._mapping_next_refresh = monotonic() + 0.5
        self._mapping_ready = False
        state, _, hand = self.hand_provider()
        checking = self.notebook.select() == str(self.calibration_check)
        if state != 'connected' or hand is None:
            self.mapping_status.set('Connect the hand to load marked endpoints.')
            if checking and not self.calibration_check.reading:
                self.calibration_check.clear()
            return
        try:
            result = build_mappings(hand, self.tracker.settings, self.settings_path)
            _, mappings, skipped = result
            self._mapping_ready = bool(mappings)
            collision_readiness(self.settings_path)
            self.mapping_status.set(f'{len(mappings)} 个关节可用 · {len(skipped)} 个暂不参与')
            if checking:
                self.calibration_check.show_records(hand, self.tracker.settings, self.settings_path, result)
        except Exception as exc:
            self._mapping_ready = False
            self.mapping_status.set(str(exc))
            if checking:
                self.calibration_check.show_error(hand, self.tracker.settings, self.settings_path, str(exc))

    def refresh(self):
        if self._closed:
            return
        if self.follower:
            self.follower.heartbeat()
        state, message, _ = self.hand_provider()
        self.calibration_check.tick(state, message, not (self.follower and self.follower.engaged)
                                    and not self.demonstration_page.reading)
        self.refresh_mappings()
        frame, status = self.tracker.snapshot()
        self.demonstration_page.tick(frame)
        self.start_button.configure(state='disabled' if self.tracker.running else 'normal')
        fresh = frame is not None and 0 <= monotonic() - frame.timestamp <= self.tracker.settings['frame_timeout_s']
        self._refresh_camera_view(frame, fresh)
        if self.retarget_preview is not None and self.notebook.select() == str(self.follow_tab):
            targets = frame.targets if fresh and frame.confidence >= self.tracker.settings['min_confidence'] else None
            self.retarget_preview.refresh(targets, frame.sequence if fresh else None)
        reason = self._arming_reason(frame, monotonic())
        self._auto_tick(frame, monotonic())
        self._return_tick()
        self.return_button.configure(state='disabled' if self._return_pending or self._return_active else 'normal')
        phase, feedback = (self.follower.control_snapshot() if self.follower is not None
                           and hasattr(self.follower, 'control_snapshot') else ('idle', {}))
        watching = self._auto_requested or self._return_pending or self._return_active
        stop_message = self.follower.snapshot() if self.follower is not None and not watching else ''
        fault = self._follow_fault or (getattr(self.follower, 'fault', None) if self._auto_requested else None)
        if isinstance(stop_message, str) and 'Legacy stop not confirmed' in stop_message:
            fault = stop_message
        if fault:
            from .recovery import explain_fault
            hand = self.hand_provider()[2]
            self.fault_status.set(explain_fault(fault, getattr(getattr(hand, 'config', None), 'joint_to_motor_map', {})))
        else:
            self.fault_status.set(self._action_error or self._camera_error or '')
        if self.fault_status.get() and not self.fault_label.winfo_manager():
            self.fault_label.pack(fill='x', before=self.canvas.master, pady=(0, self.px(5)))
        elif not self.fault_status.get():
            self.fault_label.pack_forget()
        title = ('正在停止…' if phase == 'stopping' else '故障暂停 · 点击关闭' if fault and watching else
                 '停止跟随' if watching else '开启实时跟随')
        self.arm_button.configure(text=title, state='disabled' if phase == 'stopping' else 'normal')
        if fault:
            self.arming_status.set('跟随因故障暂停：' + str(fault))
        elif phase == 'running':
            driving = sum(bool(row['moving']) for row in feedback.values())
            self.arming_status.set(f'实时跟随中 · {driving} 个舵机正在移动')
        elif phase == 'starting':
            self.arming_status.set('正在启动控制器并读取当前位置。')
        elif phase == 'paused':
            self.arming_status.set('识别短暂中断，运动已暂停；新目标到来后直接恢复。')
        elif phase == 'stopping':
            self.arming_status.set('正在停止并释放扭矩。')
        elif isinstance(stop_message, str) and stop_message.startswith('Following stopped / Torque released'):
            self.arming_status.set('已停止跟随，扭矩已释放')
        else:
            self.arming_status.set(self._action_error or
                (('自动跟随已开启：' if self._auto_requested else '') + (reason or '已就绪，可以开启实时跟随。')))
        if self._return_pending or self._return_active:
            mode = '返回默认姿态'
        elif phase == 'running':
            self._has_followed = True
            mode = '实时发送'
        elif fault or phase == 'stopping' or (self._auto_requested and self._has_followed):
            mode = '跟随暂停'
        elif self._auto_requested:
            mode = '等待有效目标'
        else:
            mode = '仅预览'
        if fresh:
            processing = '' if frame.processing_ms is None else f' · 画面处理 {frame.processing_ms:.0f} ms'
            mode += processing + f' · 画面年龄 {(monotonic() - frame.timestamp) * 1000:.0f} ms'
        if phase == 'running' and self.follower is not None:
            mode += f' · 控制循环 {getattr(self.follower, "loop_ms", 0):.0f} ms'
        self.live_status.set(mode)
        if self.joint_diagnostics.winfo_manager():
            self.joint_diagnostics.show(frame if fresh else None, feedback if phase == 'running' else {})
        self.camera_status.set(self._camera_error or (status + (f' · 识别置信度 {frame.confidence:.0%}' if fresh else '')))
        size = (max(1, self.canvas.winfo_width()), max(1, self.canvas.winfo_height()))
        if frame is not None and frame.rgb is not None and (frame.sequence != self._last_sequence or size != self._preview_size):
            try:
                from PIL import Image, ImageTk
                image = Image.fromarray(frame.rgb)
                scale = min(size[0] / image.width, size[1] / image.height)
                image = image.resize(tuple(max(1, round(n * scale)) for n in image.size), Image.Resampling.BILINEAR)
                self._image = ImageTk.PhotoImage(image, master=self)
                self.canvas.delete('all')
                self.canvas.create_image(self.canvas.winfo_width() / 2, self.canvas.winfo_height() / 2, image=self._image)
                self._last_sequence = frame.sequence
                self._preview_size = size
            except Exception as exc:
                self._camera_error = f'Image display failed: {exc}'
                self.camera_status.set(self._camera_error)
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
        if self.retarget_preview is not None:
            self.retarget_preview.close()
        self.release_hand()
        self.tracker.stop()
