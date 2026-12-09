"""Desktop home for hardware connections and bounded startup recovery."""
from .utils.ui_language import tr, display_var
import argparse
import json
import logging
import math
import os
from pathlib import Path
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import webbrowser

from .limit_debug import LimitDebugSession
from .limit_debug_ui import LimitDebugWindow
from .motor_poses import PoseValidationError
from .utils.tk_display import display_scale, enable_high_dpi
from .utils.tk_theme import apply_theme, BG, INK, MUTED, ACCENT, FONT
from .utils.record_labels import direction_label, joint_label
from .utils.process_lifetime import RELOAD_GUI, run_gui
from .rps_motion import GamePoseTasks


DEFAULT_HAND_CONFIG = Path(__file__).resolve().parents[1] / 'configs' / 'sts3215-right' / 'config.yaml'


class ConnectionController(GamePoseTasks):
    """Own one connection and optional bounded recovery; workers never call Tk."""

    def __init__(self, factory=None, recovery_settings=None, ui_timeout=None):
        if factory is None:
            from .hand_factory import load_hand
            factory = load_hand
        self.factory = factory
        self.hand = None
        self.state = 'disconnected'
        self.message = 'No device connected'
        self._lock = threading.Lock()
        self._disconnect_thread = None
        self.recovery_settings = Path(recovery_settings) if recovery_settings else None
        self._recovery_cancel = threading.Event()
        self._disconnect_requested = False
        self._connect_thread = None
        self._ui_timeout = ui_timeout
        self._heartbeat = time.monotonic()
        self._captured_pose = None

    def heartbeat(self):
        self._heartbeat = time.monotonic()

    def snapshot(self):
        with self._lock:
            return self.state, self.message, self.hand

    def connect(self, config_path):
        with self._lock:
            if self.state not in ('disconnected', 'error'):
                return False
            self.state, self.message = 'connecting', 'Loading configuration and detecting motors...'
            self._recovery_cancel.clear()
            self._disconnect_requested = False
            self._connect_thread = threading.Thread(target=self._connect, args=(config_path,), daemon=True)
        self._connect_thread.start()
        return True

    def _connect(self, config_path):
        hand = None
        try:
            hand = self.factory(config_path=config_path or str(DEFAULT_HAND_CONFIG),
                                engage_feedback=False, engage_sensors=False)
            if hand.config.type != 'right':
                raise ValueError('This desk supports the right hand only. Select a right-hand configuration.')
            success, message = hand.connect(interactive=False)
            if not success:
                raise RuntimeError(message)
            if hand.motor_client.motor_type != 'sts3215':
                raise ValueError('Select an STS3215 hand configuration for this debug window.')
            recovery_message = None
            if self.recovery_settings is not None:
                with self._lock:
                    if self.state == 'closed':
                        return
                    self.state, self.message = 'recovering', 'Checking positions before enabling controls...'
                from .connect_recovery import recover_on_connect
                try:
                    recovery_message = recover_on_connect(hand, self.recovery_settings, self._recovery_cancel,
                        self._report_recovery, ui_alive=lambda: self._ui_timeout is None or
                        time.monotonic() - self._heartbeat <= self._ui_timeout)
                except PoseValidationError as exc:
                    recovery_message = str(exc)
            with self._lock:
                if self.state != 'closed' and not self._disconnect_requested:
                    self.hand = hand
                    self.state, self.message = 'connected', 'Connected / ' + (recovery_message or f'{len(hand.motor_client.motor_ids)} motors')
                    hand = None
        except Exception as exc:
            with self._lock:
                if self.state != 'closed':
                    self.state, self.message = 'error', str(exc)
        finally:
            if hand is not None:
                try:
                    hand.disconnect()
                except Exception:
                    pass
            with self._lock:
                if self._disconnect_requested and self.state != 'closed':
                    self.state, self.message = 'disconnected', 'Connection released'

    def _report_recovery(self, message):
        with self._lock:
            if self.state == 'recovering':
                self.message = message

    def stop_recovery(self):
        self._recovery_cancel.set()

    def take_captured_pose(self):
        with self._lock:
            result, self._captured_pose = self._captured_pose, None
            return result

    def read_pose(self, motor_ids=None):
        from .motor_poses import capture_positions
        def read(hand):
            try:
                data = capture_positions(hand, self.recovery_settings, motor_ids)
            except ValueError as exc:
                raise PoseValidationError(str(exc)) from exc
            with self._lock:
                if not self._recovery_cancel.is_set():
                    self._captured_pose = data
            return 'Positions read / Review and save the pose'
        self._begin_pose_task(read, 'Reading current positions...')

    def move_pose(self, pose_id, *, skip_unready=False):
        from .connect_recovery import recover_on_connect
        self._begin_pose_task(lambda hand: recover_on_connect(
            hand, self.recovery_settings, self._recovery_cancel, self._report_recovery,
            ui_alive=lambda: self._ui_timeout is None or time.monotonic() - self._heartbeat <= self._ui_timeout,
            pose_id=pose_id, skip_unready=skip_unready), 'Starting selected pose...')

    def move_pose_sequence(self, names, cycles, hold_s):
        from .connect_recovery import PoseTargetNotReached, recover_on_connect
        from .legacy_control import LegacyLimits
        from .motor_poses import read_poses, validate_motors

        names = tuple(names)
        if not names or type(cycles) is not int or cycles < 1 or not math.isfinite(hold_s) or hold_s < 0:
            raise ValueError('请填写姿态顺序、正整数循环次数和非负停留时间')

        def ui_alive():
            return self._ui_timeout is None or time.monotonic() - self._heartbeat <= self._ui_timeout

        def run(hand):
            try:
                poses = tuple(read_poses(hand)['poses'].values())
                limits = LegacyLimits(hand, self.recovery_settings)
                plan = []
                for name in names:
                    matches = [pose for pose in poses if pose['name'].casefold() == name.casefold()]
                    if not matches:
                        raise ValueError(f'请先保存姿态「{name}」')
                    if len(matches) != 1:
                        raise ValueError(f'姿态「{name}」有重名，请保留唯一名称')
                    pose = matches[0]
                    plan.append((pose['name'], validate_motors(hand, limits, pose['motors'], check_signature=True)))
            except ValueError as exc:
                raise PoseValidationError(str(exc)) from exc

            for cycle in range(1, cycles + 1):
                for index, pose in enumerate(plan, 1):
                    if self._recovery_cancel.is_set() or not ui_alive():
                        return '动作序列已停止，扭矩已释放'
                    progress = f'第 {cycle}/{cycles} 轮 · 第 {index}/{len(plan)} 步 · {pose[0]}'
                    self._report_recovery(progress)
                    try:
                        result = recover_on_connect(
                            hand, self.recovery_settings, self._recovery_cancel,
                            lambda message: self._report_recovery(f'{progress} / {message}'),
                            ui_alive=ui_alive, require_all=True, target_pose=pose, hold_s=hold_s)
                    except PoseTargetNotReached as exc:
                        return f'{progress}未完成。{exc}'
                    if not result.success:
                        return '动作序列已停止，扭矩已释放'
            return f'动作序列已完成，共 {cycles} 轮，扭矩已释放'

        self._begin_pose_task(run, '正在检查动作序列…')

    def return_natural_open(self, vision_path):
        from .connect_recovery import recover_on_connect
        from .vision.recovery import natural_open_target
        from .vision.tracking import load_settings
        from .vision.demonstration import store_path
        def move(hand):
            try:
                target = natural_open_target(hand, load_settings(vision_path), vision_path)
            except ValueError as exc:
                raise PoseValidationError(str(exc)) from exc
            result = recover_on_connect(hand, self.recovery_settings, self._recovery_cancel,
                self._report_recovery, ui_alive=lambda: self._ui_timeout is None or
                time.monotonic() - self._heartbeat <= self._ui_timeout,
                require_all=True, target_pose=target, source_paths=(vision_path, store_path(vision_path)))
            return ('已返回自然张开；实时跟随保持关闭。' if result.success else result.message)
        self._begin_pose_task(move, '正在返回自然张开…')

    def _begin_pose_task(self, task, message):
        with self._lock:
            if self.state != 'connected' or self.recovery_settings is None:
                raise ValueError('Connect the hand and wait for the current movement to finish')
            hand, self.hand = self.hand, None
            self._captured_pose = None
            self._recovery_cancel.clear()
            self._disconnect_requested = False
            self.state, self.message = 'recovering', message
            self._connect_thread = threading.Thread(target=self._run_pose_task, args=(hand, task), daemon=True)
        self._connect_thread.start()

    def _run_pose_task(self, hand, task):
        try:
            try:
                message = task(hand)
            except PoseValidationError as exc:
                message = str(exc)
            with self._lock:
                if self.state != 'closed' and not self._disconnect_requested:
                    self.hand, hand = hand, None
                    self.state, self.message = 'connected', message
        except Exception as exc:
            with self._lock:
                if self.state != 'closed':
                    self.state, self.message = 'error', str(exc)
        finally:
            if hand is not None:
                try:
                    hand.disconnect()
                except Exception:
                    logging.getLogger(__name__).exception('Pose task disconnect failed')
            with self._lock:
                if self._disconnect_requested and self.state != 'closed':
                    self.state, self.message = 'disconnected', 'Connection released'

    def disconnect(self):
        with self._lock:
            if self.state == 'recovering':
                self._disconnect_requested = True
                self._recovery_cancel.set()
                self.state, self.message = 'disconnecting', 'Stopping recovery and releasing connection...'
                return True
            if self.state != 'connected':
                return False
            hand, self.hand = self.hand, None
            self.state, self.message = 'disconnecting', 'Releasing connection...'
            self._disconnect_thread = threading.Thread(target=self._disconnect, args=(hand,),
                                                       daemon=True, name='orca-disconnect')
            self._disconnect_thread.start()
        return True

    def _disconnect(self, hand):
        try:
            result = hand.disconnect()
            if isinstance(result, tuple) and not result[0]:
                raise RuntimeError(result[1])
            state, message = 'disconnected', 'Connection released'
        except Exception as exc:
            state, message = 'error', f'Disconnect failed: {exc}'
        with self._lock:
            if self.state != 'closed':
                self.state, self.message = state, message

    def close(self):
        with self._lock:
            recovering = self.state == 'recovering' or self._disconnect_requested
            self.state = 'closed'
            self._recovery_cancel.set()
            hand, self.hand = self.hand, None
            disconnect_thread = self._disconnect_thread
        try:
            if hand is not None:
                result = hand.disconnect()
                if isinstance(result, tuple) and not result[0]:
                    raise RuntimeError(result[1])
        finally:
            if recovering and self._connect_thread is not None:
                self._connect_thread.join()
            # A disconnect already owns the hand outside self.hand. Wait for
            # its torque-disable/serial cleanup before the GUI process exits.
            if disconnect_thread is not None and disconnect_thread is not threading.current_thread():
                disconnect_thread.join()


def reference_session(settings_path):
    settings_path = Path(settings_path).resolve()
    settings = json.loads(settings_path.read_text(encoding='utf-8'))
    raw = json.loads((settings_path.parent / settings['limits_file']).read_text(encoding='utf-8'))
    return LimitDebugSession(settings_path, [m['id'] for m in raw['motors']])


class LauncherWindow:
    BG, INK, MUTED, BLUE = BG, INK, MUTED, ACCENT

    def __init__(self, root, settings_path, controller=None, *, preload_vision=True, auto_connect=True):
        self.root = root
        self.settings_path = Path(settings_path).resolve()
        self.controller = controller or ConnectionController(
            recovery_settings=self.settings_path.parent / 'vision_teleop.json', ui_timeout=.75)
        self.panel = None
        self.live_view = None
        self._live_browser_opened = False
        self.joint_slider_view = None
        self._joint_slider_opened = False
        self.vision_page = None
        self.game_page = None
        self._vision_tracker = None
        self._vision_preload_after = None
        self._auto_connect_after = None
        self.joint_page = None
        self.commissioning_page = None
        self.pose_page = None
        self._closed = False
        self.reload_requested = False
        self._pending_connection = False
        self._after = None
        self.session = None
        self.scale = display_scale(root)
        p = self.px
        self.pages = {}
        self.nav_buttons = {}
        self.active_page = None
        self.config_path = tk.StringVar(root)
        self.debug_enabled = tk.BooleanVar(root, value=False)
        self.status = tk.StringVar(root, value='Ready / Choose a configuration to connect')
        self.connection = tk.StringVar(root, value='Disconnected')
        self.protection = tk.StringVar(root, value='Pending calibration')
        self.summary = tk.StringVar(root, value='Loading references...')
        self.debug_status = tk.StringVar(root)
        root.title(tr('ORCA Core / Control Desk'))
        width = min(p(1180), round(root.winfo_screenwidth() * 0.95))
        height = min(p(800), round(root.winfo_screenheight() * 0.9))
        root.geometry(f'{width}x{height}')
        root.minsize(min(p(940), width), min(p(700), height))
        root.configure(bg=self.BG)
        apply_theme(root, p)
        sidebar = tk.Frame(root, bg='#122238', width=p(188))
        sidebar.pack(side='left', fill='y')
        sidebar.pack_propagate(False)
        tk.Label(sidebar, text=tr('ORCA'), fg='white', bg='#122238',
                 font=(FONT, 25, 'bold')).pack(anchor='w', padx=p(28), pady=(p(34), 0))
        tk.Label(sidebar, text=tr('CORE  /  RIGHT HAND'), fg='#94a8c2', bg='#122238',
                 font=(FONT, 8)).pack(anchor='w', padx=p(28), pady=(p(2), p(34)))
        self._nav(sidebar, 'home', '01   Connection', self.show_home)
        self._nav(sidebar, 'joints', '02   Joint control', self.show_joints)
        self._nav(sidebar, 'references', '03   Limit references', self.show_references)
        self._nav(sidebar, 'vision', '04   Hand tracking', self.show_vision)
        self._nav(sidebar, 'poses', '05   Pose settings', self.show_poses)
        self._nav(sidebar, 'game', '06   Rock Paper Scissors', self.show_game)
        sidebar_footer = tk.Frame(sidebar, bg='#122238')
        sidebar_footer.pack(side='bottom', fill='x', padx=p(18), pady=p(24))
        self.reload_button = ttk.Button(sidebar_footer, text=tr('Reload version'),
                                        style='Launch.TButton', command=self.reload_version)
        self.reload_button.pack(fill='x', pady=(0, p(12)))
        self.sidebar_status_label = tk.Label(
            sidebar_footer, textvariable=display_var(self.debug_status), fg='#f1c86e', bg='#122238',
            width=1, wraplength=p(140), anchor='nw', justify='left', font=(FONT, 9))
        self.sidebar_status_label.pack(fill='x', pady=(0, p(20)))
        self.sidebar_device_label = tk.Label(
            sidebar_footer, text=tr('STS3215\nRIGHT HAND / 17 AXES'), fg='#b7c6db', bg='#122238',
            width=1, wraplength=p(140), anchor='nw', justify='left', font=(FONT, 9))
        self.sidebar_device_label.pack(fill='x')
        for label in (self.sidebar_status_label, self.sidebar_device_label):
            label.bind('<Configure>', self._wrap_sidebar_label)
        workspace = tk.Frame(root, bg=self.BG)
        workspace.pack(side='left', fill='both', expand=True, padx=p(24), pady=p(22))
        footer = tk.Frame(workspace, bg=self.BG)
        footer.pack(side='bottom', fill='x', pady=(p(16), 0))
        tk.Label(footer, textvariable=display_var(self.status), bg=self.BG, fg=self.MUTED,
                 font=(FONT, 10), wraplength=p(760), justify='left').pack(anchor='w')
        self._label(footer, 'Connection moves to the default pose. Configure it in Pose settings. Esc stops movement.',
                    color=self.MUTED, size=9).pack(anchor='w', pady=(p(8), 0))
        self.page_host = tk.Frame(workspace, bg=self.BG)
        self.page_host.pack(fill='both', expand=True)
        body = tk.Frame(self.page_host, bg=self.BG)
        self.pages['home'] = body
        self._label(body, 'Your hand. In control.', size=22, bold=True).pack(anchor='w')
        self._label(body, 'Connect your right hand to monitor feedback and prepare for controlled motion.',
                    color=self.MUTED).pack(anchor='w', pady=(p(7), p(20)))
        stats = tk.Frame(body, bg=self.BG)
        stats.pack(fill='x', pady=(0, p(18)))
        for index, (title, variable) in enumerate((('DEVICE', self.connection), ('LIMIT STATUS', self.protection), ('REFERENCES', self.summary))):
            card = tk.Frame(stats, bg='white', padx=p(16), pady=p(12))
            card.grid(row=0, column=index, sticky='nsew', padx=(0, p(10)) if index < 2 else 0)
            stats.columnconfigure(index, weight=1, uniform='stats')
            self._label(card, title, color=self.MUTED, bg='white', size=9).pack(anchor='w')
            tk.Label(card, textvariable=display_var(variable), bg='white', fg=self.INK,
                     font=(FONT, 11, 'bold'), wraplength=p(215), justify='left').pack(anchor='w', pady=(p(6), 0))
        content = tk.Frame(body, bg='white', padx=p(24), pady=p(20))
        content.pack(fill='x')
        heading = tk.Frame(content, bg='white')
        heading.pack(fill='x')
        self._label(heading, 'Device connection', size=14, bold=True, bg='white').pack(side='left')
        self.advanced_button = ttk.Button(heading, text=tr('Advanced settings'), command=self._toggle_advanced)
        self.advanced_button.pack(side='right')
        self.config_summary = tk.StringVar(root, 'Configuration: STS3215 right hand / Automatic port')
        self.config_path.trace_add('write', self._update_config_summary)
        tk.Label(content, textvariable=display_var(self.config_summary), bg='white', fg=self.MUTED,
                 anchor='w', justify='left', wraplength=p(650), font=(FONT, 9)).pack(fill='x', pady=(p(8), p(14)))
        self.advanced_settings = tk.Frame(content, bg='white')
        self._label(self.advanced_settings, 'Hand configuration', bg='white', bold=True).pack(anchor='w', pady=(0, p(7)))
        paths = tk.Frame(self.advanced_settings, bg='white')
        paths.pack(fill='x')
        self.config_entry = ttk.Entry(paths, textvariable=self.config_path, style='Launch.TEntry',
                                      font=(FONT, 10))
        self.config_entry.pack(side='left', fill='x', expand=True, padx=(0, p(8)))
        self.browse_button = ttk.Button(paths, text=tr('Browse...'), command=self._browse, style='Launch.TButton')
        self.browse_button.pack(side='right')
        self._label(self.advanced_settings, 'Leave blank for the STS3215 right hand, or choose your own config.yaml.',
                    bg='white', color=self.MUTED, size=9).pack(anchor='w', pady=(p(6), p(12)))
        self.monitor_note = tk.Label(content, text=tr('Saved limits are checked automatically during motion. No monitoring switch is required.'),
                                     bg='white', fg=self.MUTED, anchor='w', wraplength=p(650))
        self.monitor_note.pack(anchor='w')
        actions = tk.Frame(content, bg='white')
        actions.pack(fill='x', pady=(p(18), 0))
        self.start_button = ttk.Button(actions, text=tr('Connect device  →'), style='Primary.TButton', command=self.start)
        self.start_button.pack(side='left')
        self.check_button = ttk.Button(actions, text=tr('Setup details'), style='Launch.TButton', command=self.show_readiness)
        self.check_button.pack(side='left', padx=p(8))
        self.observation_button = ttk.Button(actions, text=tr('Limit observation'), style='Launch.TButton', command=self.open_observation)
        self.observation_button.pack(side='left')
        self.live_view_button = ttk.Button(actions, text=tr('Open live 3D view'),
                                           style='Launch.TButton', command=self.toggle_live_view)
        self.live_view_button.pack(side='left', padx=p(8))
        self.disconnect_button = ttk.Button(actions, text=tr('Disconnect'), style='Launch.TButton', command=self.disconnect)
        self.disconnect_button.pack(side='right')
        preview_actions = tk.Frame(content, bg='white')
        preview_actions.pack(fill='x', pady=(p(8), 0))
        self.joint_slider_button = ttk.Button(preview_actions, text=tr('Open joint sliders'),
                                             style='Launch.TButton', command=self.toggle_joint_sliders)
        self.joint_slider_button.pack(side='left')
        self.joint_slider_link = ttk.Button(preview_actions, style='Launch.TButton',
                                           command=self._open_joint_slider_browser)
        self.recovery_stop_button = ttk.Button(content, text=tr('Stop recovery / Release torque'),
                                               style='Danger.TButton', command=self.controller.stop_recovery)
        self._recovery_escape = root.bind('<Escape>', lambda event: self.controller.stop_recovery(), add='+')
        try:
            self.session = reference_session(self.settings_path)
            self.debug_enabled.set(self.session.enabled)
        except Exception as exc:
            self.summary.set('Load failed')
            self.status.set(f'Cannot read debug settings: {exc}')
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.show_home()
        self._poll()
        if auto_connect:
            self.status.set('Starting / Connecting to the hand automatically...')
            self._auto_connect_after = root.after_idle(self._auto_connect)
        if preload_vision:
            self._vision_preload_after = root.after(300, self._preload_vision)

    def _auto_connect(self):
        self._auto_connect_after = None
        if not self._closed and self.controller.snapshot()[0] == 'disconnected':
            self.start()

    def _cancel_auto_connect(self):
        if self._auto_connect_after is not None:
            self.root.after_cancel(self._auto_connect_after)
            self._auto_connect_after = None

    def _preload_vision(self):
        self._vision_preload_after = None
        if (self._closed or self.vision_page is not None or self.game_page is not None
                or self._vision_tracker is not None):
            return
        try:
            from .vision.tracking import load_settings
            from .vision.upstream import create_tracker
            path = self.settings_path.parent / 'vision_teleop.json'
            self._vision_tracker = create_tracker(load_settings(path), path)
            if hasattr(self._vision_tracker, 'preload'):
                self._vision_tracker.preload()
        except Exception:
            logging.getLogger(__name__).exception('Vision preload failed; opening the page can retry')

    def px(self, value):
        return round(value * self.scale)

    def _update_config_summary(self, *_):
        path = self.config_path.get().strip()
        self.config_summary.set(f'Configuration: {Path(path).name}' if path else
                                'Configuration: STS3215 right hand / Automatic port')

    def _toggle_advanced(self):
        if self.advanced_settings.winfo_manager():
            self.advanced_settings.pack_forget()
            self.advanced_button.configure(text=tr('Advanced settings'))
        else:
            self.advanced_settings.pack(fill='x', before=self.monitor_note)
            self.advanced_button.configure(text=tr('Hide advanced settings'))

    def _wrap_sidebar_label(self, event):
        # Wrap to allocated space, rather than clipping a centered natural width.
        width = max(1, event.width - self.px(8))
        if int(event.widget.cget('wraplength')) != width:
            event.widget.configure(wraplength=width)

    def _label(self, parent, text, *, size=10, color=None, bg=None, bold=False):
        return tk.Label(parent, text=tr(text), bg=bg or self.BG, fg=color or self.INK,
                        justify='left', wraplength=self.px(660), anchor='w',
                        font=(FONT, size, 'bold' if bold else 'normal'))

    def _nav(self, parent, key, text, command):
        button = tk.Button(parent, text=tr(text), command=command, anchor='w', relief='flat', borderwidth=0,
                           bg='#122238', fg='#b7c6db', cursor='hand2',
                           activebackground='#24445b', activeforeground='white', padx=self.px(16), pady=self.px(12),
                           font=(FONT, 10))
        button.pack(fill='x', padx=self.px(12), pady=self.px(4))
        self.nav_buttons[key] = button

    def _show_page(self, key):
        if key != self.active_page and self.controller.snapshot()[0] == 'recovering':
            self.controller.stop_recovery()
        if key in ('joints', 'commissioning', 'poses', 'game') and self.panel is not None and not self.panel._closed:
            self.panel.close()
        if self.active_page == 'commissioning' and key != 'commissioning' and self.commissioning_page:
            self.commissioning_page.release_hand()
        if self.active_page == 'vision' and key != 'vision' and self.vision_page:
            self.vision_page.release_hand()
        if self.active_page == 'game' and key != 'game' and self.game_page:
            self.game_page.release_hand()
        if self.active_page == 'joints' and key != 'joints' and self.joint_page:
            self.joint_page.release_hand()
        if self.active_page == 'poses' and key != 'poses' and self.pose_page:
            self.pose_page.release_hand()
        if self.active_page is not None:
            self.pages[self.active_page].pack_forget()
        self.pages[key].pack(fill='both', expand=True)
        self.active_page = key
        for name, button in self.nav_buttons.items():
            button.configure(bg='#24445b' if name == key else '#122238',
                             fg='white' if name == key else '#b7c6db')

    def _new_page(self, key, title, description):
        if key in self.pages:
            self.pages[key].destroy()
        if self.active_page == key:
            self.active_page = None
        page = tk.Frame(self.page_host, bg=self.BG)
        self.pages[key] = page
        self._label(page, title, size=22, bold=True).pack(anchor='w')
        self._label(page, description, color=self.MUTED).pack(anchor='w', pady=(self.px(7), self.px(20)))
        self._show_page(key)
        return page

    def show_home(self):
        self._show_page('home')

    def show_readiness(self):
        from .legacy_control import LegacyLimits
        from .manual_control import motor_records
        state, _, hand = self.controller.snapshot()
        self._refresh_limit_status(hand)
        hand = hand or getattr(self, '_limit_config', None)
        try:
            if hand is None:
                raise ValueError('Choose a valid hand configuration')
            settings = self.settings_path.parent / 'vision_teleop.json'
            limits = LegacyLimits(hand, settings)
            rows = motor_records(hand, settings)
            content = '\n'.join(
                f'Motor {row["motor"]:02d} / {row["label"]}: '
                + ('Ready' if limits.ready(row['motor']) else 'Mark both endpoints and directions')
                for row in rows)
            content += ('\n\nLimits are checked automatically during movement. '
                        'No checkbox enables or bypasses them. '
                        'The marking page allows supervised movement to record missing endpoints. '
                        'Visual following uses only ready mapped finger joints; wrist remains manual.')
        except Exception as exc:
            content = str(exc)
        self._text_page('readiness', 'Setup details', 'Saved endpoint readiness / ' + state,
                        content, refresh=self.show_readiness)
        ttk.Button(self.pages['readiness'], text=tr('Back to connection'), command=self.show_home,
                   style='Launch.TButton').pack(anchor='w', pady=self.px(6))

    def show_joints(self):
        try:
            if self.joint_page is None:
                from .joint_jog_ui import JointJogPage
                page = self._new_page('joints', 'Joint control', 'Select joints and use the arrows. Movement directions come from your endpoint records.')
                self.joint_page = JointJogPage(page, self.settings_path.parent / 'vision_teleop.json',
                                               self.controller.snapshot, self.px,
                                               lambda: self.active_page == 'joints', self.show_readiness, self.show_commissioning)
                self.joint_page.pack(fill='both', expand=True)
            else:
                self._show_page('joints')
        except Exception as exc:
            self.status.set(f'Cannot open joint control: {exc}')

    def show_commissioning(self):
        try:
            if self.commissioning_page is None:
                from .commissioning_ui import CommissioningPage
                page = self._new_page('commissioning', 'Limit calibration',
                                      'Select a motor, move with the arrows, then label and save its current limit.')
                self.commissioning_page = CommissioningPage(page, self.settings_path.parent / 'vision_teleop.json',
                    self.controller.snapshot, self.px, lambda: self.active_page == 'commissioning',
                    config_provider=lambda: self.config_path.get().strip() or DEFAULT_HAND_CONFIG)
                self.commissioning_page.pack(fill='both', expand=True)
            else:
                self._show_page('commissioning')
        except Exception as exc:
            self.status.set(f'Cannot open commissioning: {exc}')

    def show_poses(self):
        try:
            if self.pose_page is None:
                from .motor_poses_ui import MotorPosesPage
                page = self._new_page('poses', 'Default & special poses',
                    'Choose your connection pose. Save named target positions for individual motors.')
                self.pose_page = MotorPosesPage(page, self.settings_path.parent / 'vision_teleop.json',
                    self.controller, lambda: self.config_path.get().strip() or DEFAULT_HAND_CONFIG, self.px,
                    lambda: self.active_page == 'poses')
                self.pose_page.pack(fill='both', expand=True)
            else:
                self._show_page('poses')
                self.pose_page.on_show()
        except Exception as exc:
            self.status.set(f'Cannot open pose settings: {exc}')

    def show_vision(self):
        try:
            if self.vision_page is None:
                from .vision.ui import VisionPage
                page = self._new_page('vision', 'Hand tracking', 'Track your right hand. Follow with marked joints using the existing motor controller and limits.')
                self.vision_page = VisionPage(page, self.settings_path.parent / 'vision_teleop.json',
                                              self.controller.snapshot, self.px, tracker=self._vision_tracker,
                                              manual_callback=self.show_joints,
                                              return_callback=self.controller.return_natural_open,
                                              return_stop=self.controller.stop_recovery)
                self._vision_tracker = None
                self.vision_page.pack(fill='both', expand=True)
            else:
                self._show_page('vision')
            self.vision_page.on_show()
        except Exception as exc:
            self.status.set(f'Cannot open tracking: {exc}')

    def _shared_vision_tracker(self):
        """The game and tracking pages take turns using one camera owner."""
        if self.vision_page is not None:
            return self.vision_page.tracker
        if self._vision_tracker is None:
            from .vision.tracking import load_settings
            from .vision.upstream import create_tracker
            path = self.settings_path.parent / 'vision_teleop.json'
            self._vision_tracker = create_tracker(load_settings(path), path)
        return self._vision_tracker

    def show_game(self):
        try:
            if self.game_page is None:
                from .vision.rps_ui import RPSPage
                page = self._new_page('game', 'Rock Paper Scissors',
                                      'Show your hand to the camera and challenge the robot with saved poses.')
                self.game_page = RPSPage(page, self.settings_path.parent / 'vision_teleop.json',
                                         self.controller, self._shared_vision_tracker, self.px,
                                         is_visible=lambda: self.active_page == 'game')
                self.game_page.pack(fill='both', expand=True)
            else:
                self._show_page('game')
            self.game_page.on_show()
        except Exception as exc:
            self.status.set(f'Cannot open game: {exc}')

    def _browse(self):
        if self.controller.snapshot()[0] not in ('disconnected', 'error'):
            self.status.set('Disconnect before switching the hand configuration.')
            return
        path = filedialog.askopenfilename(parent=self.root, title='Choose hand configuration',
                                          filetypes=[('YAML configuration', '*.yaml *.yml'), ('All files', '*')])
        if path:
            self.config_path.set(path)

    def _toggle_debug(self):
        try:
            if self.panel is not None and not self.panel._closed:
                self.panel.enabled.set(self.debug_enabled.get())
                self.panel._toggle()
                self.debug_enabled.set(self.panel.session.enabled)
            elif self.session is not None:
                self.session.set_enabled(self.debug_enabled.get())
            self.status.set('Debug settings saved. Independent load protection is unchanged.')
        except Exception as exc:
            self.status.set(f'Settings not saved: {exc}')
            if self.session:
                self.debug_enabled.set(self.session.enabled)

    def start(self):
        self._cancel_auto_connect()
        if self.session is None:
            return
        state, _, hand = self.controller.snapshot()
        if state == 'connected':
            self.status.set('Connected / Select joints in Joint control and use the arrows. Use Limit calibration to edit endpoints.')
            return
        path = self.config_path.get().strip()
        if path and not Path(path).is_file():
            self.status.set('Configuration file does not exist; choose another file.')
            return
        self._pending_connection = self.controller.connect(path)

    def open_observation(self):
        if self.panel is not None and not self.panel._closed:
            self.panel.root.lift()
            return
        state, _, hand = self.controller.snapshot()
        if state == 'connected':
            self._open_debug(hand=hand)
        else:
            self.status.set('Connect a device before opening limit observation.')

    def _open_debug(self, *, hand):
        child = None
        try:
            session = LimitDebugSession(self.settings_path, hand.motor_client.motor_ids,
                                        context={'source': 'launcher_hardware',
                                                 'config_path': str(hand.config.config_path)})
            child = tk.Toplevel(self.root)
            self.panel = LimitDebugWindow(child, session, hand.motor_client)
            self.status.set('Live observation open / Feedback only')
        except Exception as exc:
            if child is not None:
                child.destroy()
            self.status.set(f'Cannot open debug window: {exc}')

    def toggle_live_view(self):
        if self.live_view is not None:
            self._close_live_view()
            return
        state, _, hand = self.controller.snapshot()
        if state == 'connected':
            from .live_view import LiveHandView
            self.live_view = LiveHandView(hand, self.settings_path)
            self.status.set('Loading live 3D view...')

    def _close_live_view(self):
        if self.live_view is not None:
            self.live_view.close()
            self.live_view = None
            self._live_browser_opened = False

    def _poll_live_view(self, state):
        if state != 'connected':
            self._close_live_view()
        view = self.live_view
        if view is not None and view.error is not None:
            self._close_live_view()
            self.status.set(view.error)
        elif view is not None and view.url and not self._live_browser_opened:
            try:
                webbrowser.open(view.url)
            except OSError:
                pass
            self.status.set(tr('Live 3D view') + '  ' + view.url)
            self._live_browser_opened = True
        label = 'Close live 3D view' if self.live_view is not None else 'Open live 3D view'
        self.live_view_button.configure(text=tr(label), state='normal' if state == 'connected' else 'disabled')

    def toggle_joint_sliders(self):
        if self.joint_slider_view is not None:
            self._close_joint_sliders()
            return
        from .live_view import JointSliderView
        config_path = self.config_path.get().strip() or DEFAULT_HAND_CONFIG
        self.joint_slider_view = JointSliderView(config_path, self.settings_path)
        self.joint_slider_button.configure(text=tr('Close joint sliders'))
        self.status.set('Loading joint sliders...')

    def _open_joint_slider_browser(self):
        if self.joint_slider_view is not None and self.joint_slider_view.url:
            try:
                webbrowser.open(self.joint_slider_view.url)
            except OSError:
                pass

    def _close_joint_sliders(self):
        if self.joint_slider_view is not None:
            self.joint_slider_view.close()
            self.joint_slider_view = None
            self._joint_slider_opened = False
            self.joint_slider_link.pack_forget()
            self.joint_slider_button.configure(text=tr('Open joint sliders'))

    def _poll_joint_sliders(self):
        view = self.joint_slider_view
        if view is None:
            return
        if view.error:
            self._close_joint_sliders()
            self.status.set(view.error)
        elif view.url and not self._joint_slider_opened:
            self._joint_slider_opened = True
            self.joint_slider_link.configure(text=tr('Open in browser') + '  ' + view.url)
            self.joint_slider_link.pack(side='left', padx=self.px(8))
            self._open_joint_slider_browser()
            self.status.set(tr('Joint sliders open in browser') + '  ' + view.url)

    def disconnect(self):
        self._cancel_auto_connect()
        self._close_live_view()
        if self.game_page:
            try:
                self.game_page.release_hand()
            except Exception as exc:
                self.status.set(str(exc))
                return
        if self.pose_page:
            try:
                self.pose_page.release_hand()
            except Exception as exc:
                self.status.set(str(exc))
                return
        if self.commissioning_page:
            try:
                self.commissioning_page.release_hand()
            except Exception as exc:
                self.status.set(str(exc))
                return
        if self.joint_page:
            try:
                self.joint_page.release_hand()
            except Exception as exc:
                self.status.set(str(exc))
                return
        if self.vision_page:
            try:
                self.vision_page.release_hand()
            except Exception as exc:
                self.status.set(str(exc))
                return
        if self.panel is not None and not self.panel._closed:
            self.panel.close()
        self.controller.disconnect()

    def _poll(self):
        if self._closed:
            return
        self.controller.heartbeat()
        state, message, hand = self.controller.snapshot()
        names = {'disconnected': 'Disconnected', 'connecting': 'Connecting...', 'recovering': 'Checking / Recovering...', 'connected': 'Connected',
                 'disconnecting': 'Disconnecting...', 'error': 'Connection error', 'closed': 'Closed'}
        self.connection.set(names[state])
        busy = state in ('connecting', 'recovering', 'disconnecting')
        self.reload_button.configure(state='disabled' if busy else 'normal')
        editable = state in ('disconnected', 'error')
        self.config_entry.configure(state='normal' if editable else 'disabled')
        self.browse_button.configure(state='normal' if editable else 'disabled')
        self.start_button.configure(state='disabled' if busy or state == 'connected' or self.session is None else 'normal')
        self.start_button.configure(text=tr('Retry connection' if state == 'error' else 'Connect device  \u2192'))
        self.observation_button.configure(state='normal' if state == 'connected' else 'disabled')
        self._poll_live_view(state)
        self._poll_joint_sliders()
        self.disconnect_button.configure(state='normal' if state in ('connected', 'recovering') else 'disabled')
        if state == 'recovering':
            self.recovery_stop_button.pack(anchor='e', pady=(self.px(12), 0))
        else:
            self.recovery_stop_button.pack_forget()
        if state in ('connecting', 'recovering', 'disconnecting', 'error'):
            self.status.set(message)
        self._refresh_limit_status(hand)
        if self._pending_connection and state not in ('connecting', 'recovering', 'disconnecting'):
            self._pending_connection = False
            if state == 'connected':
                self.status.set(message + ' / Open Joint control to move selected joints.')
        if self.panel is not None and not self.panel._closed:
            self.debug_enabled.set(self.panel.session.enabled)
        self.debug_status.set('LIMITS / Checked during motion' if state == 'connected' else 'LIMITS / Saved records only')
        self._after = self.root.after(200, self._poll)

    def _refresh_limit_status(self, hand):
        """Display saved readiness automatically, without starting a serial sampler."""
        try:
            from types import SimpleNamespace
            from .hand_config import OrcaHandConfig
            from .legacy_control import LegacyLimits
            from .commissioning import limit_store_path
            from .manual_limits import direction_path
            from .manual_control import motor_records
            config_path = Path(self.config_path.get().strip() or DEFAULT_HAND_CONFIG)
            paths = [config_path, self.settings_path.parent / 'vision_teleop.json',
                     self.settings_path.parent / 'servo_limits.json']
            config_stamp = (str(config_path), config_path.stat().st_mtime_ns)
            if hand is None:
                if getattr(self, '_limit_config_stamp', None) != config_stamp:
                    self._limit_config = SimpleNamespace(config=OrcaHandConfig.from_config_path(str(config_path)))
                    self._limit_config_stamp = config_stamp
                hand = self._limit_config
            paths += [limit_store_path(hand), direction_path(hand)]
            stamp = (id(hand), *(p.stat().st_mtime_ns if p.exists() else None for p in paths))
            if stamp == getattr(self, '_limit_status_stamp', None):
                return
            limits = LegacyLimits(hand, paths[1])
            rows = motor_records(hand, paths[1])
            ready = sum(limits.ready(row['motor']) for row in rows)
            self.protection.set(f'{ready} / {len(rows)} motors ready')
            recorded = sum(all(side in row['endpoints'] for side in ('lower', 'upper')) for row in rows)
            self.summary.set(f'{len(rows)} motors configured / {recorded} with saved limits')
            self._limit_status_stamp = stamp
        except Exception as exc:
            self.protection.set('Cannot load limits')
            self.summary.set(str(exc))

    def show_references(self):
        try:
            session = reference_session(self.settings_path)
            _, _, hand = self.controller.snapshot()
            if hand is not None:
                from .manual_control import motor_records
                for record in motor_records(hand, self.settings_path.parent / 'vision_teleop.json'):
                    if not record['saved']:
                        continue
                    session.endpoints[record['motor']] = dict(joint_description=record['label'], endpoints=[
                        dict(point, direction=point.get('direction', 'Unlabelled'),
                             single_turn_angle_deg=point['position_counts'] * 360 / 4096,
                             current_at_mark_ma=point.get('current_ma'))
                        for point in record['endpoints'].values()])
            motion_path = self.settings_path.parent / 'vision_teleop.json'
            hardware = json.loads(motion_path.read_text(encoding='utf-8')).get('hardware', {}) if motion_path.exists() else {}
            limits = hardware.get('position_limits_counts', {})
            imported = hardware.get('legacy_limit_import', {})
            pending = isinstance(imported, dict) and bool(imported) and imported.get('coordinates_confirmed') is not True
            page = self._new_page('references', 'Limit references',
                                  'Recorded motor endpoints supply bounded manual calibration. Joint-angle mapping is separate.')
            if pending:
                self._label(page, 'Recorded limits loaded / Joint control uses each motor independently; current position is checked before movement.',
                            color=self.MUTED, size=10).pack(anchor='w', pady=(0, self.px(8)))
            ttk.Button(page, text=tr('Refresh'), command=self.show_references, style='Launch.TButton').pack(anchor='e', pady=(0, self.px(12)))
            table = tk.Frame(page, bg='white')
            table.pack(fill='both', expand=True)
            tree = ttk.Treeview(table, columns=('id', 'joint', 'direction', 'angle', 'current', 'source', 'limits'),
                                show='headings', style='Launch.Treeview')
            for key, title, width in zip(tree['columns'], ('Motor', 'Joint', 'Direction', 'Servo shaft angle', 'Marked current', 'Source', 'Control limits (counts)'), (60, 150, 70, 110, 110, 140, 190)):
                tree.heading(key, text=tr(title), anchor='center')
                tree.column(key, width=self.px(width), minwidth=self.px(width),
                            anchor='center', stretch=key not in ('id', 'direction'))
            scrollbar = ttk.Scrollbar(table, orient='vertical', command=tree.yview)
            horizontal = ttk.Scrollbar(table, orient='horizontal', command=tree.xview)
            tree.configure(yscrollcommand=scrollbar.set, xscrollcommand=horizontal.set)
            tree.grid(row=0, column=0, sticky='nsew')
            scrollbar.grid(row=0, column=1, sticky='ns')
            horizontal.grid(row=1, column=0, sticky='ew')
            table.rowconfigure(0, weight=1)
            table.columnconfigure(0, weight=1)
            self.reference_tree = tree
            for mid, entry in sorted(session.endpoints.items()):
                pair = limits.get(str(mid))
                interval = f'{pair[0]}..{pair[1]}' if pair else 'Not configured'
                if pair and pending and mid in imported.get('motor_ids', []):
                    interval += ' / Recorded' if mid not in imported.get('verified_motor_ids', []) else ' / Verified'
                for endpoint in entry['endpoints']:
                    current = endpoint.get('current_at_mark_ma')
                    tree.insert('', 'end', values=tr((mid, joint_label(entry['joint_description']), direction_label(endpoint['direction']),
                                f'{endpoint["single_turn_angle_deg"]:.3f}°',
                                f'{current:.1f} mA' if current is not None else 'Not marked',
                                'Manual mark' if endpoint.get('source') == 'operator_mark' else 'Original record', interval)))
        except Exception as exc:
            self.status.set(f'Cannot read references: {exc}')

    def _text_page(self, key, title, description, content, refresh=None):
        from tkinter.scrolledtext import ScrolledText
        page = self._new_page(key, title, description)
        if refresh:
            ttk.Button(page, text=tr('Refresh records'), command=refresh, style='Launch.TButton').pack(anchor='e', pady=(0, self.px(12)))
        text = ScrolledText(page, wrap='word', font=(FONT, 11),
                            padx=self.px(20), pady=self.px(20), background='white', foreground=self.INK,
                            relief='flat', borderwidth=0, spacing1=self.px(5), spacing3=self.px(8))
        text.pack(fill='both', expand=True)
        text.insert('1.0', tr(content))
        text.configure(state='disabled')

    def reload_version(self):
        if self._closed or self.controller.snapshot()[0] in ('connecting', 'recovering', 'disconnecting'):
            return
        if self.pose_page is not None and self.pose_page.has_changes():
            messagebox.showinfo(tr('Reload version'), tr('Save the pose draft before reloading.'), parent=self.root)
            return
        self.reload_requested = self.close(reloading=True)

    def close(self, *, reloading=False):
        if self._closed:
            return
        self._closed = True
        self._cancel_auto_connect()
        if self._vision_preload_after:
            self.root.after_cancel(self._vision_preload_after)
        if self._after:
            self.root.after_cancel(self._after)
        cleanups = [self._close_live_view, self._close_joint_sliders]
        cleanups.extend(component.close for component in
                        (self.game_page, self.pose_page, self.commissioning_page, self.joint_page, self.vision_page)
                        if component is not None)
        if self._vision_tracker is not None:
            cleanups.append(self._vision_tracker.stop)
        cleanups.extend(component.close for component in (self.panel, self.controller) if component is not None)
        errors = []
        try:
            for cleanup in cleanups:
                try:
                    cleanup()
                except Exception as exc:
                    errors.append(str(exc))
                    logging.getLogger(__name__).exception('Application cleanup failed')
            if reloading and errors:
                messagebox.showerror(tr('Reload version'),
                                     tr('Shutdown could not be confirmed. The control desk will close.') + '\n' + '\n'.join(errors),
                                     parent=self.root)
        finally:
            self.root.destroy()
        return not errors


def main():
    parser = argparse.ArgumentParser(description='ORCA Core Control Desk')
    parser.add_argument('--debug-settings', default='servo_debug.json')
    args = parser.parse_args()
    os.environ.setdefault('ORCA_LANGUAGE', 'zh_CN')
    enable_high_dpi()
    root = tk.Tk()
    window = LauncherWindow(root, args.debug_settings, auto_connect=os.environ.get('ORCA_RELOADED') != '1')
    from .utils.tk_lifecycle import run_window
    run_window(root, window.close)
    return RELOAD_GUI if window.reload_requested else 0


if __name__ == '__main__':
    if os.environ.get('ORCA_GUI_PARENT_PIPE') == '1':
        raise SystemExit(main())
    raise SystemExit(run_gui([sys.executable, '-m', 'orca_core.launcher', *sys.argv[1:]],
                             cwd=Path.cwd(), env=os.environ))
