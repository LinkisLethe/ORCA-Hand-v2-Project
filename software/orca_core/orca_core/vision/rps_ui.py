"""Camera player versus saved robot poses, one explicitly started round at a time."""
import math
import tkinter as tk
from tkinter import ttk

from ..rps_motion import load_game_poses
from ..utils.timing import monotonic
from ..utils.tk_display import focus_in_window
from .gesture_ui import draw_gesture
from .gestures import GestureStabilizer, classify, load_samples
from .rps_game import RPSGame


class RPSPage(ttk.Frame):
    def __init__(self, parent, settings_path, controller, tracker_provider, px, is_visible=None):
        super().__init__(parent)
        self.settings_path, self.controller = settings_path, controller
        self.tracker_provider, self.px = tracker_provider, px
        self.is_visible = is_visible or self.winfo_ismapped
        self.tracker = None
        self.game = RPSGame()
        self.samples = []
        self.stabilizer = GestureStabilizer()
        self.match = None
        self._sequence = None
        self._image = self._image_size = self._image_sequence = None
        self._motion_token = None
        self._restart_requested = False
        self._robot_dispatched = False
        self._motion_result = None
        self._round_hand = None
        self._round_poses = {}
        self._closed = False
        self._after = None
        self._next_ready = 0
        self._capture_started = False
        self.camera_index = tk.StringVar(self, '0')
        self.camera_status = tk.StringVar(self, '相机未开启')
        self.readiness = tk.StringVar(self, '请连接机械手，并保存 Rock、Paper、Scissors 三个姿态。')
        self.status = tk.StringVar(self, '点击“开始一局”，倒计时结束后保持手势。')
        self.choices = tk.StringVar(self, '你：—     灵巧手：—')
        self.score = tk.StringVar(self, '你 0  :  0 灵巧手    平局 0')
        p = px
        controls = ttk.Frame(self)
        controls.pack(fill='x', pady=(0, p(8)))
        ttk.Label(controls, text='摄像头').pack(side='left')
        self.camera_input = ttk.Spinbox(controls, from_=0, to=20, width=3, textvariable=self.camera_index)
        self.camera_input.pack(side='left', padx=p(6))
        self.camera_button = ttk.Button(controls, text='开启 / 重试相机', command=self.start_camera)
        self.camera_button.pack(side='left')
        ttk.Button(controls, text='停止相机', command=self.release_hand).pack(side='left', padx=p(6))
        ttk.Label(controls, textvariable=self.score, font=('Segoe UI', 13, 'bold')).pack(side='right')
        ttk.Label(self, textvariable=self.status, font=('Segoe UI', 17, 'bold'),
                  wraplength=p(760)).pack(anchor='w', pady=p(6))
        ttk.Label(self, textvariable=self.choices, font=('Segoe UI', 12)).pack(anchor='w', pady=(0, p(6)))
        # Dock instructions/actions first, so they remain visible on short windows.
        dock = ttk.Frame(self)
        dock.pack(side='bottom', fill='x')
        ttk.Label(dock, textvariable=self.camera_status, wraplength=p(760)).pack(anchor='w', pady=p(4))
        ttk.Label(dock, textvariable=self.readiness, wraplength=p(760)).pack(anchor='w', pady=p(4))
        actions = ttk.Frame(dock)
        actions.pack(fill='x', pady=p(8))
        self.start_button = ttk.Button(actions, text='开始一局', command=self.start_round, style='Primary.TButton')
        self.start_button.pack(side='left')
        ttk.Button(actions, text='停止本局 / Esc', command=self.stop, style='Danger.TButton').pack(side='left', padx=p(8))
        self.reset_button = ttk.Button(actions, text='清零比分', command=self.reset_scores)
        self.reset_button.pack(side='right')
        ttk.Label(dock, text='3 秒倒计时，剩 1 秒时灵巧手提前运动；识别你的手势并等待动作完成后结算。\n'
                  '可随时重新开局；离开页面或按 Esc 会停止。',
                  wraplength=p(760)).pack(anchor='w')
        self.canvas = tk.Canvas(self, width=p(640), height=p(300), background='#14243b', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True, pady=p(8))
        self.top = self.winfo_toplevel()
        self._bindings = [
            ('<Escape>', self.top.bind('<Escape>', self.escape, add='+')),
            ('<FocusOut>', self.top.bind('<FocusOut>', self.focus_out, add='+')),
        ]
        self.refresh()

    def on_show(self):
        self.tracker = self.tracker_provider()
        self._next_ready = 0
        self.start_camera()

    def start_camera(self):
        try:
            if self.tracker is None:
                self.tracker = self.tracker_provider()
            if not self.tracker.running:
                self._reset_recognition()
                self.tracker.start(int(self.camera_index.get()), 'Right')
            self.camera_status.set('正在开启相机…')
        except Exception as exc:
            self.camera_status.set(f'相机未开启：{exc}')

    def _reset_recognition(self):
        self.stabilizer.reset()
        self.match, self._sequence = None, None
        self.canvas.delete('gesture')

    def _fresh(self, frame, now):
        return (frame is not None and self.tracker is not None and frame.side == 'Right'
                and 0 <= now - frame.timestamp <= self.tracker.settings['frame_timeout_s']
                and frame.confidence >= self.tracker.settings['min_confidence']
                and getattr(frame, 'world_landmarks', None) is not None)

    def start_round(self):
        if not self.is_visible():
            return
        self.stop('正在重开：等待当前动作停止…')
        self._restart_requested = True
        if self.tracker is None or not self.tracker.running:
            self.start_camera()
        self._try_restart()

    def _try_restart(self):
        if not self._restart_requested:
            return
        state, message, hand = self.controller.snapshot()
        if state == 'recovering':
            self.status.set('正在重开：等待当前动作停止…')
            return
        if state != 'connected' or hand is None:
            self.status.set('已请求重开，请先连接机械手。' + message)
            return
        frame, _ = self.tracker.snapshot() if self.tracker else (None, '')
        if not self._fresh(frame, monotonic()):
            self.status.set('已请求重开：将手放入画面后自动开始倒计时。')
            return
        self._restart_requested = False
        self._begin_round()

    def _begin_round(self):
        try:
            if not self.is_visible():
                return
            if self.game.phase in ('countdown', 'waiting', 'moving') or self._motion_token is not None:
                raise ValueError('请先完成或停止当前一局')
            state, _, hand = self.controller.snapshot()
            if state != 'connected' or hand is None:
                raise ValueError('请先连接机械手，并等待当前动作结束')
            poses = load_game_poses(hand, self.settings_path)
            now = monotonic()
            frame, _ = self.tracker.snapshot() if self.tracker else (None, '')
            if not self._fresh(frame, now):
                raise ValueError('请开启摄像头，并将右手完整放入画面')
            self.samples = load_samples(self.settings_path)
            self._round_hand, self._round_poses = hand, poses
            self._reset_recognition()
            self._capture_started = False
            self._robot_dispatched = False
            self._motion_result = None
            self.game.start(now)
            self.choices.set('你：—     灵巧手：已选招，等待揭晓')
            self.status.set('准备出拳：3')
        except Exception as exc:
            self.status.set(str(exc))

    def stop(self, message=None):
        self._restart_requested = False
        active = self.game.phase in ('countdown', 'waiting', 'moving')
        if message is None:
            message = ('本局已停止，不计分' if active else
                       '游戏已停止；已结算的比分保留')
        if self._motion_token is not None:
            self.controller.stop_recovery()
        if active:
            self.game.cancel(message)
        self._motion_token = None
        self._motion_result = None
        self._robot_dispatched = False
        self._round_hand = None
        self._reset_recognition()
        self.status.set(message)

    def escape(self, event=None):
        if self.is_visible():
            self.stop()
            return 'break'

    def focus_out(self, event=None):
        if not self._closed and self.is_visible():
            self.after_idle(self._check_focus)

    def _check_focus(self):
        if (not self._closed and self.is_visible() and (self._restart_requested or self.game.phase in ('countdown', 'waiting', 'moving'))
                and not focus_in_window(self.top)):
            self.stop('窗口失去焦点，本局已停止，不计分')

    def release_hand(self):
        self.stop()
        if self.tracker is not None:
            if hasattr(self.tracker, 'suspend'):
                self.tracker.suspend()
            else:
                self.tracker.stop()
        self._image = self._image_size = self._image_sequence = None
        self.canvas.delete('all')
        self.camera_status.set('相机已停止')

    def reset_scores(self):
        if self.game.phase in ('countdown', 'waiting', 'moving'):
            return
        self.game.reset_scores()
        self._render_scores()

    def _render_scores(self):
        score = self.game.scores
        self.score.set(f'你 {score["player"]}  :  {score["robot"]} 灵巧手    平局 {score["draw"]}')

    def _refresh_ready(self, now):
        if now < self._next_ready:
            return
        self._next_ready = now + .75
        state, message, hand = self.controller.snapshot()
        if state != 'connected' or hand is None:
            self.readiness.set('请先连接机械手' if state == 'disconnected' else message)
            return
        try:
            load_game_poses(hand, self.settings_path)
            self.readiness.set('Rock / Paper / Scissors 姿态及限位已就绪')
        except Exception as exc:
            self.readiness.set(f'{exc}；请到“05 姿态设置”检查并保存')

    def tick(self, frame, now):
        """Advance one UI observation; motion requests happen only once per round."""
        self._try_restart()
        if self._restart_requested:
            return
        # Keep the worker's concrete fault before checking generic connection state.
        if self._motion_token is not None:
            result = self.controller.game_pose_result(self._motion_token)
            if result is not None:
                self._motion_token = None
                self._motion_result = result
                if not result['success']:
                    self.stop('出招未完成，不计分：' + result['message'])
                    return
        fresh = self._fresh(frame, now)
        if self.game.phase in ('countdown', 'waiting', 'moving'):
            state, _, hand = self.controller.snapshot()
            own_motion = state == 'recovering' and self._motion_token is not None
            if not own_motion and (state != 'connected' or hand is not self._round_hand):
                self.stop('连接已改变，本局取消，不计分')
                return
        if self.game.phase in ('countdown', 'waiting'):
            if now >= self.game.deadline:
                self.stop('未识别到稳定的石头、剪刀或布，本局取消，不计分')
                return
            # Require stability entirely after the countdown, not an old held label.
            if now >= self.game.reveal_at and not self._capture_started:
                self._reset_recognition()
                self._capture_started = True
        if not fresh:
            self._reset_recognition()
        elif frame.sequence != self._sequence:
            self._sequence = frame.sequence
            try:
                samples = [s for s in self.samples if s['side'] == frame.side]
                raw = classify(frame.world_landmarks, frame.image_landmarks, samples)
                if (self.game.phase in ('countdown', 'waiting')
                        and frame.timestamp < self.game.reveal_at):
                    raw = None
                self.match = self.stabilizer.update(raw, frame.timestamp)
            except (ValueError, TypeError):
                self._reset_recognition()
        if (self.game.phase in ('countdown', 'waiting') and not self._robot_dispatched
                and now >= self.game.reveal_at - 1):
            try:
                current = load_game_poses(self._round_hand, self.settings_path)
                if current != self._round_poses:
                    raise ValueError('姿态记录已改变，请重新开始')
                self._motion_token = self.controller.move_game_pose(current[self.game.robot])
                self._robot_dispatched = True
            except Exception as exc:
                self.stop(f'出招失败，不计分：{exc}')
                return
        if self.game.phase in ('countdown', 'waiting'):
            robot = self.game.update(now, self.match.label if fresh and self.match else None,
                                     frame.timestamp if fresh else None)
            if robot is not None:
                self.choices.set(f'你：{self.game.human}     灵巧手：{robot}')
                self.status.set(f'已识别你的手势，等待灵巧手完成 {robot}…')
            elif self.game.phase == 'countdown':
                self.status.set(f'准备出拳：{max(1, math.ceil(self.game.reveal_at - now))}'
                                + ('；灵巧手已开始运动' if self._robot_dispatched else ''))
            elif self.game.phase == 'waiting':
                self.status.set(f'出拳！保持 Rock / Paper / Scissors（剩余 {max(0, math.ceil(self.game.deadline - now))} 秒）')
            elif self.game.phase == 'cancelled':
                self.stop('未识别到稳定的石头、剪刀或布，本局取消，不计分')
        if self._motion_result is not None and self.game.phase == 'moving':
            result, self._motion_result = self._motion_result, None
            outcome = self.game.complete(result['success'], result['message'])
            self.status.set({'player': '你赢了！', 'robot': '灵巧手获胜！', 'draw': '平局！'}[outcome])
            self._render_scores()

    def _preview(self, frame, now):
        if frame is not None and frame.rgb is not None and frame.sequence != self._image_sequence:
            try:
                from PIL import Image, ImageTk
                image = Image.fromarray(frame.rgb)
                image.thumbnail((max(1, self.canvas.winfo_width()), max(1, self.canvas.winfo_height())))
                self._image = ImageTk.PhotoImage(image, master=self)
                self._image_size = image.size
                self.canvas.delete('all')
                self.canvas.create_image(self.canvas.winfo_width() / 2, self.canvas.winfo_height() / 2, image=self._image)
                self._image_sequence = frame.sequence
            except Exception as exc:
                self.camera_status.set(f'画面显示失败：{exc}')
        if self._fresh(frame, now) and frame.sequence == self._image_sequence:
            draw_gesture(self.canvas, frame, self.match, self._image_size)
        else:
            self.canvas.delete('gesture')

    def refresh(self):
        if self._closed:
            return
        if self.is_visible():
            now = monotonic()
            self._refresh_ready(now)
            frame, message = self.tracker.snapshot() if self.tracker else (None, '相机未开启')
            self.camera_status.set(message)
            self.tick(frame, now)
            self._preview(frame, now)
            active = self.game.phase in ('countdown', 'waiting', 'moving')
            self.start_button.configure(state='normal', text='重新开局' if active or self._restart_requested
                                        or self.game.phase != 'idle' else '开始一局')
            self.reset_button.configure(state='disabled' if active else 'normal')
            running = self.tracker is not None and self.tracker.running
            self.camera_input.configure(state='disabled' if running or active else 'normal')
            self.camera_button.configure(state='disabled' if running or active else 'normal')
        self._after = self.after(50, self.refresh)

    def close(self):
        if self._closed:
            return
        self._closed = True
        if self._after:
            self.after_cancel(self._after)
        for sequence, binding in self._bindings:
            self.top.unbind(sequence, binding)
        self.release_hand()
