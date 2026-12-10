"""Camera player versus saved robot poses, one explicitly started round at a time."""
import math
import tkinter as tk
from tkinter import ttk

from ..rps_motion import load_game_poses
from ..utils.timing import monotonic
from ..utils.tk_display import focus_in_window
from .gesture_ui import draw_gesture
from .gestures import GestureMatch, GestureStabilizer, classify, load_samples
from .pretrained_gestures import LABELS, validated_gesture
from .rps_game import CHOICES, RPSGame


_CAMERA_CHOICES = {'Closed_Fist': 'Rock', 'Open_Palm': 'Paper', 'Victory': 'Scissors'}
_ROUND_ACTIVE = ('countdown', 'waiting', 'moving')
_RESULT_PAUSE_S = .6
_CHOICE_LABELS = {'Rock': 'Rock', 'Paper': 'Paper', 'Scissors': 'Scissors'}


def classify_game_gesture(frame, samples):
    label, score = validated_gesture(frame.gesture, frame.gesture_score)
    if label in _CAMERA_CHOICES:
        return GestureMatch(_CAMERA_CHOICES[label], score, 'mediapipe')
    if label is not None:
        return None
    raw = classify(frame.world_landmarks, frame.image_landmarks, samples, paper_thumb_optional=True)
    return raw if raw and raw.label in CHOICES else None


def preview_gesture(frame, game_match):
    if game_match is not None:
        return GestureMatch(_CHOICE_LABELS[game_match.label], game_match.similarity, game_match.source)
    label, score = validated_gesture(frame.gesture, frame.gesture_score)
    return GestureMatch(LABELS[label], score, 'mediapipe') if label else None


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
        self.preview_match = None
        self._sequence = None
        self._image = self._image_size = self._image_sequence = None
        self._preview_size = None
        self._motion_token = None
        self._restart_requested = False
        self._return_at = None
        self._round_hand = None
        self._round_poses = {}
        self._closed = False
        self._after = None
        self._next_ready = 0
        self._capture_started = False
        self.camera_status = tk.StringVar(self, 'Camera not started')
        self.live_gesture = tk.StringVar(self, 'Current gesture: Waiting for a hand')
        self.readiness = tk.StringVar(self, 'Connect the robot and save three poses: rock, paper, and scissors.')
        self.status = tk.StringVar(self, 'Click Start round and hold your gesture after the countdown.')
        self.choices = tk.StringVar(self, 'You: --     Robot: --')
        self.score = tk.StringVar(self, 'You 0  :  0 Robot    Draws 0')
        p = px
        controls = ttk.Frame(self)
        controls.pack(fill='x', pady=(0, p(8)))
        self.camera_button = ttk.Button(controls, text='Start / Retry camera', command=self.start_camera)
        self.camera_button.pack(side='left')
        ttk.Button(controls, text='Stop camera', command=self.release_hand).pack(side='left', padx=p(6))
        ttk.Label(controls, textvariable=self.score, font=('Segoe UI', 13, 'bold')).pack(side='right')
        ttk.Label(self, textvariable=self.status, font=('Segoe UI', 17, 'bold'),
                  wraplength=p(760)).pack(anchor='w', pady=p(6))
        ttk.Label(self, textvariable=self.choices, font=('Segoe UI', 12)).pack(anchor='w', pady=(0, p(6)))
        ttk.Label(self, textvariable=self.live_gesture, font=('Segoe UI', 13, 'bold')).pack(anchor='w', pady=(0, p(6)))
        ttk.Label(self, textvariable=self.readiness, wraplength=p(680)).pack(anchor='w', pady=(0, p(4)))
        dock = ttk.Frame(self)
        dock.pack(side='bottom', fill='x')
        actions = ttk.Frame(dock)
        actions.pack(fill='x', pady=p(8))
        self.start_button = ttk.Button(actions, text='Start round', command=self.start_round, style='Primary.TButton')
        self.start_button.pack(side='left')
        ttk.Button(actions, text='Stop round / Esc', command=self.stop, style='Danger.TButton').pack(side='left', padx=p(8))
        self.reset_button = ttk.Button(actions, text='Reset scores', command=self.reset_scores)
        self.reset_button.pack(side='right')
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
        try:
            self.samples = [sample for sample in load_samples(self.settings_path)
                            if sample['name'] in CHOICES and sample['side'] == 'Right']
        except (ValueError, OSError):
            self.samples = []
        self.start_camera()

    def start_camera(self):
        try:
            if self.tracker is None:
                self.tracker = self.tracker_provider()
            if not self.tracker.running:
                self._reset_recognition()
                self.tracker.start(0, 'Right')
            self.camera_status.set('Starting camera...')
        except Exception as exc:
            self.camera_status.set(f'Camera not started: {exc}')
            self.status.set(self.camera_status.get())

    def _reset_recognition(self):
        self.stabilizer.reset()
        self.match, self._sequence = None, None
        self.preview_match = None
        self.live_gesture.set('Current gesture: Waiting for a hand')
        self.canvas.delete('gesture')

    def _fresh(self, frame, now):
        return (frame is not None and self.tracker is not None and frame.side == 'Right'
                and 0 <= now - frame.timestamp <= self.tracker.settings['frame_timeout_s']
                and frame.confidence >= self.tracker.settings['min_confidence']
                and getattr(frame, 'world_landmarks', None) is not None)

    def _round_busy(self):
        return self.game.phase in _ROUND_ACTIVE or self._motion_token is not None or self._return_at is not None

    def start_round(self):
        if not self.is_visible():
            return
        self.stop('Restarting: Waiting for the current motion to stop...')
        self._restart_requested = True
        if self.tracker is None or not self.tracker.running:
            self.start_camera()
        self._try_restart()

    def _try_restart(self):
        if not self._restart_requested:
            return
        state, message, hand = self.controller.snapshot()
        if state == 'recovering':
            self.status.set('Restarting: Waiting for the current motion to stop...')
            return
        if state != 'connected' or hand is None:
            self.status.set('Restart requested. Connect the robot first. ' + message)
            return
        frame, _ = self.tracker.snapshot() if self.tracker else (None, '')
        if not self._fresh(frame, monotonic()):
            self.status.set('Ready to restart: Show your hand to start the countdown automatically.')
            return
        self._restart_requested = False
        self._begin_round()

    def _begin_round(self):
        try:
            if not self.is_visible():
                return
            if self._round_busy():
                raise ValueError('Finish or stop the current round first')
            state, _, hand = self.controller.snapshot()
            if state != 'connected' or hand is None:
                raise ValueError('Connect the hand and wait for it to stop first.')
            poses = load_game_poses(hand, self.settings_path)
            now = monotonic()
            frame, _ = self.tracker.snapshot() if self.tracker else (None, '')
            if not self._fresh(frame, now):
                raise ValueError('Start the camera and show your entire right hand.')
            self.samples = [sample for sample in load_samples(self.settings_path)
                            if sample['name'] in CHOICES and sample['side'] == frame.side]
            self._round_hand, self._round_poses = hand, poses
            self._reset_recognition()
            self._capture_started = False
            self.game.start(now)
            self.choices.set('You (round): --     Robot: Random move selected; awaiting reveal')
            self.status.set('Get ready: 3')
        except Exception as exc:
            self.status.set(str(exc))

    def stop(self, message=None):
        self._restart_requested = False
        active = self.game.phase in _ROUND_ACTIVE
        if message is None:
            message = ('Round stopped; not scored' if active else
                       'Game stopped; completed scores retained')
        if self._motion_token is not None:
            self.controller.stop_recovery()
        if active:
            self.game.cancel(message)
        self._motion_token = None
        self._return_at = None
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
        if (not self._closed and self.is_visible() and (self._restart_requested or self._round_busy())
                and not focus_in_window(self.top)):
            message = 'Window lost focus; return motion stopped, scores retained' if self.game.phase == 'result' else (
                'Window lost focus; round stopped, not scored'
            )
            self.stop(message)

    def release_hand(self):
        self.stop()
        if self.tracker is not None:
            if hasattr(self.tracker, 'suspend'):
                self.tracker.suspend()
            else:
                self.tracker.stop()
        self._image = self._image_size = self._image_sequence = None
        self._preview_size = None
        self.canvas.delete('all')
        self.camera_status.set('Camera stopped')

    def reset_scores(self):
        if self._round_busy():
            return
        self.game.reset_scores()
        self._render_scores()

    def _render_scores(self):
        score = self.game.scores
        self.score.set(f'You {score["player"]}  :  {score["robot"]} Robot    Draws {score["draw"]}')

    def _refresh_ready(self, now):
        if now < self._next_ready:
            return
        self._next_ready = now + .75
        state, message, hand = self.controller.snapshot()
        if state != 'connected' or hand is None:
            self.readiness.set('Connect the hand first' if state == 'disconnected' else message)
            return
        try:
            load_game_poses(hand, self.settings_path)
            self.readiness.set('Rock / Paper / Scissors poses and limits are ready')
        except Exception as exc:
            self.readiness.set(f'{exc}; review and save in 02 Joints and poses')

    def tick(self, frame, now):
        """Advance one UI observation; motion requests happen only once per round."""
        self._try_restart()
        # Preview is independent of round eligibility, including restart waits.
        fresh = self._fresh(frame, now)
        raw = None
        if fresh:
            try:
                raw = classify_game_gesture(frame, self.samples)
                self.preview_match = preview_gesture(frame, raw)
            except (ValueError, TypeError):
                self.preview_match = None
            if self.preview_match is not None:
                self.live_gesture.set(f'Current gesture: {self.preview_match.label}({self.preview_match.similarity:.0%})')
            else:
                self.live_gesture.set('Current gesture: Unknown')
        else:
            self.preview_match = None
            self.live_gesture.set('Current gesture: Waiting for a clear single-hand image')
        if self._restart_requested:
            return
        # Keep the worker's concrete fault before checking generic connection state.
        if self._motion_token is not None:
            result = self.controller.game_pose_result(self._motion_token)
            if result is not None:
                self._motion_token = None
                if self.game.phase == 'result':
                    message = 'Returned to default pose' if result['success'] else 'Failed to return to default pose: ' + result['message']
                    self.status.set(f'{self.game.message} {message}')
                elif not result['success']:
                    self.stop('Robot move failed; this round is not scored: ' + result['message'])
                    return
                else:
                    self.game.complete(True)
                    if self.game.phase == 'result':
                        self._show_result(now)
        if self._return_at is not None and now >= self._return_at:
            self._return_at = None
            try:
                state, _, hand = self.controller.snapshot()
                if state != 'connected' or hand is not self._round_hand:
                    raise ValueError('Robot connection changed')
                self._motion_token = self.controller.move_game_pose()
                self.status.set(f'{self.game.message} Returning to default pose...')
            except Exception as exc:
                self.status.set(f'{self.game.message} Failed to return to default pose: {exc}')
        if self.game.phase in _ROUND_ACTIVE:
            state, _, hand = self.controller.snapshot()
            own_motion = state == 'recovering' and self._motion_token is not None
            if not own_motion and (state != 'connected' or hand is not self._round_hand):
                self.stop('Connection changed; round cancelled, not scored')
                return
        if self.game.phase in ('countdown', 'waiting'):
            if now >= self.game.deadline:
                self.stop('Could not recognize Rock, Paper, or Scissors. This round is cancelled and not scored.')
                return
            # Require stability entirely after the countdown, not an old held label.
            if now >= self.game.reveal_at and not self._capture_started:
                self.stabilizer.reset()
                self.match, self._sequence = None, None
                self._capture_started = True
        if not fresh:
            self.stabilizer.reset()
            self.match, self._sequence = None, None
        elif frame.sequence != self._sequence:
            self._sequence = frame.sequence
            try:
                if (self.game.phase in ('countdown', 'waiting')
                        and frame.timestamp < self.game.reveal_at):
                    raw = None
                self.match = self.stabilizer.update(raw, frame.timestamp)
            except (ValueError, TypeError):
                self._reset_recognition()
        if self.game.phase in ('countdown', 'waiting'):
            robot = self.game.take_robot_move(now)
            if robot is not None:
                try:
                    current = load_game_poses(self._round_hand, self.settings_path)
                    if current != self._round_poses:
                        raise ValueError('Pose records changed. Start again')
                    self._motion_token = self.controller.move_game_pose(current[robot])
                except Exception as exc:
                    self.stop(f'Move failed; not scored: {exc}')
                    return
                self.choices.set(f'You (round): Waiting to lock     Robot (random): {_CHOICE_LABELS[robot]}')
            self.game.update(now, self.match.label if fresh and self.match else None,
                             frame.timestamp if fresh else None)
            if self.game.human is not None:
                self.choices.set(f'You (round): {_CHOICE_LABELS[self.game.human]}     '
                                 f'Robot (random): {_CHOICE_LABELS[self.game.robot]}')
            if self.game.phase == 'result':
                self._show_result(now)
            elif self.game.phase == 'moving':
                self.status.set(f'Your move is locked: {_CHOICE_LABELS[self.game.human]}. Waiting for the robot to finish...')
            elif self.game.phase == 'countdown':
                self.status.set(f'Get ready: {max(1, math.ceil(self.game.reveal_at - now))}')
            elif self.game.phase == 'waiting':
                self.status.set(f"""Go! Hold Rock/Paper/Scissors steady ({max(0, math.ceil(self.game.deadline - now))} seconds left)""")
            elif self.game.phase == 'cancelled':
                self.stop('Could not recognize Rock, Paper, or Scissors. This round is cancelled and not scored.')

    def _show_result(self, now):
        self.status.set(self.game.message)
        self._render_scores()
        self._return_at = now + _RESULT_PAUSE_S

    def _preview(self, frame, now):
        size = (max(1, self.canvas.winfo_width()), max(1, self.canvas.winfo_height()))
        if frame is not None and frame.rgb is not None and (
                frame.sequence != self._image_sequence or size != self._preview_size):
            try:
                from PIL import Image, ImageTk
                image = Image.fromarray(frame.rgb)
                scale = min(size[0] / image.width, size[1] / image.height)
                image = image.resize(tuple(max(1, round(n * scale)) for n in image.size),
                                     Image.Resampling.BILINEAR)
                self._image = ImageTk.PhotoImage(image, master=self)
                self._image_size = image.size
                self.canvas.delete('all')
                self.canvas.create_image(self.canvas.winfo_width() / 2, self.canvas.winfo_height() / 2, image=self._image)
                self._image_sequence = frame.sequence
                self._preview_size = size
            except Exception as exc:
                self.camera_status.set(f'Image display failed: {exc}')
        if self._fresh(frame, now) and frame.sequence == self._image_sequence:
            draw_gesture(self.canvas, frame, self.preview_match, self._image_size)
        else:
            self.canvas.delete('gesture')

    def refresh(self):
        if self._closed:
            return
        if self.is_visible():
            now = monotonic()
            self._refresh_ready(now)
            frame, message = self.tracker.snapshot() if self.tracker else (None, 'Camera not started')
            self.camera_status.set(message)
            self.tick(frame, now)
            self._preview(frame, now)
            active = self._round_busy()
            self.start_button.configure(state='normal', text='Restart round' if active or self._restart_requested
                                        or self.game.phase != 'idle' else 'Start round')
            self.reset_button.configure(state='disabled' if active else 'normal')
            running = self.tracker is not None and self.tracker.running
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
