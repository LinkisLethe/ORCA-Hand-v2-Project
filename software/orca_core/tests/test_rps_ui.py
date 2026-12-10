"""Game-to-camera/motion integration with no real camera or motor bus."""
from dataclasses import replace
from types import SimpleNamespace
import tkinter as tk
from unittest.mock import Mock

import pytest

from orca_core.vision import rps_ui
from orca_core.vision.rps_game import RPSGame
from orca_core.vision.tracking import Frame
from tests.test_gestures import hand as skeleton


@pytest.fixture(scope='module')
def root():
    window = tk.Tk()
    window.withdraw()
    yield window
    window.destroy()


class Controller:
    def __init__(self):
        self.hand = object()
        self.state = 'connected'
        self.calls = []
        self.results = {}
        self.stops = 0

    def snapshot(self):
        return self.state, self.state, self.hand if self.state == 'connected' else None

    def move_game_pose(self, pose_id=None):
        self.calls.append(pose_id)
        self.state = 'recovering'
        return len(self.calls)

    def game_pose_result(self, token):
        return self.results.get(token)

    def stop_recovery(self):
        self.stops += 1


@pytest.fixture
def page(root, tmp_path, monkeypatch):
    now = [100.0]
    monkeypatch.setattr(rps_ui, 'monotonic', lambda: now[0])
    monkeypatch.setattr(rps_ui, 'load_game_poses', lambda *a: dict(Rock='r', Paper='p', Scissors='s'))
    controller = Controller()
    tracker = SimpleNamespace(settings={'frame_timeout_s': .5, 'min_confidence': .8}, running=False,
                              snapshot=lambda: (frame(0, now[0]), 'test'), start=Mock(), suspend=Mock())
    view = rps_ui.RPSPage(root, tmp_path / 'vision_teleop.json', controller, lambda: tracker,
                         lambda n: n, is_visible=lambda: True)
    view.game = RPSGame(choose=lambda options: 'Scissors')
    view.on_show()
    yield view, controller, tracker, now
    view.close()
    view.destroy()


def frame(sequence, stamp, points=None):
    return Frame(sequence, stamp, None, None, 'Right', .99, 'test',
                 skeleton() if points is None else points, None)


def lock_player(view, now):
    for i, offset in enumerate((3.0, 3.15, 3.3)):
        now[0] = 100 + offset
        view.tick(frame(i + 10, now[0]), now[0])


def test_one_throw_one_score_and_one_return_to_default_per_round(page):
    view, controller, tracker, now = page
    tracker.start.assert_called_once_with(0, 'Right')
    assert controller.calls == []
    view.start_round()
    assert view.game.robot == 'Scissors'
    assert 'Scissors' not in view.choices.get()
    for i in range(3):
        now[0] = 100 + i
        view.tick(frame(i, now[0]), now[0])
    assert controller.calls == ['s']
    assert view.game.human is None
    lock_player(view, now)
    assert controller.calls == ['s']
    assert view.game.scores == dict(player=0, robot=0, draw=0)
    for _ in range(4):
        view.tick(frame(12, now[0]), now[0])
    assert controller.calls == ['s']
    controller.results[1] = dict(success=True, message='done')
    controller.state = 'connected'
    view.tick(None, now[0])
    view.tick(None, now[0])
    assert view.game.scores == dict(player=1, robot=0, draw=0)
    assert 'You win' in view.status.get()
    assert controller.calls == ['s']
    now[0] += 1
    view.tick(None, now[0])
    assert controller.calls == ['s', None]
    controller.results[2] = dict(success=True, message='default reached')
    controller.state = 'connected'
    view.tick(None, now[0])
    view.tick(None, now[0])
    assert controller.calls == ['s', None]
    assert view.game.scores == dict(player=1, robot=0, draw=0)
    assert 'Returned to default pose' in view.status.get()


def test_old_countdown_label_cannot_lock_human_choice(page):
    view, controller, _, now = page
    view.start_round()
    for i, stamp in enumerate((100.1, 100.3, 100.5)):
        view.tick(frame(i, stamp), stamp)
    assert controller.calls == []
    # At reveal a slightly delayed pre-reveal camera frame is still rejected.
    view.tick(frame(4, 102.95), 103.0)
    view.tick(frame(4, 102.95), 103.3)
    assert controller.calls == ['s']
    assert view.game.human is None and sum(view.game.scores.values()) == 0


def test_unknown_timeout_stops_committed_throw_without_scoring(page):
    view, controller, _, now = page
    view.start_round()
    for i in range(9):
        now[0] = 100 + i
        view.tick(None, now[0])
    assert view.game.phase == 'cancelled'
    assert controller.calls == ['s'] and controller.stops == 1
    assert sum(view.game.scores.values()) == 0


@pytest.mark.parametrize('action', ['release_hand', 'escape', 'focus'])
def test_stop_or_navigation_cancels_owned_motion_and_ignores_late_success(page, action, monkeypatch):
    view, controller, tracker, now = page
    view.start_round()
    lock_player(view, now)
    assert controller.calls == ['s']
    if action == 'focus':
        monkeypatch.setattr(rps_ui, 'focus_in_window', lambda top: False)
        view._check_focus()
    else:
        getattr(view, action)()
    assert controller.stops == 1
    controller.results[1] = dict(success=True, message='late success')
    view.tick(None, now[0])
    assert view.game.phase == 'cancelled'
    assert sum(view.game.scores.values()) == 0
    if action == 'release_hand':
        tracker.suspend.assert_called_once()


def test_motion_failure_and_connection_change_do_not_score(page):
    view, controller, _, now = page
    view.start_round()
    controller.hand = object()
    view.tick(frame(1, 101), 101)
    assert view.game.phase == 'cancelled' and controller.calls == []
    now[0] = 100
    view.start_round()
    lock_player(view, now)
    controller.results[1] = dict(success=False, message='motor stopped early')
    controller.state = 'error'
    view.tick(None, now[0])
    assert sum(view.game.scores.values()) == 0
    assert 'not scored' in view.status.get()


def test_missing_pose_or_corrupt_visual_samples_block_round(page, monkeypatch):
    view, controller, _, now = page
    def invalid(*args):
        raise ValueError('missing Scissors')
    monkeypatch.setattr(rps_ui, 'load_game_poses', invalid)
    view.start_round()
    assert view.game.phase == 'idle' and controller.calls == []
    assert 'missing Scissors' in view.status.get()


def test_changed_pose_mapping_before_dispatch_never_moves(page, monkeypatch):
    view, controller, _, now = page
    view.start_round()
    monkeypatch.setattr(rps_ui, 'load_game_poses', lambda *a: dict(Rock='r2', Paper='p', Scissors='s'))
    lock_player(view, now)
    assert controller.calls == []
    assert sum(view.game.scores.values()) == 0
    assert 'not scored' in view.status.get()


def test_unrelated_controller_motion_is_not_stopped_by_idle_game_page(page):
    view, controller, _, _ = page
    controller.state = 'recovering'
    view.release_hand()
    assert controller.stops == 0


def test_restart_during_countdown_resets_timer_and_preserves_score(page):
    view, controller, _, now = page
    view.game.scores['player'] = 2
    view.start_round()
    now[0] = 102
    view.start_round()
    assert view.game.phase == 'countdown' and view.game.reveal_at == 105
    assert view.game.scores['player'] == 2 and controller.calls == []


def test_restart_during_motion_waits_for_stop_and_ignores_old_result(page):
    view, controller, _, now = page
    view.start_round()
    lock_player(view, now)
    view.start_round()
    view.start_round()  # repeated clicks do not queue multiple rounds
    assert controller.stops == 1 and view._restart_requested
    assert controller.calls == ['s']
    controller.results[1] = dict(success=True, message='old result')
    view.tick(None, now[0])
    assert sum(view.game.scores.values()) == 0
    controller.state = 'connected'
    now[0] += 1
    view.tick(frame(50, now[0]), now[0])
    assert view.game.phase == 'countdown' and not view._restart_requested
    assert view._motion_token is None and controller.calls == ['s']
    assert sum(view.game.scores.values()) == 0


def test_restart_without_hand_waits_and_stop_cancels_request(page):
    view, controller, tracker, now = page
    tracker.snapshot = lambda: (None, 'no hand')
    view.start_round()
    assert view._restart_requested
    view.refresh()
    assert not view.start_button.instate(['disabled'])
    view.stop()
    tracker.snapshot = lambda: (frame(50, now[0]), 'live')
    view.tick(frame(50, now[0]), now[0])
    assert not view._restart_requested and controller.calls == []


@pytest.mark.parametrize('camera_model', [True, False])
def test_open_palm_with_naturally_bent_thumb_is_paper(page, camera_model):
    view, controller, _, now = page
    view.start_round()
    for i, t in enumerate((103., 103.15, 103.3)):
        observation = frame(i + 10, t, skeleton((0, 1, 2, 3), thumb=False))
        if camera_model:
            observation = replace(observation, gesture='Open_Palm', gesture_score=.92)
        view.tick(observation, t)
    assert view.game.human == 'Paper'
    assert controller.calls == ['s']
    assert sum(view.game.scores.values()) == 0


def test_expired_round_never_dispatches_after_ui_delay(page):
    view, controller, _, now = page
    view.start_round()
    now[0] = view.game.deadline
    view.tick(frame(1, now[0]), now[0])
    assert controller.calls == []
    assert view.game.phase == 'cancelled'


def test_motion_error_preserves_specific_reason(page):
    view, controller, _, now = page
    view.start_round()
    lock_player(view, now)
    controller.results[1] = dict(success=False, message='Motor 5: read failed')
    controller.state = 'error'
    view.tick(None, now[0])
    assert 'Motor 5: read failed' in view.status.get()
    assert view.game.phase == 'cancelled'


def test_connection_loss_while_waiting_for_robot_cancels_round(page):
    view, controller, _, now = page
    view.start_round()
    lock_player(view, now)
    controller.state = 'disconnected'
    view.tick(None, now[0])
    assert view.game.phase == 'cancelled'
    assert controller.stops == 1 and sum(view.game.scores.values()) == 0


def test_preview_labels_show_immediately_before_and_during_countdown(page):
    view, controller, _, now = page
    observation = replace(frame(1, 100), image_landmarks=tuple((.5, .5) for _ in range(21)))
    view.tick(observation, 100)
    assert 'Rock' in view.live_gesture.get()
    assert view.preview_match.label == 'Rock'
    view._image_sequence, view._image_size = 1, (640, 480)
    view._preview(observation, 100)
    assert any(view.canvas.itemcget(item, 'text') == 'Rock' for item in view.canvas.find_withtag('gesture')
               if view.canvas.type(item) == 'text')
    assert controller.calls == []
    view.start_round()
    view.tick(replace(frame(2, 101), gesture='Victory', gesture_score=.95), 101)
    assert 'Scissors' in view.live_gesture.get()
    assert view.game.human is None and view.match is None
    assert controller.calls == []
    view.tick(replace(frame(3, 101.1), gesture='Open_Palm', gesture_score=.95), 101.1)
    assert view.preview_match.label == 'Paper'
    assert view.game.human is None and sum(view.game.scores.values()) == 0
    view.tick(frame(3, 101.1), 101.9)
    assert view.preview_match is None and 'Waiting' in view.live_gesture.get()


def test_non_game_pretrained_gesture_is_displayed_but_not_reclassified_as_rock(page):
    view, controller, _, now = page
    view.start_round()
    for i, stamp in enumerate((103., 103.15, 103.3)):
        view.tick(replace(frame(i, stamp), gesture='Thumb_Up', gesture_score=.95), stamp)
    assert 'Thumb Up' in view.live_gesture.get()
    assert controller.calls == ['s']  # Its own committed random move.
    assert view.game.human is None and sum(view.game.scores.values()) == 0


def test_robot_finishing_before_capture_waits_for_player_and_scores_once(page):
    view, controller, _, now = page
    view.start_round()
    now[0] = 102
    view.tick(None, now[0])
    assert controller.calls == ['s'] and view.game.human is None
    controller.results[1] = dict(success=True, message='done early')
    controller.state = 'connected'
    view.tick(frame(2, 102.1), 102.1)
    assert view.game.phase == 'countdown'
    assert view._return_at is None and sum(view.game.scores.values()) == 0
    lock_player(view, now)
    assert view.game.phase == 'result' and view.game.scores['player'] == 1
    assert view._return_at == pytest.approx(103.9)
    view.tick(frame(20, 103.4), 103.4)
    assert view.game.scores['player'] == 1 and controller.calls == ['s']


def test_stop_during_early_throw_cancels_before_player_is_locked(page):
    view, controller, _, now = page
    view.start_round()
    view.tick(None, 102)
    assert controller.calls == ['s'] and view.game.human is None
    view.stop()
    assert controller.stops == 1
    controller.results[1] = dict(success=True, message='late')
    controller.state = 'connected'
    lock_player(view, now)
    assert view.game.phase == 'cancelled' and sum(view.game.scores.values()) == 0
