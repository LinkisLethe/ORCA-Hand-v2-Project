"""Game navigation shares the camera and relinquishes active motion ownership."""
from pathlib import Path
import tkinter as tk
from unittest.mock import Mock

import pytest

from orca_core.launcher import ConnectionController, LauncherWindow
from orca_core.vision.tracking import load_settings


ROOT = Path(__file__).resolve().parents[1]


class Tracker:
    def __init__(self):
        self.settings = load_settings(ROOT / 'vision_teleop.json')
        self.running = False
        self.events = []

    def start(self, index=0, side='Right'):
        assert not self.running, 'Two pages attempted to open the same camera'
        self.running = True
        self.events.append(('start', index, side))

    def suspend(self):
        self.running = False
        self.events.append(('suspend',))

    def stop(self):
        self.running = False
        self.events.append(('stop',))

    def preload(self):
        self.events.append(('preload',))

    def snapshot(self):
        return None, 'Mock camera'


@pytest.fixture(scope='module')
def gui_root():
    root = tk.Tk()
    root.withdraw()
    yield root
    root.destroy()


@pytest.fixture
def desk(gui_root, monkeypatch):
    from orca_core.vision import upstream
    monkeypatch.setenv('ORCA_LANGUAGE', 'zh_CN')
    tracker = Tracker()
    factory = Mock(return_value=tracker)
    monkeypatch.setattr(upstream, 'create_tracker', factory)
    child = tk.Toplevel(gui_root)
    child.withdraw()
    controller = ConnectionController(Mock(side_effect=AssertionError('No hardware expected')))
    window = LauncherWindow(child, ROOT / 'servo_debug.json', controller,
                            preload_vision=False, auto_connect=False)
    yield window, tracker, factory
    window.close()
    controller.factory.assert_not_called()


def test_game_navigation_opens_camera_without_motion_and_late_preload_reuses_it(desk):
    window, tracker, factory = desk
    assert window.nav_buttons['game']['text'] == '03   Rock Paper Scissors'
    window.nav_buttons['game'].invoke()
    assert window.active_page == 'game'
    assert window.game_page.tracker is tracker
    assert window.game_page.game.phase == 'idle'
    assert window.controller.snapshot()[0] == 'disconnected'
    assert tracker.events == [('start', 0, 'Right')]
    window._preload_vision()
    factory.assert_called_once()
    assert tracker.events == [('start', 0, 'Right')]


def test_game_and_tracking_switch_camera_ownership_in_both_directions(desk):
    window, tracker, factory = desk
    window.show_game()
    window.show_vision()
    assert window.active_page == 'vision', window.status.get()
    assert window.vision_page.tracker is tracker
    assert window._vision_tracker is None
    assert tracker.events == [('start', 0, 'Right'), ('suspend',), ('start', 0, 'Right')]
    window.show_game()
    assert window.game_page.tracker is tracker
    assert tracker.events[-2:] == [('suspend',), ('start', 0, 'Right')]
    factory.assert_called_once()
    assert window.vision_page.follower is None


def test_repeated_camera_page_switches_keep_models_but_toggle_capture(desk):
    window, tracker, factory = desk
    window._preload_vision()
    assert tracker.events == [('preload',)]
    for _ in range(3):
        window.show_vision()
        window.show_game()
    assert tracker.events.count(('preload',)) == 1
    assert tracker.events.count(('start', 0, 'Right')) == 6
    assert tracker.events.count(('suspend',)) == 5
    assert ('stop',) not in tracker.events
    factory.assert_called_once()
    window.show_home()
    assert tracker.events[-1] == ('suspend',)
    window.show_game()
    assert tracker.events[-1] == ('start', 0, 'Right')


def test_game_provider_uses_replacement_tracker_after_vision_reload(desk):
    window, tracker, _ = desk
    window.show_game()
    window.show_vision()
    tracker.stop()
    replacement = Tracker()
    window.vision_page.tracker = replacement
    window.show_game()
    assert window.game_page.tracker is replacement
    assert replacement.running and not tracker.running


def test_leaving_game_cancels_round_and_pose_before_another_page(desk):
    window, tracker, _ = desk
    window.show_game()
    page = window.game_page
    page.game.start(100)
    page._motion_token = 'test-token'
    window.controller.stop_recovery = Mock()
    window.show_home()
    assert page.game.phase == 'cancelled'
    assert page._motion_token is None
    assert not tracker.running
    window.controller.stop_recovery.assert_called_once()
    assert page.game.scores == {'player': 0, 'robot': 0, 'draw': 0}


def test_disconnect_releases_game_before_controller(desk):
    window, _, _ = desk
    window.show_game()
    events = []
    window.game_page.release_hand = Mock(side_effect=lambda: events.append('game'))
    window.controller.disconnect = Mock(side_effect=lambda: events.append('disconnect'))
    window.disconnect()
    assert events == ['game', 'disconnect']


def test_close_cancels_game_before_tracker_stop_and_connection_cleanup(desk):
    window, tracker, _ = desk
    window.show_game()
    events = []
    close_game = window.game_page.close
    close_controller = window.controller.close
    window.game_page.close = Mock(side_effect=lambda: (events.append('game'), close_game()))
    tracker.stop = Mock(side_effect=lambda: events.append('camera'))
    window.controller.close = Mock(side_effect=lambda: (events.append('controller'), close_controller()))
    window.close()
    assert events == ['game', 'camera', 'controller']


def test_entering_game_closes_observation_panel(desk):
    window, _, _ = desk
    panel = Mock(_closed=False)
    window.panel = panel
    window.show_game()
    panel.close.assert_called_once()
    window.panel = None
