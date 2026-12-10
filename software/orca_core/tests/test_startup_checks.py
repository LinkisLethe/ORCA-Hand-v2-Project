import json
import threading

from orca_core.launcher import ConnectionController
from orca_core.startup_checks import check_motion_settings
from tests.test_launcher import fake_hand, launcher, connect_test_hand
from tests.test_limit_debug import settings_path
from tests.test_vision import settings


def test_close_waits_for_inflight_disconnect():
    entered, release, finished = threading.Event(), threading.Event(), threading.Event()
    hand = fake_hand()
    def disconnect():
        entered.set()
        assert release.wait(3)
        return True, 'disconnected'
    hand.disconnect.side_effect = disconnect
    controller = ConnectionController(lambda **kwargs: hand)
    controller._connect(None)
    controller.disconnect()
    assert entered.wait(1)
    closer = threading.Thread(target=lambda: (controller.close(), finished.set()))
    try:
        closer.start()
        assert not finished.wait(0.05)
    finally:
        release.set()
        closer.join(timeout=3)
    assert finished.is_set()
    assert controller.snapshot()[0] == 'closed'
    hand.disconnect.assert_called_once()


def save_settings(tmp_path, settings):
    settings['tracker_backend'] = 'local'
    path = tmp_path / 'vision_teleop.json'
    path.write_text(json.dumps(settings), encoding='utf-8')
    return path


def test_ready_config_and_missing_motor_are_distinguished(tmp_path, settings):
    path = save_settings(tmp_path, settings)
    before = path.read_bytes()
    rows = check_motion_settings(path, [2])
    assert all(ready for _, ready, _ in rows)
    missing = check_motion_settings(path, [2, 3])
    assert sum(not ready for _, ready, _ in missing) == 2
    assert path.read_bytes() == before


def test_checks_do_not_claim_coverage_when_disconnected(tmp_path, settings):
    path = save_settings(tmp_path, settings)
    rows = check_motion_settings(path)
    assert sum(not ready for _, ready, _ in rows) == 2


def test_missing_settings_and_invalid_profiles_explained(tmp_path, settings):
    assert not check_motion_settings(tmp_path / 'missing.json')[0][1]
    settings['hardware']['confirmed'] = False
    settings['hardware']['load_protection']['2']['peak_current_ma'] = 10
    settings['hardware']['position_limits_counts']['2'] = [3000, 800]
    settings['hardware']['position_speed_counts_s'] = 0
    rows = check_motion_settings(save_settings(tmp_path, settings), [2])
    assert sum(not ready for _, ready, _ in rows) == 4


def test_readiness_page_is_embedded_and_read_only(launcher):
    launcher.show_readiness()
    assert launcher.active_page == 'readiness'
    launcher.controller.factory.assert_not_called()
    assert not any(child.winfo_class() == 'Toplevel' for child in launcher.root.winfo_children())


def test_disconnected_limits_status_does_not_claim_live_readiness(launcher):
    assert launcher.debug_enabled.get()
    assert launcher.controller.snapshot()[0] == 'disconnected'
    assert launcher.protection.get() == 'Disconnected'
    assert launcher.summary.get() == 'Connect the hand to check its motor limits.'
    launcher.controller.factory.assert_not_called()


def test_live_connection_cannot_select_an_unapplied_config(launcher, monkeypatch):
    connect_test_hand(launcher)
    launcher.root.after_cancel(launcher._after)
    launcher._poll()
    assert str(launcher.config_entry['state']) == 'disabled'
    assert str(launcher.browse_button['state']) == 'disabled'
    def unexpected_dialog(**kwargs):
        raise AssertionError('Cannot change config for live hand')
    monkeypatch.setattr('orca_core.launcher.filedialog.askopenfilename', unexpected_dialog)
    launcher._browse()
    assert 'Disconnect before' in launcher.status.get()
