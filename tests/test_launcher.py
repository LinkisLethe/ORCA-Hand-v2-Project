import threading
from pathlib import Path
from unittest.mock import Mock

import pytest

from orca_core.launcher import ConnectionController, LauncherWindow
from orca_core.hardware.motor_factory import create_mock_motor_client
from tests.test_limit_debug import settings_path


def fake_hand():
    hand = Mock()
    hand.config.type = 'right'
    hand.connect.return_value = (True, 'connected')
    hand.disconnect.return_value = (True, 'disconnected')
    hand.motor_client.motor_type = 'sts3215'
    hand.motor_client.motor_ids = [2]
    return hand


def test_connection_is_read_only_and_owned_until_close():
    hand = fake_hand()
    factory = Mock(return_value=hand)
    controller = ConnectionController(factory)
    controller._connect('example.yaml')
    assert controller.snapshot()[0] == 'connected'
    factory.assert_called_once_with(config_path='example.yaml', engage_feedback=False, engage_sensors=False)
    hand.connect.assert_called_once_with(interactive=False)
    hand.enable_torque.assert_not_called()
    hand.init_joints.assert_not_called()
    hand.set_joint_positions.assert_not_called()
    controller.close()
    hand.disconnect.assert_called_once()
    assert controller.snapshot()[0] == 'closed'


def test_connection_failure_closes_partial_client_and_exposes_error():
    hand = fake_hand()
    hand.connect.return_value = (False, 'test serial error')
    controller = ConnectionController(lambda **kwargs: hand)
    controller._connect(None)
    assert controller.snapshot()[:2] == ('error', 'test serial error')
    hand.disconnect.assert_called_once()


def test_wrong_family_does_not_open_sts_debug():
    hand = fake_hand()
    hand.motor_client.motor_type = 'feetech'
    controller = ConnectionController(lambda **kwargs: hand)
    controller._connect(None)
    assert controller.snapshot()[0] == 'error'
    assert 'STS3215' in controller.snapshot()[1]
    hand.disconnect.assert_called_once()


def test_left_hand_config_is_rejected_before_connection():
    hand = fake_hand()
    hand.config.type = 'left'
    controller = ConnectionController(lambda **kwargs: hand)
    controller._connect(None)
    assert controller.snapshot()[0] == 'error'
    assert 'right hand' in controller.snapshot()[1]
    hand.connect.assert_not_called()


def test_closing_while_connecting_cleans_late_result():
    entered, release, disconnected = threading.Event(), threading.Event(), threading.Event()
    hand = fake_hand()
    def connect(**kwargs):
        entered.set()
        assert release.wait(2)
        return True, 'connected'
    hand.connect.side_effect = connect
    hand.disconnect.side_effect = lambda: disconnected.set()
    controller = ConnectionController(lambda **kwargs: hand)
    assert controller.connect(None)
    assert entered.wait(2)
    assert not controller.connect(None)
    controller.close()
    release.set()
    assert disconnected.wait(2)
    assert controller.snapshot()[0] == 'closed'
    assert controller.hand is None


@pytest.fixture
def launcher(settings_path):
    import tkinter as tk
    try:
        root = tk.Tk()
    except tk.TclError:
        pytest.skip('Tk display unavailable')
    root.withdraw()
    controller = ConnectionController(Mock(side_effect=AssertionError('No hardware expected')))
    window = LauncherWindow(root, settings_path, controller)
    yield window
    window.close()


def test_home_starts_ready_for_hardware_without_connecting(launcher):
    assert launcher.debug_enabled.get()
    assert launcher.controller.snapshot()[0] == 'disconnected'
    assert launcher.panel is None
    assert str(launcher.config_entry['state']) == 'normal'
    assert 'Connect' in launcher.start_button['text']
    launcher.controller.factory.assert_not_called()


def connect_test_hand(launcher):
    hand = fake_hand()
    hand.motor_client = create_mock_motor_client('sts3215', [2], 'mock', 1_000_000)
    hand.motor_client.connect()
    hand.disconnect.side_effect = hand.motor_client.disconnect
    launcher.controller.factory.return_value = hand
    launcher.controller.factory.side_effect = None
    launcher.controller._connect('example.yaml')


def test_connected_home_reuses_one_live_panel(launcher):
    connect_test_hand(launcher)
    launcher.start()
    panel = launcher.panel
    assert not panel.session.demo
    assert panel.sampler is not None
    launcher.start()
    assert launcher.panel is panel
    assert launcher.controller.factory.call_count == 1


def test_home_debug_toggle_updates_active_panel_and_disk(launcher):
    connect_test_hand(launcher)
    launcher.start()
    launcher.debug_enabled.set(False)
    launcher._toggle_debug()
    assert not launcher.panel.session.enabled
    assert not launcher.panel.enabled.get()
    launcher.debug_enabled.set(True)
    launcher._toggle_debug()
    assert launcher.panel.session.enabled


def test_home_references_history_help_are_offline(launcher):
    launcher.config_path.set('chosen.yaml')
    launcher.show_references()
    assert launcher.active_page == 'references'
    assert len(launcher.reference_tree.get_children()) == 32
    launcher.show_history()
    assert launcher.active_page == 'history'
    launcher.show_help()
    assert launcher.active_page == 'help'
    launcher.show_home()
    assert launcher.active_page == 'home'
    assert launcher.config_path.get() == 'chosen.yaml'
    launcher.controller.factory.assert_not_called()
    assert len([child for child in launcher.root.winfo_children()
                if child.winfo_class() == 'Toplevel']) == 0


def test_nonexistent_config_is_reported_without_connection(launcher):
    launcher.config_path.set('nonexistent/config.yaml')
    launcher.start()
    assert 'does not exist' in launcher.status.get()
    launcher.controller.factory.assert_not_called()


def test_vision_page_is_embedded_and_does_not_open_camera_or_motor(launcher):
    source = Path(__file__).resolve().parents[1] / 'vision_teleop.json'
    (launcher.settings_path.parent / source.name).write_text(source.read_text(encoding='utf-8'), encoding='utf-8')
    upstream = source.with_name('upstream_teleop.json')
    (launcher.settings_path.parent / upstream.name).write_text(upstream.read_text(encoding='utf-8'), encoding='utf-8')
    launcher.show_vision()
    assert launcher.active_page == 'vision'
    page = launcher.vision_page
    assert page is not None
    assert not page.tracker.running
    assert page.follower is None
    assert len(page.table.get_children()) == 16
    launcher.show_home()
    launcher.show_vision()
    assert launcher.vision_page is page
    launcher.controller.factory.assert_not_called()
    assert not any(child.winfo_class() == 'Toplevel' for child in launcher.root.winfo_children())


def test_joint_controls_are_named_and_embedded_without_hardware(launcher):
    assert set(launcher.nav_buttons) == {'home', 'joints', 'references', 'vision'}
    launcher.show_joints()
    page = launcher.joint_page
    assert launcher.active_page == 'joints'
    assert len(page.buttons) == 17
    assert 'wrist' in page.buttons
    assert page.worker is None
    assert all('ID' not in button['text'] for button in page.buttons.values())
    assert str(page.arm_button['state']) == 'disabled'
    launcher.show_home()
    launcher.show_joints()
    assert launcher.joint_page is page
    launcher.controller.factory.assert_not_called()
    assert not any(child.winfo_class() == 'Toplevel' for child in launcher.root.winfo_children())


def test_select_all_skips_locked_wrist_and_updates_after_configuration_change(launcher):
    import json
    from types import SimpleNamespace
    source = Path(__file__).resolve().parents[1] / 'vision_teleop.json'
    path = launcher.settings_path.parent / source.name
    settings = json.loads(source.read_text(encoding='utf-8'))
    settings['manual_wrist'] = {'confirmed': False, 'joint_limits_deg': None}
    path.write_text(json.dumps(settings), encoding='utf-8')
    launcher.show_joints()
    page = launcher.joint_page
    hand = SimpleNamespace(config=SimpleNamespace(joint_to_motor_map={'index_mcp': 2, 'wrist': 1}))
    page.hand_provider = lambda: ('connected', '', hand)
    page.select_all(True)
    page.refresh()
    assert page.selected() == ['index_mcp']
    assert str(page.buttons['wrist']['state']) == 'disabled'
    settings['manual_wrist'] = {'confirmed': True, 'joint_limits_deg': [-80, 80]}
    path.write_text(json.dumps(settings), encoding='utf-8')
    page.select_all(True)
    assert set(page.selected()) == {'index_mcp', 'wrist'}
    settings['manual_wrist']['confirmed'] = False
    path.write_text(json.dumps(settings), encoding='utf-8')
    page.refresh()
    assert page.selected() == ['index_mcp']
    assert page.worker is None


def test_switching_control_pages_finishes_previous_controller(launcher):
    launcher.show_joints()
    page = launcher.joint_page
    page.release_hand = Mock()
    launcher.show_home()
    page.release_hand.assert_called_once()


def test_joint_dock_stays_visible_at_minimum_window_size(launcher):
    launcher.show_joints()
    page = launcher.joint_page
    for selection in page.selections.values():
        selection.set(True)
    page.selection_changed()
    width, height = launcher.root.minsize()
    launcher.root.geometry(f'{width}x{height}')
    launcher.root.deiconify()
    launcher.root.update()
    for button in (page.arm_button, page.minus, page.plus, page.stop_button):
        assert button.winfo_ismapped()
        assert button.winfo_width() >= button.winfo_reqwidth()
        assert button.winfo_rooty() + button.winfo_height() <= launcher.root.winfo_rooty() + height
    assert page.plus.winfo_rootx() + page.plus.winfo_width() <= page.stop_button.winfo_rootx()


def test_shutdown_cleans_connection_even_when_camera_cleanup_fails(launcher):
    vision, joints, controller = Mock(), Mock(), launcher.controller
    launcher.vision_page, launcher.joint_page = vision, joints
    vision.close.side_effect = RuntimeError('camera shutdown failure')
    launcher.close()
    vision.close.assert_called_once()
    joints.close.assert_called_once()
    assert controller.snapshot()[0] == 'closed'
    assert launcher._closed
    launcher.close()
    vision.close.assert_called_once()
