from tests.test_commissioning import hand as raw_hand
import json
import threading
from pathlib import Path
from unittest.mock import Mock

import pytest

from orca_core.launcher import ConnectionController, LauncherWindow, DEFAULT_HAND_CONFIG
from orca_core.utils.tk_theme import ACCENT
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


def test_live_3d_uses_current_hand_and_stops_on_disconnect(launcher, monkeypatch):
    from orca_core import live_view
    hand = fake_hand()
    launcher.controller.hand = hand
    launcher.controller.state = 'connected'
    view = Mock(url='http://127.0.0.1:8098', error=None)
    create = Mock(return_value=view)
    browser = Mock()
    monkeypatch.setattr(live_view, 'LiveHandView', create)
    monkeypatch.setattr('orca_core.launcher.webbrowser.open', browser)
    launcher.toggle_live_view()
    create.assert_called_once_with(hand, launcher.settings_path)
    launcher._poll_live_view('connected')
    launcher._poll_live_view('connected')
    browser.assert_called_once_with(view.url)
    launcher.disconnect()
    view.close.assert_called_once()
    assert launcher.live_view is None


def test_camera_3d_previews_tracking_without_a_hand(launcher, monkeypatch):
    from orca_core import live_view
    view = Mock(url='http://127.0.0.1:8098', error=None)
    create = Mock(return_value=view)
    browser = Mock(return_value=True)
    monkeypatch.setattr(live_view, 'CameraHandView', create)
    monkeypatch.setattr('orca_core.vision.ui.webbrowser.open', browser)
    root = Path(__file__).resolve().parents[1]
    for name in ('vision_teleop.json', 'upstream_teleop.json'):
        (launcher.settings_path.parent / name).write_bytes((root / name).read_bytes())

    launcher.show_vision()
    page = launcher.vision_page
    page.camera_view_button.invoke()
    create.assert_called_once_with(page.settings_path)
    frame = Mock(targets={'index_mcp': 45.0}, confidence=0.99)
    page._refresh_camera_view(frame, True)
    assert view.targets == frame.targets
    assert view.url in page.camera_view_link.cget('text')
    page.camera_view_link.invoke()
    page._refresh_camera_view(frame, False)
    assert view.targets is None
    assert browser.call_count == 2
    assert page.follower is None
    launcher.controller.factory.assert_not_called()
    launcher.show_home()
    view.close.assert_called_once()


def test_joint_sliders_open_without_connecting_a_device(launcher, monkeypatch):
    from orca_core import live_view
    view = Mock(url='http://127.0.0.1:8099', error=None)
    create = Mock(return_value=view)
    browser = Mock()
    monkeypatch.setattr(live_view, 'JointSliderView', create)
    monkeypatch.setattr('orca_core.launcher.webbrowser.open', browser)

    launcher.joint_slider_button.invoke()
    create.assert_called_once_with(DEFAULT_HAND_CONFIG, launcher.settings_path)
    launcher._poll_joint_sliders()
    launcher._poll_joint_sliders()
    browser.assert_called_once_with(view.url)
    assert view.url in launcher.joint_slider_link.cget('text')
    launcher.controller.factory.assert_not_called()

    launcher.close()
    view.close.assert_called_once()


def test_connection_failure_closes_partial_client_and_exposes_error():
    hand = fake_hand()
    hand.connect.return_value = (False, 'test serial error')
    controller = ConnectionController(lambda **kwargs: hand)
    controller._connect(None)
    assert controller.snapshot()[:2] == ('error', 'test serial error')
    hand.disconnect.assert_called_once()


def test_empty_configuration_uses_sts_right_hand_defaults():
    factory = Mock(return_value=fake_hand())
    controller = ConnectionController(factory)
    try:
        controller._connect('')
        factory.assert_called_once_with(config_path=str(DEFAULT_HAND_CONFIG),
                                        engage_feedback=False, engage_sensors=False)
        assert controller.snapshot()[0] == 'connected'
    finally:
        controller.close()


def test_default_configuration_loads_offline_without_bundled_calibration(monkeypatch):
    from orca_core import hand_factory
    from orca_core.calibration import CalibrationResult

    monkeypatch.setattr(hand_factory, 'detect_hand', Mock(side_effect=AssertionError('No probing during load')))
    calibration_loader = Mock(return_value=CalibrationResult.empty(list(range(1, 18))))
    monkeypatch.setattr(CalibrationResult, 'from_calibration_path', calibration_loader)
    hand = hand_factory.load_hand(config_path=str(DEFAULT_HAND_CONFIG),
                                  engage_feedback=False, engage_sensors=False)
    assert hand.config.motor_type == 'sts3215'
    assert hand.config.control_mode == 'position'
    assert hand.config.port == 'auto'
    assert hand.config.baudrate == 1_000_000
    assert hand.config.type == 'right'
    assert hand.config.motor_ids == list(range(1, 18))
    assert hand.config.joint_to_motor_map['wrist'] == 1
    assert Path(calibration_loader.call_args.args[0]) == DEFAULT_HAND_CONFIG.with_name('calibration.yaml')
    assert not hand.is_connected()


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
def launcher(settings_path, monkeypatch, request):
    import tkinter as tk
    try:
        root = tk.Tk()
    except tk.TclError:
        pytest.skip('Tk display unavailable')
    root.withdraw()
    controller = ConnectionController(Mock(side_effect=AssertionError('No hardware expected')))
    from orca_core.vision.upstream import UpstreamTracker
    monkeypatch.setattr(UpstreamTracker, 'start', Mock())
    monkeypatch.setattr(UpstreamTracker, 'preload', Mock())
    window = LauncherWindow(root, settings_path, controller, preload_vision=False,
                            auto_connect=getattr(request, 'param', False))
    yield window
    window.close()


def test_reloaded_window_keeps_startup_auto_connect(monkeypatch):
    import sys
    from orca_core import launcher as desk

    root = Mock()
    window = Mock(reload_requested=False)
    create = Mock(return_value=window)
    monkeypatch.setenv('ORCA_RELOADED', '1')
    monkeypatch.setenv('ORCA_LANGUAGE', 'en_US')
    monkeypatch.setattr(sys, 'argv', ['orca'])
    monkeypatch.setattr(desk, 'enable_high_dpi', Mock())
    monkeypatch.setattr(desk.tk, 'Tk', Mock(return_value=root))
    monkeypatch.setattr(desk, 'LauncherWindow', create)
    monkeypatch.setattr('orca_core.utils.tk_lifecycle.run_window', Mock())
    assert desk.main() == 0
    create.assert_called_once_with(root, 'servo_debug.json')


@pytest.mark.parametrize('reloaded', [False, True])
@pytest.mark.parametrize('launcher', [True], indirect=True)
def test_startup_connects_once_and_does_not_reconnect_after_disconnect(launcher, monkeypatch, reloaded):
    if reloaded:
        monkeypatch.setenv('ORCA_RELOADED', '1')
    else:
        monkeypatch.delenv('ORCA_RELOADED', raising=False)
    launcher.controller.connect = Mock(return_value=True)
    launcher.root.update_idletasks()
    launcher.controller.connect.assert_called_once_with('')
    assert launcher._auto_connect_after is None
    launcher.disconnect()
    launcher.show_home()
    launcher._poll()
    launcher.root.update_idletasks()
    launcher.controller.connect.assert_called_once()
    launcher.controller.factory.assert_not_called()


@pytest.mark.parametrize('launcher', [True], indirect=True)
def test_closing_before_startup_cancels_auto_connection(launcher):
    launcher.controller.connect = Mock()
    launcher.close()
    assert launcher._auto_connect_after is None
    launcher.controller.connect.assert_not_called()


def test_reload_button_disconnects_and_requests_a_new_process(launcher):
    hand = fake_hand()
    launcher.controller.state, launcher.controller.hand = 'connected', hand

    launcher.reload_button.invoke()

    hand.disconnect.assert_called_once()
    assert launcher.controller.snapshot()[0] == 'closed'
    assert launcher.reload_requested is True


def test_reload_stops_if_torque_release_could_not_be_confirmed(launcher, monkeypatch):
    hand = fake_hand()
    hand.disconnect.return_value = False, 'Motor 7 torque release unconfirmed'
    launcher.controller.state, launcher.controller.hand = 'connected', hand
    showerror = Mock()
    monkeypatch.setattr('orca_core.launcher.messagebox.showerror', showerror)

    launcher.reload_button.invoke()

    hand.disconnect.assert_called_once()
    assert launcher.reload_requested is False
    assert 'Motor 7 torque release unconfirmed' in showerror.call_args.args[1]


def test_home_starts_ready_for_hardware_without_connecting(launcher):
    assert launcher.debug_enabled.get()
    assert launcher.controller.snapshot()[0] == 'disconnected'
    assert launcher.panel is None
    assert str(launcher.config_entry['state']) == 'normal'
    assert not launcher.advanced_settings.winfo_manager()
    launcher._toggle_advanced()
    assert launcher.advanced_settings.winfo_manager() == 'pack'
    launcher.config_path.set('selected-hand.yaml')
    launcher._toggle_advanced()
    assert not launcher.advanced_settings.winfo_manager()
    assert launcher.config_path.get() == 'selected-hand.yaml'
    assert launcher.config_summary.get() == 'Configuration: selected-hand.yaml'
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
    launcher.open_observation()
    panel = launcher.panel
    assert not panel.session.demo
    assert panel.sampler is not None
    launcher.open_observation()
    assert launcher.panel is panel
    assert launcher.controller.factory.call_count == 1


def test_home_debug_toggle_updates_active_panel_and_disk(launcher):
    connect_test_hand(launcher)
    launcher.open_observation()
    launcher.debug_enabled.set(False)
    launcher._toggle_debug()
    assert not launcher.panel.session.enabled
    assert not launcher.panel.enabled.get()
    launcher.debug_enabled.set(True)
    launcher._toggle_debug()
    assert launcher.panel.session.enabled


def test_connection_completion_does_not_open_observation(launcher):
    connect_test_hand(launcher)
    launcher._pending_connection = True
    launcher._poll()
    assert launcher.panel is None
    assert 'Joint control' in launcher.status.get()
    assert str(launcher.observation_button['state']) == 'normal'
    launcher.start()
    assert launcher.panel is None


def test_readiness_and_return_home_are_offline(launcher):
    launcher.config_path.set('chosen.yaml')
    launcher.show_readiness()
    assert launcher.active_page == 'readiness'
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


def test_vision_page_auto_starts_camera_only_on_entry_without_enabling_motors(launcher):
    source = Path(__file__).resolve().parents[1] / 'vision_teleop.json'
    (launcher.settings_path.parent / source.name).write_text(source.read_text(encoding='utf-8'), encoding='utf-8')
    upstream = source.with_name('upstream_teleop.json')
    (launcher.settings_path.parent / upstream.name).write_text(upstream.read_text(encoding='utf-8'), encoding='utf-8')
    launcher._preload_vision()
    warm_tracker = launcher._vision_tracker
    warm_tracker.start.assert_not_called()
    warm_tracker.preload.assert_called_once()
    warm_tracker.preload.reset_mock()
    launcher.show_vision()
    assert launcher.active_page == 'vision'
    page = launcher.vision_page
    assert page is not None
    assert page.tracker is warm_tracker
    assert launcher._vision_tracker is None
    assert not page.tracker.running
    page.tracker.start.assert_called_once_with(0, 'Right')
    assert page.follower is None
    assert len(page.tracker.settings['joint_mapping']) == 16
    page.pause()
    page.refresh()
    page.tracker.start.assert_called_once_with(0, 'Right')
    launcher.show_home()
    page.tracker.preload.assert_not_called()
    launcher.show_vision()
    assert page.tracker.start.call_count == 2
    page.tracker.start.assert_called_with(0, 'Right')
    assert launcher.vision_page is page
    launcher.controller.factory.assert_not_called()
    assert not any(child.winfo_class() == 'Toplevel' for child in launcher.root.winfo_children())


def test_launcher_preloads_without_starting_camera_and_cleans_up_on_exit(launcher, monkeypatch):
    from orca_core.vision import upstream
    source = Path(__file__).resolve().parents[1] / 'vision_teleop.json'
    (launcher.settings_path.parent / source.name).write_bytes(source.read_bytes())
    tracker = Mock()
    monkeypatch.setattr(upstream, 'create_tracker', Mock(return_value=tracker))
    launcher._preload_vision()
    tracker.preload.assert_called_once()
    tracker.start.assert_not_called()
    tracker.stop.side_effect = RuntimeError('preload cleanup failure')
    launcher.controller.close = Mock()
    launcher.close()
    tracker.stop.assert_called_once()
    launcher.controller.close.assert_called_once()


def test_home_limit_status_updates_without_a_monitoring_switch_or_serial_read(launcher, raw_hand):
    from orca_core.manual_limits import direction_path
    install_manual_hand(launcher, raw_hand)
    raw_hand.motor_client.read_position_velocity_current = Mock(side_effect=AssertionError('No serial monitoring from Tk'))
    launcher._refresh_limit_status(raw_hand)
    assert '16 / 17' in launcher.protection.get()
    assert launcher.summary.get() == '17 motors configured / 16 with saved limits'
    assert not hasattr(launcher, 'debug_check')
    direction_path(raw_hand).write_text('{}')
    launcher._refresh_limit_status(raw_hand)
    assert '0 / 17' in launcher.protection.get()
    launcher.show_readiness()
    assert launcher.active_page == 'readiness'
    raw_hand.motor_client.read_position_velocity_current.assert_not_called()


def test_visual_page_uses_legacy_follower_and_lists_excluded_joints(launcher, raw_hand, monkeypatch):
    from orca_core.vision import ui
    install_manual_hand(launcher, raw_hand)
    source = Path(__file__).resolve().parents[1] / 'upstream_teleop.json'
    (launcher.settings_path.parent / source.name).write_bytes(source.read_bytes())
    launcher.show_vision()
    page = launcher.vision_page
    # This test supplies endpoint records only, not the workstation's saved poses.
    page.tracker.settings.pop('thumb_root_hold', None)
    page.tracker.settings.pop('finger_pose_follow', None)
    page._mapping_next_refresh = 0
    page.refresh_mappings()
    assert page._mapping_ready
    _, mappings, skipped = ui.build_mappings(raw_hand, page.tracker.settings, page.settings_path)
    assert mappings['index_pip'].motor == 2
    assert 'direction_at_max' in skipped['index_abd']
    assert page.mapping_status.get() == f'{len(mappings)} 个关节可用 · {len(skipped)} 个暂不参与'
    with monkeypatch.context() as broken:
        broken.setattr(ui, 'build_mappings', Mock(side_effect=ValueError('Missing reference')))
        page._mapping_next_refresh = 0
        page.refresh()
        assert page.mapping_status.get() == 'Missing reference'
        assert not page._mapping_ready
    page._mapping_next_refresh = 0
    page.refresh_mappings()
    assert not hasattr(page, 'confirm_button')
    factory = Mock()
    monkeypatch.setattr(ui, 'LegacyFollowWorker', factory)
    page.arm()
    page._start_follow()  # The UI normally starts after fresh-frame readiness.
    factory.assert_called_once_with(page.tracker, page.tracker.settings, page.settings_path, ui_timeout_s=.35)
    factory.return_value.arm.assert_called_once_with(raw_hand)


def test_joint_controls_are_named_and_embedded_without_hardware(launcher):
    assert set(launcher.nav_buttons) == {'home', 'joints', 'vision', 'game'}
    launcher.show_joints()
    page = launcher.joint_page
    assert launcher.active_page == 'joints'
    assert len(page.labels) == len(page.sliders) == 17
    assert 'wrist' in page.labels
    assert all(str(scale.cget('state')) == 'disabled' for scale, *_ in page.sliders.values())
    assert not hasattr(page, 'selections')
    assert page.master is launcher.pose_page.master.master
    launcher.show_home()
    launcher.show_joints()
    assert launcher.joint_page is page
    launcher.controller.factory.assert_not_called()
    assert not any(child.winfo_class() == 'Toplevel' for child in launcher.root.winfo_children())


def finish_position_read(page):
    import threading
    import time
    deadline = time.perf_counter() + 2
    while page._probe_results.empty() and time.perf_counter() < deadline:
        threading.Event().wait(0.01)
    assert not page._probe_results.empty()
    page.accept_feedback()


def test_calibration_selects_motor_and_reads_automatically_without_movement(launcher, raw_hand):
    install_manual_hand(launcher, raw_hand)
    launcher.show_joints()
    launcher.joint_page.commission_button.invoke()
    page = launcher.commissioning_page
    page.joint_name.set(next(label for label, joint in page._choices.items() if joint == 'index_pip'))
    page.select_joint()
    finish_position_read(page)
    page.refresh()
    assert page.worker is None
    assert '2000 counts' in page.feedback.get()
    assert page.records_table.get_children()
    assert str(page.plus['state']) == 'normal'
    assert not any(raw_hand.motor_client._torque_enabled.values())
    assert not hasattr(page, 'fields')
    assert not hasattr(page, 'stages')
    assert not hasattr(page, 'settings_button')
    assert not hasattr(page, 'start_button')
    page.release_hand = Mock()
    launcher.show_home()
    page.release_hand.assert_called_once()


def test_calibration_controls_and_selector_stay_visible_at_minimum_size(launcher):
    launcher.show_commissioning()
    page = launcher.commissioning_page
    width, height = launcher.root.minsize()
    launcher.root.geometry(f'{width}x{height}')
    launcher.root.deiconify()
    launcher.root.update()
    for widget in (page.joint_box, page.records_table, page.minus, page.plus, page.mark_button, page.stop_button):
        assert widget.winfo_ismapped()
        assert widget.winfo_rooty() >= launcher.root.winfo_rooty()
        assert widget.winfo_rooty() + widget.winfo_height() <= launcher.root.winfo_rooty() + height
    assert page.plus.winfo_rootx() + page.plus.winfo_width() <= page.stop_button.winfo_rootx()
    assert page.records_table.winfo_height() > 40


def test_failed_calibration_start_keeps_error_and_drops_pending_movement(launcher):
    launcher.show_commissioning()
    page = launcher.commissioning_page
    worker = Mock()
    worker.snapshot.return_value = ('Motor 2: communication failed', False, None)
    worker.finished_safely = True
    page.worker = worker
    page._pending_action = ('step', 1)
    page.refresh()
    assert page.worker is None
    assert page._pending_action is None
    assert str(page.joint_box['state']) == 'readonly'
    assert 'communication failed' in page.status.get()
    assert str(page.plus['state']) == 'disabled'


def test_stop_cancels_a_queued_read_before_it_can_start_motion(launcher, raw_hand, monkeypatch):
    from orca_core import commissioning_ui
    install_manual_hand(launcher, raw_hand)
    launcher.show_commissioning()
    page = launcher.commissioning_page
    page.joint_name.set(next(label for label, joint in page._choices.items() if joint == 'wrist'))
    page._probe_results.put((page._generation, raw_hand, 'wrist', ('step', 1), (190, 0, 0), None))
    factory = Mock(side_effect=AssertionError('Cancelled read must not start a worker'))
    monkeypatch.setattr(commissioning_ui, 'CommissioningWorker', factory)
    page.stop()
    page.accept_feedback()
    factory.assert_not_called()
    assert page.worker is None


def test_calibration_wrist_reads_and_uses_the_same_legacy_worker(launcher, raw_hand, monkeypatch):
    from orca_core import commissioning_ui
    install_manual_hand(launcher, raw_hand)
    launcher.show_commissioning()
    page = launcher.commissioning_page
    page.joint_name.set(next(label for label, joint in page._choices.items() if joint == 'wrist'))
    page.select_joint()
    finish_position_read(page)
    assert '2000 counts' in page.feedback.get()
    worker = Mock()
    worker.finished_safely = False
    worker.snapshot.return_value = ('Ready', True, None)
    factory = Mock(return_value=worker)
    monkeypatch.setattr(commissioning_ui, 'CommissioningWorker', factory)
    page.step(1)
    finish_position_read(page)
    page.refresh()
    factory.assert_called_once()
    assert factory.call_args.args[0].joint == 'wrist'
    worker.submit.assert_called_once_with('step', 1)


def test_unlabelled_wrist_direction_must_be_entered_again_after_reversing(launcher, raw_hand):
    install_manual_hand(launcher, raw_hand)
    launcher.show_commissioning()
    page = launcher.commissioning_page
    page.joint_name.set(next(label for label, joint in page._choices.items() if joint == 'wrist'))
    page.request_action = Mock()
    page.step(-1)
    page.mark_direction.set('Clockwise')
    page.step(-1)
    assert page.mark_direction.get() == 'Clockwise'
    page.step(1)
    assert page.mark_direction.get() == ''
    assert page.mark_button['text'] == 'Mark \u2192 limit'


def test_pose_settings_opens_all_motors_without_motion_and_leaving_stops(launcher, raw_hand):
    install_manual_hand(launcher, raw_hand)
    launcher.show_joints()
    launcher.root.update()
    assert launcher.active_page == 'joints'
    assert len(launcher.pose_page.table.get_children()) == 17
    assert launcher.pose_page.current_motor == 1
    assert not launcher.controller._recovery_cancel.is_set()
    launcher.controller.state = 'recovering'
    launcher.show_home()
    assert launcher.controller._recovery_cancel.is_set()
    launcher.controller.state = 'connected'


def install_manual_hand(launcher, raw_hand):
    from tests.legacy_serial_fixture import attach_serial
    attach_serial(raw_hand)
    source = Path(__file__).resolve().parents[1] / 'vision_teleop.json'
    (launcher.settings_path.parent / source.name).write_bytes(source.read_bytes())
    launcher.controller.hand = raw_hand
    launcher.controller.state = 'connected'
    from orca_core.commissioning import recorded_endpoints
    from orca_core.manual_limits import confirm_direction
    for joint, motor in raw_hand.config.joint_to_motor_map.items():
        points = recorded_endpoints(raw_hand, joint, launcher.settings_path.parent / source.name)
        if points:
            if motor == 14:
                for point in points.values():
                    point['direction'] = {'Left': 'Up', 'Right': 'Down'}.get(point['direction'], point['direction'])
            confirm_direction(raw_hand, motor, points, points['upper']['direction'])
    return launcher.settings_path.parent / source.name


def test_switching_control_pages_finishes_previous_controller(launcher):
    launcher.show_joints()
    page = launcher.joint_page
    page.release_hand = Mock()
    launcher.show_home()
    page.release_hand.assert_called_once()


@pytest.mark.parametrize('slider_state', ['normal', 'active'])
def test_joint_slider_submits_only_on_release_and_keeps_wraparound(launcher, raw_hand, monkeypatch, slider_state):
    install_manual_hand(launcher, raw_hand)
    monkeypatch.setattr(raw_hand.motor_client, 'try_read_position_counts',
                        lambda mid: 4050 if mid == 2 else None, raising=False)
    launcher.show_joints()
    page = launcher.joint_page
    move = Mock()
    monkeypatch.setattr(launcher.controller, 'move_joint_to', move)
    joint = 'index_pip'
    page._arcs[joint] = (3900, 400)
    scale, offset, target, feedback = page.sliders[joint]
    scale.configure(from_=35, to=365)
    page._feedback_request.result(timeout=2)
    page.refresh_sliders('connected', raw_hand, True)
    assert len(page.sliders) == 17
    assert str(scale.cget('state')) == 'normal'
    assert offset.get() == 150 and feedback.get() == '4050'

    # Tk enters "active" when the pointer is over the handle, before the press.
    scale.configure(state=slider_state)
    page.begin_slider(joint)
    assert page._slider_draft == (joint, 150)
    offset.set(250)
    page.refresh_sliders('connected', raw_hand, True)
    assert str(scale.cget('state')) == slider_state
    assert target.get() == '54'
    move.assert_not_called()
    page.commit_slider(joint)
    move.assert_called_once_with(joint, 54)
    page.commit_slider(joint)
    assert move.call_count == 1


def test_joint_nudge_accepts_hovered_slider(launcher, raw_hand, monkeypatch):
    install_manual_hand(launcher, raw_hand)
    monkeypatch.setattr(raw_hand.motor_client, 'try_read_position_counts',
                        lambda mid: 4050 if mid == 2 else None, raising=False)
    launcher.show_joints()
    page = launcher.joint_page
    joint = 'index_pip'
    page._arcs[joint] = (3900, 400)
    scale, offset, target, _ = page.sliders[joint]
    scale.configure(from_=35, to=365)
    page._feedback_request.result(timeout=2)
    page.refresh_sliders('connected', raw_hand, True)
    page.toggle_joint(joint)
    scale.configure(state='active')
    move = Mock()
    monkeypatch.setattr(launcher.controller, 'move_joints_to', move)
    page.nudge(1)
    move.assert_called_once_with({joint: 4061}, fine=True)
    assert target.get() == '4061'


def test_joint_target_edit_and_multi_selection_only_submit_valid_targets(launcher, raw_hand, monkeypatch):
    install_manual_hand(launcher, raw_hand)
    monkeypatch.setattr(raw_hand.motor_client, 'try_read_position_counts',
                        lambda mid: {2: 4050, 3: 100}.get(mid), raising=False)
    launcher.show_joints()
    page = launcher.joint_page
    first, second = 'index_pip', 'index_mcp'
    for joint, arc in ((first, (3900, 400)), (second, (50, 450))):
        page._arcs[joint] = arc
        page.sliders[joint][0].configure(from_=35, to=arc[1] - 35)
    page.sliders[second][0].configure(from_=415, to=35)
    page._feedback_request.result(timeout=2)
    page.refresh_sliders('connected', raw_hand, True)
    single, batch = Mock(), Mock()
    monkeypatch.setattr(launcher.controller, 'move_joint_to', single)
    monkeypatch.setattr(launcher.controller, 'move_joints_to', batch)

    target = page.sliders[first][2]
    page.start_target_edit(first)
    target.set('1234')
    page.refresh_sliders('connected', raw_hand, True)
    assert target.get() == '1234'
    page.commit_target(first)
    single.assert_not_called()
    assert '超出' in page.status.get()
    target.set('54')
    page.commit_target(first)
    single.assert_called_once_with(first, 54)
    page._moving_joints.clear()
    page.refresh_sliders('connected', raw_hand, True)

    page.toggle_joint(first)
    page.toggle_joint(second)
    page.nudge(1)
    batch.assert_called_once_with({first: 4061, second: 89}, fine=True)
    page.toggle_joint(second)
    assert page.selected == {first}


def test_joint_diagram_links_hover_and_slider_without_motion(launcher):
    launcher.show_joints()
    page = launcher.joint_page
    launcher.root.deiconify()
    launcher.root.update()
    diagram = page.diagram
    assert set(diagram.points) == set(page.sliders)
    joint = 'thumb_dip'
    dot, _ = diagram.points[joint]
    x1, y1, x2, y2 = diagram.canvas.coords(dot)
    diagram.canvas.event_generate('<Motion>', x=int((x1+x2)/2), y=int((y1+y2)/2))
    launcher.root.update()
    assert diagram.hovered == joint
    assert page.labels[joint].cget('bg') == '#dbeaf5'
    diagram.canvas.event_generate('<Leave>')
    launcher.root.update()
    assert page.labels[joint].cget('bg') != '#dbeaf5'
    page.sliders[joint][0].configure(state='normal')
    page.begin_slider(joint)
    assert diagram.active == {joint}
    page.cancel_slider(joint)
    assert not diagram.active
    launcher.controller.factory.assert_not_called()


def test_joint_records_refresh_after_label_change(launcher, raw_hand):
    install_manual_hand(launcher, raw_hand)
    launcher.show_joints()
    page = launcher.joint_page
    path = Path(raw_hand.config.calibration_path).with_name('commissioning_limits.json')
    path.write_text(json.dumps({'motors': {'2': {'joint': 'index_pip', 'endpoints': {
        'lower': {'position_counts': 1559, 'direction': 'Fold', 'joint_description': 'Index distal', 'source': 'operator_mark'},
        'upper': {'position_counts': 3096, 'direction': 'Extend', 'source': 'operator_mark'}}}}}), encoding='utf-8')
    page.refresh()
    assert page._records['index_pip']['label'] == 'Index distal'


def test_combined_page_keeps_sliders_and_pose_controls_visible_at_minimum_size(launcher, raw_hand):
    install_manual_hand(launcher, raw_hand)
    launcher.show_joints()
    joints, poses = launcher.joint_page, launcher.pose_page
    width, height = launcher.root.minsize()
    launcher.root.geometry(f'{width}x{height}')
    launcher.root.deiconify()
    launcher.root.update()
    assert joints.winfo_ismapped() and poses.winfo_ismapped()
    assert joints.winfo_rootx() + joints.winfo_width() <= poses.winfo_rootx()
    assert joints.sliders['thumb_dip'][0].winfo_width() >= launcher.px(75)
    poses.views.select(poses.edit_view)
    launcher.root.update()
    assert poses.save_button.winfo_ismapped()
    assert poses.save_button.winfo_width() >= poses.save_button.winfo_reqwidth()
    assert not poses.table.winfo_ismapped()
    poses.axes_button.invoke()
    launcher.root.update()
    assert poses.table.winfo_ismapped()
    assert launcher.controller.snapshot()[0] == 'connected'


def test_combined_page_routes_stop_to_the_active_motion(launcher, raw_hand):
    install_manual_hand(launcher, raw_hand)
    launcher.show_joints()
    joints, poses = launcher.joint_page, launcher.pose_page
    launcher.controller.state = 'recovering'
    poses._moving = True
    try:
        joints.refresh()
        poses.refresh()
        assert poses.save_button.instate(['disabled'])
        assert all(str(scale.cget('state')) == 'disabled' for scale, *_ in joints.sliders.values())
        assert joints.escape() is None
        assert poses.escape() == 'break'
        assert launcher.controller._recovery_cancel.is_set()
    finally:
        launcher.controller.state = 'connected'


def test_calibration_motor_table_and_mark_without_motion(launcher, raw_hand, monkeypatch):
    from orca_core import commissioning_ui
    install_manual_hand(launcher, raw_hand)
    launcher.show_commissioning()
    page = launcher.commissioning_page
    assert [int(page.records_table.item(item, 'values')[0]) for item in page.records_table.get_children()] == list(range(1, 18))
    page.joint_name.set(next(label for label, joint in page._choices.items() if joint == 'index_pip'))
    page.select_joint()
    page.mark_joint.set('Index distal')
    assert page.minus['text'] == '\u2190 Inward'
    assert page.plus['text'] == 'Outward \u2192'
    assert page.records_table.heading('left', 'text').startswith('\u2190')
    assert page.records_table.heading('right', 'text').endswith('\u2192')
    page.mark_direction.set('Fold')
    finish_position_read(page)
    page._last_sign = -1
    worker = Mock()
    worker.finished_safely = False
    worker.snapshot.return_value = ('Ready', True, None)
    def make_worker(session):
        worker.session = session
        return worker
    monkeypatch.setattr(commissioning_ui, 'CommissioningWorker', make_worker)
    page.mark_current()
    finish_position_read(page)
    assert worker.session.endpoint_editing
    page.refresh()
    worker.submit.assert_called_once_with('mark', ('lower', 'Index distal', 'Fold', '', None))
    assert not any(raw_hand.motor_client._torque_enabled.values())


def test_calibration_slider_prefills_directions_and_waits_for_halt_before_reversing(launcher, raw_hand):
    install_manual_hand(launcher, raw_hand)
    launcher.show_commissioning()
    page = launcher.commissioning_page
    page.joint_name.set(next(label for label, joint in page._choices.items() if joint == 'index_pip'))
    page.select_joint()
    finish_position_read(page)
    page.refresh()
    worker = Mock()
    worker.finished_safely = False
    worker.snapshot.return_value = ('Ready', True, None)
    page.worker = worker

    page.press_slider()
    page.slider_changed('-1')
    page.refresh()
    worker.hold.assert_called_once_with(-1, 60)
    assert page.mark_direction.get() == 'Inward'
    assert page.mark_button.instate(['disabled'])
    page.mark_current()
    worker.submit.assert_not_called()

    page.slider_changed('1')
    worker.halt.assert_called_once()
    worker.snapshot.return_value = ('Holding', False, None)
    page.refresh()
    assert worker.hold.call_count == 1
    worker.snapshot.return_value = ('Stopped', True, None)
    page.refresh()
    assert worker.hold.call_args.args == (1, 60)
    assert page.mark_direction.get() == 'Outward'
    page.release_slider()
    assert worker.halt.call_count == 2
    assert page.slider.get() == 0
    worker.submit.assert_not_called()


def test_releasing_calibration_slider_during_probe_cancels_movement(launcher, raw_hand, monkeypatch):
    from orca_core import commissioning_ui
    install_manual_hand(launcher, raw_hand)
    launcher.show_commissioning()
    page = launcher.commissioning_page
    page.joint_name.set(next(label for label, joint in page._choices.items() if joint == 'index_pip'))
    page.select_joint()
    finish_position_read(page)
    page.refresh()
    factory = Mock()
    monkeypatch.setattr(commissioning_ui, 'CommissioningWorker', factory)
    page.press_slider()
    page.slider_changed('-1')
    assert page._probe_pending
    page.release_slider()
    finish_position_read(page)
    factory.assert_not_called()
    assert page.worker is None and page._last_sign is None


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


@pytest.mark.parametrize('sign,key', [(-1, 'Left'), (1, 'Right')])
def test_keyboard_arrow_display_matches_key_even_when_mouse_is_over_other_button(
        launcher, raw_hand, sign, key):
    from tkinter import ttk
    from orca_core.utils.tk_theme import ACCENT, SURFACE
    install_manual_hand(launcher, raw_hand)
    launcher.show_commissioning()
    page = launcher.commissioning_page
    page.request_feedback = Mock()
    page.request_action = Mock()
    page.joint_name.set(next(label for label, joint in page._choices.items() if joint == 'index_pip'))
    page.select_joint()
    launcher.root.deiconify()
    launcher.root.update()
    page.focus_force()
    pressed, other = (page.minus, page.plus) if sign < 0 else (page.plus, page.minus)
    other.state(['active'])
    page.event_generate(f'<KeyPress-{key}>')
    assert pressed.instate(['pressed'])
    assert other.instate(['!pressed'])
    style = ttk.Style(page)
    assert style.lookup('Jog.TButton', 'background', ('pressed',)) == '#064651'
    assert style.lookup('Jog.TButton', 'background', ('active',)) == SURFACE
    # A refresh must not move the pressed indication to the disabled arrow.
    page.refresh()
    assert pressed.instate(['pressed', '!disabled'])
    assert other.instate(['!pressed'])
    page.request_action.assert_called_once_with('step', sign)
    assert page._last_sign == sign
    page.event_generate(f'<KeyRelease-{key}>')
    launcher.root.update_idletasks()
    assert page.minus.instate(['!pressed'])
    assert page.plus.instate(['!pressed'])


def test_wrist_slider_unlocks_only_after_both_marks_are_saved(launcher, raw_hand, monkeypatch):
    from tests.test_legacy_control import wait
    from orca_core.legacy_control import LegacyMarkSession, LegacyMarkWorker
    from orca_core.hardware.sts3215_client import RAD_PER_COUNT
    settings = install_manual_hand(launcher, raw_hand)
    monkeypatch.setattr(raw_hand.motor_client, 'try_read_position_counts',
                        lambda mid: 1500 if mid == 1 else None, raising=False)
    launcher.show_joints()
    page = launcher.joint_page
    scale = page.sliders['wrist'][0]
    page._feedback_request.result(timeout=2)
    page.refresh()
    assert str(scale.cget('state')) == 'disabled'
    worker = LegacyMarkWorker(LegacyMarkSession(raw_hand, 'wrist', (0, 4095), None, True, settings))
    try:
        raw_hand.motor_client._pos[1] = 1000 * RAD_PER_COUNT
        worker.submit('mark', ('lower', 'Wrist', 'Clockwise', '', None))
        wait(worker, lambda: worker.snapshot()[1])
        page.refresh()
        assert str(scale.cget('state')) == 'disabled'
        raw_hand.motor_client._pos[1] = 2000 * RAD_PER_COUNT
        worker.submit('mark', ('upper', 'Wrist', 'Counterclockwise', '', None))
        wait(worker, lambda: worker.snapshot()[1])
    finally:
        worker.close()
    page.refresh()
    assert str(scale.cget('state')) == 'normal'
    assert page.labels['wrist'].cget('text') == '01  Wrist rotation'


def test_calibration_lists_saved_motors_offline_but_never_enables_actions(launcher, raw_hand, monkeypatch):
    from orca_core.commissioning_ui import OrcaHandConfig
    # Use isolated calibration data rather than the operator's live marks.
    monkeypatch.setattr(OrcaHandConfig, 'from_config_path', Mock(return_value=raw_hand.config))
    launcher.show_commissioning()
    page = launcher.commissioning_page
    rows = [page.records_table.item(item, 'values') for item in page.records_table.get_children()]
    assert [int(row[0]) for row in rows] == list(range(1, 18))
    assert len(page.joint_box['values']) == 17
    assert rows[1][2].split(' / ')[-1] == '1559'
    page.joint_name.set(next(label for label, joint in page._choices.items() if joint == 'wrist'))
    page.select_joint()
    page.refresh()
    page.press(1)
    page._last_sign = 1
    page.mark_joint.set('Wrist')
    page.mark_direction.set('Clockwise')
    page.mark_current()
    page.refresh()
    assert page.worker is None
    assert not page._probe_pending
    assert page._held is None
    assert str(page.plus['state']) == 'disabled'
    assert str(page.mark_button['state']) == 'disabled'
    assert 'Disconnected' in page.status.get()
    launcher.controller.factory.assert_not_called()


def test_calibration_offline_selection_survives_connection(launcher, raw_hand):
    launcher.show_commissioning()
    page = launcher.commissioning_page
    page.joint_name.set(next(label for label, joint in page._choices.items() if joint == 'wrist'))
    page.select_joint()
    install_manual_hand(launcher, raw_hand)
    page.refresh()
    if page._probe_pending:
        finish_position_read(page)
    page.refresh()
    assert page.selected_joint() == 'wrist'
    assert '2000 counts' in page.feedback.get()
    assert str(page.plus['state']) == 'normal'
    assert page.worker is None


def test_calibration_focus_and_real_key_events_after_selecting_motor(launcher, raw_hand):
    install_manual_hand(launcher, raw_hand)
    launcher.show_commissioning()
    page = launcher.commissioning_page
    page.request_feedback = Mock()
    page.step = Mock()
    launcher.root.deiconify()
    launcher.root.update()
    page.joint_box.focus_force()
    page.joint_name.set(next(label for label, joint in page._choices.items() if joint == 'wrist'))
    page.joint_box.event_generate('<<ComboboxSelected>>')
    launcher.root.update_idletasks()
    assert str(page.tk.call('focus')) == str(page)
    page.event_generate('<KeyPress-Right>')
    page.step.assert_called_once_with(1)
    page.event_generate('<KeyRelease-Right>')
    launcher.root.update_idletasks()
    assert page._held is None
    assert page._hold_timer is None
    page.step.reset_mock()
    page.joint_entry.focus_force()
    page.joint_entry.event_generate('<KeyPress-Left>')
    page.joint_entry.event_generate('<KeyRelease-Left>')
    page.step.assert_not_called()
    page.direction_entry.focus_force()
    page.direction_entry.event_generate('<KeyPress-Right>')
    page.direction_entry.event_generate('<KeyRelease-Right>')
    page.step.assert_not_called()


def test_calibration_mouse_arrow_returns_focus_from_editor_then_keyboard_works(launcher, raw_hand):
    install_manual_hand(launcher, raw_hand)
    launcher.show_commissioning()
    page = launcher.commissioning_page
    page.request_feedback = Mock()
    page.step = Mock()
    page.joint_name.set(next(label for label, joint in page._choices.items() if joint == 'wrist'))
    page.select_joint()
    launcher.root.deiconify()
    launcher.root.update()
    page.joint_entry.focus_force()
    page.plus.event_generate('<ButtonPress-1>', x=5, y=5)
    assert str(page.tk.call('focus')) == str(page)
    page.plus.event_generate('<ButtonRelease-1>', x=5, y=5)
    page.step.assert_called_once_with(1)
    page.step.reset_mock()
    page.event_generate('<KeyPress-Left>')
    page.step.assert_called_once_with(-1)
    page.event_generate('<KeyRelease-Left>')
    launcher.root.update_idletasks()
    assert page._held is None


def test_calibration_keyboard_hold_stops_on_release_or_editor_focus(launcher, raw_hand):
    install_manual_hand(launcher, raw_hand)
    launcher.show_commissioning()
    page = launcher.commissioning_page
    page.request_feedback = Mock()
    page.step = Mock()
    page.joint_name.set(next(label for label, joint in page._choices.items() if joint == 'wrist'))
    page.select_joint()
    launcher.root.deiconify()
    launcher.root.update()
    page.focus_force()
    worker = Mock()
    worker.finished_safely = False
    worker.snapshot.return_value = ('Holding', False, None)
    page.worker = worker
    for end in ('release', 'editor'):
        page.focus_force()
        page.event_generate('<KeyPress-Right>')
        page.after_cancel(page._hold_timer)
        page.begin_hold()
        assert page._holding
        if end == 'release':
            page.event_generate('<KeyRelease-Right>')
        else:
            page.direction_entry.focus_force()
        launcher.root.update()
        assert page._held is None
        assert not page._holding
    assert worker.hold.call_count == 2
    assert worker.halt.call_count == 2


def test_calibration_direction_selection_restores_keyboard_and_preserves_custom_label(launcher, raw_hand):
    install_manual_hand(launcher, raw_hand)
    launcher.show_commissioning()
    page = launcher.commissioning_page
    page.request_feedback = Mock()
    page.request_action = Mock()
    page.joint_name.set(next(label for label, joint in page._choices.items() if joint == 'index_pip'))
    page.select_joint()
    launcher.root.deiconify()
    launcher.root.update()
    page.step(1)
    page.request_action.reset_mock()
    page.direction_entry.focus_force()
    page.mark_direction.set('Fold')
    page.direction_entry.event_generate('<<ComboboxSelected>>')
    launcher.root.update_idletasks()
    assert str(page.tk.call('focus')) == str(page)
    page.event_generate('<KeyPress-Right>')
    page.event_generate('<KeyRelease-Right>')
    launcher.root.update_idletasks()
    page.request_action.assert_called_once_with('step', 1)
    assert page.mark_direction.get() == 'Fold'
    page.direction_entry.focus_force()
    page.mark_current()
    launcher.root.update_idletasks()
    assert str(page.tk.call('focus')) == str(page)
    page.request_action.assert_called_with('mark', ('upper', page.mark_joint.get(), 'Fold', '', None))
    page.request_action.reset_mock()
    page.minus.event_generate('<ButtonPress-1>', x=5, y=5)
    page.minus.event_generate('<ButtonRelease-1>', x=5, y=5)
    page.request_action.assert_called_once_with('step', -1)


def test_calibration_pending_mark_does_not_show_old_reference_as_completed(launcher, raw_hand):
    from orca_core.commissioning import limit_store_path
    from orca_core.manual_limits import direction_path
    install_manual_hand(launcher, raw_hand)
    direction_path(raw_hand).unlink()
    limit_store_path(raw_hand).write_text(json.dumps({'motors': {'2': {'pending_endpoints': {
        'upper': dict(position_counts=3517, direction='Outward', source='operator_mark')
    }}}}))
    launcher.show_commissioning()
    page = launcher.commissioning_page
    page.request_feedback = Mock()
    page.joint_name.set(next(label for label, joint in page._choices.items() if joint == 'index_pip'))
    page.select_joint()
    row = page.records_table.item('index_pip', 'values')
    assert row[2:] == ('Not marked', 'Outward / 3517', 'Missing left mark')
    assert page.direction_name(-1) == 'Move'
    assert page.direction_name(1) == 'Outward'
    page.joint_name.set(next(label for label, joint in page._choices.items() if joint == 'index_mcp'))
    page.select_joint()
    assert page.direction_name(-1) == page.direction_name(1) == 'Move'
