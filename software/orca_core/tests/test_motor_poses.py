import json
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from orca_core.motor_poses import (MIDPOINT, capture_positions, midpoint_motors, pose_path, read_poses,
    resolve_calibrated_pose, resolve_pose, save_pose, set_startup_pose, validate_motors, delete_pose)
from orca_core.connect_recovery import recover_on_connect
from orca_core.commissioning import limit_store_path, read_limit_store
from orca_core.legacy_control import LegacyLimits
from orca_core.hardware.sts3215_client import RAD_PER_COUNT
from orca_core.launcher import ConnectionController
from tests.test_commissioning import hand, recorded_settings
from tests.legacy_serial_fixture import attach_serial


@pytest.fixture
def pose_editor(hand, recorded_settings):
    import tkinter as tk
    from orca_core.motor_poses_ui import MotorPosesPage
    root = tk.Tk()
    root.withdraw()
    controller = Mock()
    controller.snapshot.return_value = ('connected', '', hand)
    visible = [True]
    page = MotorPosesPage(root, recorded_settings, controller, Mock(), lambda value: value,
                         is_visible=lambda: visible[0])
    page.table.selection_set('2')
    root.update()
    yield page, visible
    page.close()
    root.destroy()


def wait_for_jog(page):
    deadline = time.monotonic() + 3
    while page.worker and time.monotonic() < deadline:
        page.top.update()
        time.sleep(.01)
    assert page.worker is None


def test_pose_arrows_use_legacy_steps_and_copy_feedback_without_saving(pose_editor, hand):
    page, _ = pose_editor
    serial = attach_serial(hand)
    page.key_press(SimpleNamespace(widget=page.table), 1)
    assert page.plus.instate(['pressed']) and not page.minus.instate(['pressed'])
    page.key_release(1)
    wait_for_jog(page)
    assert 2007 <= int(page.position.get()) <= 2014
    assert page.draft['2']['position_counts'] == int(page.position.get())
    assert page.dirty and not pose_path(hand).exists()
    assert {mid for mid, _, _ in serial.writes} == {2}
    assert serial.registers[2][40] == 0


def test_pose_arrow_at_limit_stops_and_turns_red(pose_editor, hand):
    page, _ = pose_editor
    serial = attach_serial(hand)
    hand.motor_client._pos[2] = 3061 * RAD_PER_COUNT  # Existing 35-count margin.
    page.press(1)
    page.release_arrow()
    wait_for_jog(page)
    assert page.plus['style'] == 'Limit.Jog.TButton'
    assert page.minus['style'] == 'Jog.TButton'
    assert int(page.position.get()) == 3061
    assert not any(addr == 46 and value for _, addr, value in serial.writes)
    assert serial.registers[2][40] == 0


def test_hold_repeat_and_release_use_shared_speed(pose_editor, monkeypatch):
    page, _ = pose_editor
    worker = Mock(ids=[2], joints=['index_pip'])
    worker.snapshot.return_value = ('Stopped', True, {'index_pip': {'position_counts': 2100}})
    factory = Mock(return_value=worker)
    monkeypatch.setattr('orca_core.motor_poses_ui.LegacyJogWorker', factory)
    page.speed.set('240')
    event = SimpleNamespace(widget=page.table)
    page.key_press(event, -1)
    page.key_release(-1)
    page.key_press(event, -1)  # OS auto-repeat must not create another worker/step.
    assert factory.call_count == 1
    assert page.minus.instate(['pressed']) and not page.plus.instate(['pressed'])
    page.after_cancel(page._hold_timer)
    page.begin_hold()
    worker.hold.assert_called_once_with(-1)
    page.release_arrow()
    worker.halt.assert_called_once()
    page.release_hand()
    worker.close.assert_called_once()
    assert page.position.get() == '2100'


@pytest.mark.parametrize('action', ['switch_motor', 'hide', 'escape', 'capture'])
def test_pose_jog_stops_before_selection_navigation_or_other_bus_use(pose_editor, monkeypatch, action):
    page, visible = pose_editor
    worker = Mock(ids=[2], joints=['index_pip'])
    worker.snapshot.return_value = ('Moving', False, {'index_pip': {'position_counts': 2100}})
    monkeypatch.setattr('orca_core.motor_poses_ui.LegacyJogWorker', Mock(return_value=worker))
    page.press(1)
    if action == 'switch_motor':
        page.table.selection_set('3')
        page.select_motor()
        assert page.current_motor == 3
        assert page.draft['2']['position_counts'] == 2100
    elif action == 'hide':
        visible[0] = False
        page.refresh()
    elif action == 'escape':
        page.escape()
    else:
        page.controller.read_pose.side_effect = lambda *_: worker.close.assert_called_once()
        page.capture()
        page.controller.read_pose.assert_called_once()
    worker.close.assert_called_once()
    assert page.worker is None and page._held is None


def test_keyboard_ignores_text_inputs_hidden_page_and_unconfirmed_motors(pose_editor, monkeypatch):
    from tkinter import ttk
    page, visible = pose_editor
    factory = Mock()
    monkeypatch.setattr('orca_core.motor_poses_ui.LegacyJogWorker', factory)
    entry = ttk.Entry(page)
    page.key_press(SimpleNamespace(widget=entry), 1)
    visible[0] = False
    page.key_press(SimpleNamespace(widget=page.table), 1)
    visible[0] = True
    page.table.selection_set('1')  # Fixture wrist has no limits yet.
    page.select_motor()
    page.press(1)
    factory.assert_not_called()


def test_named_pose_and_default_persist_without_changing_calibration(hand, recorded_settings):
    originals = {p: p.read_bytes() for p in recorded_settings.parent.glob('*.json')}
    motors = midpoint_motors(hand, recorded_settings)
    key = save_pose(hand, recorded_settings, None, 'My center', motors)
    special = save_pose(hand, recorded_settings, None, 'Index only', {'2': motors['2']})
    assert read_poses(hand)['startup'] is None
    set_startup_pose(hand, recorded_settings, key)
    name, result = resolve_pose(hand, LegacyLimits(hand, recorded_settings))
    assert name == 'My center' and result['2']['position_counts'] == motors['2']['position_counts']
    assert resolve_pose(hand, LegacyLimits(hand, recorded_settings), special)[0] == 'Index only'
    set_startup_pose(hand, recorded_settings, None)
    assert resolve_pose(hand, LegacyLimits(hand, recorded_settings)) == ('No startup pose selected', {})
    assert all(p.read_bytes() == content for p, content in originals.items())


@pytest.mark.parametrize('field,value', [('position_counts', -1), ('position_counts', 4096),
    ('position_counts', True), ('speed_counts_s', 29),
    ('speed_counts_s', 32768), ('speed_counts_s', 60.5)])
def test_invalid_parameters_never_save(hand, recorded_settings, field, value):
    motors = {'2': midpoint_motors(hand, recorded_settings)['2']}
    motors['2'][field] = value
    with pytest.raises(ValueError):
        save_pose(hand, recorded_settings, None, 'Bad', motors)
    assert not pose_path(hand).exists()


def test_changed_calibration_requires_review_and_resave(hand, recorded_settings):
    motors = {'2': midpoint_motors(hand, recorded_settings)['2']}
    key = save_pose(hand, recorded_settings, None, 'Center', motors)
    limits = LegacyLimits(hand, recorded_settings)
    limits.endpoints[2] = {**limits.endpoints[2], 'outward': 3000}
    with pytest.raises(ValueError, match='calibration changed'):
        resolve_pose(hand, limits, key)


def test_cross_zero_targets_follow_marked_arc(hand, recorded_settings):
    limits = Mock()
    limits.MARGIN = 35
    limits.ENDPOINT_TOLERANCE = 3
    limits.directions = {1: 'Inward'}
    limits.endpoints = {1: {'Outward': 3643, 'Inward': 1191}}
    limits.pose_revisions = {}
    limits.arc_for.return_value = (3643, 1644)
    assert validate_motors(hand, limits, {'1': dict(position_counts=0, speed_counts_s=180)})
    result = validate_motors(hand, limits, {'1': dict(position_counts=2000, speed_counts_s=180)})
    assert result['1']['position_counts'] == 1156


def test_capture_reads_positions_without_any_register_write(hand, recorded_settings):
    serial = attach_serial(hand)
    hand.motor_client._pos[2] = 2234 * RAD_PER_COUNT
    result = capture_positions(hand, recorded_settings)
    assert result['2']['position_counts'] == 2234
    assert not serial.writes


def test_custom_pose_moves_only_included_motors_at_shared_speed(hand, recorded_settings):
    serial = attach_serial(hand)
    motors = midpoint_motors(hand, recorded_settings)
    motors = {key: motors[key] for key in ('2', '3')}
    motors['2']['speed_counts_s'] = 90
    motors['3']['speed_counts_s'] = 240
    for key, entry in motors.items():
        entry['position_counts'] += 100
        hand.motor_client._pos[int(key)] = (entry['position_counts'] - 180) * RAD_PER_COUNT
    key = save_pose(hand, recorded_settings, None, 'Custom', motors)
    set_startup_pose(hand, recorded_settings, key)
    cancel = threading.Event()
    cancel.wait = lambda seconds: False
    assert 'Moved to Custom:' in recover_on_connect(hand, recorded_settings, cancel, Mock())
    assert {mid for mid, _, _ in serial.writes} == {2, 3}
    for key, entry in motors.items():
        mid = int(key)
        assert abs(hand.motor_client._pos[mid] / RAD_PER_COUNT - entry['position_counts']) <= 4
        assert any(m == mid and addr == 46 and (value & 32767) == 180
                   for m, addr, value in serial.writes)
        assert serial.registers[mid][40] == 0


def test_invalid_saved_pose_cannot_send_motion(hand, recorded_settings):
    serial = attach_serial(hand)
    key = save_pose(hand, recorded_settings, None, 'Center', {'2': midpoint_motors(hand, recorded_settings)['2']})
    data = read_poses(hand)
    data['poses'][key]['motors']['2']['position_counts'] = 4096
    pose_path(hand).write_text(json.dumps(data))
    with pytest.raises(ValueError, match='0..4095'):
        recover_on_connect(hand, recorded_settings, threading.Event(), Mock(), pose_id=key)
    controller = ConnectionController(Mock(), recorded_settings)
    controller.hand, controller.state = hand, 'connected'
    controller.move_pose(key)
    controller._connect_thread.join(2)
    state, message, connected_hand = controller.snapshot()
    assert state == 'connected' and connected_hand is hand and '0..4095' in message
    assert not serial.writes


@pytest.mark.parametrize('missing', [(2,), (2, 3)])
def test_partial_pose_skips_unconfirmed_motors_without_modifying_the_pose(hand, recorded_settings, missing):
    serial = attach_serial(hand)
    defaults = midpoint_motors(hand, recorded_settings)
    targets = {str(mid): defaults[str(mid)] for mid in (2, 3)}
    key = save_pose(hand, recorded_settings, None, 'Independent test', targets)
    saved = pose_path(hand).read_bytes()
    store = read_limit_store(hand)
    for mid in missing:
        store['motors'].setdefault(str(mid), {})['pending_endpoints'] = {'lower': {}}
    limit_store_path(hand).write_text(json.dumps(store), encoding='utf-8')
    hand.motor_client._pos[3] = (targets['3']['position_counts'] - 70) * RAD_PER_COUNT

    cancel = threading.Event()
    cancel.wait = lambda seconds: False
    with pytest.raises(ValueError, match='Motor 2: direction or limits unconfirmed'):
        recover_on_connect(hand, recorded_settings, cancel, Mock(), pose_id=key)
    assert not serial.writes

    result = recover_on_connect(hand, recorded_settings, cancel, Mock(), pose_id=key, skip_unready=True)
    assert 'Skipped motors:' in result
    assert all(f'{mid}: limits/direction unconfirmed' in result for mid in missing)
    assert {mid for mid, _, _ in serial.writes} == {2, 3} - set(missing)
    if 3 not in missing:
        assert abs(hand.motor_client._pos[3] / RAD_PER_COUNT - targets['3']['position_counts']) <= 4
        assert serial.registers[3][40] == 0
    assert pose_path(hand).read_bytes() == saved


def test_partial_pose_button_requests_only_calibrated_motors(pose_editor):
    page, _ = pose_editor
    page.new_pose()
    assert page.save()
    page.refresh()

    page.partial_move_button.invoke()

    page.controller.move_pose.assert_called_once_with(page.pose_id, skip_unready=True)


def test_one_click_save_reconfirms_only_valid_measured_targets(pose_editor, hand):
    page, _ = pose_editor
    defaults = midpoint_motors(hand, page.settings_path)
    targets = {key: defaults[key] for key in ('2', '3')}
    rock = save_pose(hand, page.settings_path, None, 'rock', targets)
    paper = save_pose(hand, page.settings_path, None, 'paper', targets)
    old_target = read_poses(hand)['poses'][rock]['motors']['2']
    store = read_limit_store(hand)
    store['motors'].setdefault('2', {})['pose_calibration_revision'] = 'new-mark'
    limit_store_path(hand).write_text(json.dumps(store), encoding='utf-8')
    limits = LegacyLimits(hand, page.settings_path)
    start, _ = limits.arc_for(2, limits.directions)

    page.reload(rock)
    captured = {key: dict(row) for key, row in targets.items()}
    captured['2']['position_counts'] = (start + 1) % 4096
    page.controller.take_captured_pose.return_value = captured
    page.save_button.invoke()
    page.controller.read_pose.assert_called_once_with((2, 3))
    page.refresh()
    assert 'Target outside the calibrated range' in page.status.get()
    assert read_poses(hand)['poses'][rock]['motors']['2'] == old_target

    captured['2']['position_counts'] = old_target['position_counts'] + 40
    page.save_button.invoke()
    page.refresh()
    assert resolve_pose(hand, limits, rock)[1]['2']['position_counts'] == captured['2']['position_counts']
    assert resolve_calibrated_pose(hand, limits, paper)[2] == ['2: pose target needs confirmation']
    page.controller.move_pose.assert_not_called()


def test_pose_task_exclusive_and_disconnect_waits_for_stop(hand, recorded_settings, monkeypatch):
    entered, stopped = threading.Event(), threading.Event()
    def recovery(device, settings, cancel, report, **kwargs):
        assert kwargs['pose_id'] == 'chosen'
        entered.set()
        assert cancel.wait(2)
        stopped.set()
        return 'Stopped'
    monkeypatch.setattr('orca_core.connect_recovery.recover_on_connect', recovery)
    hand.disconnect = Mock()
    controller = ConnectionController(Mock(), recorded_settings)
    controller.hand, controller.state = hand, 'connected'
    controller.move_pose('chosen')
    assert entered.wait(2)
    assert controller.snapshot()[2] is None
    with pytest.raises(ValueError):
        controller.read_pose()
    controller.disconnect()
    controller._connect_thread.join(2)
    assert stopped.is_set() and controller.snapshot()[0] == 'disconnected'
    hand.disconnect.assert_called_once()


def test_sequence_checks_later_pose_before_any_motor_command(hand, recorded_settings):
    serial = attach_serial(hand)
    save_pose(hand, recorded_settings, None, 'paper', {'2': midpoint_motors(hand, recorded_settings)['2']})
    controller = ConnectionController(Mock(), recorded_settings)
    controller.hand, controller.state = hand, 'connected'
    controller.move_pose_sequence(['paper', 'pinch', 'paper'], 2, .5)
    controller._connect_thread.join(2)
    state, message, _ = controller.snapshot()
    assert state == 'connected' and 'pinch' in message
    assert serial.writes == []


@pytest.mark.parametrize('cancel_after', [None, 2])
def test_sequence_runs_in_order_and_cancels_between_moves(hand, recorded_settings, monkeypatch, cancel_after):
    from orca_core.connect_recovery import PoseMotionResult
    motors = {'2': midpoint_motors(hand, recorded_settings)['2']}
    for name in ('paper', 'rock'):
        save_pose(hand, recorded_settings, None, name, motors)
    played = []

    def play(device, settings, cancel, report, **kwargs):
        played.append(kwargs['target_pose'][0])
        assert kwargs['hold_s'] == .75 and kwargs['require_all']
        if len(played) == cancel_after:
            cancel.set()
        return PoseMotionResult(True, 'done')

    monkeypatch.setattr('orca_core.connect_recovery.recover_on_connect', play)
    controller = ConnectionController(Mock(), recorded_settings)
    controller.hand, controller.state = hand, 'connected'
    controller.move_pose_sequence(['paper', 'rock', 'paper'], 2, .75)
    controller._connect_thread.join(2)
    state, _, _ = controller.snapshot()
    assert state == 'connected'
    expected = ['paper', 'rock', 'paper'] * 2
    assert played == (expected[:cancel_after] if cancel_after else expected)


def test_sequence_button_uses_preset_order_and_user_options(pose_editor):
    page, _ = pose_editor
    page.sequence_preset.set('pinch_cycle')
    page.load_sequence_preset()
    page.sequence_cycles.set('3')
    page.sequence_hold.set('1.25')
    page.sequence_button.invoke()
    page.controller.move_pose_sequence.assert_called_once_with(['paper', 'pinch', 'paper'], 3, 1.25)


def test_quick_view_runs_saved_pose_or_complete_sequence(pose_editor, hand, recorded_settings):
    page, _ = pose_editor
    motor = {'2': midpoint_motors(hand, recorded_settings)['2']}
    paper = save_pose(hand, recorded_settings, None, 'paper', motor)
    rock = save_pose(hand, recorded_settings, None, 'rock', motor)
    page.reload(paper)
    page.refresh()
    assert page.views.select() == str(page.quick_view)
    assert [button.cget('text') for button in page.quick_pose_buttons] == ['张手', '握拳']
    page.controller.move_pose.assert_not_called()
    page.quick_pose_buttons[1].invoke()
    page.controller.move_pose.assert_called_once_with(rock)
    assert page.pose_id == paper

    assert page.quick_sequences['pinch_cycle'][0].instate(['disabled'])
    page.quick_sequences['open_close'][0].invoke()
    page.controller.move_pose_sequence.assert_called_once_with(('paper', 'rock', 'paper'), 1, .5)
    page.controller.snapshot.return_value = ('recovering', 'Playing', None)
    page.refresh()
    assert all(button.instate(['disabled']) for button in page.quick_pose_buttons)
    assert page.stop_action.winfo_manager() == 'pack'
    page.stop_action.invoke()
    page.controller.stop_recovery.assert_called_once()


def test_sequence_attains_saved_positions_and_releases_torque(hand, recorded_settings):
    serial = attach_serial(hand)
    row = midpoint_motors(hand, recorded_settings)['2']
    center = row['position_counts']
    hand.motor_client._pos[2] = (center - 24) * RAD_PER_COUNT
    save_pose(hand, recorded_settings, None, 'paper', {'2': row})
    save_pose(hand, recorded_settings, None, 'rock', {'2': dict(row, position_counts=center + 24)})
    controller = ConnectionController(Mock(), recorded_settings)
    controller.hand, controller.state = hand, 'connected'
    start = time.monotonic()
    controller.move_pose_sequence(['paper', 'rock'], 1, .1)
    controller._connect_thread.join(4)
    assert not controller._connect_thread.is_alive()
    state, message, _ = controller.snapshot()
    assert state == 'connected' and message.startswith('动作序列已完成')
    assert abs(hand.motor_client._pos[2] / RAD_PER_COUNT - (center + 24)) <= 8
    assert time.monotonic() - start >= .6  # Two stable holds of .2 + .1 seconds.
    assert serial.registers[2][40] == serial.registers[2][46] == 0


def test_controller_capture_returns_readonly_result(hand, recorded_settings):
    serial = attach_serial(hand)
    controller = ConnectionController(Mock(), recorded_settings)
    controller.hand, controller.state = hand, 'connected'
    controller.read_pose()
    controller._connect_thread.join(2)
    assert controller.snapshot()[0] == 'connected'
    assert controller.take_captured_pose()['2']['position_counts'] == 2000
    assert controller.take_captured_pose() is None
    assert not serial.writes


def test_editor_saves_motor_parameters_and_sets_default_without_motion(hand, recorded_settings):
    import tkinter as tk
    from orca_core.motor_poses_ui import MotorPosesPage
    root = tk.Tk()
    root.withdraw()
    controller = Mock()
    controller.snapshot.return_value = ('connected', '', hand)
    page = MotorPosesPage(root, recorded_settings, controller, Mock(), lambda value: value)
    try:
        root.update()
        assert len(page.table.get_children()) == 17
        page.new_pose()
        root.update()
        assert page.name.get() == 'Pose 1'
        page.table.selection_set('2')
        root.update()
        page.position.set('2200')
        page.speed.set('240')
        assert page.save()
        key = page.pose_id
        assert read_poses(hand)['poses'][key]['motors']['2']['position_counts'] == 2200
        assert read_poses(hand)['poses'][key]['motors']['2']['speed_counts_s'] == 240
        page.make_default()
        assert read_poses(hand)['startup'] == key
        controller.move_pose.assert_not_called()
        page.move()
        controller.move_pose.assert_called_once_with(key)
        page.table.selection_set('2')
        root.update()
        page.speed.set('200')  # Paste/programmatic edits also count without KeyRelease.
        page.move()
        assert controller.move_pose.call_count == 1
        assert 'Save your changes' in page.status.get()
    finally:
        page.close()
        root.destroy()


def test_name_edit_saves_same_pose_and_preserves_connection_default(pose_editor, hand):
    page, _ = pose_editor
    page.name.set('Open palm')
    assert page.save()
    key = page.pose_id
    page.make_default()
    before = read_poses(hand)['poses'][key]['motors']
    page.name.set('My open palm')
    assert page.save()
    data = read_poses(hand)
    assert list(data['poses']) == [key]
    assert data['poses'][key]['name'] == 'My open palm'
    assert data['poses'][key]['motors'] == before
    assert data['startup'] == key
    assert page.pose_choice.get() == 'My open palm'
    assert 'My open palm' in page.startup.get()
    page.controller.move_pose.assert_not_called()


def test_rename_does_not_reconfirm_stale_calibration(hand, recorded_settings):
    key = save_pose(hand, recorded_settings, None, 'Old name', midpoint_motors(hand, recorded_settings))
    data = read_poses(hand)
    data['poses'][key]['motors']['2']['calibration']['positive_direction'] = 'Stale'
    pose_path(hand).write_text(json.dumps(data))
    before = read_poses(hand)['poses'][key]['motors']
    assert save_pose(hand, recorded_settings, key, 'New name', before) == key
    assert read_poses(hand)['poses'][key]['motors'] == before
    with pytest.raises(ValueError, match='calibration changed'):
        resolve_pose(hand, LegacyLimits(hand, recorded_settings), key)


def test_delete_default_then_last_pose_keeps_ui_usable(pose_editor, hand):
    page, _ = pose_editor
    assert page.save()
    first = page.pose_id
    page.make_default()
    page.new_pose()
    assert page.save()
    second = page.pose_id
    page.reload(first)
    page.delete()
    data = read_poses(hand)
    assert list(data['poses']) == [second] and data['startup'] is None
    assert page.pose_id == second
    assert 'No automatic movement' in page.startup.get()
    page.delete()
    page.refresh()
    assert read_poses(hand)['poses'] == {}
    assert page.pose_id is None and page.delete_button.instate(['disabled'])
    assert len(page.table.get_children()) == 17
    assert not page.pose_box['values']
    assert page.save()  # Creating a new point still works after deleting the last.
    page.controller.move_pose.assert_not_called()


@pytest.mark.parametrize('old_builtin', [False, True])
def test_no_default_or_removed_builtin_never_moves_on_connection(hand, recorded_settings, old_builtin):
    serial = attach_serial(hand)
    if old_builtin:
        pose_path(hand).write_text(json.dumps({'schema_version': 1, 'startup': 'midpoint', 'poses': {}}))
    assert read_poses(hand)['startup'] is None
    result = recover_on_connect(hand, recorded_settings, threading.Event(), Mock())
    assert 'No automatic movement' in result
    assert not serial.writes


def test_duplicate_rename_is_reported_without_overwriting(hand, recorded_settings):
    motors = midpoint_motors(hand, recorded_settings)
    first = save_pose(hand, recorded_settings, None, 'A', motors)
    save_pose(hand, recorded_settings, None, 'B', motors)
    before = pose_path(hand).read_bytes()
    with pytest.raises(ValueError, match='already exists'):
        save_pose(hand, recorded_settings, first, 'B', motors)
    assert pose_path(hand).read_bytes() == before


@pytest.mark.parametrize('startup', [None, '', 'deleted-pose', 'midpoint'])
def test_stale_default_does_not_block_updating_existing_paper(hand, recorded_settings, startup):
    motors = midpoint_motors(hand, recorded_settings)
    key = save_pose(hand, recorded_settings, None, 'paper', motors)
    other = save_pose(hand, recorded_settings, None, 'scissors', motors)
    data = read_poses(hand)
    data['startup'] = startup
    pose_path(hand).write_text(json.dumps(data))
    motors['2']['position_counts'] += 20
    assert save_pose(hand, recorded_settings, key, 'paper', motors) == key
    saved = read_poses(hand)
    assert saved['startup'] is None
    assert saved['poses'][key]['motors']['2']['position_counts'] == motors['2']['position_counts']
    assert saved['poses'][other] == data['poses'][other]


@pytest.mark.parametrize('side', [-1, 1])
def test_recorded_feedback_tolerance_never_expands_command_limits(hand, recorded_settings, side):
    limits = LegacyLimits(hand, recorded_settings)
    start, span = limits.arc_for(2, limits.directions)
    edge = start + (35 if side < 0 else span - 35)
    recorded = (edge + side * 3) % 4096
    motors = {'2': dict(position_counts=recorded, speed_counts_s=180)}
    key = save_pose(hand, recorded_settings, None, 'paper', motors)
    assert read_poses(hand)['poses'][key]['motors']['2']['position_counts'] == edge % 4096
    assert resolve_pose(hand, limits, key)[1]['2']['position_counts'] == edge % 4096
    motors['2']['position_counts'] = (edge + side * 4) % 4096
    save_pose(hand, recorded_settings, key, 'paper', motors)
    assert resolve_pose(hand, limits, key)[1]['2']['position_counts'] == edge % 4096


def test_captured_feedback_updates_selected_paper_then_saves(pose_editor, hand):
    page, _ = pose_editor
    page.name.set('paper')
    assert page.save()
    key = page.pose_id
    captured = midpoint_motors(hand, page.settings_path)
    captured['2']['position_counts'] = 2400
    page.controller.take_captured_pose.return_value = captured
    page.save_button.invoke()
    page.refresh()
    assert page.pose_id == key and page.name.get() == 'paper'
    assert page.draft['2']['position_counts'] == 2400
    assert read_poses(hand)['poses'][key]['motors']['2']['position_counts'] == 2400
    page.controller.move_pose.assert_not_called()


@pytest.mark.parametrize('sign,position,boundary', [(-1,1591,1594),(1,3064,3061)])
def test_jog_blocks_small_overrun_and_fills_existing_boundary(pose_editor, hand, sign, position, boundary):
    page, _ = pose_editor
    serial = attach_serial(hand)
    hand.motor_client._pos[2] = position * RAD_PER_COUNT
    page.press(sign)
    page.release_arrow()
    wait_for_jog(page)
    assert not any(addr == 46 and value for _, addr, value in serial.writes)
    assert int(page.position.get()) == boundary
    assert page.draft['2']['position_counts'] == boundary
    assert f'Position {position}' in page.feedback.get()  # Raw feedback is not disguised.
    assert 'limited to saved boundary' in page.feedback.get()
    assert (page.plus if sign > 0 else page.minus)['style'] == 'Limit.Jog.TButton'
    page.press(-sign)  # Retreat remains available.
    page.release_arrow()
    wait_for_jog(page)
    assert (int(page.position.get()) - boundary) * sign < 0


def test_one_click_new_pose_omits_out_of_range_measurement(pose_editor, hand):
    page, _ = pose_editor
    captured = midpoint_motors(hand, page.settings_path)
    captured['2']['position_counts'] = 3064
    page.controller.take_captured_pose.return_value = captured
    page.save_button.invoke()
    page.refresh()
    assert '2' not in read_poses(hand)['poses'][page.pose_id]['motors']
    assert '3064 / Target outside the calibrated range' in page.status.get()


@pytest.mark.parametrize('position,expected', [(4032,4035),(172,169),(0,0)])
def test_boundary_replacement_follows_cross_zero_arc(hand, position, expected):
    limits = Mock(MARGIN=35,ENDPOINT_TOLERANCE=3)
    limits.directions = {1:'Inward'}
    limits.endpoints = {1:{'Outward':4000,'Inward':204}}
    limits.pose_revisions = {}
    limits.arc_for.return_value = (4000,300)
    result = validate_motors(hand,limits,{'1':dict(position_counts=position,speed_counts_s=180)})
    assert result['1']['position_counts'] == expected
