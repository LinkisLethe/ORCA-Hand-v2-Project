import json
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from orca_core.motor_poses import (MIDPOINT, capture_positions, midpoint_motors, pose_path, read_poses,
    sequence_pose_matches,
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


def test_review_saves_only_selected_reference_from_encoder_feedback(hand, recorded_settings):
    from orca_core.vision.pose_references import FOLLOW_REFERENCE, reference_pair, reference_path

    serial = attach_serial(hand)
    row = midpoint_motors(hand, recorded_settings)['2']
    pose_id = save_pose(hand, recorded_settings, None, 'paper', {'2': row})
    saved = read_poses(hand)['poses'][pose_id]
    reference = reference_path(hand, FOLLOW_REFERENCE)
    reference.write_text(json.dumps({'open': saved, 'closed': saved}), encoding='utf-8')
    original = reference_pair(hand, FOLLOW_REFERENCE)
    measured = row['position_counts'] + 20
    hand.motor_client._pos[2] = measured * RAD_PER_COUNT
    controller = ConnectionController(Mock(), recorded_settings)
    controller.hand, controller.state = hand, 'connected'
    controller.record_review_target(2, ('reference', 'open'))
    controller._connect_thread.join(2)
    assert controller.snapshot()[0] == 'connected'
    open_pose, closed = reference_pair(hand, FOLLOW_REFERENCE)
    assert open_pose['motors']['2']['position_counts'] == measured
    assert closed == original[1]
    assert read_poses(hand)['poses'][pose_id] == saved
    assert serial.writes == []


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
    assert result['1']['position_counts'] == 1171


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


def test_joint_nudge_dispatches_selected_servos_together_with_a_speed_cap(hand, recorded_settings):
    serial = attach_serial(hand)
    controller = ConnectionController(Mock(), recorded_settings)
    controller.hand, controller.state = hand, 'connected'
    limits = LegacyLimits(hand, recorded_settings)
    targets = {}
    for joint, motor in (('index_pip', 2), ('index_mcp', 3)):
        start, span = limits.arc_for(motor, limits.directions)
        position = (start + span // 2) % 4096
        hand.motor_client._pos[motor] = position * RAD_PER_COUNT
        targets[joint] = (position + 11) % 4096
    controller.move_joints_to(targets, fine=True)
    controller._connect_thread.join(2)
    assert controller.snapshot()[0] == 'connected'
    assert {mid for mid, _, _ in serial.writes} == {2, 3}
    speeds = [value for _, addr, value in serial.writes if addr == 46 and value]
    assert speeds and all((value & 32767) <= 60 for value in speeds)
    assert all(serial.registers[mid][40] == 0 for mid in (2, 3))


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
    assert [button.cget('text') for button in page.quick_pose_buttons] == ['Open hand', 'Closed fist']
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


def test_chinese_grasp_names_resolve_with_exact_name_preference(pose_editor, hand, recorded_settings):
    page, _ = pose_editor
    row = {'2': midpoint_motors(hand, recorded_settings)['2']}
    for label in ('paper', 'power_grasp', 'Full-hand grasp', 'Pinch', 'Spread fingers', 'Close spread', 'Spread then grasp'):
        save_pose(hand, recorded_settings, None, label, row)
    page.reload()
    page.refresh()
    assert {'main', 'abduction'} <= page._ready_presets
    page.quick_sequences['main'][0].invoke()
    page.controller.move_pose_sequence.assert_called_once_with(('paper', 'Full-hand grasp', 'pinch'), 1, .5)
    records = tuple(read_poses(hand)['poses'].values())
    assert [p['name'] for p in sequence_pose_matches(records, 'Full-hand grasp')] == ['Full-hand grasp']
    assert [p['name'] for p in sequence_pose_matches(records, 'spread_grasp')] == ['Spread then grasp']


def test_manage_menu_is_only_updated_when_its_state_changes(pose_editor, hand, recorded_settings, monkeypatch):
    page, _ = pose_editor
    pose_id = save_pose(hand, recorded_settings, None, 'paper', {'2': midpoint_motors(hand, recorded_settings)['2']})
    page.reload(pose_id)
    page.refresh()
    update = Mock(wraps=page.manage_menu.entryconfigure)
    monkeypatch.setattr(page.manage_menu, 'entryconfigure', update)
    page.refresh()
    update.assert_not_called()
    page.controller.snapshot.return_value = ('recovering', 'Working', None)
    page.refresh()
    assert update.call_count == 2
    page.refresh()
    assert update.call_count == 2


def test_existing_capture_can_add_thumb_positions_and_replay_without_changing_vision(hand, recorded_settings):
    from orca_core.commissioning import recorded_endpoints
    from orca_core.manual_limits import confirm_direction
    from orca_core.vision.axis_calibration import (
        FLEXION_JOINTS, THUMB_JOINTS, load_samples, record_replay_thumb, replay_target, save_sample,
    )
    from orca_core.vision.demonstration import context, make_record, signature
    from tests.test_legacy_vision import make_bridge

    _, settings, serial = make_bridge(hand, recorded_settings, (*FLEXION_JOINTS, *THUMB_JOINTS))
    thumb_points = recorded_endpoints(hand, 'thumb_abd', recorded_settings)
    for point in thumb_points.values():
        point['direction'] = {'Left': 'Up', 'Right': 'Down'}.get(point['direction'], point['direction'])
    confirm_direction(hand, 14, thumb_points, thumb_points['upper']['direction'])
    limits = LegacyLimits(hand, recorded_settings)
    motors = hand.config.joint_to_motor_map
    positions, signatures = {}, {}
    for joint in (*FLEXION_JOINTS, *THUMB_JOINTS):
        motor = motors[joint]
        signatures[joint] = signature(limits, motor)
        start, span = limits.arc_for(motor, limits.directions)
        positions[joint] = (start + span // 2) % 4096
        hand.motor_client._pos[motor] = positions[joint] * RAD_PER_COUNT
    measured_fingers = {joint: positions[joint] for joint in FLEXION_JOINTS}
    sample = make_record('capture', {'angles': dict.fromkeys(FLEXION_JOINTS, 35)}, measured_fingers, signatures,
                         context(hand, settings, recorded_settings))
    save_sample(recorded_settings, 'flex_closed', sample)
    _, before = replay_target(hand, limits, recorded_settings, 'flex_closed')
    assert len(before) == 8
    assert not record_replay_thumb(hand, recorded_settings, 'flex_closed', lambda: True)
    assert load_samples(recorded_settings)['flex_closed'] == sample
    assert record_replay_thumb(hand, recorded_settings, 'flex_closed')
    after = load_samples(recorded_settings)['flex_closed']
    assert after['visual'] == sample['visual'] and after['joints'] == sample['joints']
    assert set(after['replay_thumb']) == set(THUMB_JOINTS)
    _, targets = replay_target(hand, limits, recorded_settings, 'flex_closed')
    assert set(targets) - set(before) == {str(motors[joint]) for joint in THUMB_JOINTS}
    assert serial.writes == []


@pytest.mark.parametrize('slot', ['spread_open', 'spread_closed'])
def test_spread_replay_restores_finger_extension_from_its_own_capture(hand, recorded_settings, slot):
    from orca_core.vision.axis_calibration import FLEXION_JOINTS, SPREAD_JOINTS, replay_target, save_sample
    from orca_core.vision.demonstration import context, make_record, signature
    from tests.test_legacy_vision import make_bridge

    _, settings, _ = make_bridge(hand, recorded_settings, (*FLEXION_JOINTS, *SPREAD_JOINTS))
    limits = LegacyLimits(hand, recorded_settings)
    motors = hand.config.joint_to_motor_map
    expected = {}
    for record_slot, joints in (('flex_open', FLEXION_JOINTS), (slot, SPREAD_JOINTS)):
        signatures = {joint: signature(limits, motors[joint]) for joint in joints}
        positions = {joint: (sig['start'] + sig['span'] // 2) % 4096 for joint, sig in signatures.items()}
        sample = make_record(record_slot, {'angles': dict.fromkeys(joints, 0)}, positions, signatures,
                             context(hand, settings, recorded_settings))
        save_sample(recorded_settings, record_slot, sample)
        expected.update({str(motors[joint]): position for joint, position in positions.items()})

    _, targets = replay_target(hand, limits, recorded_settings, slot)
    assert {motor: target['position_counts'] for motor, target in targets.items()} == expected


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
    assert state == 'connected' and message.startswith('Sequence complete')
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
    assert page.pose_id is None and page.manage_menu.entrycget(1, 'state') == 'disabled'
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
    edge = start + (20 if side < 0 else span - 20)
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


def test_one_click_new_pose_omits_out_of_range_measurement(pose_editor, hand):
    page, _ = pose_editor
    captured = midpoint_motors(hand, page.settings_path)
    captured['2']['position_counts'] = 3079
    page.controller.take_captured_pose.return_value = captured
    page.save_button.invoke()
    page.refresh()
    assert '2' not in read_poses(hand)['poses'][page.pose_id]['motors']
    assert '3079 / Target outside the calibrated range' in page.status.get()


@pytest.mark.parametrize('position,expected', [(4017,4020),(187,184),(0,0)])
def test_boundary_replacement_follows_cross_zero_arc(hand, position, expected):
    limits = Mock(MARGIN=35,ENDPOINT_TOLERANCE=3)
    limits.directions = {1:'Inward'}
    limits.endpoints = {1:{'Outward':4000,'Inward':204}}
    limits.pose_revisions = {}
    limits.arc_for.return_value = (4000,300)
    result = validate_motors(hand,limits,{'1':dict(position_counts=position,speed_counts_s=180)})
    assert result['1']['position_counts'] == expected
