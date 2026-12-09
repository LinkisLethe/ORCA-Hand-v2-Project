import copy
import json
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from tests.test_commissioning import hand, recorded_settings
from tests.test_gesture_ui import gui_root
from orca_core.vision.recovery import explain_fault, natural_open_target
from orca_core.vision.demonstration import signature, save_store
from orca_core.legacy_control import LegacyLimits
from orca_core.commissioning import recorded_endpoints
from orca_core.manual_limits import confirm_direction
from orca_core.vision.ui import VisionPage
from orca_core.motor_poses import validate_motors
from orca_core.vision.pose_references import FOLLOW_REFERENCE, reference_path
from orca_core.connect_recovery import recover_on_connect
from tests.legacy_serial_fixture import attach_serial
from orca_core.hardware.sts3215_client import RAD_PER_COUNT


def test_fault_explains_motor_direction_and_actual_counts():
    message = explain_fault('ID 15: Unexpected movement direction (command +1, encoder 3286 -> 3281, delta -5 counts); stopped', {'thumb_mcp': 15})
    assert '15 号' in message and '3286 → 3281' in message
    assert '增加' in message and '-5' in message
    assert explain_fault('Serial timeout', {}) == '故障原因：Serial timeout'


def test_natural_open_uses_saved_encoders_checks_signature_and_excludes_wrist(hand, recorded_settings):
    points = copy.deepcopy(recorded_endpoints(hand, 'thumb_abd', recorded_settings))
    for point in points.values():
        point['direction'] = {'Left': 'Up', 'Right': 'Down'}.get(point['direction'], point['direction'])
    confirm_direction(hand, 14, points, points['upper']['direction'])
    limits = LegacyLimits(hand, recorded_settings)
    joints = {}
    for j, mid in hand.config.joint_to_motor_map.items():
        if j != 'wrist':
            sig = signature(limits, mid)
            joints[j] = dict(position=round(sig['start'] + sig['span']/2) % 4096, signature=sig)
    data = dict(version=1, enabled=True, poses=[dict(name='Naturally open', joints=joints)])
    save_store(recorded_settings, data)
    name, rows = natural_open_target(hand, {}, recorded_settings)
    assert len(rows) == 16 and '1' not in rows
    for j, row in joints.items():
        assert rows[str(hand.config.joint_to_motor_map[j])]['position_counts'] == row['position']
    opened = {mid: dict(rows[mid], position_counts=(rows[mid]['position_counts'] + 10) % 4096)
              for mid in ('14', '17')}
    old_closed = {mid: dict(row, calibration={}) for mid, row in opened.items()}
    ref = reference_path(hand, FOLLOW_REFERENCE)
    ref.write_text(json.dumps({'open': {'motors': opened}, 'closed': {'motors': old_closed}}), encoding='utf-8')
    data['poses'][0]['joints']['thumb_abd']['signature'] = {}
    save_store(recorded_settings, data)
    _, separate = natural_open_target(hand, {'natural_open_reference': FOLLOW_REFERENCE}, recorded_settings)
    assert all(separate[mid]['position_counts'] == opened[mid]['position_counts'] for mid in opened)
    data['poses'][0]['joints']['thumb_abd']['signature'] = signature(limits, 14)
    joints['index_pip']['signature']['span'] += 1
    save_store(recorded_settings, data)
    with pytest.raises(ValueError, match='限位方向已改变'):
        natural_open_target(hand, {}, recorded_settings)


def test_return_waits_for_follow_stop_and_can_be_cancelled(tmp_path, gui_root):
    tracker = SimpleNamespace(settings={'auto_follow': False, 'frame_timeout_s': .5,
        'min_confidence': .7, 'joint_mapping': {}}, running=True, snapshot=lambda: (None, 'idle'), stop=Mock())
    state = ['connected', '', object()]
    move, stop = Mock(), Mock()
    view = VisionPage(gui_root, tmp_path/'vision.json', lambda: tuple(state), lambda n:n,
        tracker=tracker, return_callback=move, return_stop=stop)
    worker = SimpleNamespace(engaged=True, fault='old fault', stop=Mock(), close=Mock(),
        control_snapshot=lambda: ('stopping', {}))
    view.follower = worker
    try:
        view.arm()
        view.return_natural_open()
        assert not view._auto_requested
        view._return_tick()
        move.assert_not_called()
        worker.engaged = False
        worker.control_snapshot = lambda: ('fault', {})
        move.side_effect = lambda p: state.__setitem__(0, 'recovering')
        view._return_tick()
        move.assert_called_once()
        assert view._return_active
        view.arm()
        assert not view._auto_requested
        view.stop_follow()
        stop.assert_called_once()
        state[:] = ['connected', '已停止', object()]
        view._return_tick()
        assert not view._return_active and not view._auto_requested
        view.return_natural_open()
        view.stop_follow()
        view._return_tick()
        move.assert_called_once()
    finally:
        view.close()
        view.destroy()


def test_explicit_recovery_target_moves_and_source_edits_cancel(hand, recorded_settings):
    serial = attach_serial(hand)
    limits = LegacyLimits(hand, recorded_settings)
    rows = validate_motors(hand, limits, {'2': dict(position_counts=2100, speed_counts_s=180)})
    hand.motor_client._pos[2] = 2050 * RAD_PER_COUNT
    cancel = threading.Event()
    cancel.wait = lambda seconds: False
    source = recorded_settings.with_name('source.json')
    source.write_text('{}')
    result = recover_on_connect(hand, recorded_settings, cancel, Mock(), require_all=True,
                                target_pose=('Naturally open', rows), source_paths=(source,))
    assert result.success
    assert abs(hand.motor_client._pos[2]/RAD_PER_COUNT - 2100) <= 8
    assert serial.registers[2][40] == serial.registers[2][46] == 0
    hand.motor_client._pos[2] = 2050 * RAD_PER_COUNT
    with pytest.raises(RuntimeError, match='records changed'):
        recover_on_connect(hand, recorded_settings, cancel, lambda msg: source.write_text('{"changed":true}'),
                           require_all=True, target_pose=('Naturally open', rows), source_paths=(source,))
    assert serial.registers[2][40] == serial.registers[2][46] == 0
