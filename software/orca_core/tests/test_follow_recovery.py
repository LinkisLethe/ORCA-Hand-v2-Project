import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from tests.test_commissioning import hand, recorded_settings
from tests.test_gesture_ui import gui_root
from orca_core.vision.recovery import explain_fault
from orca_core.legacy_control import LegacyLimits
from orca_core.vision.ui import VisionPage
from orca_core.motor_poses import PoseValidationError, save_pose, set_startup_pose, validate_motors
from orca_core.launcher import ConnectionController
from orca_core.connect_recovery import PoseMotionResult, recover_on_connect
from tests.legacy_serial_fixture import attach_serial
from orca_core.hardware.sts3215_client import RAD_PER_COUNT


def test_fault_explains_motor_direction_and_actual_counts():
    message = explain_fault('ID 15: Unexpected movement direction (command +1, encoder 3286 -> 3281, delta -5 counts); stopped', {'thumb_mcp': 15})
    assert '15 motor' in message and '3286 -> 3281' in message
    assert 'increase' in message and '-5' in message
    assert explain_fault('Serial timeout', {}) == 'Fault: Serial timeout'


def test_return_uses_current_startup_pose_without_vision_samples(hand, recorded_settings, monkeypatch):
    controller = ConnectionController(Mock(), recorded_settings)
    monkeypatch.setattr(controller, '_begin_pose_task', lambda task, message: task(hand))
    execute = Mock(return_value=PoseMotionResult(True, 'done'))
    monkeypatch.setattr('orca_core.connect_recovery.recover_on_connect', execute)

    with pytest.raises(PoseValidationError, match='Use on connection'):
        controller.return_default_pose()
    execute.assert_not_called()

    pose_ids = [
        save_pose(hand, recorded_settings, None, name, {'2': dict(position_counts=counts, speed_counts_s=180)})
        for name, counts in (('First default', 2100), ('Second default', 2300))
    ]
    for pose_id in pose_ids:
        set_startup_pose(hand, recorded_settings, pose_id)
        controller.return_default_pose()
        assert execute.call_args.kwargs['pose_id'] == pose_id
        assert execute.call_args.kwargs['require_all']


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
        view.return_default_pose()
        assert not view._auto_requested
        view._return_tick()
        move.assert_not_called()
        worker.engaged = False
        worker.control_snapshot = lambda: ('fault', {})
        move.side_effect = lambda: state.__setitem__(0, 'recovering')
        view._return_tick()
        move.assert_called_once_with()
        assert view._return_active
        view.arm()
        assert not view._auto_requested
        view.stop_follow()
        stop.assert_called_once()
        state[:] = ['connected', 'Stopped', object()]
        view._return_tick()
        assert not view._return_active and not view._auto_requested
        view.return_default_pose()
        view.stop_follow()
        view._return_tick()
        move.assert_called_once_with()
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
