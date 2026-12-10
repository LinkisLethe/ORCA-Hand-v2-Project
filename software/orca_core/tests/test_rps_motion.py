"""Game throws must be complete saved poses, never partial or cancelled wins."""
import json
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from orca_core.connect_recovery import PoseMotionResult, recover_on_connect
from orca_core.commissioning import limit_store_path
from orca_core.hardware.sts3215_client import RAD_PER_COUNT
from orca_core.legacy_control import LegacyLimits
from orca_core.legacy_motion import TORQUE
from orca_core.motor_poses import midpoint_motors, pose_path, read_poses, save_pose, sequence_pose_matches, set_startup_pose
from orca_core.manual_limits import confirm_direction
from orca_core.rps_motion import GamePoseTasks, load_game_poses
from tests.test_commissioning import hand, recorded_settings
from tests.legacy_serial_fixture import attach_serial
from tests.test_launcher import fake_hand


def save_game(hand, settings):
    # The legacy test fixture deliberately lacks thumb abduction calibration.
    # Complete every configured finger here to model the game's requirements.
    limits = LegacyLimits(hand, settings)
    path = limit_store_path(hand)
    data = json.loads(path.read_text()) if path.exists() else {'motors': {}}
    for joint, mid in hand.config.joint_to_motor_map.items():
        if joint != 'wrist' and not limits.ready(mid):
            pair = {'lower': {'direction': 'Outward', 'position_counts': 1400, 'source': 'operator_mark'},
                    'upper': {'direction': 'Inward', 'position_counts': 2600, 'source': 'operator_mark'}}
            data['motors'][str(mid)] = {'endpoints': pair}
            confirm_direction(hand, mid, pair, 'Inward')
    path.write_text(json.dumps(data), encoding='utf-8')
    motors = midpoint_motors(hand, settings)
    return {label: save_pose(hand, settings, None, label.lower(), motors)
            for label in ('Rock', 'Paper', 'Scissors')}


def test_pose_discovery_reads_all_three_without_bus_access(hand, recorded_settings):
    expected = save_game(hand, recorded_settings)
    config_only = SimpleNamespace(config=hand.config)
    assert load_game_poses(config_only, recorded_settings) == expected


def test_fist_aliases_use_one_saved_pose_for_sequences_and_game(hand, recorded_settings):
    keys = save_game(hand, recorded_settings)
    path = pose_path(hand)
    data = read_poses(hand)
    data['poses'][keys['Rock']]['name'] = 'Closed fist'
    path.write_text(json.dumps(data), encoding='utf-8')
    poses = tuple(read_poses(hand)['poses'].values())
    for name in ('rock', 'Rock', 'Closed fist'):
        assert [row['name'] for row in sequence_pose_matches(poses, name)] == ['Closed fist']
    assert load_game_poses(SimpleNamespace(config=hand.config), recorded_settings) == keys
    with pytest.raises(ValueError, match='already exists'):
        save_pose(hand, recorded_settings, None, 'Rock', poses[0]['motors'])


@pytest.mark.parametrize('problem', ['missing', 'duplicate', 'incomplete', 'calibration'])
def test_pose_discovery_rejects_unusable_game_configuration(hand, recorded_settings, problem):
    keys = save_game(hand, recorded_settings)
    path = pose_path(hand)
    data = json.loads(path.read_text())
    rock = data['poses'][keys['Rock']]
    if problem == 'missing':
        del data['poses'][keys['Rock']]
    elif problem == 'duplicate':
        data['poses']['duplicate'] = dict(rock, name='ROCK')
    elif problem == 'incomplete':
        del rock['motors']['2']
    else:
        rock['motors']['2']['calibration']['positive_direction'] = 'changed'
    path.write_text(json.dumps(data), encoding='utf-8')
    with pytest.raises(ValueError):
        load_game_poses(SimpleNamespace(config=hand.config), recorded_settings)


def test_game_return_executes_current_startup_pose_and_waits_for_result(hand, recorded_settings, monkeypatch):
    from orca_core.launcher import ConnectionController

    targets = {'2': midpoint_motors(hand, recorded_settings)['2']}
    pose_id = save_pose(hand, recorded_settings, None, 'Default', targets)
    set_startup_pose(hand, recorded_settings, pose_id)
    recover = Mock(return_value=PoseMotionResult(True, 'returned'))
    monkeypatch.setattr('orca_core.connect_recovery.recover_on_connect', recover)
    controller = ConnectionController(recovery_settings=recorded_settings)
    controller.hand, controller.state = hand, 'connected'
    token = controller.move_game_pose()
    controller._connect_thread.join(2)
    assert controller.game_pose_result(token) == {'success': True, 'message': 'returned'}
    assert recover.call_args.kwargs['pose_id'] == pose_id
    assert recover.call_args.kwargs['require_all']


def prepare_movement(hand, settings):
    serial = attach_serial(hand)
    hand.config.motor_ids[:] = [2, 3]
    motors = midpoint_motors(hand, settings)
    key = save_pose(hand, settings, None, 'rock', motors)
    for mid in (2, 3):
        hand.motor_client._pos[mid] = (motors[str(mid)]['position_counts'] - 30) * RAD_PER_COUNT
    cancel = threading.Event()
    cancel.wait = lambda seconds: False
    return serial, key, cancel


def test_strict_pose_preflights_every_motor_before_writes(hand, recorded_settings, monkeypatch):
    import orca_core.connect_recovery as recovery
    serial, key, cancel = prepare_movement(hand, recorded_settings)
    original = recovery.recovery_target
    def target(limits, mid, position):
        if mid == 3:
            raise ValueError('feedback outside bounded travel')
        return original(limits, mid, position)
    monkeypatch.setattr(recovery, 'recovery_target', target)
    with pytest.raises(ValueError, match='cannot execute all'):
        recover_on_connect(hand, recorded_settings, cancel, Mock(), pose_id=key, require_all=True)
    assert serial.writes == []


def test_strict_pose_success_is_structured_and_every_motor_stopped(hand, recorded_settings):
    serial, key, cancel = prepare_movement(hand, recorded_settings)
    result = recover_on_connect(hand, recorded_settings, cancel, Mock(), pose_id=key, require_all=True)
    assert isinstance(result, PoseMotionResult) and result.success
    assert all(serial.registers[mid][TORQUE] == 0 for mid in (2, 3))
    assert {mid for mid, address, value in serial.writes if address == 46 and value} == {2, 3}


def test_strict_pose_holds_torque_and_corrects_drift_before_completion(hand, recorded_settings):
    serial, key, cancel = prepare_movement(hand, recorded_settings)
    corrected = []
    def report(message):
        if 'stable' in message:
            # The first arrival must retain torque until all fingers settle.
            assert all(serial.registers[mid][TORQUE] == 1 for mid in (2, 3))
            hand.motor_client._pos[2] += 20 * RAD_PER_COUNT
            corrected.append(True)
    result = recover_on_connect(hand, recorded_settings, cancel, report, pose_id=key, require_all=True)
    assert result.success and corrected
    assert any(mid == 2 and address == 46 and value == (32768 | 30)
               for mid, address, value in serial.writes)
    assert all(serial.registers[mid][TORQUE] == 0 for mid in (2, 3))


def test_stop_during_settling_releases_torque_and_does_not_score(hand, recorded_settings):
    serial, key, cancel = prepare_movement(hand, recorded_settings)
    def report(message):
        if 'stable' in message:
            cancel.set()
    result = recover_on_connect(hand, recorded_settings, cancel, report, pose_id=key, require_all=True)
    assert not result.success
    assert all(serial.registers[mid][TORQUE] == 0 for mid in (2, 3))


def test_cancelled_pose_is_structured_failure_after_torque_release(hand, recorded_settings):
    serial, key, cancel = prepare_movement(hand, recorded_settings)
    cancel.wait = lambda seconds: cancel.set()
    result = recover_on_connect(hand, recorded_settings, cancel, Mock(), pose_id=key, require_all=True)
    assert not result.success
    assert all(serial.registers[mid][TORQUE] == 0 for mid in (2, 3))


def test_strict_pose_rejects_missing_named_pose_without_motor_writes(hand, recorded_settings):
    serial = attach_serial(hand)
    with pytest.raises(ValueError, match='complete saved pose'):
        recover_on_connect(hand, recorded_settings, threading.Event(), Mock(), require_all=True)
    assert serial.writes == []


@pytest.mark.parametrize('outcome', ['success', 'cancel', 'error', 'target_miss'])
def test_controller_result_token_waits_for_worker_and_cannot_reuse_old_success(tmp_path, monkeypatch, outcome):
    from orca_core.launcher import ConnectionController
    assert issubclass(ConnectionController, GamePoseTasks)
    entered, release = threading.Event(), threading.Event()
    def recover(hand, settings, cancel, report, **kwargs):
        assert kwargs['require_all'] is True and kwargs['pose_id'] == 'rock-id'
        entered.set()
        assert release.wait(2)
        if outcome == 'error':
            raise RuntimeError('movement failed')
        if outcome == 'target_miss':
            from orca_core.connect_recovery import PoseTargetNotReached
            raise PoseTargetNotReached('Motor 6: saved pose target not reached')
        return PoseMotionResult(not cancel.is_set(), 'done')
    monkeypatch.setattr('orca_core.connect_recovery.recover_on_connect', recover)
    monkeypatch.setattr('orca_core.rps_motion.load_game_poses', lambda *a: {'Rock': 'rock-id'})
    controller = ConnectionController(recovery_settings=tmp_path / 'vision_teleop.json')
    controller.hand, controller.state = fake_hand(), 'connected'
    try:
        token = controller.move_game_pose('rock-id')
        assert entered.wait(2)
        assert controller.game_pose_result(token) is None
        assert controller.snapshot()[0] == 'recovering'
        with pytest.raises(ValueError):
            controller.move_game_pose('rock-id')
        if outcome == 'cancel':
            controller.stop_recovery()
        release.set()
        controller._connect_thread.join(2)
        assert controller.game_pose_result(token)['success'] == (outcome == 'success')
        assert controller.game_pose_result('old-token') is None
        if outcome in ('success', 'target_miss'):
            assert controller.snapshot()[0] == 'connected'
            entered.clear()
            release.clear()
            next_token = controller.move_game_pose('rock-id')
            assert next_token != token and entered.wait(2)
            assert controller.game_pose_result(token) is None
            assert controller.game_pose_result(next_token) is None
            release.set()
            controller._connect_thread.join(2)
            assert controller.game_pose_result(next_token)['success'] == (outcome == 'success')
    finally:
        release.set()
        controller.close()


def test_invalid_pose_is_failed_before_recovery_worker(tmp_path, monkeypatch):
    from orca_core.launcher import ConnectionController
    recovery = Mock()
    monkeypatch.setattr('orca_core.connect_recovery.recover_on_connect', recovery)
    monkeypatch.setattr('orca_core.rps_motion.load_game_poses', lambda *a: {'Rock': 'different-id'})
    controller = ConnectionController(recovery_settings=tmp_path / 'vision_teleop.json')
    controller.hand, controller.state = fake_hand(), 'connected'
    try:
        token = controller.move_game_pose('removed-id')
        controller._connect_thread.join(2)
        assert controller.game_pose_result(token)['success'] is False
        recovery.assert_not_called()
    finally:
        controller.close()


def test_result_waits_until_connection_state_is_restored(tmp_path, monkeypatch):
    from orca_core.launcher import ConnectionController
    published, release = threading.Event(), threading.Event()
    monkeypatch.setattr('orca_core.connect_recovery.recover_on_connect',
                        lambda *a, **kw: PoseMotionResult(True, 'done'))
    monkeypatch.setattr('orca_core.rps_motion.load_game_poses', lambda *a: {'Rock': 'rock-id'})
    controller = ConnectionController(recovery_settings=tmp_path / 'vision_teleop.json')
    controller.hand, controller.state = fake_hand(), 'connected'
    original = controller._run_pose_task
    def delayed_finish(hand, task):
        def move(hand):
            result = task(hand)
            published.set()
            assert release.wait(2)
            return result
        original(hand, move)
    monkeypatch.setattr(controller, '_run_pose_task', delayed_finish)
    try:
        token = controller.move_game_pose('rock-id')
        assert published.wait(2)
        assert controller.snapshot()[0] == 'recovering'
        assert controller.game_pose_result(token) is None
        release.set()
        controller._connect_thread.join(2)
        assert controller.snapshot()[0] == 'connected'
        assert controller.game_pose_result(token)['success']
    finally:
        release.set()
        controller.close()
